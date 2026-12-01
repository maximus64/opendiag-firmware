// SPDX-License-Identifier: GPL-3.0-only
#include "legacy.h"
#include "backend.h"
#include "version.h"
#include "../common/api_trace.h"
#include <algorithm>
#include <deque>
#include <list>
#include <map>
#include <stdio.h>
#include <vector>

namespace legacy {

static const J2534_ULONG MAX_RX_BYTES = 65536;
static const J2534_ULONG MAX_RX_MESSAGES = 256;
static const J2534_ULONG MAX_TX_MESSAGES = 256;
static const J2534_ULONG ADDRESS_FLAGS = CAN_29BIT_ID | ISO15765_ADDR_TYPE;

struct Filter {
    J2534_ULONG type;
    J2534_ULONG nativeId;
    J2534_ULONG endpoint;
    PASSTHRU_MSG pattern;
    PASSTHRU_MSG flow;
};

struct IsoEndpoint {
    PASSTHRU_MSG pattern;
    PASSTHRU_MSG flow;
};

enum TransmissionKind {
    TRANSMISSION_ONCE,
    TRANSMISSION_PERIODIC,
    TRANSMISSION_REPEAT
};

struct Transmission {
    PASSTHRU_MSG message;
    J2534_ULONG endpoint;
    bool waiting;
    bool complete;
    bool failed;
    TransmissionKind kind;
    J2534_ULONG nativeId;

    Transmission()
        : endpoint(0),
          waiting(false),
          complete(false),
          failed(false),
          kind(TRANSMISSION_ONCE),
          nativeId(0) {
        memset(&message, 0, sizeof(message));
    }
};

struct Channel {
    J2534_ULONG physical;
    J2534_ULONG protocol;
    J2534_ULONG flags;
    J2534_ULONG baudrate;
    bool loopback;
    bool overflow;
    J2534_ULONG receiveError;
    J2534_ULONG receiveBytes;
    J2534_ULONG lastReadEndpoint;
    std::deque<PASSTHRU_MSG> received;
    std::map<J2534_ULONG, Filter> filters;
    std::map<J2534_ULONG, IsoEndpoint> logicalEndpoints;
    std::map<J2534_ULONG, Transmission> transmissions;
    std::map<J2534_ULONG, J2534_ULONG> isoConfig;

    Channel()
        : physical(0),
          protocol(0),
          flags(0),
          baudrate(0),
          loopback(false),
          overflow(false),
          receiveError(0),
          receiveBytes(0),
          lastReadEndpoint(0) {
        isoConfig[ISO15765_BS] = 0;
        isoConfig[ISO15765_STMIN] = 0;
        isoConfig[ISO15765_WFT_MAX] = 0;
    }
};

static Backend backend;
static J2534_ULONG deviceId;
static J2534_ULONG nativeDeviceId;
static bool disconnected;
static J2534_ULONG nextId = 0x400000;
static std::map<J2534_ULONG, Channel> channels;
static char lastError[80] = "No error";
static char errorDetail[80];

// 04.04 lets an application call from several threads, and the native API below takes
// one call at a time, so callers take turns in arrival order. A new call that has to
// queue cuts short the device wait the current turn may be in; see awaitReadable().
class Turnstile {
    struct Turn {
        platform::Semaphore given;
    };
    platform::Mutex mutex_;
    bool held_;
    std::deque<Turn *> entering_;  // New calls, which go first.
    std::deque<Turn *> rejoining_; // Waiters that gave way, which never cut a wait short.

    void join(std::deque<Turn *> &queue, bool wake) {
        Turn *turn;
        {
            platform::MutexLock lock(mutex_);
            if (!held_) {
                held_ = true;
                return;
            }
            turn = new Turn;
            queue.push_back(turn);
        }
        if (wake) {
            backend.wake(true);
        }
        turn->given.wait();
        delete turn;
    }

  public:
    Turnstile()
        : held_(false) {
    }
    void enter() {
        join(entering_, true);
    }
    void leave() {
        platform::MutexLock lock(mutex_);
        std::deque<Turn *> &queue = entering_.empty() ? rejoining_ : entering_;
        if (queue.empty()) {
            held_ = false;
            return;
        }
        // The turn passes straight to the next caller; held_ stays set.
        queue.front()->given.post();
        queue.pop_front();
    }
    // Let every caller already queued go first, then carry on.
    void giveWay() {
        leave();
        join(rejoining_, false);
    }
    bool newCallWaiting() {
        platform::MutexLock lock(mutex_);
        return !entering_.empty();
    }
};

static Turnstile turnstile;

void enter() {
    turnstile.enter();
    errorDetail[0] = 0;
}

void leave() {
    turnstile.leave();
}

J2534_LONG finish(J2534_LONG status, const char *detail) {
    if (detail) {
        platform::copyText(errorDetail, sizeof(errorDetail), detail);
    }
    if (!status) {
        platform::copyText(lastError, sizeof(lastError), "No error");
    } else if (errorDetail[0]) {
        platform::format(lastError,
                         sizeof(lastError),
                         "0x%02" J2534_PRIX ": %s",
                         status,
                         errorDetail);
    } else {
        platform::format(lastError,
                         sizeof(lastError),
                         "J2534 04.04 error 0x%02" J2534_PRIX,
                         status);
    }
    return status;
}

static J2534_ULONG allocateId() {
    ++nextId;
    if (!nextId) {
        ++nextId;
    }
    return nextId;
}

static J2534_LONG translate(J2534_LONG status) {
    if (!status) {
        return STATUS_NOERROR;
    }
    backend.getLastError(errorDetail);
    if (status == ERR_DEVICE_NOT_CONNECTED) {
        disconnected = true;
    }
    switch (status) {
    case ERR_DEVICE_NOT_OPEN:
        return ERR_INVALID_DEVICE_ID;
    case ERR_NULL_REQUIRED:
    case ERR_IOCTL_PARAM_ID_NOT_SUPPORTED:
        return ERR_INVALID_IOCTL_VALUE;
    case ERR_FILTER_TYPE_NOT_SUPPORTED:
        return ERR_INVALID_FILTER_ID;
    case ERR_VOLTAGE_IN_USE:
    case ERR_PIN_IN_USE:
        return ERR_PIN_INVALID;
    case ERR_INIT_FAILED:
        return ERR_FAILED;
    case ERR_OPEN_FAILED:
        return ERR_DEVICE_NOT_CONNECTED;
    case ERR_BUFFER_TOO_SMALL:
    case ERR_INVALID_CHANNEL_DESCRIPTOR:
        return ERR_INVALID_MSG;
    case ERR_LOG_CHAN_NOT_ALLOWED:
    case ERR_SELECT_TYPE_NOT_SUPPORTED:
        return ERR_NOT_SUPPORTED;
    case ERR_CONCURRENT_API_CALL:
        return ERR_FAILED;
    default:
        if (static_cast<J2534_ULONG>(status) <= ERR_INVALID_DEVICE_ID) {
            return status;
        }
        return ERR_FAILED;
    }
}

static J2534_LONG findChannel(J2534_ULONG id, Channel *&channel) {
    if (!deviceId) {
        return ERR_INVALID_DEVICE_ID;
    }
    if (disconnected) {
        return ERR_DEVICE_NOT_CONNECTED;
    }
    std::map<J2534_ULONG, Channel>::iterator found = channels.find(id);
    if (found == channels.end()) {
        return ERR_INVALID_CHANNEL_ID;
    }
    channel = &found->second;
    native::PASSTHRU_MSG unused = {};
    J2534_ULONG count = 0;
    return translate(backend.readMsgs(channel->physical, &unused, &count, 0));
}

static bool endpointHasFilter(const Channel &channel, J2534_ULONG endpoint) {
    for (std::map<J2534_ULONG, Filter>::const_iterator entry = channel.filters.begin();
         entry != channel.filters.end();
         ++entry) {
        if (entry->second.endpoint == endpoint) {
            return true;
        }
    }
    return false;
}

static bool endpointNeededByTransmissions(const Channel &channel, J2534_ULONG endpoint) {
    for (std::map<J2534_ULONG, Transmission>::const_iterator entry = channel.transmissions.begin();
         entry != channel.transmissions.end();
         ++entry) {
        // Repeat receive conditions span every ISO-TP peer on the 04.04 channel.
        if (entry->second.endpoint == endpoint ||
            (channel.protocol == ISO15765 && entry->second.kind == TRANSMISSION_REPEAT)) {
            return true;
        }
    }
    return false;
}

static J2534_LONG releaseUnusedEndpoints(Channel &channel) {
    std::map<J2534_ULONG, IsoEndpoint>::iterator entry = channel.logicalEndpoints.begin();
    while (entry != channel.logicalEndpoints.end()) {
        if (endpointHasFilter(channel, entry->first) ||
            endpointNeededByTransmissions(channel, entry->first)) {
            ++entry;
            continue;
        }
        J2534_LONG status = translate(backend.logicalDisconnect(entry->first));
        if (status) {
            return status;
        }
        channel.logicalEndpoints.erase(entry++);
    }
    return STATUS_NOERROR;
}

static unsigned addressSize(const PASSTHRU_MSG &message) {
    if (message.TxFlags & ISO15765_ADDR_TYPE) {
        return 5;
    }
    return 4;
}

// The 04.04 mask is ANDed with each received identifier. A mask that selects every identifier bit
// matches one identifier, which a 05.00 logical channel can express. A partial mask matches several
// identifiers, and the 05.00 channel would match only the pattern, so it is refused. With extended
// addressing the byte after the identifier must also match exactly.
static bool identifierMaskIsExact(const PASSTHRU_MSG &mask) {
    J2534_ULONG identifierBits = (mask.TxFlags & CAN_29BIT_ID) ? 0x1fffffffUL : 0x7ffUL;
    J2534_ULONG selected = ((J2534_ULONG)mask.Data[0] << 24) | ((J2534_ULONG)mask.Data[1] << 16) |
                           ((J2534_ULONG)mask.Data[2] << 8) | mask.Data[3];
    if ((selected & identifierBits) != identifierBits) {
        return false;
    }
    return !(mask.TxFlags & ISO15765_ADDR_TYPE) || mask.Data[4] == 0xff;
}

static void encodeMessage(const PASSTHRU_MSG &message,
                          J2534_ULONG protocol,
                          J2534_ULONG handle,
                          native::PASSTHRU_MSG &output) {
    memset(&output, 0, sizeof(output));
    output.ProtocolID = protocol;
    output.MsgHandle = handle;
    output.TxFlags = message.TxFlags;
    output.DataLength = message.DataSize;
    output.DataBuffer = const_cast<unsigned char *>(message.Data);
    output.DataBufferSize = sizeof(message.Data);
}

static void enqueue(Channel &channel, const PASSTHRU_MSG &message) {
    J2534_ULONG bytes = message.DataSize + 24;
    if (channel.received.size() >= MAX_RX_MESSAGES || channel.receiveBytes + bytes > MAX_RX_BYTES) {
        channel.overflow = true;
        return;
    }
    channel.received.push_back(message);
    channel.receiveBytes += bytes;
}

static void transmitIndications(Channel &channel,
                                Transmission &transmission,
                                J2534_ULONG timestamp) {
    const PASSTHRU_MSG &original = transmission.message;
    if (channel.protocol == ISO15765) {
        PASSTHRU_MSG indication = {};
        indication.ProtocolID = ISO15765;
        indication.RxStatus = TX_MSG_TYPE | TX_INDICATION | (original.TxFlags & ADDRESS_FLAGS);
        indication.Timestamp = timestamp;
        indication.DataSize = addressSize(original);
        memcpy(indication.Data, original.Data, indication.DataSize);
        enqueue(channel, indication);
    }
    if (channel.loopback) {
        PASSTHRU_MSG echo = original;
        echo.RxStatus = TX_MSG_TYPE | (original.TxFlags & ADDRESS_FLAGS);
        echo.Timestamp = timestamp;
        echo.ExtraDataIndex = echo.DataSize;
        enqueue(channel, echo);
    }
}

static void receiveNative(Channel &channel,
                          J2534_ULONG endpoint,
                          const native::PASSTHRU_MSG &message) {
    if (message.RxStatus & BUFFER_OVERFLOW) {
        channel.overflow = true;
    }
    if (message.RxStatus & (TX_INDICATION_SUCCESS | TX_FAILED)) {
        std::map<J2534_ULONG, Transmission>::iterator found =
            channel.transmissions.find(message.MsgHandle);
        if (found == channel.transmissions.end()) {
            return;
        }
        Transmission &transmission = found->second;
        transmission.complete = true;
        transmission.failed = (message.RxStatus & TX_FAILED) != 0;
        if (!transmission.failed) {
            // 04.04 exposes ISO-TP TxDone before optional loopback, with the original CAN address.
            transmitIndications(channel, transmission, message.Timestamp);
        } else if (!transmission.waiting) {
            channel.receiveError = ERR_FAILED;
        }
        if (!transmission.waiting && transmission.kind == TRANSMISSION_ONCE) {
            channel.transmissions.erase(found);
        }
        return;
    }
    if (message.RxStatus & RX_ERROR) {
        channel.receiveError = ERR_FAILED;
        return;
    }
    if (message.RxStatus & TX_MSG_TYPE) {
        return;
    }
    if (channel.protocol == ISO15765 &&
        (message.ProtocolID != ISO15765_LOGICAL || !endpointHasFilter(channel, endpoint))) {
        return;
    }

    PASSTHRU_MSG received = {};
    received.ProtocolID = channel.protocol;
    received.RxStatus = message.RxStatus & 0x19f;
    received.Timestamp = message.Timestamp;
    received.DataSize = message.DataLength;
    received.ExtraDataIndex = message.ExtraDataIndex;
    if (received.RxStatus & (START_OF_MESSAGE | RX_BREAK)) {
        received.ExtraDataIndex = 0;
    }
    memcpy(received.Data, message.DataBuffer, received.DataSize);
    enqueue(channel, received);
}

static std::vector<J2534_ULONG> endpoints(const Channel &channel) {
    std::vector<J2534_ULONG> result;
    result.push_back(channel.physical);
    for (std::map<J2534_ULONG, IsoEndpoint>::const_iterator entry =
             channel.logicalEndpoints.begin();
         entry != channel.logicalEndpoints.end();
         ++entry) {
        result.push_back(entry->first);
    }
    return result;
}

static J2534_LONG readNative(Channel &channel, J2534_ULONG endpoint, bool &received) {
    received = false;
    unsigned char data[4128];
    native::PASSTHRU_MSG message = {};
    message.DataBuffer = data;
    message.DataBufferSize = sizeof(data);
    J2534_ULONG count = 1;
    J2534_LONG status = backend.readMsgs(endpoint, &message, &count, 0);
    if (status == ERR_BUFFER_EMPTY) {
        return STATUS_NOERROR;
    }
    if (status == ERR_BUFFER_OVERFLOW) {
        channel.overflow = true;
    } else if (status) {
        return translate(status);
    }
    if (count) {
        receiveNative(channel, endpoint, message);
        channel.lastReadEndpoint = endpoint;
        status = releaseUnusedEndpoints(channel);
        if (status) {
            return status;
        }
        received = endpoint == channel.physical || channel.logicalEndpoints.count(endpoint);
    }
    return STATUS_NOERROR;
}

static J2534_LONG pump(Channel &channel,
                       J2534_ULONG wantedMessages = 0,
                       uint32_t start = 0,
                       J2534_ULONG timeout = 0) {
    std::vector<J2534_ULONG> ready = endpoints(channel);
    if (ready.size() > 1) {
        native::SCHANNELSET set = {};
        set.ChannelCount = (J2534_ULONG)ready.size();
        set.ChannelList = &ready[0];
        J2534_LONG status = backend.select(&set, READABLE_TYPE, 0);
        if (status == ERR_BUFFER_EMPTY) {
            return STATUS_NOERROR;
        }
        if (status) {
            return translate(status);
        }
        ready.resize(set.ChannelCount);
    }

    // Resume after the last serviced endpoint when several ISO-TP peers are readable.
    std::vector<J2534_ULONG>::iterator previous =
        std::find(ready.begin(), ready.end(), channel.lastReadEndpoint);
    if (previous != ready.end()) {
        std::rotate(ready.begin(), previous + 1, ready.end());
    }
    for (size_t index = 0; index < ready.size(); ++index) {
        for (unsigned drained = 0; drained < 32; ++drained) {
            if (timeout && platform::milliseconds() - start >= timeout) {
                return STATUS_NOERROR;
            }
            bool received = false;
            J2534_LONG status = readNative(channel, ready[index], received);
            if (status) {
                return status;
            }
            if (wantedMessages && (channel.received.size() >= wantedMessages || channel.overflow ||
                                   channel.receiveError)) {
                return STATUS_NOERROR;
            }
            if (!wantedMessages && channel.transmissions.size() < MAX_TX_MESSAGES) {
                return STATUS_NOERROR;
            }
            if (!received) {
                break;
            }
        }
    }
    return STATUS_NOERROR;
}

// A call inside awaitReadable(), registered for its whole wait, including while it has
// given way, so that whoever holds the turn also waits for it.
struct Waiter {
    J2534_ULONG channel;
    std::vector<J2534_ULONG> endpoints;
    uint32_t deadline;
};
static std::list<Waiter *> waiters;

// One device wait for every waiting call: the union of their endpoints, until the
// earliest deadline. @p mine says whether what ended it was this call's own.
static J2534_LONG waitForAll(const Waiter &self, bool &mine) {
    uint32_t now = platform::milliseconds();
    uint32_t wait = self.deadline - now;
    std::vector<J2534_ULONG> list(self.endpoints);
    for (std::list<Waiter *>::const_iterator entry = waiters.begin(); entry != waiters.end();
         ++entry) {
        std::map<J2534_ULONG, Channel>::const_iterator channel = channels.find((*entry)->channel);
        if (*entry == &self || channel == channels.end()) {
            continue; // One whose channel went away finds out when its turn comes.
        }
        int32_t left = (int32_t)((*entry)->deadline - now);
        wait = std::min(wait, (uint32_t)std::max(left, 0));
        std::vector<J2534_ULONG> theirs = endpoints(channel->second);
        for (size_t i = 0; i < theirs.size(); ++i) {
            if (std::find(list.begin(), list.end(), theirs[i]) == list.end()) {
                list.push_back(theirs[i]);
            }
        }
    }
    mine = false;
    if (wait) {
        native::SCHANNELSET set = {};
        set.ChannelCount = (J2534_ULONG)list.size();
        set.ChannelThreshold = 1;
        set.ChannelList = &list[0];
        J2534_LONG status = backend.select(&set, READABLE_TYPE, wait);
        if (status && status != ERR_BUFFER_EMPTY && status != ERR_TIMEOUT) {
            mine = true;
            return translate(status);
        }
        for (J2534_ULONG i = 0; i < set.ChannelCount; ++i) {
            if (std::find(self.endpoints.begin(), self.endpoints.end(), list[i]) !=
                self.endpoints.end()) {
                mine = true;
            }
        }
    }
    if ((int32_t)(self.deadline - platform::milliseconds()) <= 0) {
        mine = true;
    }
    return STATUS_NOERROR;
}

// Sleep on the device until one of @p waiting has something to read or the timeout
// measured from @p start runs out. Replies, echoes and transmit completions all
// arrive as readable messages, so this is every wait the 04.04 API needs.
//
// Other threads may call meanwhile. A new call cuts the wait short and this one gives
// way to it; so does a wait that ended for another waiting call rather than this one.
// Either way this returns early, which every caller loops over, and once it has given
// way, @p channel may have been disconnected: then that is the result.
static J2534_LONG awaitReadable(J2534_ULONG channel,
                                const std::vector<J2534_ULONG> &waiting,
                                uint32_t start,
                                J2534_ULONG timeout) {
    if (platform::milliseconds() - start >= timeout) {
        return STATUS_NOERROR;
    }
    Waiter self = {channel, waiting, start + timeout};
    waiters.push_back(&self);
    J2534_LONG status = STATUS_NOERROR;
    bool mine = false;
    // Disarm before looking for a queued call: one queued already is seen here, and one
    // that queues later arms the wake again, ending the device wait below.
    backend.wake(false);
    if (!turnstile.newCallWaiting()) {
        status = waitForAll(self, mine);
    }
    if (!mine) {
        turnstile.giveWay();
        if (disconnected) {
            status = ERR_DEVICE_NOT_CONNECTED;
        } else if (!channels.count(channel)) {
            status = ERR_INVALID_CHANNEL_ID;
        }
    }
    waiters.remove(&self);
    return status;
}

static J2534_LONG checkTransmissionCapacity(Channel &channel) {
    if (channel.transmissions.size() < MAX_TX_MESSAGES) {
        return STATUS_NOERROR;
    }
    J2534_LONG status = pump(channel);
    if (status) {
        return status;
    }
    return channel.transmissions.size() < MAX_TX_MESSAGES ? STATUS_NOERROR : ERR_BUFFER_FULL;
}

J2534_LONG PassThruOpen(void *, J2534_ULONG *output) {
    if (!output) {
        return ERR_NULL_PARAMETER;
    }
    if (deviceId) {
        if (disconnected) {
            return ERR_DEVICE_NOT_CONNECTED;
        }
        return ERR_DEVICE_IN_USE;
    }
    backend.load(legacyAnchor);
    diagnostics::traceStep("legacy backend loaded");
    J2534_ULONG opened = 0;
    J2534_LONG nativeStatus = backend.open("J2534-1:", &opened);
    diagnostics::traceStep("legacy native open returned status=%u", (unsigned)nativeStatus);
    J2534_LONG status = translate(nativeStatus);
    if (status) {
        backend.unload();
        return status;
    }
    disconnected = false;
    nativeDeviceId = opened;
    deviceId = allocateId();
    diagnostics::traceStep("legacy open complete id=%u native=%u",
                           (unsigned)deviceId,
                           (unsigned)nativeDeviceId);
    *output = deviceId;
    return STATUS_NOERROR;
}

J2534_LONG PassThruClose(J2534_ULONG id) {
    if (!deviceId || id != deviceId) {
        return ERR_INVALID_DEVICE_ID;
    }
    J2534_LONG status = translate(backend.close(nativeDeviceId));
    if (status && status != ERR_DEVICE_NOT_CONNECTED) {
        return status;
    }
    channels.clear();
    deviceId = 0;
    nativeDeviceId = 0;
    disconnected = false;
    backend.unload();
    return status;
}

J2534_LONG PassThruConnect(J2534_ULONG id,
                           J2534_ULONG protocol,
                           J2534_ULONG flags,
                           J2534_ULONG baudrate,
                           J2534_ULONG *output) {
    if (!deviceId || id != deviceId) {
        return ERR_INVALID_DEVICE_ID;
    }
    if (!output) {
        return ERR_NULL_PARAMETER;
    }
    J2534_ULONG nativeProtocol = protocol;
    J2534_ULONG pins[2] = {};
    J2534_ULONG pinCount = 1;
    switch (protocol) {
    case CAN:
    case ISO15765:
        nativeProtocol = CAN;
        pins[0] = 6;
        pins[1] = 14;
        pinCount = 2;
        break;
    case J1850PWM:
        pins[0] = 2;
        pins[1] = 10;
        pinCount = 2;
        break;
    case J1850VPW:
        pins[0] = 2;
        break;
    case ISO9141:
    case ISO14230:
        pins[0] = 7;
        if (!(flags & ISO9141_K_LINE_ONLY)) {
            pins[1] = 15;
            pinCount = 2;
        }
        break;
    default:
        return ERR_INVALID_PROTOCOL_ID;
    }

    native::RESOURCE_STRUCT resources = {1, pinCount, pins};
    J2534_ULONG physical = 0;
    J2534_LONG result =
        backend.connect(nativeDeviceId, nativeProtocol, flags, baudrate, resources, &physical);
    if (result == ERR_RESOURCE_CONFLICT) {
        return ERR_INVALID_PROTOCOL_ID;
    }
    if (result) {
        return translate(result);
    }

    Channel channel;
    channel.physical = physical;
    channel.protocol = protocol;
    channel.flags = flags;
    channel.baudrate = baudrate;
    J2534_ULONG handle = allocateId();
    channels[handle] = channel;
    *output = handle;
    return STATUS_NOERROR;
}

J2534_LONG PassThruDisconnect(J2534_ULONG id) {
    Channel *channel = NULL;
    J2534_LONG status = findChannel(id, channel);
    if (status) {
        return status;
    }
    status = translate(backend.disconnect(channel->physical));
    if (!status) {
        channels.erase(id);
    }
    return status;
}

static J2534_LONG validateMessage(const Channel &channel, const PASSTHRU_MSG &message) {
    if (message.ProtocolID != channel.protocol) {
        return ERR_MSG_PROTOCOL_ID;
    }
    if (!message.DataSize || message.DataSize > sizeof(message.Data)) {
        return ERR_INVALID_MSG;
    }
    if (channel.protocol == CAN || channel.protocol == ISO15765) {
        if (message.DataSize < 4) {
            return ERR_INVALID_MSG;
        }
        J2534_ULONG allowed = CAN_29BIT_ID;
        if (channel.protocol == ISO15765) {
            allowed |= ISO15765_ADDR_TYPE | ISO15765_FRAME_PAD;
            if (message.DataSize <= addressSize(message) ||
                message.DataSize > addressSize(message) + 4095) {
                return ERR_INVALID_MSG;
            }
        } else if (message.DataSize > 12) {
            return ERR_INVALID_MSG;
        }
        if (message.TxFlags & ~allowed) {
            return ERR_INVALID_FLAGS;
        }
        if (!(channel.flags & CAN_ID_BOTH) && ((message.TxFlags ^ channel.flags) & CAN_29BIT_ID)) {
            return ERR_INVALID_MSG;
        }
    }
    return STATUS_NOERROR;
}

static J2534_LONG routeMessage(Channel &channel,
                               const PASSTHRU_MSG &message,
                               J2534_ULONG handle,
                               native::PASSTHRU_MSG &nativeMessage,
                               unsigned char *singleFrame,
                               J2534_ULONG &endpoint) {
    J2534_LONG status = validateMessage(channel, message);
    if (status) {
        return status;
    }
    endpoint = channel.physical;
    encodeMessage(message, channel.protocol, handle, nativeMessage);
    if (channel.protocol != ISO15765) {
        return STATUS_NOERROR;
    }

    for (std::map<J2534_ULONG, Filter>::const_iterator entry = channel.filters.begin();
         entry != channel.filters.end();
         ++entry) {
        const Filter &filter = entry->second;
        if (filter.type == FLOW_CONTROL_FILTER &&
            (filter.flow.TxFlags & ADDRESS_FLAGS) == (message.TxFlags & ADDRESS_FLAGS) &&
            !memcmp(filter.flow.Data, message.Data, addressSize(message))) {
            endpoint = filter.endpoint;
            nativeMessage.ProtocolID = ISO15765_LOGICAL;
            return STATUS_NOERROR;
        }
    }

    unsigned headerBytes = addressSize(message);
    unsigned payloadBytes = message.DataSize - headerBytes;
    unsigned maximumPayload = 11 - headerBytes;
    if (payloadBytes > maximumPayload) {
        return ERR_NO_FLOW_CONTROL;
    }

    // 04.04 permits an unfiltered single-frame transmission, including functional requests.
    memset(singleFrame, 0, 12);
    memcpy(singleFrame, message.Data, headerBytes);
    singleFrame[headerBytes] = (unsigned char)payloadBytes;
    memcpy(singleFrame + headerBytes + 1, message.Data + headerBytes, payloadBytes);
    nativeMessage.ProtocolID = CAN;
    nativeMessage.TxFlags = message.TxFlags & CAN_29BIT_ID;
    nativeMessage.DataBuffer = singleFrame;
    nativeMessage.DataBufferSize = 12;
    nativeMessage.DataLength = headerBytes + 1 + payloadBytes;
    if (message.TxFlags & ISO15765_FRAME_PAD) {
        nativeMessage.DataLength = 12;
    }
    return STATUS_NOERROR;
}

J2534_LONG PassThruWriteMsgs(J2534_ULONG id,
                             PASSTHRU_MSG *messages,
                             J2534_ULONG *count,
                             J2534_ULONG timeout) {
    if (!count) {
        return ERR_NULL_PARAMETER;
    }
    J2534_ULONG requested = *count;
    *count = 0;
    Channel *channel = NULL;
    J2534_LONG status = findChannel(id, channel);
    if (status) {
        return status;
    }
    if (!messages) {
        return ERR_NULL_PARAMETER;
    }
    if (requested > 0xffffffffUL / sizeof(PASSTHRU_MSG)) {
        return ERR_EXCEEDED_LIMIT;
    }
    uint32_t start = platform::milliseconds();
    for (J2534_ULONG index = 0; index < requested; ++index) {
        J2534_ULONG token = allocateId();
        native::PASSTHRU_MSG encoded;
        unsigned char singleFrame[12];
        J2534_ULONG endpoint = 0;
        status = routeMessage(*channel, messages[index], token, encoded, singleFrame, endpoint);
        if (status) {
            return status;
        }

        status = checkTransmissionCapacity(*channel);
        if (status) {
            return status;
        }
        Transmission transmission;
        transmission.message = messages[index];
        transmission.endpoint = endpoint;
        transmission.waiting = timeout != 0;
        channel->transmissions[token] = transmission;
        for (bool pumped = false;;) {
            J2534_ULONG queued = 1;
            status = backend.queueMsgs(endpoint, &encoded, &queued);
            if (status != ERR_BUFFER_FULL || !timeout) {
                break;
            }
            if (platform::milliseconds() - start >= timeout) {
                channel->transmissions.erase(token);
                return ERR_TIMEOUT;
            }
            // Pump, then try again before sleeping: the pump may have taken the very
            // completion that freed the queue. One arriving later stays readable.
            if (!pumped) {
                status = pump(*channel, 0, start, timeout);
            } else {
                status = awaitReadable(id, std::vector<J2534_ULONG>(1, endpoint), start, timeout);
            }
            if (status) {
                // Another thread may have disconnected the channel while this one waited.
                if (channels.count(id)) {
                    channel->transmissions.erase(token);
                }
                return status;
            }
            pumped = !pumped;
        }
        if (status) {
            channel->transmissions.erase(token);
            return translate(status);
        }
        if (!timeout) {
            *count += 1;
            continue;
        }

        // Count a blocking write only after firmware reports confirmed transmission.
        for (;;) {
            bool received = false;
            status = readNative(*channel, endpoint, received);
            std::map<J2534_ULONG, Transmission>::iterator found =
                channel->transmissions.find(token);
            if (found == channel->transmissions.end()) {
                // Another thread cleared the transmit queue while this one waited.
                return ERR_FAILED;
            }
            Transmission &pending = found->second;
            if (status) {
                pending.waiting = false;
                return status;
            }
            if (pending.complete) {
                bool failed = pending.failed;
                channel->transmissions.erase(token);
                if (failed) {
                    return ERR_FAILED;
                }
                *count += 1;
                break;
            }
            if (platform::milliseconds() - start >= timeout) {
                pending.waiting = false;
                return ERR_TIMEOUT;
            }
            if (!received) {
                status = awaitReadable(id, std::vector<J2534_ULONG>(1, endpoint), start, timeout);
                if (status) {
                    // The channel, and with it this transmission, may be gone by now.
                    if (channels.count(id)) {
                        std::map<J2534_ULONG, Transmission>::iterator left =
                            channel->transmissions.find(token);
                        if (left != channel->transmissions.end()) {
                            left->second.waiting = false;
                        }
                    }
                    return status;
                }
            }
        }
        if (*count < requested && platform::milliseconds() - start >= timeout) {
            return ERR_TIMEOUT;
        }
    }
    return STATUS_NOERROR;
}

J2534_LONG PassThruReadMsgs(J2534_ULONG id,
                            PASSTHRU_MSG *messages,
                            J2534_ULONG *count,
                            J2534_ULONG timeout) {
    if (!count) {
        return ERR_NULL_PARAMETER;
    }
    J2534_ULONG requested = *count;
    *count = 0;
    Channel *channel = NULL;
    J2534_LONG status = findChannel(id, channel);
    if (status) {
        return status;
    }
    if (!messages) {
        return ERR_NULL_PARAMETER;
    }
    if (requested > 0xffffffffUL / sizeof(PASSTHRU_MSG)) {
        return ERR_EXCEEDED_LIMIT;
    }
    if (!requested) {
        return STATUS_NOERROR;
    }

    uint32_t start = platform::milliseconds();
    bool pumped = false;
    for (;;) {
        while (*count < requested && !channel->received.empty()) {
            messages[*count] = channel->received.front();
            channel->receiveBytes -= channel->received.front().DataSize + 24;
            channel->received.pop_front();
            *count += 1;
        }
        if (channel->overflow) {
            channel->overflow = false;
            return ERR_BUFFER_OVERFLOW;
        }
        if (channel->receiveError) {
            status = channel->receiveError;
            channel->receiveError = 0;
            return status;
        }
        if (*count == requested) {
            return STATUS_NOERROR;
        }
        if (pumped && (!timeout || platform::milliseconds() - start >= timeout)) {
            if (!*count) {
                return ERR_BUFFER_EMPTY;
            }
            if (timeout) {
                return ERR_TIMEOUT;
            }
            return STATUS_NOERROR;
        }
        status = pump(*channel, requested - *count, start, timeout);
        if (status) {
            return status;
        }
        pumped = true;
        if (timeout && channel->received.empty() && !channel->overflow && !channel->receiveError) {
            status = awaitReadable(id, endpoints(*channel), start, timeout);
            if (status) {
                return status;
            }
        }
    }
}

static J2534_LONG setNativeConfig(J2534_ULONG endpoint, J2534_ULONG parameter, J2534_ULONG value) {
    native::SCONFIG config = {parameter, value};
    native::SCONFIG_LIST list = {1, &config};
    return translate(backend.ioctl(endpoint, SET_CONFIG, &list, NULL));
}

// Opens the firmware's ISO-TP child for a flow-control filter and applies the channel's
// ISO-TP settings to it. Used both when the filter is added and when a retime reopens it.
static J2534_LONG connectEndpoint(Channel &channel, const IsoEndpoint &endpoint, J2534_ULONG &id) {
    native::ISO15765_CHANNEL_DESCRIPTOR descriptor = {};
    descriptor.LocalTxFlags = endpoint.pattern.TxFlags & ADDRESS_FLAGS;
    descriptor.RemoteTxFlags = endpoint.flow.TxFlags;
    memcpy(descriptor.LocalAddress, endpoint.pattern.Data, endpoint.pattern.DataSize);
    memcpy(descriptor.RemoteAddress, endpoint.flow.Data, endpoint.flow.DataSize);
    J2534_LONG status =
        translate(backend.logicalConnect(channel.physical, ISO15765_LOGICAL, 0, &descriptor, &id));
    if (status) {
        return status;
    }
    for (std::map<J2534_ULONG, J2534_ULONG>::const_iterator config = channel.isoConfig.begin();
         config != channel.isoConfig.end();
         ++config) {
        status = setNativeConfig(id, config->first, config->second);
        if (status) {
            backend.logicalDisconnect(id);
            return status;
        }
    }
    return STATUS_NOERROR;
}

static J2534_LONG drainEndpoint(Channel &channel, J2534_ULONG endpoint) {
    for (J2534_ULONG count = 0; count < MAX_RX_MESSAGES; ++count) {
        bool received = false;
        J2534_LONG status = readNative(channel, endpoint, received);
        if (status || !received) {
            return status;
        }
        if (channel.overflow) {
            return STATUS_NOERROR;
        }
    }
    channel.overflow = true;
    return STATUS_NOERROR;
}

// A transmission on a logical endpoint holds native state that the endpoint's
// disconnect destroys, and a one-shot write still in flight has not finished. Either one
// refuses the retime before anything is changed. Periodic and repeat messages on the
// physical channel live in firmware scheduler state that a retime keeps.
static bool transmissionsBlockRetime(const Channel &channel) {
    for (std::map<J2534_ULONG, Transmission>::const_iterator entry = channel.transmissions.begin();
         entry != channel.transmissions.end();
         ++entry) {
        bool logical = entry->second.endpoint != channel.physical;
        if (entry->second.kind == TRANSMISSION_ONCE ? !entry->second.complete : logical) {
            return true;
        }
    }
    return false;
}

// The firmware refuses a CAN rate change while logical channels are open, and the
// flow-control filters' ISO-TP endpoints are such channels. So the endpoints come down
// for the change and each one that is not open is reopened afterwards under a new native
// id, with its filters and ISO-TP settings carried over. A rate the firmware refuses
// leaves the old rate in place and the endpoints are reopened on it.
static J2534_LONG retimeCan(Channel &channel, J2534_ULONG rate) {
    if (transmissionsBlockRetime(channel)) {
        return ERR_CHANNEL_IN_USE;
    }
    std::map<J2534_ULONG, IsoEndpoint> saved = channel.logicalEndpoints;
    J2534_LONG status = STATUS_NOERROR;
    for (std::map<J2534_ULONG, IsoEndpoint>::const_iterator entry = saved.begin();
         entry != saved.end();
         ++entry) {
        status = drainEndpoint(channel, entry->first);
        if (!status) {
            status = translate(backend.logicalDisconnect(entry->first));
        }
        if (status) {
            break;
        }
        if (channel.lastReadEndpoint == entry->first) {
            channel.lastReadEndpoint = 0;
        }
        channel.logicalEndpoints.erase(entry->first);
    }
    if (!status) {
        native::SCONFIG config = {DATA_RATE, rate};
        native::SCONFIG_LIST list = {1, &config};
        status = translate(backend.ioctl(channel.physical, SET_CONFIG, &list, NULL));
        if (!status) {
            channel.baudrate = rate;
        }
    }
    // Reopen whatever is closed, whatever the retime returned, so the filters survive a
    // refused rate. Endpoints that stayed open were never closed and are skipped.
    for (std::map<J2534_ULONG, IsoEndpoint>::const_iterator entry = saved.begin();
         entry != saved.end();
         ++entry) {
        if (channel.logicalEndpoints.count(entry->first)) {
            continue;
        }
        J2534_ULONG replacement = 0;
        J2534_LONG restored = connectEndpoint(channel, entry->second, replacement);
        if (restored) {
            // A filter that cannot be reopened is removed rather than left pointing at a
            // dead endpoint, so the client sees it as gone and must add it again.
            for (std::map<J2534_ULONG, Filter>::iterator filter = channel.filters.begin();
                 filter != channel.filters.end();) {
                if (filter->second.endpoint == entry->first) {
                    channel.filters.erase(filter++);
                } else {
                    ++filter;
                }
            }
            if (!status) {
                status = restored;
            }
            continue;
        }
        channel.logicalEndpoints[replacement] = entry->second;
        for (std::map<J2534_ULONG, Filter>::iterator filter = channel.filters.begin();
             filter != channel.filters.end();
             ++filter) {
            if (filter->second.endpoint == entry->first) {
                filter->second.endpoint = replacement;
            }
        }
    }
    return status;
}

J2534_LONG PassThruStartMsgFilter(J2534_ULONG id,
                                  J2534_ULONG type,
                                  PASSTHRU_MSG *mask,
                                  PASSTHRU_MSG *pattern,
                                  PASSTHRU_MSG *flow,
                                  J2534_ULONG *output) {
    Channel *channel = NULL;
    J2534_LONG status = findChannel(id, channel);
    if (status) {
        return status;
    }
    if (!mask || !pattern || !output) {
        return ERR_NULL_PARAMETER;
    }
    if (mask->ProtocolID != channel->protocol || pattern->ProtocolID != channel->protocol) {
        return ERR_MSG_PROTOCOL_ID;
    }
    if (!mask->DataSize || mask->DataSize > 12 || mask->DataSize != pattern->DataSize ||
        mask->TxFlags != pattern->TxFlags) {
        return ERR_INVALID_MSG;
    }

    Filter filter = {};
    filter.type = type;
    filter.pattern = *pattern;
    if (channel->protocol != ISO15765) {
        if (type != PASS_FILTER && type != BLOCK_FILTER) {
            return ERR_INVALID_FILTER_ID;
        }
        native::PASSTHRU_MSG nativeMask;
        native::PASSTHRU_MSG nativePattern;
        encodeMessage(*mask, channel->protocol, 0, nativeMask);
        encodeMessage(*pattern, channel->protocol, 0, nativePattern);
        if (channel->protocol == ISO9141 || channel->protocol == ISO14230) {
            nativeMask.TxFlags &= ~WAIT_P3_MIN_ONLY;
            nativePattern.TxFlags &= ~WAIT_P3_MIN_ONLY;
        }
        filter.endpoint = channel->physical;
        status = translate(backend.startMsgFilter(channel->physical,
                                                  type,
                                                  &nativeMask,
                                                  &nativePattern,
                                                  &filter.nativeId));
    } else {
        if (type != FLOW_CONTROL_FILTER) {
            return ERR_INVALID_FILTER_ID;
        }
        if (!flow) {
            return ERR_NULL_PARAMETER;
        }
        if (flow->ProtocolID != ISO15765) {
            return ERR_MSG_PROTOCOL_ID;
        }
        if (flow->DataSize != mask->DataSize || flow->TxFlags != mask->TxFlags ||
            mask->DataSize != addressSize(*mask)) {
            return ERR_INVALID_MSG;
        }
        if (mask->TxFlags & ~(ADDRESS_FLAGS | ISO15765_FRAME_PAD)) {
            return ERR_INVALID_FLAGS;
        }
        if (!identifierMaskIsExact(*mask)) {
            return ERR_NOT_SUPPORTED;
        }
        for (std::map<J2534_ULONG, Filter>::const_iterator entry = channel->filters.begin();
             entry != channel->filters.end();
             ++entry) {
            const Filter &existing = entry->second;
            if ((existing.flow.TxFlags & ADDRESS_FLAGS) != (flow->TxFlags & ADDRESS_FLAGS)) {
                continue;
            }
            unsigned length = addressSize(*flow);
            if (!memcmp(existing.pattern.Data, pattern->Data, length) ||
                !memcmp(existing.flow.Data, flow->Data, length) ||
                !memcmp(existing.pattern.Data, flow->Data, length) ||
                !memcmp(existing.flow.Data, pattern->Data, length)) {
                return ERR_NOT_UNIQUE;
            }
        }

        status = releaseUnusedEndpoints(*channel);
        if (status) {
            return status;
        }
        unsigned length = addressSize(*flow);
        for (std::map<J2534_ULONG, IsoEndpoint>::const_iterator entry =
                 channel->logicalEndpoints.begin();
             entry != channel->logicalEndpoints.end();
             ++entry) {
            const IsoEndpoint &existing = entry->second;
            if ((existing.flow.TxFlags & ADDRESS_FLAGS) != (flow->TxFlags & ADDRESS_FLAGS)) {
                continue;
            }
            bool same = existing.flow.TxFlags == flow->TxFlags &&
                        existing.pattern.TxFlags == pattern->TxFlags &&
                        !memcmp(existing.flow.Data, flow->Data, length) &&
                        !memcmp(existing.pattern.Data, pattern->Data, length);
            if (same) {
                filter.endpoint = entry->first;
                break;
            }
            if (!memcmp(existing.pattern.Data, pattern->Data, length) ||
                !memcmp(existing.flow.Data, flow->Data, length) ||
                !memcmp(existing.pattern.Data, flow->Data, length) ||
                !memcmp(existing.flow.Data, pattern->Data, length)) {
                return ERR_NOT_UNIQUE;
            }
        }
        if (filter.endpoint) {
            // Frames received while no application filter existed must stay hidden.
            status = translate(backend.ioctl(filter.endpoint, CLEAR_RX_BUFFER, NULL, NULL));
            if (status) {
                return status;
            }
        } else {
            IsoEndpoint endpoint = {*pattern, *flow};
            status = connectEndpoint(*channel, endpoint, filter.endpoint);
            if (status) {
                return status;
            }
            channel->logicalEndpoints[filter.endpoint] = endpoint;
        }
        filter.flow = *flow;
    }
    if (status) {
        return status;
    }
    J2534_ULONG handle = allocateId();
    channel->filters[handle] = filter;
    *output = handle;
    return STATUS_NOERROR;
}

J2534_LONG PassThruStopMsgFilter(J2534_ULONG id, J2534_ULONG filterId) {
    Channel *channel = NULL;
    J2534_LONG status = findChannel(id, channel);
    if (status) {
        return status;
    }
    std::map<J2534_ULONG, Filter>::iterator found = channel->filters.find(filterId);
    if (found == channel->filters.end()) {
        return ERR_INVALID_FILTER_ID;
    }
    Filter &filter = found->second;
    if (filter.type == FLOW_CONTROL_FILTER) {
        status = drainEndpoint(*channel, filter.endpoint);
        if (status) {
            return status;
        }
        if (!endpointNeededByTransmissions(*channel, filter.endpoint)) {
            status = translate(backend.logicalDisconnect(filter.endpoint));
            if (!status) {
                channel->logicalEndpoints.erase(filter.endpoint);
            }
        }
    } else {
        status = translate(backend.stopMsgFilter(channel->physical, filter.nativeId));
    }
    if (!status) {
        channel->filters.erase(found);
    }
    return status;
}

J2534_LONG PassThruStartPeriodicMsg(J2534_ULONG id,
                                    PASSTHRU_MSG *message,
                                    J2534_ULONG *output,
                                    J2534_ULONG interval) {
    Channel *channel = NULL;
    J2534_LONG status = findChannel(id, channel);
    if (status) {
        return status;
    }
    if (!message || !output) {
        return ERR_NULL_PARAMETER;
    }
    if (channel->protocol == ISO15765 && message->DataSize > 11) {
        return ERR_INVALID_MSG;
    }
    J2534_ULONG token = allocateId();
    J2534_ULONG endpoint = 0;
    native::PASSTHRU_MSG encoded;
    unsigned char singleFrame[12];
    status = routeMessage(*channel, *message, token, encoded, singleFrame, endpoint);
    if (status) {
        return status;
    }
    status = checkTransmissionCapacity(*channel);
    if (status) {
        return status;
    }
    Transmission transmission;
    transmission.message = *message;
    transmission.endpoint = endpoint;
    transmission.kind = TRANSMISSION_PERIODIC;
    status =
        translate(backend.startPeriodicMsg(endpoint, &encoded, &transmission.nativeId, interval));
    if (status) {
        return status;
    }
    channel->transmissions[token] = transmission;
    *output = token;
    return STATUS_NOERROR;
}

J2534_LONG PassThruStopPeriodicMsg(J2534_ULONG id, J2534_ULONG messageId) {
    Channel *channel = NULL;
    J2534_LONG status = findChannel(id, channel);
    if (status) {
        return status;
    }
    std::map<J2534_ULONG, Transmission>::iterator found = channel->transmissions.find(messageId);
    if (found == channel->transmissions.end() || found->second.kind != TRANSMISSION_PERIODIC) {
        return ERR_INVALID_MSG_ID;
    }
    status = translate(backend.stopPeriodicMsg(found->second.endpoint, found->second.nativeId));
    if (!status) {
        channel->transmissions.erase(found);
        status = releaseUnusedEndpoints(*channel);
    }
    return status;
}

J2534_LONG PassThruSetProgrammingVoltage(J2534_ULONG id, J2534_ULONG pin, J2534_ULONG voltage) {
    if (!deviceId || id != deviceId) {
        return ERR_INVALID_DEVICE_ID;
    }
    native::RESOURCE_STRUCT resources = {1, 1, &pin};
    return translate(backend.setProgrammingVoltage(nativeDeviceId, resources, voltage));
}

J2534_LONG PassThruReadVersion(J2534_ULONG id, char *firmware, char *dll, char *api) {
    if (!firmware || !dll || !api) {
        return ERR_NULL_PARAMETER;
    }
    firmware[0] = 0;
    platform::copyText(dll, 80, "OpenDIAG " OPENDIAG_VERSION_TAG);
    platform::copyText(api, 80, "04.04");
    if (!deviceId || id != deviceId) {
        return ERR_INVALID_DEVICE_ID;
    }
    char backendDll[80];
    char backendApi[80];
    return translate(backend.readVersion(nativeDeviceId, firmware, backendDll, backendApi));
}

J2534_LONG PassThruGetLastError(char *description) {
    if (!description) {
        return ERR_NULL_PARAMETER;
    }
    platform::copyText(description, 80, lastError);
    return STATUS_NOERROR;
}

static J2534_LONG configurationIoctl(Channel &channel, J2534_ULONG id, void *input) {
    if (!input) {
        return ERR_NULL_PARAMETER;
    }
    SCONFIG_LIST &list = *(SCONFIG_LIST *)input;
    if (list.NumOfParams && !list.ConfigPtr) {
        return ERR_NULL_PARAMETER;
    }
    for (J2534_ULONG index = 0; index < list.NumOfParams; ++index) {
        SCONFIG &config = list.ConfigPtr[index];
        if (config.Parameter == LOOPBACK) {
            if (id == SET_CONFIG) {
                if (config.Value > 1) {
                    return ERR_INVALID_IOCTL_VALUE;
                }
                channel.loopback = config.Value != 0;
            } else {
                config.Value = channel.loopback ? 1 : 0;
            }
            continue;
        }
        if (config.Parameter == J1962_PINS) {
            J2534_ULONG pins = 0;
            if (channel.protocol == CAN || channel.protocol == ISO15765) {
                pins = 0x060e;
            } else if (channel.protocol == J1850PWM) {
                pins = 0x020a;
            } else if (channel.protocol == J1850VPW) {
                pins = 0x0200;
            } else {
                pins = (channel.flags & ISO9141_K_LINE_ONLY) ? 0x0700 : 0x070f;
            }
            if (id == SET_CONFIG && config.Value != pins) {
                return ERR_NOT_SUPPORTED;
            }
            config.Value = pins;
            continue;
        }
        if (id == SET_CONFIG && config.Parameter == DATA_RATE &&
            (channel.protocol == CAN || channel.protocol == ISO15765)) {
            J2534_LONG status = retimeCan(channel, config.Value);
            if (status) {
                return status;
            }
            continue;
        }
        if (channel.protocol == ISO15765) {
            std::map<J2534_ULONG, J2534_ULONG>::iterator cached =
                channel.isoConfig.find(config.Parameter);
            if (cached != channel.isoConfig.end()) {
                if (id == GET_CONFIG) {
                    config.Value = cached->second;
                    continue;
                }
                if (config.Value > 255 ||
                    (config.Parameter == ISO15765_STMIN && config.Value > 0x7f &&
                     (config.Value < 0xf1 || config.Value > 0xf9))) {
                    return ERR_INVALID_IOCTL_VALUE;
                }
                for (std::map<J2534_ULONG, IsoEndpoint>::const_iterator endpoint =
                         channel.logicalEndpoints.begin();
                     endpoint != channel.logicalEndpoints.end();
                     ++endpoint) {
                    J2534_LONG status =
                        setNativeConfig(endpoint->first, config.Parameter, config.Value);
                    if (status) {
                        return status;
                    }
                }
                cached->second = config.Value;
                continue;
            }
            if (config.Parameter == BS_TX || config.Parameter == STMIN_TX) {
                if (id == SET_CONFIG && config.Value != 0xffff) {
                    return ERR_NOT_SUPPORTED;
                }
                config.Value = 0xffff;
                continue;
            }
            if (config.Parameter != DATA_RATE) {
                return ERR_INVALID_IOCTL_VALUE;
            }
        }
        native::SCONFIG translated = {config.Parameter, config.Value};
        native::SCONFIG_LIST nativeList = {1, &translated};
        J2534_LONG status = translate(backend.ioctl(channel.physical, id, &nativeList, NULL));
        if (status) {
            return status;
        }
        if (id == GET_CONFIG) {
            config.Value = translated.Value;
        }
    }
    return STATUS_NOERROR;
}

static J2534_LONG clearIoctl(J2534_ULONG id, Channel &channel, J2534_ULONG operation) {
    if (operation == CLEAR_MSG_FILTERS) {
        while (!channel.filters.empty()) {
            J2534_LONG status = PassThruStopMsgFilter(id, channel.filters.begin()->first);
            if (status) {
                return status;
            }
        }
        return STATUS_NOERROR;
    }
    std::vector<J2534_ULONG> targets = endpoints(channel);
    for (size_t index = 0; index < targets.size(); ++index) {
        J2534_LONG status = translate(backend.ioctl(targets[index], operation, NULL, NULL));
        if (status) {
            return status;
        }
    }
    if (operation == CLEAR_RX_BUFFER) {
        channel.received.clear();
        channel.receiveBytes = 0;
        channel.overflow = false;
        channel.receiveError = 0;
    }
    if (operation == CLEAR_TX_BUFFER || operation == CLEAR_PERIODIC_MSGS) {
        std::map<J2534_ULONG, Transmission>::iterator entry = channel.transmissions.begin();
        while (entry != channel.transmissions.end()) {
            TransmissionKind kind = entry->second.kind;
            bool remove = (operation == CLEAR_PERIODIC_MSGS && kind == TRANSMISSION_PERIODIC) ||
                          (operation == CLEAR_TX_BUFFER && kind == TRANSMISSION_ONCE);
            if (remove) {
                std::map<J2534_ULONG, Transmission>::iterator removed = entry;
                ++entry;
                channel.transmissions.erase(removed);
            } else {
                ++entry;
            }
        }
    }
    return releaseUnusedEndpoints(channel);
}

static J2534_LONG discoveryIoctl(J2534_ULONG target,
                                 J2534_ULONG operation,
                                 void *input,
                                 void *output) {
    if (target != deviceId) {
        return ERR_INVALID_DEVICE_ID;
    }
    if (!output || (operation == GET_PROTOCOL_INFO && !input)) {
        return ERR_NULL_PARAMETER;
    }
    if (operation == GET_DEVICE_INFO && input) {
        return ERR_INVALID_IOCTL_VALUE;
    }
    SPARAM_LIST &source = *(SPARAM_LIST *)output;
    if (source.NumOfParams && !source.ParamPtr) {
        return ERR_NULL_PARAMETER;
    }
    std::vector<native::SPARAM> parameters(source.NumOfParams);
    for (J2534_ULONG index = 0; index < source.NumOfParams; ++index) {
        parameters[index].Parameter = source.ParamPtr[index].Parameter;
        parameters[index].Value =
            operation == GET_DEVICE_INFO ? ENTIRE_DEVICE : source.ParamPtr[index].Value;
    }
    native::SPARAM_LIST list = {source.NumOfParams, parameters.empty() ? NULL : &parameters[0]};
    J2534_ULONG protocol = input ? *(J2534_ULONG *)input : 0;
    if (protocol == ISO15765) {
        protocol = ISO15765_LOGICAL;
    }
    J2534_LONG status =
        translate(backend.ioctl(nativeDeviceId, operation, input ? &protocol : NULL, &list));
    if (!status) {
        for (J2534_ULONG index = 0; index < source.NumOfParams; ++index) {
            SPARAM &parameter = source.ParamPtr[index];
            parameter.Supported = parameters[index].Supported;
            if (parameter.Supported) {
                parameter.Value = operation == GET_DEVICE_INFO ? 1 : parameters[index].Value;
            }
            if (operation == GET_DEVICE_INFO && parameter.Parameter == ISO15765_SUPPORTED) {
                J2534_ULONG logical = ISO15765_LOGICAL;
                native::SPARAM capability = {MAX_REPEAT_MESSAGING, 0, 0};
                native::SPARAM_LIST logicalList = {1, &capability};
                J2534_LONG logicalStatus = translate(
                    backend.ioctl(nativeDeviceId, GET_PROTOCOL_INFO, &logical, &logicalList));
                if (logicalStatus && logicalStatus != ERR_INVALID_PROTOCOL_ID) {
                    return logicalStatus;
                }
                parameter.Supported = 1;
                parameter.Value = logicalStatus ? 0 : 1;
            }
        }
    }
    return status;
}

static J2534_LONG repeatIoctl(Channel &channel, J2534_ULONG operation, void *input, void *output) {
    if (!input || (operation != STOP_REPEAT_MESSAGE && !output)) {
        return ERR_NULL_PARAMETER;
    }
    if (operation == STOP_REPEAT_MESSAGE && output) {
        return ERR_INVALID_IOCTL_VALUE;
    }
    native::SPARAM capacity = {MAX_REPEAT_MESSAGING, 0, 0};
    native::SPARAM_LIST list = {1, &capacity};
    J2534_ULONG protocol = channel.protocol == ISO15765 ? ISO15765_LOGICAL : channel.protocol;
    J2534_LONG status =
        translate(backend.ioctl(nativeDeviceId, GET_PROTOCOL_INFO, &protocol, &list));
    if (status) {
        return status;
    }
    if (!capacity.Supported || !capacity.Value) {
        return ERR_NOT_SUPPORTED;
    }
    if (operation == START_REPEAT_MESSAGE) {
        const REPEAT_MSG_SETUP &setup = *(REPEAT_MSG_SETUP *)input;
        native::REPEAT_MSG_SETUP encoded = {};
        encoded.TimeInterval = setup.TimeInterval;
        encoded.Condition = setup.Condition;
        for (unsigned index = 0; index < 3; ++index) {
            const PASSTHRU_MSG &message = setup.RepeatMsgData[index];
            if (message.ProtocolID != channel.protocol) {
                return ERR_MSG_PROTOCOL_ID;
            }
            if (!message.DataSize || message.DataSize > 12) {
                return ERR_INVALID_MSG;
            }
            encodeMessage(message, channel.protocol, 0, encoded.RepeatMsgData[index]);
        }
        J2534_ULONG token = allocateId();
        J2534_ULONG endpoint = 0;
        unsigned char singleFrame[12];
        status = routeMessage(channel,
                              setup.RepeatMsgData[0],
                              token,
                              encoded.RepeatMsgData[0],
                              singleFrame,
                              endpoint);
        if (status) {
            return status == ERR_INVALID_FLAGS ? ERR_INVALID_MSG : status;
        }
        // A raw CAN fallback would compare PCI bytes instead of ISO-TP messages.
        if (channel.protocol == ISO15765) {
            if (endpoint == channel.physical) {
                return ERR_NO_FLOW_CONTROL;
            }
            encoded.RepeatMsgData[1].ProtocolID = ISO15765_LOGICAL;
            encoded.RepeatMsgData[2].ProtocolID = ISO15765_LOGICAL;
        }
        unsigned count = 0;
        for (std::map<J2534_ULONG, Transmission>::const_iterator entry =
                 channel.transmissions.begin();
             entry != channel.transmissions.end();
             ++entry) {
            if (entry->second.kind == TRANSMISSION_REPEAT) {
                ++count;
            }
        }
        if (count >= capacity.Value) {
            return ERR_EXCEEDED_LIMIT;
        }
        status = checkTransmissionCapacity(channel);
        if (status) {
            return status;
        }
        Transmission transmission;
        transmission.message = setup.RepeatMsgData[0];
        transmission.endpoint = endpoint;
        transmission.kind = TRANSMISSION_REPEAT;
        std::map<J2534_ULONG, Transmission>::iterator entry =
            channel.transmissions.insert(std::make_pair(token, transmission)).first;
        status = translate(backend.ioctl(endpoint, operation, &encoded, &entry->second.nativeId));
        if (status) {
            channel.transmissions.erase(entry);
            return status == ERR_INVALID_FLAGS ? ERR_INVALID_MSG : status;
        }
        *(J2534_ULONG *)output = token;
        return STATUS_NOERROR;
    }
    J2534_ULONG token = *(J2534_ULONG *)input;
    std::map<J2534_ULONG, Transmission>::iterator entry = channel.transmissions.find(token);
    if (entry == channel.transmissions.end() || entry->second.kind != TRANSMISSION_REPEAT) {
        return ERR_INVALID_MSG_ID;
    }
    status = translate(
        backend.ioctl(entry->second.endpoint, operation, &entry->second.nativeId, output));
    if (!status && operation == STOP_REPEAT_MESSAGE) {
        channel.transmissions.erase(entry);
        status = releaseUnusedEndpoints(channel);
    }
    return status;
}

J2534_LONG PassThruIoctl(J2534_ULONG target, J2534_ULONG id, void *input, void *output) {
    if (!deviceId) {
        return ERR_INVALID_DEVICE_ID;
    }
    if (id == GET_DEVICE_INFO || id == GET_PROTOCOL_INFO) {
        return discoveryIoctl(target, id, input, output);
    }
    if (id == READ_VBATT || id == READ_PROG_VOLTAGE) {
        if (target != deviceId) {
            return ERR_INVALID_DEVICE_ID;
        }
        if (!output) {
            return ERR_NULL_PARAMETER;
        }
        J2534_ULONG voltage = 0;
        J2534_ULONG pin = 16;
        native::RESOURCE_STRUCT resource = {1, 1, &pin};
        void *nativeInput = NULL;
        if (id == READ_VBATT) {
            nativeInput = &resource;
        }
        J2534_LONG status = translate(backend.ioctl(nativeDeviceId, id, nativeInput, &voltage));
        if (!status) {
            *(J2534_ULONG *)output = ((voltage + 50) / 100) * 100;
        }
        return status;
    }
    Channel *channel = NULL;
    J2534_LONG status = findChannel(target, channel);
    if (status) {
        return status;
    }
    switch (id) {
    case START_REPEAT_MESSAGE:
    case QUERY_REPEAT_MESSAGE:
    case STOP_REPEAT_MESSAGE:
        return repeatIoctl(*channel, id, input, output);
    case GET_CONFIG:
    case SET_CONFIG:
        return configurationIoctl(*channel, id, input);
    case CLEAR_TX_BUFFER:
    case CLEAR_RX_BUFFER:
    case CLEAR_PERIODIC_MSGS:
    case CLEAR_MSG_FILTERS:
        return clearIoctl(target, *channel, id);
    case FIVE_BAUD_INIT: {
        if (!input || !output) {
            return ERR_NULL_PARAMETER;
        }
        SBYTE_ARRAY &source = *(SBYTE_ARRAY *)input;
        SBYTE_ARRAY &destination = *(SBYTE_ARRAY *)output;
        native::SBYTE_ARRAY nativeSource = {source.NumOfBytes, source.BytePtr};
        native::SBYTE_ARRAY nativeDestination = {2, destination.BytePtr};
        status = translate(backend.ioctl(channel->physical, id, &nativeSource, &nativeDestination));
        if (!status) {
            destination.NumOfBytes = nativeDestination.NumOfBytes;
        }
        return status;
    }
    case FAST_INIT: {
        native::PASSTHRU_MSG nativeSource = {};
        native::PASSTHRU_MSG nativeDestination = {};
        unsigned char data[4128];
        if (input) {
            PASSTHRU_MSG &source = *(PASSTHRU_MSG *)input;
            if (source.DataSize > sizeof(source.Data)) {
                return ERR_INVALID_MSG;
            }
            encodeMessage(source, source.ProtocolID, 0, nativeSource);
        }
        nativeDestination.DataBuffer = data;
        nativeDestination.DataBufferSize = sizeof(data);
        status = translate(backend.ioctl(channel->physical,
                                         id,
                                         input ? &nativeSource : NULL,
                                         output ? &nativeDestination : NULL));
        if (!status && output) {
            PASSTHRU_MSG &destination = *(PASSTHRU_MSG *)output;
            memset(&destination, 0, sizeof(destination));
            destination.ProtocolID = nativeDestination.ProtocolID;
            destination.Timestamp = nativeDestination.Timestamp;
            destination.RxStatus = nativeDestination.RxStatus;
            destination.DataSize = nativeDestination.DataLength;
            destination.ExtraDataIndex = nativeDestination.ExtraDataIndex;
            memcpy(destination.Data, data, destination.DataSize);
        }
        return status;
    }
    case ADD_TO_FUNCT_MSG_LOOKUP_TABLE:
    case DELETE_FROM_FUNCT_MSG_LOOKUP_TABLE: {
        if (!input) {
            return ERR_NULL_PARAMETER;
        }
        SBYTE_ARRAY &source = *(SBYTE_ARRAY *)input;
        native::SBYTE_ARRAY bytes = {source.NumOfBytes, source.BytePtr};
        return translate(backend.ioctl(channel->physical, id, &bytes, NULL));
    }
    case CLEAR_FUNCT_MSG_LOOKUP_TABLE:
        return translate(backend.ioctl(channel->physical, id, NULL, NULL));
    default:
        return ERR_INVALID_IOCTL_ID;
    }
}

} // namespace legacy
