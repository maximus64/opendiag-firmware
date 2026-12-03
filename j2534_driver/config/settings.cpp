// SPDX-License-Identifier: GPL-3.0-only
#include "settings.h"
#include <algorithm>
#include <map>
#include <stdexcept>
#include <stdio.h>

static bool registryText(const char *key, const char *name, std::string &result) {
    HKEY handle;
    if (RegOpenKeyExA(HKEY_LOCAL_MACHINE, key, 0, KEY_READ, &handle) != ERROR_SUCCESS) {
        return false;
    }
    char text[MAX_PATH];
    DWORD size = sizeof(text);
    DWORD type = 0;
    LONG status = RegQueryValueExA(handle, name, NULL, &type, (BYTE *)text, &size);
    RegCloseKey(handle);
    if (status != ERROR_SUCCESS || type != REG_SZ || !size || size >= sizeof(text)) {
        return false;
    }
    text[size] = 0;
    result = text;
    return !result.empty();
}

// The registered FunctionLibrary locates the driver for connection tests,
// regardless of where this utility is started. The key is read in the registry view of this
// process, which is the view its own install script wrote: the 32-bit build reads the WOW64
// view and the 64-bit build the native one.
std::string installDirectory() {
    static const char *const keys[] = {
        "SOFTWARE\\PassThruSupport.05.00\\OpenDIAG - OpenDIAG",
        "SOFTWARE\\PassThruSupport.04.04\\OpenDIAG - OpenDIAG",
    };
    for (unsigned i = 0; i < sizeof(keys) / sizeof(keys[0]); ++i) {
        std::string library;
        if (!registryText(keys[i], "FunctionLibrary", library)) {
            continue;
        }
        size_t slash = library.find_last_of("\\/");
        if (slash == std::string::npos) {
            continue;
        }
        std::string directory = library.substr(0, slash + 1);
        DWORD attributes = GetFileAttributesA(directory.c_str());
        if (attributes == INVALID_FILE_ATTRIBUTES || !(attributes & FILE_ATTRIBUTE_DIRECTORY)) {
            throw std::runtime_error("OpenDIAG is registered at " + directory +
                                     " but that folder is missing.\r\n\r\nReinstall with "
                                     "install.cmd from an administrator command prompt.");
        }
        return directory;
    }
    throw std::runtime_error(
        "OpenDIAG is not registered on this computer, so diagnostic applications cannot find "
        "the adapter and there is no installed configuration to edit.\r\n\r\nRun install.cmd "
        "from an administrator command prompt, then start this program again.");
}

static std::string readValue(const std::string &path, const char *key, const char *fallback) {
    char text[256];
    DWORD length =
        GetPrivateProfileStringA("device", key, fallback, text, sizeof(text), path.c_str());
    if (length >= sizeof(text) - 1) {
        throw std::runtime_error(std::string("Setting is too long: ") + key);
    }
    return text;
}

AdapterSettings readSettings(const std::string &path) {
    AdapterSettings settings;
    settings.name = readValue(path, "Name", "OpenDIAG");
    settings.transport = readValue(path, "Transport", "com");
    settings.com = readValue(path, "COM", "COM3");
    settings.host = readValue(path, "Host", "192.168.56.1");
    settings.port = GetPrivateProfileIntA("device", "Port", 23200, path.c_str());
    settings.baud = GetPrivateProfileIntA("device", "Baud", 115200, path.c_str());
    settings.timeout = GetPrivateProfileIntA("device", "RpcTimeout", 8000, path.c_str());
    settings.logging = GetPrivateProfileIntA("logging", "Enabled", 0, path.c_str()) != 0;
    settings.logSizeKB = GetPrivateProfileIntA("logging", "MaxFileKB", 4096, path.c_str());
    return settings;
}

unsigned parseNumber(const std::string &text,
                     const char *label,
                     unsigned minimum,
                     unsigned maximum) {
    unsigned result = 0;
    bool valid = !text.empty();
    for (size_t i = 0; valid && i < text.size(); ++i) {
        unsigned digit = (unsigned)(text[i] - '0');
        if (digit > 9 || result > maximum / 10 ||
            (result == maximum / 10 && digit > maximum % 10)) {
            valid = false;
        } else {
            result = result * 10 + digit;
        }
    }
    if (!valid || result < minimum || result > maximum) {
        char message[160];
        platform::format(message,
                         sizeof(message),
                         "%s must be a whole number from %u to %u.",
                         label,
                         minimum,
                         maximum);
        throw std::runtime_error(message);
    }
    return result;
}

static void validateCom(const std::string &name, const char *label) {
    if (name.size() < 4 || _strnicmp(name.c_str(), "COM", 3) != 0) {
        throw std::runtime_error(std::string(label) + " must be a COM port, for example COM3.");
    }
    parseNumber(name.substr(3), label, 1, 65535);
}

static void validateHost(const std::string &host, const char *label) {
    size_t start = 0;
    for (unsigned part = 0; part < 4; ++part) {
        size_t end = host.find('.', start);
        if ((part < 3 && end == std::string::npos) || (part == 3 && end != std::string::npos)) {
            throw std::runtime_error(std::string(label) + " must be an IPv4 address.");
        }
        std::string field = host.substr(start, end - start);
        if (field.size() > 1 && field[0] == '0') {
            throw std::runtime_error(std::string(label) + " must not contain leading zeros.");
        }
        parseNumber(field, label, 0, 255);
        start = end + 1;
    }
    if (host == "0.0.0.0" || host == "255.255.255.255") {
        throw std::runtime_error(std::string(label) + " must identify a host.");
    }
}

void validateSettings(const AdapterSettings &settings) {
    if (settings.name.empty() || settings.name.size() > 79) {
        throw std::runtime_error("Adapter name must contain 1 to 79 characters.");
    }
    for (size_t i = 0; i < settings.name.size(); ++i) {
        unsigned char c = (unsigned char)settings.name[i];
        if (c < 32 || c > 126) {
            throw std::runtime_error("Adapter name must use printable ASCII characters.");
        }
    }
    if (settings.port < 1 || settings.port > 65535) {
        throw std::runtime_error("TCP ports must be from 1 to 65535.");
    }
    if (settings.timeout < 100 || settings.timeout > 30000) {
        throw std::runtime_error("Connection timeout must be from 100 to 30000 ms.");
    }
    if (settings.baud < 300 || settings.baud > 4000000) {
        throw std::runtime_error("Serial baud rate must be from 300 to 4000000.");
    }
    if (settings.logSizeKB < 64 || settings.logSizeKB > 65536) {
        throw std::runtime_error("Log file limit must be from 64 to 65536 KB.");
    }
    if (settings.transport == "com") {
        validateCom(settings.com, "COM port");
    } else if (settings.transport == "tcp") {
        validateHost(settings.host, "Host");
    } else {
        throw std::runtime_error("Select USB serial or TCP/IP.");
    }
}

static void writeValue(const std::string &path,
                       const char *section,
                       const char *key,
                       const std::string &value) {
    if (!WritePrivateProfileStringA(section, key, value.c_str(), path.c_str())) {
        throw std::runtime_error(std::string("Cannot save setting: ") + key);
    }
}

static void writeNumber(const std::string &path,
                        const char *section,
                        const char *key,
                        unsigned value) {
    char text[24];
    platform::format(text, sizeof(text), "%u", value);
    writeValue(path, section, key, text);
}

void saveSettings(const std::string &path, const AdapterSettings &settings) {
    validateSettings(settings);
    size_t slash = path.find_last_of("\\/");
    if (slash == std::string::npos) {
        throw std::runtime_error("Configuration path must be absolute.");
    }
    std::string directory = path.substr(0, slash + 1);
    if (!platform::createDirectories(directory)) {
        throw std::runtime_error("Cannot create the configuration folder. Check its permissions.");
    }
    DWORD attributes = GetFileAttributesA(path.c_str());
    if (attributes != INVALID_FILE_ATTRIBUTES &&
        (attributes & (FILE_ATTRIBUTE_READONLY | FILE_ATTRIBUTE_DIRECTORY))) {
        throw std::runtime_error("The configuration file is read-only or is a directory.");
    }
    char temporary[MAX_PATH];
    if (!GetTempFileNameA(directory.c_str(), "odg", 0, temporary)) {
        throw std::runtime_error(
            "Cannot write to the configuration folder. Check its permissions.");
    }
    try {
        if (attributes != INVALID_FILE_ATTRIBUTES && !CopyFileA(path.c_str(), temporary, FALSE)) {
            throw std::runtime_error("Cannot copy the existing configuration.");
        }
        writeValue(temporary, "device", "Name", settings.name);
        writeValue(temporary, "device", "Transport", settings.transport);
        writeValue(temporary, "device", "COM", settings.com);
        writeValue(temporary, "device", "Host", settings.host);
        writeNumber(temporary, "device", "Port", settings.port);
        writeNumber(temporary, "device", "Baud", settings.baud);
        writeNumber(temporary, "device", "RpcTimeout", settings.timeout);
        const char *obsoleteKeys[] = {"DebugCOM", "DebugHost", "DebugPort", "AutoMode"};
        for (unsigned i = 0; i < sizeof(obsoleteKeys) / sizeof(obsoleteKeys[0]); ++i) {
            if (!WritePrivateProfileStringA("device", obsoleteKeys[i], NULL, temporary)) {
                throw std::runtime_error("Cannot remove obsolete connection settings.");
            }
        }
        writeNumber(temporary, "logging", "Enabled", settings.logging);
        writeNumber(temporary, "logging", "MaxFileKB", settings.logSizeKB);
        WritePrivateProfileStringA(NULL, NULL, NULL, temporary);
        if (!MoveFileExA(temporary,
                         path.c_str(),
                         MOVEFILE_REPLACE_EXISTING | MOVEFILE_WRITE_THROUGH)) {
            throw std::runtime_error("Cannot replace opendiag.ini. Check its permissions.");
        }
        WritePrivateProfileStringA(NULL, NULL, NULL, path.c_str());
    } catch (...) {
        DeleteFileA(temporary);
        throw;
    }
}

static std::vector<std::string> subkeyNames(const std::string &path) {
    std::vector<std::string> names;
    HKEY key;
    if (RegOpenKeyExA(HKEY_LOCAL_MACHINE, path.c_str(), 0, KEY_READ, &key) != ERROR_SUCCESS) {
        return names;
    }
    for (DWORD index = 0;; ++index) {
        char name[256];
        DWORD nameSize = sizeof(name);
        if (RegEnumKeyExA(key, index, name, &nameSize, NULL, NULL, NULL, NULL) != ERROR_SUCCESS) {
            break;
        }
        names.push_back(name);
    }
    RegCloseKey(key);
    return names;
}

static std::vector<std::string> serialPorts() {
    std::vector<std::string> ports;
    HKEY key;
    if (RegOpenKeyExA(HKEY_LOCAL_MACHINE, "HARDWARE\\DEVICEMAP\\SERIALCOMM", 0, KEY_READ, &key) !=
        ERROR_SUCCESS) {
        return ports;
    }
    for (DWORD index = 0;; ++index) {
        char name[256];
        char value[256];
        DWORD nameSize = sizeof(name);
        DWORD valueSize = sizeof(value);
        DWORD type = 0;
        LONG status =
            RegEnumValueA(key, index, name, &nameSize, NULL, &type, (BYTE *)value, &valueSize);
        if (status == ERROR_NO_MORE_ITEMS) {
            break;
        }
        if (status == ERROR_SUCCESS && type == REG_SZ && valueSize > 0 &&
            valueSize < sizeof(value)) {
            value[valueSize] = 0;
            ports.push_back(value);
        }
    }
    RegCloseKey(key);
    std::sort(ports.begin(), ports.end());
    ports.erase(std::unique(ports.begin(), ports.end()), ports.end());
    return ports;
}

// COM ports used by OpenDIAG USB interfaces, read from the PnP enumeration at
// Enum/USB/<hardware id>/<instance>/Device Parameters/PortName. Stale entries for
// unplugged boards can remain, so callers only use names that SERIALCOMM also lists.
static std::map<std::string, PortRole> openDiagPortRoles() {
    const std::string root = "SYSTEM\\CurrentControlSet\\Enum\\USB";
    std::map<std::string, PortRole> roles;
    std::vector<std::string> hardwareIds = subkeyNames(root);
    for (size_t i = 0; i < hardwareIds.size(); ++i) {
        std::vector<std::string> instances = subkeyNames(root + "\\" + hardwareIds[i]);
        for (size_t j = 0; j < instances.size(); ++j) {
            std::string device = hardwareIds[i] + "\\" + instances[j];
            PortRole role = classifyDevicePath(device);
            std::string value;
            std::string com;
            std::string parameters = root + "\\" + device + "\\Device Parameters";
            if (role != PORT_OTHER && registryText(parameters.c_str(), "PortName", value) &&
                parsePortName(value, com)) {
                roles[com] = role;
            }
        }
    }
    return roles;
}

std::vector<std::string> availableComPorts() {
    std::vector<std::string> ports = serialPorts();
    std::map<std::string, PortRole> roles = openDiagPortRoles();
    for (size_t i = 0; i < ports.size(); ++i) {
        std::string com;
        if (!parsePortName(ports[i], com)) {
            continue;
        }
        std::map<std::string, PortRole>::const_iterator role = roles.find(com);
        if (role != roles.end()) {
            ports[i] = portLabel(com, role->second);
        }
    }
    return ports;
}

PortRole comPortRole(const std::string &name) {
    std::string com;
    if (!parsePortName(name, com)) {
        return PORT_OTHER;
    }
    std::vector<std::string> ports = serialPorts();
    if (std::find(ports.begin(), ports.end(), com) == ports.end()) {
        return PORT_OTHER;
    }
    std::map<std::string, PortRole> roles = openDiagPortRoles();
    std::map<std::string, PortRole>::const_iterator role = roles.find(com);
    return role == roles.end() ? PORT_OTHER : role->second;
}
