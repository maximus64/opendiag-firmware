# ELM327 AT command support

What this firmware answers to, against the ELM327 v2.3 datasheet. Anything
unticked is parsed far enough to be refused with `?` rather than silently
ignored - a client that asks for something and gets `OK` for it has been lied
to, which is worse than being told no.

`N/A` marks commands that describe hardware this adapter does not have: the
RS232 baud rate divisors, for instance, on a device whose links are USB and
Bluetooth.

## Specification

The reference is the Elm Electronics ELM327 datasheet, version 2.3 ("ELM327DSL",
98 pages), a copy of which is hosted at
<https://www.wgsoft.de/download/send/5-elm327-datasheet/8-elm327-v2-3-datasheet>.
Page numbers quoted in these docs, in code comments and in commit messages are
the PDF's own printed numbers: "p. 16" is the page marked "16 of 98". Where a
behaviour below is by analogy or is not stated on the cited page, the entry says
so.

### General Commands

| CMD | Description | Supported |
| :--- | :--- | :--- |
| `<CR>` | repeat the last command | ✅ |
| `BRD hh` | try Baud Rate Divisor hh | N/A |
| `BRT hh` | set Baud Rate Timeout | N/A |
| `D` | set all to Defaults | ✅ |
| `E0, E1` | Echo off, or on | ✅ |
| `FE` | Forget Events | |
| `I` | print the version ID | ✅ |
| `L0, L1` | Linefeeds off, or on | ✅ |
| `LP` | go to Low Power mode | |
| `M0, M1` | Memory off, or on | ✅ |
| `RD` | Read the stored Data byte | |
| `SD hh` | Save Data byte hh | |
| `WS` | Warm Start (quick software reset) | ✅ |
| `Z` | reset all | ✅ |
| `@1` | display the device description | ✅ |
| `@2` | display the device identifier | |
| `@3 cccccccccccc` | store the @2 identifier | |

### Programmable Parameter Commands

| CMD | Description | Supported |
| :--- | :--- | :--- |
| `PP 28 SV yy` | set PP 28 (CAN filter while searching) to yy. Takes effect at the next `AT D`, `AT Z`, `AT WS` or power-on | ✅ |
| `PP 28 ON` | enable PP 28. Takes effect at the next `AT D`, `AT Z`, `AT WS` or power-on | ✅ |
| `PP 28 OFF` | disable PP 28, so the built-in default (`FF`) applies | ✅ |
| `PP FF OFF` | all Prog Parameters disabled; PP 28 goes back to its default and stays off after power-off | ✅ |
| `PP xx OFF` / `PP xx ON` / `PP xx SV yy` | any other Prog Parameter | not yet (`?`) |
| `PP FF ON`, `PPS` | all Prog Parameters enabled; PP summary | not yet (`?`) |

PP 28 is stored in non-volatile storage, so it survives power-off. Its value is written in two steps,
as the datasheet requires (p. 71): `SV` sets the pending value, and `ON` makes it stored and enabled.
A write that cannot be stored is refused with `?`, and the previous value stays in force.

PP 28 is the CAN filter that applies only while a search is running (p. 74-76). Its bits are:

| Bit | Meaning when set (default) | Meaning when clear |
| :--- | :--- | :--- |
| 7 | on a 500 kbit/s bus, send only the 500 kbit/s protocols | on a 500 kbit/s bus, the 250 kbit/s protocols may send too |
| 6 | on a 250 kbit/s bus, send only the 250 kbit/s protocols | on a 250 kbit/s bus, the 500 kbit/s protocols may send too |
| 0 | send on a bus that is quiet | do not send on a quiet bus |

Bits 5 to 1 are not used here. On a bus at any other rate a search does not send on CAN, whatever PP 28 says.

### Voltage Reading Commands

| CMD | Description | Supported |
| :--- | :--- | :--- |
| `CV dddd` | Calibrate the Voltage to dd.dd volts | |
| `CV 0000` | restore CV value to factory setting | |
| `RV` | Read the input Voltage | ✅ |

### Other

| CMD | Description | Supported |
| :--- | :--- | :--- |
| `IGN` | read the IgnMon input level | N/A |

### OBD Commands

| CMD | Description | Supported |
| :--- | :--- | :--- |
| `AL` | Allow Long (>7 byte) messages | ✅ |
| `AMC` | display Activity Monitor Count | |
| `AMT hh` | set the Activity Mon Timeout to hh | |
| `AR` | Automatically Receive | ✅ |
| `AT0, 1, 2` | Adaptive Timing off, auto1, auto2 | ✅ |
| `BD` | perform a Buffer Dump | |
| `BI` | Bypass the Initialization sequence | ✅ |
| `DP` | Describe the current Protocol | ✅ |
| `DPN` | Describe the Protocol by Number | ✅ |
| `FT` | Filter for Transmitter off | ✅ |
| `FT hh` | Filter for Transmitter = hh | ✅ |
| `H0, H1` | Headers off, or on | ✅ |
| `IA` | Is the protocol Active? | ✅ |
| `MA` | Monitor All | |
| `MR hh` | Monitor for Receiver = hh | |
| `MT hh` | Monitor for Transmitter = hh | |
| `NL` | Normal Length messages | ✅ |
| `PC` | Protocol Close | ✅ |
| `R0, R1` | Responses off, or on | ✅ |
| `RA hh` | set the Receive Address to hh | ✅ |
| `S0, S1` | printing of Spaces off, or on | ✅ |
| `SH xyz` | Set Header to xyz | ✅ |
| `SH xxyyzz` | Set Header to xxyyzz | ✅ |
| `SH wwxxyyzz` | Set Header to wwxxyyzz | ✅ |
| `SP h` | Set Protocol to h and save it | ✅ |
| `SP Ah` | Set Protocol to Auto, h and save it | ✅ |
| `SP 00` | Erase stored protocol | ✅ |
| `SR hh` | Set the Receive address to hh | ✅ |
| `SS` | use Standard Search order (J1978) | ✅ |
| `ST hh` | Set Timeout to hh x 4 msec | ✅ |
| `TA hh` | set Tester Address to hh | ✅ |
| `TP h` | Try Protocol h | ✅ |
| `TP Ah` | Try Protocol h with Auto search | ✅ |

### J1850 Specific Commands (protocols 1 and 2)

| CMD | Description | Supported |
| :--- | :--- | :--- |
| `IFR0, 1, 2` | IFRs off, auto, or on, if not monitoring | ✅ |
| `IFR4, 5, 6` | IFRs off, auto, or on, at all times | ✅ |
| `IFRH, S` | IFR value from Header or Source | ✅ |

### ISO Specific Commands (protocols 3 to 5)

| CMD | Description | Supported |
| :--- | :--- | :--- |
| `FI` | perform a Fast Initiation | ✅ |
| `IB10` | set the ISO Baud rate to 10400 | ✅ |
| `IB12` | set the ISO Baud rate to 12500 | ✅ |
| `IB15` | set the ISO Baud rate to 15625 | ✅ |
| `IB48` | set the ISO Baud rate to 4800 | ✅ |
| `IB96` | set the ISO Baud rate to 9600 | ✅ |
| `IIA hh` | set ISO (slow) Init Address to hh | ✅ |
| `KW` | display the Key Words | ✅ |
| `KW0, KW1` | Key Word checking off, or on | ✅ |
| `SI` | perform a Slow (5 baud) Initiation | ✅ |
| `SW hh` | Set Wakeup interval to hh x 20 msec | ✅ |
| `SW 00` | Stop sending Wakeup messages | ✅ |
| `WM [1 - 6 bytes]` | set the Wakeup Message | ✅ |

### CAN Specific Commands (protocols 6 to C)

| CMD | Description | Supported |
| :--- | :--- | :--- |
| `C0, C1` | send Confirmation off, or on | |
| `CAF0, CAF1` | Automatic Formatting off, or on |  ✅ |
| `CEA` | CAN Extended Addressing off, and the receive address back to F1 | ✅ |
| `CEA hh` | use CAN Extended Address hh: sent as the first byte of every CAN frame, and only replies that carry the receive address (CER) in front are accepted | ✅ |
| `CER hh` | set CAN Extended Rx address to hh (default F1, the tester address) | ✅ |
| `CF hhh` | set the ID Filter to hhh | ✅ |
| `CF hhhhhhhh` | set the ID Filter to hhhhhhhh | ✅ |
| `CFC0, CFC1` | Flow Controls off, or on | ✅ |
| `CM hhh` | set the ID Mask to hhh | ✅ |
| `CM hhhhhhhh` | set the ID Mask to hhhhhhhh | ✅ |
| `CP hh` | set CAN Priority to hh (29 bit) | |
| `CRA` | reset the Receive Address filters | ✅ |
| `CRA hhh` | set CAN Receive Address to hhh | ✅ |
| `CRA hhhhhhhh` | set the Rx Address to hhhhhhhh | ✅ |
| `CS` | show CAN Status counts & freq | |
| `CSM0, CSM1` | Silent Monitoring off, or on | |
| `CTM1` | set Timer Multiplier to 1 | |
| `CTM5` | set Timer Multiplier to 5 | |
| `D0, D1` | display of the DLC off, or on | ✅ |
| `FC SM h` | Flow Control, Set the Mode to h (modes 0, 1 and 2; modes 8, 9 and A are refused with `?`) | ✅ |
| `FC SH hhh` | FC, Set the Header to hhh | ✅ |
| `FC SH hhhhhhhh` | Set the Header to hhhhhhhh | ✅ |
| `FC SD [1 - 5 bytes]` | FC, Set Data to [...] | ✅ |
| `PB xx yy` | Protocol B options and baud rate | |
| `RTR` | send an RTR message | |
| `V0, V1` | use of Variable DLC off, or on | |

Extended addressing (`CEA hh`, `CER hh`) follows ELM327DSL v2.3 p.14-15 and p.64. With automatic
formatting on and headers off, the address byte is hidden on receive (p.64 shows `50 81` for a reply that
arrives as `7C0 F1 02 50 81`); with headers on it is shown. `FC SD` bytes under CEA are sent as given,
so the address is one of them, as in the p.64 example `AT FC SD 04 30 FF 00`.

Flow control (`CFC`, `FC SM/SH/SD`) follows p.14 and pp.62-63. The datasheet does not say what
`CFC0` displays for a first frame that gets no flow control reply. This adapter shows that frame and
stops waiting for the rest of the message, which is our choice and not checked against a capture. With
auto formatting off (`CAF0`), the consecutive frames the ECU then sends for the client's own flow control
are shown as they arrive, since p.14 says no bytes are hidden under `CAF0`.
The bytes set by `FC SD` are sent as given, with no check on their content. p.63 defines the mode 1 and 2
reply as the custom message, so a reply such as `FC SD 00 11 22` goes out unchanged, and a malformed
flow control frame reaches the ECU as typed. Anyone using modes 1 and 2 on a vehicle is responsible for
the bytes they send. Modes 8, 9 and A (firmware 2.3) send a reply after every received message, not only
a first frame, and are refused until that is implemented. PP 25, the default for `CFC`, is not read: the default is
CFC1, as p.14 states.

### J1939 CAN Specific Commands (protocols A to C)

| CMD | Description | Supported |
| :--- | :--- | :--- |
| `DM1` | monitor for DM1 messages | |
| `JE` | use J1939 Elm data format | |
| `JHF0, JHF1` | Header Formatting off, or on | |
| `JS` | use J1939 SAE data format | |
| `JTM1` | set Timer Multiplier to 1 | |
| `JTM5` | set Timer Multiplier to 5 | |
| `MP hhhh` | Monitor for PGN 0hhhh | |
| `MP hhhh n` | " and get n messages | |
| `MP hhhhhh` | Monitor for PGN hhhhhh | |
| `MP hhhhhh n` | " and get n messages | |

### Custom Extensions (Not in ELM327 Spec)

| CMD | Description |
| :--- | :--- |
| `PROGV p vvvvvvvv` | drive an OBD-II pin `p`, or release it |
| `VIF PASSTHRU` | Select the J2534 binary frontend on the current data connection. |
| `VIF SLCAN` | Select the SLCAN frontend on the current data connection. |


### Additional implemented commands

`AT CRA`, `CF` and `CM` replace the default OBD reply ranges with a CAN identifier and mask. For physical requests with a filter, flow control uses the request identifier.

Behaviour as the ELM327DSL v2.3 datasheet describes it:

- `AT CRA` with no argument, `AT AR`, `AT D`, `AT Z` and `AT WS` all cancel the filter (p. 16: "simply send AT CRA or AT AR"; p. 49 names `AT CRA`, `AT D` and "possibly" `AT WS`; `AT Z` is a full reset).
- A value wider than its digits is cut to the identifier width, not refused: the top bit of three digits and the top three bits of eight (pp. 15 and 16, for `CF` and `CM`). `AT CRA` follows the same rule, but its page (p. 16) does not state it.
- `X` is a wildcard digit in `AT CRA` only (p. 16: `AT CRA 7EX`).
