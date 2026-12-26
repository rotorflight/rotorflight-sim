# Radio link: a simulator's telemetry on the radio

**Draft 1, 2026-12-26.** Not implemented yet. The firmware's side was tried with the SITL
([Tried](#tried)); no dongle was.

A pilot flies the simulator with their own radio through a wireless USB dongle. The dongle is a
receiver on the computer: stick positions come in over the air, and the simulator reads them.
This interface adds the way back. The radio shows the simulated heli's battery, headspeed,
governor state and temperatures, announces its alarms, and its Lua scripts can tune the simulated
flight controller, as with a real heli.

It is written for two readers: those who build the dongle's firmware, and those who build a
simulator. MUST, SHOULD and MAY have their usual meaning from
[RFC 2119](https://www.rfc-editor.org/rfc/rfc2119).

## The idea

**The simulator behaves as a flight controller, the dongle as its receiver, and they speak
[CRSF](https://github.com/tbs-fpv/tbs-crsf-spec/blob/main/crsf.md)**, as the two do in a heli.

```
 radio  <~~ air ~~>  dongle  <-- USB: CRSF both ways -->  simulator  <-- CRSF -->  firmware (SITL)
                                                                      or its own values
```

- An ExpressLRS or Crossfire dongle passes frames through. It has nothing to translate.
- An ordinary receiver on a USB-UART adapter is already a working dongle.
- Rotorflight's SITL already speaks CRSF on its UARTs, with the telemetry, MSP and Lua support of
  the real firmware.
- Radios already know the frames. EdgeTX turns the standard ones into sensors and
  [hands the types it does not know to Lua](https://github.com/EdgeTX/edgetx/blob/main/radio/src/telemetry/crossfire.cpp).

This document defines only what CRSF does not: how the frames cross USB, how the simulator learns
what the link can carry, and who does what when something stops.

## What to build

| You build | Needed | Optional |
|---|---|---|
| a dongle | one carrier (section 1), the dongle's duties (section 3) | `LINK_INFO` (section 2), the joystick collection |
| a simulator with a flight controller's firmware inside | one carrier, sections 4 and 5 | |
| a simulator without one | one carrier, sections 4 and 6 | answers to a device ping |

## 1. Carriers

Every carrier is a two-way **stream of bytes** holding CRSF frames one after another:

    0xC8, length (2..62), type, payload, CRC-8 (polynomial 0xD5, over type and payload)

A frame is at most 64 bytes long. Its limits have nothing to do with those of USB packets, HID
reports or socket messages: the reader MUST put frames together across them. On a wrong length or
CRC it drops one byte and looks for the next `0xC8`. Frames of an unknown type are not an error.

### 1.1 USB serial

The raw stream over a virtual COM port, 8N1, not inverted.

- A dongle with USB of its own (CDC-ACM) ignores the baud rate.
- A receiver behind a USB-UART adapter runs at its own rate, usually 420000 baud. The simulator
  SHOULD open the port at 420000 and let the user change it.

### 1.2 USB HID

The preferred carrier for a purpose-built dongle: no driver, no COM port to choose, and the same
device can still be a joystick for every other simulator. It has two top-level collections:

| Collection | Report | |
|---|---|---|
| Joystick (page `0x01`, usage `0x04`) | 1, input, 17 bytes | 8 axes of 16 bits: channels 1-8 in CRSF units (0..2047, centre 992); 8 buttons: channels 9-16, pressed above 992 |
| Radio link (page `0xFF53`, usage `0x01`) | 16 (`0x10`), input, 63 bytes | stream from the dongle to the simulator |
| | 17 (`0x11`), output, 63 bytes | stream from the simulator to the dongle |

Reports 16 and 17 have the same content:

| Byte | |
|---|---|
| 0 | number of stream bytes in this report, 0..62 |
| 1..62 | the stream bytes, then zeros |

With its report number a report fills one 64-byte packet of full-speed USB. At one report per
millisecond that is 62 kB/s each way, more than a receiver's UART carries.

- The dongle MUST send a report within 1 ms of a frame's last byte, full or not. Waiting for more
  bytes only adds stick delay.
- The dongle MUST keep accepting output reports when its queue is full, and drop frames by the
  rules of section 3 instead.
- The simulator recognizes the dongle by the page and usage of the collection, not by its vendor
  and product number.

Report descriptor (84 bytes):

```
05 01 09 04 A1 01 85 01 05 01 09 30 09 31 09 32 09 33 09 34 09 35 09 36 09 36
16 00 00 26 FF 07 75 10 95 08 81 02 05 09 19 01 29 08 15 00 25 01 75 01 95 08 81 02 C0
06 53 FF 09 01 A1 01 15 00 26 FF 00 75 08 95 3F 85 10 09 02 81 02 85 11 09 03 91 02 C0
```

A web page reaches this through [WebHID](https://wicg.github.io/webhid/). Neither a joystick nor a
vendor-defined collection is on its [blocklist](https://github.com/WICG/webhid/blob/main/blocklist.txt).
On Linux the user needs a udev rule for the device.

### 1.3 TCP

The raw stream on a TCP connection, for a Wi-Fi dongle or a helper program beside a simulator that
cannot open USB devices itself. The side with the flight controller listens. The SITL does this
already: UART *n* is port 5760 + *n*. Set `TCP_NODELAY`, and bind to 127.0.0.1 unless the user asks
for the network.

## 2. LINK_INFO: what the link can carry

The air link is the bottleneck. It carries far less than USB, and the rate depends on the radio's
settings. [ExpressLRS](https://www.expresslrs.org/info/telem-bandwidth/) gives, in burst:

| Packet rate | Telemetry ratio | bit/s | Bytes/s |
|---|---|---|---|
| 500 Hz | 1:2 | 9922 | 1240 |
| 250 Hz | 1:4 | 2422 | 302 |
| 250 Hz | 1:8 | 1172 | 146 |
| 50 Hz | 1:4 | 250 | 31 |

A simulator that sends more fills the receiver's queue. Then every value on the radio is seconds
old, and so are the answers a Lua script waits for. CRSF does not tell a flight controller the
rate, so the dongle does, in one additional frame:

    C8 0A F0 10 EC <version> <flags> <budget, 2 bytes> <dropped, 2 bytes> <CRC>

| Field | |
|---|---|
| type | `0xF0`, extended header: destination `0x10` (USB device), origin `0xEC` (receiver) |
| version | 1. Later versions only append fields; a reader ignores what it does not know |
| flags | bit 0: a radio is connected. Bit 1: telemetry reaches it. Bit 2: frames from the radio (MSP, parameters) come through. Others 0 |
| budget | bytes per second the link carries for telemetry, whole frames counted; 0: unknown. Big endian, as everything in CRSF |
| dropped | frames from the simulator dropped since power-on, modulo 65536 |

- The dongle SHOULD send it once a second and whenever flags or budget change.
- It goes only from the dongle to the simulator. The simulator MUST NOT pass it on to a flight
  controller.
- The simulator MUST NOT send frame types of its own invention to a dongle. An ordinary
  ExpressLRS receiver
  [queues every type it does not know](https://github.com/ExpressLRS/ExpressLRS/blob/master/src/lib/rx-crsf/RXOTAConnector.cpp)
  for the radio.
- Without `LINK_INFO` the dongle is an ordinary receiver. The simulator then takes the budget from
  a setting, by default 100 bytes/s, which suits 250 Hz at 1:8.

## 3. What the dongle does

**Towards the simulator**

1. Send an RC frame (`0x16`) for every packet from the radio, unfiltered.
2. Send link statistics (`0x14`) at least five times a second while it has power, connected or not.
3. When the radio is lost, stop the RC frames within 1 s, and set the uplink quality in `0x14` to
   0. It MUST NOT repeat the last sticks or invent a failsafe position: what happens then is the
   flight controller's decision.
4. Pass every other frame from the radio on unchanged (`0x28`, `0x2C`, `0x2D`, `0x7A`, `0x7C`, ...).

**Towards the radio**

5. Pass on frames from the simulator unchanged, whatever their type.
6. Never let old values pile up. When frames wait for the air:
   - types below `0x28`: a new frame replaces the waiting one of the same type; for `0x0C`,
     `0x0D` and `0x0E`, of the same type and source number
   - `0x29`, `0x2B` and `0x7B` (answers someone waits for) go first
   - all others, such as Rotorflight's `0x88`, stay in order, and the oldest is dropped when the
     queue is full. Never replace a waiting `0x88` by a newer one: each holds different sensors
7. Drop waiting telemetry when the radio is lost.

The link statistics that the radio shows are its own module's business, as with any receiver.

The queue of an ExpressLRS receiver already works like rule 6, except that `0x7B` does not go first
([source](https://github.com/ExpressLRS/ExpressLRS/blob/master/src/lib/rx-crsf/RXOTAConnector.cpp)).
It holds 512 bytes: at 146 bytes/s, 3.5 s of telemetry.

**Other radio systems.** A dongle for a radio that does not speak CRSF over the air translates the
standard frames of section 6 into its system's sensors. For FrSky S.Port the IDs Rotorflight uses
fit: `0x0210` voltage, `0x0200` current, `0x0600` charge level, `0x0500` headspeed, `0x0100`
altitude, `0x0110` vertical speed. Such a dongle clears flag bit 2 unless MSP comes through.

## 4. What every simulator does

1. **Take the sticks from the link** when RC frames arrive, and ignore the same dongle's joystick
   collection. Without RC frames, a joystick or gamepad flies as before.
2. **Treat 500 ms without an RC frame as a lost radio.** An unplugged dongle is the same. After it
   returns, the pilot has to arm again if the failsafe disarmed.
3. **Stay within the budget:** over any second no more than `budget` bytes plus one frame. A
   simulator with a firmware inside does it with that firmware's own limit (section 5).
4. **Not send telemetry from the past.** While the simulation is paused it sends nothing, and it
   keeps only the newest RC frame. In slow motion the budget still counts in real time.
5. **Show the state of the link:** dongle found, radio connected, telemetry on or off.
6. **Send nothing until the user chose the device.** A serial port may lead to something else. A
   browser asks by itself.

## 5. A simulator with Rotorflight inside

The simulator connects the carrier with a UART of the SITL and passes the frames through. It adds
no telemetry of its own.

```
feature -RX_MSP
feature RX_SERIAL
feature TELEMETRY
serial 2 64 115200 57600 0 115200        # UART3 = TCP 5763; UART2 stays free for the Configurator
set serialrx_provider = CRSF
map AETRC123                             # as in the radio's model
set crsf_telemetry_mode = CUSTOM         # or NATIVE
set crsf_telemetry_link_rate = 250       # as on the radio
set crsf_telemetry_link_ratio = 8
```

- **Budget:** the firmware counts in slots of 5 bytes and sends `rate / ratio` of them per second.
  To stay within a budget, choose `5 * rate / ratio <= budget`. The values are settings, so they
  take a save and a reboot. If they do not fit the `LINK_INFO`, the simulator SHOULD offer to change
  them, and MUST NOT thin out the firmware's frames itself.
- **CUSTOM** sends Rotorflight's own sensors in `0x88`. The radio needs Rotorflight's Lua script
  for them. **NATIVE** sends the standard frames, which EdgeTX shows without a script.
- **NATIVE needs its own sensor list.** The default list holds sensors for CUSTOM only, and nothing
  is sent with it. For example `set telemetry_sensors = 2,58,64,89,108,109`: battery, altitude,
  attitude, flight mode, headspeed, temperature.
- **Telemetry needs the CRSF receiver.** With sticks over MSP the firmware sends none. To fly with
  another joystick and still have telemetry, the simulator packs that joystick's channels into
  `0x16` frames at 50 Hz or more, and drops the dongle's.
- **Towards the firmware** go `0x14`, `0x16`, `0x17`, `0x1C`, `0x1D` and all types from `0x28`
  except `0xF0`. The first byte MUST be `0xC8`, otherwise the firmware ignores RC frames.
- **A reboot** ("Save and Reboot") closes the TCP connection. The simulator reconnects, drops what
  arrived meanwhile, and leaves the carrier open.

### In this repository

The page holds the dongle, since the browser has the drivers and asks for permission; Python's
standard library has neither HID nor serial ports. `fly.py` holds the UART.

```
dongle <-- WebHID or Web Serial --> page <-- WebSocket /radio --> fly.py <-- TCP --> SITL
```

- `/radio` carries binary messages, any number of stream bytes in each. `fly.py` puts the frames
  together, checks them, and applies the list above. The page only copies bytes and reads
  `0x14`, `0x16` and `0xF0` for its display.
- One client at a time, with the Host and Origin checks of the other addresses.
- It is a connection of its own beside that of the sticks, so a slow page cannot hold up either.
- A page in a background tab must not be the clock for RC frames: it passes them on when they
  arrive, not on a timer.

## 6. A simulator without a flight controller

It sends its values in standard frames. All numbers are big endian.

| Type | Payload | Per second |
|---|---|---|
| `0x08` battery | voltage u16 (0.1 V), current u16 (0.1 A), used u24 (mAh), remaining u8 (%) | 2 |
| `0x0C` rpm | source u8 of 0, then headspeed i24 and, if known, tail rotor i24 (rpm), as Rotorflight sends them | 2 |
| `0x21` flight mode | text ending in a zero byte, at most 15 characters | 1, and on change |
| `0x0D` temperature | source u8 of 0, then flight controller i16 and ESC i16 (0.1 °C), as Rotorflight sends them | 0.5 |
| `0x09` altitude | u16 (0.1 m, plus 10000), then one byte of 0 | 1 |
| `0x07` vertical speed | i16 (cm/s) | 1 |
| `0x02` GPS | latitude i32, longitude i32 (1e-7 °), speed u16 (0.1 km/h), heading u16 (0.01 °), altitude u16 (m, plus 1000), satellites u8 | 1, optional |
| `0x1E` attitude | pitch, roll, yaw, i16 each (0.0001 rad) | optional |

The first six come to about 70 bytes/s. If the budget is smaller, slow all of them down in
proportion, but send flight mode changes at once.

It SHOULD answer a device ping (`0x28`) with `0x29` and the simulator's name, and MUST NOT answer
MSP requests it does not implement: a script then reports a missing flight controller, which is
right.

## 7. Safety

**The radio in the pilot's hand also flies real helis.** A heli on the bench, bound to the same
radio, follows it too. A manual for a dongle MUST tell the user to

- use a model of its own on the radio for the simulator, with its own receiver number (Model Match
  on ExpressLRS), and
- keep real helis without power while flying the simulator.

Commands from the radio change the simulated flight controller's settings, and that is the purpose.
The simulator MUST connect the link only to the simulated flight controller, never to a real one on
another port. Listeners bind to the local computer, and web addresses check where a request comes
from.

## 8. Test vectors

| | Frame |
|---|---|
| RC, all 16 channels centred | `C8 18 16 E0 03 1F F8 C0 07 3E F0 81 0F 7C E0 03 1F F8 C0 07 3E F0 81 0F 7C AD` |
| link statistics, good | `C8 0C 14 32 32 64 0A 00 02 02 32 64 0A FE` |
| link statistics, radio lost | `C8 0C 14 82 82 00 00 00 02 02 82 00 00 A6` |
| `LINK_INFO`: radio, telemetry, uplink; 146 bytes/s; none dropped | `C8 0A F0 10 EC 01 07 00 92 00 00 4C` |
| battery 22.8 V, 41.5 A, 1240 mAh, 63 % | `C8 0A 08 00 E4 01 9F 00 04 D8 3F AB` |
| main rotor 1800 rpm | `C8 06 0C 00 00 07 08 24` |
| flight controller 40.0 °C, ESC 61.5 °C | `C8 07 0D 00 01 90 02 67 56` |
| altitude 12.3 m | `C8 05 09 27 8B 00 ED` |
| vertical speed -1.5 m/s | `C8 04 07 FF 6A 34` |
| flight mode "ANGL" | `C8 07 21 41 4E 47 4C 00 A7` |
| device ping from the radio | `C8 04 28 00 EA 54` |
| the SITL's answer | `C8 24 29 EA C8 52 6F 74 6F 72 66 6C 69 67 68 74 20 34 2E 37 2E 30 00 00 00 00 00 00 00 00 00 00 00 00 00 00 01 66` |
| MSP request 1 (API version) from the radio | `C8 07 7A C8 EA 30 00 01 BD` |
| the SITL's answer | `C8 0A 7B EA C8 30 03 01 00 0C 0A 70` |

The battery frame as an HID output report: `11 0C C8 0A 08 00 E4 01 9F 00 04 D8 3F AB`, then 50
zeros.

A dongle or simulator conforms when it also passes these:

1. The frames above, sent in pieces of 1, 7 and 62 bytes, arrive the same.
2. A frame with a wrong CRC, followed by a good one: the good one arrives.
3. A frame of type `0x5F` reaches the radio (dongle), or is ignored without harm (simulator).
4. Radio off: RC frames stop within 1 s, uplink quality is 0, the simulator shows a lost radio.
5. The dongle is unplugged in flight and plugged in again: failsafe, then recovery without a
   restart.
6. Three times the budget for 10 s, then silence: 1 s later the radio shows the last battery value.
7. A Lua script reads and writes a PID gain during telemetry.

## Tried

With the SITL (firmware 4.7, master of 2026-12-26) and the settings of section 5, at 1800 rpm on the
ground. A script took the dongle's place on the UART, with RC frames at up to 100 Hz and link
statistics at 10 Hz.

| Mode, rate, ratio | Telemetry | |
|---|---|---|
| CUSTOM, 250, 8 | 127 bytes/s, 4.6 frames/s | limit by settings 156 bytes/s |
| CUSTOM, 500, 2 | 279 bytes/s, 25 frames/s | limited by the sensors' intervals |
| NATIVE, 250, 8 | 92 bytes/s, 9.0 frames/s | the six sensors of section 5, each about 1.5 times a second |
| NATIVE, 250, 8, default sensor list | none | see section 5 |

- No frame came damaged. The heli armed and spun up on the CRSF sticks.
- A device ping and two MSP requests were answered within 0.1 s beside the telemetry.
- Telemetry goes on when the RC frames stop.
- The descriptor of section 1.2 was checked for its report sizes by a script, not on a device.

## Open

- **Numbers:** frame type `0xF0` is not in the CRSF document, which has no range for private use.
  It should be registered there before a dongle ships. Usage page `0xFF53` is from the
  vendor-defined range, and nobody hands those out. A dongle also needs a USB vendor and product
  number.
- **Hardware:** a first try with an ordinary ExpressLRS receiver on a USB-UART adapter needs no
  dongle firmware at all, and shows whether the budget rule holds over the air.
- **Dongle firmware:** [elrs-usb](https://github.com/manuel-alvarez-alvarez/elrs-usb) makes a USB
  joystick of any ExpressLRS receiver with an ESP32-S3. Its description does not mention a way
  back; this would be the addition.
- **CRSF v3** and its change of baud rate are switched off in the SITL. A dongle must not need them.
