"""The radio link: telemetry of the simulated heli on the pilot's own radio, through a wireless
USB dongle or a receiver on a USB-UART adapter. The interface is specified in ../RADIO_LINK.md.

  dongle <-- USB, in the page --> WebSocket /radio --> RadioLink --> TCP --> the SITL's CRSF UART

RadioLink stands between the two. To the firmware it is a CRSF receiver. To the dongle it is
whatever the dongle can carry over the air:

  CRSF      the firmware's frames, unchanged
  S.Port    the firmware's sensors under the S.Port IDs it uses itself on a FrSky receiver
            (SENSORS), and MSP requests of the radio's scripts, both ways

The first half of this module is the protocol alone, without a simulator. Standard library only.
"""
import collections
import json
import math
import queue
import struct
import threading
import time

SYNC = 0xC8
LINK_STATISTICS, RC_CHANNELS, DEVICE_PING = 0x14, 0x16, 0x28
MSP_REQUEST, MSP_RESPONSE, ROTORFLIGHT_SENSORS = 0x7A, 0x7B, 0x88
LINK_INFO, SPORT = 0xF0, 0xF1                          # RADIO_LINK.md; not part of CRSF
USB, FLIGHT_CONTROLLER, RADIO, RECEIVER = 0x10, 0xC8, 0xEA, 0xEC
FORMAT_CRSF, FORMAT_SPORT = 1, 2
CONNECTED, TELEMETRY_ON, REQUESTS_ON = 1, 2, 4         # LINK_INFO flags

LOST_AFTER = 0.5           # s without a new RC frame
INFO_FOR = 3.0             # s a LINK_INFO holds
SETTLED = 1.5              # s with a link, until it is clear whether a LINK_INFO comes
DEFAULT_BUDGET = 100       # bytes/s for a dongle that does not tell: ExpressLRS 250 Hz, 1:8
SPORT_RATE = 600           # bytes/s asked of the firmware when its sensors are translated here
SPORT_RECORD = 8           # bytes: physical ID, type, sensor ID, value
SPORT_PER_FRAME = 7
SPORT_DATA, SPORT_READ, SPORT_WRITE, SPORT_REPLY = 0x10, 0x30, 0x31, 0x32
SPORT_SENSOR_ID, SPORT_REQUEST_ID = 0x1B, 0x0D         # physical IDs of Rotorflight on S.Port


def _crc_table(poly):
    table = []
    for crc in range(256):
        for _ in range(8):
            crc = (crc << 1 ^ poly if crc & 0x80 else crc << 1) & 0xFF
        table.append(crc)
    return bytes(table)


CRC8 = _crc_table(0xD5)


def crc8(data):
    crc = 0
    for b in data:
        crc = CRC8[crc ^ b]
    return crc


def frame(kind, payload=b''):
    body = bytes([kind]) + bytes(payload)
    if len(body) > 61:
        raise ValueError('CRSF frame too long')
    return bytes([SYNC, len(body) + 1]) + body + bytes([crc8(body)])


class Splitter:
    """Puts the frames of a byte stream together, however it was cut."""

    def __init__(self):
        self.buf = bytearray()
        self.bad = 0                     # bytes skipped

    def feed(self, data):
        """The complete, undamaged frames."""
        buf, frames, i = self.buf, [], 0
        buf += data
        while len(buf) - i >= 2:
            size = buf[i + 1] + 2
            if buf[i] == SYNC and 4 <= size <= 64:
                if len(buf) - i < size:
                    break
                f = bytes(buf[i:i + size])
                if crc8(f[2:-1]) == f[-1]:
                    frames.append(f)
                    i += size
                    continue
            i += 1
            self.bad += 1
        del buf[:i]
        return frames


def rc_frame(us):
    """RC_CHANNELS from up to 16 channels in microseconds."""
    bits = 0
    for i in range(16):
        ticks = round((us[i] - 1500) * 8 / 5 + 992) if i < len(us) else 992
        bits |= max(0, min(2047, ticks)) << 11 * i
    return frame(RC_CHANNELS, bits.to_bytes(22, 'little'))


def rc_channels(payload):
    bits = int.from_bytes(payload[:22], 'little')
    return [((bits >> 11 * i & 2047) - 992) * 5 / 8 + 1500 for i in range(16)]


def statistics_frame(quality, signal=0):
    """LINK_STATISTICS as a receiver sends them: quality in %, signal in dBm (0: unknown)."""
    rssi = max(0, min(255, -signal))
    return frame(LINK_STATISTICS, bytes([rssi, rssi, quality, 0, 0, 2, 2, rssi, quality, 0]))


Info = collections.namedtuple('Info', 'version flags budget dropped formats')


def info_frame(flags, budget, dropped=0, formats=FORMAT_CRSF):
    return frame(LINK_INFO, struct.pack('>4B2HB', USB, RECEIVER, 1, flags, budget, dropped & 0xFFFF, formats))


def parse_info(payload):
    """Info, or None. Fields that a later version appends are ignored."""
    return Info(*struct.unpack_from('>2B2HB', payload, 2)) if len(payload) >= 9 else None


def sport_frame(records, to=RECEIVER, sender=FLIGHT_CONTROLLER):
    return frame(SPORT, bytes([to, sender]) + b''.join(records))


def sport_record(sensor, value, kind=SPORT_DATA, physical=SPORT_SENSOR_ID):
    return struct.pack('<BBHI', physical, kind, sensor, value & 0xFFFFFFFF)


def parse_sport(payload):
    """The records of a SPORT frame, 8 bytes each."""
    return [payload[i:i + SPORT_RECORD] for i in range(2, len(payload) - SPORT_RECORD + 1, SPORT_RECORD)]


# --- Rotorflight's sensors: from its CRSF telemetry to its S.Port telemetry

# CRSF ID: (type, S.Port ID, divisor on CRSF, divisor on S.Port), from the firmware's
# telemetry/crsf.c and telemetry/smartport.c. T and t: 24 bits. S.Port ID None: it has none.
SENSORS = {
    0x1001: ('H', 0x5100, 1, 1),  # heartbeat
    0x1011: ('H', 0x0210, 1, 1),  # battery_voltage
    0x1012: ('H', 0x0200, 1, 10),  # battery_current
    0x1013: ('H', 0x5250, 1, 1),  # battery_consumption
    0x1014: ('B', 0x0600, 1, 1),  # battery_charge_level
    0x1020: ('B', 0x5260, 1, 1),  # battery_cell_count
    0x1021: ('B', 0x0910, 1, 1),  # battery_cell_voltage
    0x102F: ('cells', None, 1, 1),  # battery_cell_voltages
    0x1030: ('6s', None, 1, 1),  # control
    0x1031: ('h', 0x51A0, 10, 1),  # pitch_control
    0x1032: ('h', 0x51A1, 10, 1),  # roll_control
    0x1033: ('h', 0x51A2, 10, 1),  # yaw_control
    0x1034: ('h', 0x51A3, 10, 1),  # collective_control
    0x1035: ('b', 0x51A4, 10, 1),  # throttle_control
    0x1041: ('H', 0x0218, 10, 10),  # esc1_voltage
    0x1042: ('H', 0x0208, 10, 100),  # esc1_current
    0x1043: ('H', 0x5258, 1, 1),  # esc1_capacity
    0x1044: ('T', 0x0508, 1, 1),  # esc1_erpm
    0x1045: ('H', 0x5268, 1, 1),  # esc1_power
    0x1046: ('H', 0x5269, 1, 1),  # esc1_throttle
    0x1047: ('B', 0x0418, 10, 10),  # esc1_temp1
    0x1048: ('B', 0x0419, 10, 10),  # esc1_temp2
    0x1049: ('H', 0x0219, 10, 10),  # esc1_bec_voltage
    0x104A: ('H', 0x0229, 10, 1),  # esc1_bec_current
    0x104E: ('I', 0x5128, 1, 1),  # esc1_status
    0x104F: ('B', 0x5129, 1, 1),  # esc1_model
    0x1051: ('H', 0x021A, 10, 10),  # esc2_voltage
    0x1052: ('H', 0x020A, 10, 100),  # esc2_current
    0x1053: ('H', 0x525A, 1, 1),  # esc2_capacity
    0x1054: ('T', 0x050A, 1, 1),  # esc2_erpm
    0x1057: ('B', 0x041A, 10, 10),  # esc2_temp1
    0x105F: ('B', 0x512B, 1, 1),  # esc2_model
    0x1080: ('H', 0x0211, 10, 10),  # esc_voltage
    0x1081: ('H', 0x0901, 10, 10),  # bec_voltage
    0x1082: ('H', 0x0902, 10, 10),  # bus_voltage
    0x1083: ('H', 0x0900, 10, 10),  # mcu_voltage
    0x1090: ('H', 0x0201, 10, 100),  # esc_current
    0x1091: ('H', 0x0222, 10, 1),  # bec_current
    0x1092: ('H', None, 10, 1),  # bus_current
    0x1093: ('H', None, 10, 1),  # mcu_current
    0x10A0: ('B', 0x0401, 10, 10),  # esc_temp
    0x10A1: ('B', 0x0402, 10, 10),  # bec_temp
    0x10A3: ('B', 0x0400, 1, 1),  # mcu_temp
    0x10B1: ('h', 0x5210, 1, 1),  # heading
    0x10B2: ('t', 0x0100, 1, 1),  # altitude
    0x10B3: ('h', 0x0110, 1, 1),  # variometer
    0x10C0: ('H', 0x0500, 1, 1),  # headspeed
    0x10C1: ('H', 0x0501, 1, 1),  # tailspeed
    0x1100: ('3h', 0x0730, 1, 1),  # attitude
    0x1101: ('h', None, 10, 1),  # attitude_pitch
    0x1102: ('h', None, 10, 1),  # attitude_roll
    0x1103: ('h', None, 10, 1),  # attitude_yaw
    0x1110: ('3h', None, 1, 1),  # accel
    0x1111: ('h', 0x0700, 100, 1),  # accel_x
    0x1112: ('h', 0x0710, 100, 1),  # accel_y
    0x1113: ('h', 0x0720, 100, 1),  # accel_z
    0x1121: ('B', 0x0860, 1, 1),  # gps_sats
    0x1122: ('B', None, 1, 1),  # gps_pdop
    0x1123: ('B', None, 1, 1),  # gps_hdop
    0x1124: ('B', None, 1, 1),  # gps_vdop
    0x1125: ('2i', 0x0800, 1, 1),  # gps_coord
    0x1126: ('h', 0x0820, 10, 1),  # gps_altitude
    0x1127: ('h', 0x0840, 1, 1),  # gps_heading
    0x1128: ('H', 0x0830, 1, 1),  # gps_groundspeed
    0x1129: ('H', None, 1, 1),  # gps_home_distance
    0x112A: ('h', None, 1, 1),  # gps_home_direction
    0x1141: ('B', 0x51D0, 10, 10),  # cpu_load
    0x1142: ('B', 0x51D1, 10, 10),  # sys_load
    0x1143: ('B', 0x51D2, 10, 10),  # rt_load
    0x1200: ('B', 0x5120, 1, 1),  # model_id
    0x1201: ('H', 0x5121, 1, 1),  # flight_mode
    0x1202: ('B', 0x5122, 1, 1),  # arming_flags
    0x1203: ('I', 0x5123, 1, 1),  # arming_disable_flags
    0x1204: ('B', 0x5124, 1, 1),  # rescue_state
    0x1205: ('B', 0x5125, 1, 1),  # governor_state
    0x1211: ('B', 0x5130, 1, 1),  # pid_profile
    0x1212: ('B', 0x5131, 1, 1),  # rates_profile
    0x1213: ('B', 0x5132, 1, 1),  # led_profile
    0x1214: ('B', 0x5133, 1, 1),  # battery_profile
    0x1220: ('Hi', 0x5110, 1, 1),  # adjfunc
    0x1230: ('I', 0x5140, 1, 1),  # system_status
    0x1231: ('I', 0x5141, 1, 1),  # system_config
    0xDB00: ('i', 0x52F0, 1, 1),  # debug_0
    0xDB01: ('i', 0x52F1, 1, 1),  # debug_1
    0xDB02: ('i', 0x52F2, 1, 1),  # debug_2
    0xDB03: ('i', 0x52F3, 1, 1),  # debug_3
    0xDB04: ('i', 0x52F4, 1, 1),  # debug_4
    0xDB05: ('i', 0x52F5, 1, 1),  # debug_5
    0xDB06: ('i', 0x52F6, 1, 1),  # debug_6
    0xDB07: ('i', 0x52F8, 1, 1),  # debug_7
}


def _read(kind, data, i):
    """(value, next index); IndexError or struct.error at the end of the data."""
    if kind in 'Tt':
        if i + 3 > len(data):
            raise IndexError
        return int.from_bytes(data[i:i + 3], 'big', signed=kind == 't'), i + 3
    if kind == 'cells':
        return None, i + 1 + data[i]
    values = struct.unpack_from('>' + kind, data, i)
    return values[0] if len(values) == 1 else values, i + struct.calcsize('>' + kind)


def rotorflight_sensors(payload):
    """The (CRSF ID, value) of a ROTORFLIGHT_SENSORS frame; stops at an ID it does not know."""
    found, i = [], 3                     # destination, origin, frame counter
    try:
        while i + 2 <= len(payload):
            sensor = payload[i] << 8 | payload[i + 1]
            if sensor == 0x1000:         # none: a frame may begin with it
                i += 2
                continue
            if sensor not in SENSORS:
                break
            value, i = _read(SENSORS[sensor][0], payload, i + 2)
            found.append((sensor, value))
    except (IndexError, struct.error):
        pass
    return found


def to_sport(sensor, value):
    """The (S.Port ID, value) pairs the firmware sends for this sensor on S.Port."""
    _, sport, multiply, divide = SENSORS[sensor]
    if sport is None:
        return []
    if sensor == 0x1021:                 # cell voltage: 2.00 V and up in one byte
        value += 200
    elif sensor == 0x1100:               # attitude: roll and pitch in one value
        pitch, roll, _ = value
        value = (roll * 10 & 0xFFFF) | (pitch * 10 & 0xFFFF) << 16
    elif sensor == 0x1125:               # position: two values, minutes / 10000
        return [(sport, abs(v) * 6 // 100 | (v < 0) << 30 | is_lon << 31) for is_lon, v in enumerate(value)]
    elif sensor == 0x1127:
        value *= 10
    elif sensor == 0x1128:               # cm/s to 0.001 kn
        value = value * 19438 // 1000
    elif sensor == 0x1220:               # adjustment: function and value
        return [(sport, value[0]), (sport + 1, value[1])]
    elif multiply != divide:
        value = math.trunc(value * multiply / divide)
    return [(sport, value)]


class MspToSport:
    """Cuts the firmware's MSP replies, up to 58 bytes a piece on CRSF, into S.Port's 6."""

    def __init__(self):
        self.left = None                 # bytes of the reply still to come; None: no reply
        self.seq = 0

    def feed(self, piece):
        """One MSP_RESPONSE payload without its addresses -> the S.Port records ready to go."""
        if len(piece) < 2:
            return []
        status, body = piece[0], piece[1:]
        if status & 0x10:
            size = self.total(status >> 5 & 3, body)
            if size is None:
                self.left = None
                return []
            self.left, self.data, self.head = size, b'', status & 0xF0
        if self.left is None:
            return []
        body = body[:self.left]
        self.left -= len(body)
        self.data += body
        records = []
        while len(self.data) >= 5 or (self.data and not self.left):
            part, self.data = self.data[:5], self.data[5:]
            chunk = bytes([self.head | self.seq]) + part.ljust(5, b'\0')
            records.append(bytes([SPORT_SENSOR_ID, SPORT_REPLY]) + chunk)
            self.seq = self.seq + 1 & 0x0F
            self.head &= 0xE0            # only the first one has the start bit
        if not self.left:
            self.left = None
        return records

    @staticmethod
    def total(version, body):
        """Length of the whole reply with its header (firmware: telemetry/msp_shared.c)."""
        try:
            if version == 1:
                return 4 + body[2] + 256 * body[3] if body[0] == 0xFF else 2 + body[0]
            if version == 3:
                return 5 + body[3] + 256 * body[4] if body[2] == 0xFF else 3 + body[2]
            return 5 + body[3] + 256 * body[4]
        except IndexError:
            return None


# --- the two ends

class Dongle:
    """What is known of the dongle at the other end of one connection."""

    def __init__(self, clock=time.monotonic):
        self.clock = clock
        self.splitter = Splitter()
        self.info, self.info_at = None, -math.inf
        self.quality, self.signal = 100, 0                 # until its link statistics say
        self.statistics = False
        self.channels, self.channels_at = [], -math.inf
        self.requests = collections.deque(maxlen=64)       # frames for the firmware
        self.budget_setting = DEFAULT_BUDGET
        self.linked_since = None
        self.frames = 0

    def receive(self, data):
        """Bytes from the dongle. True if they had new stick positions."""
        new = False
        for f in self.splitter.feed(data):
            self.frames += 1
            kind, payload, now = f[2], f[3:-1], self.clock()
            if kind == RC_CHANNELS and len(payload) >= 22:
                self.channels, self.channels_at, new = rc_channels(payload), now, True
            elif kind == LINK_INFO:
                info = parse_info(payload)
                if info:
                    self.info, self.info_at = info, now
            elif kind == LINK_STATISTICS and len(payload) >= 10:
                self.quality, self.signal, self.statistics = min(payload[2], 100), -payload[0], True
            elif kind == SPORT:
                for r in parse_sport(payload):
                    # MSP of Rotorflight's scripts: the same pieces as on CRSF, 6 bytes each
                    if r[0] & 0x1F == SPORT_REQUEST_ID and r[1] in (SPORT_READ, SPORT_WRITE):
                        self.requests.append(frame(MSP_REQUEST, bytes([FLIGHT_CONTROLLER, RADIO]) + r[2:]))
            elif DEVICE_PING <= kind < LINK_INFO:
                self.requests.append(f)
        if self.linked_since is None and self.linked:
            self.linked_since = self.clock()
        return new

    @property
    def known(self):
        """The dongle's LINK_INFO while it is current, else None: an ordinary receiver."""
        return self.info if self.clock() - self.info_at < INFO_FOR else None

    @property
    def linked(self):
        if self.channels:
            return self.clock() - self.channels_at < LOST_AFTER
        info = self.known                                  # it leaves the sticks to its joystick
        return bool(info and info.flags & CONNECTED)

    @property
    def sport(self):
        info = self.known
        return bool(info and info.formats & (FORMAT_CRSF | FORMAT_SPORT) == FORMAT_SPORT)

    @property
    def telemetry_on(self):
        info = self.known
        return self.linked and (info is None or bool(info.flags & TELEMETRY_ON))

    @property
    def budget(self):
        info = self.known
        return info.budget if info and info.budget else self.budget_setting

    @property
    def rate(self):
        """Bytes/s to ask of the firmware; None while that is not clear."""
        # taken first: if the LINK_INFO expires right after it, the check below still sees that
        rate, now = SPORT_RATE if self.sport else self.budget, self.clock()
        if not self.linked or now - self.linked_since < SETTLED:
            return None
        if self.info and 0 <= now - self.info_at - INFO_FOR < SETTLED:
            return None                                    # its LINK_INFO is late; after that, an ordinary receiver
        return rate

    def status(self):
        info = self.known
        return {'frames': self.frames, 'linked': self.linked, 'lost': self.linked_since is not None and not self.linked,
                'told': info is not None, 'format': 'S.Port' if self.sport else 'CRSF', 'budget': self.budget,
                'telemetry': self.telemetry_on, 'quality': self.quality if self.statistics else None, 'dropped': info.dropped if info else None}


class Telemetry:
    """The firmware's frames on their way to the dongle, in its format and within its budget."""

    def __init__(self):
        self.reply = MspToSport()
        self.values = collections.OrderedDict()            # (S.Port ID, which of two) -> value
        self.replies = collections.deque()
        self.allowance = 0.0

    def translate(self, f):
        if f[2] == ROTORFLIGHT_SENSORS:
            for sensor, value in rotorflight_sensors(f[3:-1]):
                for i, (sport, v) in enumerate(to_sport(sensor, value)):
                    self.values[sport, i] = v              # the newest value, at its old place
        elif f[2] == MSP_RESPONSE:
            self.replies.extend(self.reply.feed(f[5:-1]))

    def pace(self, dongle, dt):
        """The S.Port records that may go now. Replies first: a script waits for them."""
        self.allowance = min(self.allowance + dongle.budget * dt, 2 * SPORT_RECORD)
        records = []
        while self.allowance >= SPORT_RECORD and (self.replies or self.values):
            self.allowance -= SPORT_RECORD
            if self.replies:
                records.append(self.replies.popleft())
            else:
                (sport, _), value = self.values.popitem(last=False)
                records.append(sport_record(sport, value))
        return records


class RadioLink:
    """Joins the page's connection to the dongle (its own threads) with the firmware's UART
    (the flight loop). One connection at a time: the newest."""

    def __init__(self):
        self.lock = threading.Lock()
        self.dongle = None
        self.out = None                  # queue of the current connection
        self.setup = 'ok'                # what the page shows: ok, wait (firmware restarts), land
        self.sent = 0                    # bytes of telemetry handed to the dongle
        self.dropped = 0
        self.firmware_gone()

    # --- the page's side

    def attach(self):
        """A new connection to a dongle -> (dongle, queue of what goes to the page). The one
        before gets None, its end."""
        with self.lock:
            if self.out:
                self._put(self.out, None)
            self.dongle, self.out = Dongle(), queue.Queue(maxsize=256)
            self.telemetry, self.sent, self.dropped = Telemetry(), 0, 0
            return self.dongle, self.out

    def detach(self, out):
        with self.lock:
            self._put(out, None)
            if self.out is out:
                self.dongle = self.out = None

    def receive(self, out, message):
        """Bytes from the dongle, or the page's settings as text."""
        with self.lock:
            if self.out is not out:
                return
            dongle = self.dongle
            if isinstance(message, bytes):
                if dongle.receive(message):
                    self._put(out, json.dumps({'channels': [round(c, 1) for c in dongle.channels]}))
                return
        try:
            budget = json.loads(message)['budget']
            if isinstance(budget, int) and 10 <= budget <= 50000:
                dongle.budget_setting = budget
        except (ValueError, KeyError, TypeError):
            pass

    def status(self):
        with self.lock:
            if not self.dongle:
                return None
            return json.dumps({**self.dongle.status(), 'setup': self.setup, 'sent': self.sent, 'late': self.dropped})

    def _put(self, out, item):
        """A page that does not read loses the oldest instead of holding the flight up."""
        while True:
            try:
                return out.put_nowait(item)
            except queue.Full:
                try:
                    out.get_nowait()
                    self.dropped += 1
                except queue.Empty:
                    pass

    # --- the firmware's side, from the flight loop

    def rate(self):
        """Bytes/s of telemetry wanted of the firmware, None without a radio."""
        with self.lock:
            return self.dongle.rate if self.dongle else None

    def firmware_gone(self):
        """What was meant for it is not for the next one, which can be another heli's."""
        with self.lock:
            self.from_fc = Splitter()
            self.telemetry = Telemetry()
            self.firmware_new = True

    def exchange(self, uart, rc, dt, statistics):
        """Every dt of simulated time: sticks and requests to the firmware, telemetry back.
        rc: channels in us. statistics: send the link statistics as well."""
        with self.lock:
            dongle = self.dongle
            if self.firmware_new and dongle:
                dongle.requests.clear()                    # from before it ran
            self.firmware_new = False
            data = rc_frame(rc)
            if statistics:
                data += statistics_frame(dongle.quality, dongle.signal) if dongle and dongle.linked else statistics_frame(100)
            if dongle:
                data += b''.join(dongle.requests)
                dongle.requests.clear()
            try:
                uart.send(data)
                frames = self.from_fc.feed(uart.recv(4096))
            except BlockingIOError:
                frames = []
            except OSError:                                # rebooting: the loop sees it end
                return
            if not dongle:
                return
            if not dongle.telemetry_on:
                self.telemetry = Telemetry()               # nothing old when the radio is back
                return
            if dongle.sport:
                for f in frames:
                    self.telemetry.translate(f)
                records = self.telemetry.pace(dongle, dt)
                frames = [sport_frame(records[i:i + SPORT_PER_FRAME]) for i in range(0, len(records), SPORT_PER_FRAME)]
            if frames:
                data = b''.join(frames)
                self.sent += len(data)
                self._put(self.out, data)


def firmware_commands(rate):
    """The CLI commands that make the firmware's UART3 a CRSF receiver with `rate` bytes/s of
    telemetry. It counts in slots of 5 bytes, link_rate / link_ratio of them per second."""
    return ['feature -RX_MSP', 'feature RX_SERIAL', 'feature TELEMETRY', 'serial 2 64 115200 57600 0 115200',
            'set serialrx_provider = CRSF', 'set crsf_telemetry_mode = CUSTOM',
            'set crsf_telemetry_link_rate = %d' % rate, 'set crsf_telemetry_link_ratio = 5']


def rate_fits(configured, wanted):
    """Restarting the firmware for every small change of the radio's rate would be a nuisance."""
    return configured is not None and wanted / 2 <= configured <= wanted
