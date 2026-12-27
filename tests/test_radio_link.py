"""The radio link's protocol (heli/radio_link.py) alone, and the test vectors of RADIO_LINK.md."""
import os
import re
import struct
import sys
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'heli'))
import radio_link as rl  # noqa: E402


class Clock:
    t = 100.0

    def __call__(self):
        return self.t


def sensors(*pairs):
    """A frame of Rotorflight's sensors: (CRSF ID, struct format, values...)."""
    data = b''.join(struct.pack('>H' + fmt, sensor, *values) for sensor, fmt, *values in pairs)
    return rl.frame(rl.ROTORFLIGHT_SENSORS, bytes([rl.RADIO, rl.FLIGHT_CONTROLLER, 7]) + data)


def linked(clock, info=None, **extra):
    """A dongle with a radio, that sent its LINK_INFO if there is one."""
    d = rl.Dongle(clock)
    if info:
        d.receive(rl.info_frame(7, extra.get('budget', 160), formats=info))
    d.receive(rl.rc_frame([1500] * 16))
    return d


class Frames(unittest.TestCase):

    def test_document(self):
        """Every frame printed in RADIO_LINK.md is a good one."""
        with open(os.path.join(ROOT, 'RADIO_LINK.md'), encoding='utf-8') as f:
            vectors = [bytes.fromhex(m) for m in re.findall(r'`(C8(?: [0-9A-F]{2}){3,})`', f.read())]
        self.assertGreater(len(vectors), 12)
        for v in vectors:
            self.assertEqual(rl.Splitter().feed(v), [v], v.hex(' '))

    def test_any_cut(self):
        frames = [rl.rc_frame([1500] * 16), rl.statistics_frame(99, -60), rl.frame(0x5F, bytes(60)), rl.frame(0x28, b'\0\xea')]
        for size in (1, 7, 62, 64, 1000):
            s, got, data = rl.Splitter(), [], b''.join(frames)
            for i in range(0, len(data), size):
                got += s.feed(data[i:i + size])
            self.assertEqual(got, frames, size)
            self.assertEqual(s.bad, 0)

    def test_damage(self):
        good = rl.rc_frame([1500] * 16)
        for bad in (good[:-1] + b'\x55', good[:9], b'\xc8\x00', b'\xc8\x3f' + bytes(5), bytes(range(200))):
            s = rl.Splitter()
            got = s.feed(bad + good + good + good)
            self.assertGreaterEqual(got.count(good), 2, bad.hex(' '))
        self.assertRaises(ValueError, rl.frame, 1, bytes(61))

    def test_sticks(self):
        us = [1000 + 60 * i for i in range(16)]
        for a, b in zip(us, rl.rc_channels(rl.rc_frame(us)[3:-1])):
            self.assertAlmostEqual(a, b, delta=0.32)

    def test_info(self):
        f = rl.info_frame(7, 160, 70000, rl.FORMAT_SPORT)
        info = rl.Info(1, 7, 160, 70000 & 0xFFFF, rl.FORMAT_SPORT)
        self.assertEqual(rl.parse_info(f[3:-1]), info)
        self.assertEqual(rl.parse_info(f[3:-1] + b'more'), info)      # a later version
        self.assertIsNone(rl.parse_info(f[3:9]))


class DongleState(unittest.TestCase):

    def test_ordinary_receiver(self):
        clock = Clock()
        d = linked(clock)
        self.assertTrue(d.linked and d.telemetry_on)
        self.assertFalse(d.sport)
        self.assertIsNone(d.rate)                    # a LINK_INFO may still come
        clock.t += 0.4
        d.receive(rl.statistics_frame(97, -70))
        self.assertTrue(d.linked)
        clock.t += 0.2
        self.assertFalse(d.linked or d.telemetry_on)
        self.assertTrue(d.status()['lost'])
        clock.t += 2
        self.assertTrue(d.receive(rl.rc_frame([1500] * 16)))
        self.assertEqual((d.linked, d.rate, d.quality, d.signal), (True, rl.DEFAULT_BUDGET, 97, -70))

    def test_dongle_that_is_a_joystick(self):
        """No channels on the link: its LINK_INFO says whether there is a radio."""
        clock = Clock()
        d = rl.Dongle(clock)
        d.receive(rl.info_frame(0, 160, formats=rl.FORMAT_SPORT))
        self.assertFalse(d.linked)
        d.receive(rl.info_frame(7, 160, formats=rl.FORMAT_SPORT))
        self.assertTrue(d.linked and d.sport and d.telemetry_on)
        clock.t += 1.6
        self.assertEqual(d.rate, rl.SPORT_RATE)
        d.receive(rl.info_frame(rl.CONNECTED, 160, formats=rl.FORMAT_SPORT))
        self.assertFalse(d.telemetry_on)
        clock.t += rl.INFO_FOR
        self.assertFalse(d.linked)
        self.assertIsNone(d.rate)                    # silent, not suddenly an ordinary receiver

    def test_link_info_ends_while_the_sticks_go_on(self):
        clock = Clock()
        d = linked(clock, rl.FORMAT_SPORT)
        rates = []
        for _ in range(100):                         # 10 s
            clock.t += 0.1
            d.receive(rl.rc_frame([1500] * 16))
            rates.append(d.rate)
        self.assertEqual(rates[20], rl.SPORT_RATE)
        self.assertEqual(rates[35], None)            # late, or gone?
        self.assertEqual((rates[-1], d.sport), (rl.DEFAULT_BUDGET, False))

    def test_requests(self):
        d = linked(Clock())
        ping, private = rl.frame(rl.DEVICE_PING, b'\0\xea'), rl.info_frame(7, 100)
        d.receive(ping + private + rl.statistics_frame(100) + rl.frame(0x5F, b'\0\0') + rl.frame(0x05))
        self.assertEqual(list(d.requests), [ping, rl.frame(0x5F, b'\0\0')])

    def test_rate(self):
        self.assertFalse(rl.rate_fits(None, 100))
        self.assertTrue(rl.rate_fits(100, 100) and rl.rate_fits(100, 146))
        self.assertFalse(rl.rate_fits(146, 100) or rl.rate_fits(100, 300))


class SPort(unittest.TestCase):

    def test_sensors(self):
        f = sensors((0x1011, 'H', 2280), (0x1012, 'H', 4150), (0x1014, 'B', 63), (0x1035, 'b', -7), (0x10A0, 'B', 61),
                    (0x1021, 'B', 180), (0x10C0, 'H', 1800), (0x1090, 'H', 415), (0x1203, 'I', 0x80000001))
        got = [pair for s, v in rl.rotorflight_sensors(f[3:-1]) for pair in rl.to_sport(s, v)]
        self.assertEqual(got, [(0x0210, 2280), (0x0200, 415), (0x0600, 63), (0x51A4, -70), (0x0401, 61), (0x0910, 380),
                               (0x0500, 1800), (0x0201, 41), (0x5123, 0x80000001)])

    def test_odd_ones(self):
        f = sensors((0x102F, '4B', 3, 1, 2, 3), (0x1100, '3h', -5, 12, 900), (0x1125, '2i', 475000000, -82500000),
                    (0x1220, 'Hi', 14, -3), (0x10B2, '3s', b'\xff\xff\x9c'))
        got = [pair for s, v in rl.rotorflight_sensors(f[3:-1]) for pair in rl.to_sport(s, v)]
        self.assertEqual(got, [(0x0730, 0xFFCE0078), (0x0800, 28500000), (0x0800, 0xC0000000 | 4950000),
                               (0x5110, 14), (0x5111, -3), (0x0100, -100)])
        self.assertEqual(rl.rotorflight_sensors(f[3:7]), [])                     # cut short
        self.assertEqual(rl.rotorflight_sensors(sensors((0x7777, 'B', 1))[3:-1]), [])

    def test_every_sensor(self):
        for sensor, (kind, sport, _, _) in rl.SENSORS.items():
            size = 1 if kind == 'cells' else 3 if kind in 'Tt' else struct.calcsize('>' + kind)
            found = rl.rotorflight_sensors(bytes(3) + struct.pack('>H', sensor) + bytes(size))
            self.assertEqual([s for s, _ in found], [sensor])
            for _, v in rl.to_sport(*found[0]):
                self.assertEqual(len(rl.sport_record(sport, v)), 8)

    def test_msp_reply(self):
        """However the firmware cuts a reply, S.Port gets it whole, in numbered pieces of 6."""
        data = bytes(range(1, 41))
        for version, head in ((1, bytes([40, 112])), (2, bytes([0, 112, 0, 40, 0])), (3, bytes([112, 0, 40]))):
            whole, pieces, seq = head + data, [], 5
            for i in range(0, len(whole), 20):
                pieces.append(bytes([version << 5 | (0x10 if i == 0 else 0) | seq + i // 20]) + whole[i:i + 20])
            m = rl.MspToSport()
            records = [r for p in pieces for r in m.feed(p)]
            self.assertEqual({(r[0], r[1]) for r in records}, {(0x1B, 0x32)})
            self.assertEqual([r[2] for r in records], [version << 5 | (0x10 if i == 0 else 0) | i for i in range(len(records))])
            self.assertEqual(b''.join(r[3:] for r in records)[:len(whole)], whole)
            self.assertEqual(len(records), -(-len(whole) // 5))
            self.assertEqual(m.feed(bytes([version << 5 | 9, 1])), [])            # nothing after the end
        self.assertEqual(rl.MspToSport().feed(b'\x30\xff'), [])

    def test_request(self):
        """A script's request arrives at the firmware as over CRSF."""
        d = linked(Clock(), rl.FORMAT_SPORT)
        read = bytes([0x0D, rl.SPORT_READ, 0x30, 0, 1, 0, 0, 0])
        other = bytes([0x05, rl.SPORT_READ, 0x30, 0, 1, 0, 0, 0])                 # another device's
        d.receive(rl.sport_frame([other, read], rl.FLIGHT_CONTROLLER, rl.RECEIVER))
        self.assertEqual(list(d.requests), [rl.frame(rl.MSP_REQUEST, bytes([0xC8, 0xEA, 0x30, 0, 1, 0, 0, 0]))])

    def test_budget(self):
        """No more than the link carries, the newest value of each sensor, replies first."""
        d, t = linked(Clock(), rl.FORMAT_SPORT, budget=160), rl.Telemetry()
        sent = []
        for i in range(500):                         # 5 s
            t.translate(sensors((0x1011, 'H', i), (0x10C0, 'H', i), (0x1012, 'H', i)))
            if i == 300:
                t.replies.append(b'reply...')
            sent += [(i, r) for r in t.pace(d, 0.01)]
        self.assertLessEqual(8 * len(sent), 160 * 5 + 16)
        self.assertGreater(8 * len(sent), 160 * 5 * 0.95)
        self.assertEqual(sent[-1][1][4:], struct.pack('<I', sent[-1][0]) if sent[-1][1][2:4] != b'\0\2' else sent[-1][1][4:])
        self.assertEqual({r[2:4] for _, r in sent if r != b'reply...'}, {b'\x10\2', b'\0\5', b'\0\2'})
        after = [r for i, r in sent if i >= 300]
        self.assertEqual(after[0], b'reply...')


class Uart:
    """The firmware's end."""

    def __init__(self):
        self.got, self.gives = b'', b''

    def send(self, data):
        self.got += data
        return len(data)

    def recv(self, _):
        if not self.gives:
            raise BlockingIOError
        data, self.gives = self.gives, b''
        return data


class Link(unittest.TestCase):

    def test_both_ways(self):
        link, uart = rl.RadioLink(), Uart()
        self.assertIsNone(link.status())
        link.exchange(uart, [1500] * 8, 0.01, False)
        self.assertEqual([f[2] for f in rl.Splitter().feed(uart.got)], [rl.RC_CHANNELS])
        dongle, out = link.attach()
        answer = rl.frame(0x29, b'\xea\xc8RF\0')
        uart.gives = answer
        link.exchange(uart, [1500] * 8, 0.01, True)              # no radio yet: nothing goes out
        self.assertTrue(out.empty())
        link.receive(out, rl.rc_frame([1500] * 16) + rl.frame(rl.DEVICE_PING, b'\0\xea'))
        self.assertIn('"channels": [1500.0', out.get_nowait())
        uart.got, uart.gives = b'', answer
        link.exchange(uart, [1500] * 8, 0.01, True)
        self.assertEqual([f[2] for f in rl.Splitter().feed(uart.got)], [rl.RC_CHANNELS, rl.LINK_STATISTICS, rl.DEVICE_PING])
        self.assertEqual(out.get_nowait(), answer)
        link.receive(out, '{"budget": 200}')
        self.assertEqual(dongle.budget, 200)
        for nonsense in ('', '[]', '{"budget": "x"}', '{"budget": -1}'):
            link.receive(out, nonsense)
        self.assertEqual(dongle.budget, 200)

    def test_requests_stay_with_their_firmware(self):
        """What a script sent to one heli must not change the settings of the next."""
        link, first, second = rl.RadioLink(), Uart(), Uart()
        _, out = link.attach()
        ping = rl.frame(rl.DEVICE_PING, b'\0\xea')
        link.exchange(first, [1500] * 8, 0.01, False)
        link.receive(out, ping)
        link.firmware_gone()
        link.receive(out, ping)                      # while the next one boots
        link.exchange(second, [1500] * 8, 0.01, False)
        self.assertEqual([f[2] for f in rl.Splitter().feed(second.got)], [rl.RC_CHANNELS])
        link.receive(out, ping)
        link.exchange(second, [1500] * 8, 0.01, False)
        self.assertEqual([f[2] for f in rl.Splitter().feed(second.got)], [rl.RC_CHANNELS] * 2 + [rl.DEVICE_PING])

    def test_newest_page(self):
        link = rl.RadioLink()
        _, old = link.attach()
        dongle, new = link.attach()
        self.assertIsNone(old.get_nowait())
        link.receive(old, rl.rc_frame([1500] * 16))
        self.assertFalse(dongle.linked)
        link.detach(old)
        self.assertIs(link.out, new)

    def test_page_that_does_not_read(self):
        link = rl.RadioLink()
        dongle, out = link.attach()
        for _ in range(1000):
            link.receive(out, rl.rc_frame([1500] * 16))
        self.assertEqual(out.qsize(), 256)
        self.assertGreater(link.dropped, 700)


if __name__ == '__main__':
    unittest.main()
