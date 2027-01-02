#!/usr/bin/env python3
"""
Checks that a heli keeps its settings when the firmware changes (heli/settings.py), against a
real SITL:

    python3 tests/settings_check.py <rotorflight_SITL.elf> [<another rotorflight_SITL.elf>]

Without another one it is the same with a byte behind it, and the store is taken away from it: it
starts with its defaults, as a firmware does that cannot read the store. Takes half a minute.
"""
import os
import shutil
import sys
import tempfile
from types import SimpleNamespace

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'heli'))
import fly  # noqa: E402
import settings  # noqa: E402

CHANGED = ['profile 0', 'set pitch_p_gain = 77', 'profile 1', 'set pitch_p_gain = 33', 'set gov_headspeed = 1555',
           'rateprofile 1', 'set roll_rc_rate = 33', 'set name = MY HELI', 'aux 3 0 3 1500 2100 0 0', 'profile 2']


class Forgetful(settings.Keeper):
    """With a new firmware that cannot read the store of the old one."""
    unread = True

    def dump(self, elf):
        if elf == self.fw.elf and self.unread:
            self.unread = False
            os.remove(os.path.join(self.fw.rundir, 'eeprom.bin'))
            self.fw._launch('defaults', False)
            self.fw.proc.wait(30)
            self.fw.log.close()
        return super().dump(elf)


def main():
    elf, failed = os.path.abspath(sys.argv[1]), []

    def check(what, ok, detail=''):
        print('%s settings: %s%s' % ('PASS' if ok else 'FAIL', what, ' (%s)' % detail if detail else ''), flush=True)
        if not ok:
            failed.append(what)

    with tempfile.TemporaryDirectory(prefix='settings-check-', ignore_cleanup_errors=True) as folder:
        other, work = os.path.join(folder, 'other.elf'), os.path.join(folder, 'work')
        shutil.copy(sys.argv[2] if len(sys.argv) > 2 else elf, other)
        with open(other, 'ab') as f:
            f.write(b'\0')
        a = SimpleNamespace(dir=work, gps=None, servos='ideal', gyro_chip=None, vibration=None, headspeed=None, cli=[])

        def boot(elf, keeper=settings.Keeper, gps=False):
            fw = fly.Craft('fbl700', fly.HELIS['fbl700'], elf, a).fw
            fw.with_gps = gps
            fly.Keeper = keeper
            fw._boot()
            fw.close()
            check('the heli is ready with %s' % os.path.basename(elf), fw.ready and not fw.error, fw.error or '')
            return fw

        def stored(fw):
            return settings.parse(settings.Keeper(fw).dump(fw.elf))

        fw = boot(elf)
        fw._cli(CHANGED)
        mine = stored(fw)
        wanted = [s for s in settings.parse('\n'.join(CHANGED)) if s[0] != s[1]]
        here = {line for _, line in mine}
        check('the changes are stored', all(line in here for _, line in wanted))

        fw = boot(other, Forgetful)
        lost = settings.missing(mine, stored(fw))
        if len(sys.argv) > 2:
            lost = [s for s in lost if s[1] in CHANGED]
        check('another firmware has all of them', not lost, ', '.join(line for _, line in lost[:5]))
        check('and the same profile selected', [s for s in stored(fw) if s[0] == s[1]][-2:] == [s for s in mine if s[0] == s[1]][-2:])
        rundir = fw.rundir
        check('they are kept as text', os.path.isfile(os.path.join(rundir, 'settings.txt')))
        check('only the firmware in use is kept', os.listdir(os.path.join(work, 'elf')) == [settings.firmware_id(other) + '.elf'])
        before = os.stat(os.path.join(rundir, 'config.log')).st_mtime_ns
        fw = boot(elf)
        if len(sys.argv) < 3:
            check('a store that can be read is left alone', os.stat(os.path.join(rundir, 'config.log')).st_mtime_ns == before)
        check('back with the first one they are all there', not [s for s in settings.missing(mine, stored(fw)) if len(sys.argv) < 3 or s[1] in CHANGED])

        # interrupted on the way to another firmware, which has its defaults in the store by then
        os.replace(os.path.join(rundir, 'eeprom.bin'), os.path.join(rundir, 'eeprom.old'))
        shutil.copy(os.path.join(rundir, 'firmware'), os.path.join(rundir, 'firmware.old'))
        fw = boot(elf)
        check('interrupted, then back with the first one: still there',
              not [s for s in settings.missing(mine, stored(fw)) if len(sys.argv) < 3 or s[1] in CHANGED])
        check('and nothing is left of it', not os.path.exists(os.path.join(rundir, 'eeprom.old')))

        # interrupted when the new one was complete, with only the old store still to be removed
        fw = boot(other, Forgetful)
        with open(os.path.join(rundir, 'eeprom.old'), 'wb') as f:
            f.write(b'the old store')
        with open(os.path.join(rundir, 'firmware.old'), 'w') as f:
            f.write(settings.firmware_id(elf) + '\n')
        fw = boot(other)
        check('interrupted at the very end: the new store stays',
              not [s for s in settings.missing(mine, stored(fw)) if len(sys.argv) < 3 or s[1] in CHANGED])
        check('and the old one is gone', not os.path.exists(os.path.join(rundir, 'eeprom.old')))
        fw = boot(elf)

        # the old firmware is there and does not run: the new one may read a part only, so all is kept
        class Mute(settings.Keeper):
            def dump(self, which):
                if which != self.fw.elf:
                    raise RuntimeError('does not run')
                return super().dump(which)
        fw = boot(other, Mute)
        check('settings that could not be compared are kept', os.path.isfile(os.path.join(rundir, 'eeprom.unread')))
        check('with the firmware that can read them',
              settings.firmware_id(elf) + '.elf' in os.listdir(os.path.join(work, 'elf')))
        for name in ('eeprom.unread', 'firmware.unread'):
            os.remove(os.path.join(rundir, name))
        fw = boot(elf)

        # no copy of the firmware that wrote them: nothing can read them any more
        shutil.rmtree(os.path.join(work, 'elf'))
        fw = boot(other, Forgetful)
        there = {line for _, line in stored(fw)}
        check('without the old firmware: the original settings, not the defaults',
              'aux 0 0 0 1700 2100 0 0' in there and 'set gov_mode = ELECTRIC' in there and 'set name = MY HELI' not in there)
        check('and the store that nothing could read is kept', os.path.isfile(os.path.join(rundir, 'eeprom.unread')))

        # the GPS: fly.py sets it up once for every firmware, but not over what somebody changed
        a.dir = os.path.join(folder, 'gps')

        def gps_lines(fw):
            return {line for _, line in stored(fw)} & {*fly.gnss.firmware_commands(fw.gps_provider), *off}
        off = ['feature -GPS', 'serial 3 0 115200 57600 0 115200']
        fw = boot(elf, gps=True)
        made = set(fly.gnss.firmware_commands(fw.gps_provider))
        check('the GPS is set up', made <= gps_lines(fw), fw.gps_provider)
        fw = boot(other, gps=True)
        check('with another firmware, too', set(fly.gnss.firmware_commands(fw.gps_provider)) <= gps_lines(fw), fw.gps_provider)
        fw._cli(off)
        before = stored(fw)
        fw = boot(elf, gps=True)
        check('a GPS that somebody turned off stays off', fw.gps_configured and 'feature GPS' not in gps_lines(fw)
              and off[1] in gps_lines(fw), ', '.join(sorted(gps_lines(fw))))
        check('and nothing else changed', len(sys.argv) > 2 or not settings.missing(before, stored(fw)))

        # back to the original settings: what was set up for the radio and the GPS is gone as well
        shutil.rmtree(os.path.join(a.dir, 'elf'))
        with open(os.path.join(fw.rundir, 'radio'), 'w') as f:
            f.write('1000\n')
        fw = boot(other, Forgetful, gps=True)
        check('after a fresh start the GPS is set up again', set(fly.gnss.firmware_commands(fw.gps_provider)) <= gps_lines(fw))
        check('and the radio will be', fw.radio_configured is None)
    print('%d failed' % len(failed))
    return 1 if failed else 0


if __name__ == '__main__':
    sys.exit(main())
