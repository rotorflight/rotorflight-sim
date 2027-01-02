"""
Keeps a heli's settings when the firmware changes.

The SITL stores its settings as the firmware's binary parameter groups. Another firmware that
cannot read them starts over with its defaults, without a word: the gains, the governor and
the arm switch are gone. So a copy of the firmware that wrote a store is kept beside it, in
<dir>/elf/<id>.elf, and named in <dir>/<heli>/firmware. When another one is to fly, the old
one says what is set (`dump all`), and what the new one does not find in the store is given to
it by CLI.

In <dir>/<heli>: settings.txt is that dump. eeprom.old is the store as it was, only until the new
one is complete, and firmware.old names what wrote it. eeprom.unread is a store that could not be
dumped, and firmware.unread the firmware that could, if there is a copy of it.
"""
import hashlib
import os
import shutil
import socket
import time

import heli_bridge as hb

# what belongs to the board or only steers the dump
SKIP = ('batch', 'board_design', 'board_name', 'defaults', 'dma', 'dump', 'manufacturer_id', 'mcu_id',
        'resource', 'save', 'signature', 'timer')


def firmware_id(elf):
    with open(elf, 'rb') as f:
        return hashlib.sha1(f.read()).hexdigest()[:12]


def parse(dump):
    """[(section, command)]: the same setting is there once for every profile."""
    out, section = [], ''
    for line in dump.replace('\r', '').split('\n'):
        line = line.strip()
        if not line or line.startswith('#') or line.split()[0] in SKIP:
            continue
        if line.split()[0] in ('profile', 'rateprofile'):
            section = line
        out.append((section, line))
    return out


def untouched(settings):
    """Whether these are the firmware's defaults: every heli is set up with a calibrated accelerometer."""
    return not any(line.startswith('set acc_calibration') and line.endswith('1') for _, line in settings)


def missing(wanted, there):
    """What of `wanted` is not `there`. The selected profiles are in every dump and do not count."""
    there = set(there)
    return [s for s in wanted if s not in there and s[0] != s[1]]


def read(port, command, patience=15.0):
    """The answer to one CLI command, however long: it ends with a prompt and silence. (A dump
    has lines that look like a prompt, so hb.cli would stop early.)"""
    with socket.create_connection(('127.0.0.1', port), timeout=3) as s:
        s.settimeout(0.25)
        out = b''
        for c in (b'#', command.encode()):
            s.sendall(c + b'\r\n')
            out, end = b'', time.monotonic() + patience
            while True:
                if time.monotonic() > end:
                    raise RuntimeError('the CLI did not answer "%s"' % command)
                try:
                    data = s.recv(65536)
                except socket.timeout:
                    if out.rstrip(b' ').endswith(b'\n#'):
                        break
                    continue
                if not data:
                    raise RuntimeError('the CLI closed during "%s"' % command)
                out += data
    return out.decode(errors='replace')


class Keeper:
    """Looks after the store of one heli. fw: fly.Firmware, which starts the SITL."""

    def __init__(self, fw):
        self.fw, self.name = fw, os.path.basename(fw.rundir)
        self.elves = os.path.join(os.path.dirname(fw.rundir), 'elf')

    def _path(self, name):
        return os.path.join(self.fw.rundir, name)

    def _elf(self, name):
        return os.path.join(self.elves, name + '.elf')

    def _note(self, name):
        try:
            with open(self._path(name)) as f:
                return f.read().strip() or None
        except OSError:
            return None

    @property
    def written_by(self):
        return self._note('firmware')

    def sign(self):
        """The store is this firmware's: keep a copy of it, and none that no heli needs any more."""
        mine = firmware_id(self.fw.elf)
        os.makedirs(self.elves, exist_ok=True)
        if not os.path.isfile(self._elf(mine)):
            part = '%s.%d' % (self._elf(mine), os.getpid())
            shutil.copy(self.fw.elf, part)
            os.replace(part, self._elf(mine))
        with open(self._path('firmware'), 'w') as f:
            f.write(mine + '\n')
        parent, used = os.path.dirname(self.fw.rundir), set()
        for heli in os.listdir(parent):
            for note in ('firmware', 'firmware.unread'):
                try:
                    with open(os.path.join(parent, heli, note)) as f:
                        used.add(f.read().strip() + '.elf')
                except OSError:
                    pass
        for name in os.listdir(self.elves):
            if name.endswith('.elf') and name not in used:
                try:
                    os.remove(os.path.join(self.elves, name))
                except OSError:
                    pass                          # still running somewhere

    def dump(self, elf):
        flown, self.fw.elf = self.fw.elf, elf
        try:
            self.fw._start('settings', False)
            return read(hb.uart_port(1), 'dump all')
        finally:
            self.fw._end()
            self.fw.elf = flown

    def dump_patiently(self, elf, tries=3):
        """The same, where giving up costs the settings: a busy PC can be too slow for it."""
        while True:
            try:
                return self.dump(elf)
            except (OSError, RuntimeError):
                tries -= 1
                if not tries:
                    raise

    def carry_over(self):
        """Called before a configured heli flies: does nothing if this firmware wrote its store."""
        before, mine = self.written_by, firmware_id(self.fw.elf)
        store, old = self._path('eeprom.bin'), self._path('eeprom.old')
        if os.path.isfile(old):                   # interrupted the last time
            if self._note('firmware.old') == before:
                shutil.copy(old, store)
            if before == mine or self._note('firmware.old') != before:
                os.remove(old)                    # back with the old one, or the new one was complete
        if before == mine:
            return
        if os.path.isfile(store) and not os.path.isfile(old):
            with open(self._path('firmware.old'), 'w') as f:
                f.write((before or '') + '\n')
            shutil.copy(store, old + '.part')
            os.replace(old + '.part', old)

        wanted = []
        if before and os.path.isfile(self._elf(before)) and os.path.isfile(old):
            try:
                text = self.dump_patiently(self._elf(before))
                wanted = parse(text)
                if untouched(wanted):
                    wanted = []
                else:
                    with open(self._path('settings.txt'), 'w', encoding='utf-8') as f:
                        f.write(text.replace('\r', ''))
            except (OSError, RuntimeError) as e:
                print('The firmware that %s was set up with does not run any more: %s' % (self.name, e))
            shutil.copy(old, store)

        there = parse(self.dump(self.fw.elf))
        if wanted and missing(wanted, there):
            self.fw.set_up([line for _, line in wanted], quiet=True)     # what it refuses is listed below
            there = parse(self.dump(self.fw.elf))
            lost = missing(wanted, there)
            print('New firmware: the settings of %s were carried over%s' % (self.name, ', but for' if lost else '.'))
            for name in sorted({' '.join(line.split()[:2]).replace('set ', '') for _, line in lost}):
                print('  %s' % name)
        elif not wanted and untouched(there):
            print('New firmware: it cannot read the settings of %s. Back to the original ones.' % self.name)
            self.fw.set_up(self.fw.commands)
        if not wanted:
            # what fly.py has set up for the radio and the GPS may be gone, too: once more
            for name in ('radio', 'gps'):
                if os.path.isfile(self._path(name)):
                    os.remove(self._path(name))
        if not wanted and os.path.isfile(old):
            # the new one may have read some of it only, and nobody can tell
            shutil.copy(old, self._path('eeprom.unread'))
            if before and os.path.isfile(self._elf(before)):
                shutil.copy(self._path('firmware'), self._path('firmware.unread'))
            elif os.path.isfile(self._path('firmware.unread')):
                os.remove(self._path('firmware.unread'))
            print('New firmware: please check the settings of %s. The old ones could not be compared, they are kept in %s'
                  % (self.name, self._path('eeprom.unread')))
        self.sign()
        for name in ('eeprom.old', 'firmware.old'):
            if os.path.isfile(self._path(name)):
                os.remove(self._path(name))
