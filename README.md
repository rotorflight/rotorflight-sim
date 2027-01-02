# Rotorflight simulation

Flight models for the [Rotorflight](https://github.com/rotorflight/rotorflight-firmware)
SITL: the firmware runs as a host process, these models close the loop around it - in
lockstep, one physics step per gyro cycle - so a configuration, a tune or a firmware change
can be flown without a heli.

There are two ways to use it:

- **Headless, for tests**: `heli/heli_bridge.py` flies scripts and recorded sticks and judges
  the flight (`--check`). It runs as fast as the computer allows, in CI too.
- **By hand, for people**: `heli/fly.py` opens a flying field in the browser, to train and to
  get to know Rotorflight: a 200, a 500 or a 700, sport or scale, your own radio, and the Configurator.

| Folder | |
|---|---|
| [`heli/`](heli/README.md) | rigid-body helicopter with rotor flapping, a DC-motor rotor-speed model and the pack; drives from the firmware's servo outputs through inverse swash mixing; scripted flights, stick replay of real logs, and the hover check (`--check`). Python standard library only |
| [`gui/`](heli/README.md#fly-by-hand) | the flight simulator's page: an RC flying field and the heli in 3D, flown with a radio, a gamepad or the keyboard (`heli/fly.py`). [three.js](https://threejs.org) (MIT) and the [pictures of the field](gui/assets/README.md) (CC0) are included; only the Configurator is downloaded, when it is first opened. A [GPS receiver](heli/README.md#gps) flies along, under simulated satellites |
| [`TODO.md`](TODO.md) | where the sim goes next: size presets from one physical model, gyro noise and vibration, a fitting pipeline for more helis, forward flight, autorotation |
| [`fitting/`](fitting/README.md) | fitting a heli preset from blackbox logs, and validating it by replaying the real flight through the SITL; gyro chip noise (`sensors/`) and per-heli vibration and fits (`helis/`) |
| [`CONTRIBUTING_LOGS.md`](CONTRIBUTING_LOGS.md) | how to log a flight for the sim: setup, a manoeuvre card, the heli file, checking a log with `fitting/scripts/intake.py` |
| [`RADIO_LINK.md`](RADIO_LINK.md) | the interface that brings the simulator's telemetry to the pilot's own radio, through a wireless USB dongle or a receiver on a USB-UART adapter: for makers of dongles and of simulators. `heli/fly.py` implements it; no real dongle was tried yet |
| [`tests/`](tests/test_model.py) | unit tests of the models alone, without the firmware (`python3 -m unittest discover -s tests`); `fly_check.py` flies the simulator end to end |

## Fly it: one command

Gets everything, compiles the firmware and opens the simulator in the browser. The first time
takes 5 to 10 minutes and about 2 GB of disk space on Windows, 0.4 GB on Linux.

Windows 10 or 11, in PowerShell (needs nothing installed, and no administrator):

```powershell
irm https://raw.githubusercontent.com/rotorflight/rotorflight-sim/master/quickstart.ps1 | iex
```

Linux (it asks before it installs git, make or gcc):

```sh
curl -fsSL https://raw.githubusercontent.com/rotorflight/rotorflight-sim/master/quickstart.sh | bash
```

Everything is in the folder `rotorflight-sim` in your user folder (on Windows in `C:\rotorflight-sim`
if the user name has letters like umlauts: the compiler fails there). To fly again, with the latest
version, start `quickstart.cmd` (Windows) or `./quickstart.sh` (Linux) there; to uninstall, delete
the folder. In a checkout of this repository the same scripts set up that checkout.

**If you installed it before 3 January 2027**, update with the one-line command above, once. The old
`quickstart.cmd` and `quickstart.sh` replace the firmware before its settings can be read out, so
what you changed on the helis could be lost.

Every start looks for newer versions of the simulator, the firmware, PyPy and on Windows the
compiler and MSYS2 (this one once a day). Without internet it starts what is there. What you
changed on the helis stays: if a new firmware cannot read the stored settings, they are read with
the old one and written into the new one, which takes some seconds once per heli. The console
names settings that the new firmware does not have any more, and `work/<heli>/settings.txt` has
all of them as they were. If they could not be read, the console says so, and the old store is kept
as `work/<heli>/eeprom.unread`.

Options go behind it, e.g. `quickstart.cmd --heli bo105_200` for those of `heli/fly.py`. Its own:

| Windows | Linux | |
|---|---|---|
| `-Dir DIR` | `--dir DIR` | install somewhere else |
| `-Firmware REF` | `--firmware REF` | another firmware than master: a branch, a tag, or a pull request to try as `pull/<number>/head` |
| `-NoUpdate` | `--no-update` | start what is there |
| `-NoStart` | `--no-start` | set up only |

How to fly: [Fly by hand](heli/README.md#fly-by-hand).

## Quick start by hand

Build the SITL in a firmware checkout (see `src/main/target/SITL/README.md` there):

```sh
make TARGET=SITL                     # -> obj/main/rotorflight_SITL.elf
```

then, from this repository:

```sh
python3 heli/heli_bridge.py <firmware>/obj/main/rotorflight_SITL.elf --check
python3 heli/heli_bridge.py <firmware>/obj/main/rotorflight_SITL.elf --governor 2100 --check
```

`--check` flies a scripted angle-mode hover (arm, spool up, lift off, roll and pitch stick
steps, a collective punch, land) and exits non-zero when it leaves fixed bounds.

To fly it yourself, in real time in the browser:

```sh
python3 heli/fly.py <firmware>/obj/main/rotorflight_SITL.elf
```

Choose a heli, set up your radio and open the Configurator from the buttons at the top. See
[Fly by hand](heli/README.md#fly-by-hand).

## Interface

The SITL's UDP interface is defined by the firmware (`src/main/target/SITL/README.md`):
FDM state in on port 9003, servo/motor outputs back on 9002, UARTs on TCP 5760+n. A packet
format change there needs the matching change here.

## CI

- **Firmware PRs**: the firmware's SITL workflow checks out this repository at a pinned
  commit and runs the hover checks - a change here reaches firmware CI when that pin moves.
- **This repository** (`.github/workflows/ci.yml`): on every push and PR, and every two
  days, runs the model's unit tests, builds the firmware SITL (Linux and Windows) and flies
  the hover, governor, rescue and vibration (RPM filter) checks against it, so model changes
  are tested and firmware regressions show up between releases.

## License

GPL-3.0, as the firmware. The Blade 360 derivatives come from ArduPilot's
`SIM_Helicopter` (GPLv3).
