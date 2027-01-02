# Heli flight model

A rigid-body helicopter with first-order rotor flapping, a DC-motor rotor-speed model and
the pack, closed around the SITL in lockstep: every 250 us the model's state goes out as an
FDM packet and the firmware's servo and motor outputs come back. Only the Python standard
library is used.

| File | |
|---|---|
| `heli_model.py` | the model. `Heli`: a Blade 360 (derivatives from ArduPilot's `SIM_Helicopter`, after Walker & Tischler, VFS 2021). `Fitted`: a heli from fitted numbers alone (rate gain, flap stiffness and time constant per axis, rotor and thrust laws, tail), the base of the presets and of trained helis |
| `presets/` | the fitted presets as parameter files on `Fitted`: `stratos200` (200 size, direct drive, motorized tail, in a Bo 105 fuselage, from its blackbox logs), `stratos200_sport` (the same heli without the fuselage, from one flight log; not validated by a replay) and `m7r` (OMP M7R, 700 class, servo tail, 12S, from one sport flight); their `notes` say how each number was found |
| `physical.py` | `PhysicalHeli`: a flybarless heli computed from physical data instead of fitted - parts, blades, hub, drive and pack from `airframes/<name>.json` (`fbl700`: a generic 700, 12S; `fbl500`: a generic 500, 6S; `bo105_700` and `bo105_500`: Bo 105 scale helis with four blades); its docstring lists what is and is not modelled |
| `fly.py`, `gui_server.py`, `web_configurator.py` | the flight simulator: the SITL and a model in real time, flown by hand from the page in `../gui/`, and the Configurator beside it |
| `radio_link.py` | telemetry of the simulated heli on the pilot's radio, through a USB dongle ([`RADIO_LINK.md`](../RADIO_LINK.md)) |
| `heli_bridge.py` | starts the SITL, configures it over the CLI, runs the lockstep loop, flies a scripted flight or replays recorded sticks |
| `swash.py` | inverse swash mixing: servo pulses back to roll/pitch/collective, from the servo and mixer configuration read over MSP, so the model feels servo travel, speed limits and the cyclic ring |
| `esc.py` | HobbyWing V4 telemetry from the model on UART3 (`--esc hw4`) |
| `gnss.py` | a GPS receiver on the heli: real satellite orbits, signals at its antenna with the ground's reflections, position, u-blox protocol on UART4 (`--gps`) |
| `gnss_orbits.py` | updates `gnss_orbits.json`, the orbits of the GPS, Galileo, BeiDou and GLONASS satellites, from CelesTrak |
| `sensors.py` | gyro and accelerometer errors: chip noise (`--gyro-chip`) and rotor-locked vibration (`--vibration`), from the fits in `../fitting/sensors/` and `../fitting/helis/` |
| `wind.py` | steady wind and Dryden turbulence as the air velocity (`--wind`, `--gust`) |
| `servos.py` | servo speed, deadband and lag between the pulses and the swash (`--servos`) |
| `configs.py` | load a real CLI dump (`--dump`), minus board, radio and sensor-alignment settings |
| `settings.py` | carries a heli's stored settings over to another firmware (`../tests/settings_check.py`) |

## Run

```sh
python3 heli/heli_bridge.py <rotorflight_SITL.elf>            # scripted angle-mode hover
python3 heli/heli_bridge.py <rotorflight_SITL.elf> --governor 2100 --check
python3 heli/heli_bridge.py <rotorflight_SITL.elf> --acro      # stick doublets in acro
python3 heli/heli_bridge.py <rotorflight_SITL.elf> --rescue --check   # rescue from inverted
python3 heli/heli_bridge.py <rotorflight_SITL.elf> --model stratos200 \
        --dump <cli dump> --cli-file <flown settings> --replay <sticks.csv> --bbl sim.bbl
python3 heli/heli_bridge.py <rotorflight_SITL.elf> --replay-case heli/replays/m7r_cruise --check
```

`--model` takes a preset (`blade360`, `stratos200`, `stratos200_sport`, `m7r`, `fbl700`, `fbl500`, `bo105_700`, `bo105_500`), a trained heli by name (its
`../fitting/helis/<heli>/model.json`, written by `../fitting/scripts/train.py` - see
`../fitting/README.md`, Training) or a JSON parameter file that starts from one:

```json
{"base": "m7r",
 "args": {"Lb1s": 900, "pack_cells": 6, "nominal_rpm": 2000},
 "attrs": {"v_hover": 3.0, "rotor_radius": 0.69}}
```

`args` are constructor arguments, `attrs` class constants (the derivatives, `v_hover`,
`rotor_radius`, ...); a misspelt name is refused. `--set NAME=VALUE` goes on top. A
trained heli's file has base `fitted` and all of its numbers, each with its source in
`provenance` (fit, preset, size prior, heli file).

The scripted flight: arm at 6 s, spool up, lift off at 18 s, a roll stick at 21 s and a
pitch stick at 23 s in angle mode, a collective punch at 24 s, descend from 26 s, disarm
at 34 s. `--check` judges it against fixed bounds (lift-off, both stick inputs reach 8-30
deg and come back within 3 deg, no excursion beyond 35 deg, yaw held, lockstep replies,
and with `--governor` headspeed within 3 %) and exits 1 on a failure - the closed-loop
regression gate CI runs. A board-alignment error, for example, fails it.

The scripted pilots fly the collective in proportion to the preset's hover collective
(the Blade 360 215 us above centre, the M7R 133, the Stratos 310), keeping the Blade 360's
ratios, and so do the rescue collectives; under the governor the throttle stick goes to
full. The same flight runs on every preset. A preset with a motorized tail gets
`tail_rotor_mode = MOTORIZED` without a dump, but the Stratos needs its own dump
(`heli/replays/stratos_3300/dump.txt`) to hold the yaw.

`--slope DEG[,UPHILL_DEG]` tilts the ground (rising towards UPHILL_DEG, default 90: across
the skids). The heli is set down on it at 4 s, after the accelerometer calibration on level
ground, flies the scripted flight and lands on it again; the run lasts 45 s so the rotor
runs down. `--check` adds: at rest on the ground at the end, not rolled over (tilt at most
the slope + 6 deg), no slide after touchdown (below 0.5 m). The rotor still turns at the
end with the cyclic left at disarm, so the heli rests flatter than the ground (9 deg on 15).

`--rescue` tests Rotorflight's rescue (`rescue_mode = CLIMB`, flip on, switch on AUX3):
climb to ~25 m in angle mode, roll inverted in acro at full stick and hold inverted hover
collective, centre the sticks, and switch rescue on half a second later. With `--check`
it must be upright (tilt under 30 deg) within 2 s, level (under 15 deg) from 3 s, no
longer sinking (above -0.5 m/s) from 2.5 s, and never below 2 m. Climb and hover
collective are set to the Blade 360 model (600 / 450; it hovers at 0.44). With
`rescue_mode = OFF` the heli falls inverted into the ground and the check fails.

`--gyro-chip CHIP` adds a gyro chip's noise (white noise, bias as a Gauss-Markov process,
rate walk; Allan fit of a soak at rest), `--vibration HELI` a heli's measured vibration:
every main rotor, tail and motor harmonic locked to the model's rotor angle, with its
logged amplitude per axis x (rpm / rpm at the fit)^2, plus the broadband floor. Both are
seeded (`--sensor-seed`); `--vib-scale` scales the vibration. Without a dump, `--vibration`
turns on `feature RPM_FILTER` and sets `main_rotor_gear_ratio` / `tail_rotor_gear_ratio` to
the model's gear and the heli's measured tail ratio, so the filter tracks the same lines.
With `--check`, the scripted flight then also samples the filtered gyro over MSP in the
calm descent (26.5-32 s) and requires its difference to the model's true rates below
3 deg/s RMS per axis. With the M7R's vibration that is 1.2 / 0.3 / 0.4 deg/s with the RPM
filter and 9.2 / 6.1 / 4.0 without it (CI runs both).

**Inflow and autorotation.** The rotor's induced velocity follows momentum theory -
climb, vortex ring (Leishman's fit), windmill brake, forward flight (Glauert, so
translational lift) and ground effect, which fades as flight or wind carries the wake away -
with the Pitt-Peters time constant. The thrust
takes the inflow through the blade-element law (`thrust_inflow`; the Blade 360 gets one
too, 65 % inflow share of its 0.44 hover collective). In descent the rotor torque takes
the change of induced power from hover, T (v_c + v_i) - T v_h: a steep descent drives the
rotor. Not in powered flight: there the rotor law (fitted from real flights for the
presets) already holds the power, and counting the induced power again loaded the rotor
twice. Rotor
size and hover induced velocity (`rotor_radius`, `v_hover`) are typical values per size.

**Blade stall.** The computed helis stall blade element by blade element. The fitted ones have a
highest thrust (`stall_limit`, g at a rotor speed, growing with rpm^2): the thrust follows its
straight line up to 85 % of it and then bends to it, so full collective at speed no longer pulls
more than the blades can carry. It comes from the size of the blades and the weight, at the blade
loading where the computed rotors level off (CT/sigma 0.12). No log shows a stall; the hardest pull
of the Stratos 200's, 2.54 g, stays below its 2.75 g. The extra drag of stalled blades is not modelled.

**Wind.** `--wind SPEED,FROM_DEG` blows a steady wind (the heli faces north), `--gust
SIGMA_W` adds Dryden turbulence (MIL-F-8785C at low altitude: light ~0.5, moderate ~1.5
m/s), seeded (`heli/wind.py`). The model flies relative to the air: inflow and
translational lift, a quadratic fuselage drag (flat-plate area 1.5 % of the disk; its power
reaches the rotor through the disk tilt and the inflow), and the speed derivatives where a preset has them.

**Servos and pack.** `--servos digital|fast|analog` puts servo dynamics between the
firmware's pulses and the swash decode: speed (0.06 / 0.04 / 0.12 s per 60 deg at 10 us
per degree), deadband (1 / 1 / 4 us) and a first-order lag (10 / 6 / 20 ms); `ideal`
(default) passes the pulses through (`heli/servos.py`). `--tail-servo TYPE` gives the tail
servo a type of its own (tail servos are often slower than the cyclic ones). The pack follows
a LiPo discharge curve with an internal resistance that rises towards empty.

**Profile switches and debug values.** `--profile-switch T_ON[,T_OFF]` switches the PID and
rate profile from 1 to 2 at T_ON s, and back at T_OFF, in flight: AUX4 drives two continuous
adjustment functions (`adjfunc`), as a pilot's profile switch does. Set profile 2 up with
`--cli` (e.g. `--cli "profile 1" --cli "set gov_headspeed = 1700" --cli "profile 0"`).
`--debug-log CSV` reads the firmware's eight debug values over MSP every 20 ms and writes
them with the sim time; `--debug-mode NAME` sets the debug mode (`PROFILE_BLEND` shows the
profile gain blend of rotorflight-firmware#591: progress, headspeed and its target, the
blended gains). A downshift with the blend's debug values:

    python3 heli/heli_bridge.py <sitl elf> --governor 2100 --profile-switch 21,24 \
            --cli "profile 1" --cli "set gov_headspeed = 1700" --cli "profile 0" \
            --debug-mode PROFILE_BLEND --debug-log blend.csv

With `--check` the scripted flight judges the tail after the switch instead of the
headspeed: the yaw rate less its centred 0.1 s mean (the oscillation above ~5 Hz) must stay
below 20 deg/s for 6 s. `heli/scenarios/m7r_586.txt` holds the two profiles of
rotorflight-firmware#586 (the OMP M7R's 2000 and 1500 rpm profiles, as flown):

    python3 heli/heli_bridge.py <sitl elf> --model m7r --governor 2000 --profile-switch 21 \
            --cli-file heli/scenarios/m7r_586.txt --cli "set gov_profile_blend = OFF" --check

fails on a 13 Hz tail wag of ~200 deg/s; with `ON` (a firmware with #591) it passes.
The scenario's rate profiles carry the log's collective curves (114 / 122), so the check
also judges `gov_profile_blend_collective`: with the stick held through the switch, the
collective must not step (median after less median before, below 0.008).

**Power and actuators.** `esc_tau` (class constant) lags the throttle into the motor
(the M7R's analog ESC: 65 ms). `--esc blheli32` sends BLHeli32 / KISS telemetry frames
(`--esc hw4`: HobbyWing V4). `--set pack_temp=5` flies a 5 C pack: higher resistance, less
capacity, warming with its I^2 R. `--servo-load 0.5` loads the servos with half their stall
torque at full throw (x rpm^2; needs `--servos`, the tail `--tail-servo-load`); a motorized
tail has no tail servo. Gyro chips without a soak (ICM42688P, ICM42605, BMI270, MPU6000)
carry datasheet white noise only.
Ground resonance: class constants `lag_nu` (lag frequency per rotor speed; 0 = off),
`lag_zeta`, `lag_mass` and `blades` add a blade lead-lag mode that couples with the body on
its skids.

**Servo tail dynamics.** Between the tail command and the yaw the gyro sees, a servo tail
can have a thrust lag (`tail_lag`, s, first order: the tail inflow builds up) and a lightly
damped mode (`yaw_mode_hz`, `yaw_mode_zeta`: boom, drive and mounts flexing, unit gain at
rest), class constants of the model. Off by default; the M7R preset carries the values
`fitting/scripts/fit_tail.py` fitted from its log (6 ms, 16.4 Hz, zeta 0.23). They give the
yaw loop its phase lag at 10-15 Hz, where too much yaw gain wags the tail.

**Ground.** The heli stands on four skid contact points below its centre of gravity
(plus the rotor head, nose and tail, for a heli that tips over), each a spring and damper
normal to the ground (1 cm static deflection, damping ratio 0.6) and stick-slip friction
along it (mu 0.6: a spring to an anchor on the ground, capped at mu times the normal force,
the anchor sliding beyond). So a landing can bounce, tilt, slide or tip over (beyond
atan(skid half-width / CG height), ~36 deg), the tail's push on the ground is held without
creeping, and the accelerometer feels the ground. Skid sizes, CG height and the radii of
gyration are fractions of the rotor radius. `altitude` is the centre of gravity's height
above its level resting position - the skid clearance while level, not when tilted; the
FDM packet, the baro and the checks use it.

`--governor RPM --autorotation land` tests autorotations: climb to ~65 m, throttle stick
to 15 % (above throttle off, below the governor's 25 % handover - the ELECTRIC governor
enters AUTOROTATION with the motor at idle), hold the headspeed on the collective, flare
from 8 m and land. `--check` requires the motor at idle, the headspeed held at 85-115 %
by the airflow, a steady 3-10 m/s sink, a touchdown below 2 m/s and the rotor above 50 %
at touchdown. `--autorotation bailout` puts the throttle back at 20 m instead and punches
the collective: the governor's BAILOUT state must bring the motor back within 2 s, hold
the headspeed within 5 % and climb away without touching the ground. On the Blade 360 at
2100 rpm: 6.0 m/s sink at 2087-2103 rpm, touchdown at 1.5 m/s; bailout motor back in
0.06 s, climbing at 5.8 m/s, lowest point 18.5 m.

`--hold-alt M` adds a slow virtual pilot (PID on height, ~0.3 Hz, at most +-150 us) to the
replayed collective: the model has no translational lift, so the recorded collective of a
cruising flight lets it sink or climb away. It leaves the attitude loops alone. The
correction is divided by the rotor axis' upward share (a tilted rotor needs more collective
for the same vertical force), fades to 0 through knife edge and flips sign inverted, so 3D
replays hold height too.

The bridge warns when the FC outputs stay exactly unchanged for 5 s with the motor running:
the SITL then stalled and the run should not be scored (a lockstep scheduler stall, fixed in
rotorflight-firmware#596).

Replays fly open loop and drift (the pilot corrected by eye): on the ground the model gets
no cyclic (the pilot keeps it flat), and a heli that comes down tilted more than 20 deg is
set back upright on its skids - the bridge prints how often. The old ground model did this
on every touchdown without saying so.

`--replay` takes a recorded flight's sticks (`t,roll,pitch,yaw,coll,thr` in rcCommand
units) and `--bbl` keeps the SITL's own blackbox, so a replay can be compared with the
real flight log it came from.

### Fly by hand

```sh
python3 heli/fly.py <rotorflight_SITL.elf>                    # the FBL 700
python3 heli/fly.py <rotorflight_SITL.elf> --heli bo105_200 --wind light
```

opens `http://127.0.0.1:5780/`.

- **Heli** changes between three sizes, each as a sport and as a scale heli. Sport, two blades:
  the 200 motorized tail (a Stratos 200, fitted from its log), the FBL 500 (computed, on the
  firmware's default gains) and the FBL 700 (computed, on the M7R's gains). Scale, a Bo 105 each: heavier, slower rotor,
  four blades; the 200 is the same Stratos 200 in its fuselage (fitted from its logs), the 500 and the
  700 are computed, on the default gains. `--heli` also takes the other presets,
  trained helis and parameter files.
- **Configurator** opens the Rotorflight Configurator in a tab of its own, connected to the
  flight controller of the heli. The firmware is the real one: what is saved there, with
  "Save and Reboot" as on the bench, stays with this heli in `work/<heli>/` until **Restore
  original settings** (or `--fresh`), with a new firmware too. One simulator uses `work/` at a time; a second one needs its
  own `--dir`.
- **Controller** sets up a radio on USB (joystick mode) or a gamepad: step by step (it finds the
  sticks and switches and calibrates their travel) or every control on its own, with direction,
  deadband and stick mode 1-4. It is kept in the browser, per device. While it is being set up
  the heli gets no sticks: in the air the clock stops, on the ground it disarms. The same when the
  page is closed, or hidden behind another tab or window.
- **Telemetry on your radio** (under Controller) connects a wireless simulator dongle, or a receiver
  on a USB-UART adapter, in Chrome or Edge. The radio gets the heli's telemetry and its Rotorflight
  scripts reach the simulated flight controller. The firmware restarts once to set this up. The
  dongle has to support [`RADIO_LINK.md`](../RADIO_LINK.md); an ExpressLRS receiver should do so as
  it is. No real one was tried yet. Use a model of its own on the radio, and keep real helis without
  power.
- **Mode** is acro from the start, on the page, the keyboard and a controller without a switch for
  it. `4` changes to angle, which levels the heli by itself.
- **Auto-arm** (`5`, remembered by the browser) is for trying again and again: a second after a
  crash, or after a reset, the heli stands at the start, arms by itself and has its rotor at full
  speed, ready to lift off. The spool-up is left out: the simulator keeps the rotor at 98 % of its
  headspeed until the governor has opened the throttle far enough, 5 to 7 seconds. The first
  arming is the pilot's, and the arm switch ends it: off, the heli stays off. With a radio its
  switches stay where they are; in throttle hold the rotor waits for the motor switch. After another heli, restored settings or a
  reboot of the firmware the pilot arms as usual.
- **Trees, the hut, the fence, tables, bales and the windsock's pole** are solid. A turning main or
  tail rotor in one of them is a crash, and so is flying the body into it faster than 2 m/s, or
  landing on it faster than 4 m/s. Slower, the skids stand on what they touch: on a table or the hut's roof.
- **GPS** (`G`) shows the satellites over the field and what the heli's receiver makes of them. After
  a cold start of about half a minute the firmware has its fix; the Configurator's GPS tab and the
  radio's telemetry show it as from a real one. See [GPS](#gps).
- The keyboard: `W`/`S` collective, `A`/`D` yaw, arrows cyclic, `1` arm, `2` motor, `3` throttle
  hold (autorotation), `4` acro/angle, `5` auto-arm, `Space` rescue, `R` reset, `V` view (pilot, chase,
  inspect: drag and wheel), `K` canopy.

More about them:

- The Configurator is its official web build of the master branch, which goes with the
  firmware's (`--configurator URL` for another one). `web_configurator.py` fetches it from
  cfg.rotorflight.org when it is first opened, keeps it in `work/configurator/` for use without
  internet, and puts the SITL in the place of the browser's serial port. An installed
  Configurator connects to `tcp://127.0.0.1:5762`, one at a time, if it supports the firmware:
  2.3 does not support 4.7.
- `fbl700`, `fbl500`, `bo105_700` and `bo105_500` are physical models. The page draws them from the same airframe files,
  and their servos, swashplate, links, blades and tail move with the firmware's outputs. The
  two 200s have airframe files for the drawing only. All three Bo 105 wear the same modelled body
  (`../gui/assets/README.md`). The other fitted helis are drawn as the one of these that is
  closest, at their size.
- The FBL 500 is put together from values typical of its class, on the 700's layout. It has not
  been checked against logs of a 500.
- The two 200s have the weights of the real ones: 372 g, and 653 g as a Bo 105 with a 3S 750 mAh
  pack. That one's logs were flown on 4S; on 3S it has not been checked against a log.
- The Bo 105 700 and 500 are put together from the published size, weight and headspeed of such
  models; no log of one was at hand. The fuselage counts as drag, in the downwash too, and has a
  stabilizer; its own lift and turning moments in fast flight are not modelled.
- What stands on the field is described once, in `gui/field.json`: the page draws it from there and
  `obstacles.py` makes the solids to collide with from it. Something moved or added there (of a kind
  that is there already) is in both. Tree crowns are three cylinders each, as wide as the pictures
  on average, and only stop a heli: nothing stands on leaves. The windsock's cloth, the trees of the
  horizon's photo and the pilot cannot be hit. `heli_bridge.py` flies without obstacles.
- The fitted models are derivatives around the hover: good for tuning close to it, less so
  for fast forward flight. No model has been checked against logs of 3D flight.
- The computer has to manage 4000 firmware cycles a second beside the browser. If it cannot
  (a laptop on battery, a build in the background), the flight runs in slow motion and the
  page says so; the physics stay the same.
- **Use [PyPy](https://pypy.org/download.html)**, it is about twice as fast: about 2.1 times
  real time instead of 1.1 on a 4-core laptop (i7-1165G7) with the page open. Unpack it as
  `work/pypy` or put `pypy3` on the PATH; `fly.py` starts itself again on it. The physics are
  the same to the last bit.
  PyPy compiles the simulator while it runs, and the flight stutters while it does. So the page
  waits some seconds longer at the start and after a change of heli: a second simulator flies
  first, unseen, with a stand-in for the firmware.

`tests/fly_check.py <rotorflight_SITL.elf>` flies it end to end, without a browser.

### GPS

`gnss.py` simulates the sky and the receiver, not a position with noise on it:

1. **Orbits.** Every usable GPS, Galileo, BeiDou and GLONASS satellite (120) on its real orbit, at the
   computer's date and time, over the field (`--location LAT,LON,HEIGHT`; the default is the
   Wasserkuppe, the runway points north). Within 0.1 deg of SGP4 in the sky, and still about 1 deg
   when the elements are a month old. `python heli/gnss_orbits.py` fetches new ones; the simulator
   itself never goes online for them.
2. **Signals.** A patch antenna on the tail boom, made to look up. It hears less to the sides and
   little behind, where the heli itself is in the way. Trees and the hut weaken or block a satellite,
   the blades chop it.
3. **The ground.** Each satellite is also heard from below, mirrored in the grass, later by the longer
   way. Reflection turns the circular polarisation round (Fresnel's equations for both), so the
   antenna hardly hears it, upright. **Inverted it is the other way round:** the antenna looks at the
   ground, the satellites come through its back, and a reflection is as strong as the signal itself or
   stronger. Signals fade against each other, satellites drop out, and where the reflection wins, range
   and Doppler follow it: hovering inverted at 15 m the height reads up to some 15 m too low, and in
   climbs the speed is wrong by metres per second. Flips and rolls are short enough to get through. Upright
   again it takes seconds to recover.
4. **Position.** Ranges with the errors of a single-frequency receiver (orbit, clock, ionosphere,
   troposphere, multipath, noise), then weighted least squares: the geometry makes DOP, accuracy and
   the wandering of the position. A cold start searches for the satellites and waits for their
   ephemerides, in the order their messages send them.
5. **Protocol.** The firmware's own u-blox driver sets the receiver up and reads it, over UART4
   (TCP 5764): NAV-PVT, NAV-SAT and the rest. A firmware whose SITL ends when a driver changes the baud
   rate (without `tcpSetBaudRate` in `drivers/serial_tcp.c`) gets position, speed and satellite count by
   `MSP_SET_RAW_GPS` instead; `fly.py` finds out which at the first start with a firmware.

`fly.py --gps GPS,GLO` has a receiver for these systems only, `--gps off` none. `heli_bridge.py --gps`
flies its tests with one, under the same sky every time, and with `--check` compares what the firmware
reports with where the model was.

What to know: antenna pattern, losses in the heli and the tracking limits are typical values, not
measured on a heli. In real logs the upright satellite counts fit, and foam planes keep their
satellites for some seconds upside down; no log of a long inverted flight with a heli was at hand. The ground
is flat and its grass the same everywhere. Interference from ESC and radio, jamming and SBAS are left out.

### Replay cases

`heli/replays/<case>/` holds a recorded flight with what the real one did: `sticks.csv`,
`tune.txt` (the flown settings) and `case.json` (model, governor, height hold, the scored
window, the real medians and the tolerances). `--replay-case DIR` sets `--model`,
`--governor`, `--hold-alt`, `--replay` and `--cli-file` from it, and with `--check` judges
the flight:

    python3 heli/heli_bridge.py <sitl elf> --replay-case heli/replays/m7r_cruise --check

- airborne: the share of the window the sim flies above 1 m
- upright resets after tilted touchdowns (see above)
- throttle under the governor and the tail trim (yaw mix): medians at the airborne instants
  against the real flight's over the window - the power and torque balance of the preset
- lockstep: steps without a reply

A case can bring the heli's CLI dump (`"dump"`), the real pack voltage (`"vbat"` in `real`:
throttle, and a tail motor, then compare as motor volts - the sim's command scaled by its
pack voltage over the real one) and a sim baseline for a quantity with a known model gap
(`"baseline"`, judged against that with the real value printed beside it).

| case | flight | real | sim |
|---|---|---|---|
| `m7r_cruise` | OMP M7R, 1500 rpm cruise, 100 s | throttle 51.0 % at 45.5 V, tail -21.4 % | 51.9 %, -22.4 % |
| `stratos_3300` | Stratos 200 (Bo105, motorized tail), 3300 rpm, 60 s | throttle 45.4 % at 14.6 V, tail motor 25.6 % | 44.3 %, 19.3 % (baseline) |

CI runs both (about 2 and 1 min on Linux). Model changes broke
the M7R replay twice without another check noticing: double-counted rotor power (too much
throttle and tail) and the skid contact (the heli fell away).

## Frames

The model is FRD body / NED earth. The firmware's stabilized mixer inputs follow
Betaflight's sensor frame: positive roll is right wing down (as FRD), positive pitch nose
down and positive yaw nose left (opposite to FRD q and r); the bridge maps them.
