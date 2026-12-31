# RDTE

Rocket Desktop Test Environment: fly a simulated hobby rocket on your computer
and develop its thrust vector control (TVC) software. TVC means steering by
tilting the motor in a gimbal. You need a C compiler, `make` and Python 3,
nothing else, and no aerospace background.

> ## ⚠ The rocket in here is made up
> Every number in [`src/rocket.c`](src/rocket.c) is a **placeholder**. Until you
> replace them with measurements of your own rocket, a passing test tells you
> that your code works on an imaginary rocket, and **nothing about whether yours
> will fly safely**. See [Measure your rocket](#measure-your-rocket).

## Quickstart

```sh
make test                          # build, then run every test with the reference controller
make test C=mine                   # every test, with your controller
make list                          # show the tests and controllers
make run T=crooked-motor           # one test, with the reference controller
make run T=crooked-motor C=mine    # one test, with your controller
make plot T=crooked-motor C=mine   # same, plus a plot to open in a browser
make view T=crooked-motor C=mine   # same, as a 3D replay in the browser
make check                         # check the physics against hand calculations
```

**One FAIL is expected** from a plain `make test` (which therefore ends in an error):
`out-of-travel`, a crooked motor plus wind that uses up the gimbal's travel. The
reference controller really cannot handle it. Any other failure is news.

Output looks like this:

```
FAIL  wind  [mine]
      Does it cope with a steady 3 m/s wind and a crooked motor?
      tilt max 19.1 / rms 12.3 deg, at gimbal limit 0.00 s, gimbal travel 2 deg,
      rail exit 5.9 m/s, ...
      LIMIT BROKEN: max tilt was 19.06 deg, must be at most 10.00 deg
```

`XFAIL` means "failed, as it should": the test shows that a problem is real, for
example that a crooked motor tips the rocket over when nothing steers it.

Files you will edit:

| File | What is in it |
|---|---|
| `src/tests.c` | the tests |
| `src/controllers/my_controller.c` | **your controller** |
| `src/rocket.c` | the rocket's measurements |

For reading: `src/harness.h` (every test field), `src/controller.h` (everything a
controller sees), `src/controllers/reference.c` (a worked controller).

## Write your first test

1. Open `src/tests.c` and find `YOUR TESTS GO HERE`.
2. Add an entry. Mention only what differs from a perfect day:

   ```c
   {
       .name = "breezy",
       .purpose = "Is a 4 m/s crosswind OK if the motor is 0.3 degrees crooked?",
       .wind_y_mps = 4,
       .misalign_pitch_deg = 0.3,
       .limits = { .max_tilt_deg = 8, .max_drift_m = 30 },
   },
   ```

3. Run it: `make run T=breezy`, or `make run T=breezy C=mine`.

Things to know:

- A field you leave out is 0, which means "no disturbance", "the normal value from
  `rocket.c`" or "not checked". The exception is `max_tilt_deg`: left out, it is 10.
- Tilt is judged from leaving the rail until the motor burns out. After that a
  gimbal has no thrust to steer with.
- **Gimbal travel** is how far the motor swung in total. Low tilt with a huge travel
  is not a good controller: the gimbal is shaking, and a real servo would overheat
  or lag behind. Set `max_gimbal_travel_deg` to catch it; 20 suits a calm flight.
- Decide the limits before you look at the result. Loosening one until the test
  passes makes the test worthless.
- `.controller = &no_controller` pins a test to one controller; `C=` then has no
  effect on it. With `.should_fail = true` as well, the test succeeds only if a
  limit is broken.

**Many random flights (Monte Carlo).** One flight proves little. Add these and the
test flies 200 times with different random errors:

```c
.flights = 200,
.min_pass_percent = 95,
.spread = { .misalign_deg = 0.25, .wind_mps = 1 },   /* 1 standard deviation */
```

The report shows how many passed and the seed of the worst flight. To see that
flight again: `./build/sim --seed 133 --log monte-carlo`, then `python3 tools/plot.py`.

**Hopping.** `three-hops` takes off and lands several times. That needs a throttle,
landing legs and a position sensor, which a solid-motor rocket does not have, so it flies
an imaginary variant, `hopper()` in `rocket.c`:

```c
.vehicle = hopper,
.controller = &hop_controller,
.stops = { {3, 0}, {6, 0}, {9, 0}, {0, 0} },    /* where to land, m from the pad */
.stop_count = 4,
```

Flying short of a stop, landing hard, tipping over or running out of time all fail. The
example controller, `src/controllers/hop.c`, copes with about 3 m/s of wind and expects
to start upright (no `launch_tilt_deg`). Watch it with `make view T=three-hops`.

**Something the fields do not cover?** `.setup` is a function that can edit the
rocket before the flight. `.every_step` is called every millisecond and can change
the simulation, for example to make the wind jump at t = 2 s.

## Write your controller

Open `src/controllers/my_controller.c`. It already runs, but only resists rotation,
so it fails several tests. The TODO list in it is the way forward.

`update()` is called 100 times per second. Read the sensors from `in`, write two
gimbal angles to `out`:

| You get (`in->`) | Unit | |
|---|---|---|
| `time`, `dt` | s | clock since power-on, and time since the last call |
| `gyro_roll`, `gyro_pitch`, `gyro_yaw` | rad/s | rotation speed, with noise and a constant error (bias) |
| `accel_x`, `accel_y`, `accel_z` | m/s² | reads +9.8 on x when standing still, 0 in free fall |
| `baro_altitude` | m | noisy height above the pad |
| `nav_x` ... `nav_vz` | m, m/s | position and speed, only for the hopper |
| `imu_new`, `baro_new`, `nav_new` | | true if that sensor has a new sample since the last call |

| You set (`out->`) | Unit | |
|---|---|---|
| `gimbal_pitch`, `gimbal_yaw` | rad | the servo stops at its limit (5 degrees) by itself |
| `throttle` | 0 to 1 | only for the hopper; a solid motor ignores it |
| `debug[0..3]` | any | appears in the CSV log and the plot |

`init()` also receives constants you would know before launch (`VehicleInfo`: mass,
inertia, average thrust and so on). They are the nominal values: the simulated
rocket may be different, as a real one would be.

You are **not** given the true tilt, position or wind, because a real flight
computer does not have them. You estimate tilt from the gyro.

- **Keep variables in the `State` struct**, never in globals or `static`s. It is
  zeroed before each flight; anything else leaks into the next one.
- The motor lights about 1 s after power-on. You are not told when. Use the quiet
  time to measure the gyro bias, and detect liftoff from `accel_x`.
- The accelerometer cannot tell you which way is down in flight. It feels thrust
  and drag, not gravity. On the pad, before ignition, it can.

Controllers to compare with:

| Name | |
|---|---|
| `reference` | levels itself on the pad, then gyro-only estimate plus PD control |
| `hop` | plans a path to each stop and lands. Only for the hopper vehicle |
| `none` | gimbal centered |
| `CHEATS-with-truth` | **Debugging only.** Reads the true tilt, impossible in flight. If this passes where yours fails, suspect your tilt estimate |

To add another controller: copy `my_controller.c`, rename the `Controller` at the
bottom, then add it to `controller.h` and `controllers/registry.c`.

## Watch a flight in 3D

`make view T=wind C=mine` flies a test, then opens a replay at
<http://localhost:8000>; Ctrl+C stops it. To replay a flight you already logged:
`python3 tools/view.py` (the newest) or `python3 tools/view.py build/logs/NAME.csv`.
Each replay is also saved as one file, `build/logs/NAME.view.html`, that opens in any
browser without a server.

- **Left:** the rocket's true state. **Right:** what the controller senses and commands.
- **Lean dial** (from above): the dot is where the nose leans, the arrow is where the
  gimbal pushes it. A working controller mostly pushes the dot back to the middle. If
  the arrow keeps pointing outward, a sign is wrong.
- **Gimbal dial:** the ring is the command, the dot the motor. A ring outside the box
  asks for more than the gimbal has.
- **One big engine** draws a single large engine instead of six, so its swing is easier
  to see. Add **Exaggerate engine swing 5x** to make even small corrections visible.
- Space plays and pauses, the arrow keys step, and clicking a chart jumps there.

The rocket is drawn like Starship, but only for looks: the simulated vehicle is the one
in `rocket.c`, with a single gimballed motor. The flaps do nothing, and the three middle
engines together stand for that motor.

## Axes, signs and units

Code uses SI units and **radians**; test fields have the unit in their name.

- **World:** z is up, x and y are horizontal. Wind is given as the direction it
  blows **toward**.
- **Body:** x points out of the nose, y and z out of the sides. On the pad, body y is
  world +y and body z is world −x.
- **Rotation:** roll, pitch and yaw are rotations about body x, y and z,
  right-handed. On the pad, positive pitch tips the nose toward world +x and
  positive yaw toward world +y.
- **Gimbal:** a **positive** angle rotates the rocket in the **negative** direction.
  To stop a positive `gyro_pitch`, command a positive `gimbal_pitch`. Yaw is the same.
- One radian is 57.3 degrees; 5 degrees is 0.087 rad.

If the rocket flips over faster with your controller than with `none`, a sign is wrong.

## Measure your rocket

Do this with the rocket ready to fly, then edit `src/rocket.c`. Most important first.

| Value | How to get it |
|---|---|
| `dry_mass`, `propellant_mass` | Kitchen scale. The motor's data sheet gives the propellant mass |
| `com_full`, `com_empty` | Balance the rocket on an edge, with a loaded and with a spent motor. Measure from the nose tip |
| `motor[]` | Certified thrust curve for your exact motor from thrustcurve.org. Better: a test stand |
| `gimbal_position` | Ruler: nose tip to the gimbal pivot |
| `inertia_trans_*` | Hang it level from two parallel strings of length L, each a distance d from the CoM. Twist it a little about the vertical and time one swing, T. I = m·g·d²·T² / (4π²·L) |
| `inertia_roll_*` | Same, hanging nose up, with the strings either side of the body |
| `gimbal_max_angle` | Command full travel and measure the **motor's** angle, not the servo's |
| `gimbal_slew_rate`, `gimbal_lag` | Film a full-travel step in slow motion with the motor mounted. Slew is the steepest slope; lag is the time to reach 63% of a small step |
| `gimbal_backlash` | Hold the servo still, wiggle the motor, measure the total free angle |
| `gimbal_resolution` | Smallest command change that moves the motor |
| `cmd_delay` | Time from reading the sensor to the servo starting to move: scope or slow-motion video |
| `gyro_*`, `accel_*`, `baro_noise` | Log the flight computer lying still for a minute. The mean error is the bias, the standard deviation is the noise. Range and resolution are in the data sheet |
| `imu_period`, `baro_period`, `ctrl_period` | Whatever your firmware really achieves; log timestamps |
| `imu_position`, `rail_length` | Ruler. Rail length is the travel until the last guide leaves the rail |
| `cop_position`, `normal_coeff`, `drag_coeff`, `ref_area` | Model the rocket in OpenRocket (free). Use the same reference area for all of them |
| `crossflow_area`, `crossflow_position` | Side-view outline of the rocket: its area, and the balance point of a cardboard cutout |
| `pitch_damping_coeff`, `roll_damping_coeff`, `gimbal_inertia` | Formulas are in `physics.h`. If unsure, 0 leaves them out |

The errors in your tests should be realistic too: how crooked could *your* motor
mount be (`misalign_*`), how far off-axis is the mass (`com_offset_*`)?

## What this can and cannot tell you

Simulated: six-degree-of-freedom motion, thrust curve, mass and inertia changing
during the burn, launch rail, simple aerodynamics, wind with gusts, servo lag, speed
limit, backlash and delay, and sensor noise, bias, range and resolution.

Not to be trusted, or missing:

- Anything, until `rocket.c` holds measured values. The model itself has not been
  checked against a real flight or another simulator.
- Aerodynamics at large angles: fins never stall here. Wind makes this matter early:
  leaving the rail at 6 m/s in a 5 m/s wind, the air already arrives about 40 degrees
  off the nose. Keep the `crossflow_*` values filled in, and treat a flight that tips
  far over as "it failed", not as a precise prediction.
- Speeds near the speed of sound. The model is for slow, low flights.
- The hopper: flat hard ground, no engine blast bouncing off it, no sloshing propellant.
- The rail: no friction, and no tipping as the last guide leaves it.
- Servos weakening under load, and battery sag.
- Sensor vibration, misalignment and drift: the gyro bias is constant during a flight.
- Bending of the body, uneven burning, parachutes and landing.
- Your real firmware: timing overruns, integer overflow, sensor bus errors.

A pass here is a reason to go on to bench and tethered tests, not a reason to skip
them. Follow your local rocketry safety code.

## Command line and internals

```
./build/sim [--list] [--controller NAME] [--log] [--seed N] [test ...]
```

Tests can be given by name, part of a name, or number. Run it from the top folder:
logs go to `build/logs/`. The exit code is 0 if everything went as expected, 1 if a
test failed, 2 for a bad command. `src/build.sh` also builds and runs everything.

All simulation variables live in shared memory, "the cat" (`/RDTE_SHMEM1`), so
another program can watch a run with `openCat()` from `ShMem.h`. Only one run at a
time may write to it; a second one waits. To run two at once, give one its own cat:
`RDTE_CAT=/other ./build/sim`. A cat stays in `/dev/shm` until deleted.

| File | Job |
|---|---|
| `src/physics.c`, `.h` | the simulation; one row in the cat per variable |
| `src/harness.c`, `.h` | sets up a test, flies it, judges it |
| `src/sim_main.c` | command line |
| `src/ShMem.c`, `.h` | shared memory |
| `tools/plot.py` | CSV log to HTML plot |
| `tools/view.py`, `view.html` | CSV log to 3D replay |
