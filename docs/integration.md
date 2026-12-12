# The vehicle model in the city

How the 15-degree-of-freedom car of [physics.md](physics.md) drives in the existing city:
what connects them, what the weather changes, what the cameras see, and the telemetry,
recording and sound that come with it. Everything here is simulation only. A network that
drives this city well has shown nothing about driving a real road.

## Running it

```bash
./build/fsdsim drive --car sedan --weather rain          # W next weather, T telemetry panel, S sound
./build/fsdsim drive --car electric --save run.fsdrun --telemetry run.csv
./build/fsdsim replay run.fsdrun                         # the same run again, in the window
./build/fsdsim telemetry run.fsdrun --out again.csv      # the same run again, no window, as a CSV
./build/fsdsim eval --rules 6 --car offroader --weather ice --seeds 1000-1004
./build/fsdsim eval --net runs/dagger4/best.bin --car electric --weather fog --seeds 1010-1014
./build/fsdsim selftest                                  # includes every check named below
```

`--car` takes `electric`, `sedan`, `hatchback` or `offroader`. `--weather` takes `dry`,
`damp`, `rain`, `storm`, `snow`, `ice`, `fog`, `dusk` or `night`, joined with `+`
(`rain+night`). Both work with `drive`, `eval`, `record` and `dagger`. Giving `--weather`
alone picks the electric car.

## What changed and what did not

The dynamic car is opt-in. Without `--car` the ego is the kinematic bicycle it always was,
and the weather only changes what is drawn. That path is unchanged bit for bit: the rules
driver's evaluation, a network's evaluation and the traffic test print the same output as
before the physics was linked in.

With `--car`, `World` owns a `dyn::Vehicle` (through `DynCarBox`, [dyncar.hpp](../src/core/dyncar.hpp)).
Every 50 ms city step:

1. The driver (rules, network or keyboard) produces the same `Cmd{steer rad, accel m/s²}` as before.
2. `DynCarBox::step` turns the acceleration into pedals (below), sets the steering wheel to
   `steer / maxSteer`, and advances the vehicle 50 steps of 1 ms at fidelity 1.
3. The rear axle's position, the yaw and the forward speed are written back to the `Car` the
   rest of the city reads (collisions, lane tracking, cameras, traffic).

`DynCarBox` copies deeply, so a `World` can still be copied and stepped independently (the
saliency code does). The city is flat, so the ground is a plane; hills and banked roads need
the generated roads that are not built yet.

Traffic and pedestrians stay kinematic. They brake and corner within the same grip the
weather leaves (see Caution), but they have no tyres.

## Pedals from a requested acceleration

Drivers ask for an acceleration; a car has pedals. The controller is a model-based
feed-forward with feedback on what the car actually did.

What the pedals can reach at this speed, as force at the road: `F_full` (full throttle in
this gear), `F_closed` (closed throttle: engine braking or regeneration, less whatever
drag-torque control has eased off) and `F_brake` (full brake pedal).

```
expect += (ask − expect) dt / 0.2 s          what the request should have produced by now
err     = expect − seen                      seen: d(speed)/dt, smoothed over 0.1 s
F       = m (ask + 1.0 err + integral) + drag + rolling resistance
F ≥ F_closed:  throttle = (F − F_closed) / (F_full − F_closed)
F < F_closed:  brake    = (F_closed − F) / F_brake
integral += 6 err dt, held within ±6 m/s²
```

- The integral stops when pushing harder cannot help: more brake with all four wheels in ABS
  (or the pedal at 1), more throttle with the driven wheels spinning or traction control
  holding them. Front wheels in ABS alone do not stop it, because more pedal still reaches
  the rears.
- What was learned braking fades in 0.15 s once the request changes sign.
- During a gear change the drive is interrupted whatever the pedal does, so a shortfall then
  is not answered with more throttle.
- Cars without traction control get a driver's ear: throttle is scaled back as the driven
  wheels pass 15% slip, down to 16% of the pedal at 40%.
- Below 0.25 m/s with nothing asked, the brake is held at 40%.
- The electric car blends throttle and regeneration on one pedal, as a one-pedal car does.

Checked in `selftest` for all four cars: +1.5 m/s² asked gives it within 12%; −2 m/s² stops
within −3% to +15% of `v²/(2·2)`; a stopped car creeps less than 3 cm in 5 s; yaw rate is
within 6% of `v tan(δ)/L` at city speed; on ice the stop is within 1.45× of `v²/(2 μ g)`.

**Assumption.** The controller reads the car's own model for what the pedals can reach. A
real driver or controller learns that by feel and is slower.

## Weather

| Name | Road | Friction¹ | Water film | Air | Wind | Visibility² | Daylight | Rain |
|---|---|---|---|---|---|---|---|---|
| `dry` | dry asphalt | 1.00 | | 15 °C | | 4 km | 1.0 | |
| `damp` | damp asphalt | 0.85 | | 15 °C | | 4 km | 1.0 | |
| `rain` | wet asphalt | 0.70 | 1.5 mm | 15 °C | | 1.6 km | 0.7 | 0.5 |
| `storm` | wet asphalt | 0.70 | 6 mm | 15 °C | 15 m/s across | 630 m | 0.5 | 1.0 |
| `snow` | packed snow | 0.30 | | −3 °C | | 1 km | 0.85 | |
| `ice` | wet asphalt at −2 °C: ice | 0.10 | | −2 °C | | 4 km | 1.0 | |
| `fog` | dry asphalt | 1.00 | | 15 °C | | 100 m | 1.0 | |
| `dusk` | dry asphalt | 1.00 | | 15 °C | | 4 km | 0.35 | |
| `night` | dry asphalt | 1.00 | | 15 °C | | 4 km | 0.05 | |

¹ Peak friction of a reference tyre at low speed, from `dyn::gripOf`. A tyre's own grip
multiplies it, and standing water takes more away as speed rises (hydroplaning, physics.md).
² `4000 m × 0.01^fog`.

The physical half of a weather (surface, wetness, water depth, temperature, wind, air
density) goes to the vehicle model as its `Environment`. The visual half (fog, daylight,
rain, snow cover) goes to the renderer. One name sets both, so a camera never sees a dry
road that is slippery, except `ice`, which is drawn as a faint glaze: black ice is hard to
see, and that is the point of it.

### Caution: rules driver and traffic that know the road

The rules driver and the traffic plan with comfort limits that were constants: 1.5 m/s² to
pull away, 2 m/s² to brake, 2.5 m/s² across in a corner. On a road that cannot give those,
they are scaled down. With `μ` = road friction × min(1, the car's tyre grip) and `g μ` the
grip in m/s²:

| Limit | Dry | Rule | Snow | Ice |
|---|---|---|---|---|
| Pulling away `a` | 1.5 | min(1.5, 0.35 g μ) | 1.03 | 0.34 |
| Comfortable braking `b` | 2.0 | min(2.0, 0.45 g μ) | 1.32 | 0.44 |
| Braking into a corner | 2.0 | min(2.0, 0.21 g μ) | 0.62 | 0.21 |
| Across in a corner | 2.5 | min(2.5, 0.26 g μ) | 0.77 | 0.26 |
| Yellow light: stop if it takes less than | 3.5 | min(3.5, 0.6 g μ) | 1.77 | 0.59 |
| Hardest stop traffic can make | 9.0 | min(9.0, g μ) | 2.94 | 0.98 |
| Share of the speed limit driven | 1.0 | min(√(μ/0.7), 2 × yellow × 3 s / limit) | 0.65 | 0.26 |
| Gap wanted before an unprotected left | 5 s | 5 s × √(1.5 / a) | 6.0 s | 10.5 s |

On a dry road every value equals the old constant exactly (checked in `selftest`), so dry
driving is unchanged. The speed share's second term keeps the car slow enough to stop inside
a 3 s yellow. The shares (0.35, 0.45, 0.21, 0.26, 0.6) are my choices: the largest that kept
every car out of collisions and off red lights on ice in the drives below, with the corner
limits lower because the offroader's all-terrain tyres slid first there.

**Assumption.** The rules driver is told the road's friction. A person reads it from the
look of the road and the feel of the car, and gets it wrong sometimes. Fog and darkness do
not slow the rules driver or the traffic: they know where everything is without looking.

## What the cameras see

The viewer and the network's two cameras share one renderer, so the network sees what you
see. Any weather that is not a clear noon is drawn through one shader
([render.cpp](../src/app/render.cpp)); a clear noon is drawn with no shader at all, exactly
as before, so recordings and networks from before are unaffected.

- **Fog.** Koschmieder's law: a surface's colour is mixed toward the fog's by
  `exp(−σ d)` over distance `d`, with `σ = 3.912 / visibility` (the eye's 2% contrast
  threshold). At 100 m visibility a traffic light 40 m away keeps 21% of its contrast.
  Lamps carry further: their extinction is halved, a stand-in for a bright source showing
  through fog that hides the unlit things beside it.
- **Daylight.** Every surface is lit `0.05 + 0.95 × daylight`. The sky darkens with it.
- **Headlights** switch on below half daylight: a cone ahead of the ego
  (`smoothstep(0.78, 0.96, cos θ)`), falling off as `1 / (1 + (r / 30 m)²)`. Other cars get
  head and tail lamps drawn; they do not light the road.
- **Lamps** (the lit traffic-light lens, head and tail lamps) are drawn at full brightness
  whatever the daylight.
- **Road.** Wet asphalt is up to 30% darker; ice has a faint blue-grey glaze; under the `snow`
  preset the road is drawn 77% of the way to snow white, the paint 72% and the ground 85%, so
  lane lines are faint but there.
- **Rain.** Bright two-pixel streaks on each camera image, about 4% of pixels in a downpour,
  a hash of (step, pixel) so a replay shows the same rain.

**Not drawn:** shadows, reflections on a wet road, glare, spray from other cars, drops on the
lens, street lighting, snowfall. Fog is uniform. A network trained on these images has seen
a sketch of weather, not weather.

## Telemetry

`World::ego.dyn.telemetry()` returns one record per city step; `--telemetry file.csv` writes
it, and the viewer's panel (T) draws it.

| Group | Fields |
|---|---|
| Motion | time, speed, accelerations along, across and up, pitch, roll, yaw rate, sideslip |
| Powertrain | engine or motor rpm, gear, engine torque, torque at the wheels |
| Driver | throttle, brake, steering angle, acceleration asked for |
| Each wheel | rolling speed, suspension travel, slip ratio, slip angle, load, friction of the ground under it |
| Flags | ABS active, traction control active, hydroplaning (share of the contact riding on water) |

The panel shows the four wheels as on the car from above, coloured by how much of the tyre's
dry-road peak slip is in use, and the car's acceleration as a dot on a circle of 1 g with the
road's friction drawn as a ring: outside the ring is not available. A blue arc on the road
shows where the wheels are pointing, 2.5 s ahead.

The panel earned its keep at once. It showed the sedan's rear wheels at 12% slip under gentle
braking: the automatic changed ratio in one step, and the turbine was spun up by the wheels
through the converter. Shifts now slide (physics.md, Gearbox).

## Record and replay

A run is recorded as its inputs: the seed and set-up, then for each step who was driving,
both drivers' commands and the weather (23 bytes a step, 27 kB a minute). The world is
deterministic, so stepping it again with those inputs reproduces the run exactly, including
the dynamic car's whole state. Nothing about positions is stored.

- `drive --save run.fsdrun` records; `replay run.fsdrun` plays it in the window (camera, speed
  and pause still work; the driver is on the tape); `telemetry run.fsdrun` replays it with no
  window and writes the telemetry.
- Checked in `selftest`: two minutes with a change of driver and of weather, saved, loaded
  and replayed, ends with every car, pedestrian and takeover the same and the dynamic car's
  rpm, suspension and slip angles equal to the last bit.
- Checked end to end: the telemetry written live by `drive --telemetry` and the telemetry
  written by `telemetry` from the recording of the same run are the same file, byte for byte.

A recording is tied to the build that made it: change the physics and the same inputs give a
different run. The file carries no version of the physics, only of its own format.

## Engine sound

[engine_sound.hpp](../src/app/engine_sound.hpp) synthesises the sound sample by sample from
telemetry; there are no recordings.

- **Petrol.** A four-stroke fires each cylinder once every two turns: firing frequency
  `f = rpm / 60 × cylinders / 2`. The sound is a sum of harmonics of the engine cycle
  (`rpm / 120`): the firing frequency and seven multiples with amplitude `1 / k^(1.6 − 0.8 load)`,
  so more load is brighter as well as louder, plus the half-orders between them at 12% for
  roughness and filtered noise for intake and exhaust. Loudness is `0.16 + 0.34 load`.
- **Electric.** A motor whine at the electrical frequency `rpm / 60 × 4 pole pairs` with its
  second and sixth harmonics, loudness with torque.
- **Both.** Tyre and wind noise rising with speed; rpm and load glide over 30 and 50 ms so a
  gear change does not click.

Checked in `selftest` by spectrum: the loudest component is at the firing frequency (100 Hz
for four cylinders at 3000 rpm, 200 Hz at 6000, 120 Hz for six at 2400), full throttle is
3× as loud as none, and the motor at 6000 rpm whines at 400 Hz.

**Assumption.** This is the order content of an engine, not its timbre: no exhaust
resonances, no intake tract, no cylinder-to-cylinder differences. It tells you rpm and load
by ear, which is what it is for. Nothing learns from it.

## Results

### The rules driver, four cars, five kinds of weather

Rules v6, cities 1000–1004, 10 simulated minutes each (50 minutes a cell), 30 cars and 40
pedestrians. Each cell: kilometres driven, then takeovers.

| Car | dry | rain | storm | snow | ice |
|---|---|---|---|---|---|
| electric | 11.6, none | 11.2, none | 11.3, 1 stuck | 8.8, none | 5.7, 4 stuck |
| sedan | 12.0, none | 10.1, none | 11.3, none | 9.0, none | 5.5, 1 stuck |
| hatchback | 11.8, none | 11.0, 1 stuck | 10.6, none | 9.0, none | 5.0, 1 stuck |
| offroader | 10.9, none | 11.5, none | 11.0, none | 8.4, none | 5.0, 3 stuck |

No collisions, lane departures or red lights in any of the 1000 minutes. "Stuck" is the car
waiting more than the tracker allows for a gap at an unprotected left turn; on ice it wants
10.5 s of clear road and does not start a turn on yellow it cannot finish, so it waits.

This table is why the cautions have the values they have: it was run, something failed, the
cause was found in the telemetry and fixed, and it was run again. What failed along the way:

| Seen | Cause | Fix |
|---|---|---|
| Electric car, 32 takeovers on ice | Regeneration locked the rear wheels; ABS let go below 2 m/s | Drag-torque control; ABS works down to 1 m/s |
| Sedan ran 30 reds on ice | The pedal integral unwound whenever any wheel was in ABS, so the brake never overcame converter creep at the rear | Stop integrating only when all four wheels are in ABS |
| Hatchback stuck five times | Locked wheels dragged the engine to a stop through the clutch | The clutch robot declutches below idle − 250 rpm; a stalled engine restarts |
| Offroader collided on ice | Corner entry too fast for all-terrain tyres | Corner limits scale with the car's own tyre grip |
| Stops 8% short after accelerating | Proportional kick when the request changed sign | A 0.2 s reference model of the pedals' lag |
| Rear wheels at 12% slip on every coast downshift | The automatic's ratio changed in one step | The ratio slides; the engine is rev-matched |
| Wheelspin after each upshift on snow | The pedal controller pressed harder all through the shift | No throttle correction mid-shift |
| Reds on ice at 0.5 m/s | A left-turner started on yellow as on a dry road, and took 3.4 s to reach the line | Start only if the line can be reached in time |
| Sedan crept over the line on ice | The pedal model did not know an automatic creeps | Converter creep is in the feed-forward |

### The network on a car with tyres

The round 4 network (trained on the kinematic car, at clear noon) driving the electric car.
Takeovers by kind: collision / lane / red light / hesitated / stuck.

| Car and weather | Cities | Minutes | Takeovers | By kind |
|---|---|---|---|---|
| Kinematic car, clear noon (as trained) | 1010–1019 | 100 | 23 | 13 / 0 / 2 / 8 / 0 |
| Electric, dry | 1010–1019 | 100 | 27 | 17 / 1 / 2 / 6 / 1 |
| Electric, rain felt but not seen³ | 1010–1019 | 100 | 24 | 15 / 2 / 1 / 6 / 0 |
| Electric, dry | 1010–1014 | 50 | 13 | 7 / 0 / 2 / 3 / 1 |
| Electric, rain | 1010–1014 | 50 | 32 | 6 / 0 / 18 / 8 / 0 |
| Electric, fog (100 m) | 1010–1014 | 50 | 54 | 3 / 2 / 47 / 2 / 0 |
| Electric, snow | 1010–1014 | 50 | 168 | 26 / 110 / 32 / 0 / 0 |
| Electric, night | 1010–1014 | 50 | 173 | 17 / 116 / 37 / 3 / 0 |

³ Run before the weather was drawn: the road was wet, the cameras saw a clear noon.

What this shows, and what it does not:

- **The car model alone costs little.** 27 against 23 takeovers in 100 minutes is inside the
  noise of this measurement (earlier rounds differed by more between sets of cities). A
  network that asks for an acceleration and a steering angle gets them from this car at city
  speeds, so it drives much as it did. The left-weighted network went from 25 to 37, mostly
  reds and hesitations; one run, not chased.
- **Slippery roads it cannot see cost little too**, because the rules of this city keep
  speeds low and the electric car's limits are far away in rain.
- **Weather it can see breaks it**, in the way you would predict from what it was trained
  on. Fog hides the lights: 47 reds, and it stopped at 27 of the 74 reds it met. Snow and
  darkness take away the lane lines it steers by: more than two lane departures a minute.
  It has never seen any of these images. Nothing here says a network cannot drive in snow;
  it says this one was never shown snow.

The network runs were made on a build a few controller changes older than the final one
(none of them touch the electric car's powertrain). The rules table is from the final build.

## Not done

- Hills, banked roads, highways, off-road: now on generated courses (docs/courses.md); the
  city itself is still flat and has one kind of road.
- Traffic with tyres. Other cars follow their lanes exactly at any friction.
- Training in the city's weather. The network has been trained in weather on the dynamic
  car on generated courses (docs/courses.md, "Training the network on courses"), not in
  the city, where the round 4 network still knows only dry kinematic driving.
- Sensor noise, lens effects, and everything listed under "Not drawn".
