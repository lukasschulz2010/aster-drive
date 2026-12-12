# Vehicle physics

This is the reference for the dynamic car model in `src/dyn/`: what it simulates, the
equations it uses, what it assumes, every parameter, and how each part was checked.

**This is a simulation and nothing more.** A network that drives well here has shown that it
can drive in this model. That is not evidence that it, or anything trained this way, is fit
for a real vehicle or a public road.

## Running it

```bash
./build/fsdsim physics-test            # every check below: simulated, expected, tolerance, PASS/FAIL
./build/fsdsim physics-test braking    # one section (statics, tyres, suspension, braking, acceleration,
                                       # powertrain, cornering, hills, soft, avoidance, rollover, recovery, wind)
./build/fsdsim physics-bench           # speed: one car at each fidelity, then one car per thread
./build/fsdsim physics-run launch --car sedan --seconds 12 --fidelity 1   # a trace: launch, brake, steer or rest
```

## Files

| File | What is in it |
|---|---|
| `vec3.hpp` | Vectors, quaternions, 3×3 matrices, a small linear solver |
| `surface.hpp/.cpp` | The surface table, the environment (rain, ice, wind, snow), `gripOf()` |
| `terrain.hpp` | The ground: height, normal, surface and standing water at any (x, y) |
| `tire.hpp/.cpp` | Tyre forces on hard ground and on soft soil |
| `powertrain.hpp/.cpp` | Engine or motor, clutch or torque converter, gearbox, differentials |
| `vehicle.hpp/.cpp` | The car: body, suspension, wheels, brakes, ABS, traction control, aerodynamics |
| `presets.cpp` | Four cars |
| `src/app/physics_tests.cpp` | The validation suite and the benchmark |

The library (`fsddyn`) depends on nothing else in the project and uses double precision.
How it is connected to the city, its weather, cameras, telemetry and replay is in
[integration.md](integration.md).

## Conventions

- SI units throughout. Angles in radians unless a name says degrees.
- World frame: x east, y north, z up. Body frame (ISO 8855): x forward, y left, z up.
- Wheels are numbered FL 0, FR 1, RL 2, RR 3.
- Read-outs: pitch is positive nose-up, roll is positive right-side-down, steer is positive left.
- Slip ratio `kappa = (w r_e - v_x) / |v_x|`; slip angle `tan(alpha) = -v_y / |v_x|`, both at
  the contact patch.

## The car as 15 degrees of freedom

| Part | Degrees of freedom |
|---|---|
| Sprung body | 6: position and orientation (a quaternion) |
| Suspension | 4: each wheel's travel along the body's z axis |
| Wheels | 4: each wheel's spin |
| Engine or motor | 1: its speed (tied to the wheels when the clutch is home) |

Each wheel can only move along the body's z axis (a sliding pillar). Across that axis a
wheel is part of the body, so its mass adds to the body's inertia in x and y and about every
axis, but not in z. With `m` a wheel's mass, `rho` its position in the body frame, `S` the
cross-product matrix of `rho` and `P = diag(1, 1, 0)`, each step solves the 6×6 system

```
[ m_s I + sum m P        -sum m P S     ] [ a     ]   [ F ]
[ -(sum m P S)^T    J - sum m S P S     ] [ alpha ] = [ T ]
```

for the body's linear acceleration `a` and angular acceleration `alpha`. `F` and `T` collect
gravity, spring forces, the tyres' in-plane forces, aerodynamics, the gyroscopic term
`-w x J w` and the centripetal and Coriolis terms of the moving wheels. Each wheel's travel
then follows

```
m z'' = F_tyre,z - F_spring + m g_z - m (a + alpha x rho + w x (w x rho))_z
```

**Consequence of the sliding pillar.** The roll centre is at ground level and there is no
camber gain, bump steer, anti-dive or anti-squat geometry. A side force on a leaning car has
a small component along the pillars, which lifts the body slightly (jacking); the bank test
below accounts for it.

## Suspension

Per wheel, with travel `x` (compression positive) and its rate `v`:

```
F = max(0, F_static + k x) + c(v) v + k_arb (x - x_other side) + F_stop
c(v) = c_bump when compressing, c_rebound when extending
F_stop = k_stop (x - x_bump)  past the bump stop,  k_stop (x + x_droop)  past the rebound stop
```

This is the spring-damper law `F = -k x - c v` written about the loaded position, with two
damper rates, an anti-roll bar and travel limits. The spring cannot pull (`max(0, …)`): at full
droop the wheel hangs on its rebound stop. A stop also adds twice the damper's rate while the
wheel is still moving into it, and travel is held within 5 cm past either stop. Wheel loads come out of this, never go in: weight
transfer, roll, dive and squat are results. They feed the tyres, so they change grip,
steering, braking and stability.

`F_static` and the wheel positions are derived in `Vehicle::derive()` from total mass, the
front weight share and the height of the whole car's centre of mass, by taking the four
unsprung masses (at hub height) out of the total.

## Tyres

### Contact

A wheel is a thin disc. The rim point that reaches deepest into the ground lies along the
ground's normal, taken within the wheel's plane. One, three or five rim points are tested
(by fidelity), spread over ±37° of the rim, so a kerb or rock is met before the axle is over
it. Depth is measured square to the ground. Vertical force:

```
F_z = max(0, k_t d + c_t d')        d = tyre deflection along the ground normal
```

Rolling radius `r_e = R - d / 3`, loaded radius `r_l = R - d`.

### Force curves (hard ground)

Pacejka's Magic Formula in each direction:

```
F = D sin(C atan(B s - E (B s - atan(B s))))
D_x = mu_surface  grip_x  F_z  (1 - loadSens_x (F_z - F_z0) / F_z0)      (same for y)
K_x = k_x F_z  stiff_surface                           longitudinal slip stiffness
K_y = pKy1 F_z0 sin(2 atan(F_z / (pKy2 F_z0)))  stiff_surface     cornering stiffness
B = K / (C D)
```

The shape factor `C` is chosen per surface so that a fully sliding tyre keeps `slide` times
the tyre's own sliding share: on gravel a locked wheel grips nearly as well as a rolling one
(it ploughs), on ice much worse.

**Combined slip.** The force opposes the slip velocity. With `s = |(kappa, tan alpha)|`:

```
F_x = (kappa / s) MF_x(s)        F_y = (tan alpha / s) MF_y(s)
```

so braking or driving hard takes side force away, and the total stays inside the friction
ellipse (checked).

**Load sensitivity.** Grip per newton falls as load rises, so weight transfer costs total
grip. That is where understeer and oversteer balance, and the gap between `mu g` and the
lateral acceleration a car reaches, come from.

**Transient slip.** A tyre must roll about a relaxation length `sigma` to build its force:

```
d(kappa)/dt = (v_slip,x - |v_x| kappa) / sigma_x        (same for tan alpha with sigma_y)
```

At a standstill this is a spring wound up by slip distance, which is what holds a parked car
on a hill. The wound-up slip is limited to about `2 D / K` at rest (a carcass can only wind
up as far as friction holds it), opening to the full range by 1 m/s.

**Low-speed damping.** Below 2.5 m/s the car would ring on its wound-up tyres, so slip is
added in proportion to slip velocity (0.7 of critical for a quarter of the car on the tyre's
stiffness; the idea is Pacejka 2012, section 8.6). Its dependence on the wheel's own speed is
taken implicitly, and the same implicit part is given to the body, so wheel and body feel the
same force.

**Rolling resistance.** `f = f0 (1 + 0.81 (v / 44.7 m/s)^2.5)`, a moment on the wheel. A driven
wheel's rolling resistance is paid by drive torque, not out of its grip.

**Hydroplaning** (Horne, NASA TN D-2056). Full lift-off near `v_p = 6.36 sqrt(p[kPa])` km/h.
Below it the share `(v / v_p)^2` of the patch rides on water, with friction 0.05 and a tenth
of the slip stiffness. That share is scaled by how far the water is beyond what the tread
clears: nothing up to 0.3 × tread depth, all of it 2.5 mm deeper. Water drag
`½ rho_w b h v²` pushes back on the patch (`h` no more than the tyre's diameter).

### Soft ground (mud, sand, deep snow)

```
Sinkage, rigid wheel (Bekker):       z = [3 W / ((3 - n)(k_c + b k_phi) sqrt(D))]^(2 / (2n + 1))
Sinkage, flattened tyre:             z = [(p_i + p_c) / (k_c / b + k_phi)]^(1 / n)
  the smaller of the two is used (and no more than the soft layer's depth)
Compaction resistance:               R_c = (k_c + b k_phi) z^(n+1) / (n + 1)
Most the soil can give (Mohr-Coulomb):  F_max = (c A + W tan phi)  tread
Build-up with slip (Janosi-Hanamoto):   F = F_max (1 - exp(-j / K)),  j = slip × contact length
```

`b` is tyre width, `D` its diameter, `p_i` inflation pressure, `p_c` 30 kPa of carcass
stiffness, `A = b × contact length`. The build-up is implemented as a Magic Formula with
`C = 1` and `B = l / K`, which has the same initial slope and limit and no peak. The contact
length is `l = max(0.12 m, sqrt(D z))`. While the car steers nearly straight the rear wheels
follow the fronts' ruts and meet half the compaction resistance. Sinkage follows the load
with a 50 ms lag. Letting air out of the tyres reduces sinkage and resistance (checked).

### Where a tyre grips hardest

`tireForces()` also returns the slip at which each curve peaks (12% on dry asphalt, 19% on
gravel, 7% on packed snow, 2% on ice). ABS and traction control aim at it.

## Surfaces and environment

| Surface | mu dry | mu wet | Sliding share | Stiffness | Rolling res. | Loose-tread bonus | Soft |
|---|---|---|---|---|---|---|---|
| asphalt | 1.00 | 0.70 | 1.00 | 1.00 | 0.012 | 0 | |
| concrete | 0.95 | 0.70 | 1.00 | 1.00 | 0.011 | 0 | |
| gravel | 0.60 | 0.55 | 1.25 | 0.50 | 0.025 | 0.20 | |
| dirt | 0.68 | 0.45 | 1.10 | 0.60 | 0.030 | 0.15 | |
| grass | 0.45 | 0.25 | 1.00 | 0.50 | 0.070 | 0.25 | |
| rock | 0.80 | 0.55 | 1.00 | 1.00 | 0.020 | 0.10 | |
| packed snow | 0.30 | 0.25 | 0.90 | 0.50 | 0.030 | 0.30 | |
| ice | 0.10 | 0.07 | 0.70 | 0.60 | 0.012 | 0 | |
| mud | | | | | 0.030 | 0.50 | n 0.5, k_c 13.19 kN/m^1.5, k_phi 692 kN/m^2.5, c 4.14 kPa, phi 13°, K 6 mm, 0.25 m deep |
| sand | | | | | 0.030 | 0.25 | n 1.1, k_c 0.99, k_phi 1528, c 1.04 kPa, phi 28°, K 25 mm |
| deep snow | | | | | 0.030 | 0.30 | n 1.6, k_c 4.37, k_phi 197, c 1.03 kPa, phi 19.7°, K 30 mm |

Friction values are mid-range of commonly published peak values for passenger tyres. The
soft-soil values are terrain values of the kind tabulated in Wong, *Theory of Ground
Vehicles* (dry sand, a clayey soil at high moisture, snow). All of them were written down
from memory, not copied from a source open in front of me, so treat them as representative
and check them before relying on any one.

`Environment` carries gravity, air density (`airDensityAt()` gives the standard atmosphere),
wind, wetness 0–1, standing water in mm, temperature and fresh snow depth.

- Wetness moves hard surfaces from `mu dry` to `mu wet`, and softens soil (`tan phi` falls by up to 25%).
- At or below 0 °C a wet hard surface becomes ice in proportion to its wetness.
- More than 3 cm of fresh snow buries any surface: the wheel is on deep snow of that depth.
  Less than that only wets the surface (as wetness 0.5).
- Standing water on the terrain (a puddle or ford) wets the surface, adds drag, and can hydroplane.

## Powertrain

### Petrol engine

```
T_e = thr (T_wot(rpm) + T_fr) - T_fr          T_fr = f0 + f1 w
```

`T_wot` is a table of full-throttle torque against rpm. Closed throttle gives engine
braking. The pedal reaches the engine through a first-order lag. An idle governor
(proportional plus integral) opens the throttle to hold idle. Above the limiter fuel is cut until 150 rpm below
it. A manual with the robot switched off stalls if dragged under 350 rpm with the clutch home.

### Electric motor

Constant torque up to base speed, then constant power: `T = min(T_max, P_max / w)`. Lifting
off blends in regeneration, `min(T_regen, P_regen / w)`: all of it with the pedal released,
none above 10% pedal, and fading from 3 m/s down to nothing at 1 m/s. One gear.

### Clutch (manual)

Karnopp stick-slip: the clutch is locked while it can carry the torque locking needs, and
otherwise passes its capacity `T_cap × engagement` in the direction of slip. A robot works
the pedal unless `autoClutch` is off: it bites as the engine revs (higher with more pedal),
holds the engine there while the car gathers speed, eases off if the driven wheels spin, and
declutches before a stall. A second robot shifts unless `autoShift` is off.

Wheels that lock under braking would drag the engine to a stop through a closed clutch in a
few hundredths of a second, so the robot declutches at once below idle − 250 rpm. An engine
dragged below 350 rpm with the clutch home stalls anyway; with the drive free the starter has
it running again after 0.8 s.

### Torque converter (automatic)

Kotwicki's quadratic fit (SAE 820393), with pump and turbine speeds `w_p`, `w_t`:

```
w_t < 0.9 w_p:   T_p = c (3.4325 w_p² + 2.2210 w_p w_t - 4.6041 w_t²) 10⁻³
                 T_t = c (5.7656 w_p² + 0.3107 w_p w_t - 5.4323 w_t²) 10⁻³
otherwise:       T_p = T_t = c (-6.7644 w_p² + 32.0084 w_p w_t - 25.2441 w_t²) 10⁻³
```

`c` scales the fit so a stalled turbine holds the engine at `stallRpm` on full throttle. From
`lockupGear` up a lock-up clutch closes over 0.4 s and the converter fades out.

### Gearbox and shift schedule

Upshift when the engine would turn faster than a speed that rises with pedal (`upLo` to
`upHi`), downshift below `downLo` to `downHi`, kick down above 85% pedal. The decision uses
ground speed and the driver's pedal, not wheel speed or the traction-controlled throttle, so
spinning wheels do not cause a shift. A shift takes `shiftTime`.

**Manual.** The robot opens the clutch and lifts the throttle; the ratio changes halfway
through, with the clutch open, and the clutch then takes up the difference in speed.

**Automatic.** The throttle is eased to 40%, the lock-up clutch opens in the first 0.1 s, and
then the ratio slides from the old gear's to the new one's:

```
x = (t − 0.1 s) / (shiftTime − 0.1 s), held to 0..1
ratio = from + (to − from) x² (3 − 2x)
```

This stands for the inertia phase of a real shift, where one clutch lets go as the next takes
up. On a downshift the engine is also rev-matched: it is given the torque to follow the
turbine up (`I_e (ω_turbine − ω_engine) / 0.03 s`, plus its friction), so the converter has
almost nothing to pass.

Why: with the ratio changing in one step, a coasting 3→2 downshift made the wheels spin the
turbine up at once through the converter. The telemetry showed −1850 N m at the sedan's rear
wheels and 12% slip for a twentieth of a second, under gentle braking on a dry road. With
the slide and the rev-match the same shift peaks near −460 N m.

**Assumption.** The slide is a smoothstep in time, not the result of two clutch pressures.
The manual's robot does not rev-match, so an upshift ends with a short push as the clutch
absorbs the engine's surplus speed (about 1 m/s² for 0.2 s in the hatchback), which on snow
can spin the front wheels for a moment.

### Engine locked to the wheels

With the clutch home the engine's inertia rides on the wheels. For open differentials with
torque shares `w_i`, wheel inertias `I_i` and resisting torques `b_i`:

```
T_d = eta G (T_e + I_e G sum(w_i b_i / I_i)) / (1 + eta G² I_e sum(w_i² / I_i))
```

### Differentials and drive layout

Front, rear or all-wheel drive (`frontSplit` of the torque forward). Each differential is
open (equal torque), locked (equal speed) or limited-slip (a friction coupling of
`lsdPreload + lsdBias × torque` resisting any speed difference). Locked and limited-slip are
applied as implicit velocity couplings after the wheels have moved, so they cannot chatter.
A low range multiplies every ratio.

## Brakes, ABS and traction control

Brake torque is pedal × `brakeTorque` per wheel through a 60 ms lag, plus the handbrake on the
rear. Friction torques (brakes, rolling resistance) take speed off a wheel but never reverse
it within a step, so a held wheel stays exactly still.

**ABS** releases a wheel whose slip passes 1.33× the tyre's peak slip and reapplies below
0.75×. It works down to 1 m/s.

**Drag-torque control.** ABS can release a brake but not an engine. If a driven wheel is
past 1.33× peak slip in the braking direction above 1 m/s, `dragEase` rises to 1 in 50 ms and
falls back over 0.7 s once the wheel recovers. The electric car's regeneration is multiplied
by `1 − dragEase`; a petrol engine is given `dragEase` × just enough throttle to cancel its
own friction. Without it the electric car's regeneration locked the rear axle on ice and no
amount of ABS could free it. Cars without ABS do not have it.

**Traction control** has the two actuators a real one has:

- Each driven wheel's own brake holds it at the tyre's peak slip (plus 0.03 m/s at a crawl),
  with up to twice the pedal's full torque. Across an open differential this also sends
  torque to the wheel that still has grip.
- The engine follows more slowly: while every driven wheel is at its limit and the brakes are
  burning more than 5% of the drive torque, the throttle is cut; it returns once every wheel
  is below three quarters of its limit.
- The allowance shrinks as the tyre corners, to a fifth of the peak once its slip angle is at
  0.4 of the angle where side grip peaks, so power cannot swing the tail out.

**Assumption.** Both controllers are told the tyre's peak slip and its slip angle. A real one
has to estimate them from wheel speeds and inertial sensors, and is worse for it. There is no
stability control (no yaw control by braking single wheels).

## Steering, aerodynamics, body shell

- Steering: road-wheel angle `steer × maxSteer`, rate-limited; Ackermann geometry
  `tan(delta_i) = L tan(delta) / (L ∓ t/2 tan(delta))`.
- Aerodynamics, with air velocity relative to the car in the body frame:
  `F_x = -½ rho |v| CdA v_x`, `F_y = -½ rho |v| CyA v_y` acting `pressureAhead` in front of the
  centre of mass, `F_z = -½ rho ClA v_x²`. Wind is part of the air velocity.
- Twelve points on the shell (eight corners, four along the belly) push back if they reach the
  ground (300 kN/m, friction 0.5): a car can high-centre on a crest or land on its roof. They
  are tested every step while anything touches or the car is tipped past 32°, otherwise every
  eighth step. `rolledOver` is set when the body's up axis is more than 60° from vertical.

## Stepping

Fixed step, semi-implicit Euler (velocities first, then positions), in this order: controls
through their actuators; each wheel's contact, slip and tyre force; ABS and traction control;
powertrain and wheel spin; suspension forces; the 6×6 solve; wheel travel; the body.

| Fidelity | Step | Contact points per tyre |
|---|---|---|
| 0 | 2 ms | 1 |
| 1 (default) | 1 ms | 3 |
| 2 | 0.5 ms | 5 |

Physics has no dependence on rendering or wall-clock time and holds no global state, so any
number of cars can step on separate threads. Two runs with the same inputs end in
bit-identical states (checked, also across threads). Everything that changes is in
`Vehicle::s` (a plain struct): copying it is a checkpoint, and a run resumed from a copy
matches the unbroken run bit for bit (checked). Pausing is not calling `step()`.

### Speed

`fsdsim physics-bench`, release build, Apple M-series laptop with 14 cores, the offroader
weaving at 12 m/s:

| Fidelity | Flat ground | Rolling gravel and dirt |
|---|---|---|
| 0 | 368,000 steps/s, 735 × real time | 325,000 steps/s, 650 × |
| 1 | 340,000 steps/s, 340 × | 283,000 steps/s, 283 × |
| 2 | 343,000 steps/s, 171 × | 246,000 steps/s, 123 × |

Fourteen cars, one per thread, at fidelity 1 on the hills: 2,577 simulated car-seconds per
second, every thread ending in the same state to the last bit.

## Parameters

`VehicleParams` (per axle where two values are given: front, rear):

| Field | Unit | Meaning |
|---|---|---|
| `mass`, `unsprung[2]` | kg | Whole car; one wheel assembly |
| `frontWeight`, `cgHeight` | –, m | Static front weight share; height of the whole car's centre of mass |
| `inertia` | kg m² | Sprung body: roll, pitch, yaw |
| `wheelbase`, `track[2]` | m | |
| `wheelInertia[2]` | kg m² | One wheel about its axle |
| `spring[2]`, `bump[2]`, `rebound[2]` | N/m, N s/m | At the wheel |
| `antiRoll[2]` | N/m | Force per metre of left-right travel difference |
| `travelBump[2]`, `travelDroop[2]`, `stopRate` | m, N/m | Travel to each stop; stop stiffness |
| `tire[2]` | | See below |
| `brakeTorque[2]`, `handbrakeTorque`, `brakeTau` | N m, s | Per wheel at full pedal |
| `abs`, `tcs` | | Switches |
| `maxSteer`, `steerRate`, `ackermann` | rad, rad/s, – | At the road wheels |
| `dragArea`, `sideArea`, `liftArea`, `pressureAhead` | m², m | CdA, CyA, ClA |
| `halfLength`, `halfWidth`, `clearance`, `roofHeight` | m | Body shell |
| `powertrain` | | See below |

`TireParams`: `fz0` nominal load; `gripX`, `gripY` peak friction relative to the surface's;
`loadSensX`, `loadSensY`; `cx`, `cy`, `ex`, `ey` Magic Formula shape and curvature; `kx`;
`pKy1`, `pKy2`; `relaxX`, `relaxY`; `offroad` (0 road tread to 1 mud-terrain: the share of a
surface's loose-tread bonus it earns); `pressure` kPa; `tread` mm; `width`, `radius`; `rate`,
`damp` (vertical).

`PowertrainParams`: `electric`; `engine` (torque table, `idle`, `redline`, `limiter`,
`inertia`, `friction0`, `friction1`, `throttleTau`, `cylinders`); `motor` (`torque`, `power`,
`regenTorque`, `regenPower`, `inertia`, `throttleTau`); `gearbox` (Automatic, Manual, Direct);
`ratios`, `reverse`, `finalDrive`, `lowRange`, `efficiency`; `shiftTime`; `upLo`, `upHi`,
`downLo`, `downHi`; `autoShift`, `autoClutch`; `clutchCapacity`; `stallRpm`, `lockupGear`;
`drive`, `frontSplit`; `frontDiff`, `rearDiff`, `centreDiff`; `lsdPreload`, `lsdBias`.

### The four cars

| | hatchback | sedan | electric | offroader |
|---|---|---|---|---|
| Modelled on | a 1.6 petrol compact | a 2.0 turbo sports sedan | a single-motor electric sedan | a 4.0 V6 body-on-frame 4×4 |
| Mass | 1280 kg | 1570 kg | 1765 kg | 2250 kg |
| Front weight | 61% | 50% | 47% | 53% |
| Centre of mass height | 0.54 m | 0.52 m | 0.46 m | 0.74 m |
| Wheelbase, track | 2.62, 1.54 m | 2.85, 1.59 m | 2.875, 1.58 m | 2.79, 1.60 m |
| Tyres | 195/65 R15 | 225/45 R18, grip 1.05 | 235/45 R18 | 265/70 R17 all-terrain, grip 0.90 |
| Power, torque | 82 kW, 155 N m | 194 kW, 400 N m | 194 kW, 340 N m | 200 kW, 380 N m |
| Gearbox | 5-speed manual | 8-speed automatic | single 9.04:1 | 5-speed automatic, low range 2.57 |
| Drive | front | rear | rear | all, limited-slip centre and rear |
| Traction control | no | yes | yes | yes |
| Ride frequency front, rear | 1.25, 1.45 Hz | 1.35, 1.55 Hz | 1.3, 1.5 Hz | 1.15, 1.3 Hz |
| Roll gradient (simulated) | 6.4°/g | 4.4°/g | 4.7°/g | 7.4°/g |
| Understeer gradient (simulated) | 0.50°/g | 0.01°/g | −0.14°/g | 0.24°/g |
| 0–100 km/h (simulated) | 11.3 s | 5.9 s | 6.1 s | 8.2 s |
| 100–0 km/h (simulated) | 40.8 m | 38.7 m | 39.2 m | 44.1 m |
| Most lateral acceleration (simulated) | 0.90 g | 0.99 g | not run | 0.81 g |

Masses, dimensions, gearing and power are close to production cars of each kind, recalled
from memory rather than taken from a data sheet. Spring and damper rates were set from ride
frequency and damping ratio. For orientation only: cars like the sedan and the electric are
usually quoted at about 6 s to 100 km/h, a compact like the hatchback at about 11 s, and good
road tyres stop from 100 km/h in 35–40 m. No test depends on those figures; every test
compares the simulation with an equation.

## Validation

`fsdsim physics-test` runs 126 checks in 13 sections; all pass (8 s). Each subsystem is tested on
its own before the whole car is. The table gives the main ones, from the run on 2026-12-09.

| What | Simulated | Expected | From |
|---|---|---|---|
| Wheel loads at rest, four cars | within 0.05% | `m g` × weight split | statics |
| Tyre peak force, stiffnesses, friction ellipse | within 0.05% | the model's own definitions | unit test |
| Sand: sinkage 0.1006 m, resistance 1321 N | exact | Bekker, worked by hand | unit test |
| Body bounce and wheel hop after a knock | within 0.5%, 2.3% | two-mass quarter-car, RK4 | independent ODE |
| Parked across a 30° bank | loads and side force within 0.01% | `W cos`, `W sin` | statics |
| Pitch crawling over a 6 cm hump | 0.0225 rad | `H / L` = 0.0211 | geometry |
| 100–0 km/h, ABS, dry, four cars | 1.03–1.05 × ideal | `v² / (2 mu g)` | |
| Same, wet; 50–0 on ice | 1.02 ×; 1.10 × | `v² / (2 mu g)` | |
| 100–0 km/h, wheels locked | 47.8 m | 47.9 m | sliding friction |
| Braking through 8 mm of water from 115 km/h | 352 m | 325 m | Horne's law integrated by hand |
| 0–50 and 0–100 km/h, four cars | within 6.4% and 2.5% | two-state model stepped by hand | Gillespie ch. 2 |
| Top speed, sedan and electric | within 0.9% | thrust = drag + rolling resistance | |
| Wheel torque in gear | exact | `eta G (T_e - I_e w')` | |
| Engine braking; regeneration | within 1.6%; 4.7% | friction torque through the gears | |
| Open differential on ice and asphalt | 311 N | 308 N | equal torque each side |
| Steer at walking pace, four cars | within 0.5% | `L / R` | Ackermann |
| Steer at 0.25 g, four cars | within 0.9% | `L / R + K a_y` | bicycle model, with load transfer |
| Roll at 0.25 g, four cars | within 0.2% | moment / roll stiffness | springs, bars and tyres in series |
| Most lateral acceleration | 0.90–0.94 of `mu g` | 0.85–1.0 | load sensitivity |
| Snow hill, front, rear and four-wheel drive | climbs 0.9 ×, fails 1.1 × | traction-limited grade | |
| Rolling down 5°; sliding down a frictionless 8° bank | within 0.3% | `g (sin - f cos)`; `g sin cos` | |
| Gravel launch, locked 4×4 | 6.10 m/s² | `mu g` = 6.21 | |
| Coasting in mud | 1.61 m/s² | 1.57 | summed Bekker resistance |
| 6% muddy climb | hatchback stuck, offroader climbs | Mohr-Coulomb pull less resistance | |
| Double lane change, four surfaces | 1.01–1.24 × | `sqrt(mu g / curvature)` | |
| Tilt table, rigid suspension | within 0.3% | `track / 2h` | static stability factor |
| Tilt table, real springs | 0.85–0.88 of that | 0.82–0.97 | body lean |
| Fishhook at 90 km/h | sedan and offroader slide; offroader on 1.45-grip tyres rolls | rolls only if grip > stability factor | |
| Understeer, front-wheel drive | runs wide, front slip 27° vs 3° rear; lift-off recovers in 2.2 s | | |
| Oversteer, rear-wheel drive | tail out 2.1 s after full throttle; countersteer catches it; holding on spins | | |
| Same with traction control | 2.4° of sideslip | | |
| Crosswind gust | within 0.3% | side force / mass | |
| Same run twice | bit-identical | | |
| Stopped at 4 s, resumed from a copy of the state | bit-identical to the unbroken run | | |

Bands rather than single numbers are used where the textbook formula leaves out something the
simulation has (ABS cycling, load sensitivity, body lean, driver tracking error). Three of
those bands rest on values recalled from memory rather than derived: the locked-wheel share of
peak grip (0.70–0.85), the tilt-table ratio as a share of the stability factor (0.82–0.97),
and the limit lateral acceleration as a share of `mu g` (0.85–1.0).

What the checks found and fixed along the way: tyre contact was measured vertically instead of
square to the ground (wrong on any slope); ABS and traction control aimed at a fixed slip
instead of the surface's own peak; traction control through a torque converter could not hold
a snow hill until it got brakes; the manual's clutch robot bogged the engine; a damping term
acted on the wheel but not on the body. Driving the cars in the city found more, listed in
[integration.md](integration.md): regeneration locking an axle on ice, an engine stalled by
locked wheels, and a gearbox that changed ratio in one step.

## Not modelled

- Suspension geometry: camber and toe change, roll-centre height, anti-dive, anti-squat.
- Tyre width (the contact is a line in the wheel's plane), camber thrust, aligning torque,
  tyre temperature and wear.
- Stability control, torque vectoring, regeneration blended with friction brakes.
- Brake fade, driveline shaft compliance and backlash, turbo lag, engine temperature.
- Aerodynamic pitch moment and ground effect.
- Terrain that deforms and stays deformed: ruts are not left behind (the rear wheels' benefit
  from the fronts' ruts is a fixed factor).
