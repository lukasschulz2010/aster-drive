# Aster Neural Drive

## Start in Unity

On macOS, unzip the project. Run `bash unity/Open-Aster.command` from the project root. The launcher points to Unity 6000.6.9f1 and requests Play after import. Alternatively, in Unity Hub add the folder unity/Aster, open Assets/Scenes/AsterCity.unity and press Play. Use the Aster menu to reopen the scene or build a macOS player. The scene generates the city when Play starts. The first import needs the Unity Registry or a local package cache for ML-Agents 4.2.0 and uGUI 2.6.0.

The Editor could not start its Package Manager socket in the build session. The scripts compiled against the installed Unity and ML-Agents assemblies. The actual Unity scene, rendering, WheelCollider handling, standalone build and PPO connection still need a run in a normal Editor session. See unity/Results/editor-startup.txt.

## Drive

The default Route net controls steering, drive torque and braking. No expert takes over. An incident ends the trial. Choose Restart for a clean score. Changing drivers mid-trip marks mixed control.

- Use C for chase, windscreen and overhead views. Space pauses. R restarts.
- Use M to take control. Steer and drive with the arrow keys. Press N for the route model.
- Choose Camera CNN to drive with DAgger4. The input combines two camera views, speed and intended turn. A graphics device is required for this mode.
- Select junctions on the map, then choose Drive route. A new trial starts from the initial position. Loop restores the six-stop itinerary.
- Offset start displaces the car 1.15 m and rotates the heading 5 degrees. Brake ahead asks a car already in the lane to brake for three seconds.
- The colored bars display live hidden activations. Orange and blue rows update with the active network. Brightness scales independently per row.

The map comes from Aster development seed 1011. The simulator includes 280 directed lanes and connectors, 32 selectable junctions, 16 signal controllers, 42 moving vehicles and 22 pedestrian actors. A 1,560 kg Rigidbody and four WheelColliders move the player's car. Traffic follows kinematic paths. Vehicle simulation runs at 50 Hz and network decisions at 10 Hz. Unity traffic timing, physical interactions and visuals differ from the browser engine.

## What drives

Route net has 2,618 learned weights and biases. Two small ReLU networks predict wheel angle and longitudinal acceleration. The steering network receives a target 6 m ahead expressed in vehicle coordinates. The speed network receives simulated vehicle speed, road limit, grip, bend geometry, effective gap, lead speed, goal range and derived speed terms. Dry grip is fixed in Unity. The map computes a route. Traffic tracks, planned junction movements, signal state and pedestrian motion inform the gap. These privileged inputs simplify perception. A camera model must infer much of this information from pixels.

Training used synthetic steering and car-following labels derived from equations. The weights stay fixed in Play. The scene applies the network's bounded commands to the wheels, with no scripted path correction. The original 174,972-parameter DAgger4 CNN uses its own weights. Unity renders 82° and 18° vertical fields of view, each averaged from 256 × 128 to 64 × 32. Different pixels and physics create a transfer problem even when identical numerical inputs give matching network outputs.

This project uses GameObjects and WheelColliders and includes the original Aster coupe. No paid service is required.

## Test Unity physics

Close the Editor for this project. From the archive root run either command. Logs go to unity/Aster/Logs.

```sh
bash unity/Aster/Check-Aster.command
bash unity/Aster/Check-Aster.command --full-route
```

The short test runs eight simulated seconds, checks finite state, at least 70 neural decisions, over 10 m of progress and no early termination. The full test requires arrival. Both invoke the actual scene with manual Physics.Simulate steps. A successful process must also print ASTER SMOKE PASS or ASTER ROUTE PASS. The rendered camera path needs separate testing in Play mode.

## Results from Aster's original engine

The following development checks use the WebAssembly build of Aster. Each trial runs for up to 550 simulated seconds. Identical seeds give the same starting traffic. Driving changes later traffic interactions.

| Driver and scenario | Arrivals | Expert takeovers | Neural time | Distance |
| --- | ---: | ---: | ---: | ---: |
| Camera, assisted, dry 1010–1013 | 4/4 | 83 | 44.7% | 5.82 km |
| Route, assisted, dry 1010–1013 | 4/4 | 39 | 67.8% | 5.82 km |
| Camera, solo, dry 1010–1013 | 0/4 | 0 | 100% | 0.24 km |
| Route, solo, dry 1010–1019 | 10/10 | 0 | 100% | 14.54 km |
| Route, solo, rain 1010–1013 | 4/4 | 0 | 100% | 5.82 km |
| Route, solo, Campus to Docks to Park | 4/4 | 0 | 100% | 3.95 km |
| Route, solo, frequent traffic errors | 1/4 | 0 | 100% | 5.59 km |

The supervisor thresholds stayed fixed for both assisted tests. Fifty-three camera takeovers began with a projected lane departure or steering disagreement. Solo mode ends on failure and supplies no expert corrections. The four solo camera runs ended with one collision, two lane exits and one red light. The solo route runs recorded none of those events. Three intensive stress runs timed out after five of six stops. Across the four stress runs the simulator staged 152 hazards. Neural time measures control share, so read arrival and incident counts alongside it.

The dry six-stop route repeats across ten traffic layouts. The alternate route and rain runs reuse four layouts. These are development checks on one map. The camera trial uses the original Aster renderer. No Unity road score is available.

C# and WebAssembly predictions agreed within 0.000005 degrees or m/s² over 14 recorded input pairs. C# also passed 32 routing checks, 13 occupied crossing checks and three simple bicycle-model runs on the Unity map. This last test leaves out traffic, lights and tire forces. See unity/Results/csharp.txt and solo-control.txt. Opening the browser inspector during the left and right drift tests produced identical trajectories.

The JSON Lines files in unity/Results contain raw browser trials. Modes 0, 1, 2 and 3 mean camera assisted, route assisted, route solo and camera solo. Finish 0 means time limit, 1 arrival, 2 incident. The ticks array counts 50 ms steps by intervention reason. Slot zero records direct model control. The events array records the reason at the beginning of each intervention. See web/lab.js for the reason order.

## Rebuild the models and tests

Start in the archive root. Resources in unity/Aster/Assets/Resources are ready for Play. Python and Node are only needed for retraining or rebuilding. The models directory contains both camera checkpoints. Running the training script replaces the route weights locally.

```sh
python3 -m venv build-dev/route-env
build-dev/route-env/bin/python -m pip install -r unity/Training/requirements.txt
build-dev/route-env/bin/python unity/Training/train.py
bash tools/build-studio-web.sh
bash unity/Training/prepare.sh
bash unity/Training/compile.sh
node web/solo-test.cjs
REQUIRE_ARRIVAL=1 node web/policy-test.cjs {1010..1019}
MODES=0,3 node web/policy-test.cjs {1010..1013}
MODES=2 WEATHER=1 node web/policy-test.cjs {1010..1013}
MODES=2 GOALS=27,10,19 node web/policy-test.cjs {1010..1013}
MODES=2 RISK=2 node web/policy-test.cjs {1010..1013}
```

The web build needs Emscripten, Python, pkg-config and raylib headers. The map export uses CMake and Apple Clang with Accelerate. The C# checks use Unity's bundled Mono, Node, the built WebAssembly module and, for the complete project compile, the imported Unity project's Library/ScriptAssemblies directory. Override UNITY_EDITOR, UNITY_SCRIPTS or ML_ASSEMBLIES for other locations. The interface smoke test uses jsdom and runs with NEURAL_UI=1 node web/ui-test.cjs.

## Optional Unity training

The supplied route weights came from supervised training. The optional PPO configuration is a separate experiment. The training scene exposes 12 observations and two continuous actions under the behavior name Aster. A positive first action steers left. A negative second action brakes. Progress earns reward. Lateral error and failures cost reward. The default scene never starts a trainer.

After building the macOS player from the Aster menu, use a compatible ML-Agents Python environment and start from the archive root.

```sh
mlagents-learn unity/Training/aster.yaml --env=unity/Aster/Build/Aster.app --run-id=aster-city-01 --num-envs=1 --no-graphics --env-args --aster-train
```

No PPO training job ran during packaging. Its output is separate from Policy.bytes and Camera.bytes. A trainer connection and a fresh evaluation are required before using a PPO result. All driving and scores refer to this simulation.
