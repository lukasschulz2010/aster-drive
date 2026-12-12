# Aster Drive

**How far does a neural driver get when the expert stops helping?** Aster Drive lets you run that experiment in a small city with traffic, pedestrians, signals and a ring road. Choose a route, perturb the car and inspect the network as it responds.

[**Download the offline simulator**](https://github.com/lukasschulz2010/aster-drive/raw/refs/heads/main/Aster-Drive.html) · [Unity project](unity/README.md) · [Test results](unity/Results) · [Contribute](CONTRIBUTING.md)

![The Aster coupe following traffic toward an intersection in the browser simulator](docs/city.png)

## Try a drive

Download **Aster-Drive.html** and open the saved file in a desktop browser. The simulator runs locally with WebAssembly. No server, account or model download is required. If your browser shows the source, save the file first. Press Space if the simulation starts paused.

1. Start with **Route net · solo** and leave the default six stops in place. The car drives until it arrives or encounters a failure.
2. Press **N** to inspect steering and acceleration activations. The camera CNN below the route network runs for comparison.
3. Choose **Drift left**, then **Run drill**. Watch the lateral error and the applied steering as the car recovers.
4. Select **Camera CNN · solo** to restart with the same traffic layout. Repeat with assistance enabled and compare takeovers, collisions and route progress.

| Control | Action |
| --- | --- |
| City map | Choose up to 12 junctions, then select Drive route |
| N | Switch between map and network inspector |
| M or arrow keys | Take control. Press M again to return control |
| C / T / W | Cycle camera, toggle telemetry or change weather |
| Space / R | Pause or restart |

## Three ways to drive

| Driver | Information available | What happens in solo mode |
| --- | --- | --- |
| Route net | Route geometry, simulated traffic tracks, signal and pedestrian distances, speed and road grip | Two trained networks predict wheel angle and acceleration at 10 Hz |
| Camera CNN | Two 64 × 32 RGB images, vehicle speed and turn intent | A convolutional network predicts the same commands from the camera inputs |
| Expert | Full simulator state and hand-written rules | Select Expert separately to see the reference behavior |

The route model has **2,618 parameters**. Its training labels come from synthetic steering and car-following equations. The route planner and simulated hazard distances supply information a real perception system would have to estimate. The two **174,972-parameter** camera checkpoints are [DAgger4](models/dagger4.bin) for the city and [Course4](models/course4.bin) for generated roads.

Assisted city runs allow the expert to intervene. Solo trials stop on failure. Manual takeovers are counted separately. The parking and highway passing exercises use scripted controls. This is a simulation experiment with no vehicle interface.

## What happened in testing

The browser engine ran the same six-stop itinerary across ten starting traffic layouts. The first four layouts also served for the camera comparison. Each trial had a 550-second limit.

| Browser test | Trips completed | Expert takeovers |
| --- | ---: | ---: |
| Route net, dry, solo | 10 / 10 | 0 |
| Route net, rain, solo | 4 / 4 | 0 |
| Route net, frequent traffic mistakes, solo | 1 / 4 | 0 |
| Camera CNN, dry, solo | 0 / 4 | 0 |
| Camera CNN, dry, assisted | 4 / 4 | 83 |
| Route net, dry, assisted on the same four layouts | 4 / 4 | 39 |

The ten dry solo route runs covered 14.54 km with no recorded collisions, lane exits or red lights. In the stress runs, three trips timed out after five stops. The camera network failed its four solo trials with one collision, two lane exits and one red light. Zero takeovers alone says little about performance.

These are development results on one city map. [Raw trials](unity/Results) and [reproduction commands](unity/README.md) include the seed ranges, model inputs and limitations.

## Build and verify

Clone the project with Git or download the [source ZIP](https://github.com/lukasschulz2010/aster-drive/archive/refs/heads/main.zip).

```sh
git clone https://github.com/lukasschulz2010/aster-drive.git
cd aster-drive
python3 tools/check-release.py
```

The quick check needs Python 3 and Node.js. It uses the shipped WebAssembly module, verifies the camera weights and exercises drift recovery, observer neutrality and a complete unassisted trip. It leaves existing builds alone.

### Native simulation

Use a C++20 compiler and CMake 3.20 or newer. Install raylib and Python before configuring for the optional 3D viewer. On macOS, `bash Studio.command city-network` launches the native city viewer with DAgger4.

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --target fsdsim --parallel 4
build/fsdsim selftest
build/fsdsim physics-test
build/fsdsim gradcheck
```

### Browser development

Install Emscripten, raylib headers, pkg-config and Python 3. The build uses the committed model files. Node.js runs the headless tests.

```sh
bash tools/build-studio-web.sh
node web/solo-test.cjs
MODES=2 REQUIRE_ARRIVAL=1 node web/policy-test.cjs 1010 1011 1012 1013
```

The build replaces the root demo and writes development variants under `build-dev/web`. The browser's training panel fits an isolated copy of DAgger4. To retrain the route model, see [train.py](unity/Training/train.py) and the [training guide](unity/README.md).

### Unity 6

Open **unity/Aster** in Unity Hub with **6000.6.9f1**. Open **Assets/Scenes/AsterCity.unity** and press Play. The scene builds the city at runtime. The Unity car uses a Rigidbody and four WheelColliders. ML-Agents training is optional.

The C# runtime and Editor scripts compiled locally. Both network implementations matched the browser predictions on 14 recorded input pairs. The Editor's Package Manager could not open its local socket in the build environment, so Unity driving and rendering are still unverified. [Run the Unity smoke test](unity/README.md#test-unity-physics).

## Explore the code

| Location | Start here |
| --- | --- |
| [src/core](src/core) | City graph, traffic, replay, CNN and backpropagation |
| [src/dyn](src/dyn) | [Vehicle physics](docs/physics.md), tires, suspension and powertrain |
| [src/studio/policy.hpp](src/studio/policy.hpp) | Inputs and forward pass of the route driver |
| [web/pilot.hpp](web/pilot.hpp) | Direct control, recovery drills and intervention rules |
| [web/observer.js](web/observer.js) | Feature maps and live neuron activations |
| [unity/Aster/Assets/Scripts](unity/Aster/Assets/Scripts) | C# inference, city generation and wheel forces |

## License

The original Aster Drive code, vehicle model and supplied neural weights use the [MIT License](LICENSE). The browser distribution contains separate notices for [Emscripten](web/Emscripten-LICENSE.txt), [raylib](web/raylib-LICENSE.txt) and the [runtime libraries](web/Runtime-LICENSE.txt). Unity and its packages are installed separately under their respective licenses.
