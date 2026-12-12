#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstdint>
#include <cstring>
#include <string>
#include "dataset.hpp"
#include "world.hpp"
#include "viewopts.hpp"

int runEval(int rules, int seedA, int seedB, float minutes, int nNpc, int nPed);
int runTrafficTest(int seed, float minutes, int nNpc, int nPed);
int runSelftest();
int runTelemetry(const char* run, const char* out);
int runCourseTest();
int runCourseRecord(const char* self, int seedA, int seedB, float km, const char* outDir, int jobs);
int runCourseDagger(const char* self, const char* ckpt, int seedA, int seedB, float km, const char* outDir, int round, float share, int jobs);
int runCourseNetEval(const char* ckpt, int seedA, int seedB, float km, bool mix, const std::string& kinds, const std::string& car,
                     const Weather& wx, bool log);
int runCourseJudge(const char* self, const std::string& run, int seedA, int seedB, float km, int jobs);
int runCourseCams(int seed, float km, const char* out, const std::string& kinds, const std::string& car, const Weather* wx,
                  const std::string& times);
int runCourseEval(const std::string& kinds, int seedA, int seedB, float km, const std::string& car, const Weather& wx, bool log);
int runNetInfo(int frames);
int runGradCheck(const std::string& data, int frames);
int runOverfit(const std::string& data, int steps);
int runTrain(const std::string& data, const std::string& out, int epochs, float lr, uint64_t seed, int oversample,
             int frames, int leftOver, const char* init);
int runPredict(const std::string& ckpt, const std::string& rec, const std::string& out);
#ifdef FSD_HAVE_RAYLIB
int runCourseView(const std::string& kind, int seed, float km, const std::string& car, const Weather& wx, const char* shot,
                  float shotAt, bool mute, const char* net, bool mix);
int runViewer(unsigned long long seed, int rules, int nNpc, int nPed, const char* shot, float shotAt, const char* net,
              int look, const ViewOptions& opts);
int runNetEval(const char* ckpt, int seedA, int seedB, float minutes, int nNpc, int nPed, bool log);
int runFeatures(const char* ckpt, const char* rec, int frame, const char* out);
int runSaliency(const char* ckpt, int seedA, int seedB, float minutes, const char* out, int nNpc, int nPed,
                int samples, bool stats);
int runLightCheck(int seedA, int seedB, float minutes, const char* out, int nNpc, int nPed);
int runStops(const char* ckpt, int seedA, int seedB, float minutes, int nNpc, int nPed);
int runDagger(const char* ckpt, int seedA, int seedB, float minutes, const char* outDir, int round, float share,
              int nNpc, int nPed);
int runJudge(const char* self, const std::string& run, int seedA, int seedB, float minutes, int nNpc, int nPed,
             int jobs);
int runRecord(int seedA, int seedB, float minutes, const char* outDir, int nNpc, int nPed);
int runPlay(const char* path, int from, const char* shot);
#endif

namespace {
const char* opt(int argc, char** argv, const char* key, const char* def) {
  for (int i = 2; i + 1 < argc; ++i)
    if (!std::strcmp(argv[i], key)) return argv[i + 1];
  return def;
}

bool hasFlag(int argc, char** argv, const char* key) {
  for (int i = 2; i < argc; ++i)
    if (!std::strcmp(argv[i], key)) return true;
  return false;
}

void usage() {
  std::puts(
      "fsdsim: a small C++ city for learning end-to-end driving (guide steps 1-11)\n"
      "\n"
      "  fsdsim drive [--seed 1] [--rules 6] [--net ckpt.bin] [--look steer|pedal]\n"
      "                                                drive the city in a 3D window\n"
      "  fsdsim eval [--rules 6 | --net ckpt.bin] [--seeds 1000-1004] [--minutes 10]\n"
      "                                                score a rules version (headless) or a network\n"
      "  fsdsim traffic-test [--seed 1] [--minutes 10] traffic alone; must be crash-free\n"
      "  fsdsim selftest                               city, signal and car-model checks\n"
      "  fsdsim record [--seeds 1-20] [--minutes 5] [--out data.nosync]\n"
      "                                                the rules drive, both cameras record, with shoves\n"
      "  fsdsim play <folder or .rec> [--from 0]       the dataset as a flipbook, labels drawn on\n"
      "  fsdsim datacheck [data.nosync]               frame counts, label stats, recovery check\n"
      "  (.nosync: iCloud Drive skips the dataset when the project sits in a synced folder)\n"
      "  fsdsim netinfo [--frames 1]                   the network's layers and weight count\n"
      "  fsdsim gradcheck [data.nosync] [--frames 1]  backprop vs numerical gradients (double)\n"
      "  fsdsim overfit [data.nosync] [--steps 400]   memorise 256 frames; times the training step\n"
      "  fsdsim train [data.nosync] [--epochs 12] [--out runs/main] [--lr 1e-3] [--oversample 1] [--frames 1] [--left 1]\n"
      "               [--init ckpt.bin]                one checkpoint per epoch, training and held-out loss;\n"
      "                                                --frames 2 adds the frame from 0.3 s before; --init starts\n"
      "                                                from a checkpoint's weights (fine-tuning); several data\n"
      "                                                folders join with commas: data.nosync,data.nosync/courses\n"
      "  fsdsim predict <ckpt.bin> <drive.rec> [--out file.csv]   label vs network, frame by frame\n"
      "  fsdsim judge [runs/main] [--seeds 1000-1009] [--minutes 10] [--jobs 6]\n"
      "                                                every checkpoint drives; keeps the fewest interventions\n"
      "  fsdsim features <ckpt.bin> [--rec data.nosync/drive_1000.rec] [--frame 600] [--out features.png]\n"
      "                                                conv1's 24 feature maps on one frame\n"
      "  fsdsim saliency <ckpt.bin> [--seeds 1000-1009] [--out saliency.png] [--samples 32] [--stats]\n"
      "                                                where it looks at a green, a red, a left turn, stopped;\n"
      "                                                --stats: does it treat red and green differently when stopped?\n"
      "  fsdsim stops [ckpt.bin] [--seeds 1000-1009] [--minutes 10]\n"
      "                                                every stop it makes, and why; no ckpt: the rules\n"
      "  fsdsim lightcheck [--seeds 1000-1009] [--minutes 5] [--out lights.png]\n"
      "                                                can the cameras tell red from green, 40 m out to the line?\n"
      "  fsdsim dagger <ckpt.bin> [--seeds 21-40] [--minutes 5] [--round 1] [--share 0.7] [--out data.nosync]\n"
      "                                                step 11: the network drives, the rules label every frame\n"
      "\n"
      "  fsdsim replay <run.fsdrun>                    watch a run recorded with drive --save\n"
      "  fsdsim telemetry <run.fsdrun> [--out file.csv]  step a recorded run again, write the car's telemetry\n"
      "  fsdsim physics-test [section] | physics-bench | physics-run <script> [--car sedan] [--seconds 12] [--fidelity 1]\n"
      "                                                the vehicle model's checks, speed and traces (docs/physics.md)\n"
      "\n"
      "  generated courses (docs/courses.md): kinds highway urban suburban rural mountain offroad\n"
      "  fsdsim course [--kind all] [--seeds 1-3] [--km 3] [--mix] [--log]\n"
      "                                                the course driver on generated roads and trails;\n"
      "                                                --mix: each seed its own kind, car and weather\n"
      "  fsdsim course --net <ckpt.bin> [--seeds 1000-1011] [--mix] [--log]\n"
      "                                                the network drives them; takeovers counted\n"
      "  fsdsim course-drive [--kind mountain] [--seed 1] [--km 3] [--net ckpt.bin] [--mix] [--shot out.png]\n"
      "                                                a course in 3D (D: network or course driver)\n"
      "  fsdsim course-test                            the generator's promises and the course driver, checked\n"
      "  fsdsim course-record [--seeds 1-60] [--km 3] [--out data.nosync/courses] [--jobs 6]\n"
      "                                                the course driver drives, both cameras record\n"
      "  fsdsim course-dagger <ckpt.bin> [--seeds 101-160] [--round 1] [--share 0.95] [--jobs 6]\n"
      "                                                the network drives courses, the course driver labels\n"
      "  fsdsim course-judge [runs/course1] [--seeds 1000-1011] [--jobs 12]\n"
      "                                                every checkpoint drives; keeps the fewest takeovers\n"
      "  fsdsim course-cams [--seed 1] [--kind ..] [--car ..] [--weather ..] [--times 20,60] [--out course-cams.png]\n"
      "                                                what the cameras see on a course\n"
      "\n"
      "  common options: --cars 30 --peds 40\n"
      "  --car electric|sedan|hatchback|offroader      drive, eval, record, dagger: the full vehicle model\n"
      "                                                instead of the kinematic car\n"
      "  --weather dry|damp|rain|storm|snow|ice|fog|dusk|night   (join with +, as in rain+night)\n"
      "  --mix                                         drive, eval, record, dagger, judge: each city its own car\n"
      "                                                and weather, drawn from the seed (as courses do)\n"
      "  drive only: --save run.fsdrun   --telemetry out.csv   --mute\n"
      "  seeds: training 1-999, validation 1000-1099, final race 2000+ (keep those untouched)\n"
      "\n"
      "  drive keys: M manual (arrow keys)   1-6 rules version   N network (with --net)   C camera\n"
      "              V network view   H where the network looks (steer, pedal, off)   L lane overlay\n"
      "              W next weather   T telemetry panel   S engine sound\n"
      "              Space pause   - / = sim speed   R new city   Esc quit");
}
}  // namespace

int runPhysicsRun(const char* car, const char* script, float seconds, int level);
int runPhysicsTest(const char* only);
int runPhysicsBench(int threads);

int main(int argc, char** argv) {
  std::string mode = argc > 1 ? argv[1] : "help";
  int rules = std::clamp(std::atoi(opt(argc, argv, "--rules", "6")), 1, 6);
  int cars = std::max(0, std::atoi(opt(argc, argv, "--cars", "30")));
  int peds = std::max(0, std::atoi(opt(argc, argv, "--peds", "40")));
  float minutes = std::max(0.1f, (float)std::atof(opt(argc, argv, "--minutes", "10")));

  // --car puts the dynamic car (docs/physics.md) under whoever drives; --weather sets its road.
  if (const char* car = opt(argc, argv, "--car", nullptr)) {
    if (!carPresetExists(car)) {
      std::printf("no car called %s (hatchback, sedan, electric, offroader)\n", car);
      return 1;
    }
    World::defaultCar = car;
  }
  if (const char* weather = opt(argc, argv, "--weather", nullptr)) {
    if (!weatherByName(weather, World::defaultWeather)) {
      std::printf("no weather called %s: %s\n", weather, weatherNames());
      return 1;
    }
    if (World::defaultCar.empty()) World::defaultCar = "electric";  // weather needs tyres to act on
  }
  World::mixConditions = hasFlag(argc, argv, "--mix");  // in the city: each seed its own car and weather

  if (mode == "selftest") return runSelftest();
  if (mode == "physics-test") return runPhysicsTest(argc > 2 ? argv[2] : "");
  if (mode == "physics-bench") return runPhysicsBench(argc > 2 ? std::atoi(argv[2]) : 0);
  if (mode == "physics-run")
    return runPhysicsRun(opt(argc, argv, "--car", "sedan"), argc > 2 && argv[2][0] != '-' ? argv[2] : "launch",
                         (float)std::atof(opt(argc, argv, "--seconds", "12")), std::atoi(opt(argc, argv, "--fidelity", "1")));

  auto seedRange = [&](const char* def, int& a, int& b) {
    std::string seeds = opt(argc, argv, "--seeds", def);
    a = b = std::atoi(seeds.c_str());
    if (auto dash = seeds.find('-'); dash != std::string::npos) b = std::max(a, std::atoi(seeds.c_str() + dash + 1));
  };
  // The same, refusing the final race's seeds (2000+), which nothing may look at before the race.
  auto validationSeeds = [&](const char* def, int& a, int& b) {
    seedRange(def, a, b);
    if (b < 2000) return true;
    std::puts("Seeds 2000+ are for the final race.");
    return false;
  };

  if (mode == "course-test") return runCourseTest();
  if (mode == "course-drive") {  // a generated course in 3D, the dynamic car on it
#ifdef FSD_HAVE_RAYLIB
    return runCourseView(opt(argc, argv, "--kind", "mountain"), std::atoi(opt(argc, argv, "--seed", "1")),
                         (float)std::atof(opt(argc, argv, "--km", "3")), opt(argc, argv, "--car", ""), World::defaultWeather,
                         opt(argc, argv, "--shot", nullptr), (float)std::atof(opt(argc, argv, "--at", "20")), hasFlag(argc, argv, "--mute"),
                         opt(argc, argv, "--net", nullptr), hasFlag(argc, argv, "--mix"));
#else
    std::puts("The course viewer needs raylib: brew install raylib, then re-run cmake.");
    return 1;
#endif
  }
#ifdef FSD_HAVE_RAYLIB
  if (mode == "course-record") {  // the course driver with the cameras rolling, each seed its own conditions
    int a, b;
    seedRange("1-60", a, b);
    return runCourseRecord(argv[0], a, b, (float)std::atof(opt(argc, argv, "--km", "3")), opt(argc, argv, "--out", "data.nosync/courses"),
                           std::atoi(opt(argc, argv, "--jobs", "6")));
  }
  if (mode == "course-dagger") {
    if (argc < 3 || argv[2][0] == '-') return std::puts("usage: fsdsim course-dagger <ckpt.bin> --seeds 101-160 --round 1 --share 0.95"), 1;
    int a, b;
    seedRange("101-160", a, b);
    return runCourseDagger(argv[0], argv[2], a, b, (float)std::atof(opt(argc, argv, "--km", "3")), opt(argc, argv, "--out", "data.nosync/courses"),
                           std::atoi(opt(argc, argv, "--round", "1")), (float)std::atof(opt(argc, argv, "--share", "0.95")),
                           std::atoi(opt(argc, argv, "--jobs", "6")));
  }
  if (mode == "course-judge") {
    int a, b;
    seedRange("1000-1011", a, b);
    return runCourseJudge(argv[0], argc > 2 && argv[2][0] != '-' ? argv[2] : "runs/course1", a, b, (float)std::atof(opt(argc, argv, "--km", "3")),
                          std::atoi(opt(argc, argv, "--jobs", "12")));
  }
  if (mode == "course-cams")
    return runCourseCams(std::atoi(opt(argc, argv, "--seed", "1")), (float)std::atof(opt(argc, argv, "--km", "3")),
                         opt(argc, argv, "--out", "course-cams.png"), opt(argc, argv, "--kind", ""), opt(argc, argv, "--car", ""),
                         hasFlag(argc, argv, "--weather") ? &World::defaultWeather : nullptr, opt(argc, argv, "--times", ""));
#endif
  if (mode == "course") {  // generated roads and trails, driven by the courses' rules driver
    int a, b;
    seedRange("1-3", a, b);
    const char* carArg = opt(argc, argv, "--car", "");
    if (const char* net = opt(argc, argv, "--net", nullptr)) {
#ifdef FSD_HAVE_RAYLIB
      return runCourseNetEval(net, a, b, (float)std::atof(opt(argc, argv, "--km", "3")), hasFlag(argc, argv, "--mix"),
                              opt(argc, argv, "--kind", "highway"), carArg, World::defaultWeather, hasFlag(argc, argv, "--log"));
#else
      return std::puts("The network sees through the cameras, which need raylib."), 1;
#endif
    }
    return runCourseEval(hasFlag(argc, argv, "--mix") ? "mix" : opt(argc, argv, "--kind", "all"), a, b, (float)std::atof(opt(argc, argv, "--km", "3")), carArg,
                         World::defaultWeather, hasFlag(argc, argv, "--log"));
  }

  if (mode == "eval") {
    int a, b;
    seedRange("1000-1004", a, b);
    if (const char* net = opt(argc, argv, "--net", nullptr)) {
#ifdef FSD_HAVE_RAYLIB
      return runNetEval(net, a, b, minutes, cars, peds, hasFlag(argc, argv, "--log"));
#else
      std::puts("The network sees through the cameras, which need raylib: brew install raylib, then re-run cmake.");
      return 1;
#endif
    }
    return runEval(rules, a, b, minutes, cars, peds);
  }

  if (mode == "traffic-test") return runTrafficTest(std::atoi(opt(argc, argv, "--seed", "1")), minutes, cars, peds);

  if (mode == "telemetry") {  // a recorded run, stepped again without a window, as a CSV
    if (argc < 3 || argv[2][0] == '-') return std::puts("fsdsim telemetry <run.fsdrun> [--out telemetry.csv]"), 1;
    return runTelemetry(argv[2], opt(argc, argv, "--out", "telemetry.csv"));
  }

  if (mode == "drive" || mode == "replay") {
#ifdef FSD_HAVE_RAYLIB
    const char* shot = opt(argc, argv, "--shot", nullptr);
    float at = (float)std::atof(opt(argc, argv, "--at", "25"));
    std::string look = opt(argc, argv, "--look", "off");
    ViewOptions vo;
    vo.save = opt(argc, argv, "--save", nullptr), vo.telemetry = opt(argc, argv, "--telemetry", nullptr);
    vo.mute = hasFlag(argc, argv, "--mute");
    if (mode == "replay") {
      if (argc < 3 || argv[2][0] == '-') return std::puts("fsdsim replay <run.fsdrun> [--telemetry out.csv]"), 1;
      vo.replay = argv[2];
    }
    return runViewer(std::strtoull(opt(argc, argv, "--seed", "1"), nullptr, 10), rules, cars, peds, shot, at,
                     opt(argc, argv, "--net", nullptr), look == "steer" ? 1 : look == "pedal" ? 2 : 0, vo);
#else
    std::puts("This build has no viewer. brew install raylib, then re-run cmake.");
    return 1;
#endif
  }

  auto dataArg = [&] { return std::string(argc > 2 && argv[2][0] != '-' ? argv[2] : "data.nosync"); };
  const int frames = std::clamp(std::atoi(opt(argc, argv, "--frames", "1")), 1, 2);
  if (mode == "netinfo") return runNetInfo(frames);
  if (mode == "gradcheck") return runGradCheck(dataArg(), frames);
  if (mode == "overfit") return runOverfit(dataArg(), std::max(1, std::atoi(opt(argc, argv, "--steps", "400"))));

  if (mode == "datacheck") return runDataCheck(argc > 2 && argv[2][0] != '-' ? argv[2] : "data.nosync");

  if (mode == "record" || mode == "play") {
#ifdef FSD_HAVE_RAYLIB
    if (mode == "play") {
      if (argc < 3 || argv[2][0] == '-') {
        std::puts("usage: fsdsim play <folder or .rec file> [--from 0] [--shot out]");
        return 1;
      }
      return runPlay(argv[2], std::atoi(opt(argc, argv, "--from", "0")), opt(argc, argv, "--shot", nullptr));
    }
    int a, b;
    seedRange("1-20", a, b);
    float recMinutes = (float)std::atof(opt(argc, argv, "--minutes", "5"));
    return runRecord(a, b, std::max(0.1f, recMinutes), opt(argc, argv, "--out", "data.nosync"), cars, peds);
#else
    std::puts("The cameras need raylib: brew install raylib, then re-run cmake.");
    return 1;
#endif
  }

  if (mode == "train")
    return runTrain(dataArg(), opt(argc, argv, "--out", "runs/main"), std::max(1, std::atoi(opt(argc, argv, "--epochs", "12"))),
                    (float)std::atof(opt(argc, argv, "--lr", "1e-3")), std::strtoull(opt(argc, argv, "--seed", "1"), nullptr, 10),
                    std::max(1, std::atoi(opt(argc, argv, "--oversample", "1"))), frames,
                    std::max(1, std::atoi(opt(argc, argv, "--left", "1"))), opt(argc, argv, "--init", nullptr));

  if (mode == "predict") {
    if (argc < 4 || argv[2][0] == '-' || argv[3][0] == '-') {
      std::puts("usage: fsdsim predict <ckpt.bin> <drive.rec> [--out predictions.csv | -]");
      return 1;
    }
    return runPredict(argv[2], argv[3], opt(argc, argv, "--out", "-"));
  }

  if (mode == "judge") {
#ifdef FSD_HAVE_RAYLIB
    int a, b;
    seedRange("1000-1009", a, b);
    return runJudge(argv[0], argc > 2 && argv[2][0] != '-' ? argv[2] : "runs/main", a, b, minutes, cars, peds,
                    std::max(1, std::atoi(opt(argc, argv, "--jobs", "6"))));
#else
    std::puts("Judging means driving, which needs the cameras: brew install raylib, then re-run cmake.");
    return 1;
#endif
  }

  if (mode == "features") {
#ifdef FSD_HAVE_RAYLIB
    if (argc < 3 || argv[2][0] == '-') {
      std::puts("usage: fsdsim features <ckpt.bin> [--rec file.rec] [--frame 600] [--out features.png]");
      return 1;
    }
    return runFeatures(argv[2], opt(argc, argv, "--rec", "data.nosync/drive_1000.rec"),
                       std::atoi(opt(argc, argv, "--frame", "600")), opt(argc, argv, "--out", "features.png"));
#else
    std::puts("Writing the PNG needs raylib: brew install raylib, then re-run cmake.");
    return 1;
#endif
  }

  if (mode == "saliency") {
#ifdef FSD_HAVE_RAYLIB
    if (argc < 3 || argv[2][0] == '-') {
      std::puts("usage: fsdsim saliency <ckpt.bin> [--seeds 1000-1009] [--minutes 10] [--out saliency.png] [--samples 32] [--stats]");
      return 1;
    }
    int a, b;
    if (!validationSeeds("1000-1009", a, b)) return 1;
    return runSaliency(argv[2], a, b, minutes, opt(argc, argv, "--out", "saliency.png"), cars, peds,
                       std::max(1, std::atoi(opt(argc, argv, "--samples", "32"))), hasFlag(argc, argv, "--stats"));
#else
    std::puts("The network sees through the cameras, which need raylib: brew install raylib, then re-run cmake.");
    return 1;
#endif
  }

  if (mode == "stops") {
#ifdef FSD_HAVE_RAYLIB
    int a, b;
    if (!validationSeeds("1000-1009", a, b)) return 1;
    return runStops(argc > 2 && argv[2][0] != '-' ? argv[2] : nullptr, a, b, minutes, cars, peds);
#else
    std::puts("The network sees through the cameras, which need raylib: brew install raylib, then re-run cmake.");
    return 1;
#endif
  }

  if (mode == "lightcheck") {
#ifdef FSD_HAVE_RAYLIB
    int a, b;
    if (!validationSeeds("1000-1009", a, b)) return 1;
    return runLightCheck(a, b, hasFlag(argc, argv, "--minutes") ? minutes : 5, opt(argc, argv, "--out", nullptr), cars,
                         peds);
#else
    std::puts("This renders the cameras, which need raylib: brew install raylib, then re-run cmake.");
    return 1;
#endif
  }

  if (mode == "dagger") {
#ifdef FSD_HAVE_RAYLIB
    if (argc < 3 || argv[2][0] == '-') {
      std::puts("usage: fsdsim dagger <ckpt.bin> [--seeds 21-40] [--minutes 5] [--round 1] [--share 0.7] [--out data.nosync]");
      return 1;
    }
    int a, b;
    seedRange("21-40", a, b);
    return runDagger(argv[2], a, b, hasFlag(argc, argv, "--minutes") ? minutes : 5, opt(argc, argv, "--out", "data.nosync"),
                     std::max(1, std::atoi(opt(argc, argv, "--round", "1"))),
                     std::clamp((float)std::atof(opt(argc, argv, "--share", "0.7")), 0.f, 1.f), cars, peds);
#else
    std::puts("The network sees through the cameras, which need raylib: brew install raylib, then re-run cmake.");
    return 1;
#endif
  }

  usage();
  return mode == "help" || mode == "--help" || mode == "-h" ? 0 : 1;
}
