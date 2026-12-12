#pragma once
// Driving a generated course (course.hpp) with the dynamic car: an expert driver for open
// roads and trails, traffic that follows its lanes and merges, and a scoreboard.
//
// The expert is the courses' rules driver. It reads the road ahead (curvature, banking,
// grade, surface, water, limits) and the grip the weather leaves, and plans a speed it can
// stop or turn within; it steers with Stanley's law on its lane. It knows the course
// exactly, as the city's rules driver knows the city.
#include <memory>
#include <string>
#include <vector>
#include "car.hpp"
#include "course.hpp"
#include "dyncar.hpp"

struct CourseCar {
  bool live = false;
  int dir = 1;           // +1 with you, -1 oncoming
  int lane = 0;          // with you on a highway: 0 inside, 1 outside, 2 an on-ramp's lane
  float s = 0, v = 0, v0 = 20;
  float lat = 0, latFrom = 0, latTo = 0, moveT = 1;  // lateral position and a lane change in progress (0..1)
  uint32_t color = 0x888888;
};

enum CourseEventKind { CE_COLLISION = 0, CE_LANE, CE_OFF_ROAD, CE_ROLLOVER, CE_STUCK, CE_HESITATED, CE_KINDS };
inline const char* courseEventName(int k) {
  static const char* n[] = {"collision", "lane departure", "off road", "rollover", "stuck", "hesitated"};
  return n[k];
}

struct CourseEvent {
  int kind;
  double t;
  float s;
  std::string what;
  bool byNet = false;  // the network was driving (a takeover), not the course driver
};

struct CoursePlan {  // what the expert worked out at this moment, for the display and its own checks
  float vAllow = 0, mu = 1;
  float lookS = 0;  // where along the road the binding limit is
  const char* why = "";
  bool tooSteep = false;  // the binding limit is a descent steeper than the grip can hold the car on
  bool leader = false;
};

// Domain randomization: the course, car and weather a seed gets, for recording, DAgger and the
// network's validation. Kinds in turn (seed % 6); the offroader on trails, any car on roads;
// weather drawn from the presets (dry 30%, rain 12, storm 5, snow 13, ice 5, fog 10, dusk 8,
// night 10, rain at night 7), fog thickness varied 0.7-1.3x, and a wind of 0-10 m/s from
// anywhere (crosswinds).
struct CourseConditions {
  CourseKind kind;
  std::string car;
  Weather weather;
};
CourseConditions conditionsOf(int seed);

struct CourseWorld {
  static constexpr float DT = 0.05f;
  std::shared_ptr<Course> course;
  std::shared_ptr<const dyn::Terrain> ground;
  Weather weather;
  std::string carPreset;
  Car car;
  DynCarBox dyn;
  float s = 0, lat = 0;  // your car's middle along the course, and its offset (left +)
  double t = 0, odo = 0;
  bool manual = false, external = false, finished = false;
  bool abandoned = false;  // three of the course driver's events within 40 m: the car can't get through (the run ends)
  std::string refused;  // why the driver stopped and went no further (too steep for the grip): not a failure
  float refuseFor = 0;  // s stopped short of a slope it can't hold the car on; after 3 s it gives up
  Cmd cmd, manualCmd, externalCmd;
  // For recording and DAgger. `expert` is what the course driver wanted this step (the label);
  // with `external` the network drives, except on steps with `useExpert` and for TAKEOVER
  // seconds after each of its events (a "takeover"), when the course driver does.
  Cmd expert;
  float steerBias = 0;      // rad added to whatever drives: the recorder's shove
  bool useExpert = false;
  double expertUntil = -1;
  int takeovers = 0;        // events while the network drove
  float slowFor = 0;
  static constexpr float TAKEOVER = 15;
  CoursePlan plan;
  std::vector<CourseCar> traffic;
  std::vector<CourseEvent> log;
  int counts[CE_KINDS] = {};
  float stillFor = 0, stillFrom = 0, laneOutFor = 0, coolDown = 0;
  bool inLane = true;
  float maxLatAccel = 0;
  std::vector<float> rampsFed;  // on-ramps whose traffic has been sent down already
  float laneShift=0; // active lateral trajectory for an explicit passing exercise
  int tows=0, faultCar=-1;
  double brakeUntil=0;
  float trafficBrake = 2;       // m/s2 the traffic (and you) can comfortably brake at in this weather
  Rng rng{1};

  // A fresh episode. car "" picks the sedan on roads and the offroader off them.
  void init(const CourseSpec& spec, const std::string& car, const Weather& w);
  void setWeather(const Weather& w);
  void step();
  bool netDriving() const { return external && !manual && t >= expertUntil; }
  Cmd expertCmd();  // the courses' rules driver, as of now (also fills `plan`)
  Weather weatherHere() const;  // tunnels keep the rain, wind and snow out
  int total() const;
  // Drawing helpers: a car on the course, as (x, y, z, heading).
  void poseOf(const CourseCar& c, float out[4]) const;

 private:
  void moveTraffic();
  void spawnTraffic(int n);
  void respawn(CourseCar& c, bool ahead);
  float laneCentre(const CoursePoint& p, int dir, int lane) const;
  bool gapFor(const CourseCar& c, int lane) const;
  void event(int kind, const std::string& what);
  void recover();
};
