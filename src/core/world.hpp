#pragma once
#include <vector>
#include "car.hpp"
#include "city.hpp"
#include "dyncar.hpp"
#include "route.hpp"

constexpr int EGO = 100000;           // agent id of your car
constexpr float SPEED_LIMIT = 13.4f;  // 30 mph

// What a driver remembers about the junction ahead: the yellow-light decision is made once.
struct JunctionMemory {
  int lane = -1;
  bool yellowSeen = false, yellowGo = false;
  bool sneak = false;  // waiting at the line to turn left when the light went yellow
};

// Step 3: traffic that follows its lane exactly and sets speed with IDM.
struct Npc {
  bool live = false;
  Route route;
  double s = 0, prevFront = 0;  // middle of the car, along its route
  float v = 0, v0 = 12, stillFor = 0;
  uint32_t color = 0;
  JunctionMemory mem;
};

struct Ped {
  Vec2 pos, vel;
  int at = 0, target = -1, edge = -1, cameFrom = -1;
  float speed = 1.3f;
  bool walking = false, jay = false;
  uint32_t color = 0;
};

// What every vehicle can see of every other one.
struct AgentView {
  int id = -1, lane = -1, prevLane = -1, nextConn = -1;
  float s = 0, v = 0, yaw = 0;  // s: middle of the car along its lane
  Vec2 p;
};

enum Kind { COLLISION = 0, LANE_DEPARTURE = 1, RED_LIGHT = 2, STUCK = 3, HESITATED = 4 };
constexpr int KINDS = 5;
inline const char* kindName(int k) {
  static const char* n[] = {"collision", "lane departure", "red light", "stuck", "hesitated"};
  return n[k];
}

// Step 11's road rule for the network: don't hold up the road. Slower than 2 m/s while the
// rules driver, looking at the same moment, would pull away (pedal +1.2 m/s2 or more) for 4 s
// straight. It catches stopping short of the line, sitting at a green, creeping off, and
// braking for nothing. Rules drivers aren't judged by it: rules v6 is the yardstick.
constexpr float HESITATE_V = 2.f, HESITATE_ACCEL = 1.2f, HESITATE_FOR = 4.f;

struct Intervention {
  int kind;
  double t;
  const char* what = "";  // collisions: "car ahead", "car behind", "car beside", "pedestrian"
};

// Step 6: one scoreboard for every driver. After an intervention the "human" (the full
// rules, v6) drives for 15 s from wherever the car is. Never respawn in place: the
// video's scoreboard did, and one stuck car counted about 100 times.
struct Tracker {
  std::vector<Intervention> log;
  int counts[KINDS] = {};
  double expertUntil = -1;
  float stillFor = 0, slowFor = 0;
  bool expertDriving(double t) const { return t < expertUntil; }
  int total() const {
    int n = 0;
    for (int c : counts) n += c;
    return n;
  }
  // expertAccel: what rules v6 would ask the pedal for now; -1e9 when nobody is judged on it.
  int update(double t, float dt, float v, bool collided, bool departed, bool ranRed, float expertAccel);
};

struct Ego {
  Car car;
  Route route;
  double s = 0, prevFront = 0, odo = 0;  // s: rear axle along the route
  float lat = 0, junctionStill = 0;      // lat: middle of the car vs lane centre (left +)
  int rules = 6;                         // 1..6, the video's versions
  bool manual = false, humanDriving = false;
  bool external = false;  // step 9: someone outside the world (the network) drives via externalCmd
  Cmd cmd, manualCmd, externalCmd;
  float steerBias = 0;  // step 7's shove: added to the steering actually executed, never to cmd
  JunctionMemory mem;
  // Step 11: while the network drives, what rules v6 would do at this moment (DAgger's label,
  // and the yardstick for HESITATED). The rules keep their own junction memory for it.
  Cmd expert;
  bool useExpert = false;  // DAgger: this step the rules' answer is executed instead of externalCmd
  JunctionMemory oracleMem;
  float oracleStill = 0;
  // The dynamic car, when the world was asked for one (World::carPreset). `car` then mirrors
  // its pose after every step, so routes, collisions, cameras and drivers work as before.
  DynCarBox dyn;
};

// How carefully the rules driver and the traffic drive. The defaults are for a dry road and
// are what the city always used; World::setWeather lowers them as the road loses grip.
struct Caution {
  float a = 1.5f;       // m/s2 pulling away (IDM a)
  float b = 2.0f;       // m/s2 comfortable braking (IDM b)
  float bCorner = 2.0f; // m/s2 of braking assumed when slowing for a bend ahead
  float aLat = 2.5f;    // m/s2 sideways in a bend
  float yellow = 3.5f;  // m/s2: a yellow light is run only if stopping would take more than this
  float hard = 9.f;     // m/s2 the hardest stop the traffic can make
  float vScale = 1.f;   // share of the speed limit driven
  float gapT = 5.f;     // s of gap in oncoming traffic an unprotected left waits for
};

// What lies ahead of your car on its route, for checking where it stops.
struct AheadView {
  float line = -1;       // front bumper to the next signalised stop line within 60 m, else -1
  Light light = Light::Green;
  float lead = 1e9f;     // front bumper to the car ahead's rear (1e9 if none)
  float leadSpeed = 0;
  float ped = 1e9f;      // distance to a pedestrian who will be in the car's path (1e9 if none)
};

bool obbOverlap(Vec2 ca, float ya, Vec2 cb, float yb, float hl, float hw);

// A city's own car and weather for training in every condition: sedan, hatchback, electric or
// offroader with equal odds, and the weather mix of drawWeather (dyncar.hpp).
void cityConditionsOf(int seed, std::string& car, Weather& weather);

struct World {
  static constexpr float DT = 0.05f;  // one decision every 50 ms
  // --car and --weather on the command line: what every World made afterwards starts with.
  static std::string defaultCar;
  static Weather defaultWeather;
  // --mix: each city its own car and weather (cityConditionsOf), set by init() from the seed.
  static bool mixConditions;
  std::string carPreset = defaultCar;  // "" is the kinematic car; else a preset from src/dyn/presets.cpp
  Weather weather = defaultWeather;
  Caution caution;
  void setWeather(const Weather& w);   // also re-tunes `caution`; the kinematic car ignores weather
  City city;
  Rng rng{1};
  uint64_t seed = 1;
  double t = 0;
  std::vector<Npc> npcs;
  std::vector<Ped> peds;
  std::vector<int> reservation;  // per lane: who holds that connector, -1 if free
  std::vector<AgentView> views;
  bool hasEgo = true;
  Ego ego;
  Tracker tracker;
  int npcRedRuns = 0, npcRespawns = 0;

  void init(uint64_t seed, int nNpc, int nPed, bool withEgo, int rules, bool metro=false);
  void refreshViews() { buildViews(); }
  double destination = -1;
  int tows = 0, impacts = 0, exits = 0, redRuns = 0;
  bool outside = false, parking = false;
  int faultCar = -1;
  double brakeUntil = 0;
  int mistakes = 0;
  void step();
  Sample npcPose(int i) const { return npcs[i].route.at(npcs[i].s); }
  Cmd rulesCmd(int level);  // step 5: your car's rules driver, versions 1..6
  // Step 11: what rules v6 would do right now, touching nothing: no junction claims, no
  // memory but its own. The world runs on exactly as if it had never been asked.
  Cmd expertCmd();
  AheadView ahead() const;
  int nextTurn() const;     // LEFT / STRAIGHT / RIGHT at the next junction on your route

 private:
  void buildViews();
  AgentView viewOf(int id, const Route& R, double sCentre, float v) const;
  void cleanReservations();
  void updatePed(Ped& p);
  void updateNpc(int i);
  void updateEgo();
  void respawnNpc(int i);
  void respawnPed(Ped& p);
  void spawnEgo();
  void tow();
  bool clearAround(Vec2 p, float r, int except) const;
  bool findLeader(int who, const Route& R, double sCentre, double sFront, float& gap, float& vLead,
                  int& kLead) const;
  float pedGap(const Route& R, double sFront, Vec2 me) const;
  float cornerSpeed(const Route& R, double s, float vMax) const;
  bool mayEnter(int who, int in, int conn, float d, float v, JunctionMemory& m, int level,
                bool breakDeadlock, bool* lightStop);
  bool occupied(int conn, int who) const;
  bool oncomingWithin(int conn, int who, float T) const;
  bool exitHasSpace(int lane, int who) const;
  bool nobodyMovingAt(int node) const;
  bool pedPassed(int conn, int edge, const Ped& p) const;
  bool redCrossed(const Route& R, double prevFront, double front) const;
  std::vector<int> resScratch;
};

// "  sedan, rain" after a table row when --mix chose them; nothing otherwise.
inline std::string conditionsNote(const World& w) {
  return World::mixConditions ? "  " + w.carPreset + ", " + w.weather.name : std::string();
}
