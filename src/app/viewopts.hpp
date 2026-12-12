#pragma once
// Extras for the drive window.
struct ViewOptions {
  const char* save = nullptr;       // --save run.fsdrun: record the run's inputs
  const char* replay = nullptr;     // replay a recorded run instead of driving
  const char* telemetry = nullptr;  // --telemetry out.csv: one row per step from the dynamic car
  bool mute = false;                // --mute: no engine sound
};
