#pragma once
// Step 7's dataset: one file per drive, a plain array of Records, written at 10 Hz.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>
#include <utility>
#include <vector>

#pragma pack(push, 1)
struct Record {
  uint8_t img[64 * 64 * 3];  // wide camera (rows 0-31) over narrow (rows 32-63), top row first, RGB
  float speed;               // m/s
  uint8_t turn;              // next junction: 0 left, 1 straight, 2 right
  float steer, pedal;        // what the rules wanted (the labels): rad (left +), m/s^2
  uint16_t drive;            // the seed it was recorded on: split on this, never on frame index
  int8_t shove;              // wheel being pushed off course: +1 left, -1 right, 0 not
};
#pragma pack(pop)
static_assert(sizeof(Record) == 12304, "the guide's 12,288 pixel bytes plus 16 bytes of labels");

constexpr float RECORD_HZ = 10;
// Shoves: every 3-6 s, about 1 s long. The guide starts at 0.02-0.06 rad, but the rules steer
// back during the shove; 0.05-0.12 rad reaches its 0.3-1 m off centre (median 0.4 m).
constexpr float SHOVE_MIN = 0.05f, SHOVE_MAX = 0.12f, SHOVE_LEN = 1.f;
constexpr float SHOVE_GAP_MIN = 3.f, SHOVE_GAP_MAX = 6.f;

std::string drivePath(const std::string& dir, int seed);       // dir/drive_0042.rec
std::vector<std::string> listDrives(const std::string& path);  // a .rec file, or every one in a folder
bool loadDrive(const std::string& path, std::vector<Record>& out);
// Many drives' records, read straight from their files (mmap) rather than copied into memory.
// The kernel keeps what fits and drops the rest without writing it anywhere, so a training set
// bigger than free memory costs some disk reads instead of swapping. Same order as loading.
struct RecordSet {
  std::vector<const Record*> at;
  std::vector<std::pair<void*, size_t>> maps;
  RecordSet() = default;
  RecordSet(const RecordSet&) = delete;
  RecordSet& operator=(const RecordSet&) = delete;
  ~RecordSet();
  bool add(const std::string& path);  // one drive's file, appended
  size_t size() const { return at.size(); }
  bool empty() const { return at.empty(); }
  const Record& operator[](size_t i) const { return *at[i]; }
};
int runDataCheck(const std::string& path);  // `fsdsim datacheck`: what's in the dataset
// n frames picked at random (seeded) from the drives recorded on seeds lo..hi, loading only
// the drives it needs. False if there aren't n frames.
bool sampleFrames(const std::string& path, int n, int lo, int hi, uint64_t seed, std::vector<Record>& out);
// Which frames are a left turn, found from the labels alone (a record doesn't say where the car
// is): the rules steer left hard (over 0.1 rad for 1 s or more, peaking over 0.25) starting with
// "left" as the next junction, plus the approach: the last 20 m or 3 s before it, whichever is
// shorter (a whole red-light wait would be a third of the data). Drives must be loaded whole and
// in order. 1 = a left-turn frame.
template <class Recs>  // a std::vector<Record> or a RecordSet
std::vector<uint8_t> leftTurnFrames(const Recs& recs);
constexpr float LEFT_STEER = 0.1f, LEFT_PEAK = 0.25f, LEFT_MIN_S = 1.f, LEFT_APPROACH_M = 20.f, LEFT_APPROACH_S = 3.f;
// For a two-frame network: the image `gap` records before recs[i] in the same drive, or null
// near the start of one (drives are loaded whole and in order, one after another).
template <class Recs>
inline const uint8_t* pastImage(const Recs& recs, size_t i, int gap) {
  return i >= size_t(gap) && recs[i - gap].drive == recs[i].drive ? recs[i - gap].img : nullptr;
}

template <class Recs>
std::vector<uint8_t> leftTurnFrames(const Recs& recs) {
  std::vector<uint8_t> left(recs.size(), 0);
  const size_t minLen = size_t(std::lround(LEFT_MIN_S * RECORD_HZ));
  for (size_t a = 0; a < recs.size();) {
    if (recs[a].steer <= LEFT_STEER) {
      ++a;
      continue;
    }
    size_t b = a;
    float peak = 0;
    while (b < recs.size() && recs[b].drive == recs[a].drive && recs[b].steer > LEFT_STEER) peak = std::max(peak, recs[b++].steer);
    if (recs[a].turn == 0 && b - a >= minLen && peak > LEFT_PEAK) {
      std::fill(left.begin() + a, left.begin() + b, 1);
      const size_t maxBack = size_t(std::lround(LEFT_APPROACH_S * RECORD_HZ));
      float back = 0;  // the approach, in metres driven and in records
      for (size_t i = a; i-- > 0 && a - i <= maxBack && recs[i].drive == recs[a].drive && recs[i].turn == 0;) {
        back += recs[i].speed / RECORD_HZ;
        if (back > LEFT_APPROACH_M) break;
        left[i] = 1;
      }
    }
    a = b;
  }
  return left;
}
