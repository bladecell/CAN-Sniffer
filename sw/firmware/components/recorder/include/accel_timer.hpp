// 0-100 km/h timing state machine (P3-R7.1). Pure: no ESP-IDF, no clock, no allocation. Host-tested (test_accel_timer.cpp).
// The caller feeds every speed sample (feed) and calls tick() a few times a second for the cases where no sample arrives
// (stale speed, bus lost, 30 s limit). Times are the caller's ms clock; every comparison is wrap-safe.
// Not thread-safe: the caller serialises feed/tick/arm/disarm. Once a run has ended, feed() and tick() only track the
// last speed, so the samples can be read without a lock until the next arm().
#pragma once
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>

namespace accel_timer
{
constexpr float    kTargetKmh  = 100.0f;
constexpr float    kMaxKmh     = 400.0f;    // above this a reading is not a speed
constexpr uint32_t kStaleMs    = 5000;      // no sample for longer than this ends the run
constexpr uint32_t kTimeoutMs  = 30000;     // from the first moving sample
constexpr size_t   kMaxSamples = 512;       // kept for the CSV; the result does not depend on them
constexpr uint32_t kMaxPerfIndex = 999999;

enum class State : uint8_t
{
  Idle,
  Armed,
  Running,
  Done,
  Aborted,
};

enum class Reason : uint8_t
{
  None,
  Disarmed,
  BadData,    // NaN, infinite, negative, impossible, or first moving sample already at 100 or more
  Stale,      // no sample for more than kStaleMs
  BusLost,
  SpeedZero,  // back to 0 after the start
  Timeout,    // 100 km/h not reached within kTimeoutMs of the start
};

enum class ArmResult : uint8_t
{
  Ok,
  Busy,     // already armed or running
  NoSpeed,  // no fresh valid speed reading
  Moving,   // the last speed is not 0
};

constexpr const char* stateName(State s)
{
  return s == State::Armed ? "armed" : s == State::Running ? "running" : s == State::Done ? "done" : s == State::Aborted ? "aborted" : "idle";
}

constexpr const char* reasonName(Reason r)
{
  switch (r)
  {
    case Reason::Disarmed: return "disarmed";
    case Reason::BadData: return "bad_data";
    case Reason::Stale: return "stale";
    case Reason::BusLost: return "bus_lost";
    case Reason::SpeedZero: return "speed_zero";
    case Reason::Timeout: return "timeout";
    case Reason::None: break;
  }
  return "";
}

// perf_NNNNNN.csv or .json
inline bool formatPerfName(char* out, size_t cap, uint32_t index, bool sidecar)
{
  if (out == nullptr || index > kMaxPerfIndex) { return false; }
  const int n = snprintf(out, cap, "perf_%06lu.%s", static_cast<unsigned long>(index), sidecar ? "json" : "csv");
  return n > 0 && static_cast<size_t>(n) < cap;
}

inline bool parsePerfIndex(const char* name, uint32_t& index)
{
  if (name == nullptr || std::strncmp(name, "perf_", 5) != 0) { return false; }
  uint32_t v = 0;
  for (size_t i = 5; i < 11; ++i)
  {
    if (name[i] < '0' || name[i] > '9') { return false; }
    v = v * 10 + static_cast<uint32_t>(name[i] - '0');
  }
  if (std::strcmp(name + 11, ".csv") != 0 && std::strcmp(name + 11, ".json") != 0) { return false; }
  index = v;
  return true;
}

// Reads "result_ms":<digits> from a perf sidecar (compact JSON written by saveAccel). false for null, a missing key, a
// non-integer or a value over 32 bits. Never reads past `len`.
inline bool parsePerfResult(const char* text, size_t len, uint32_t& ms)
{
  static constexpr char kKey[] = "\"result_ms\":";
  constexpr size_t      kKeyLen = sizeof(kKey) - 1;
  if (text == nullptr) { return false; }
  for (size_t i = 0; i + kKeyLen <= len; ++i)
  {
    if (std::memcmp(text + i, kKey, kKeyLen) != 0) { continue; }
    uint64_t v = 0;
    size_t   j = i + kKeyLen;
    const size_t start = j;
    for (; j < len && text[j] >= '0' && text[j] <= '9' && j - start < 10; ++j) { v = v * 10 + static_cast<uint64_t>(text[j] - '0'); }
    if (j == start || v > 0xFFFFFFFFull) { return false; }
    if (j < len && text[j] != ',' && text[j] != '}') { return false; }  // 1.5, 12x, 99999999999
    ms = static_cast<uint32_t>(v);
    return true;
  }
  return false;
}

class AccelTimer
{
public:
  struct Sample
  {
    uint32_t tMs;  // since the first moving sample
    float    kmh;
  };

  // Idle, Done and Aborted -> Armed, only when the last speed reading is a valid 0 no older than kStaleMs.
  ArmResult arm(uint32_t nowMs)
  {
    if (state_ == State::Armed || state_ == State::Running) { return ArmResult::Busy; }
    if (!haveSpeed_ || older(nowMs, lastT_, kStaleMs)) { return ArmResult::NoSpeed; }
    if (lastKmh_ != 0.0f) { return ArmResult::Moving; }
    state_      = State::Armed;
    reason_     = Reason::None;
    started_    = false;
    pending_    = false;
    n_          = 0;
    dropped_    = 0;
    resultMs_   = 0;
    return ArmResult::Ok;
  }

  // Armed: nothing is saved. Running: the run is aborted and saved. Otherwise nothing happens.
  void disarm()
  {
    if (state_ == State::Armed || state_ == State::Running) { abort(Reason::Disarmed); }
  }

  void feed(uint32_t tMs, float kmh, bool valid)
  {
    if (haveT_ && static_cast<int32_t>(tMs - lastT_) <= 0) { return; }  // duplicate or older: not evidence
    const uint32_t prevT    = lastT_;
    const bool     hadT     = haveT_;
    lastT_                  = tMs;
    haveT_                  = true;
    const bool good         = valid && std::isfinite(kmh) && kmh >= 0.0f && kmh <= kMaxKmh;
    haveSpeed_              = good;
    lastKmh_                = good ? kmh : 0.0f;
    if (state_ != State::Armed && state_ != State::Running) { return; }

    if (state_ == State::Running && static_cast<uint32_t>(tMs - t0_) > kTimeoutMs) { abort(Reason::Timeout); return; }
    if (hadT && static_cast<uint32_t>(tMs - prevT) > kStaleMs) { abort(Reason::Stale); return; }
    if (!good) { abort(Reason::BadData); return; }

    if (state_ == State::Armed)
    {
      if (kmh == 0.0f) { return; }
      if (kmh >= kTargetKmh) { abort(Reason::BadData); return; }  // no start to time from
      state_   = State::Running;
      started_ = true;
      t0_      = tMs;
      add(0, kmh);
      prevRel_ = 0;
      prevKmh_ = kmh;
      return;
    }

    const uint32_t rel = tMs - t0_;
    add(rel, kmh);
    if (kmh == 0.0f) { abort(Reason::SpeedZero); return; }
    if (kmh >= kTargetKmh)
    {
      const double frac = (static_cast<double>(kTargetKmh) - prevKmh_) / (static_cast<double>(kmh) - prevKmh_);
      const double at   = prevRel_ + frac * static_cast<double>(rel - prevRel_);
      resultMs_         = static_cast<uint32_t>(std::lround(at));
      state_            = State::Done;
      pending_          = true;
      return;
    }
    prevRel_ = rel;
    prevKmh_ = kmh;
  }

  // For the checks that need no sample. `busUp`: the CAN bus is connected.
  void tick(uint32_t nowMs, bool busUp)
  {
    if (state_ != State::Armed && state_ != State::Running) { return; }
    if (!busUp) { abort(Reason::BusLost); return; }
    if (state_ == State::Running && older(nowMs, t0_, kTimeoutMs)) { abort(Reason::Timeout); return; }
    if (!haveT_ || older(nowMs, lastT_, kStaleMs)) { abort(Reason::Stale); }
  }

  // True once for a run that must be saved: Done, or aborted after the start.
  bool consumeFinished()
  {
    const bool p = pending_;
    pending_     = false;
    return p;
  }

  State    state() const { return state_; }
  Reason   reason() const { return reason_; }
  bool     started() const { return started_; }
  uint32_t resultMs() const { return state_ == State::Done ? resultMs_ : 0; }
  uint32_t elapsedMs(uint32_t nowMs) const
  {
    return state_ == State::Running && static_cast<int32_t>(nowMs - t0_) > 0 ? nowMs - t0_ : 0;
  }
  bool     speedKnown() const { return haveSpeed_; }
  float    lastKmh() const { return lastKmh_; }
  size_t   sampleCount() const { return n_; }
  uint32_t droppedSamples() const { return dropped_; }
  Sample   sample(size_t i) const { return i < n_ ? samples_[i] : Sample{0, 0.0f}; }

private:
  // `now` is more than `limitMs` after `since`; a clock that is slightly behind `since` is not older.
  static bool older(uint32_t now, uint32_t since, uint32_t limitMs)
  {
    const int32_t d = static_cast<int32_t>(now - since);
    return d > 0 && static_cast<uint32_t>(d) > limitMs;
  }

  void add(uint32_t rel, float kmh)
  {
    if (n_ < kMaxSamples) { samples_[n_++] = {rel, kmh}; }
    else { ++dropped_; }
  }

  void abort(Reason r)
  {
    state_   = State::Aborted;
    reason_  = r;
    pending_ = started_;
  }

  State    state_     = State::Idle;
  Reason   reason_    = Reason::None;
  bool     started_   = false;
  bool     pending_   = false;
  bool     haveT_     = false;
  bool     haveSpeed_ = false;  // the last sample was a valid speed
  uint32_t lastT_     = 0;
  float    lastKmh_   = 0.0f;
  uint32_t t0_        = 0;
  uint32_t prevRel_   = 0;
  float    prevKmh_   = 0.0f;
  uint32_t resultMs_  = 0;
  uint32_t dropped_   = 0;
  size_t   n_         = 0;
  Sample   samples_[kMaxSamples]{};
};
}  // namespace accel_timer
