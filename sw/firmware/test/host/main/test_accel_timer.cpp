// AccelTimer: pure 0-100 km/h state machine (P3-R7.1). No clock, no IDF.
#include <cmath>
#include <cstring>
#include <initializer_list>
#include <limits>

#include "accel_timer.hpp"
#include "unity.h"

using namespace accel_timer;

namespace
{
constexpr float kNan = std::numeric_limits<float>::quiet_NaN();
constexpr float kInf = std::numeric_limits<float>::infinity();

// An armed timer whose last zero sample was at t=1000.
AccelTimer armed()
{
  AccelTimer t;
  t.feed(1000, 0, true);
  TEST_ASSERT_EQUAL(ArmResult::Ok, t.arm(1000));
  return t;
}
}  // namespace

static void test_arm_needs_a_fresh_zero_speed(void)
{
  AccelTimer t;
  TEST_ASSERT_EQUAL(ArmResult::NoSpeed, t.arm(0));  // nothing fed yet
  t.feed(1000, 30, true);
  TEST_ASSERT_EQUAL(ArmResult::Moving, t.arm(1000));
  t.feed(2000, 0, true);
  TEST_ASSERT_EQUAL(ArmResult::NoSpeed, t.arm(2000 + kStaleMs + 1));  // zero but stale
  TEST_ASSERT_EQUAL(ArmResult::Ok, t.arm(2000 + kStaleMs));
  TEST_ASSERT_EQUAL(State::Armed, t.state());
  TEST_ASSERT_EQUAL(ArmResult::Busy, t.arm(2000));  // already armed
}

static void test_arm_refused_after_invalid_speed(void)
{
  AccelTimer t;
  t.feed(1000, 0, true);
  t.feed(1100, kNan, true);
  TEST_ASSERT_EQUAL(ArmResult::NoSpeed, t.arm(1100));
  t.feed(1200, 0, false);
  TEST_ASSERT_EQUAL(ArmResult::NoSpeed, t.arm(1200));
  t.feed(1300, 0, true);
  TEST_ASSERT_EQUAL(ArmResult::Ok, t.arm(1300));
}

static void test_t0_is_first_nonzero_sample_and_result_interpolates(void)
{
  AccelTimer t = armed();
  t.feed(1500, 0, true);
  TEST_ASSERT_EQUAL(State::Armed, t.state());
  t.feed(2000, 5, true);  // t0
  TEST_ASSERT_EQUAL(State::Running, t.state());
  t.feed(3000, 60, true);
  t.feed(4000, 120, true);  // crossing 100 at 60 + 40/60 of the interval
  TEST_ASSERT_EQUAL(State::Done, t.state());
  TEST_ASSERT_EQUAL_UINT32(1667, t.resultMs());  // 1000 ms to 60 km/h, then 2/3 of the next second
  TEST_ASSERT_TRUE(t.consumeFinished());
  TEST_ASSERT_FALSE(t.consumeFinished());
  TEST_ASSERT_EQUAL_UINT32(3, t.sampleCount());
  TEST_ASSERT_EQUAL_UINT32(0, t.sample(0).tMs);
  TEST_ASSERT_EQUAL_FLOAT(5, t.sample(0).kmh);
  TEST_ASSERT_EQUAL_UINT32(2000, t.sample(2).tMs);
}

static void test_speed_exactly_100_ends_at_that_sample(void)
{
  AccelTimer t = armed();
  t.feed(2000, 10, true);
  t.feed(3000, 100, true);
  TEST_ASSERT_EQUAL(State::Done, t.state());
  TEST_ASSERT_EQUAL_UINT32(1000, t.resultMs());
}

static void test_jump_over_100_interpolates_between_straddling_samples(void)
{
  AccelTimer t = armed();
  t.feed(2000, 50, true);
  t.feed(2500, 150, true);  // 100 is half way
  TEST_ASSERT_EQUAL(State::Done, t.state());
  TEST_ASSERT_EQUAL_UINT32(250, t.resultMs());
}

static void test_first_sample_at_or_above_100_is_bad_data(void)
{
  AccelTimer t = armed();
  t.feed(2000, 120, true);
  TEST_ASSERT_EQUAL(State::Aborted, t.state());
  TEST_ASSERT_EQUAL(Reason::BadData, t.reason());
  TEST_ASSERT_FALSE(t.started());
  TEST_ASSERT_FALSE(t.consumeFinished());
}

static void test_samples_after_done_are_ignored(void)
{
  AccelTimer t = armed();
  t.feed(2000, 10, true);
  t.feed(3000, 110, true);
  const uint32_t r = t.resultMs();
  t.feed(4000, 0, true);
  t.feed(5000, 200, true);
  t.tick(99999, false);
  TEST_ASSERT_EQUAL(State::Done, t.state());
  TEST_ASSERT_EQUAL_UINT32(r, t.resultMs());
  TEST_ASSERT_EQUAL_UINT32(2, t.sampleCount());
}

static void test_disarm_before_start_saves_nothing(void)
{
  AccelTimer t = armed();
  t.disarm();
  TEST_ASSERT_EQUAL(State::Aborted, t.state());
  TEST_ASSERT_EQUAL(Reason::Disarmed, t.reason());
  TEST_ASSERT_FALSE(t.started());
  TEST_ASSERT_FALSE(t.consumeFinished());
}

static void test_disarm_after_start_is_saved(void)
{
  AccelTimer t = armed();
  t.feed(2000, 10, true);
  t.disarm();
  TEST_ASSERT_EQUAL(State::Aborted, t.state());
  TEST_ASSERT_EQUAL(Reason::Disarmed, t.reason());
  TEST_ASSERT_TRUE(t.started());
  TEST_ASSERT_TRUE(t.consumeFinished());
}

static void test_disarm_when_not_active_is_a_no_op(void)
{
  AccelTimer t;
  t.disarm();
  TEST_ASSERT_EQUAL(State::Idle, t.state());
  t = armed();
  t.feed(2000, 10, true);
  t.feed(3000, 120, true);
  t.disarm();
  TEST_ASSERT_EQUAL(State::Done, t.state());
}

static void test_bad_speed_aborts(void)
{
  const float bad[] = {kNan, kInf, -kInf, -1.0f, 401.0f};
  for (const float v : bad)
  {
    AccelTimer a = armed();
    a.feed(1500, v, true);
    TEST_ASSERT_EQUAL(State::Aborted, a.state());
    TEST_ASSERT_EQUAL(Reason::BadData, a.reason());
    TEST_ASSERT_FALSE(a.started());

    AccelTimer r = armed();
    r.feed(2000, 20, true);
    r.feed(2500, v, true);
    TEST_ASSERT_EQUAL(State::Aborted, r.state());
    TEST_ASSERT_EQUAL(Reason::BadData, r.reason());
    TEST_ASSERT_TRUE(r.consumeFinished());
  }
  AccelTimer f = armed();
  f.feed(1500, 0, false);  // flagged invalid
  TEST_ASSERT_EQUAL(Reason::BadData, f.reason());
}

static void test_stale_speed_aborts_on_tick(void)
{
  AccelTimer a = armed();
  a.tick(1000 + kStaleMs, true);
  TEST_ASSERT_EQUAL(State::Armed, a.state());
  a.tick(1000 + kStaleMs + 1, true);
  TEST_ASSERT_EQUAL(State::Aborted, a.state());
  TEST_ASSERT_EQUAL(Reason::Stale, a.reason());
  TEST_ASSERT_FALSE(a.consumeFinished());

  AccelTimer r = armed();
  r.feed(2000, 20, true);
  r.tick(2000 + kStaleMs + 1, true);
  TEST_ASSERT_EQUAL(Reason::Stale, r.reason());
  TEST_ASSERT_TRUE(r.consumeFinished());
}

static void test_a_late_sample_after_a_gap_over_5s_aborts(void)
{
  AccelTimer t = armed();
  t.feed(2000, 20, true);
  t.feed(2000 + kStaleMs + 1, 40, true);
  TEST_ASSERT_EQUAL(State::Aborted, t.state());
  TEST_ASSERT_EQUAL(Reason::Stale, t.reason());
}

static void test_tick_clock_slightly_behind_the_sample_is_not_stale(void)
{
  AccelTimer t = armed();
  t.feed(2000, 20, true);
  t.tick(1990, true);  // now sampled a hair before the callback stamped it
  TEST_ASSERT_EQUAL(State::Running, t.state());
}

static void test_bus_lost_aborts(void)
{
  AccelTimer a = armed();
  a.tick(1100, false);
  TEST_ASSERT_EQUAL(Reason::BusLost, a.reason());
  TEST_ASSERT_FALSE(a.started());

  AccelTimer r = armed();
  r.feed(2000, 20, true);
  r.tick(2100, false);
  TEST_ASSERT_EQUAL(Reason::BusLost, r.reason());
  TEST_ASSERT_TRUE(r.consumeFinished());
}

static void test_speed_back_to_zero_after_start_aborts(void)
{
  AccelTimer t = armed();
  t.feed(2000, 20, true);
  t.feed(3000, 0, true);
  TEST_ASSERT_EQUAL(State::Aborted, t.state());
  TEST_ASSERT_EQUAL(Reason::SpeedZero, t.reason());
  TEST_ASSERT_TRUE(t.consumeFinished());
  TEST_ASSERT_EQUAL_UINT32(2, t.sampleCount());
}

static void test_timeout_after_30s_without_100(void)
{
  AccelTimer t = armed();
  t.feed(2000, 20, true);
  for (uint32_t ms = 4000; ms <= 28000; ms += 4000) { t.feed(2000 + ms, 30, true); }  // slow, never stale
  t.tick(2000 + kTimeoutMs, true);
  TEST_ASSERT_EQUAL(State::Running, t.state());
  t.feed(2000 + kTimeoutMs, 31, true);
  t.tick(2000 + kTimeoutMs + 1, true);
  TEST_ASSERT_EQUAL(State::Aborted, t.state());
  TEST_ASSERT_EQUAL(Reason::Timeout, t.reason());
  TEST_ASSERT_TRUE(t.consumeFinished());
}

static void test_timeout_on_a_sample_even_if_it_crosses_100(void)
{
  AccelTimer t = armed();
  t.feed(2000, 20, true);
  for (uint32_t ms = 4000; ms <= 28000; ms += 4000) { t.feed(2000 + ms, 30, true); }
  t.feed(2000 + kTimeoutMs + 100, 120, true);  // past 30 s
  TEST_ASSERT_EQUAL(State::Aborted, t.state());
  TEST_ASSERT_EQUAL(Reason::Timeout, t.reason());
}

static void test_non_monotonic_and_duplicate_samples_are_ignored(void)
{
  AccelTimer t = armed();
  t.feed(2000, 20, true);
  t.feed(2000, 90, true);  // same stamp
  t.feed(1900, 95, true);  // older
  t.feed(500, 99, true);   // far older
  TEST_ASSERT_EQUAL(State::Running, t.state());
  TEST_ASSERT_EQUAL_UINT32(1, t.sampleCount());
  t.feed(3000, 50, true);
  TEST_ASSERT_EQUAL_UINT32(2, t.sampleCount());
}

static void test_ms_wraparound(void)
{
  AccelTimer t;
  const uint32_t base = 0xFFFFFC00u;  // 1024 ms before the wrap
  t.feed(base, 0, true);
  TEST_ASSERT_EQUAL(ArmResult::Ok, t.arm(base));
  t.feed(base + 200, 10, true);   // before the wrap
  t.feed(base + 1000, 60, true);  // 1000 ms after base: 0xFFFFFFE8 + ... wraps below
  t.feed(base + 2000, 120, true);
  TEST_ASSERT_EQUAL(State::Done, t.state());
  TEST_ASSERT_EQUAL_UINT32(1467, t.resultMs());  // 800 + 2/3 * 1000
}

static void test_wraparound_in_tick_and_timeout(void)
{
  AccelTimer t;
  t.feed(0xFFFFF000u, 0, true);
  TEST_ASSERT_EQUAL(ArmResult::Ok, t.arm(0xFFFFF000u));
  t.feed(0xFFFFF100u, 10, true);
  t.tick(0xFFFFF100u + 4000, true);  // wraps, 4 s later
  TEST_ASSERT_EQUAL(State::Running, t.state());
  t.tick(0xFFFFF100u + 5001, true);
  TEST_ASSERT_EQUAL(Reason::Stale, t.reason());
}

static void test_many_samples_do_not_overflow_the_buffer(void)
{
  AccelTimer t = armed();
  uint32_t   ms = 2000;
  t.feed(ms, 1, true);
  for (int i = 1; i < 1400 && t.state() == State::Running; ++i)
  {
    ms += 20;
    t.feed(ms, 1.0f + 0.07f * static_cast<float>(i), true);  // crosses 100 near sample 1414
  }
  TEST_ASSERT_TRUE(t.sampleCount() <= kMaxSamples);
  TEST_ASSERT_TRUE(t.state() == State::Running || t.state() == State::Done);
  for (uint32_t i = 0; i < t.sampleCount(); ++i) { TEST_ASSERT_TRUE(std::isfinite(t.sample(i).kmh)); }
  TEST_ASSERT_EQUAL_UINT32(0, t.sample(100000).tMs);  // out of range reads are safe
}

static void test_buffer_full_still_finishes_with_the_right_result(void)
{
  AccelTimer t = armed();
  t.feed(2000, 1, true);
  // 25 ms steps, 0.25 km/h each: 100 km/h at 396 steps... use a slower ramp to fill the buffer first.
  uint32_t ms = 2000;
  for (int i = 1; i <= 560 && t.state() == State::Running; ++i)
  {
    ms += 40;
    t.feed(ms, 1.0f + 0.17f * static_cast<float>(i), true);  // 100 km/h at i = 582.4
  }
  TEST_ASSERT_EQUAL(State::Running, t.state());
  TEST_ASSERT_EQUAL_UINT32(kMaxSamples, t.sampleCount());
  for (int i = 561; i <= 600 && t.state() == State::Running; ++i)
  {
    ms += 40;
    t.feed(ms, 1.0f + 0.17f * static_cast<float>(i), true);
  }
  TEST_ASSERT_EQUAL(State::Done, t.state());
  TEST_ASSERT_UINT32_WITHIN(60, 582 * 40, t.resultMs());
  TEST_ASSERT_TRUE(t.droppedSamples() > 0);
}

static void test_rearm_after_a_finished_run_starts_clean(void)
{
  AccelTimer t = armed();
  t.feed(2000, 10, true);
  t.feed(3000, 130, true);
  TEST_ASSERT_EQUAL(State::Done, t.state());
  TEST_ASSERT_EQUAL(ArmResult::Moving, t.arm(3000));  // last speed is 130
  t.feed(4000, 0, true);
  TEST_ASSERT_EQUAL(ArmResult::Ok, t.arm(4000));
  TEST_ASSERT_EQUAL_UINT32(0, t.sampleCount());
  TEST_ASSERT_FALSE(t.started());
  TEST_ASSERT_EQUAL(Reason::None, t.reason());
  TEST_ASSERT_FALSE(t.consumeFinished());
}

static void test_elapsed_only_while_running(void)
{
  AccelTimer t = armed();
  TEST_ASSERT_EQUAL_UINT32(0, t.elapsedMs(5000));
  t.feed(2000, 10, true);
  TEST_ASSERT_EQUAL_UINT32(700, t.elapsedMs(2700));
  TEST_ASSERT_EQUAL_UINT32(0, t.elapsedMs(1000));  // clock behind t0 never underflows
}

static void test_names(void)
{
  TEST_ASSERT_EQUAL_STRING("armed", stateName(State::Armed));
  TEST_ASSERT_EQUAL_STRING("aborted", stateName(State::Aborted));
  TEST_ASSERT_EQUAL_STRING("idle", stateName(static_cast<State>(200)));
  TEST_ASSERT_EQUAL_STRING("speed_zero", reasonName(Reason::SpeedZero));
  TEST_ASSERT_EQUAL_STRING("", reasonName(Reason::None));
  TEST_ASSERT_EQUAL_STRING("", reasonName(static_cast<Reason>(200)));
}

static void test_perf_file_names(void)
{
  char name[24];
  TEST_ASSERT_TRUE(formatPerfName(name, sizeof(name), 42, false));
  TEST_ASSERT_EQUAL_STRING("perf_000042.csv", name);
  TEST_ASSERT_TRUE(formatPerfName(name, sizeof(name), 999999, true));
  TEST_ASSERT_EQUAL_STRING("perf_999999.json", name);
  TEST_ASSERT_FALSE(formatPerfName(name, sizeof(name), 1000000, false));
  TEST_ASSERT_FALSE(formatPerfName(name, 10, 1, false));
  TEST_ASSERT_FALSE(formatPerfName(nullptr, 24, 1, false));
  uint32_t idx = 0;
  TEST_ASSERT_TRUE(parsePerfIndex("perf_000007.json", idx));
  TEST_ASSERT_EQUAL_UINT32(7, idx);
  TEST_ASSERT_FALSE(parsePerfIndex("trip_000007.json", idx));
  TEST_ASSERT_FALSE(parsePerfIndex("perf_00007x.csv", idx));
  TEST_ASSERT_FALSE(parsePerfIndex("perf_000007.txt", idx));
  TEST_ASSERT_FALSE(parsePerfIndex(nullptr, idx));
}

static void test_perf_result_parse()
{
  uint32_t ms = 7;
  const char* done = "{\"version\":1,\"kind\":\"perf\",\"status\":\"done\",\"reason\":null,\"result_ms\":9876,\"target_kmh\":100}";
  TEST_ASSERT_TRUE(parsePerfResult(done, std::strlen(done), ms));
  TEST_ASSERT_EQUAL_UINT32(9876, ms);
  const char* aborted = "{\"result_ms\":null,\"target_kmh\":100}";
  TEST_ASSERT_FALSE(parsePerfResult(aborted, std::strlen(aborted), ms));
  const char* atEnd = "{\"result_ms\":42";  // cut off right after the digits
  TEST_ASSERT_TRUE(parsePerfResult(atEnd, std::strlen(atEnd), ms));
  TEST_ASSERT_EQUAL_UINT32(42, ms);
  for (const char* bad : {"", "garbage", "{\"result_ms\":}", "{\"result_ms\":-5}", "{\"result_ms\":1.5}",
                          "{\"result_ms\":99999999999}", "{\"result_ms\":\"12\"}", "{\"result_ms\":4294967296}",
                          "{\"result_ms\":12", "{\"result_ms\""})
  {
    // the 12-at-end case above is valid; the next two are the truncated, non-numeric ones
    const bool expect = std::strcmp(bad, "{\"result_ms\":12") == 0;
    TEST_ASSERT_EQUAL_MESSAGE(expect, parsePerfResult(bad, std::strlen(bad), ms), bad);
  }
  TEST_ASSERT_FALSE(parsePerfResult(nullptr, 5, ms));
  TEST_ASSERT_FALSE(parsePerfResult(done, 0, ms));
  TEST_ASSERT_FALSE(parsePerfResult(done, 20, ms));  // length bounds the search: key not inside the first 20 bytes
}

extern "C" void run_accel_timer_tests(void)
{
  RUN_TEST(test_arm_needs_a_fresh_zero_speed);
  RUN_TEST(test_arm_refused_after_invalid_speed);
  RUN_TEST(test_t0_is_first_nonzero_sample_and_result_interpolates);
  RUN_TEST(test_speed_exactly_100_ends_at_that_sample);
  RUN_TEST(test_jump_over_100_interpolates_between_straddling_samples);
  RUN_TEST(test_first_sample_at_or_above_100_is_bad_data);
  RUN_TEST(test_samples_after_done_are_ignored);
  RUN_TEST(test_disarm_before_start_saves_nothing);
  RUN_TEST(test_disarm_after_start_is_saved);
  RUN_TEST(test_disarm_when_not_active_is_a_no_op);
  RUN_TEST(test_bad_speed_aborts);
  RUN_TEST(test_stale_speed_aborts_on_tick);
  RUN_TEST(test_a_late_sample_after_a_gap_over_5s_aborts);
  RUN_TEST(test_tick_clock_slightly_behind_the_sample_is_not_stale);
  RUN_TEST(test_bus_lost_aborts);
  RUN_TEST(test_speed_back_to_zero_after_start_aborts);
  RUN_TEST(test_timeout_after_30s_without_100);
  RUN_TEST(test_timeout_on_a_sample_even_if_it_crosses_100);
  RUN_TEST(test_non_monotonic_and_duplicate_samples_are_ignored);
  RUN_TEST(test_ms_wraparound);
  RUN_TEST(test_wraparound_in_tick_and_timeout);
  RUN_TEST(test_many_samples_do_not_overflow_the_buffer);
  RUN_TEST(test_buffer_full_still_finishes_with_the_right_result);
  RUN_TEST(test_rearm_after_a_finished_run_starts_clean);
  RUN_TEST(test_elapsed_only_while_running);
  RUN_TEST(test_names);
  RUN_TEST(test_perf_file_names);
  RUN_TEST(test_perf_result_parse);
}
