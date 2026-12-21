// A generic SD delete or upload must not hit a file in use (capture, trip, active PID file).
#include "../../../main/include/in_use_guard.hpp"
#include "unity.h"

static void test_exact_file_is_hit(void)
{
  TEST_ASSERT_TRUE(in_use_guard::hits("/logs/trips/trip_000001.csv", "/logs/trips/trip_000001.csv"));
  TEST_ASSERT_TRUE(in_use_guard::hits("logs/trips/trip_000001.csv", "/logs/trips/trip_000001.csv"));
  TEST_ASSERT_TRUE(in_use_guard::hits("/sdcard/config/pid_def.json", "/config/pid_def.json"));
  TEST_ASSERT_TRUE(in_use_guard::hits("/config/pid_def.json", "/sdcard/config/pid_def.json"));
}

static void test_fat_case_does_not_bypass(void)
{
  TEST_ASSERT_TRUE(in_use_guard::hits("/LOGS/Trips/TRIP_000001.CSV", "/logs/trips/trip_000001.csv"));
}

static void test_parent_directory_is_hit(void)
{
  TEST_ASSERT_TRUE(in_use_guard::hits("/logs/", "/logs/trips/trip_000001.csv"));
  TEST_ASSERT_TRUE(in_use_guard::hits("/logs/trips/", "/logs/trips/trip_000001.csv"));
  TEST_ASSERT_TRUE(in_use_guard::hits("/", "/logs/trips/trip_000001.csv"));
}

static void test_other_paths_are_free(void)
{
  TEST_ASSERT_FALSE(in_use_guard::hits("/logs/trips/trip_000002.csv", "/logs/trips/trip_000001.csv"));
  TEST_ASSERT_FALSE(in_use_guard::hits("/logs/trips/trip_000001.csv.bak", "/logs/trips/trip_000001.csv"));
  TEST_ASSERT_FALSE(in_use_guard::hits("/logs/tri/", "/logs/trips/trip_000001.csv"));
  TEST_ASSERT_FALSE(in_use_guard::hits("/logs", "/logs/trips/trip_000001.csv"));  // a file path, not the directory
  TEST_ASSERT_FALSE(in_use_guard::hits("/a", ""));
  TEST_ASSERT_FALSE(in_use_guard::hits(nullptr, "/a"));
  TEST_ASSERT_FALSE(in_use_guard::hits("/a", nullptr));
}

static void test_pid_on_flash_does_not_block_sd_file(void)
{
  TEST_ASSERT_FALSE(in_use_guard::hitsActivePid("/userdata/pids.json", "/userdata/pids.json"));
  TEST_ASSERT_FALSE(in_use_guard::hitsActivePid("/defaults/", "/defaults/pid_def.json"));
}

static void test_pid_on_sd_blocks_file_and_parent(void)
{
  const char* active = "/sdcard/config/pids.json";
  TEST_ASSERT_TRUE(in_use_guard::hitsActivePid("config/PIDS.JSON", active));
  TEST_ASSERT_TRUE(in_use_guard::hitsActivePid("/sdcard/config/pids.json", active));
  TEST_ASSERT_TRUE(in_use_guard::hitsActivePid("/config/", active));
  TEST_ASSERT_FALSE(in_use_guard::hitsActivePid("/config/other.json", active));
}

extern "C" void run_in_use_guard_tests(void)
{
  RUN_TEST(test_exact_file_is_hit);
  RUN_TEST(test_fat_case_does_not_bypass);
  RUN_TEST(test_parent_directory_is_hit);
  RUN_TEST(test_other_paths_are_free);
  RUN_TEST(test_pid_on_flash_does_not_block_sd_file);
  RUN_TEST(test_pid_on_sd_blocks_file_and_parent);
}
