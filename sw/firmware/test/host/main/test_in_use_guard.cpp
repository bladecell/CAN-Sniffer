// A generic SD delete or upload must not hit a file in use (capture, trip, active PID file).
#include "../../../main/include/in_use_guard.hpp"
#include <cstdio>
#include <string>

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

static void test_fat_name_trimming_does_not_bypass(void)
{
  const char* busy = "/config/pids.json";
  TEST_ASSERT_TRUE(in_use_guard::hits("/config/pids.json.", busy));
  TEST_ASSERT_TRUE(in_use_guard::hits("/config/pids.json ", busy));
  TEST_ASSERT_TRUE(in_use_guard::hits("/config/pids.json. . ", busy));
  TEST_ASSERT_TRUE(in_use_guard::hits("/config./pids.json", busy));
  TEST_ASSERT_TRUE(in_use_guard::hits("/config /pids.json", busy));
  TEST_ASSERT_TRUE(in_use_guard::hits("/CONFIG./", busy));
  TEST_ASSERT_TRUE(in_use_guard::hits("/sdcard/config/pids.json.", "/sdcard/config/pids.json"));
  TEST_ASSERT_TRUE(in_use_guard::hitsActivePid("/config/pids.json.", "/sdcard/config/pids.json"));
  TEST_ASSERT_FALSE(in_use_guard::hits("/config/pids.json.bak.", busy));
  TEST_ASSERT_FALSE(in_use_guard::hits("/config/pids.jso.", busy));
}

static void test_unresolvable_name_fails_closed(void)
{
  TEST_ASSERT_TRUE(in_use_guard::hits("/config/...", "/config/pids.json"));
  TEST_ASSERT_TRUE(in_use_guard::hits("/config/ /pids.json", "/config/pids.json"));
}

// Fake directory: entries with a stored (long) name and an 8.3 alias, looked up by parent path.
namespace
{
struct Entry
{
  const char* parent;
  const char* name;
  const char* alias;
};
const Entry kDir[] = {
    {"", "Long Directory", "LONGDI~1"},
    {"", "config", "CONFIG"},
    {"/config", "my long pids.json", "MYLONG~1.JSO"},
    {"/config", "my long other.json", "MYLONG~2.JSO"},
    {"/config", "pids.json", "PIDS.JSO"},
    {"/Long Directory", "a.json", "A.JSO"},
};
bool gFail = false;
int  gCalls = 0;

bool eq(const char* a, const char* b) { return in_use_guard::sameText(a, b, strlen(a)) && strlen(a) == strlen(b); }

in_use_guard::Lookup fakeLookup(const char* prefix, char* name, size_t cap)
{
  ++gCalls;
  if (gFail) { return in_use_guard::Lookup::Error; }
  const char* slash = strrchr(prefix, '/');
  const std::string parent(prefix, static_cast<size_t>(slash - prefix));
  const std::string leaf = slash + 1;
  for (const Entry& e : kDir)
  {
    if (eq(e.parent, parent.c_str()) && (eq(e.name, leaf.c_str()) || eq(e.alias, leaf.c_str())))
    {
      snprintf(name, cap, "%s", e.name);
      return in_use_guard::Lookup::Found;
    }
  }
  return in_use_guard::Lookup::Missing;
}
}  // namespace

static void test_short_name_resolves_to_the_busy_file(void)
{
  TEST_ASSERT_TRUE(in_use_guard::hits("/config/MYLONG~1.JSO", "/config/my long pids.json", fakeLookup));
  TEST_ASSERT_TRUE(in_use_guard::hits("/config/mylong~1.jso.", "/config/my long pids.json", fakeLookup));
  TEST_ASSERT_TRUE(in_use_guard::hits("/config/PIDS.JSO", "/config/pids.json", fakeLookup));
  TEST_ASSERT_TRUE(in_use_guard::hits("/LONGDI~1/A.JSO", "/Long Directory/a.json", fakeLookup));
  TEST_ASSERT_TRUE(in_use_guard::hits("/LONGDI~1/", "/Long Directory/a.json", fakeLookup));
  TEST_ASSERT_TRUE(in_use_guard::hits("/config/pids.json", "/config/PIDS.JSO", fakeLookup));
  TEST_ASSERT_TRUE(in_use_guard::hitsActivePid("/config/MYLONG~1.JSO", "/sdcard/config/my long pids.json", fakeLookup));
}

static void test_other_short_names_stay_free(void)
{
  TEST_ASSERT_FALSE(in_use_guard::hits("/config/MYLONG~2.JSO", "/config/my long pids.json", fakeLookup));
  TEST_ASSERT_FALSE(in_use_guard::hits("/config/MYLONG~3.JSO", "/config/my long pids.json", fakeLookup));
  TEST_ASSERT_FALSE(in_use_guard::hits("/LONGDI~1/B.JSO", "/Long Directory/a.json", fakeLookup));
}

static void test_missing_leaf_is_reserved_by_its_trimmed_name(void)
{
  TEST_ASSERT_TRUE(in_use_guard::hits("/config/new.csv. ", "/config/new.csv", fakeLookup));
  TEST_ASSERT_TRUE(in_use_guard::hits("/nodir./new.csv", "/nodir/new.csv", fakeLookup));
  TEST_ASSERT_FALSE(in_use_guard::hits("/config/new2.csv", "/config/new.csv", fakeLookup));
}

static void test_lookup_error_fails_closed(void)
{
  gFail = true;
  TEST_ASSERT_TRUE(in_use_guard::hits("/config/unrelated.json", "/config/pids.json", fakeLookup));
  TEST_ASSERT_TRUE(in_use_guard::hitsActivePid("/x/y.json", "/sdcard/config/pids.json", fakeLookup));
  gFail = false;
  TEST_ASSERT_FALSE(in_use_guard::hits("/config/unrelated.json", "/config/pids.json", fakeLookup));
}

static void test_hostile_depth_and_length_fail_closed(void)
{
  TEST_ASSERT_TRUE(in_use_guard::hits("/a/b/c/d/e/f/g/h/i/j/k/l/m/n/o/p/q/r/s/t", "/config/pids.json", fakeLookup));
  const std::string longName = "/" + std::string(400, 'a');
  TEST_ASSERT_TRUE(in_use_guard::hits(longName.c_str(), "/config/pids.json", fakeLookup));
}

extern "C" void run_in_use_guard_tests(void)
{
  RUN_TEST(test_short_name_resolves_to_the_busy_file);
  RUN_TEST(test_other_short_names_stay_free);
  RUN_TEST(test_missing_leaf_is_reserved_by_its_trimmed_name);
  RUN_TEST(test_lookup_error_fails_closed);
  RUN_TEST(test_hostile_depth_and_length_fail_closed);
  RUN_TEST(test_fat_name_trimming_does_not_bypass);
  RUN_TEST(test_unresolvable_name_fails_closed);
  RUN_TEST(test_exact_file_is_hit);
  RUN_TEST(test_fat_case_does_not_bypass);
  RUN_TEST(test_parent_directory_is_hit);
  RUN_TEST(test_other_paths_are_free);
  RUN_TEST(test_pid_on_flash_does_not_block_sd_file);
  RUN_TEST(test_pid_on_sd_blocks_file_and_parent);
}
