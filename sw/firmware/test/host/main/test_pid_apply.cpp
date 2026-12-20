// PUT /pid_def: replace the live set, then save it to the active file in the same call.
#include <cstring>

#include "../../../main/include/pid_apply.hpp"
#include "unity.h"

struct Fake
{
  esp_err_t replaceErr = ESP_OK;
  esp_err_t saveErr    = ESP_OK;
  bool      busy       = false;
  esp_err_t persistErr = ESP_OK;
  int       replaces   = 0;
  int       saves      = 0;
  int       persists   = 0;
  char      savedTo[256]     = "";
  char      persistedTo[256] = "";
};

static pid_apply::Result run(Fake& f, const char* active)
{
  return pid_apply::replaceAndSave(
      active,
      [&]() { f.replaces++; return f.replaceErr; },
      [&](const char* p) {
        f.saves++;
        strncpy(f.savedTo, p, sizeof(f.savedTo) - 1);
        return pid_apply::SaveOutcome{f.saveErr, f.busy};
      },
      [&](const char* p) {
        f.persists++;
        strncpy(f.persistedTo, p, sizeof(f.persistedTo) - 1);
        return f.persistErr;
      });
}

static void test_apply_saves_active_file_after_replace(void)
{
  Fake f;
  const auto r = run(f, "/userdata/mine.json");
  TEST_ASSERT_EQUAL(ESP_OK, r.error);
  TEST_ASSERT_TRUE(r.replaced);
  TEST_ASSERT_EQUAL(1, f.replaces);
  TEST_ASSERT_EQUAL(1, f.saves);
  TEST_ASSERT_EQUAL_STRING("/userdata/mine.json", f.savedTo);
  TEST_ASSERT_EQUAL(0, f.persists);
  TEST_ASSERT_FALSE(r.saveAs);
}

static void test_apply_replace_failure_saves_nothing(void)
{
  Fake f;
  f.replaceErr = ESP_ERR_INVALID_ARG;
  const auto r = run(f, "/userdata/mine.json");
  TEST_ASSERT_EQUAL(ESP_ERR_INVALID_ARG, r.error);
  TEST_ASSERT_FALSE(r.replaced);
  TEST_ASSERT_EQUAL(0, f.saves);
}

static void test_apply_read_only_active_saves_as_and_repoints(void)
{
  Fake f;
  const auto r = run(f, "/defaults/pid_def.json");
  TEST_ASSERT_EQUAL(ESP_OK, r.error);
  TEST_ASSERT_TRUE(r.saveAs);
  TEST_ASSERT_EQUAL_STRING("/userdata/pid_def.json", f.savedTo);
  TEST_ASSERT_EQUAL_STRING("/userdata/pid_def.json", f.persistedTo);
  TEST_ASSERT_EQUAL_STRING("/userdata/pid_def.json", r.target);
}

static void test_apply_save_failure_keeps_replaced_and_reports_busy(void)
{
  Fake f;
  f.saveErr = ESP_ERR_TIMEOUT;
  f.busy    = true;
  const auto r = run(f, "/sdcard/config/pid_def.json");
  TEST_ASSERT_TRUE(r.replaced);
  TEST_ASSERT_EQUAL(ESP_ERR_TIMEOUT, r.error);
  TEST_ASSERT_TRUE(r.sdBusy);
  TEST_ASSERT_FALSE(r.pathNotPersisted);
}

static void test_apply_failed_save_does_not_repoint(void)
{
  Fake f;
  f.saveErr = ESP_FAIL;
  const auto r = run(f, "/defaults/pid_def.json");
  TEST_ASSERT_EQUAL(ESP_FAIL, r.error);
  TEST_ASSERT_EQUAL(0, f.persists);
}

static void test_apply_persist_failure_flagged(void)
{
  Fake f;
  f.persistErr = ESP_FAIL;
  const auto r = run(f, "/defaults/pid_def.json");
  TEST_ASSERT_EQUAL(ESP_OK, r.error);
  TEST_ASSERT_TRUE(r.pathNotPersisted);
  TEST_ASSERT_TRUE(r.replaced);
}

static void test_apply_bad_active_path_is_error_not_crash(void)
{
  Fake f;
  const auto r = run(f, "/defaults/");
  TEST_ASSERT_TRUE(r.replaced);
  TEST_ASSERT_EQUAL(ESP_ERR_INVALID_ARG, r.error);
  TEST_ASSERT_EQUAL(0, f.saves);
}

// Loading a file (boot, POST /pid_def/load) only replaces the live set: no save callback exists, so no file is written.
static void test_load_replaces_without_save_or_persist(void)
{
  int replaces = 0;
  const auto r = pid_apply::replaceOnly([&]() { replaces++; return ESP_OK; });
  TEST_ASSERT_EQUAL(ESP_OK, r.error);
  TEST_ASSERT_TRUE(r.replaced);
  TEST_ASSERT_EQUAL(1, replaces);
  TEST_ASSERT_EQUAL_STRING("", r.target);
  TEST_ASSERT_FALSE(r.saveAs);
  TEST_ASSERT_FALSE(r.pathNotPersisted);
}

static void test_load_replace_failure_reports_error(void)
{
  const auto r = pid_apply::replaceOnly([]() { return ESP_ERR_NO_MEM; });
  TEST_ASSERT_EQUAL(ESP_ERR_NO_MEM, r.error);
  TEST_ASSERT_FALSE(r.replaced);
}

extern "C" void run_pid_apply_tests(void)
{
  RUN_TEST(test_load_replaces_without_save_or_persist);
  RUN_TEST(test_load_replace_failure_reports_error);
  RUN_TEST(test_apply_saves_active_file_after_replace);
  RUN_TEST(test_apply_replace_failure_saves_nothing);
  RUN_TEST(test_apply_read_only_active_saves_as_and_repoints);
  RUN_TEST(test_apply_save_failure_keeps_replaced_and_reports_busy);
  RUN_TEST(test_apply_failed_save_does_not_repoint);
  RUN_TEST(test_apply_persist_failure_flagged);
  RUN_TEST(test_apply_bad_active_path_is_error_not_crash);
}
