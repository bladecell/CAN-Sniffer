// App-side OTA policy (main/include/ota_policy.hpp): when an update may start, the downgrade rule, the post-update self-test.
#include "ota_policy.hpp"
#include "unity.h"

using namespace ota_policy;
using supervisor::Phase;
using supervisor::State;

static void test_start_is_allowed_when_idle_and_the_supervisor_is_up(void)
{
  TEST_ASSERT_NULL(refusal(recorder_core::State::Idle, State::NOT_CONNECTED));
  TEST_ASSERT_NULL(refusal(recorder_core::State::Idle, State::RUNNING));
  TEST_ASSERT_NULL(refusal(recorder_core::State::Error, State::RUNNING));  // an error pause is not a running trip
}

static void test_start_is_refused_while_recording_or_stopping_a_recording(void)
{
  TEST_ASSERT_EQUAL_STRING("A trip is being recorded", refusal(recorder_core::State::Recording, State::RUNNING));
  TEST_ASSERT_EQUAL_STRING("A trip is being recorded", refusal(recorder_core::State::Stopping, State::NOT_CONNECTED));
}

static void test_start_is_refused_unless_the_supervisor_is_running(void)
{
  for (State s : {State::UNINITIALIZED, State::STARTING, State::STOPPING, State::SLEEPING, State::ERROR})
  {
    TEST_ASSERT_EQUAL_STRING("Device is not ready", refusal(recorder_core::State::Idle, s));
  }
}

static void test_version_order_ignores_prefix_and_suffix(void)
{
  TEST_ASSERT_EQUAL(-1, compareVersions("1.2.3", "1.2.4"));
  TEST_ASSERT_EQUAL(1, compareVersions("v1.10.0", "1.9.9"));
  TEST_ASSERT_EQUAL(0, compareVersions("1.0.0", "1.0.0-5-gabc123"));
  TEST_ASSERT_EQUAL(-1, compareVersions("0.9.12", "1.0.0"));
  TEST_ASSERT_EQUAL(0, compareVersions("2.0", "2.0.0"));
}

static void test_unparsable_versions_are_not_ordered(void)
{
  TEST_ASSERT_EQUAL(kUnordered, compareVersions("dev", "1.0.0"));
  TEST_ASSERT_EQUAL(kUnordered, compareVersions("1.0.0", ""));
  TEST_ASSERT_EQUAL(kUnordered, compareVersions(nullptr, "1.0.0"));
  TEST_ASSERT_EQUAL(kUnordered, compareVersions("99999999999.0.0", "1.0.0"));
}

// A git short hash is not a version: "192d51d" must not read as 192.0.0 and refuse every real release as a downgrade.
static void test_git_hashes_and_undotted_numbers_are_not_ordered(void)
{
  TEST_ASSERT_EQUAL(kUnordered, compareVersions("192d51d", "1.2.4"));
  TEST_ASSERT_EQUAL(kUnordered, compareVersions("1.2.4", "192d51d"));
  TEST_ASSERT_EQUAL(kUnordered, compareVersions("1e5a3c9", "1.2.4"));
  TEST_ASSERT_EQUAL(kUnordered, compareVersions("1234567", "1.2.4"));  // all digits, no dot
  TEST_ASSERT_EQUAL(kUnordered, compareVersions("1.2.3abc", "1.2.4"));
  TEST_ASSERT_EQUAL(kUnordered, compareVersions("1.2x", "1.2.4"));
  TEST_ASSERT_EQUAL(-1, compareVersions("1.2.3+build5", "1.2.4"));
  TEST_ASSERT_EQUAL(0, compareVersions("v1.2.4-2-g192d51d", "1.2.4"));
}

static void test_only_a_firmware_downgrade_is_refused(void)
{
  ota::ImageInfo older{ota::Target::Firmware, "p", "1.0.0", 9, 100, "1.2.0"};
  const char*    why = nullptr;
  TEST_ASSERT_EQUAL(static_cast<int>(ota::Verdict::Downgrade), static_cast<int>(verdict(older, &why)));
  TEST_ASSERT_NOT_NULL(why);
  ota::ImageInfo same{ota::Target::Firmware, "p", "1.2.0", 9, 100, "1.2.0"};
  TEST_ASSERT_EQUAL(static_cast<int>(ota::Verdict::Ok), static_cast<int>(verdict(same, &why)));
  ota::ImageInfo odd{ota::Target::Firmware, "p", "weird", 9, 100, "1.2.0"};
  TEST_ASSERT_EQUAL(static_cast<int>(ota::Verdict::Ok), static_cast<int>(verdict(odd, &why)));
  ota::ImageInfo web{ota::Target::Www, "p", "0.1.0", 0, 100, "1.2.0"};  // web version is not the firmware version
  TEST_ASSERT_EQUAL(static_cast<int>(ota::Verdict::Ok), static_cast<int>(verdict(web, &why)));
}

static void test_self_test_passes_when_web_and_can_are_up(void)
{
  for (State s : {State::NOT_CONNECTED, State::RUNNING})
  {
    TEST_ASSERT_EQUAL(static_cast<int>(SelfTest::Pass), static_cast<int>(selfTest({s, Phase::ACTIVE, Phase::ACTIVE, true}, 5000)));
  }
}

static void test_self_test_waits_then_fails_at_the_deadline(void)
{
  Snapshot starting{State::STARTING, Phase::STARTING, Phase::NEVER_STARTED, false};
  TEST_ASSERT_EQUAL(static_cast<int>(SelfTest::Wait), static_cast<int>(selfTest(starting, 1000)));
  TEST_ASSERT_EQUAL(static_cast<int>(SelfTest::Wait), static_cast<int>(selfTest(starting, kSelfTestTimeoutMs - 1)));
  TEST_ASSERT_EQUAL(static_cast<int>(SelfTest::Fail), static_cast<int>(selfTest(starting, kSelfTestTimeoutMs)));
}

static void test_self_test_fails_at_once_in_error_state(void)
{
  TEST_ASSERT_EQUAL(static_cast<int>(SelfTest::Fail), static_cast<int>(selfTest({State::ERROR, Phase::ACTIVE, Phase::ACTIVE, true}, 10)));
}

static void test_self_test_needs_both_web_server_and_can(void)
{
  TEST_ASSERT_EQUAL(static_cast<int>(SelfTest::Wait),
                    static_cast<int>(selfTest({State::NOT_CONNECTED, Phase::NEVER_STARTED, Phase::ACTIVE, true}, 5000)));
  TEST_ASSERT_EQUAL(static_cast<int>(SelfTest::Wait),
                    static_cast<int>(selfTest({State::NOT_CONNECTED, Phase::ACTIVE, Phase::PARTIAL, true}, 5000)));
  // the ota component itself must be up: an image whose updater failed to start would be stuck without a way forward
  TEST_ASSERT_EQUAL(static_cast<int>(SelfTest::Wait),
                    static_cast<int>(selfTest({State::NOT_CONNECTED, Phase::ACTIVE, Phase::ACTIVE, false}, 5000)));
  TEST_ASSERT_EQUAL(static_cast<int>(SelfTest::Fail),
                    static_cast<int>(selfTest({State::NOT_CONNECTED, Phase::ACTIVE, Phase::ACTIVE, false}, kSelfTestTimeoutMs)));
}

extern "C" void run_ota_policy_tests(void)
{
  RUN_TEST(test_start_is_allowed_when_idle_and_the_supervisor_is_up);
  RUN_TEST(test_start_is_refused_while_recording_or_stopping_a_recording);
  RUN_TEST(test_start_is_refused_unless_the_supervisor_is_running);
  RUN_TEST(test_version_order_ignores_prefix_and_suffix);
  RUN_TEST(test_unparsable_versions_are_not_ordered);
  RUN_TEST(test_git_hashes_and_undotted_numbers_are_not_ordered);
  RUN_TEST(test_only_a_firmware_downgrade_is_refused);
  RUN_TEST(test_self_test_passes_when_web_and_can_are_up);
  RUN_TEST(test_self_test_waits_then_fails_at_the_deadline);
  RUN_TEST(test_self_test_fails_at_once_in_error_state);
  RUN_TEST(test_self_test_needs_both_web_server_and_can);
}
