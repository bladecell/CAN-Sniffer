#include "sd_format.hpp"
#include "unity.h"

namespace
{
void test_format_rejects_confirmed_absence_without_mounting()
{
  int mountCalls = 0;
  const esp_err_t err = sd_format::mountForFormat(
      true, [] { return false; }, [&] {
        ++mountCalls;
        return ESP_ERR_TIMEOUT;
      });

  TEST_ASSERT_EQUAL(ESP_ERR_NOT_FOUND, err);
  TEST_ASSERT_EQUAL(0, mountCalls);
}

void test_format_preserves_mount_timeout_with_card_detected()
{
  int mountCalls = 0;
  const esp_err_t err = sd_format::mountForFormat(
      true, [] { return true; }, [&] {
        ++mountCalls;
        return ESP_ERR_TIMEOUT;
      });

  TEST_ASSERT_EQUAL(ESP_ERR_TIMEOUT, err);
  TEST_ASSERT_EQUAL(1, mountCalls);
}

void test_format_probes_without_reading_unconfigured_detect_pin()
{
  int detectReads = 0;
  int mountCalls = 0;
  const esp_err_t err = sd_format::mountForFormat(
      false, [&] {
        ++detectReads;
        return false;
      },
      [&] {
        ++mountCalls;
        return ESP_OK;
      });

  TEST_ASSERT_EQUAL(ESP_OK, err);
  TEST_ASSERT_EQUAL(0, detectReads);
  TEST_ASSERT_EQUAL(1, mountCalls);
}
}  // namespace

extern "C" void run_sd_format_tests(void)
{
  RUN_TEST(test_format_rejects_confirmed_absence_without_mounting);
  RUN_TEST(test_format_preserves_mount_timeout_with_card_detected);
  RUN_TEST(test_format_probes_without_reading_unconfigured_detect_pin);
}
