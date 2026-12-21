#include <cerrno>
#include <cstdio>

#include "sd_file.hpp"
#include "unity.h"

namespace
{
struct CloseProbe
{
  int calls = 0;
  bool fail = false;
};

int closeProbe(void* context)
{
  auto& probe = *static_cast<CloseProbe*>(context);
  ++probe.calls;
  return probe.fail ? -1 : 0;
}

void test_finalizer_closes_before_releasing_lease()
{
  CloseProbe probe;
  FILE* file = fopencookie(&probe, "r", {.read = nullptr, .write = nullptr, .seek = nullptr, .close = closeProbe});
  TEST_ASSERT_NOT_NULL(file);
  bool released = false;
  sd_file::closeBefore(file, [&](esp_err_t err) {
    TEST_ASSERT_EQUAL(ESP_OK, err);
    TEST_ASSERT_NULL(file);
    TEST_ASSERT_EQUAL(1, probe.calls);
    released = true;
  });
  TEST_ASSERT_TRUE(released);
}

void test_close_failure_consumes_handle_before_partial_file_cleanup()
{
  CloseProbe probe{.fail = true};
  FILE* file = fopencookie(&probe, "w", {.read = nullptr, .write = nullptr, .seek = nullptr, .close = closeProbe});
  TEST_ASSERT_NOT_NULL(file);
  bool cleaned_up = false;
  sd_file::closeBefore(file, [&](esp_err_t err) {
    TEST_ASSERT_NULL(file);
    TEST_ASSERT_EQUAL(1, probe.calls);
    TEST_ASSERT_EQUAL(ESP_FAIL, err);
    cleaned_up = true;
  });
  TEST_ASSERT_TRUE(cleaned_up);
  sd_file::closeBefore(file, [&](esp_err_t err) {
    TEST_ASSERT_EQUAL(ESP_OK, err);
  });
  TEST_ASSERT_EQUAL(1, probe.calls);
}

ssize_t failRead(void*, char*, size_t)
{
  errno = EIO;
  return -1;
}

void test_read_reports_eof_separately_from_io_failure()
{
  char out[2];
  size_t got = 1;
  FILE* file = tmpfile();
  TEST_ASSERT_NOT_NULL(file);
  const esp_err_t eof = sd_file::read(file, out, sizeof(out), got);
  TEST_ASSERT_EQUAL(ESP_OK, eof);
  TEST_ASSERT_EQUAL_size_t(0, got);
  fclose(file);

  file = fopencookie(nullptr, "r", {.read = failRead, .write = nullptr, .seek = nullptr, .close = nullptr});
  TEST_ASSERT_NOT_NULL(file);
  const esp_err_t err = sd_file::read(file, out, sizeof(out), got);
  TEST_ASSERT_EQUAL(ESP_ERR_TIMEOUT, err);
  TEST_ASSERT_EQUAL_size_t(0, got);
  fclose(file);
}

ssize_t failWrite(void*, const char*, size_t)
{
  errno = ENOSPC;
  return 0;
}

void test_flush_reports_buffered_write_failure()
{
  FILE* file = fopencookie(nullptr, "w", {.read = nullptr, .write = failWrite, .seek = nullptr, .close = nullptr});
  TEST_ASSERT_NOT_NULL(file);
  TEST_ASSERT_TRUE(fputs("a", file) >= 0);
  TEST_ASSERT_EQUAL(ESP_FAIL, sd_file::flush(file));
  fclose(file);
}
}  // namespace

extern "C" void run_sd_file_tests()
{
  RUN_TEST(test_finalizer_closes_before_releasing_lease);
  RUN_TEST(test_close_failure_consumes_handle_before_partial_file_cleanup);
  RUN_TEST(test_read_reports_eof_separately_from_io_failure);
  RUN_TEST(test_flush_reports_buffered_write_failure);
}
