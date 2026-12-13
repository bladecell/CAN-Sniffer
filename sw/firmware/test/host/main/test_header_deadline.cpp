// B27: a client trickling its request head must not hold the httpd task.
#include "../../../components/async_web_server/include/header_deadline.hpp"
#include "unity.h"

namespace
{
namespace hd = header_deadline;

// The bug: one byte every 800 ms never trips a per-recv timeout of 1 s.
void test_trickled_head_expires()
{
  uint32_t start = 0;
  bool     dead  = false;
  for (uint32_t t = 100; t < 20000 && !dead; t += 800)
  {
    dead = hd::expired(start, true, t);
  }
  TEST_ASSERT_TRUE(dead);
}

void test_fast_head_is_left_alone()
{
  uint32_t start = 0;
  TEST_ASSERT_FALSE(hd::expired(start, true, 1000));
  TEST_ASSERT_FALSE(hd::expired(start, true, 1050));
  TEST_ASSERT_FALSE(hd::expired(start, true, 1000 + hd::kMaxHeadMs));
}

void test_timeout_without_data_never_expires()
{
  uint32_t start = 0;
  TEST_ASSERT_FALSE(hd::expired(start, false, 5000));
  TEST_ASSERT_EQUAL_UINT32(0, start);
}

void test_cleared_start_begins_a_new_head()
{
  uint32_t start = 0;
  hd::expired(start, true, 100);
  start = 0;
  TEST_ASSERT_FALSE(hd::expired(start, true, 100 + hd::kMaxHeadMs + 500));
}

void test_survives_millisecond_wrap_and_zero_clock()
{
  uint32_t start = 0;
  TEST_ASSERT_FALSE(hd::expired(start, true, 0xFFFFFF00u));
  TEST_ASSERT_FALSE(hd::expired(start, true, 0x100u));
  TEST_ASSERT_TRUE(hd::expired(start, true, 0xFFFFFF00u + hd::kMaxHeadMs + 1));
  start = 0;
  TEST_ASSERT_FALSE(hd::expired(start, true, 0));
  TEST_ASSERT_NOT_EQUAL(0, start);
}
}  // namespace

extern "C" void run_header_deadline_tests(void)
{
  RUN_TEST(test_trickled_head_expires);
  RUN_TEST(test_fast_head_is_left_alone);
  RUN_TEST(test_timeout_without_data_never_expires);
  RUN_TEST(test_cleared_start_begins_a_new_head);
  RUN_TEST(test_survives_millisecond_wrap_and_zero_clock);
}
