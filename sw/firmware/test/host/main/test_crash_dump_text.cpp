// CRASH-REP2: text fields read from a stored core dump may be unterminated or hold any byte.
#include <cstring>

#include "../../../main/include/crash_dump_text.hpp"
#include "unity.h"

namespace
{
void test_unterminated_source_stops_at_its_length(void)
{
  const char task[4] = {'p', 'o', 'l', 'l'};  // no NUL, as a corrupt TCB name would be
  char       out[16];
  memset(out, 'x', sizeof(out));
  crash_dump_text::copyPrintable(out, sizeof(out), task, sizeof(task));
  TEST_ASSERT_EQUAL_STRING("poll", out);
}

void test_truncates_to_capacity(void)
{
  char out[4];
  crash_dump_text::copyPrintable(out, sizeof(out), "LoadProhibited", 15);
  TEST_ASSERT_EQUAL_STRING("Loa", out);
}

void test_replaces_control_and_high_bytes(void)
{
  const char src[] = {'a', '\n', '"', static_cast<char>(0xff), '\x01', 'b', '\0', 'c'};
  char       out[16];
  crash_dump_text::copyPrintable(out, sizeof(out), src, sizeof(src));
  TEST_ASSERT_EQUAL_STRING("a \"??b", out);
}

void test_null_and_zero_capacity(void)
{
  char out[2] = {'x', 'x'};
  crash_dump_text::copyPrintable(out, 0, "abc", 3);
  TEST_ASSERT_EQUAL_CHAR('x', out[0]);
  crash_dump_text::copyPrintable(out, sizeof(out), nullptr, 3);
  TEST_ASSERT_EQUAL_STRING("", out);
  crash_dump_text::copyPrintable(nullptr, 4, "abc", 3);  // must not crash
}
}  // namespace

extern "C" void run_crash_dump_text_tests(void)
{
  RUN_TEST(test_unterminated_source_stops_at_its_length);
  RUN_TEST(test_truncates_to_capacity);
  RUN_TEST(test_replaces_control_and_high_bytes);
  RUN_TEST(test_null_and_zero_capacity);
}
