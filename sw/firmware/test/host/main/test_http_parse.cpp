// P2.13a: TEST-1. Hostile-input parsers behind the SD REST routes and the DTC query string.
#include <cstring>
#include <initializer_list>
#include <string>

#include "../../../components/sd_card/include/sd_path.hpp"
#include "../../../main/include/http_parse.hpp"
#include "unity.h"

namespace
{
using http_parse::Result;

void test_valid_relative_accepts_normal_paths(void)
{
  TEST_ASSERT_TRUE(sd_path::validRelative("/a/b.csv", false));
  TEST_ASSERT_TRUE(sd_path::validRelative("a/b", false));
  TEST_ASSERT_TRUE(sd_path::validRelative("/logs/", false));
  TEST_ASSERT_TRUE(sd_path::validRelative("/..a/.b/a..", false));
  TEST_ASSERT_TRUE(sd_path::validRelative("/my file (1).csv", false));
}

void test_valid_relative_root_only_when_allowed(void)
{
  TEST_ASSERT_TRUE(sd_path::validRelative("", true));
  TEST_ASSERT_TRUE(sd_path::validRelative("/", true));
  TEST_ASSERT_FALSE(sd_path::validRelative("", false));
  TEST_ASSERT_FALSE(sd_path::validRelative("/", false));
  TEST_ASSERT_FALSE(sd_path::validRelative(nullptr, true));
}

void test_absolute_file_joins_mount_and_relative(void)
{
  char out[32];
  TEST_ASSERT_TRUE(sd_path::absoluteFile("/sdcard", "/config/a.json", out, sizeof(out)));
  TEST_ASSERT_EQUAL_STRING("/sdcard/config/a.json", out);
  TEST_ASSERT_TRUE(sd_path::absoluteFile("/sdcard", "a.json", out, sizeof(out)));
  TEST_ASSERT_EQUAL_STRING("/sdcard/a.json", out);
}

void test_absolute_file_rejects_hostile_and_directories(void)
{
  char        out[32];
  const char* bad[] = {"", "/", "/a/", "/..", "/a/../b", "../a", "//a", "/a\\b", "/sdcard/../x", "/a?b"};
  for (const char* p : bad)
  {
    out[0] = 'x';
    TEST_ASSERT_FALSE_MESSAGE(sd_path::absoluteFile("/sdcard", p, out, sizeof(out)), p);
    TEST_ASSERT_EQUAL_CHAR('\0', out[0]);
  }
  TEST_ASSERT_FALSE(sd_path::absoluteFile("/sdcard", nullptr, out, sizeof(out)));
  TEST_ASSERT_FALSE(sd_path::absoluteFile("/sdcard", "/a", out, 0));
}

void test_absolute_file_never_truncates(void)
{
  char out[16];  // "/sdcard/" is 8, so 7 chars of path fit with the NUL
  TEST_ASSERT_TRUE(sd_path::absoluteFile("/sdcard", "/abcdefg", out, sizeof(out)));
  TEST_ASSERT_EQUAL_STRING("/sdcard/abcdefg", out);
  TEST_ASSERT_FALSE(sd_path::absoluteFile("/sdcard", "/abcdefgh", out, sizeof(out)));
  TEST_ASSERT_EQUAL_CHAR('\0', out[0]);
}

void test_absolute_path_preserves_root_and_directory_slash(void)
{
  char out[16];
  for (const char* path : {"", "/"})
  {
    TEST_ASSERT_TRUE(sd_path::absolutePath("/sdcard", path, out, sizeof(out)) == sd_path::JoinResult::Ok);
    TEST_ASSERT_EQUAL_STRING("/sdcard", out);
  }
  for (const char* path : {"logs/", "/logs/"})
  {
    TEST_ASSERT_TRUE(sd_path::absolutePath("/sdcard", path, out, sizeof(out)) == sd_path::JoinResult::Ok);
    TEST_ASSERT_EQUAL_STRING("/sdcard/logs/", out);
  }
}

void test_absolute_path_distinguishes_invalid_argument_and_short_buffer(void)
{
  char out[10];
  TEST_ASSERT_TRUE(sd_path::absolutePath("/sdcard", nullptr, out, sizeof(out)) == sd_path::JoinResult::InvalidArg);
  TEST_ASSERT_TRUE(sd_path::absolutePath(nullptr, "a", out, sizeof(out)) == sd_path::JoinResult::InvalidArg);
  TEST_ASSERT_TRUE(sd_path::absolutePath("/sdcard", "a", nullptr, sizeof(out)) == sd_path::JoinResult::InvalidArg);
  TEST_ASSERT_TRUE(sd_path::absolutePath("/sdcard", "a", out, 0) == sd_path::JoinResult::InvalidArg);
  TEST_ASSERT_TRUE(sd_path::absolutePath("/sdcard", "a", out, sizeof(out)) == sd_path::JoinResult::Ok);
  TEST_ASSERT_EQUAL_STRING("/sdcard/a", out);
  TEST_ASSERT_TRUE(sd_path::absolutePath("/sdcard", "ab", out, sizeof(out)) == sd_path::JoinResult::TooLong);
  TEST_ASSERT_EQUAL_CHAR('\0', out[0]);
}

void test_valid_relative_rejects_hostile(void)
{
  const char* bad[] = {"/..",      "/../x",   "/a/../b", "/a/..",  "/.",     "/a/./b", "//a",     "/a//b",
                       "/a//",     "/a\\b",   "/a?b",    "/a#b",   "/a\"b",  "/a\tb",  "/a\nb",   "/a\x7f",
                       "/a/\x01",  "../a",    "./a",     "/a/../../etc/passwd"};
  for (const char* p : bad)
  {
    TEST_ASSERT_FALSE_MESSAGE(sd_path::validRelative(p, true), p);
  }
}

void test_is_under_uses_component_boundary(void)
{
  TEST_ASSERT_TRUE(sd_path::isUnder("/sdcard", "/sdcard"));
  TEST_ASSERT_TRUE(sd_path::isUnder("/sdcard/a/b", "/sdcard"));
  TEST_ASSERT_TRUE(sd_path::isUnder("/sdcard/", "/sdcard"));
  TEST_ASSERT_FALSE(sd_path::isUnder("/sdcard2/a", "/sdcard"));
  TEST_ASSERT_FALSE(sd_path::isUnder("/sdcardx", "/sdcard"));
  TEST_ASSERT_FALSE(sd_path::isUnder("/sdcard/../etc", "/sdcard"));
  TEST_ASSERT_FALSE(sd_path::isUnder("/sdcard//a", "/sdcard"));
  TEST_ASSERT_FALSE(sd_path::isUnder("/sd", "/sdcard"));
  TEST_ASSERT_FALSE(sd_path::isUnder(nullptr, "/sdcard"));
  TEST_ASSERT_FALSE(sd_path::isUnder("/sdcard", nullptr));
}

Result rest(const char* uri, char* out, size_t n, bool root = false)
{
  return http_parse::sdRestPath(uri, "/api/v1/sd_card/file", out, n, root);
}

void test_rest_path_decodes(void)
{
  char out[64];
  TEST_ASSERT_EQUAL(Result::Ok, rest("/api/v1/sd_card/file/logs/a%20b.csv", out, sizeof(out)));
  TEST_ASSERT_EQUAL_STRING("/logs/a b.csv", out);
  TEST_ASSERT_EQUAL(Result::Ok, rest("/api/v1/sd_card/file/x?download=1", out, sizeof(out)));
  TEST_ASSERT_EQUAL_STRING("/x", out);
  TEST_ASSERT_EQUAL(Result::Ok, rest("/api/v1/sd_card/file/%41%62", out, sizeof(out)));
  TEST_ASSERT_EQUAL_STRING("/Ab", out);
}

void test_rest_path_root_rules(void)
{
  char out[16];
  TEST_ASSERT_EQUAL(Result::Ok, rest("/api/v1/sd_card/file", out, sizeof(out), true));
  TEST_ASSERT_EQUAL(Result::Ok, rest("/api/v1/sd_card/file/", out, sizeof(out), true));
  TEST_ASSERT_EQUAL(Result::Ok, rest("/api/v1/sd_card/file?x=1", out, sizeof(out), true));
  TEST_ASSERT_EQUAL(Result::InvalidArg, rest("/api/v1/sd_card/file", out, sizeof(out), false));
  TEST_ASSERT_EQUAL(Result::InvalidArg, rest("/api/v1/sd_card/file/", out, sizeof(out), false));
}

void test_rest_path_rejects_hostile(void)
{
  char out[64];
  const char* bad[] = {
      "/api/v1/sd_card/filex/a",             // route boundary
      "/api/v1/other/a",                     // wrong route
      "/api/v1/sd_card/file/%2e%2e/etc",     // decodes to a ".." component
      "/api/v1/sd_card/file/%2E%2E",
      "/api/v1/sd_card/file/a/../b",
      "/api/v1/sd_card/file/a%2Fb",          // encoded separator
      "/api/v1/sd_card/file/a%2fb",
      "/api/v1/sd_card/file/a%5Cb",          // encoded backslash
      "/api/v1/sd_card/file/a\\b",
      "/api/v1/sd_card/file/a%3Fb",          // encoded '?'
      "/api/v1/sd_card/file/a%23b",          // encoded '#'
      "/api/v1/sd_card/file/a#b",
      "/api/v1/sd_card/file/a?x=1#frag",     // fragment after query
      "/api/v1/sd_card/file/a%00b",          // NUL
      "/api/v1/sd_card/file/a%0Ab",          // control byte
      "/api/v1/sd_card/file/a%7Fb",
      "/api/v1/sd_card/file/a%",             // truncated escapes
      "/api/v1/sd_card/file/a%2",
      "/api/v1/sd_card/file/a%zz",
      "/api/v1/sd_card/file/a%2g",
      "/api/v1/sd_card/file//a",
      "/api/v1/sd_card/file/a//b",
      "/api/v1/sd_card/file/%22",            // '"'
  };
  for (const char* uri : bad)
  {
    TEST_ASSERT_EQUAL_MESSAGE(static_cast<int>(Result::InvalidArg), static_cast<int>(rest(uri, out, sizeof(out), true)), uri);
  }
}

void test_rest_path_buffer_bounds(void)
{
  char out[8];
  // "/abcdefg" needs 9 bytes with NUL: one too many for out[8].
  TEST_ASSERT_EQUAL(Result::NoMem, rest("/api/v1/sd_card/file/abcdefg", out, sizeof(out)));
  TEST_ASSERT_EQUAL(Result::Ok, rest("/api/v1/sd_card/file/abcdef", out, sizeof(out)));
  TEST_ASSERT_EQUAL_STRING("/abcdef", out);
  char one[1];
  TEST_ASSERT_EQUAL(Result::NoMem, rest("/api/v1/sd_card/file/a", one, 1));
  TEST_ASSERT_EQUAL(Result::InvalidArg, http_parse::sdRestPath(nullptr, "/r", out, sizeof(out), true));
  TEST_ASSERT_EQUAL(Result::InvalidArg, http_parse::sdRestPath("/r", "/r", out, 0, true));
  // Long input must not overrun a canary.
  char buf[16];
  std::memset(buf, 0x5a, sizeof(buf));
  const std::string longUri = "/api/v1/sd_card/file/" + std::string(500, 'a');
  TEST_ASSERT_EQUAL(Result::NoMem, rest(longUri.c_str(), buf, 8));
  TEST_ASSERT_EQUAL_HEX8(0x5a, buf[8]);
}

void test_strict_int(void)
{
  int v = 0;
  TEST_ASSERT_EQUAL(Result::Ok, http_parse::strictInt("-12", &v));
  TEST_ASSERT_EQUAL_INT(-12, v);
  const char* bad[] = {"", "1x", " 1x", "1 ", "99999999999999999999", "2147483648", "-2147483649", "abc", "0x10 "};
  for (const char* b : bad)
  {
    TEST_ASSERT_EQUAL_MESSAGE(static_cast<int>(Result::InvalidArg), static_cast<int>(http_parse::strictInt(b, &v)), b);
  }
  TEST_ASSERT_EQUAL(Result::Ok, http_parse::strictInt("2147483647", &v));
  TEST_ASSERT_EQUAL_INT(2147483647, v);
}

void test_path_int(void)
{
  int v = 0;
  TEST_ASSERT_EQUAL(Result::Ok, http_parse::pathInt("/api/v1/pid_def/12", "/api/v1/pid_def/", &v));
  TEST_ASSERT_EQUAL_INT(12, v);
  TEST_ASSERT_EQUAL(Result::Ok, http_parse::pathInt("/api/v1/pid_def/12?x=1", "/api/v1/pid_def/", &v));
  TEST_ASSERT_EQUAL(Result::InvalidArg, http_parse::pathInt("/api/v1/pid_def/", "/api/v1/pid_def/", &v));
  TEST_ASSERT_EQUAL(Result::InvalidArg, http_parse::pathInt("/api/v1/pid_def/?a", "/api/v1/pid_def/", &v));
  TEST_ASSERT_EQUAL(Result::InvalidArg, http_parse::pathInt("/api/v1/pid_def/1/2", "/api/v1/pid_def/", &v));
  TEST_ASSERT_EQUAL(Result::InvalidArg, http_parse::pathInt("/api/v1/pid_def/x", "/api/v1/pid_def/", &v));
  TEST_ASSERT_EQUAL(Result::InvalidArg, http_parse::pathInt("/api/v1/pid_def/99999999999", "/api/v1/pid_def/", &v));
  TEST_ASSERT_EQUAL(Result::InvalidArg, http_parse::pathInt("/api/v2/pid_def/1", "/api/v1/pid_def/", &v));
}

void test_strict_bool(void)
{
  bool v = false;
  for (const char* t : {"true", "TRUE", "True", "1"})
  {
    v = false;
    TEST_ASSERT_EQUAL_INT_MESSAGE(static_cast<int>(http_parse::Result::Ok), static_cast<int>(http_parse::strictBool(t, &v)), t);
    TEST_ASSERT_TRUE_MESSAGE(v, t);
  }
  for (const char* t : {"false", "FALSE", "0"})
  {
    v = true;
    TEST_ASSERT_EQUAL_INT_MESSAGE(static_cast<int>(http_parse::Result::Ok), static_cast<int>(http_parse::strictBool(t, &v)), t);
    TEST_ASSERT_FALSE_MESSAGE(v, t);
  }
  // Garbage used to read as false and stop polling.
  for (const char* t : {"banana", "yes", "no", "", "2", "-1", "10", " 1", "1 ", "truee", "on", "t"})
  {
    v = true;
    TEST_ASSERT_EQUAL_INT_MESSAGE(static_cast<int>(http_parse::Result::InvalidArg), static_cast<int>(http_parse::strictBool(t, &v)), t);
    TEST_ASSERT_TRUE_MESSAGE(v, t);  // untouched on error
  }
  TEST_ASSERT_EQUAL_INT(static_cast<int>(http_parse::Result::InvalidArg), static_cast<int>(http_parse::strictBool(nullptr, &v)));
  TEST_ASSERT_EQUAL_INT(static_cast<int>(http_parse::Result::InvalidArg), static_cast<int>(http_parse::strictBool("1", nullptr)));
}

void test_query_keys(void)
{
  const char* const keys[] = {"mode", "codes"};
  unsigned          p      = 99;
  using R                  = http_parse::Result;
  TEST_ASSERT_EQUAL_INT(static_cast<int>(R::Ok), static_cast<int>(http_parse::queryKeys("/api/v1/dtc", keys, 2, &p)));
  TEST_ASSERT_EQUAL_UINT(0, p);
  TEST_ASSERT_EQUAL_INT(static_cast<int>(R::Ok), static_cast<int>(http_parse::queryKeys("/api/v1/dtc?", keys, 2, &p)));
  TEST_ASSERT_EQUAL_UINT(0, p);
  TEST_ASSERT_EQUAL_INT(static_cast<int>(R::Ok), static_cast<int>(http_parse::queryKeys("/x?mode=3", keys, 2, &p)));
  TEST_ASSERT_EQUAL_UINT(1, p);
  TEST_ASSERT_EQUAL_INT(static_cast<int>(R::Ok), static_cast<int>(http_parse::queryKeys("/x?codes=P0301,P0420", keys, 2, &p)));
  TEST_ASSERT_EQUAL_UINT(2, p);
  TEST_ASSERT_EQUAL_INT(static_cast<int>(R::Ok), static_cast<int>(http_parse::queryKeys("/x?codes=P0301&mode=3", keys, 2, &p)));
  TEST_ASSERT_EQUAL_UINT(3, p);  // both present: the caller decides that is ambiguous
  TEST_ASSERT_EQUAL_INT(static_cast<int>(R::Ok), static_cast<int>(http_parse::queryKeys("/x?mode", keys, 2, &p)));
  TEST_ASSERT_EQUAL_UINT(1, p);

  // docs/api.md used to say any other key gives 400; the code ignored them.
  const char* const bad[] = {"/x?codes=P0301&foo=1", "/x?foo=1", "/x?mode=3&mode=7", "/x?=3", "/x?&", "/x?mode=3&",
                             "/x?mod=3", "/x?modes=3", "/x?MODE=3", "/x?mode=3&&codes=P0301", "/x?%6dode=3"};
  for (const char* u : bad)
  {
    TEST_ASSERT_EQUAL_INT_MESSAGE(static_cast<int>(R::InvalidArg), static_cast<int>(http_parse::queryKeys(u, keys, 2, &p)), u);
  }
  TEST_ASSERT_EQUAL_INT(static_cast<int>(R::InvalidArg), static_cast<int>(http_parse::queryKeys(nullptr, keys, 2, &p)));
  TEST_ASSERT_EQUAL_INT(static_cast<int>(R::InvalidArg), static_cast<int>(http_parse::queryKeys("/x", keys, 9, &p)));
}

void test_dtc_percent_decode(void)
{
  char out[16];
  TEST_ASSERT_TRUE(http_parse::percentDecodeDtcCodes("P0100%2CP0200", out, sizeof(out)));
  TEST_ASSERT_EQUAL_STRING("P0100,P0200", out);
  TEST_ASSERT_TRUE(http_parse::percentDecodeDtcCodes("%2c%2C", out, sizeof(out)));
  TEST_ASSERT_EQUAL_STRING(",,", out);
  TEST_ASSERT_FALSE(http_parse::percentDecodeDtcCodes("P01%", out, sizeof(out)));
  TEST_ASSERT_FALSE(http_parse::percentDecodeDtcCodes("P01%2", out, sizeof(out)));
  TEST_ASSERT_FALSE(http_parse::percentDecodeDtcCodes("P01%zz", out, sizeof(out)));
  TEST_ASSERT_FALSE(http_parse::percentDecodeDtcCodes("P01%00", out, sizeof(out)));
  TEST_ASSERT_FALSE(http_parse::percentDecodeDtcCodes(nullptr, out, sizeof(out)));
  TEST_ASSERT_FALSE(http_parse::percentDecodeDtcCodes("P", out, 0));
  char tiny[4];
  TEST_ASSERT_FALSE(http_parse::percentDecodeDtcCodes("P010", tiny, sizeof(tiny)));
  TEST_ASSERT_TRUE(http_parse::percentDecodeDtcCodes("P01", tiny, sizeof(tiny)));
}

void test_dtc_code_list(void)
{
  char        scratch[64];
  const char* ptrs[3];
  size_t      n = 99;
  TEST_ASSERT_EQUAL(Result::Ok, http_parse::dtcCodeList("P0100,U0200%2CB0300", scratch, sizeof(scratch), ptrs, 3, &n));
  TEST_ASSERT_EQUAL_size_t(3, n);
  TEST_ASSERT_EQUAL_STRING("P0100", ptrs[0]);
  TEST_ASSERT_EQUAL_STRING("U0200", ptrs[1]);
  TEST_ASSERT_EQUAL_STRING("B0300", ptrs[2]);

  TEST_ASSERT_EQUAL(Result::InvalidSize, http_parse::dtcCodeList("A,B,C,D", scratch, sizeof(scratch), ptrs, 3, &n));
  TEST_ASSERT_EQUAL(Result::InvalidArg, http_parse::dtcCodeList("", scratch, sizeof(scratch), ptrs, 3, &n));
  // Empty leading/middle tokens are split as-is; the caller's isValidDtcCode (length 5) rejects them.
  TEST_ASSERT_EQUAL(Result::Ok, http_parse::dtcCodeList(",P0100", scratch, sizeof(scratch), ptrs, 3, &n));
  TEST_ASSERT_FALSE(http_parse::isValidDtcCode(ptrs[0]));
  TEST_ASSERT_EQUAL(Result::InvalidArg, http_parse::dtcCodeList("P0100,", scratch, sizeof(scratch), ptrs, 3, &n));
  TEST_ASSERT_EQUAL(Result::Ok, http_parse::dtcCodeList("P0100,,P0200", scratch, sizeof(scratch), ptrs, 3, &n));
  TEST_ASSERT_FALSE(http_parse::isValidDtcCode(ptrs[1]));
  TEST_ASSERT_EQUAL(Result::InvalidArg, http_parse::dtcCodeList("P01%", scratch, sizeof(scratch), ptrs, 3, &n));
  TEST_ASSERT_EQUAL(Result::InvalidArg, http_parse::dtcCodeList("P0100,P0200", scratch, 5, ptrs, 3, &n));
  TEST_ASSERT_EQUAL(Result::InvalidSize, http_parse::dtcCodeList("A", scratch, sizeof(scratch), ptrs, 0, &n));
  TEST_ASSERT_EQUAL_size_t(0, n);
}

void test_dtc_code_validity(void)
{
  TEST_ASSERT_TRUE(http_parse::isValidDtcCode("P0100"));
  TEST_ASSERT_TRUE(http_parse::isValidDtcCode("U3FFF"));
  TEST_ASSERT_TRUE(http_parse::isValidDtcCode("B1A2C"));
  TEST_ASSERT_TRUE(http_parse::isValidDtcCode("C0000"));
  const char* bad[] = {"",      "P010",  "P01000", "X0100", "p0100", "P4100", "P0g00", "P01a0", "P 100", "P0100\n", "P01\0" "0", "%50100"};
  for (const char* b : bad)
  {
    TEST_ASSERT_FALSE_MESSAGE(http_parse::isValidDtcCode(b), b);
  }
  TEST_ASSERT_FALSE(http_parse::isValidDtcCode(nullptr));
}
}  // namespace

extern "C" void run_http_parse_tests(void)
{
  RUN_TEST(test_valid_relative_accepts_normal_paths);
  RUN_TEST(test_valid_relative_root_only_when_allowed);
  RUN_TEST(test_valid_relative_rejects_hostile);
  RUN_TEST(test_is_under_uses_component_boundary);
  RUN_TEST(test_rest_path_decodes);
  RUN_TEST(test_rest_path_root_rules);
  RUN_TEST(test_rest_path_rejects_hostile);
  RUN_TEST(test_rest_path_buffer_bounds);
  RUN_TEST(test_strict_int);
  RUN_TEST(test_path_int);
  RUN_TEST(test_strict_bool);
  RUN_TEST(test_absolute_file_joins_mount_and_relative);
  RUN_TEST(test_absolute_file_rejects_hostile_and_directories);
  RUN_TEST(test_absolute_file_never_truncates);
  RUN_TEST(test_absolute_path_preserves_root_and_directory_slash);
  RUN_TEST(test_absolute_path_distinguishes_invalid_argument_and_short_buffer);
  RUN_TEST(test_query_keys);
  RUN_TEST(test_dtc_percent_decode);
  RUN_TEST(test_dtc_code_list);
  RUN_TEST(test_dtc_code_validity);
}
