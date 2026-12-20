// Robustness.16: a rename on the card is one rename(): it never replaces a destination and never leaves a duplicate.
#include <sys/stat.h>
#include <unistd.h>

#include <cstdio>
#include <cstdlib>
#include <string>

#include "../../../main/include/sd_move.hpp"
#include "unity.h"

namespace
{
using sd_move::Status;

std::string makeDir()
{
  char tmpl[] = "/tmp/sdmoveXXXXXX";
  TEST_ASSERT_NOT_NULL(mkdtemp(tmpl));
  return tmpl;
}

void put(const std::string& p, const char* text)
{
  FILE* f = fopen(p.c_str(), "w");
  TEST_ASSERT_NOT_NULL(f);
  fputs(text, f);
  fclose(f);
}

std::string get(const std::string& p)
{
  FILE* f = fopen(p.c_str(), "r");
  if (f == nullptr) return "<missing>";
  char   buf[64] = {};
  size_t n       = fread(buf, 1, sizeof(buf) - 1, f);
  fclose(f);
  return std::string(buf, n);
}

void cleanup(const std::string& d)
{
  const std::string cmd = "rm -rf " + d;
  TEST_ASSERT_EQUAL_INT(0, system(cmd.c_str()));
}

const auto kFree = [](const char*) { return false; };

void test_success_renames_without_a_duplicate(void)
{
  const std::string d = makeDir();
  put(d + "/a.csv", "data");
  TEST_ASSERT_EQUAL(Status::Ok, sd_move::run((d + "/a.csv").c_str(), (d + "/b.csv").c_str(), kFree));
  TEST_ASSERT_EQUAL_STRING("data", get(d + "/b.csv").c_str());
  TEST_ASSERT_EQUAL_STRING("<missing>", get(d + "/a.csv").c_str());
  cleanup(d);
}

void test_existing_destination_is_refused_and_kept(void)
{
  const std::string d = makeDir();
  put(d + "/a.csv", "mine");
  put(d + "/b.csv", "theirs");
  TEST_ASSERT_EQUAL(Status::Exists, sd_move::run((d + "/a.csv").c_str(), (d + "/b.csv").c_str(), kFree));
  TEST_ASSERT_EQUAL_STRING("theirs", get(d + "/b.csv").c_str());
  TEST_ASSERT_EQUAL_STRING("mine", get(d + "/a.csv").c_str());
  cleanup(d);
}

void test_in_use_source_or_destination_is_refused(void)
{
  const std::string d = makeDir();
  put(d + "/a.csv", "x");
  const std::string busy = d + "/a.csv";
  const auto        hit  = [&](const char* p) { return in_use_guard::hits(p, busy.c_str()); };
  TEST_ASSERT_EQUAL(Status::InUse, sd_move::run((d + "/a.csv").c_str(), (d + "/b.csv").c_str(), hit));
  put(d + "/c.csv", "y");
  TEST_ASSERT_EQUAL(Status::InUse, sd_move::run((d + "/c.csv").c_str(), (d + "/a.csv").c_str(), hit));
  TEST_ASSERT_EQUAL_STRING("x", get(d + "/a.csv").c_str());
  TEST_ASSERT_EQUAL_STRING("y", get(d + "/c.csv").c_str());
  cleanup(d);
}

void test_missing_source_is_not_found(void)
{
  const std::string d = makeDir();
  TEST_ASSERT_EQUAL(Status::NotFound, sd_move::run((d + "/none").c_str(), (d + "/b").c_str(), kFree));
  cleanup(d);
}

void test_directory_source_is_refused(void)
{
  const std::string d = makeDir();
  TEST_ASSERT_EQUAL_INT(0, mkdir((d + "/sub").c_str(), 0700));
  TEST_ASSERT_EQUAL(Status::NotAFile, sd_move::run((d + "/sub").c_str(), (d + "/b").c_str(), kFree));
  cleanup(d);
}

void test_same_file_any_case_is_refused(void)
{
  const std::string d = makeDir();
  put(d + "/a.csv", "x");
  TEST_ASSERT_EQUAL(Status::SameFile, sd_move::run((d + "/a.csv").c_str(), (d + "/a.csv").c_str(), kFree));
  TEST_ASSERT_EQUAL(Status::SameFile, sd_move::run("/sdcard/a.csv", "/sdcard/A.CSV", kFree));
  cleanup(d);
}

void test_missing_destination_directory(void)
{
  const std::string d = makeDir();
  put(d + "/a.csv", "x");
  TEST_ASSERT_EQUAL(Status::NoParent, sd_move::run((d + "/a.csv").c_str(), (d + "/nodir/b.csv").c_str(), kFree));
  TEST_ASSERT_EQUAL_STRING("x", get(d + "/a.csv").c_str());
  cleanup(d);
}
}  // namespace

extern "C" void run_sd_move_tests(void)
{
  RUN_TEST(test_success_renames_without_a_duplicate);
  RUN_TEST(test_existing_destination_is_refused_and_kept);
  RUN_TEST(test_in_use_source_or_destination_is_refused);
  RUN_TEST(test_missing_source_is_not_found);
  RUN_TEST(test_directory_source_is_refused);
  RUN_TEST(test_same_file_any_case_is_refused);
  RUN_TEST(test_missing_destination_directory);
}
