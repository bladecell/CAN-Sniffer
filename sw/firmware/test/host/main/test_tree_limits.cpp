// P2.11 NB7 (M9): GET /sd_card/tree is bounded in depth and entry count, and the query that sets the bounds is strict.
#include <sys/stat.h>
#include <unistd.h>

#include <cstdio>
#include <cstring>
#include <initializer_list>
#include <string>

#include "../../../components/sd_card/include/tree_limits.hpp"
#include "../../../components/sd_card/include/tree_scan.hpp"
#include "../../../main/include/http_parse.hpp"
#include "unity.h"

namespace
{
using sd_tree::Budget;
using sd_tree::Limits;
using V = Budget::Verdict;

void test_defaults_are_valid_and_match_the_old_depth(void)
{
  Limits l;
  TEST_ASSERT_TRUE(l.valid());
  TEST_ASSERT_EQUAL_INT(5, l.depth);
  TEST_ASSERT_EQUAL_UINT32(256, l.limit);
  TEST_ASSERT_EQUAL_UINT32(0, l.offset);
}

void test_limits_validity(void)
{
  Limits l;
  l.depth = -1;
  TEST_ASSERT_FALSE(l.valid());
  l.depth = 6;
  TEST_ASSERT_FALSE(l.valid());
  l.depth = 0;
  TEST_ASSERT_TRUE(l.valid());
  l.limit = 0;
  TEST_ASSERT_FALSE(l.valid());
  l.limit = sd_tree::kMaxLimit + 1;
  TEST_ASSERT_FALSE(l.valid());
  l.limit = sd_tree::kMaxLimit;
  TEST_ASSERT_TRUE(l.valid());
}

void test_budget_takes_up_to_the_limit_then_stops(void)
{
  Limits l;
  l.limit = 3;
  Budget b(l);
  for (int i = 0; i < 3; i++)
  {
    TEST_ASSERT_EQUAL_INT(static_cast<int>(V::Take), static_cast<int>(b.next(0)));
  }
  TEST_ASSERT_FALSE(b.truncated());  // exactly full is not truncated until one more entry exists
  TEST_ASSERT_EQUAL_INT(static_cast<int>(V::Stop), static_cast<int>(b.next(0)));
  TEST_ASSERT_TRUE(b.truncated());
  TEST_ASSERT_EQUAL_UINT32(3, b.taken());
}

void test_budget_stop_is_sticky_for_every_level(void)
{
  Limits l;
  l.limit = 1;
  Budget b(l);
  TEST_ASSERT_EQUAL_INT(static_cast<int>(V::Take), static_cast<int>(b.next(2)));
  TEST_ASSERT_EQUAL_INT(static_cast<int>(V::Stop), static_cast<int>(b.next(2)));
  // parent directories keep asking while they unwind: they all get Stop and nothing is added
  for (int level : {0, 1, 2, 3})
  {
    TEST_ASSERT_EQUAL_INT(static_cast<int>(V::Stop), static_cast<int>(b.next(level)));
  }
  TEST_ASSERT_EQUAL_UINT32(1, b.taken());
}

void test_offset_skips_only_top_level_entries(void)
{
  Limits l;
  l.offset = 2;
  l.limit  = 10;
  Budget b(l);
  TEST_ASSERT_EQUAL_INT(static_cast<int>(V::Skip), static_cast<int>(b.next(0)));
  TEST_ASSERT_EQUAL_INT(static_cast<int>(V::Skip), static_cast<int>(b.next(0)));
  TEST_ASSERT_EQUAL_INT(static_cast<int>(V::Take), static_cast<int>(b.next(0)));
  TEST_ASSERT_EQUAL_INT(static_cast<int>(V::Take), static_cast<int>(b.next(1)));  // nested entries are never skipped
  TEST_ASSERT_EQUAL_UINT32(2, b.taken());
  TEST_ASSERT_FALSE(b.truncated());
}

void test_offset_does_not_count_toward_the_limit(void)
{
  Limits l;
  l.offset = 5;
  l.limit  = 2;
  Budget b(l);
  for (int i = 0; i < 5; i++)
  {
    TEST_ASSERT_EQUAL_INT(static_cast<int>(V::Skip), static_cast<int>(b.next(0)));
  }
  TEST_ASSERT_EQUAL_INT(static_cast<int>(V::Take), static_cast<int>(b.next(0)));
  TEST_ASSERT_EQUAL_INT(static_cast<int>(V::Take), static_cast<int>(b.next(0)));
  TEST_ASSERT_EQUAL_INT(static_cast<int>(V::Stop), static_cast<int>(b.next(0)));
}

void test_offset_past_the_end_is_an_empty_untruncated_listing(void)
{
  Limits l;
  l.offset = 100;
  Budget b(l);
  for (int i = 0; i < 3; i++)  // a directory with 3 entries
  {
    TEST_ASSERT_EQUAL_INT(static_cast<int>(V::Skip), static_cast<int>(b.next(0)));
  }
  TEST_ASSERT_EQUAL_UINT32(0, b.taken());
  TEST_ASSERT_FALSE(b.truncated());
}

void test_expansion_follows_depth(void)
{
  Limits l;
  l.depth = 0;
  TEST_ASSERT_FALSE(Budget(l).mayExpand(0));  // depth 0: the requested directory only
  l.depth = 1;
  TEST_ASSERT_TRUE(Budget(l).mayExpand(0));
  TEST_ASSERT_FALSE(Budget(l).mayExpand(1));
  l.depth = 5;
  TEST_ASSERT_TRUE(Budget(l).mayExpand(4));
  TEST_ASSERT_FALSE(Budget(l).mayExpand(5));
}

void test_unlisted_directory_marks_truncated(void)
{
  Budget b{Limits{}};
  TEST_ASSERT_FALSE(b.truncated());
  b.markTruncated();
  TEST_ASSERT_TRUE(b.truncated());
}

// ---- query parsing ----
using R = http_parse::Result;

int parse(const char* uri, Limits* l)
{
  return static_cast<int>(http_parse::treeLimits(uri, l));
}

void test_tree_query_defaults_when_absent(void)
{
  Limits l;
  TEST_ASSERT_EQUAL_INT(static_cast<int>(R::Ok), parse("/api/v1/sd_card/tree", &l));
  TEST_ASSERT_EQUAL_INT(5, l.depth);
  TEST_ASSERT_EQUAL_UINT32(256, l.limit);
  TEST_ASSERT_EQUAL_INT(static_cast<int>(R::Ok), parse("/api/v1/sd_card/tree/trips?", &l));
}

void test_tree_query_parses_each_key(void)
{
  Limits l;
  TEST_ASSERT_EQUAL_INT(static_cast<int>(R::Ok), parse("/t?depth=1&limit=50&offset=100", &l));
  TEST_ASSERT_EQUAL_INT(1, l.depth);
  TEST_ASSERT_EQUAL_UINT32(50, l.limit);
  TEST_ASSERT_EQUAL_UINT32(100, l.offset);
  Limits m;
  TEST_ASSERT_EQUAL_INT(static_cast<int>(R::Ok), parse("/t?limit=512", &m));
  TEST_ASSERT_EQUAL_INT(5, m.depth);  // others keep the defaults
  TEST_ASSERT_EQUAL_UINT32(512, m.limit);
  Limits z;
  TEST_ASSERT_EQUAL_INT(static_cast<int>(R::Ok), parse("/t?depth=0", &z));
  TEST_ASSERT_EQUAL_INT(0, z.depth);
  Limits y;
  TEST_ASSERT_EQUAL_INT(static_cast<int>(R::Ok), parse("/t?limit=007", &y));  // leading zeros are still decimal digits
  TEST_ASSERT_EQUAL_UINT32(7, y.limit);
}

void test_tree_query_rejects_hostile_values(void)
{
  const char* const bad[] = {"/t?depth=6",       "/t?depth=-1",      "/t?limit=0",         "/t?limit=513",
                             "/t?limit=99999999999", "/t?offset=100001", "/t?depth=",        "/t?depth",
                             "/t?depth=x",       "/t?depth=1x",      "/t?depth=+1",        "/t?depth=%31",
                             "/t?depth= 1",      "/t?limit=1.5",     "/t?depth=1&depth=2", "/t?foo=1",
                             "/t?depth=1&foo=1", "/t?limit=0x10"};
  for (const char* u : bad)
  {
    Limits l;
    l.depth = 3;
    TEST_ASSERT_EQUAL_INT_MESSAGE(static_cast<int>(R::InvalidArg), parse(u, &l), u);
    TEST_ASSERT_EQUAL_INT_MESSAGE(3, l.depth, u);  // untouched on error
  }
  TEST_ASSERT_EQUAL_INT(static_cast<int>(R::InvalidArg), static_cast<int>(http_parse::treeLimits("/t", nullptr)));
}

std::string makeDir()
{
  char tmpl[] = "/tmp/treescanXXXXXX";
  TEST_ASSERT_NOT_NULL(mkdtemp(tmpl));
  return tmpl;
}

void touch(const std::string& p)
{
  FILE* f = fopen(p.c_str(), "w");
  TEST_ASSERT_NOT_NULL(f);
  fclose(f);
}

// Runs the real scan over `root`. Just before stat-ing a path ending in `vanishing`, removes it, as a delete or a
// recorder rotation would between readdir and stat.
esp_err_t scanWithVanishing(const std::string& root, const char* vanishing, cJSON*& tree, int* removed)
{
  sd_tree::Budget budget{sd_tree::Limits{}};
  auto            absPath = [&](const char* rel, char* out, size_t size)
  {
    const int n = snprintf(out, size, "%s%s%s", root.c_str(), rel[0] == '/' ? "" : "/", rel);
    return (n > 0 && static_cast<size_t>(n) < size) ? ESP_OK : ESP_ERR_INVALID_ARG;
  };
  auto statFn = [&](const char* path, struct stat* st)
  {
    const size_t pl = strlen(path), vl = strlen(vanishing);
    if (pl >= vl && strcmp(path + pl - vl, vanishing) == 0 && *removed == 0)
    {
      TEST_ASSERT_TRUE(unlink(path) == 0 || rmdir(path) == 0);
      (*removed)++;
    }
    return stat(path, st);
  };
  return sd_tree::scanDirectory("", 0, budget, tree, absPath, statFn);
}

int childCount(cJSON* tree)
{
  return cJSON_GetArraySize(cJSON_GetObjectItem(tree, "children"));
}

void test_file_that_vanishes_before_stat_is_left_out_of_the_listing(void)
{
  const std::string root = makeDir();
  touch(root + "/keep.csv");
  touch(root + "/gone.csv");
  cJSON* tree    = nullptr;
  int    removed = 0;
  TEST_ASSERT_EQUAL_INT(ESP_OK, scanWithVanishing(root, "/gone.csv", tree, &removed));
  TEST_ASSERT_EQUAL_INT(1, removed);
  TEST_ASSERT_NOT_NULL(tree);
  TEST_ASSERT_EQUAL_INT(1, childCount(tree));
  cJSON_Delete(tree);
  unlink((root + "/keep.csv").c_str());
  rmdir(root.c_str());
}

void test_subdirectory_that_vanishes_before_stat_is_left_out_of_the_listing(void)
{
  const std::string root = makeDir();
  touch(root + "/keep.csv");
  TEST_ASSERT_EQUAL_INT(0, mkdir((root + "/gone").c_str(), 0700));
  cJSON* tree    = nullptr;
  int    removed = 0;
  TEST_ASSERT_EQUAL_INT(ESP_OK, scanWithVanishing(root, "/gone", tree, &removed));
  TEST_ASSERT_EQUAL_INT(1, removed);
  TEST_ASSERT_EQUAL_INT(1, childCount(tree));
  cJSON_Delete(tree);
  unlink((root + "/keep.csv").c_str());
  rmdir(root.c_str());
}

void test_nested_entry_that_vanishes_before_stat_is_left_out_of_the_listing(void)
{
  const std::string root = makeDir();
  TEST_ASSERT_EQUAL_INT(0, mkdir((root + "/d").c_str(), 0700));
  touch(root + "/d/keep.csv");
  touch(root + "/d/gone.csv");
  cJSON* tree    = nullptr;
  int    removed = 0;
  TEST_ASSERT_EQUAL_INT(ESP_OK, scanWithVanishing(root, "/d/gone.csv", tree, &removed));
  TEST_ASSERT_EQUAL_INT(1, removed);
  cJSON* d = cJSON_GetArrayItem(cJSON_GetObjectItem(tree, "children"), 0);
  TEST_ASSERT_EQUAL_INT(1, childCount(d));
  cJSON_Delete(tree);
  unlink((root + "/d/keep.csv").c_str());
  rmdir((root + "/d").c_str());
  rmdir(root.c_str());
}

void test_a_missing_requested_directory_is_still_not_found(void)
{
  cJSON*      tree = nullptr;
  int         removed = 1;
  const char* none    = "/nonexistent-treescan-root";
  TEST_ASSERT_EQUAL_INT(ESP_ERR_NOT_FOUND, scanWithVanishing(none, "/x", tree, &removed));
  TEST_ASSERT_NULL(tree);
}
}  // namespace

extern "C" void run_tree_limits_tests(void)
{
  RUN_TEST(test_defaults_are_valid_and_match_the_old_depth);
  RUN_TEST(test_limits_validity);
  RUN_TEST(test_budget_takes_up_to_the_limit_then_stops);
  RUN_TEST(test_budget_stop_is_sticky_for_every_level);
  RUN_TEST(test_offset_skips_only_top_level_entries);
  RUN_TEST(test_offset_does_not_count_toward_the_limit);
  RUN_TEST(test_offset_past_the_end_is_an_empty_untruncated_listing);
  RUN_TEST(test_expansion_follows_depth);
  RUN_TEST(test_unlisted_directory_marks_truncated);
  RUN_TEST(test_tree_query_defaults_when_absent);
  RUN_TEST(test_tree_query_parses_each_key);
  RUN_TEST(test_tree_query_rejects_hostile_values);
  RUN_TEST(test_file_that_vanishes_before_stat_is_left_out_of_the_listing);
  RUN_TEST(test_subdirectory_that_vanishes_before_stat_is_left_out_of_the_listing);
  RUN_TEST(test_nested_entry_that_vanishes_before_stat_is_left_out_of_the_listing);
  RUN_TEST(test_a_missing_requested_directory_is_still_not_found);
}
