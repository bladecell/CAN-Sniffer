// FLASHDEF-2/3/4: storage roots (/sdcard, /defaults, /userdata), save-as target, DTC source order, and the shipped
// default_storage files. Pure logic: hostile paths in, no filesystem except the repo's own default_storage files.
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include "../../../main/include/settings_validation.hpp"
#include "../../../main/include/dtc_db.hpp"
#include "../../../main/include/http_parse.hpp"
#include "../../../main/include/storage_paths.hpp"
#include "input_limits.hpp"
#include "pid_json.hpp"
#include "unity.h"

namespace
{
namespace sp = storage_paths;
namespace sv = settings_validation;

void test_roots_accepted_and_rejected(void)
{
  TEST_ASSERT_TRUE(sp::valid("/sdcard/config/pid_def.json"));
  TEST_ASSERT_TRUE(sp::valid("/defaults/pid_def.json"));
  TEST_ASSERT_TRUE(sp::valid("/userdata/mine.json"));
  const char* bad[] = {nullptr, "", "/", "/defaults", "/defaults/", "/userdata", "/defaultsx/a", "/userdata2/a",
                       "/www/index.html", "/defaults/../userdata/a", "/userdata/../sdcard/a", "/defaults//a",
                       "defaults/a", "/etc/passwd", "/defaults/a\n", "/userdata/a?b"};
  for (const char* p : bad)
  {
    TEST_ASSERT_FALSE_MESSAGE(sp::valid(p), p == nullptr ? "null" : p);
  }
}

void test_root_classes(void)
{
  TEST_ASSERT_TRUE(sp::readOnly("/defaults/pid_def.json"));
  TEST_ASSERT_FALSE(sp::readOnly("/userdata/a.json"));
  TEST_ASSERT_FALSE(sp::readOnly("/sdcard/a.json"));
  TEST_ASSERT_FALSE(sp::readOnly("/defaults"));
  TEST_ASSERT_TRUE(sp::usesSdCard("/sdcard/a.json"));
  TEST_ASSERT_FALSE(sp::usesSdCard("/defaults/a.json"));
  TEST_ASSERT_FALSE(sp::usesSdCard("/userdata/a.json"));
}

void test_settings_validator_accepts_all_three_roots(void)
{
  TEST_ASSERT_TRUE(sv::sdPathValid("/defaults/pid_def.json"));
  TEST_ASSERT_TRUE(sv::sdPathValid("/userdata/pid_def.json"));
  TEST_ASSERT_TRUE(sv::sdPathValid("/userdata/" + std::string(245, 'a')));    // 255 total
  TEST_ASSERT_FALSE(sv::sdPathValid("/userdata/" + std::string(246, 'a')));   // 256
  TEST_ASSERT_FALSE(sv::sdPathValid("/defaults/" + std::string(246, 'a')));
  TEST_ASSERT_FALSE(sv::sdPathValid("/defaults/"));
  TEST_ASSERT_FALSE(sv::sdPathValid("/userdata/../sdcard/x"));
  TEST_ASSERT_FALSE(sv::sdPathValid("/default/x"));
  TEST_ASSERT_FALSE(sv::sdPathValid("/userdata/a\nb"));
  TEST_ASSERT_TRUE(sv::sdPathValid("/userdata/a..b"));
}

void test_save_as_name_derivation(void)
{
  char out[64];
  TEST_ASSERT_TRUE(sp::saveAsTarget("/defaults/pid_def.json", out, sizeof(out)));
  TEST_ASSERT_EQUAL_STRING("/userdata/pid_def.json", out);
  TEST_ASSERT_TRUE(sp::saveAsTarget("/defaults/obd2_standard.json", out, sizeof(out)));
  TEST_ASSERT_EQUAL_STRING("/userdata/obd2_standard.json", out);
  TEST_ASSERT_TRUE(sp::saveAsTarget("/defaults/sub/dir/x.json", out, sizeof(out)));  // basename only
  TEST_ASSERT_EQUAL_STRING("/userdata/x.json", out);
  TEST_ASSERT_TRUE(sp::saveAsTarget("/defaults/my pids!.json", out, sizeof(out)));  // unsafe characters become '_'
  TEST_ASSERT_EQUAL_STRING("/userdata/my_pids_.json", out);
  TEST_ASSERT_TRUE(sp::saveAsTarget("/defaults/dtcs.bin", out, sizeof(out)));  // always a .json file
  TEST_ASSERT_EQUAL_STRING("/userdata/dtcs.json", out);
  TEST_ASSERT_TRUE(sp::saveAsTarget("/defaults/\xC3\xA9.json", out, sizeof(out)));  // non-ASCII bytes
  TEST_ASSERT_EQUAL_STRING("/userdata/__.json", out);
  TEST_ASSERT_TRUE(sp::saveAsTarget("/defaults/.json", out, sizeof(out)));  // empty stem
  TEST_ASSERT_EQUAL_STRING("/userdata/pid_def.json", out);
}

void test_save_as_limits_and_refusals(void)
{
  char out[128];
  TEST_ASSERT_TRUE(sp::saveAsTarget(("/defaults/" + std::string(200, 'a') + ".json").c_str(), out, sizeof(out)));
  TEST_ASSERT_EQUAL_UINT32(strlen("/userdata/") + sp::kStemMax + strlen(".json"), strlen(out));  // stem truncated
  char small[12];
  TEST_ASSERT_FALSE(sp::saveAsTarget("/defaults/pid_def.json", small, sizeof(small)));
  TEST_ASSERT_EQUAL_CHAR('\0', small[0]);
  TEST_ASSERT_FALSE(sp::saveAsTarget("/defaults/pid_def.json", out, 0));
  TEST_ASSERT_FALSE(sp::saveAsTarget("/userdata/pid_def.json", out, sizeof(out)));  // writable: no save-as
  TEST_ASSERT_FALSE(sp::saveAsTarget("/sdcard/pid_def.json", out, sizeof(out)));
  TEST_ASSERT_FALSE(sp::saveAsTarget("/defaults/../x.json", out, sizeof(out)));
  TEST_ASSERT_FALSE(sp::saveAsTarget("/defaults/", out, sizeof(out)));
  TEST_ASSERT_FALSE(sp::saveAsTarget(nullptr, out, sizeof(out)));
  TEST_ASSERT_FALSE(sp::saveAsTarget("/defaults/a.json", nullptr, sizeof(out)));
  // The target is itself a valid writable config path.
  TEST_ASSERT_TRUE(sp::saveAsTarget("/defaults/x.json", out, sizeof(out)));
  TEST_ASSERT_TRUE(sv::sdPathValid(out));
  TEST_ASSERT_FALSE(sp::readOnly(out));
}

void test_dtc_source_order(void)
{
  const char* c[2] = {nullptr, nullptr};
  TEST_ASSERT_EQUAL_UINT32(2, sp::dtcCandidates("/sdcard/config/dtcs.bin", c));
  TEST_ASSERT_EQUAL_STRING("/sdcard/config/dtcs.bin", c[0]);
  TEST_ASSERT_EQUAL_STRING("/defaults/dtcs.bin", c[1]);
  TEST_ASSERT_EQUAL_UINT32(1, sp::dtcCandidates("/defaults/dtcs.bin", c));
  TEST_ASSERT_EQUAL_STRING("/defaults/dtcs.bin", c[0]);
  TEST_ASSERT_EQUAL_UINT32(2, sp::dtcCandidates("/userdata/dtcs.bin", c));
  TEST_ASSERT_EQUAL_STRING("/defaults/dtcs.bin", c[1]);
  // A configured path outside every root is never opened.
  TEST_ASSERT_EQUAL_UINT32(1, sp::dtcCandidates("/etc/passwd", c));
  TEST_ASSERT_EQUAL_STRING("/defaults/dtcs.bin", c[0]);
  TEST_ASSERT_EQUAL_UINT32(1, sp::dtcCandidates(nullptr, c));
  TEST_ASSERT_EQUAL_STRING("/defaults/dtcs.bin", c[0]);
}

void test_pid_default_path_is_flash(void)
{
  TEST_ASSERT_EQUAL_STRING("/defaults/pid_def.json", sp::kDefaultPidDef);
  TEST_ASSERT_TRUE(sp::valid(sp::kDefaultPidDef));
  TEST_ASSERT_TRUE(sp::readOnly(sp::kDefaultPidDef));
  TEST_ASSERT_FALSE(sp::usesSdCard(sp::kDefaultPidDef));  // loads with no SD card
}

void test_listable_names(void)
{
  TEST_ASSERT_TRUE(sp::listableName("pid_def.json"));
  TEST_ASSERT_TRUE(sp::listableName("My Pids.JSON"));
  TEST_ASSERT_TRUE(sp::listableName((std::string(64, 'b') + ".json").c_str()));  // 69 chars: kStemMax + ".json"
  const char* bad[] = {nullptr, "", ".json", "x.json.bak", "x.json.tmp", "x.bin", "dtcs.bin", "x.jso", "a/b.json",
                       "..json", "a\\b.json", "a\n.json", "a?.json", ".", ".."};
  for (const char* n : bad)
  {
    TEST_ASSERT_FALSE_MESSAGE(sp::listableName(n), n == nullptr ? "null" : n);
  }
  TEST_ASSERT_FALSE(sp::listableName((std::string(65, 'b') + ".json").c_str()));
}

void test_join_and_root_names(void)
{
  char out[96];
  TEST_ASSERT_TRUE(sp::joinPath("/userdata", "a.json", out, sizeof(out)));
  TEST_ASSERT_EQUAL_STRING("/userdata/a.json", out);
  TEST_ASSERT_FALSE(sp::joinPath("/userdata", "a.json", out, 16));  // needs 17
  TEST_ASSERT_EQUAL_CHAR('\0', out[0]);
  TEST_ASSERT_FALSE(sp::joinPath(nullptr, "a.json", out, sizeof(out)));
  TEST_ASSERT_FALSE(sp::joinPath("/userdata", nullptr, out, sizeof(out)));
  TEST_ASSERT_FALSE(sp::joinPath("/userdata", "a.json", out, 0));
  TEST_ASSERT_EQUAL_STRING("sdcard", sp::rootName("/sdcard/config/a.json"));
  TEST_ASSERT_EQUAL_STRING("defaults", sp::rootName("/defaults/a.json"));
  TEST_ASSERT_EQUAL_STRING("userdata", sp::rootName("/userdata/a.json"));
  TEST_ASSERT_NULL(sp::rootName("/www/a.json"));
  TEST_ASSERT_NULL(sp::rootName(nullptr));
}

std::string slurp(const char* name, bool& ok)
{
  const std::string path = std::string(DEFAULT_STORAGE_DIR) + "/" + name;
  FILE*             f    = fopen(path.c_str(), "rb");
  ok                     = f != nullptr;
  std::string text;
  if (f != nullptr)
  {
    char buf[1024];
    size_t n;
    while ((n = fread(buf, 1, sizeof(buf), f)) > 0)
    {
      text.append(buf, n);
    }
    fclose(f);
  }
  return text;
}

void test_shipped_pid_files_parse_and_fit(void)
{
  for (const char* name : {"pid_def.json", "obd2_standard.json"})
  {
    bool        ok   = false;
    std::string text = slurp(name, ok);
    TEST_ASSERT_TRUE_MESSAGE(ok, name);
    TEST_ASSERT_TRUE_MESSAGE(input_limits::pidFileSizeOk(text.size()), name);
    TEST_ASSERT_TRUE_MESSAGE(text.size() <= 64 * 1024, name);  // also fits one PUT /pid_def body
    cJSON* root = cJSON_Parse(text.c_str());
    TEST_ASSERT_NOT_NULL_MESSAGE(root, name);
    std::vector<PIDDefinitionData> defs;
    const pidjson::ParseResult parsed = pidjson::parse(root, defs);
    TEST_ASSERT_TRUE_MESSAGE(parsed.ok, parsed.ok ? name : parsed.reason);
    cJSON_Delete(root);
    TEST_ASSERT_TRUE_MESSAGE(defs.size() <= 256, name);
    if (std::string(name) == "pid_def.json")
    {
      // The six former core PIDs live only in this file.
      for (uint16_t pid : {0x04, 0x05, 0x0C, 0x0D, 0x0F, 0x10})
      {
        bool found = false;
        for (const auto& d : defs)
        {
          found = found || d.pid == pid;
        }
        TEST_ASSERT_TRUE_MESSAGE(found, "former core pid missing from default pid_def.json");
      }
    }
  }
}

void test_shipped_dtcs_bin_is_whole_sorted_records(void)
{
  bool        ok   = false;
  std::string data = slurp("dtcs.bin", ok);
  TEST_ASSERT_TRUE(ok);
  const dtc_db::Header h = dtc_db::check(reinterpret_cast<const uint8_t*>(data.data()), data.size() < 128 ? data.size() : 128, data.size());
  TEST_ASSERT_TRUE_MESSAGE(h.valid, h.reason);
  TEST_ASSERT_TRUE(h.count >= 3000);
  for (size_t i = 256; i < data.size(); i += 128)
  {
    TEST_ASSERT_TRUE(strncmp(data.data() + i - 128, data.data() + i, 5) < 0);  // binary search needs ascending codes
  }
  for (size_t i = 128; i < data.size(); i += 128)
  {
    TEST_ASSERT_TRUE(http_parse::isValidDtcCode(std::string(data.data() + i, 5).c_str()));
    TEST_ASSERT_EQUAL_INT(0, data[i + 5]);
  }
}
}  // namespace

extern "C" void run_storage_paths_tests(void)
{
  RUN_TEST(test_roots_accepted_and_rejected);
  RUN_TEST(test_root_classes);
  RUN_TEST(test_settings_validator_accepts_all_three_roots);
  RUN_TEST(test_save_as_name_derivation);
  RUN_TEST(test_save_as_limits_and_refusals);
  RUN_TEST(test_dtc_source_order);
  RUN_TEST(test_pid_default_path_is_flash);
  RUN_TEST(test_listable_names);
  RUN_TEST(test_join_and_root_names);
  RUN_TEST(test_shipped_pid_files_parse_and_fit);
  RUN_TEST(test_shipped_dtcs_bin_is_whole_sorted_records);
}
