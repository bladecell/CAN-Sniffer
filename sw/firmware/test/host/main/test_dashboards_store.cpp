// DASH-FLASH.1: the dashboards layout document on flash with an optional SD override. Real files in temp directories.
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

#include <sys/stat.h>
#include <unistd.h>

#include "../../../main/include/dashboards_store.hpp"
#include "../../../main/include/pid_file_store.hpp"
#include "../../../main/include/settings_patch.hpp"
#include "unity.h"

namespace
{
namespace ds = dashboards_store;

struct Fixture
{
  std::string root;
  std::string flash;  // stands in for /userdata/ui/dashboards.json (its directory does not exist yet)
  std::string sd;     // stands in for /sdcard/config/dashboards.json
  Fixture()
  {
    char tmpl[] = "/tmp/dashfsXXXXXX";
    TEST_ASSERT_NOT_NULL(mkdtemp(tmpl));
    root  = tmpl;
    flash = root + "/userdata/ui/dashboards.json";
    sd    = root + "/sdcard/dashboards.json";
    TEST_ASSERT_EQUAL_INT(0, mkdir((root + "/userdata").c_str(), 0700));
    TEST_ASSERT_EQUAL_INT(0, mkdir((root + "/sdcard").c_str(), 0700));
  }
  ~Fixture()
  {
    const std::string cmd = "rm -rf " + root;
    (void)system(cmd.c_str());
  }
};

ds::Status put(const std::string& path, const std::string& body, size_t freeBytes = 1u << 20)
{
  auto file = stored_file::flashFile();
  TEST_ASSERT_EQUAL(ESP_OK, file.enter(path.c_str(), stored_file::Medium::Flash));
  return ds::put(SingleFlight::Guard(ds::flight()), file, path.c_str(), body.data(), body.size(), freeBytes);
}

ds::Status openRead(const char* path, stored_file::FlashFile& file, size_t& size)
{
  if (path == nullptr) { return ds::Status::NotFound; }
  const auto status = file.enterRead(path, stored_file::Medium::Flash);
  return status == ESP_OK ? ds::openRead(file, size) : ds::Status::Busy;
}

template <class Available>
ds::Status openFirst(const SingleFlight::Guard& slot, const char* const* paths, size_t n, Available available,
                     stored_file::FlashFile& file, size_t& size, const char*& served)
{
  return ds::openFirst(slot, paths, n, [&](const char* path) {
    if (!available(path))
    {
      file.reset();
      return ds::Status::NotFound;
    }
    return openRead(path, file, size);
  }, served);
}

std::string slurp(const std::string& p)
{
  FILE* f = fopen(p.c_str(), "rb");
  if (f == nullptr) return "<missing>";
  std::string s;
  char        b[256];
  size_t      n;
  while ((n = fread(b, 1, sizeof b, f)) > 0) s.append(b, n);
  fclose(f);
  return s;
}

#define ASSERT_STATUS(want, got) TEST_ASSERT_EQUAL_INT(static_cast<int>(want), static_cast<int>(got))

void test_setting_accepts_the_flash_default_or_an_sd_json_file(void)
{
  TEST_ASSERT_EQUAL_STRING("/userdata/ui/dashboards.json", storage_paths::kDefaultDashboards);
  TEST_ASSERT_TRUE(ds::settingValid("/userdata/ui/dashboards.json"));
  TEST_ASSERT_TRUE(ds::settingValid("/sdcard/config/dashboards.json"));
  TEST_ASSERT_TRUE(ds::settingValid("/sdcard/my.JSON"));
  TEST_ASSERT_TRUE(ds::settingValid("/sdcard/" + std::string(242, 'a') + ".json"));  // 255 bytes
  TEST_ASSERT_FALSE(ds::settingValid("/sdcard/" + std::string(243, 'a') + ".json"));  // 256 bytes
  TEST_ASSERT_FALSE(ds::settingValid(""));
  TEST_ASSERT_FALSE(ds::settingValid("/userdata/other.json"));
  TEST_ASSERT_FALSE(ds::settingValid("/userdata/ui/dashboards.json/"));
  TEST_ASSERT_FALSE(ds::settingValid("/defaults/dashboards.json"));
  TEST_ASSERT_FALSE(ds::settingValid("/sdcard/dash.txt"));
  TEST_ASSERT_FALSE(ds::settingValid("/sdcard/.json"));
  TEST_ASSERT_FALSE(ds::settingValid("/sdcard/../userdata/x.json"));
  TEST_ASSERT_FALSE(ds::settingValid("/sdcard/a/../x.json"));
  TEST_ASSERT_FALSE(ds::settingValid("/sdcard/a\nb.json"));
  TEST_ASSERT_FALSE(ds::settingValid("/etc/x.json"));
  TEST_ASSERT_FALSE(ds::settingValid("sdcard/x.json"));
  // Read per request, so a change needs no reboot.
  TEST_ASSERT_FALSE(settings_patch::systemKeyNeedsRestart("dashboards_path"));
}

void test_write_creates_the_directory_then_replaces_byte_exact(void)
{
  Fixture f;
  const std::string a = "{ \"version\": 1, \"dashboards\": [] }\n";
  ASSERT_STATUS(ds::Status::Created, put(f.flash, a));
  TEST_ASSERT_EQUAL_STRING(a.c_str(), slurp(f.flash).c_str());
  const std::string b = "{\"version\":2}";
  ASSERT_STATUS(ds::Status::Ok, put(f.flash, b));
  TEST_ASSERT_EQUAL_STRING(b.c_str(), slurp(f.flash).c_str());
  TEST_ASSERT_EQUAL_INT(-1, access((f.flash + ".tmp").c_str(), F_OK));
  TEST_ASSERT_EQUAL_INT(-1, access((f.flash + ".bak").c_str(), F_OK));
}

void test_bodies_that_are_not_one_json_object_are_rejected_and_keep_the_old_file(void)
{
  Fixture f;
  ASSERT_STATUS(ds::Status::Created, put(f.flash, "{\"keep\":true}"));
  const char* bad[] = {"", "   ", "{", "[]", "[{}]", "\"x\"", "42", "null", "true", "{} {}", "{}x", "{\"a\":}", "{\"a\":1,}"};
  for (const char* b : bad)
  {
    ASSERT_STATUS(ds::Status::BadBody, put(f.flash, b));
  }
  const std::string withNul("{}\0{}", 5);
  ASSERT_STATUS(ds::Status::BadBody, put(f.flash, withNul));
  auto file = stored_file::flashFile();
  TEST_ASSERT_EQUAL(ESP_OK, file.enter(f.flash.c_str(), stored_file::Medium::Flash));
  ASSERT_STATUS(ds::Status::BadBody, ds::put(SingleFlight::Guard(ds::flight()), file, f.flash.c_str(), nullptr, 0, 1u << 20));
  file.reset();
  TEST_ASSERT_EQUAL_STRING("{\"keep\":true}", slurp(f.flash).c_str());
  ASSERT_STATUS(ds::Status::Ok, put(f.flash, " {}\r\n\t"));  // surrounding whitespace is fine
  TEST_ASSERT_EQUAL_INT(400, ds::describe(ds::Status::BadBody).http);
  TEST_ASSERT_EQUAL_STRING("BAD_BODY", ds::describe(ds::Status::BadBody).code);
}

void test_oversize_body_is_rejected(void)
{
  Fixture f;
  std::string big = "{\"x\":\"" + std::string(ds::kBodyMax, 'a') + "\"}";
  ASSERT_STATUS(ds::Status::TooLarge, put(f.flash, big));
  TEST_ASSERT_EQUAL_STRING("<missing>", slurp(f.flash).c_str());
  std::string exact = "{\"x\":\"" + std::string(ds::kBodyMax - 8, 'a') + "\"}";
  TEST_ASSERT_EQUAL_size_t(ds::kBodyMax, exact.size());
  ASSERT_STATUS(ds::Status::Created, put(f.flash, exact));
  TEST_ASSERT_EQUAL_INT(413, ds::describe(ds::Status::TooLarge).http);
}

void test_store_keeps_flash_headroom(void)
{
  Fixture f;
  const std::string body = "{\"a\":1}";
  ASSERT_STATUS(ds::Status::StoreFull, put(f.flash, body, body.size() + ds::kSpaceHeadroom - 1));
  ASSERT_STATUS(ds::Status::StoreFull, put(f.flash, body, 0));
  TEST_ASSERT_EQUAL_STRING("<missing>", slurp(f.flash).c_str());
  ASSERT_STATUS(ds::Status::Created, put(f.flash, body, body.size() + ds::kSpaceHeadroom));
  TEST_ASSERT_EQUAL_INT(409, ds::describe(ds::Status::StoreFull).http);
  TEST_ASSERT_EQUAL_STRING("STORE_FULL", ds::describe(ds::Status::StoreFull).code);
}

struct FakeWriteFile
{
  esp_err_t result = ESP_OK;
  stored_file::Medium medium = stored_file::Medium::ReadOnly;
  uint32_t wait = 0;

  esp_err_t enter(const char*, stored_file::Medium selected, uint32_t timeout)
  {
    medium = selected;
    wait = timeout;
    return result;
  }
};

void test_dashboard_quota_classification_is_independent_of_sd_admission(void)
{
  FakeWriteFile file;
  unsigned quotaReads = 0;
  const auto quota = [&](size_t& bytes) {
    ++quotaReads;
    bytes = 4096;
    return true;
  };
  const auto legacy = ds::prepareWrite(file, "/sdcard/./dashboards.json", 7, quota);
  ASSERT_STATUS(ds::Status::Ok, legacy.status);
  TEST_ASSERT_EQUAL(ESP_OK, legacy.sdError);
  TEST_ASSERT_EQUAL_size_t(4096, legacy.freeBytes);
  TEST_ASSERT_EQUAL_UINT(1, quotaReads);
  TEST_ASSERT_EQUAL(static_cast<int>(stored_file::Medium::Sd), static_cast<int>(file.medium));
  TEST_ASSERT_EQUAL_UINT32(7, file.wait);

  const auto sd = ds::prepareWrite(file, "/sdcard/dashboards.json", 7, quota);
  ASSERT_STATUS(ds::Status::Ok, sd.status);
  TEST_ASSERT_EQUAL_size_t(SIZE_MAX, sd.freeBytes);
  TEST_ASSERT_EQUAL_UINT(1, quotaReads);

  const auto flash = ds::prepareWrite(file, storage_paths::kDefaultDashboards, 7, quota);
  ASSERT_STATUS(ds::Status::Ok, flash.status);
  TEST_ASSERT_EQUAL_size_t(4096, flash.freeBytes);
  TEST_ASSERT_EQUAL_UINT(2, quotaReads);
  TEST_ASSERT_EQUAL(static_cast<int>(stored_file::Medium::Flash), static_cast<int>(file.medium));
}

void test_sd_refusal_takes_precedence_over_the_legacy_quota(void)
{
  FakeWriteFile file;
  unsigned quotaReads = 0;
  const auto quota = [&](size_t&) {
    ++quotaReads;
    return false;
  };
  for (const auto error : {ESP_ERR_TIMEOUT, ESP_ERR_INVALID_STATE})
  {
    file.result = error;
    const auto target = ds::prepareWrite(file, "/sdcard/./dashboards.json", 7, quota);
    TEST_ASSERT_EQUAL(error, target.sdError);
    TEST_ASSERT_EQUAL_UINT(0, quotaReads);
    TEST_ASSERT_EQUAL(static_cast<int>(stored_file::Medium::Sd), static_cast<int>(file.medium));
  }
  file.result = ESP_OK;
  const auto admitted = ds::prepareWrite(file, "/sdcard/./dashboards.json", 7, quota);
  ASSERT_STATUS(ds::Status::IoError, admitted.status);
  TEST_ASSERT_EQUAL(ESP_OK, admitted.sdError);
  TEST_ASSERT_EQUAL_UINT(1, quotaReads);
}

void test_write_into_a_directory_or_missing_root_is_an_error(void)
{
  Fixture f;
  TEST_ASSERT_EQUAL_INT(0, mkdir((f.root + "/userdata/ui").c_str(), 0700));
  TEST_ASSERT_EQUAL_INT(0, mkdir(f.flash.c_str(), 0700));
  ASSERT_STATUS(ds::Status::IoError, put(f.flash, "{}"));
  ASSERT_STATUS(ds::Status::IoError, put(f.root + "/gone/deeper/dashboards.json", "{}"));
}

void test_read_missing_regular_and_oversize(void)
{
  Fixture f;
  auto    fp   = stored_file::flashFile();
  size_t  size = 0;
  ASSERT_STATUS(ds::Status::NotFound, openRead(f.flash.c_str(), fp, size));
  TEST_ASSERT_NULL(fp.get());
  fp.reset();
  ASSERT_STATUS(ds::Status::Created, put(f.flash, "{\"v\":1}"));
  ASSERT_STATUS(ds::Status::Ok, openRead(f.flash.c_str(), fp, size));
  TEST_ASSERT_NOT_NULL(fp.get());
  TEST_ASSERT_EQUAL_size_t(7, size);
  fp.reset();

  FILE* w = fopen(f.flash.c_str(), "w");
  TEST_ASSERT_EQUAL_INT(0, ftruncate(fileno(w), static_cast<off_t>(ds::kBodyMax + 1)));
  fclose(w);
  ASSERT_STATUS(ds::Status::TooLarge, openRead(f.flash.c_str(), fp, size));
  TEST_ASSERT_NULL(fp.get());
  ASSERT_STATUS(ds::Status::NotFound, openRead(f.root.c_str(), fp, size));  // a directory
  ASSERT_STATUS(ds::Status::NotFound, openRead(nullptr, fp, size));
}

void test_read_recovers_an_interrupted_write(void)
{
  Fixture f;
  ASSERT_STATUS(ds::Status::Created, put(f.flash, "{\"v\":1}"));
  TEST_ASSERT_EQUAL_INT(0, rename(f.flash.c_str(), (f.flash + ".bak").c_str()));
  auto   fp   = stored_file::flashFile();
  size_t size = 0;
  ASSERT_STATUS(ds::Status::Ok, openRead(f.flash.c_str(), fp, size));
  fp.reset();
}

void test_candidates_put_the_sd_override_first(void)
{
  const char* out[2] = {};
  TEST_ASSERT_EQUAL_size_t(1, ds::candidates("/userdata/ui/dashboards.json", out));
  TEST_ASSERT_EQUAL_STRING("/userdata/ui/dashboards.json", out[0]);
  TEST_ASSERT_EQUAL_size_t(2, ds::candidates("/sdcard/config/dashboards.json", out));
  TEST_ASSERT_EQUAL_STRING("/sdcard/config/dashboards.json", out[0]);
  TEST_ASSERT_EQUAL_STRING("/userdata/ui/dashboards.json", out[1]);
  TEST_ASSERT_EQUAL_size_t(1, ds::candidates("/etc/passwd", out));
  TEST_ASSERT_EQUAL_STRING("/userdata/ui/dashboards.json", out[0]);
  TEST_ASSERT_EQUAL_size_t(1, ds::candidates(nullptr, out));
}

void test_open_first_falls_back_to_flash_when_the_sd_file_is_unavailable(void)
{
  Fixture     f;
  const char* paths[2] = {f.sd.c_str(), f.flash.c_str()};
  auto        fp       = stored_file::flashFile();
  size_t      size     = 0;
  const char* served   = nullptr;
  auto        all      = [](const char*) { return true; };

  ASSERT_STATUS(ds::Status::NotFound, openFirst(SingleFlight::Guard(ds::flight()), paths, 2, all, fp, size, served));  // nothing anywhere
  TEST_ASSERT_NULL(fp.get());
  fp.reset();

  ASSERT_STATUS(ds::Status::Created, put(f.flash, "{\"on\":\"flash\"}"));
  ASSERT_STATUS(ds::Status::Ok, openFirst(SingleFlight::Guard(ds::flight()), paths, 2, all, fp, size, served));  // SD file missing
  TEST_ASSERT_EQUAL_STRING(f.flash.c_str(), served);
  fp.reset();

  ASSERT_STATUS(ds::Status::Created, put(f.sd, "{\"on\":\"sd\"}"));
  ASSERT_STATUS(ds::Status::Ok, openFirst(SingleFlight::Guard(ds::flight()), paths, 2, all, fp, size, served));
  TEST_ASSERT_EQUAL_STRING(f.sd.c_str(), served);
  fp.reset();

  const std::string sdPath = f.sd;
  auto noCard = [&](const char* p) { return sdPath != p; };  // card not mounted
  ASSERT_STATUS(ds::Status::Ok, openFirst(SingleFlight::Guard(ds::flight()), paths, 2, noCard, fp, size, served));
  TEST_ASSERT_EQUAL_STRING(f.flash.c_str(), served);
  fp.reset();

  auto none = [](const char*) { return false; };
  ASSERT_STATUS(ds::Status::NotFound, openFirst(SingleFlight::Guard(ds::flight()), paths, 2, none, fp, size, served));
  TEST_ASSERT_NULL(fp.get());
}

void test_pid_file_listing_does_not_see_the_ui_folder(void)
{
  Fixture f;
  ASSERT_STATUS(ds::Status::Created, put(f.flash, "{}"));
  TEST_ASSERT_FALSE(storage_paths::listableName("ui"));
  TEST_ASSERT_EQUAL_size_t(0, pid_file_store::countFiles((f.root + "/userdata").c_str(), 48));
}
void test_sd_file_that_exists_but_is_unusable_is_an_error_not_a_fallback(void)
{
  Fixture     f;
  const char* paths[2] = {f.sd.c_str(), f.flash.c_str()};
  auto        fp       = stored_file::flashFile();
  size_t      size     = 0;
  const char* served   = nullptr;
  auto        all      = [](const char*) { return true; };
  ASSERT_STATUS(ds::Status::Created, put(f.flash, "{\"on\":\"flash\"}"));
  FILE* w = fopen(f.sd.c_str(), "w");
  TEST_ASSERT_EQUAL_INT(0, ftruncate(fileno(w), static_cast<off_t>(ds::kBodyMax + 1)));
  fclose(w);
  // Serving flash here would let the next PUT silently overwrite the SD file.
  ASSERT_STATUS(ds::Status::TooLarge, openFirst(SingleFlight::Guard(ds::flight()), paths, 2, all, fp, size, served));
  TEST_ASSERT_NULL(fp.get());
  TEST_ASSERT_NULL(served);
}

void test_reads_and_writes_wait_for_a_save_in_progress(void)
{
  Fixture f;
  ASSERT_STATUS(ds::Status::Created, put(f.flash, "{\"v\":1}"));
  // A PUT stopped between its two renames: only the old copy as .bak and the new one as .tmp.
  TEST_ASSERT_EQUAL_INT(0, rename(f.flash.c_str(), (f.flash + ".bak").c_str()));
  FILE* t = fopen((f.flash + ".tmp").c_str(), "w");
  fputs("{\"v\":2}", t);
  fclose(t);

  SingleFlight::Guard save(ds::flight());  // that PUT still holds the slot
  TEST_ASSERT_TRUE(save.held());
  const char* paths[1] = {f.flash.c_str()};
  auto        fp       = stored_file::flashFile();
  size_t      size     = 0;
  const char* served   = nullptr;
  ASSERT_STATUS(ds::Status::Busy, openFirst(SingleFlight::Guard(ds::flight()), paths, 1, [](const char*) { return true; }, fp, size, served));
  TEST_ASSERT_NULL(fp.get());
  TEST_ASSERT_EQUAL_INT(-1, access(f.flash.c_str(), F_OK));  // recover() did not run under the writer
  TEST_ASSERT_EQUAL_INT(0, access((f.flash + ".bak").c_str(), F_OK));
  ASSERT_STATUS(ds::Status::Busy, put(f.flash, "{}"));
  TEST_ASSERT_EQUAL_INT(503, ds::describe(ds::Status::Busy).http);
  TEST_ASSERT_EQUAL_STRING("BUSY", ds::describe(ds::Status::Busy).code);
}
}  // namespace

extern "C" void run_dashboards_store_tests(void)
{
  RUN_TEST(test_setting_accepts_the_flash_default_or_an_sd_json_file);
  RUN_TEST(test_write_creates_the_directory_then_replaces_byte_exact);
  RUN_TEST(test_bodies_that_are_not_one_json_object_are_rejected_and_keep_the_old_file);
  RUN_TEST(test_oversize_body_is_rejected);
  RUN_TEST(test_store_keeps_flash_headroom);
  RUN_TEST(test_dashboard_quota_classification_is_independent_of_sd_admission);
  RUN_TEST(test_sd_refusal_takes_precedence_over_the_legacy_quota);
  RUN_TEST(test_write_into_a_directory_or_missing_root_is_an_error);
  RUN_TEST(test_read_missing_regular_and_oversize);
  RUN_TEST(test_read_recovers_an_interrupted_write);
  RUN_TEST(test_candidates_put_the_sd_override_first);
  RUN_TEST(test_open_first_falls_back_to_flash_when_the_sd_file_is_unavailable);
  RUN_TEST(test_pid_file_listing_does_not_see_the_ui_folder);
  RUN_TEST(test_sd_file_that_exists_but_is_unusable_is_an_error_not_a_fallback);
  RUN_TEST(test_reads_and_writes_wait_for_a_save_in_progress);
}
