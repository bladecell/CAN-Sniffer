#include "stored_file.hpp"
#include "unity.h"

#include <cstdlib>
#include <string>
#include <fcntl.h>

namespace
{
namespace store = stored_file;

struct FakeClock
{
  int64_t* now;
  int64_t step = 0;
  int64_t operator()() const
  {
    const auto value = *now;
    *now += step;
    return value;
  }
};

struct FakeCard
{
  struct Operation
  {
    FakeCard* card;
    esp_err_t error;
    ~Operation()
    {
      if (card != nullptr)
      {
        if (card->observedFd >= 0)
        {
          card->wasClosedAtRelease = fcntl(card->observedFd, F_GETFD) == -1 && errno == EBADF;
        }
        card->held = false;
      }
    }
    Operation(FakeCard* card, esp_err_t error) : card(card), error(error) {}
    Operation(Operation&& other) noexcept : card(std::exchange(other.card, nullptr)), error(other.error) {}
    esp_err_t status() const { return error; }
  };
  esp_err_t admission = ESP_OK;
  esp_err_t reported = ESP_FAIL;
  uint32_t wait = 0;
  int reports = 0;
  bool held = false;
  bool reportedWhileHeld = false;
  int observedFd = -1;
  bool wasClosedAtRelease = false;

  Operation acquire_operation(uint32_t ticks, bool)
  {
    wait = ticks;
    held = admission == ESP_OK;
    return {held ? this : nullptr, admission};
  }
  void report_io(esp_err_t result)
  {
    ++reports;
    reported = result;
    reportedWhileHeld = held;
  }
};

void test_medium_follows_vfs_mount_not_domain_path_policy()
{
  TEST_ASSERT_EQUAL(static_cast<int>(store::Medium::Sd), static_cast<int>(store::mediumFor("/sdcard//config/./file")));
  TEST_ASSERT_EQUAL(static_cast<int>(store::Medium::ReadOnly), static_cast<int>(store::mediumFor("/defaults/file")));
  TEST_ASSERT_EQUAL(static_cast<int>(store::Medium::Flash), static_cast<int>(store::mediumFor("/userdata/sdcard/file")));
}

void test_medium_agrees_with_storage_path_classifiers()
{
  const char* paths[] = {"", "relative/file", "sdcard/file", "/", "/sdcard", "/sdcard/", "/sdcard/a", "/sdcard//a/./b",
                         "/sdcardx", "/sdcardx/a", "/sdcard../a", "/sdcard/../userdata/a", "/sdcard/a\n", "/defaults",
                         "/defaults/", "/defaults/pid_def.json", "/defaultsx/a", "/userdata", "/userdata/ui/d.json",
                         "/userdata/sdcard/a", "/other/sdcard/a", "/SDCARD/a"};
  for (const char* p : paths)
  {
    if (storage_paths::usesSdCard(p)) { TEST_ASSERT_EQUAL_MESSAGE(static_cast<int>(store::Medium::Sd), static_cast<int>(store::mediumFor(p)), p); }
    if (storage_paths::readOnly(p)) { TEST_ASSERT_EQUAL_MESSAGE(static_cast<int>(store::Medium::ReadOnly), static_cast<int>(store::mediumFor(p)), p); }
    if (storage_paths::rootName(p) != nullptr && !storage_paths::usesSdCard(p) && !storage_paths::readOnly(p))
    {
      TEST_ASSERT_EQUAL_MESSAGE(static_cast<int>(store::Medium::Flash), static_cast<int>(store::mediumFor(p)), p);
    }
  }
  TEST_ASSERT_EQUAL(static_cast<int>(store::Medium::Flash), static_cast<int>(store::mediumFor(nullptr)));
  TEST_ASSERT_EQUAL(static_cast<int>(store::Medium::Flash), static_cast<int>(store::mediumFor("/sdcardx/a")));
  TEST_ASSERT_EQUAL(static_cast<int>(store::Medium::Sd), static_cast<int>(store::mediumFor("/sdcard")));
}

void test_card_admission_and_transfer_timeout_are_distinct()
{
  char dir[] = "/tmp/stored-file-XXXXXX";
  TEST_ASSERT_NOT_NULL(mkdtemp(dir));
  const std::string path = std::string(dir) + "/file";
  FakeCard card;
  int64_t now = 0;
  store::File<FakeCard, FakeClock> file{card, {&now, sd_health::kOpDeadlineUs}};
  card.admission = ESP_ERR_TIMEOUT;
  TEST_ASSERT_EQUAL(ESP_ERR_TIMEOUT, file.enter(path.c_str(), store::Medium::Sd, 13));
  TEST_ASSERT_EQUAL_UINT32(13, card.wait);
  TEST_ASSERT_EQUAL(0, card.reports);
  card.admission = ESP_ERR_INVALID_STATE;
  TEST_ASSERT_EQUAL(ESP_ERR_INVALID_STATE, file.enter(path.c_str(), store::Medium::Sd, 13));
  TEST_ASSERT_EQUAL(0, card.reports);
  card.admission = ESP_OK;
  TEST_ASSERT_EQUAL(ESP_OK, file.enter(path.c_str(), store::Medium::Sd, 13));
  TEST_ASSERT_EQUAL(ESP_ERR_TIMEOUT, file.replace("new", 3, true));
  TEST_ASSERT_EQUAL(ESP_ERR_TIMEOUT, card.reported);
  TEST_ASSERT_EQUAL(1, card.reports);
  TEST_ASSERT_TRUE(card.reportedWhileHeld);
  file.reset();
  TEST_ASSERT_FALSE(card.held);
  TEST_ASSERT_EQUAL(-1, access(path.c_str(), F_OK));
  TEST_ASSERT_EQUAL(0, rmdir(dir));
}

void test_flash_recovery_is_shared_and_excludes_replacement_through_close()
{
  char dir[] = "/tmp/stored-file-XXXXXX";
  TEST_ASSERT_NOT_NULL(mkdtemp(dir));
  const std::string path = std::string(dir) + "/file";
  const std::string alias = std::string(dir) + "//./file";
  const std::string backup = path + ".bak";
  auto reader = store::flashFile();
  auto writer = store::flashFile();
  TEST_ASSERT_EQUAL(ESP_OK, writer.enter(path.c_str(), store::Medium::Flash));
  TEST_ASSERT_EQUAL(ESP_OK, writer.replace("old", 3));
  TEST_ASSERT_EQUAL(0, rename(path.c_str(), backup.c_str()));
  TEST_ASSERT_EQUAL(ESP_ERR_INVALID_STATE, reader.enterRead(alias.c_str(), store::Medium::Flash));
  TEST_ASSERT_EQUAL(-1, access(path.c_str(), F_OK));
  writer.reset();

  TEST_ASSERT_EQUAL(ESP_OK, reader.enterRead(alias.c_str(), store::Medium::Flash));
  TEST_ASSERT_EQUAL(0, reader.openRead());
  char data[3] = {};
  TEST_ASSERT_EQUAL(ESP_OK, reader.readExact(data, sizeof(data)));
  TEST_ASSERT_EQUAL_MEMORY("old", data, sizeof(data));
  TEST_ASSERT_EQUAL(ESP_ERR_INVALID_STATE, writer.enter(path.c_str(), store::Medium::Flash));
  const std::string other = std::string(dir) + "/unrelated";
  TEST_ASSERT_EQUAL(ESP_OK, writer.enter(other.c_str(), store::Medium::Flash));
  const int fd = fileno(reader.get());
  reader.reset();
  TEST_ASSERT_EQUAL(-1, fcntl(fd, F_GETFD));
  TEST_ASSERT_EQUAL(ESP_OK, writer.enter(path.c_str(), store::Medium::Flash));
  TEST_ASSERT_EQUAL(ESP_OK, writer.replace("new", 3));
  TEST_ASSERT_EQUAL(0, unlink(path.c_str()));
  TEST_ASSERT_EQUAL(0, rmdir(dir));
}

void test_copy_times_out_after_one_chunk_and_closes_before_returning_the_lease()
{
  char dir[] = "/tmp/stored-file-XXXXXX";
  TEST_ASSERT_NOT_NULL(mkdtemp(dir));
  const std::string from = std::string(dir) + "/from";
  const std::string to = std::string(dir) + "/to";
  const std::string payload(4096, 'n');
  {
    auto seed = store::flashFile();
    TEST_ASSERT_EQUAL(ESP_OK, seed.enter(from.c_str(), store::Medium::Flash));
    TEST_ASSERT_EQUAL(ESP_OK, seed.replace(payload.data(), payload.size()));
    TEST_ASSERT_EQUAL(ESP_OK, seed.enter(to.c_str(), store::Medium::Flash));
    TEST_ASSERT_EQUAL(ESP_OK, seed.replace("old", 3));
  }
  FakeCard card;
  int64_t now = 0;
  {
    store::File<FakeCard, FakeClock> file{card, {&now, sd_health::kOpDeadlineUs / 3}};
    TEST_ASSERT_EQUAL(ESP_OK, file.enter(to.c_str(), store::Medium::Sd, 13));
    TEST_ASSERT_EQUAL(ESP_ERR_TIMEOUT, file.copy(from.c_str()));
    TEST_ASSERT_EQUAL(ESP_ERR_TIMEOUT, card.reported);
    TEST_ASSERT_EQUAL(-1, access((to + ".tmp").c_str(), F_OK));
    TEST_ASSERT_EQUAL(0, file.openRead());
    char data[3] = {};
    TEST_ASSERT_EQUAL(ESP_OK, file.readExact(data, sizeof(data)));
    TEST_ASSERT_EQUAL_MEMORY("old", data, sizeof(data));
    card.observedFd = fileno(file.get());
  }
  TEST_ASSERT_TRUE(card.wasClosedAtRelease);
  TEST_ASSERT_FALSE(card.held);
  card.observedFd = -1;
  {
    store::File<FakeCard, FakeClock> file{card, {&now}};
    TEST_ASSERT_EQUAL(ESP_OK, file.enter(to.c_str(), store::Medium::Sd, 13));
    TEST_ASSERT_EQUAL(ESP_OK, file.copy(from.c_str()));
    TEST_ASSERT_EQUAL(ESP_OK, card.reported);
    TEST_ASSERT_EQUAL(2, card.reports);
    struct stat st;
    TEST_ASSERT_EQUAL(0, file.stat(st));
    TEST_ASSERT_EQUAL_size_t(payload.size(), static_cast<size_t>(st.st_size));
  }
  TEST_ASSERT_EQUAL(0, unlink(from.c_str()));
  TEST_ASSERT_EQUAL(0, unlink(to.c_str()));
  TEST_ASSERT_EQUAL(0, rmdir(dir));
}

void test_flat_listing_holds_one_sd_lease_and_stops_when_asked()
{
  using File = store::File<FakeCard, FakeClock>;
  char dir[] = "/tmp/stored-file-XXXXXX";
  TEST_ASSERT_NOT_NULL(mkdtemp(dir));
  const std::string child = std::string(dir) + "/child";
  TEST_ASSERT_EQUAL(0, mkdir(child.c_str(), 0700));
  FakeCard card;
  int visits = 0;
  const auto visit = [&](const char* name) {
    TEST_ASSERT_TRUE(card.held);
    if (strcmp(name, "child") != 0) { return true; }
    ++visits;
    return false;
  };
  card.admission = ESP_ERR_TIMEOUT;
  TEST_ASSERT_EQUAL(ESP_ERR_TIMEOUT, File::list(card, dir, store::Medium::Sd, 13, visit));
  TEST_ASSERT_EQUAL(0, visits);
  TEST_ASSERT_EQUAL(0, card.reports);
  card.admission = ESP_OK;
  TEST_ASSERT_EQUAL(ESP_OK, File::list(card, dir, store::Medium::Sd, 13, visit));
  TEST_ASSERT_EQUAL(1, visits);
  TEST_ASSERT_FALSE(card.held);
  TEST_ASSERT_EQUAL(0, rmdir(child.c_str()));
  TEST_ASSERT_EQUAL(0, rmdir(dir));
}
}

extern "C" void run_stored_file_tests(void)
{
  RUN_TEST(test_card_admission_and_transfer_timeout_are_distinct);
  RUN_TEST(test_medium_follows_vfs_mount_not_domain_path_policy);
  RUN_TEST(test_medium_agrees_with_storage_path_classifiers);
  RUN_TEST(test_flash_recovery_is_shared_and_excludes_replacement_through_close);
  RUN_TEST(test_copy_times_out_after_one_chunk_and_closes_before_returning_the_lease);
  RUN_TEST(test_flat_listing_holds_one_sd_lease_and_stops_when_asked);
}
