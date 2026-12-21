// CFG-FILES.1: read, write and delete of PID files under /userdata. Real files in temp directories, hostile names and bodies.
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

#include <sys/stat.h>
#include <unistd.h>

#include "../../../main/include/pid_file_store.hpp"
#include "unity.h"

namespace
{
namespace pfs = pid_file_store;

const char* kOnePid =
    "[{\"id\":2015,\"mode\":1,\"pid\":12,\"length\":2,\"name\":\"RPM\",\"unit\":\"rpm\",\"desc\":\"\","
    "\"formula\":\"(A*256+B)/4\",\"minV\":0,\"maxV\":8000,\"priority\":1,\"interval\":100,\"color\":1,\"icon\":\"\"}]";

struct Fixture
{
  std::string root;
  std::string defaults;
  std::string userdata;
  pfs::Dirs   dirs;
  Fixture()
  {
    char tmpl[] = "/tmp/pidfsXXXXXX";
    TEST_ASSERT_NOT_NULL(mkdtemp(tmpl));
    root     = tmpl;
    defaults = root + "/defaults";
    userdata = root + "/userdata";
    TEST_ASSERT_EQUAL_INT(0, mkdir(defaults.c_str(), 0700));
    TEST_ASSERT_EQUAL_INT(0, mkdir(userdata.c_str(), 0700));
    dirs.defaults = defaults.c_str();
    dirs.userdata = userdata.c_str();
  }
  ~Fixture()
  {
    const std::string cmd = "rm -rf " + root;
    (void)system(cmd.c_str());
  }
};

pfs::Ref ref(const char* rest)
{
  pfs::Ref r;
  TEST_ASSERT_TRUE_MESSAGE(pfs::parseRest(rest, r), rest);
  return r;
}

pfs::Status putText(Fixture& f, const char* rest, const char* text, size_t freeBytes = 1u << 20)
{
  cJSON* j = cJSON_Parse(text);
  TEST_ASSERT_NOT_NULL(j);
  const char* reason = nullptr;
  int         http   = 0;
  size_t      count  = 0;
  const pfs::Status s = pfs::put(f.dirs, ref(rest), j, freeBytes, &reason, &http, &count);
  cJSON_Delete(j);
  return s;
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

void test_names_are_strict(void)
{
  pfs::Ref r;
  TEST_ASSERT_TRUE(pfs::parseRest("userdata/mine.json", r));
  TEST_ASSERT_FALSE(r.defaults);
  TEST_ASSERT_EQUAL_STRING("mine.json", r.name);
  TEST_ASSERT_TRUE(pfs::parseRest("defaults/pid_def.json", r));
  TEST_ASSERT_TRUE(r.defaults);
  TEST_ASSERT_TRUE(pfs::parseRest(("userdata/" + std::string(64, 'a') + ".json").c_str(), r));  // 69
  const std::string longName = "userdata/" + std::string(65, 'a') + ".json";                     // 70
  const char*       bad[]    = {nullptr, "", "userdata", "userdata/", "userdata/.json", "userdata/json",
                       "userdata/.hidden.json", "userdata/../a.json", "userdata/..", "userdata/a/b.json", "userdata//abcdef.json",
                       "/userdata/abcdef.json", "sdcard/abcdef.json", "userdata/abcdef.txt", "userdata/abcdef.json/",
                       "userdata/abc def.json", "userdata/abc%2Fdef.json", "userdata/abcdef.json?x=1", "userdata/abc\ndef.json",
                       "userdata/abcdef.json ", "userdata/\xC3\xA9\xC3\xA9\xC3\xA9.json", "USERDATA/abcdef.json", "userdata/abcdef.json\\",
                       longName.c_str(), "userdata/abc\\def.json"};
  for (const char* b : bad)
  {
    TEST_ASSERT_FALSE_MESSAGE(pfs::parseRest(b, r), b == nullptr ? "null" : b);
  }
}

void test_write_read_replace_delete_round_trip(void)
{
  Fixture f;
  TEST_ASSERT_EQUAL_INT(static_cast<int>(pfs::Status::Created), static_cast<int>(putText(f, "userdata/mine.json", kOnePid)));
  const std::string path = f.userdata + "/mine.json";
  TEST_ASSERT_TRUE(slurp(path).find("\"RPM\"") != std::string::npos);

  auto   fp   = stored_file::flashFile();
  size_t size = 0;
  TEST_ASSERT_EQUAL_INT(static_cast<int>(pfs::Status::Ok), static_cast<int>(pfs::openRead(SingleFlight::Guard(pfs::flight()), f.dirs, ref("userdata/mine.json"), fp, size)));
  TEST_ASSERT_NOT_NULL(fp.get());
  TEST_ASSERT_EQUAL_UINT32(slurp(path).size(), size);
  fp.reset();

  TEST_ASSERT_EQUAL_INT(static_cast<int>(pfs::Status::Ok), static_cast<int>(putText(f, "userdata/mine.json", "[]")));
  TEST_ASSERT_EQUAL_STRING("[]", slurp(path).c_str());
  TEST_ASSERT_EQUAL_INT(-1, access((path + ".tmp").c_str(), F_OK));
  TEST_ASSERT_EQUAL_INT(-1, access((path + ".bak").c_str(), F_OK));

  TEST_ASSERT_EQUAL_INT(static_cast<int>(pfs::Status::Ok), static_cast<int>(pfs::remove(f.dirs, ref("userdata/mine.json"), nullptr)));
  TEST_ASSERT_EQUAL_STRING("<missing>", slurp(path).c_str());
  TEST_ASSERT_EQUAL_INT(static_cast<int>(pfs::Status::NotFound), static_cast<int>(pfs::remove(f.dirs, ref("userdata/mine.json"), nullptr)));
  TEST_ASSERT_EQUAL_INT(static_cast<int>(pfs::Status::NotFound), static_cast<int>(pfs::openRead(SingleFlight::Guard(pfs::flight()), f.dirs, ref("userdata/mine.json"), fp, size)));
  TEST_ASSERT_NULL(fp.get());
}

void test_read_waits_for_a_save_in_progress(void)
{
  Fixture f;
  TEST_ASSERT_EQUAL_INT(static_cast<int>(pfs::Status::Created), static_cast<int>(putText(f, "userdata/mine.json", kOnePid)));
  const std::string path = f.userdata + "/mine.json";
  // A PUT stopped between its two renames: the old copy as .bak and the new one as .tmp.
  TEST_ASSERT_EQUAL_INT(0, rename(path.c_str(), (path + ".bak").c_str()));
  FILE* t = fopen((path + ".tmp").c_str(), "w");
  fputs("[]", t);
  fclose(t);

  SingleFlight::Guard save(pfs::flight());  // that PUT still holds the slot
  TEST_ASSERT_TRUE(save.held());
  auto   fp   = stored_file::flashFile();
  size_t size = 0;
  TEST_ASSERT_EQUAL_INT(static_cast<int>(pfs::Status::Busy), static_cast<int>(pfs::openRead(SingleFlight::Guard(pfs::flight()), f.dirs, ref("userdata/mine.json"), fp, size)));
  TEST_ASSERT_NULL(fp.get());
  TEST_ASSERT_EQUAL_INT(-1, access(path.c_str(), F_OK));  // recover() did not run under the writer
  TEST_ASSERT_EQUAL_INT(0, access((path + ".bak").c_str(), F_OK));
  TEST_ASSERT_EQUAL_INT(503, pfs::describe(pfs::Status::Busy).http);
  // /defaults never runs recover(), so a save elsewhere does not block it.
  TEST_ASSERT_EQUAL_INT(static_cast<int>(pfs::Status::NotFound), static_cast<int>(pfs::openRead(SingleFlight::Guard(pfs::flight()), f.dirs, ref("defaults/none.json"), fp, size)));
}

void test_defaults_are_read_only_but_readable(void)
{
  Fixture f;
  const std::string d = f.defaults + "/pid_def.json";
  FILE*             w = fopen(d.c_str(), "w");
  fputs("[]", w);
  fclose(w);
  TEST_ASSERT_EQUAL_INT(static_cast<int>(pfs::Status::ReadOnly), static_cast<int>(putText(f, "defaults/pid_def.json", kOnePid)));
  TEST_ASSERT_EQUAL_INT(static_cast<int>(pfs::Status::ReadOnly), static_cast<int>(pfs::remove(f.dirs, ref("defaults/pid_def.json"), nullptr)));
  TEST_ASSERT_EQUAL_STRING("[]", slurp(d).c_str());
  auto   fp   = stored_file::flashFile();
  size_t size = 0;
  TEST_ASSERT_EQUAL_INT(static_cast<int>(pfs::Status::Ok), static_cast<int>(pfs::openRead(SingleFlight::Guard(pfs::flight()), f.dirs, ref("defaults/pid_def.json"), fp, size)));
  TEST_ASSERT_EQUAL_UINT32(2, size);
  fp.reset();
}

void test_pid_routes_share_the_supervisor_file_exclusion(void)
{
  Fixture f;
  const auto pid = ref("userdata/mine.json");
  const auto path = f.userdata + "/mine.json";
  auto supervisor = stored_file::flashFile();
  TEST_ASSERT_EQUAL(ESP_OK, supervisor.enter(path.c_str(), stored_file::Medium::Flash));
  TEST_ASSERT_EQUAL(ESP_OK, supervisor.replace("[]", 2));
  auto reader = stored_file::flashFile();
  size_t size = 0;
  SingleFlight::Guard route(pfs::flight());
  TEST_ASSERT_EQUAL(static_cast<int>(pfs::Status::Busy), static_cast<int>(pfs::openRead(route, f.dirs, pid, reader, size)));
  TEST_ASSERT_EQUAL(static_cast<int>(pfs::Status::Busy), static_cast<int>(putText(f, "userdata/mine.json", "[]")));
  TEST_ASSERT_EQUAL(static_cast<int>(pfs::Status::Busy), static_cast<int>(pfs::remove(f.dirs, pid, nullptr)));
  supervisor.reset();
  TEST_ASSERT_EQUAL(static_cast<int>(pfs::Status::Ok), static_cast<int>(pfs::openRead(route, f.dirs, pid, reader, size)));
  TEST_ASSERT_EQUAL(ESP_ERR_INVALID_STATE, supervisor.enter(path.c_str(), stored_file::Medium::Flash));
  reader.reset();
  TEST_ASSERT_EQUAL(ESP_OK, supervisor.enter(path.c_str(), stored_file::Medium::Flash));
}

void test_stored_active_file_cannot_be_deleted(void)
{
  Fixture f;
  TEST_ASSERT_EQUAL_INT(static_cast<int>(pfs::Status::Created), static_cast<int>(putText(f, "userdata/stored.json", kOnePid)));
  TEST_ASSERT_EQUAL_INT(static_cast<int>(pfs::Status::Created), static_cast<int>(putText(f, "userdata/running.json", kOnePid)));
  const std::string stored  = f.userdata + "/stored.json";
  const std::string running = f.userdata + "/running.json";
  TEST_ASSERT_EQUAL_INT(static_cast<int>(pfs::Status::IsActive), static_cast<int>(pfs::remove(f.dirs, ref("userdata/stored.json"), running.c_str(), stored.c_str())));
  TEST_ASSERT_EQUAL_INT(static_cast<int>(pfs::Status::IsActive), static_cast<int>(pfs::remove(f.dirs, ref("userdata/running.json"), running.c_str(), stored.c_str())));
}

void test_active_file_cannot_be_deleted_but_can_be_replaced(void)
{
  Fixture f;
  TEST_ASSERT_EQUAL_INT(static_cast<int>(pfs::Status::Created), static_cast<int>(putText(f, "userdata/active.json", kOnePid)));
  const std::string path = f.userdata + "/active.json";
  TEST_ASSERT_EQUAL_INT(static_cast<int>(pfs::Status::IsActive), static_cast<int>(pfs::remove(f.dirs, ref("userdata/active.json"), path.c_str())));
  TEST_ASSERT_FALSE(slurp(path) == "<missing>");
  TEST_ASSERT_EQUAL_INT(static_cast<int>(pfs::Status::Ok), static_cast<int>(putText(f, "userdata/active.json", "[]")));
  // another file may go while this one is active
  TEST_ASSERT_EQUAL_INT(static_cast<int>(pfs::Status::Created), static_cast<int>(putText(f, "userdata/other.json", kOnePid)));
  TEST_ASSERT_EQUAL_INT(static_cast<int>(pfs::Status::Ok), static_cast<int>(pfs::remove(f.dirs, ref("userdata/other.json"), path.c_str())));
}

void test_bad_bodies_are_rejected_and_keep_the_old_file(void)
{
  Fixture f;
  TEST_ASSERT_EQUAL_INT(static_cast<int>(pfs::Status::Created), static_cast<int>(putText(f, "userdata/keep.json", kOnePid)));
  const std::string before = slurp(f.userdata + "/keep.json");
  const char*       bodies[] = {"{}", "42", "\"x\"", "null", "[1]", "[{}]", "[{\"id\":2015}]", "[[]]", "true"};
  for (const char* b : bodies)
  {
    TEST_ASSERT_EQUAL_INT_MESSAGE(static_cast<int>(pfs::Status::BadBody), static_cast<int>(putText(f, "userdata/keep.json", b)), b);
  }
  TEST_ASSERT_TRUE(slurp(f.userdata + "/keep.json") == before);
  TEST_ASSERT_EQUAL_INT(static_cast<int>(pfs::Status::BadBody), static_cast<int>(putText(f, "userdata/new.json", "{}")));
  TEST_ASSERT_EQUAL_STRING("<missing>", slurp(f.userdata + "/new.json").c_str());
  // null array pointer must not crash
  const char* reason = nullptr;
  int         http   = 0;
  size_t      count  = 0;
  TEST_ASSERT_EQUAL_INT(static_cast<int>(pfs::Status::BadBody),
                        static_cast<int>(pfs::put(f.dirs, ref("userdata/nul.json"), nullptr, 1u << 20, &reason, &http, &count)));
  TEST_ASSERT_NOT_NULL(reason);
}

void test_oversize_is_rejected(void)
{
  Fixture f;
  // Valid definitions whose canonical text passes 64 KiB: the PID count capacity may stop it first (BadBody); either way nothing is written.
  std::string big = "[";
  for (int i = 0; i < 400; i++)
  {
    char item[512];
    snprintf(item, sizeof item,
             "%s{\"id\":2015,\"mode\":34,\"pid\":%d,\"length\":2,\"name\":\"N%d\",\"unit\":\"u\",\"desc\":\"%s\","
             "\"formula\":\"A\",\"minV\":0,\"maxV\":1,\"priority\":1,\"interval\":100,\"color\":1,\"icon\":\"\"}",
             i ? "," : "", 4096 + i, i, std::string(200, 'd').c_str());
    big += item;
  }
  big += "]";
  const pfs::Status s = putText(f, "userdata/big.json", big.c_str());
  TEST_ASSERT_TRUE(s == pfs::Status::TooLarge || s == pfs::Status::BadBody);
  TEST_ASSERT_EQUAL_STRING("<missing>", slurp(f.userdata + "/big.json").c_str());
}

void test_store_full_by_count_and_by_space(void)
{
  Fixture f;
  for (size_t i = 0; i < pfs::kMaxUserFiles; i++)
  {
    char rest[48];
    snprintf(rest, sizeof rest, "userdata/file%02u.json", static_cast<unsigned>(i));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(pfs::Status::Created), static_cast<int>(putText(f, rest, "[]")));
  }
  TEST_ASSERT_EQUAL_INT(static_cast<int>(pfs::Status::StoreFull), static_cast<int>(putText(f, "userdata/onemore.json", "[]")));
  TEST_ASSERT_EQUAL_STRING("<missing>", slurp(f.userdata + "/onemore.json").c_str());
  TEST_ASSERT_EQUAL_INT(static_cast<int>(pfs::Status::Ok), static_cast<int>(putText(f, "userdata/file00.json", kOnePid)));  // replace still works
  TEST_ASSERT_EQUAL_INT(static_cast<int>(pfs::Status::Ok), static_cast<int>(pfs::remove(f.dirs, ref("userdata/file01.json"), nullptr)));
  TEST_ASSERT_EQUAL_INT(static_cast<int>(pfs::Status::Created), static_cast<int>(putText(f, "userdata/onemore.json", "[]")));

  Fixture g;
  TEST_ASSERT_EQUAL_INT(static_cast<int>(pfs::Status::StoreFull), static_cast<int>(putText(g, "userdata/tight.json", kOnePid, pfs::kSpaceHeadroom)));
  TEST_ASSERT_EQUAL_INT(static_cast<int>(pfs::Status::StoreFull), static_cast<int>(putText(g, "userdata/tight.json", kOnePid, 0)));
  TEST_ASSERT_EQUAL_STRING("<missing>", slurp(g.userdata + "/tight.json").c_str());
}

void test_non_regular_targets_never_crash(void)
{
  Fixture f;
  TEST_ASSERT_EQUAL_INT(0, mkdir((f.userdata + "/dir.json").c_str(), 0700));
  auto   fp   = stored_file::flashFile();
  size_t size = 0;
  TEST_ASSERT_EQUAL_INT(static_cast<int>(pfs::Status::IoError), static_cast<int>(putText(f, "userdata/dir.json", "[]")));
  TEST_ASSERT_EQUAL_INT(static_cast<int>(pfs::Status::NotFound), static_cast<int>(pfs::remove(f.dirs, ref("userdata/dir.json"), nullptr)));
  TEST_ASSERT_EQUAL_INT(static_cast<int>(pfs::Status::NotFound), static_cast<int>(pfs::openRead(SingleFlight::Guard(pfs::flight()), f.dirs, ref("userdata/dir.json"), fp, size)));
  TEST_ASSERT_NULL(fp.get());
}

void test_missing_directory_and_oversize_file_are_errors_not_crashes(void)
{
  Fixture f;
  pfs::Dirs gone;
  gone.userdata = "/nonexistent/userdata";
  const char* reason = nullptr;
  int         http   = 0;
  size_t      count  = 0;
  cJSON*      j      = cJSON_Parse("[]");
  TEST_ASSERT_EQUAL_INT(static_cast<int>(pfs::Status::IoError),
                        static_cast<int>(pfs::put(gone, ref("userdata/mine.json"), j, 1u << 20, &reason, &http, &count)));
  cJSON_Delete(j);

  const std::string p = f.userdata + "/huge.json";
  FILE*             w = fopen(p.c_str(), "w");
  TEST_ASSERT_EQUAL_INT(0, ftruncate(fileno(w), static_cast<off_t>(input_limits::PID_FILE_MAX + 1)));
  fclose(w);
  auto   fp   = stored_file::flashFile();
  size_t size = 0;
  TEST_ASSERT_EQUAL_INT(static_cast<int>(pfs::Status::TooLarge), static_cast<int>(pfs::openRead(SingleFlight::Guard(pfs::flight()), f.dirs, ref("userdata/huge.json"), fp, size)));
  TEST_ASSERT_NULL(fp.get());
}
}  // namespace

extern "C" void run_pid_file_store_tests(void)
{
  RUN_TEST(test_names_are_strict);
  RUN_TEST(test_write_read_replace_delete_round_trip);
  RUN_TEST(test_read_waits_for_a_save_in_progress);
  RUN_TEST(test_defaults_are_read_only_but_readable);
  RUN_TEST(test_pid_routes_share_the_supervisor_file_exclusion);
  RUN_TEST(test_active_file_cannot_be_deleted_but_can_be_replaced);
  RUN_TEST(test_stored_active_file_cannot_be_deleted);
  RUN_TEST(test_bad_bodies_are_rejected_and_keep_the_old_file);
  RUN_TEST(test_oversize_is_rejected);
  RUN_TEST(test_store_full_by_count_and_by_space);
  RUN_TEST(test_non_regular_targets_never_crash);
  RUN_TEST(test_missing_directory_and_oversize_file_are_errors_not_crashes);
}
