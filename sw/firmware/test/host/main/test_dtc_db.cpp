// DTC-BIN.1: the DTC description file (dtc_db.hpp). Hostile files must give a reason, never a crash or an unbounded search.
#include <cstdint>
#include <cstring>
#include <fstream>
#include <iterator>
#include <string>

#include "dtc_db.hpp"
#include "unity.h"

namespace
{
using dtc_db::kRecordSize;

std::string header(uint32_t count, uint8_t version = 1, uint16_t recordSize = 128, const char* magic = "#DTC")
{
  std::string h(kRecordSize, '\0');
  memcpy(&h[0], magic, 4);
  h[4] = static_cast<char>(version);
  h[6] = static_cast<char>(recordSize & 0xFF);
  h[7] = static_cast<char>(recordSize >> 8);
  for (int i = 0; i < 4; i++)
  {
    h[8 + i] = static_cast<char>((count >> (8 * i)) & 0xFF);
  }
  return h;
}

std::string record(const char* code, const std::string& desc)
{
  std::string r(kRecordSize, '\0');
  memcpy(&r[0], code, 5);
  memcpy(&r[6], desc.data(), desc.size() < 122 ? desc.size() : 122);
  return r;
}

std::string file(const char* const* codes, size_t n)
{
  std::string f = header(static_cast<uint32_t>(n));
  for (size_t i = 0; i < n; i++)
  {
    f += record(codes[i], std::string("desc ") + codes[i]);
  }
  return f;
}

dtc_db::Header check(const std::string& f, uint64_t size)
{
  return dtc_db::check(reinterpret_cast<const uint8_t*>(f.data()), f.size() < kRecordSize ? f.size() : kRecordSize, size);
}
dtc_db::Header check(const std::string& f) { return check(f, f.size()); }

struct Reader
{
  const std::string* data;
  int                probes = 0;
  bool               fail   = false;
  bool operator()(uint32_t offset, char* out, size_t len)
  {
    probes++;
    if (fail || offset > data->size() || data->size() - offset < len)
    {
      return false;
    }
    memcpy(out, data->data() + offset, len);
    return true;
  }
};

void test_valid_file(void)
{
  const char* codes[] = {"B0001", "C0100", "P0301", "P0420", "U0100"};
  const std::string f = file(codes, 5);
  const dtc_db::Header h = check(f);
  TEST_ASSERT_TRUE(h.valid);
  TEST_ASSERT_TRUE(h.v1);
  TEST_ASSERT_EQUAL_UINT32(5, h.count);
  TEST_ASSERT_NULL(h.reason);
  for (const char* c : codes)
  {
    Reader r{&f};
    char   desc[dtc_db::kDescBuf];
    TEST_ASSERT_EQUAL_INT(static_cast<int>(dtc_db::Lookup::Found), static_cast<int>(dtc_db::find(r, h.count, c, desc)));
    TEST_ASSERT_EQUAL_STRING((std::string("desc ") + c).c_str(), desc);
  }
  Reader r{&f};
  char   desc[dtc_db::kDescBuf];
  TEST_ASSERT_EQUAL_INT(static_cast<int>(dtc_db::Lookup::NotFound), static_cast<int>(dtc_db::find(r, h.count, "P0302", desc)));
  TEST_ASSERT_EQUAL_INT(static_cast<int>(dtc_db::Lookup::NotFound), static_cast<int>(dtc_db::find(r, h.count, "#DTC", desc)));
}

void test_empty_and_short_files(void)
{
  TEST_ASSERT_FALSE(check(std::string(), 0).valid);
  TEST_ASSERT_NOT_NULL(check(std::string(), 0).reason);
  const std::string h = header(1);
  TEST_ASSERT_FALSE(check(h.substr(0, 127)).valid);
  TEST_ASSERT_FALSE(check(h.substr(0, 4)).valid);
  TEST_ASSERT_FALSE(check(h).valid);  // a header and no records
  TEST_ASSERT_NOT_NULL(check(h).reason);
  TEST_ASSERT_FALSE(dtc_db::check(nullptr, 0, 0).valid);
}

void test_size_must_be_header_plus_count_records(void)
{
  const char* codes[] = {"P0100", "P0200"};
  std::string f = file(codes, 2);
  TEST_ASSERT_TRUE(check(f).valid);
  TEST_ASSERT_FALSE(check(f, f.size() + 1).valid);
  TEST_ASSERT_FALSE(check(f, f.size() - 1).valid);
  TEST_ASSERT_FALSE(check(f, f.size() + kRecordSize).valid);
  TEST_ASSERT_FALSE(check(f, f.size() - kRecordSize).valid);
  TEST_ASSERT_TRUE(check(f).v1);  // the header itself is fine
}

void test_oversized_file_and_count_over_cap(void)
{
  const uint64_t cap = static_cast<uint64_t>(kRecordSize) * (1 + dtc_db::kMaxRecords);
  TEST_ASSERT_TRUE(check(header(dtc_db::kMaxRecords), cap).valid);
  TEST_ASSERT_FALSE(check(header(dtc_db::kMaxRecords + 1), cap + kRecordSize).valid);
  TEST_ASSERT_FALSE(check(header(0xFFFFFFFFu), 0xFFFFFFFFull * kRecordSize + kRecordSize).valid);  // no overflow wraps to a match
  TEST_ASSERT_FALSE(check(header(1), 4ull * 1024 * 1024 * 1024).valid);                           // a 4 GB file
}

void test_bad_magic_version_record_size(void)
{
  const char* codes[] = {"P0100"};
  std::string f = file(codes, 1);
  std::string bad = f;
  bad[0] = 'X';
  TEST_ASSERT_FALSE(check(bad).valid);
  TEST_ASSERT_FALSE(check(bad).v1);
  bad = f;
  bad[4] = 2;
  TEST_ASSERT_FALSE(check(bad).valid);
  TEST_ASSERT_FALSE(check(bad).v1);
  bad = f;
  bad[6] = 64;
  TEST_ASSERT_FALSE(check(bad).valid);
  // A headerless file (today's format) is rejected.
  const std::string legacy = record("P0100", "x") + record("P0200", "y");
  TEST_ASSERT_FALSE(check(legacy).valid);
}

void test_unsorted_file_search_is_bounded(void)
{
  // Descending and random codes: the search may miss, but never loops or reads past the file.
  const char* codes[] = {"U3FFF", "P0420", "C0100", "B0001", "P0301", "P0001", "U0001"};
  const std::string f = file(codes, 7);
  const dtc_db::Header h = check(f);
  TEST_ASSERT_TRUE(h.valid);
  for (const char* c : codes)
  {
    Reader r{&f};
    char   desc[dtc_db::kDescBuf];
    dtc_db::find(r, h.count, c, desc);
    TEST_ASSERT_TRUE(r.probes <= 2 * 3 + 1);  // log2(7) + 1 probes, plus one description read
  }
  // A count that claims the cap: at most 15 code probes.
  std::string big = header(dtc_db::kMaxRecords);
  Reader      r{&big};
  char        desc[dtc_db::kDescBuf];
  TEST_ASSERT_EQUAL_INT(static_cast<int>(dtc_db::Lookup::ReadError), static_cast<int>(dtc_db::find(r, dtc_db::kMaxRecords, "P0301", desc)));
  TEST_ASSERT_TRUE(r.probes <= 15);
}

void test_read_error_is_reported(void)
{
  const char* codes[] = {"P0100"};
  const std::string f = file(codes, 1);
  Reader r{&f};
  r.fail = true;
  char desc[dtc_db::kDescBuf];
  TEST_ASSERT_EQUAL_INT(static_cast<int>(dtc_db::Lookup::ReadError), static_cast<int>(dtc_db::find(r, 1, "P0100", desc)));
}

void test_description_bytes_are_sanitized(void)
{
  std::string desc = "Bad\x01\x1f\x7f\x80\xff\"\\ok";
  std::string f    = header(1) + record("P0100", desc);
  Reader      r{&f};
  char        out[dtc_db::kDescBuf];
  TEST_ASSERT_EQUAL_INT(static_cast<int>(dtc_db::Lookup::Found), static_cast<int>(dtc_db::find(r, 1, "P0100", out)));
  TEST_ASSERT_EQUAL_STRING("Bad?????\"\\ok", out);  // quotes and backslashes are cJSON's to escape
}

void test_full_description_without_nul(void)
{
  std::string f = header(1) + record("P0100", std::string(122, 'A'));
  Reader      r{&f};
  char        out[dtc_db::kDescBuf];
  TEST_ASSERT_EQUAL_INT(static_cast<int>(dtc_db::Lookup::Found), static_cast<int>(dtc_db::find(r, 1, "P0100", out)));
  TEST_ASSERT_EQUAL_UINT32(122, strlen(out));
}

void test_bad_code_argument(void)
{
  const char* codes[] = {"P0100"};
  const std::string f = file(codes, 1);
  Reader r{&f};
  char   out[dtc_db::kDescBuf];
  TEST_ASSERT_EQUAL_INT(static_cast<int>(dtc_db::Lookup::NotFound), static_cast<int>(dtc_db::find(r, 1, "P010", out)));
  TEST_ASSERT_EQUAL_INT(static_cast<int>(dtc_db::Lookup::NotFound), static_cast<int>(dtc_db::find(r, 1, nullptr, out)));
}

// DTC-CSV.1: the old CSV had descriptions slipped by one or more rows from P0126 on (P0301 read "Random/Multiple").
void test_builtin_file_codes_match_descriptions(void)
{
  std::ifstream     in(std::string(DEFAULT_STORAGE_DIR) + "/dtcs.bin", std::ios::binary);
  const std::string f((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
  const auto        h = check(f);
  TEST_ASSERT_TRUE_MESSAGE(h.valid, h.reason);
  const struct
  {
    const char* code;
    const char* text;
  } cases[] = {{"P0126", "Stable Operation"}, {"P0128", "Thermostat"}, {"P0300", "Random"}, {"P0301", "Cylinder 1 "},
               {"P0312", "Cylinder 12"},       {"P0420", "Catalyst"},   {"P0500", "Vehicle Speed"}, {"P0790", "Normal/Performance"},
               {"U0100", "ECM/PCM"}};
  for (const auto& c : cases)
  {
    Reader r{&f};
    char   out[dtc_db::kDescBuf];
    TEST_ASSERT_EQUAL_INT_MESSAGE(static_cast<int>(dtc_db::Lookup::Found), static_cast<int>(dtc_db::find(r, h.count, c.code, out)), c.code);
    TEST_ASSERT_NOT_NULL_MESSAGE(strstr(out, c.text), c.code);
  }
}
}  // namespace

extern "C" void run_dtc_db_tests(void)
{
  RUN_TEST(test_valid_file);
  RUN_TEST(test_empty_and_short_files);
  RUN_TEST(test_size_must_be_header_plus_count_records);
  RUN_TEST(test_oversized_file_and_count_over_cap);
  RUN_TEST(test_bad_magic_version_record_size);
  RUN_TEST(test_unsorted_file_search_is_bounded);
  RUN_TEST(test_read_error_is_reported);
  RUN_TEST(test_description_bytes_are_sanitized);
  RUN_TEST(test_full_description_without_nul);
  RUN_TEST(test_bad_code_argument);
  RUN_TEST(test_builtin_file_codes_match_descriptions);
}
