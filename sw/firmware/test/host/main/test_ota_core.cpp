// OTA core (components/ota): image header checks, web bundle header, slot choice, the receive loop and its failure modes.
// Pure C++, no flash: every flash operation is a fake that records what the core asked for.
#include <algorithm>
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

#include "ota_core.hpp"
#include "unity.h"

using namespace ota;

// ---------------------------------------------------------------- builders (layout written out independently of the code under test)

static std::vector<uint8_t> fwImage(size_t size, const char* project = "can_sniffer", const char* version = "1.0.0",
                                    uint16_t chip = 9)
{
  std::vector<uint8_t> v(size, 0xA5);
  if (size < 288) { return v; }
  v[0] = 0xE9;
  v[12] = chip & 0xFF;
  v[13] = chip >> 8;
  const uint8_t magic[4] = {0x32, 0x54, 0xCD, 0xAB};  // 0xABCD5432 little endian, at 32
  memcpy(&v[32], magic, 4);
  memset(&v[32 + 16], 0, 64);
  strncpy(reinterpret_cast<char*>(&v[32 + 16]), version, 31);
  strncpy(reinterpret_cast<char*>(&v[32 + 48]), project, 31);
  return v;
}

static void put32(uint8_t* p, uint32_t x) { for (int i = 0; i < 4; ++i) { p[i] = (x >> (8 * i)) & 0xFF; } }

static std::vector<uint8_t> webBundle(const std::vector<uint8_t>& payload, const char* project = "can_sniffer",
                                      const char* version = "2.0.1", uint16_t fwApi = 1, int crcDelta = 0)
{
  std::vector<uint8_t> v(64, 0);
  v[0] = 0x43; v[1] = 0x57; v[2] = 0x57; v[3] = 0x42;
  v[4] = 1;
  put32(&v[8], static_cast<uint32_t>(payload.size()));
  Crc32 c;
  c.update(payload.data(), payload.size());
  put32(&v[12], c.value() + static_cast<uint32_t>(crcDelta));
  strncpy(reinterpret_cast<char*>(&v[16]), project, 23);
  strncpy(reinterpret_cast<char*>(&v[40]), version, 15);
  v[56] = fwApi & 0xFF; v[57] = fwApi >> 8;
  put32(&v[60], 0xFFFFFFFF);
  v.insert(v.end(), payload.begin(), payload.end());
  return v;
}

static std::vector<uint8_t> somePayload(size_t n)
{
  std::vector<uint8_t> p(n);
  for (size_t i = 0; i < n; ++i) { p[i] = static_cast<uint8_t>(i * 7 + 3); }
  return p;
}

// ---------------------------------------------------------------- crc32

static void test_crc32_check_value(void)
{
  Crc32 c;
  c.update(reinterpret_cast<const uint8_t*>("123456789"), 9);
  TEST_ASSERT_EQUAL_HEX32(0xCBF43926u, c.value());
}

static void test_crc32_incremental_equals_one_shot(void)
{
  auto p = somePayload(1000);
  Crc32 a, b;
  a.update(p.data(), p.size());
  b.update(p.data(), 1);
  b.update(p.data() + 1, 499);
  b.update(p.data() + 500, 500);
  TEST_ASSERT_EQUAL_HEX32(a.value(), b.value());
}

// ---------------------------------------------------------------- firmware head

static void test_fw_head_valid(void)
{
  auto img = fwImage(1000);
  FwInfo info{};
  TEST_ASSERT_EQUAL(static_cast<int>(Err::None), static_cast<int>(parseFirmwareHead(img.data(), img.size(), &info)));
  TEST_ASSERT_EQUAL_STRING("can_sniffer", info.project);
  TEST_ASSERT_EQUAL_STRING("1.0.0", info.version);
  TEST_ASSERT_EQUAL_UINT16(9, info.chipId);
}

static void test_fw_head_short_is_bad_image(void)
{
  auto img = fwImage(1000);
  FwInfo info{};
  TEST_ASSERT_EQUAL(static_cast<int>(Err::BadImage), static_cast<int>(parseFirmwareHead(img.data(), 287, &info)));
  TEST_ASSERT_EQUAL(static_cast<int>(Err::BadImage), static_cast<int>(parseFirmwareHead(img.data(), 0, &info)));
}

static void test_fw_head_bad_image_magic(void)
{
  auto img = fwImage(1000);
  img[0] = 0x00;
  FwInfo info{};
  TEST_ASSERT_EQUAL(static_cast<int>(Err::BadImage), static_cast<int>(parseFirmwareHead(img.data(), img.size(), &info)));
}

static void test_fw_head_bad_descriptor_magic(void)
{
  auto img = fwImage(1000);
  img[32] ^= 0xFF;
  FwInfo info{};
  TEST_ASSERT_EQUAL(static_cast<int>(Err::BadImage), static_cast<int>(parseFirmwareHead(img.data(), img.size(), &info)));
}

static void test_fw_head_unterminated_project_is_bad_image(void)
{
  auto img = fwImage(1000);
  memset(&img[32 + 48], 'A', 32);  // no NUL inside the 32-byte field
  FwInfo info{};
  TEST_ASSERT_EQUAL(static_cast<int>(Err::BadImage), static_cast<int>(parseFirmwareHead(img.data(), img.size(), &info)));
}

// ---------------------------------------------------------------- web header

static void test_web_header_golden_bytes(void)
{
  uint8_t h[64] = {0x43, 0x57, 0x57, 0x42, 0x01, 0x00, 0x00, 0x00, 0x05, 0x00, 0x00, 0x00, 0xEF, 0xBE, 0xAD, 0xDE};
  memcpy(&h[16], "can_sniffer", 11);
  memcpy(&h[40], "1.2.3", 5);
  h[56] = 0x01;
  memset(&h[60], 0xFF, 4);
  WebHeader w{};
  TEST_ASSERT_EQUAL(static_cast<int>(Err::None), static_cast<int>(parseWebHeader(h, 64, &w)));
  TEST_ASSERT_EQUAL_UINT32(5, w.length);
  TEST_ASSERT_EQUAL_HEX32(0xDEADBEEFu, w.crc);
  TEST_ASSERT_EQUAL_STRING("can_sniffer", w.project);
  TEST_ASSERT_EQUAL_STRING("1.2.3", w.version);
  TEST_ASSERT_EQUAL_UINT16(1, w.fwApi);
  TEST_ASSERT_EQUAL_HEX32(0xFFFFFFFFu, w.seq);
}

// Bytes written by tools/make_web_bundle.py (project can_sniffer, version 1.2.3, API 3, payload "123456789"); the same
// literal is pinned in tools/test_make_web_bundle.py, so the tool and the parser cannot drift apart.
static void test_web_header_tool_output(void)
{
  static const uint8_t h[64] = {0x43, 0x57, 0x57, 0x42, 0x01, 0x00, 0x00, 0x00, 0x09, 0x00, 0x00, 0x00, 0x26, 0x39, 0xf4, 0xcb,
                                0x63, 0x61, 0x6e, 0x5f, 0x73, 0x6e, 0x69, 0x66, 0x66, 0x65, 0x72, 0x00, 0x00, 0x00, 0x00, 0x00,
                                0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x31, 0x2e, 0x32, 0x2e, 0x33, 0x00, 0x00, 0x00,
                                0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x03, 0x00, 0x00, 0x00, 0xff, 0xff, 0xff, 0xff};
  WebHeader w{};
  TEST_ASSERT_EQUAL(static_cast<int>(Err::None), static_cast<int>(parseWebHeader(h, 64, &w)));
  TEST_ASSERT_EQUAL_UINT32(9, w.length);
  TEST_ASSERT_EQUAL_HEX32(0xCBF43926u, w.crc);  // CRC-32 of "123456789"
  TEST_ASSERT_EQUAL_STRING("can_sniffer", w.project);
  TEST_ASSERT_EQUAL_STRING("1.2.3", w.version);
  TEST_ASSERT_EQUAL_UINT16(3, w.fwApi);
  TEST_ASSERT_EQUAL_HEX32(0xFFFFFFFFu, w.seq);
}

static void test_web_header_rejects_short_magic_format_length_strings(void)
{
  auto b = webBundle(somePayload(10));
  WebHeader w{};
  TEST_ASSERT_EQUAL(static_cast<int>(Err::BadImage), static_cast<int>(parseWebHeader(b.data(), 63, &w)));
  auto m = b; m[0] = 0;
  TEST_ASSERT_EQUAL(static_cast<int>(Err::BadImage), static_cast<int>(parseWebHeader(m.data(), 64, &w)));
  auto f = b; f[4] = 2;
  TEST_ASSERT_EQUAL(static_cast<int>(Err::BadImage), static_cast<int>(parseWebHeader(f.data(), 64, &w)));
  auto z = b; put32(&z[8], 0);
  TEST_ASSERT_EQUAL(static_cast<int>(Err::BadImage), static_cast<int>(parseWebHeader(z.data(), 64, &w)));
  auto p = b; memset(&p[16], 'x', 24);  // project without NUL
  TEST_ASSERT_EQUAL(static_cast<int>(Err::BadImage), static_cast<int>(parseWebHeader(p.data(), 64, &w)));
  auto v = b; v[40] = '"';            // version outside the safe charset
  TEST_ASSERT_EQUAL(static_cast<int>(Err::BadImage), static_cast<int>(parseWebHeader(v.data(), 64, &w)));
  auto e = b; e[40] = 0;              // empty version
  TEST_ASSERT_EQUAL(static_cast<int>(Err::BadImage), static_cast<int>(parseWebHeader(e.data(), 64, &w)));
}

static void test_web_header_build_round_trip(void)
{
  WebHeader in{};
  in.format = 1; in.length = 77; in.crc = 0x01020304; in.fwApi = 3; in.seq = 9;
  strcpy(in.project, "proj"); strcpy(in.version, "0.9.1");
  uint8_t raw[64];
  buildWebHeader(in, raw);
  TEST_ASSERT_EQUAL_HEX8(0x43, raw[0]);
  TEST_ASSERT_EQUAL_HEX8(0x04, raw[12]);  // crc little endian
  TEST_ASSERT_EQUAL_HEX8(9, raw[60]);
  WebHeader out{};
  TEST_ASSERT_EQUAL(static_cast<int>(Err::None), static_cast<int>(parseWebHeader(raw, 64, &out)));
  TEST_ASSERT_EQUAL_UINT32(77, out.length);
  TEST_ASSERT_EQUAL_UINT32(9, out.seq);
  TEST_ASSERT_EQUAL_STRING("proj", out.project);
}

// ---------------------------------------------------------------- slot choice

struct FakeSlots
{
  std::vector<uint8_t> flash[2];
  size_t               size[2] = {4096, 4096};
  int                  reads   = 0;
};

static int slotRead(void* ctx, int slot, size_t off, uint8_t* buf, size_t len)
{
  auto* f = static_cast<FakeSlots*>(ctx);
  ++f->reads;
  if (slot < 0 || slot > 1 || off + len > f->size[slot]) { return -1; }
  for (size_t i = 0; i < len; ++i)
  {
    buf[i] = off + i < f->flash[slot].size() ? f->flash[slot][off + i] : 0xFF;
  }
  return 0;
}

static void put(FakeSlots& f, int slot, std::vector<uint8_t> bundle, uint32_t seq)
{
  put32(&bundle[60], seq);
  f.flash[slot] = bundle;
}

static Active scan(FakeSlots& f, const char* project = "can_sniffer", uint16_t fwApi = 1)
{
  SlotReader r{&f, slotRead, {f.size[0], f.size[1]}};
  WebPolicy  p{project, fwApi};
  uint8_t    scratch[256];
  return scanSlots(r, p, scratch, sizeof(scratch));
}

static void test_scan_blank_flash_has_no_active_slot(void)
{
  FakeSlots f;
  TEST_ASSERT_EQUAL(-1, scan(f).slot);
}

static void test_scan_torn_slot_is_ignored(void)
{
  FakeSlots f;
  put(f, 0, webBundle(somePayload(300)), 0xFFFFFFFF);  // sequence never written
  TEST_ASSERT_EQUAL(-1, scan(f).slot);
}

static void test_scan_single_valid_slot(void)
{
  FakeSlots f;
  put(f, 1, webBundle(somePayload(300)), 4);
  Active a = scan(f);
  TEST_ASSERT_EQUAL(1, a.slot);
  TEST_ASSERT_EQUAL_UINT32(4, a.seq);
  TEST_ASSERT_EQUAL_UINT32(300, a.length);
  TEST_ASSERT_EQUAL_STRING("2.0.1", a.version);
}

static void test_scan_both_valid_highest_sequence_wins(void)
{
  FakeSlots f;
  put(f, 0, webBundle(somePayload(100)), 7);
  put(f, 1, webBundle(somePayload(200)), 6);
  TEST_ASSERT_EQUAL(0, scan(f).slot);
  put(f, 1, webBundle(somePayload(200)), 8);
  Active a = scan(f);
  TEST_ASSERT_EQUAL(1, a.slot);
  TEST_ASSERT_EQUAL_UINT32(200, a.length);
}

static void test_scan_equal_sequence_prefers_slot_zero(void)
{
  FakeSlots f;
  put(f, 0, webBundle(somePayload(100)), 5);
  put(f, 1, webBundle(somePayload(100)), 5);
  TEST_ASSERT_EQUAL(0, scan(f).slot);
}

static void test_scan_newer_slot_with_bad_crc_falls_back_to_older(void)
{
  FakeSlots f;
  put(f, 0, webBundle(somePayload(100)), 3);
  put(f, 1, webBundle(somePayload(100), "can_sniffer", "9.9.9", 1, 1), 4);
  Active a = scan(f);
  TEST_ASSERT_EQUAL(0, a.slot);
  TEST_ASSERT_EQUAL_UINT32(3, a.seq);
}

static void test_scan_bundle_for_other_project_or_newer_api_is_not_served(void)
{
  FakeSlots f;
  put(f, 0, webBundle(somePayload(100)), 3);
  put(f, 1, webBundle(somePayload(100), "other", "1.0.0", 1), 4);
  TEST_ASSERT_EQUAL(0, scan(f).slot);
  put(f, 1, webBundle(somePayload(100), "can_sniffer", "1.0.0", 2), 4);
  TEST_ASSERT_EQUAL(0, scan(f).slot);
  TEST_ASSERT_EQUAL(1, scan(f, "can_sniffer", 2).slot);
}

static void test_scan_length_beyond_slot_is_invalid(void)
{
  FakeSlots f;
  f.size[0] = 200;
  put(f, 0, webBundle(somePayload(300)), 3);  // 364 bytes in a 200-byte slot
  TEST_ASSERT_EQUAL(-1, scan(f).slot);
}

static void test_scan_missing_slot_partition(void)
{
  FakeSlots f;
  f.size[1] = 0;
  put(f, 0, webBundle(somePayload(100)), 3);
  TEST_ASSERT_EQUAL(0, scan(f).slot);
}

static void test_target_slot_is_the_inactive_one(void)
{
  Active none;
  TEST_ASSERT_EQUAL(0, targetSlot(none));
  Active a0; a0.slot = 0; a0.seq = 5;
  TEST_ASSERT_EQUAL(1, targetSlot(a0));
  Active a1; a1.slot = 1; a1.seq = 5;
  TEST_ASSERT_EQUAL(0, targetSlot(a1));
  TEST_ASSERT_EQUAL_UINT32(1, nextSeq(none));
  TEST_ASSERT_EQUAL_UINT32(6, nextSeq(a0));
  Active full; full.slot = 0; full.seq = 0xFFFFFFFE;
  TEST_ASSERT_EQUAL_UINT32(0, nextSeq(full));  // exhausted, never wraps onto "unset"
}

// ---------------------------------------------------------------- receive loop

struct Fake
{
  // script of what the network delivers: chunks, then optional end behaviour
  std::vector<uint8_t> body;
  size_t               pos      = 0;
  size_t               chunk    = 100;     // bytes per recv
  size_t               dropAt   = SIZE_MAX;  // connection closes once this many bytes were delivered
  size_t               stallAt  = SIZE_MAX;  // after this many bytes recv only times out
  int64_t              msPerRecv = 1;
  int64_t              clock    = 0;
  // flash
  std::vector<uint8_t> fw;
  std::vector<uint8_t> www;
  std::vector<std::string> events;
  int                  beginRc = 0, endRc = 0, wwwBeginRc = 0, commitRc = 0;
  size_t               failWriteAfter = SIZE_MAX;
  size_t               written = 0;
  uint32_t             seqOffered = 11;
  uint32_t             committedSeq = 0;
  Verdict              verdict = Verdict::Ok;
  int                  verifyCalls = 0;
  ImageInfo            seen{};
};

static int fRecv(void* c, uint8_t* buf, size_t len)
{
  auto* f = static_cast<Fake*>(c);
  f->clock += f->msPerRecv;
  if (f->pos >= f->dropAt) { return -1; }
  if (f->pos >= f->stallAt || f->pos >= f->body.size()) { return 0; }
  size_t n = std::min({len, f->chunk, f->body.size() - f->pos});
  if (f->dropAt != SIZE_MAX) { n = std::min(n, f->dropAt - f->pos); }
  if (f->stallAt != SIZE_MAX) { n = std::min(n, f->stallAt - f->pos); }
  memcpy(buf, &f->body[f->pos], n);
  f->pos += n;
  return static_cast<int>(n);
}
static int64_t fNow(void* c) { return static_cast<Fake*>(c)->clock; }
static Verdict fVerify(void* c, const ImageInfo& i, const char** why)
{
  auto* f = static_cast<Fake*>(c);
  ++f->verifyCalls;
  f->seen = i;
  *why    = "too old";
  return f->verdict;
}
static int fFwBegin(void* c, size_t size)
{
  auto* f = static_cast<Fake*>(c);
  f->events.push_back("fwBegin:" + std::to_string(size));
  return f->beginRc;
}
static int fFwWrite(void* c, const uint8_t* d, size_t n)
{
  auto* f = static_cast<Fake*>(c);
  if (f->written + n > f->failWriteAfter) { return -1; }
  f->written += n;
  f->fw.insert(f->fw.end(), d, d + n);
  return 0;
}
static int fFwEnd(void* c)
{
  auto* f = static_cast<Fake*>(c);
  f->events.push_back("fwEnd");
  return f->endRc;
}
static void fFwAbort(void* c) { static_cast<Fake*>(c)->events.push_back("fwAbort"); }
static int fWwwBegin(void* c, size_t total, uint32_t* seq)
{
  auto* f = static_cast<Fake*>(c);
  f->events.push_back("wwwBegin:" + std::to_string(total));
  *seq = f->seqOffered;
  f->www.assign(total, 0xFF);
  return f->wwwBeginRc;
}
static int fWwwWrite(void* c, size_t off, const uint8_t* d, size_t n)
{
  auto* f = static_cast<Fake*>(c);
  if (f->written + n > f->failWriteAfter || off + n > f->www.size()) { return -1; }
  f->written += n;
  memcpy(&f->www[off], d, n);
  f->events.push_back("wwwWrite");
  return 0;
}
static int fWwwCommit(void* c, uint32_t seq)
{
  auto* f = static_cast<Fake*>(c);
  f->events.push_back("wwwCommit");
  f->committedSeq = seq;
  return f->commitRc;
}
static void fWwwAbort(void* c) { static_cast<Fake*>(c)->events.push_back("wwwAbort"); }

static Ops opsFor(Fake& f)
{
  Ops o{};
  o.ctx = &f;
  o.recv = fRecv; o.nowMs = fNow; o.verify = fVerify;
  o.fwBegin = fFwBegin; o.fwWrite = fFwWrite; o.fwEnd = fFwEnd; o.fwAbort = fFwAbort;
  o.wwwBegin = fWwwBegin; o.wwwWrite = fWwwWrite; o.wwwCommit = fWwwCommit; o.wwwAbort = fWwwAbort;
  return o;
}

static Policy policy()
{
  Policy p{};
  p.maxFirmware = 4000; p.maxWww = 2000;
  p.idleMs = 15000; p.totalMs = 300000;
  p.project = "can_sniffer"; p.chipId = 9; p.runningVersion = "1.0.0"; p.fwApi = 1;
  return p;
}

static bool has(const Fake& f, const char* ev)
{
  for (auto& e : f.events) { if (e == ev) { return true; } }
  return false;
}
static bool hasPrefix(const Fake& f, const char* pre)
{
  for (auto& e : f.events) { if (e.rfind(pre, 0) == 0) { return true; } }
  return false;
}

static Result run(Fake& f, Target t, Progress& pr, Policy p = policy(), size_t contentLen = SIZE_MAX, size_t bufCap = 512)
{
  Ops     o = opsFor(f);
  uint8_t buf[4096];
  return receive(t, static_cast<uint32_t>(contentLen == SIZE_MAX ? f.body.size() : contentLen), p, o, buf, bufCap, pr);
}

static void test_fw_happy_path_writes_every_byte_in_order(void)
{
  Fake f;
  f.body = fwImage(2000);
  f.chunk = 37;  // odd chunks, including inside the 288-byte head
  Progress pr;
  Result r = run(f, Target::Firmware, pr);
  TEST_ASSERT_EQUAL(static_cast<int>(Err::None), static_cast<int>(r.err));
  TEST_ASSERT_TRUE(f.fw == f.body);
  TEST_ASSERT_EQUAL_STRING("fwBegin:2000", f.events.front().c_str());
  TEST_ASSERT_EQUAL_STRING("fwEnd", f.events.back().c_str());
  TEST_ASSERT_FALSE(has(f, "fwAbort"));
  TEST_ASSERT_EQUAL(static_cast<int>(State::Rebooting), static_cast<int>(pr.state.load()));
  TEST_ASSERT_EQUAL_UINT32(2000, pr.bytes.load());
  TEST_ASSERT_EQUAL_UINT32(2000, pr.total.load());
  TEST_ASSERT_EQUAL(1, f.verifyCalls);
  TEST_ASSERT_EQUAL_STRING("can_sniffer", f.seen.project);
  TEST_ASSERT_EQUAL_STRING("1.0.0", f.seen.running);
}

static void test_fw_bad_magic_touches_no_flash(void)
{
  Fake f;
  f.body = fwImage(2000);
  f.body[0] = 0;
  Progress pr;
  Result r = run(f, Target::Firmware, pr);
  TEST_ASSERT_EQUAL(static_cast<int>(Err::BadImage), static_cast<int>(r.err));
  TEST_ASSERT_TRUE(f.events.empty());
  TEST_ASSERT_EQUAL(static_cast<int>(State::Error), static_cast<int>(pr.state.load()));
  TEST_ASSERT_EQUAL(static_cast<int>(Err::BadImage), static_cast<int>(pr.error.load()));
}

static void test_fw_shorter_than_head_is_bad_image_without_reading(void)
{
  Fake f;
  f.body = fwImage(200);
  Progress pr;
  Result r = run(f, Target::Firmware, pr);
  TEST_ASSERT_EQUAL(static_cast<int>(Err::BadImage), static_cast<int>(r.err));
  TEST_ASSERT_EQUAL(0, f.pos);
  TEST_ASSERT_TRUE(f.events.empty());
}

static void test_fw_zero_length_and_oversize_are_refused_before_reading(void)
{
  Fake f;
  f.body = fwImage(2000);
  Progress pr;
  TEST_ASSERT_EQUAL(static_cast<int>(Err::BadLength), static_cast<int>(run(f, Target::Firmware, pr, policy(), 0).err));
  TEST_ASSERT_EQUAL(static_cast<int>(Err::TooLarge), static_cast<int>(run(f, Target::Firmware, pr, policy(), 4001).err));
  TEST_ASSERT_EQUAL(0, f.pos);
  TEST_ASSERT_TRUE(f.events.empty());
}

static void test_fw_wrong_project_and_chip_are_refused_before_erase(void)
{
  Fake f;
  f.body = fwImage(2000, "other_project");
  Progress pr;
  TEST_ASSERT_EQUAL(static_cast<int>(Err::WrongProject), static_cast<int>(run(f, Target::Firmware, pr).err));
  TEST_ASSERT_TRUE(f.events.empty());
  Fake g;
  g.body = fwImage(2000, "can_sniffer", "1.0.0", 5);  // ESP32-C3
  TEST_ASSERT_EQUAL(static_cast<int>(Err::WrongChip), static_cast<int>(run(g, Target::Firmware, pr).err));
  TEST_ASSERT_TRUE(g.events.empty());
}

static void test_fw_downgrade_and_reject_verdicts(void)
{
  Fake f;
  f.body = fwImage(2000);
  f.verdict = Verdict::Downgrade;
  Progress pr;
  Result r = run(f, Target::Firmware, pr);
  TEST_ASSERT_EQUAL(static_cast<int>(Err::Downgrade), static_cast<int>(r.err));
  TEST_ASSERT_TRUE(f.events.empty());
  Fake g;
  g.body = fwImage(2000);
  g.verdict = Verdict::Reject;
  Result s = run(g, Target::Firmware, pr);
  TEST_ASSERT_EQUAL(static_cast<int>(Err::Rejected), static_cast<int>(s.err));
  TEST_ASSERT_EQUAL_STRING("too old", s.why);
  TEST_ASSERT_TRUE(g.events.empty());
}

static void test_fw_without_verify_callback_accepts(void)
{
  Fake f;
  f.body = fwImage(2000);
  Ops o = opsFor(f);
  o.verify = nullptr;
  uint8_t buf[512];
  Progress pr;
  Result r = receive(Target::Firmware, 2000, policy(), o, buf, sizeof(buf), pr);
  TEST_ASSERT_EQUAL(static_cast<int>(Err::None), static_cast<int>(r.err));
}

static void test_fw_stall_aborts_and_reports_stall(void)
{
  Fake f;
  f.body = fwImage(2000);
  f.stallAt = 1000;
  f.msPerRecv = 1000;
  Progress pr;
  Result r = run(f, Target::Firmware, pr);
  TEST_ASSERT_EQUAL(static_cast<int>(Err::Stall), static_cast<int>(r.err));
  TEST_ASSERT_TRUE(has(f, "fwAbort"));
  TEST_ASSERT_FALSE(has(f, "fwEnd"));
  TEST_ASSERT_EQUAL(static_cast<int>(State::Error), static_cast<int>(pr.state.load()));
}

static void test_stall_before_the_head_completes_touches_no_flash(void)
{
  Fake f;
  f.body = fwImage(2000);
  f.stallAt = 100;
  f.msPerRecv = 5000;
  Progress pr;
  TEST_ASSERT_EQUAL(static_cast<int>(Err::Stall), static_cast<int>(run(f, Target::Firmware, pr).err));
  TEST_ASSERT_TRUE(f.events.empty());
}

static void test_fw_slow_trickle_hits_the_total_timeout(void)
{
  Fake f;
  f.body = fwImage(4000);
  f.chunk = 10;
  f.msPerRecv = 2000;  // always progressing, never idle, but 400 recvs take 800 s
  Progress pr;
  Result r = run(f, Target::Firmware, pr);
  TEST_ASSERT_EQUAL(static_cast<int>(Err::Timeout), static_cast<int>(r.err));
  TEST_ASSERT_TRUE(has(f, "fwAbort"));
}

static void test_fw_disconnect_mid_body_aborts(void)
{
  Fake f;
  f.body = fwImage(2000);
  f.dropAt = 1500;
  Progress pr;
  Result r = run(f, Target::Firmware, pr);
  TEST_ASSERT_EQUAL(static_cast<int>(Err::Disconnect), static_cast<int>(r.err));
  TEST_ASSERT_TRUE(has(f, "fwAbort"));
  TEST_ASSERT_FALSE(has(f, "fwEnd"));
}

static void test_fw_disconnect_during_head_touches_no_flash(void)
{
  Fake f;
  f.body = fwImage(2000);
  f.dropAt = 100;
  Progress pr;
  TEST_ASSERT_EQUAL(static_cast<int>(Err::Disconnect), static_cast<int>(run(f, Target::Firmware, pr).err));
  TEST_ASSERT_TRUE(f.events.empty());
}

static void test_fw_flash_write_error_aborts(void)
{
  Fake f;
  f.body = fwImage(2000);
  f.failWriteAfter = 1000;
  Progress pr;
  Result r = run(f, Target::Firmware, pr);
  TEST_ASSERT_EQUAL(static_cast<int>(Err::FlashFail), static_cast<int>(r.err));
  TEST_ASSERT_TRUE(has(f, "fwAbort"));
}

static void test_fw_begin_failures(void)
{
  Fake f;
  f.body = fwImage(2000);
  f.beginRc = 1;  // no update partition
  Progress pr;
  TEST_ASSERT_EQUAL(static_cast<int>(Err::Unavailable), static_cast<int>(run(f, Target::Firmware, pr).err));
  Fake g;
  g.body = fwImage(2000);
  g.beginRc = -5;  // erase failed
  TEST_ASSERT_EQUAL(static_cast<int>(Err::FlashFail), static_cast<int>(run(g, Target::Firmware, pr).err));
  TEST_ASSERT_FALSE(has(g, "fwEnd"));
}

static void test_fw_end_rejecting_the_image_is_bad_image_and_not_aborted_twice(void)
{
  Fake f;
  f.body = fwImage(2000);
  f.endRc = 1;
  Progress pr;
  TEST_ASSERT_EQUAL(static_cast<int>(Err::BadImage), static_cast<int>(run(f, Target::Firmware, pr).err));
  TEST_ASSERT_FALSE(has(f, "fwAbort"));  // esp_ota_end already released the handle
  Fake g;
  g.body = fwImage(2000);
  g.endRc = -7;
  TEST_ASSERT_EQUAL(static_cast<int>(Err::FlashFail), static_cast<int>(run(g, Target::Firmware, pr).err));
}

static void test_fw_recv_returning_more_than_asked_is_refused(void)
{
  Fake f;
  f.body = fwImage(2000);
  Ops o = opsFor(f);
  o.recv = [](void*, uint8_t*, size_t len) { return static_cast<int>(len + 1); };
  uint8_t buf[512];
  Progress pr;
  Result r = receive(Target::Firmware, 2000, policy(), o, buf, sizeof(buf), pr);
  TEST_ASSERT_EQUAL(static_cast<int>(Err::FlashFail), static_cast<int>(r.err));
}

static void test_buffer_too_small_for_the_head_is_refused(void)
{
  Fake f;
  f.body = fwImage(2000);
  Progress pr;
  Result r = run(f, Target::Firmware, pr, policy(), SIZE_MAX, 100);
  TEST_ASSERT_EQUAL(static_cast<int>(Err::Unavailable), static_cast<int>(r.err));
  TEST_ASSERT_TRUE(f.events.empty());
}

static void test_www_happy_path_commits_sequence_last(void)
{
  Fake f;
  auto payload = somePayload(900);
  f.body = webBundle(payload);
  f.chunk = 50;
  Progress pr;
  Result r = run(f, Target::Www, pr);
  TEST_ASSERT_EQUAL(static_cast<int>(Err::None), static_cast<int>(r.err));
  TEST_ASSERT_EQUAL_STRING("wwwBegin:964", f.events.front().c_str());
  TEST_ASSERT_EQUAL_STRING("wwwCommit", f.events.back().c_str());
  TEST_ASSERT_EQUAL_UINT32(11, f.committedSeq);
  TEST_ASSERT_EQUAL(static_cast<int>(State::Rebooting), static_cast<int>(pr.state.load()));
  // flash holds the bundle with the sequence field still erased; the payload is intact
  TEST_ASSERT_EQUAL_HEX8(0xFF, f.www[60]);
  TEST_ASSERT_EQUAL_HEX8(0xFF, f.www[63]);
  TEST_ASSERT_TRUE(0 == memcmp(&f.www[64], payload.data(), payload.size()));
  TEST_ASSERT_TRUE(0 == memcmp(&f.www[0], &f.body[0], 60));
}

static void test_www_client_supplied_sequence_is_never_written(void)
{
  Fake f;
  f.body = webBundle(somePayload(100));
  put32(&f.body[60], 0x12345678);
  Progress pr;
  TEST_ASSERT_EQUAL(static_cast<int>(Err::None), static_cast<int>(run(f, Target::Www, pr).err));
  TEST_ASSERT_EQUAL_HEX8(0xFF, f.www[60]);
  TEST_ASSERT_EQUAL_HEX8(0xFF, f.www[61]);
}

static void test_www_crc_mismatch_aborts_without_commit(void)
{
  Fake f;
  f.body = webBundle(somePayload(900), "can_sniffer", "2.0.1", 1, 1);
  Progress pr;
  Result r = run(f, Target::Www, pr);
  TEST_ASSERT_EQUAL(static_cast<int>(Err::BadCrc), static_cast<int>(r.err));
  TEST_ASSERT_TRUE(has(f, "wwwAbort"));
  TEST_ASSERT_FALSE(has(f, "wwwCommit"));
}

static void test_www_size_mismatch_is_bad_image_before_erase(void)
{
  Fake f;
  f.body = webBundle(somePayload(900));
  Progress pr;
  TEST_ASSERT_EQUAL(static_cast<int>(Err::BadImage), static_cast<int>(run(f, Target::Www, pr, policy(), f.body.size() + 1).err));
  TEST_ASSERT_EQUAL(static_cast<int>(Err::BadImage), static_cast<int>(run(f, Target::Www, pr, policy(), f.body.size() - 1).err));
  TEST_ASSERT_FALSE(hasPrefix(f, "wwwBegin"));
}

static void test_www_wrong_project_incompatible_api_and_reject(void)
{
  Fake f;
  f.body = webBundle(somePayload(100), "other");
  Progress pr;
  TEST_ASSERT_EQUAL(static_cast<int>(Err::WrongProject), static_cast<int>(run(f, Target::Www, pr).err));
  Fake g;
  g.body = webBundle(somePayload(100), "can_sniffer", "2.0.1", 2);
  TEST_ASSERT_EQUAL(static_cast<int>(Err::Incompatible), static_cast<int>(run(g, Target::Www, pr).err));
  Fake h;
  h.body = webBundle(somePayload(100));
  h.verdict = Verdict::Reject;
  TEST_ASSERT_EQUAL(static_cast<int>(Err::Rejected), static_cast<int>(run(h, Target::Www, pr).err));
  TEST_ASSERT_EQUAL(static_cast<int>(Target::Www), static_cast<int>(h.seen.target));
  TEST_ASSERT_EQUAL_STRING("2.0.1", h.seen.version);
  TEST_ASSERT_TRUE(f.events.empty() && g.events.empty() && h.events.empty());
}

static void test_www_oversize_is_refused(void)
{
  Fake f;
  f.body = webBundle(somePayload(2000));  // 2064 > maxWww 2000
  Progress pr;
  TEST_ASSERT_EQUAL(static_cast<int>(Err::TooLarge), static_cast<int>(run(f, Target::Www, pr).err));
  TEST_ASSERT_TRUE(f.events.empty());
}

static void test_www_disconnect_and_write_error_and_commit_failure_abort(void)
{
  Progress pr;
  Fake f;
  f.body = webBundle(somePayload(900));
  f.dropAt = 700;
  TEST_ASSERT_EQUAL(static_cast<int>(Err::Disconnect), static_cast<int>(run(f, Target::Www, pr).err));
  TEST_ASSERT_TRUE(has(f, "wwwAbort"));
  TEST_ASSERT_FALSE(has(f, "wwwCommit"));
  Fake g;
  g.body = webBundle(somePayload(900));
  g.failWriteAfter = 500;
  TEST_ASSERT_EQUAL(static_cast<int>(Err::FlashFail), static_cast<int>(run(g, Target::Www, pr).err));
  TEST_ASSERT_TRUE(has(g, "wwwAbort"));
  Fake h;
  h.body = webBundle(somePayload(900));
  h.commitRc = -1;
  TEST_ASSERT_EQUAL(static_cast<int>(Err::FlashFail), static_cast<int>(run(h, Target::Www, pr).err));
  TEST_ASSERT_TRUE(has(h, "wwwAbort"));
}

static void test_www_stall_aborts(void)
{
  Fake f;
  f.body = webBundle(somePayload(900));
  f.stallAt = 500;
  f.msPerRecv = 4000;
  Progress pr;
  TEST_ASSERT_EQUAL(static_cast<int>(Err::Stall), static_cast<int>(run(f, Target::Www, pr).err));
  TEST_ASSERT_TRUE(has(f, "wwwAbort"));
}

static void test_www_begin_failure_has_no_abort_and_no_commit(void)
{
  Fake f;
  f.body = webBundle(somePayload(900));
  f.wwwBeginRc = -3;
  Progress pr;
  TEST_ASSERT_EQUAL(static_cast<int>(Err::FlashFail), static_cast<int>(run(f, Target::Www, pr).err));
  TEST_ASSERT_FALSE(has(f, "wwwCommit"));
}

static void test_progress_resets_between_attempts(void)
{
  Fake f;
  f.body = fwImage(2000);
  f.body[0] = 0;
  Progress pr;
  (void)run(f, Target::Firmware, pr);
  TEST_ASSERT_EQUAL(static_cast<int>(State::Error), static_cast<int>(pr.state.load()));
  Fake g;
  g.body = fwImage(2000);
  g.dropAt = 1500;  // fails after bytes were counted
  (void)run(g, Target::Firmware, pr);
  TEST_ASSERT_TRUE(pr.bytes.load() > 0);
  Fake h;
  h.body = fwImage(2000);
  (void)run(h, Target::Firmware, pr);
  TEST_ASSERT_EQUAL(static_cast<int>(Err::None), static_cast<int>(pr.error.load()));
  TEST_ASSERT_EQUAL_UINT32(2000, pr.bytes.load());
}

// ---------------------------------------------------------------- single flight, mapping, json

static void test_gate_allows_one_holder(void)
{
  Gate g;
  TEST_ASSERT_TRUE(g.tryEnter());
  TEST_ASSERT_TRUE(g.busy());
  TEST_ASSERT_FALSE(g.tryEnter());
  g.leave();
  TEST_ASSERT_FALSE(g.busy());
  TEST_ASSERT_TRUE(g.tryEnter());
}

static void test_every_error_maps_to_a_status_and_code(void)
{
  const Err all[] = {Err::Busy, Err::Refused, Err::BadLength, Err::TooLarge, Err::BadImage, Err::WrongProject, Err::WrongChip,
                     Err::Downgrade, Err::Rejected, Err::BadCrc, Err::Incompatible, Err::Stall, Err::Timeout,
                     Err::FlashFail, Err::Unavailable, Err::NotFound, Err::BadContentType};
  for (Err e : all)
  {
    Http h = httpFor(e);
    TEST_ASSERT_TRUE(h.status >= 400 && h.status < 600);
    TEST_ASSERT_NOT_NULL(h.code);
    TEST_ASSERT_NOT_NULL(h.reason);
  }
  TEST_ASSERT_EQUAL(409, httpFor(Err::Busy).status);
  TEST_ASSERT_EQUAL_STRING("OTA_BUSY", httpFor(Err::Busy).code);
  TEST_ASSERT_EQUAL(413, httpFor(Err::TooLarge).status);
  TEST_ASSERT_EQUAL(422, httpFor(Err::WrongChip).status);
  TEST_ASSERT_EQUAL_STRING("OTA_WRONG_CHIP", httpFor(Err::WrongChip).code);
  TEST_ASSERT_EQUAL(408, httpFor(Err::Stall).status);
  TEST_ASSERT_EQUAL_STRING("REQUEST_TIMEOUT", httpFor(Err::Timeout).code);
  TEST_ASSERT_EQUAL(415, httpFor(Err::BadContentType).status);
  TEST_ASSERT_EQUAL_STRING("BAD_CONTENT_TYPE", httpFor(Err::BadContentType).code);
  TEST_ASSERT_EQUAL(0, httpFor(Err::Disconnect).status);  // nobody to answer
}

static void test_error_body_shape_and_escaping(void)
{
  char out[kErrorBodyMax];
  size_t n = errorBody(httpFor(Err::Busy), nullptr, out, sizeof(out));
  TEST_ASSERT_EQUAL_STRING("{\"status\":\"error\",\"reason\":\"An update is already running\",\"code\":\"OTA_BUSY\"}", out);
  TEST_ASSERT_EQUAL(strlen(out), n);
  n = errorBody(httpFor(Err::Refused), "a \"quoted\"\\ line\nbreak", out, sizeof(out));
  TEST_ASSERT_NOT_NULL(strstr(out, "a \\\"quoted\\\"\\\\ line break"));
  TEST_ASSERT_EQUAL(strlen(out), n);
  char longReason[600];
  memset(longReason, 'x', sizeof(longReason) - 1);
  longReason[sizeof(longReason) - 1] = 0;
  n = errorBody(httpFor(Err::Refused), longReason, out, sizeof(out));
  TEST_ASSERT_TRUE(n > 0 && n < sizeof(out));
  TEST_ASSERT_EQUAL('}', out[n - 1]);  // truncated reason, still valid JSON
  char tiny[10];
  TEST_ASSERT_EQUAL(0, errorBody(httpFor(Err::Busy), nullptr, tiny, sizeof(tiny)));
}

static void test_status_json(void)
{
  Progress pr;
  char     out[256];
  size_t   n = statusJson(pr, false, nullptr, out, sizeof(out));
  TEST_ASSERT_EQUAL_STRING(
      "{\"state\":\"idle\",\"target\":null,\"bytes\":0,\"total\":0,\"error\":null,\"pending_verify\":false,\"web_version\":null}",
      out);
  TEST_ASSERT_EQUAL(strlen(out), n);
  pr.start(Target::Www, 1000);
  pr.bytes = 400;
  statusJson(pr, true, "2.0.1", out, sizeof(out));
  TEST_ASSERT_EQUAL_STRING(
      "{\"state\":\"receiving\",\"target\":\"www\",\"bytes\":400,\"total\":1000,\"error\":null,\"pending_verify\":true,\"web_version\":\"2.0.1\"}",
      out);
  pr.fail(Err::BadCrc);
  statusJson(pr, false, nullptr, out, sizeof(out));
  TEST_ASSERT_NOT_NULL(strstr(out, "\"state\":\"error\""));
  TEST_ASSERT_NOT_NULL(strstr(out, "\"error\":\"OTA_BAD_CRC\""));
  TEST_ASSERT_EQUAL(0, statusJson(pr, false, nullptr, out, 20));
}

static void test_status_json_drops_an_unsafe_web_version(void)
{
  Progress pr;
  char     out[256];
  statusJson(pr, false, "bad\"ver", out, sizeof(out));
  TEST_ASSERT_NOT_NULL(strstr(out, "\"web_version\":null"));
}

static void test_content_type_octet(void)
{
  TEST_ASSERT_TRUE(contentTypeIsOctet("application/octet-stream"));
  TEST_ASSERT_TRUE(contentTypeIsOctet("Application/Octet-Stream; charset=binary"));
  TEST_ASSERT_FALSE(contentTypeIsOctet("application/json"));
  TEST_ASSERT_FALSE(contentTypeIsOctet("application/octet-streamx"));
  TEST_ASSERT_FALSE(contentTypeIsOctet(""));
  TEST_ASSERT_FALSE(contentTypeIsOctet(nullptr));
}

extern "C" void run_ota_core_tests(void)
{
  RUN_TEST(test_crc32_check_value);
  RUN_TEST(test_crc32_incremental_equals_one_shot);
  RUN_TEST(test_fw_head_valid);
  RUN_TEST(test_fw_head_short_is_bad_image);
  RUN_TEST(test_fw_head_bad_image_magic);
  RUN_TEST(test_fw_head_bad_descriptor_magic);
  RUN_TEST(test_fw_head_unterminated_project_is_bad_image);
  RUN_TEST(test_web_header_golden_bytes);
  RUN_TEST(test_web_header_tool_output);
  RUN_TEST(test_web_header_rejects_short_magic_format_length_strings);
  RUN_TEST(test_web_header_build_round_trip);
  RUN_TEST(test_scan_blank_flash_has_no_active_slot);
  RUN_TEST(test_scan_torn_slot_is_ignored);
  RUN_TEST(test_scan_single_valid_slot);
  RUN_TEST(test_scan_both_valid_highest_sequence_wins);
  RUN_TEST(test_scan_equal_sequence_prefers_slot_zero);
  RUN_TEST(test_scan_newer_slot_with_bad_crc_falls_back_to_older);
  RUN_TEST(test_scan_bundle_for_other_project_or_newer_api_is_not_served);
  RUN_TEST(test_scan_length_beyond_slot_is_invalid);
  RUN_TEST(test_scan_missing_slot_partition);
  RUN_TEST(test_target_slot_is_the_inactive_one);
  RUN_TEST(test_fw_happy_path_writes_every_byte_in_order);
  RUN_TEST(test_fw_bad_magic_touches_no_flash);
  RUN_TEST(test_fw_shorter_than_head_is_bad_image_without_reading);
  RUN_TEST(test_fw_zero_length_and_oversize_are_refused_before_reading);
  RUN_TEST(test_fw_wrong_project_and_chip_are_refused_before_erase);
  RUN_TEST(test_fw_downgrade_and_reject_verdicts);
  RUN_TEST(test_fw_without_verify_callback_accepts);
  RUN_TEST(test_fw_stall_aborts_and_reports_stall);
  RUN_TEST(test_stall_before_the_head_completes_touches_no_flash);
  RUN_TEST(test_fw_slow_trickle_hits_the_total_timeout);
  RUN_TEST(test_fw_disconnect_mid_body_aborts);
  RUN_TEST(test_fw_disconnect_during_head_touches_no_flash);
  RUN_TEST(test_fw_flash_write_error_aborts);
  RUN_TEST(test_fw_begin_failures);
  RUN_TEST(test_fw_end_rejecting_the_image_is_bad_image_and_not_aborted_twice);
  RUN_TEST(test_fw_recv_returning_more_than_asked_is_refused);
  RUN_TEST(test_buffer_too_small_for_the_head_is_refused);
  RUN_TEST(test_www_happy_path_commits_sequence_last);
  RUN_TEST(test_www_client_supplied_sequence_is_never_written);
  RUN_TEST(test_www_crc_mismatch_aborts_without_commit);
  RUN_TEST(test_www_size_mismatch_is_bad_image_before_erase);
  RUN_TEST(test_www_wrong_project_incompatible_api_and_reject);
  RUN_TEST(test_www_oversize_is_refused);
  RUN_TEST(test_www_disconnect_and_write_error_and_commit_failure_abort);
  RUN_TEST(test_www_stall_aborts);
  RUN_TEST(test_www_begin_failure_has_no_abort_and_no_commit);
  RUN_TEST(test_progress_resets_between_attempts);
  RUN_TEST(test_gate_allows_one_holder);
  RUN_TEST(test_every_error_maps_to_a_status_and_code);
  RUN_TEST(test_error_body_shape_and_escaping);
  RUN_TEST(test_status_json);
  RUN_TEST(test_status_json_drops_an_unsafe_web_version);
  RUN_TEST(test_content_type_octet);
}
