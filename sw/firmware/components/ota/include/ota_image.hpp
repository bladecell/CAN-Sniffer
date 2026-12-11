#pragma once

// Image formats the OTA component reads: the firmware image head, the web bundle header and the choice between the two web
// slots. Pure C++ (no ESP-IDF includes), host-tested in test_ota_core.cpp. Every length and index comes from the network or
// from flash, so everything is bounds-checked and strings must carry their NUL inside their field.

#include <cstddef>
#include <cstdint>
#include <cstring>

namespace ota
{
enum class Target : uint8_t { None, Firmware, Www };

enum class Err : uint8_t
{
  None,
  Busy,           // an update is already running
  Refused,        // the app said it is not safe to start
  BadLength,      // no Content-Length, or zero
  TooLarge,
  BadImage,       // short, bad magic, bad format, length mismatch, ESP-IDF image check failed
  WrongProject,
  WrongChip,
  Downgrade,      // app policy said this version is too old
  Rejected,       // app policy said no for another reason
  BadCrc,         // web bundle payload CRC32
  Incompatible,   // web bundle needs a newer firmware API level
  Stall,          // no data for the idle timeout
  Timeout,        // total time exceeded
  Disconnect,     // the client went away: nobody to answer
  FlashFail,      // erase, write or commit failed
  Unavailable,    // no update partition, bad buffer, component not running
  NotFound,       // this build has no web slots
  BadContentType, // not application/octet-stream
};

// ---------------------------------------------------------------- CRC32 (IEEE 802.3, as zlib and the ROM crc32_le)

class Crc32
{
public:
  void update(const uint8_t* p, size_t n)
  {
    for (size_t i = 0; i < n; ++i)
    {
      c_ ^= p[i];
      for (int k = 0; k < 8; ++k) { c_ = (c_ >> 1) ^ (0xEDB88320u & (0u - (c_ & 1u))); }
    }
  }
  uint32_t value() const { return ~c_; }

private:
  uint32_t c_ = 0xFFFFFFFFu;
};

// ---------------------------------------------------------------- firmware image head

// esp_image_header_t (24 bytes) + first esp_image_segment_header_t (8) + esp_app_desc_t (256), see esp_app_format.h.
constexpr size_t   kFwHeadBytes   = 288;
constexpr size_t   kFwDescOffset  = 32;
constexpr uint8_t  kFwImageMagic  = 0xE9;
constexpr uint32_t kFwDescMagic   = 0xABCD5432u;

struct FwInfo
{
  char     project[33];
  char     version[33];
  uint16_t chipId;
};

// True when p[0..32) holds a NUL.
inline bool terminated(const uint8_t* p, size_t field)
{
  return memchr(p, 0, field) != nullptr;
}

inline uint32_t rd32(const uint8_t* p)
{
  return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) | (static_cast<uint32_t>(p[2]) << 16) |
         (static_cast<uint32_t>(p[3]) << 24);
}
inline uint16_t rd16(const uint8_t* p) { return static_cast<uint16_t>(p[0] | (p[1] << 8)); }
inline void     wr32(uint8_t* p, uint32_t x) { for (int i = 0; i < 4; ++i) { p[i] = static_cast<uint8_t>(x >> (8 * i)); } }
inline void     wr16(uint8_t* p, uint16_t x) { p[0] = static_cast<uint8_t>(x); p[1] = static_cast<uint8_t>(x >> 8); }

inline Err parseFirmwareHead(const uint8_t* p, size_t n, FwInfo* out)
{
  if (p == nullptr || out == nullptr || n < kFwHeadBytes) { return Err::BadImage; }
  if (p[0] != kFwImageMagic) { return Err::BadImage; }
  const uint8_t* d = p + kFwDescOffset;
  if (rd32(d) != kFwDescMagic) { return Err::BadImage; }
  if (!terminated(d + 16, 32) || !terminated(d + 48, 32)) { return Err::BadImage; }
  memset(out, 0, sizeof(*out));
  memcpy(out->version, d + 16, 32);
  memcpy(out->project, d + 48, 32);
  out->chipId = rd16(p + 12);
  return Err::None;
}

// ---------------------------------------------------------------- web bundle header

constexpr size_t   kWebHeaderBytes = 64;
constexpr uint32_t kWebMagic       = 0x42575743u;  // bytes 43 57 57 42 ("CWWB")
constexpr uint16_t kWebFormat      = 1;
constexpr uint32_t kSeqUnset       = 0xFFFFFFFFu;  // the erased sequence word: written last, so unset means torn
constexpr size_t   kSeqOffset      = 60;
constexpr size_t   kWebProjectLen  = 24;
constexpr size_t   kWebVersionLen  = 16;

struct WebHeader
{
  uint16_t format;
  uint32_t length;
  uint32_t crc;
  char     project[kWebProjectLen + 1];
  char     version[kWebVersionLen + 1];
  uint16_t fwApi;
  uint32_t seq;
};

inline bool versionCharOk(char c)
{
  return (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '.' || c == '_' || c == '+' ||
         c == '-';
}
inline bool versionOk(const char* v)
{
  if (v == nullptr || v[0] == '\0') { return false; }
  for (const char* c = v; *c != '\0'; ++c)
  {
    if (!versionCharOk(*c)) { return false; }
  }
  return true;
}

inline Err parseWebHeader(const uint8_t* p, size_t n, WebHeader* out)
{
  if (p == nullptr || out == nullptr || n < kWebHeaderBytes) { return Err::BadImage; }
  if (rd32(p) != kWebMagic) { return Err::BadImage; }
  if (rd16(p + 4) != kWebFormat) { return Err::BadImage; }
  if (rd32(p + 8) == 0) { return Err::BadImage; }
  if (!terminated(p + 16, kWebProjectLen) || !terminated(p + 40, kWebVersionLen)) { return Err::BadImage; }
  memset(out, 0, sizeof(*out));
  out->format = rd16(p + 4);
  out->length = rd32(p + 8);
  out->crc    = rd32(p + 12);
  memcpy(out->project, p + 16, kWebProjectLen);
  memcpy(out->version, p + 40, kWebVersionLen);
  out->fwApi = rd16(p + 56);
  out->seq   = rd32(p + 60);
  if (out->project[0] == '\0' || !versionOk(out->version)) { return Err::BadImage; }
  return Err::None;
}

inline void buildWebHeader(const WebHeader& h, uint8_t out[kWebHeaderBytes])
{
  memset(out, 0, kWebHeaderBytes);
  wr32(out, kWebMagic);
  wr16(out + 4, h.format);
  wr32(out + 8, h.length);
  wr32(out + 12, h.crc);
  memcpy(out + 16, h.project, strnlen(h.project, kWebProjectLen));
  memcpy(out + 40, h.version, strnlen(h.version, kWebVersionLen));
  wr16(out + 56, h.fwApi);
  wr32(out + 60, h.seq);
}

// ---------------------------------------------------------------- slot choice

struct SlotReader
{
  void* ctx;
  int (*read)(void* ctx, int slot, size_t off, uint8_t* buf, size_t len);  // 0 = ok
  size_t size[2];                                                         // 0 = this slot's partition is absent
};

struct WebPolicy
{
  const char* project;  // nullptr: any project
  uint16_t    fwApi;    // the running firmware's API level
};

struct Active
{
  int      slot   = -1;
  uint32_t seq    = 0;
  uint32_t length = 0;
  char     version[kWebVersionLen + 1] = {};
};

// A slot is valid when its header parses, its sequence was committed, the bundle is for this project and this API level, it
// fits the slot, and the payload CRC matches. The valid slot with the highest sequence wins (equal sequence: slot 0). An
// invalid newer slot never hides a valid older one. `scratch` is the read buffer for the CRC pass (at least 64 bytes).
inline Active scanSlots(const SlotReader& r, const WebPolicy& pol, uint8_t* scratch, size_t cap)
{
  Active best;
  if (scratch == nullptr || cap < kWebHeaderBytes || r.read == nullptr) { return best; }
  for (int s = 0; s < 2; ++s)
  {
    if (r.size[s] < kWebHeaderBytes) { continue; }
    WebHeader h;
    if (r.read(r.ctx, s, 0, scratch, kWebHeaderBytes) != 0) { continue; }
    if (parseWebHeader(scratch, kWebHeaderBytes, &h) != Err::None) { continue; }
    if (h.seq == kSeqUnset) { continue; }
    if (pol.project != nullptr && strcmp(h.project, pol.project) != 0) { continue; }
    if (h.fwApi > pol.fwApi) { continue; }
    if (h.length > r.size[s] - kWebHeaderBytes) { continue; }
    Crc32  crc;
    size_t off  = kWebHeaderBytes;
    size_t left = h.length;
    bool   ok   = true;
    while (left > 0)
    {
      const size_t n = left < cap ? left : cap;
      if (r.read(r.ctx, s, off, scratch, n) != 0) { ok = false; break; }
      crc.update(scratch, n);
      off += n;
      left -= n;
    }
    if (!ok || crc.value() != h.crc) { continue; }
    if (best.slot < 0 || h.seq > best.seq)
    {
      best.slot   = s;
      best.seq    = h.seq;
      best.length = h.length;
      memcpy(best.version, h.version, sizeof(best.version));
    }
  }
  return best;
}

// The slot a new bundle goes to: never the one being served.
inline int targetSlot(const Active& a) { return a.slot == 0 ? 1 : 0; }

// 0 when the counter is exhausted (kSeqUnset is not a sequence).
inline uint32_t nextSeq(const Active& a)
{
  if (a.slot < 0) { return 1; }
  return a.seq >= kSeqUnset - 1 ? 0 : a.seq + 1;
}

}  // namespace ota
