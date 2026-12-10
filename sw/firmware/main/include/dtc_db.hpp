// dtc_db.hpp: the DTC description file (DTC-BIN.1, docs/sd-card.md). No ESP-IDF includes, so host tests feed it
// hostile files. Record 0 is the header, records 1..count are sorted by code.
//   header: "#DTC" | version u8 = 1 | 0 | record size u16 LE = 128 | record count u32 LE | 116 bytes reserved (zero)
//   record: code, 5 ASCII chars + NUL | description, 122 bytes, NUL padded
// '#' sorts before every code letter, so the header is never matched as a code.
#pragma once

#include <cstddef>
#include <cstdint>
#include <cstring>

namespace dtc_db
{

constexpr size_t   kRecordSize = 128;
constexpr size_t   kCodeField  = 6;
constexpr size_t   kDescField  = kRecordSize - kCodeField;
constexpr size_t   kDescBuf    = kDescField + 1;
constexpr uint32_t kMaxRecords = 16384;  // 2 MB; bounds the search to 15 probes and every seek on a FAT chain
constexpr uint8_t  kVersion    = 1;
constexpr char     kMagic[4]   = {'#', 'D', 'T', 'C'};

struct Header
{
  bool        valid;
  bool        v1;      // magic and version match, even if the rest does not
  uint32_t    count;   // records after the header; 0 unless valid
  const char* reason;  // nullptr when valid
};

// `head` holds the first `headLen` bytes of a file of `fileSize` bytes (at most kRecordSize are read).
inline Header check(const uint8_t* head, size_t headLen, uint64_t fileSize)
{
  if (fileSize == 0)
  {
    return {false, false, 0, "Empty file"};
  }
  if (head == nullptr || headLen < kRecordSize || fileSize < kRecordSize)
  {
    return {false, false, 0, "File too small for a header"};
  }
  if (memcmp(head, kMagic, sizeof(kMagic)) != 0)
  {
    return {false, false, 0, "Not a DTC file (no #DTC header)"};
  }
  if (head[4] != kVersion)
  {
    return {false, false, 0, "Unsupported format version"};
  }
  const uint32_t recordSize = head[6] | (head[7] << 8);
  const uint32_t count      = head[8] | (head[9] << 8) | (head[10] << 16) | (static_cast<uint32_t>(head[11]) << 24);
  if (recordSize != kRecordSize)
  {
    return {false, true, 0, "Unsupported record size"};
  }
  if (count == 0)
  {
    return {false, true, 0, "No records"};
  }
  if (count > kMaxRecords)
  {
    return {false, true, 0, "Too many records (over 16384)"};
  }
  if (fileSize != static_cast<uint64_t>(kRecordSize) * (1u + count))
  {
    return {false, true, 0, "File size does not match the record count"};
  }
  return {true, true, count, nullptr};
}

// Replaces every byte outside printable ASCII with '?', up to the first NUL.
inline void sanitize(char* s)
{
  for (; *s != '\0'; s++)
  {
    const unsigned char c = static_cast<unsigned char>(*s);
    if (c < 0x20 || c > 0x7E)
    {
      *s = '?';
    }
  }
}

enum class Lookup
{
  Found,
  NotFound,
  ReadError
};

// Binary search over records 1..count. read(offset, buf, len) returns true only for exactly len bytes. An unsorted file
// gives a wrong answer, never more than log2(count) + 1 probes. out is a sanitized, NUL-terminated description.
template <typename Read>
Lookup find(Read& read, uint32_t count, const char* code, char (&out)[kDescBuf])
{
  out[0] = '\0';
  if (code == nullptr || strlen(code) != kCodeField - 1 || count > kMaxRecords)
  {
    return Lookup::NotFound;
  }
  uint32_t left = 1, right = count;
  while (left <= right)
  {
    const uint32_t mid = left + ((right - left) >> 1);
    char           rec[kCodeField];
    if (!read(mid * static_cast<uint32_t>(kRecordSize), rec, kCodeField))
    {
      return Lookup::ReadError;
    }
    const int cmp = memcmp(rec, code, kCodeField - 1);
    if (cmp == 0)
    {
      if (!read(mid * static_cast<uint32_t>(kRecordSize) + kCodeField, out, kDescField))
      {
        out[0] = '\0';
        return Lookup::ReadError;
      }
      out[kDescField] = '\0';
      sanitize(out);
      return Lookup::Found;
    }
    if (cmp < 0)
    {
      left = mid + 1;
    }
    else
    {
      right = mid - 1;  // mid >= 1, so right >= 0 and the loop ends at left = 1 > 0
    }
  }
  return Lookup::NotFound;
}

}  // namespace dtc_db
