#pragma once

#include <cstddef>

// Text taken from a stored core dump (task name, panic reason). The dump was written by a crashing system, so a field may be
// unterminated or hold any byte. No ESP-IDF includes: host tests cover it.
namespace crash_dump_text
{
// Copies src up to its first NUL or srcLen bytes, truncated to cap - 1. Tab, CR and LF become a space (the watchdog reason
// is several lines), other control and non-ASCII bytes '?'. dst is always terminated when cap > 0.
inline void copyPrintable(char* dst, size_t cap, const char* src, size_t srcLen)
{
  if (dst == nullptr || cap == 0)
  {
    return;
  }
  size_t n = 0;
  for (; src != nullptr && n < srcLen && n + 1 < cap && src[n] != '\0'; ++n)
  {
    const unsigned char c = static_cast<unsigned char>(src[n]);
    if (c == '\n' || c == '\r' || c == '\t')
    {
      dst[n] = ' ';
    }
    else if (c < 0x20 || c > 0x7e)
    {
      dst[n] = '?';
    }
    else
    {
      dst[n] = static_cast<char>(c);
    }
  }
  dst[n] = '\0';
}
}  // namespace crash_dump_text
