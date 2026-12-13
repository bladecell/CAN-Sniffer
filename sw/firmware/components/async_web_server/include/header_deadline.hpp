#pragma once

// B27: bounds how long one request head may take to arrive. IDF's httpd reads the head in blocking 128-byte blocks on
// its single task, and every received byte restarts the recv timeout, so a client sending a byte per second holds the
// whole server. No ESP-IDF includes, so the host tests include this header directly.

#include <cstdint>

namespace header_deadline
{
constexpr uint32_t kMaxHeadMs = 3000;

// `startMs` is the arrival time of the first byte of the head being read, 0 when none is in progress (a real start is
// never stored as 0). Call after every recv that returned `gotData` bytes. True when the head has been arriving for
// longer than kMaxHeadMs and the socket must be failed.
inline bool expired(uint32_t& startMs, bool gotData, uint32_t nowMs)
{
    if (!gotData)
    {
        return false;
    }
    if (startMs == 0)
    {
        startMs = nowMs != 0 ? nowMs : 1;
        return false;
    }
    return nowMs - startMs > kMaxHeadMs;  // unsigned: correct across the 49-day wrap
}
}  // namespace header_deadline
