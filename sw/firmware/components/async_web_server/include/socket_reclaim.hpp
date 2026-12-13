#pragma once

// Which socket to close when the httpd socket table fills (WS-DROP, card 317). No ESP-IDF includes, so the host tests
// include this header directly.
//
// Why not IDF's lru_purge_enable: it never closes a socket that holds an async request, so with every HTTP socket busy
// the WebSocket is its only candidate and the live stream drops. This picks the oldest idle HTTP socket instead and
// otherwise closes nothing: the next connection then waits in the listen backlog until a socket frees.

#include <cstddef>
#include <cstdint>

namespace socket_reclaim
{
struct Slot
{
    int      fd;
    bool     ws;         // upgraded WebSocket: never closed here
    bool     busy;       // holds a request in flight
    bool     closing;    // already shut down, waiting for httpd to reap it
    uint32_t lastUseMs;  // last request or open, in a wrapping ms clock
    bool     served;     // has sent at least one request; false while a fresh connection's first request is in transit
};

// A connection that has not sent its first request is left alone this long: closing it would fail that request.
constexpr uint32_t kFreshGraceMs = 2000;

// The fd to close, or -1. Only when `count` reaches `capacity`; never `newFd`, a WebSocket, a busy or a closing socket,
// nor one that has not sent a request yet unless it has been silent for longer than kFreshGraceMs.
inline int pickVictim(const Slot* slots, size_t count, size_t capacity, int newFd, uint32_t nowMs)
{
    if (slots == nullptr || capacity == 0 || count < capacity)
    {
        return -1;
    }
    int      victim = -1;
    uint32_t oldest = 0;
    for (size_t i = 0; i < count; i++)
    {
        const Slot& s = slots[i];
        if (s.fd < 0 || s.fd == newFd || s.ws || s.busy || s.closing)
        {
            continue;
        }
        const uint32_t age = nowMs - s.lastUseMs;  // unsigned: correct across the 49-day wrap
        if (!s.served && age <= kFreshGraceMs)
        {
            continue;
        }
        if (victim < 0 || age > oldest)
        {
            victim = s.fd;
            oldest = age;
        }
    }
    return victim;
}
}  // namespace socket_reclaim
