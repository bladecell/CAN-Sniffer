#pragma once

#include <cstddef>
#include <initializer_list>

namespace ws_status_burst {

// The 1 Hz status frames share kMaxHigh dispatcher slots, and the HTTPD task frees a slot only after it sends. Sent back
// to back, the last frame of a burst is refused. A short pause before each later frame lets HTTPD drain.
inline constexpr unsigned kGapMs = 20;

template <typename Pause>
void sendSpaced(std::initializer_list<void (*)()> sends, Pause pause)
{
    bool first = true;
    for (auto send : sends)
    {
        if (!first) { pause(); }
        first = false;
        send();
    }
}

} // namespace ws_status_burst
