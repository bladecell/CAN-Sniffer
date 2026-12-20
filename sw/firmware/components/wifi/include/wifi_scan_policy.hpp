#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>

namespace wifi_scan
{
constexpr size_t  kMaxResults = 20;
constexpr int64_t kDeadlineUs = 5000000;
constexpr int64_t kCooldownUs = 10000000;
constexpr int64_t kCacheUs    = 30000000;

// Holds a flag true for a scope and clears it on every exit, so a failed teardown cannot leave the flag stuck.
class FlagScope
{
public:
    explicit FlagScope(std::atomic<bool>& flag) : flag_(flag) { flag_.store(true); }
    ~FlagScope() { flag_.store(false); }
    FlagScope(const FlagScope&) = delete;
    FlagScope& operator=(const FlagScope&) = delete;

private:
    std::atomic<bool>& flag_;
};

// The owner must drain an aborted scan before arming again; this gate rejects duplicate/closed-epoch events only.
class CompletionGate
{
public:
    void arm()
    {
        armed.store(true);
    }
    void close()
    {
        armed.store(false);
    }
    bool accept()
    {
        return armed.exchange(false);
    }

private:
    std::atomic<bool> armed{false};
};

// STA-to-AP fallback must not reconfigure the driver until the old STA_STOP event has been dispatched; the stop is
// asynchronous and a start queued behind it makes esp_netif fail with ESP_ERR_WIFI_STOP_STATE. One-shot: the stop
// event and the bounded timeout both call complete(), and only the first one proceeds.
constexpr int64_t kApSwitchWaitUs = 100000;

class ApSwitchGate
{
public:
    // Returns true when the caller may proceed at once (the driver was not running, so no stop event will come).
    bool begin(bool driverWasRunning, int64_t nowUs)
    {
        deadlineUs.store(nowUs + kApSwitchWaitUs);
        pendingFlag.store(driverWasRunning);
        return !driverWasRunning;
    }
    bool complete()
    {
        return pendingFlag.exchange(false);
    }
    // Timeout path: a RESUME armed before begin() arrives early and must not count.
    bool completeOnTimeout(int64_t nowUs)
    {
        return nowUs >= deadlineUs.load() && pendingFlag.exchange(false);
    }
    void cancel()
    {
        pendingFlag.store(false);
    }
    bool pending() const
    {
        return pendingFlag.load();
    }

private:
    std::atomic<bool>    pendingFlag{false};
    std::atomic<int64_t> deadlineUs{0};
};

inline bool mayReconnect(bool apOnly, bool closing, bool scanning)
{
    return !apOnly && !closing && !scanning;
}

// STA-only with no SSID cannot connect (esp_wifi_connect fails at once), so no disconnect event ever drives the retry-then-AP fallback.
inline bool staNeedsApFallback(bool staOnly, bool ssidEmpty)
{
    return staOnly && ssidEmpty;
}

enum class Admission
{
    Ready,
    Busy,
    Down,
    Cooldown
};

inline Admission admit(bool running, bool active, bool fault, int64_t now, int64_t lastStart)
{
    if (!running || fault)
    {
        return Admission::Down;
    }
    if (active)
    {
        return Admission::Busy;
    }
    if (lastStart >= 0 && now - lastStart < kCooldownUs)
    {
        return Admission::Cooldown;
    }
    return Admission::Ready;
}

inline bool expired(int64_t now, int64_t completed)
{
    return now - completed >= kCacheUs;
}
inline bool deadlineReached(int64_t now, int64_t started)
{
    return now - started >= kDeadlineUs;
}

// SSIDs are bytes, not necessarily UTF-8. Keep exact bytes in hex; display replaces malformed UTF-8/control bytes.
inline void encodeSsid(const uint8_t* input, size_t capacity, char (&text)[33], char (&hex)[65])
{
    constexpr char digits[] = "0123456789abcdef";
    size_t         n        = 0;
    while (n < capacity && n < 32 && input[n] != 0)
    {
        ++n;
    }
    for (size_t i = 0; i < n; ++i)
    {
        hex[2 * i]     = digits[input[i] >> 4];
        hex[2 * i + 1] = digits[input[i] & 15];
    }
    hex[2 * n] = 0;
    size_t out = 0;
    for (size_t i = 0; i < n;)
    {
        const uint8_t c     = input[i];
        size_t        len   = c < 0x80                 ? 1
                              : c >= 0xc2 && c <= 0xdf ? 2
                              : c >= 0xe0 && c <= 0xef ? 3
                              : c >= 0xf0 && c <= 0xf4 ? 4
                                                       : 0;
        bool          valid = len != 0 && len <= n - i && c >= 0x20 && c != 0x7f;
        for (size_t j = 1; valid && j < len; ++j)
        {
            valid = (input[i + j] & 0xc0) == 0x80;
        }
        if (valid && len >= 3)
        {
            valid = !(c == 0xe0 && input[i + 1] < 0xa0) && !(c == 0xed && input[i + 1] >= 0xa0) &&
                    !(c == 0xf0 && input[i + 1] < 0x90) && !(c == 0xf4 && input[i + 1] >= 0x90);
        }
        if (!valid)
        {
            text[out++] = '?';
            ++i;
        }
        else
        {
            for (size_t j = 0; j < len; ++j)
            {
                text[out++] = static_cast<char>(input[i++]);
            }
        }
    }
    text[out] = 0;
}
}  // namespace wifi_scan
