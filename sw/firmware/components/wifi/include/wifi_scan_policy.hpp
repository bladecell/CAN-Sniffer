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

// The adapter holds the lifecycle lock for driver actions. Busy events can only defer work.
class ReconnectController
{
public:
    enum class StaEvent { Disconnected, Resume, Other };
    enum class Action
    {
        None, NotifyDisconnected, PostResume, ArmRetry, RetrySta, StartApSwitch, CheckApTimeout, FinishApSwitch
    };

    struct Context
    {
        bool busy;  // Lifecycle lock unavailable or scan still active.
        const std::atomic<bool>& closing;
        const std::atomic<bool>& deinitializing;
    };

    Action onStaEvent(StaEvent event, const Context& context, bool apOnly, bool retriesExhausted = false)
    {
        if (context.closing.load()) { return Action::None; }
        if (context.busy) { return defer(context.closing); }
        if (event == StaEvent::Resume && apSwitch_.pending()) { return Action::CheckApTimeout; }

        const bool closed = context.closing.load();
        if (apOnly || closed)
        {
            if (event != StaEvent::Disconnected) { clearReconnect(); }
            return Action::None;
        }
        if (event == StaEvent::Disconnected) { return Action::NotifyDisconnected; }
        if (event != StaEvent::Resume || !pending_.exchange(false)) { return Action::None; }
        return retriesExhausted ? Action::StartApSwitch : Action::RetrySta;
    }

    Action onDisconnectNotified(const std::atomic<bool>& closing)
    {
        pending_.store(true);
        return onResumeRequested(closing);
    }

    Action onResumeRequested(const std::atomic<bool>& closing) const
    {
        return !closing.load() && pending_.load() ? Action::PostResume : Action::None;
    }

    Action defer(const std::atomic<bool>& closing)
    {
        pending_.store(true);
        return closing.load() ? Action::None : Action::ArmRetry;
    }

    bool canStartApSwitch(const Context& context)
    {
        if (context.busy || context.closing.load() || context.deinitializing.load())
        {
            pending_.store(!context.closing.load());
            return false;
        }
        return true;
    }

    Action onApDriverStopped(bool wasRunning, int64_t nowUs, const std::atomic<bool>& closing)
    {
        return apSwitch_.begin(wasRunning, nowUs) ? Action::FinishApSwitch : defer(closing);
    }

    template <typename Clock>
    Action onApCompletion(const Context& context, bool timeout, Clock nowUs)
    {
        if (context.busy) { return apSwitch_.pending() ? defer(context.closing) : Action::None; }
        if (context.closing.load() || context.deinitializing.load())
        {
            cancelApSwitch();
            return Action::None;
        }
        const bool proceed = timeout ? apSwitch_.completeOnTimeout(nowUs()) : apSwitch_.complete();
        if (!proceed) { return timeout && apSwitch_.pending() ? defer(context.closing) : Action::None; }

        clearReconnect();
        return Action::FinishApSwitch;
    }

    void clearReconnect() { pending_.store(false); }
    void cancelApSwitch() { apSwitch_.cancel(); }
    bool apSwitchPending() const { return apSwitch_.pending(); }

private:
    std::atomic<bool> pending_{false};
    ApSwitchGate apSwitch_;
};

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
