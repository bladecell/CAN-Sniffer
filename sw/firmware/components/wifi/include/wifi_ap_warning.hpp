#pragma once

#include <atomic>

namespace wifi
{
class ApWarning
{
public:
    void publish(bool hasAP, bool openAuth)
    {
        open.store(hasAP && openAuth, std::memory_order_relaxed);
    }

    bool isOpen() const
    {
        return open.load(std::memory_order_relaxed);
    }

private:
    std::atomic<bool> open{false};
};
}
