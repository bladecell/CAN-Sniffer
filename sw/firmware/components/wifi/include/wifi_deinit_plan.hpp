#pragma once

#include "wifi_scan_policy.hpp"

namespace wifi_scan
{
// The WIFI::deinit() step order. Ops steps return 0 on success, are idempotent (a step already done is a no-op) and
// report their first failure, so a retry resumes where the last attempt stopped. The flag clears on every exit.
template <class Ops>
int runDeinit(std::atomic<bool>& deinitializing, Ops& ops)
{
    FlagScope scope(deinitializing);
    int r = ops.cancelScan();
    if (r != 0) { return r; }
    if (ops.needsStop())
    {
        r = ops.stop();
        if (r != 0) { return r; }
    }
    // mDNS is bound to the netifs destroyed below (WIFI-1); freed only once the driver is stopped.
    ops.stopMdns();
    if (ops.initialized())
    {
        r = ops.unregisterWifi();
        if (r == 0) { r = ops.unregisterIp(); }
        if (r == 0) { r = ops.stopTimer(); }
        if (r == 0) { r = ops.driverDeinit(); }
        if (r == 0) { r = ops.drainInternal(); }
        if (r != 0) { return r; }
        ops.destroyNetifs();
        ops.markUninitialized();
    }
    ops.clearState();
    return 0;
}
}  // namespace wifi_scan
