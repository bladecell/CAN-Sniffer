#pragma once

// Wake probe sequencing (SUP-L6.C2). Debug mode runs the node in loopback + self-test, so a ping is always "ACKed" and a
// dead bus looks alive. With debug set the probe therefore brings the driver up without debug, pings the real bus, and
// brings debug back only when the bus answered. Any failure reports "dead": the supervisor then sleeps again.
namespace wake_probe
{
struct Ops
{
    void* ctx;
    bool (*deinit)(void*);
    bool (*init)(void*, bool debug);
    bool (*quickCheck)(void*);
};

inline bool run(const Ops& o, bool debug)
{
    if (!debug)
    {
        return o.quickCheck(o.ctx);
    }
    if (!o.deinit(o.ctx) || !o.init(o.ctx, false) || !o.quickCheck(o.ctx) || !o.deinit(o.ctx))
    {
        return false;
    }
    return o.init(o.ctx, true);
}
}  // namespace wake_probe
