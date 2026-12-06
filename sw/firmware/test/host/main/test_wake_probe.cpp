// SUP-L6.C2: the wake probe must see the real bus even when debug (loopback, no ACK needed) is configured.
#include "../../../components/can_driver/include/wake_probe.hpp"
#include "unity.h"

namespace
{
struct Fake
{
  bool debugNow     = false;  // mode the fake driver is currently initialised in
  bool busAlive     = false;  // a real responder ACKs
  bool initFails    = false;
  bool initDebugFails = false;  // only init(true) fails
  bool deinitFails  = false;
  int  calls        = 0;
  bool probedInDebug = false;
};

bool deinit(void* c)
{
  auto* f = static_cast<Fake*>(c);
  f->calls++;
  return !f->deinitFails;
}
bool init(void* c, bool debug)
{
  auto* f = static_cast<Fake*>(c);
  f->calls++;
  if (f->initFails || (debug && f->initDebugFails)) return false;
  f->debugNow = debug;
  return true;
}
bool quickCheck(void* c)
{
  auto* f = static_cast<Fake*>(c);
  f->probedInDebug = f->debugNow;
  return f->debugNow ? true : f->busAlive;  // loopback never needs an ACK
}
wake_probe::Ops ops(Fake& f) { return {&f, deinit, init, quickCheck}; }

void test_debug_dead_bus_fails()
{
  Fake f{true, false};
  TEST_ASSERT_FALSE(wake_probe::run(ops(f), true));
  TEST_ASSERT_FALSE(f.probedInDebug);
}

void test_debug_live_bus_passes_and_restores_debug()
{
  Fake f{true, true};
  TEST_ASSERT_TRUE(wake_probe::run(ops(f), true));
  TEST_ASSERT_FALSE(f.probedInDebug);
  TEST_ASSERT_TRUE(f.debugNow);
}

void test_not_debug_probes_in_place()
{
  Fake f{false, true};
  TEST_ASSERT_TRUE(wake_probe::run(ops(f), false));
  TEST_ASSERT_EQUAL_INT(0, f.calls);
}

void test_reinit_failure_fails_safe()
{
  Fake f{true, true, true};
  TEST_ASSERT_FALSE(wake_probe::run(ops(f), true));
}

void test_debug_restore_failure_fails_safe()
{
  Fake f{true, true};
  f.initDebugFails = true;
  TEST_ASSERT_FALSE(wake_probe::run(ops(f), true));
}

void test_deinit_failure_fails_safe()
{
  Fake f{true, true};
  f.deinitFails = true;
  TEST_ASSERT_FALSE(wake_probe::run(ops(f), true));
  TEST_ASSERT_EQUAL_INT(1, f.calls);
}
}  // namespace

extern "C" void run_wake_probe_tests(void)
{
  RUN_TEST(test_debug_dead_bus_fails);
  RUN_TEST(test_debug_live_bus_passes_and_restores_debug);
  RUN_TEST(test_not_debug_probes_in_place);
  RUN_TEST(test_reinit_failure_fails_safe);
  RUN_TEST(test_debug_restore_failure_fails_safe);
  RUN_TEST(test_deinit_failure_fails_safe);
}
