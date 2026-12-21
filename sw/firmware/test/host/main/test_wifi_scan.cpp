#include "../../../components/wifi/include/wifi_ap_warning.hpp"
#include "../../../components/wifi/include/wifi_scan_policy.hpp"
#include "../../../components/wifi/include/wifi_deinit_plan.hpp"
#include "../../../main/include/wifi_scan_http.hpp"
#include <cstring>

#ifdef WIFI_SCAN_STANDALONE
#include <cassert>
#define TEST_ASSERT_EQUAL_INT(a, b) assert((a) == (b))
#define RUN_TEST(fn) fn()
#else
#include "unity.h"
#endif

static void test_open_ap_warning_tracks_published_config(void)
{
  wifi::ApWarning warning;
  TEST_ASSERT_EQUAL_INT(false, warning.isOpen());
  warning.publish(false, true);  // STA only, with an open AP configured for fallback.
  TEST_ASSERT_EQUAL_INT(false, warning.isOpen());
  warning.publish(true, true);  // Fallback enables that AP.
  TEST_ASSERT_EQUAL_INT(true, warning.isOpen());
  warning.publish(true, false);  // Reinit with a secured AP must not retain the old warning.
  TEST_ASSERT_EQUAL_INT(false, warning.isOpen());
  warning.publish(false, false);
  TEST_ASSERT_EQUAL_INT(false, warning.isOpen());
}

static void test_scan_admission(void)
{
  using namespace wifi_scan;
  TEST_ASSERT_EQUAL_INT(Admission::Ready, admit(true, false, false, 0, -1));
  TEST_ASSERT_EQUAL_INT(Admission::Busy, admit(true, true, false, 100, -1));
  TEST_ASSERT_EQUAL_INT(Admission::Down, admit(false, false, false, 100, -1));
  TEST_ASSERT_EQUAL_INT(Admission::Down, admit(true, false, true, 100, -1));
  TEST_ASSERT_EQUAL_INT(Admission::Cooldown, admit(true, false, false, 9999999, 0));
  TEST_ASSERT_EQUAL_INT(Admission::Ready, admit(true, false, false, 10000000, 0));
}

static void test_scan_expiry_and_hostile_ssid(void)
{
  using namespace wifi_scan;
  TEST_ASSERT_EQUAL_INT(false, expired(29999999, 0));
  TEST_ASSERT_EQUAL_INT(true, expired(30000000, 0));
  TEST_ASSERT_EQUAL_INT(false, deadlineReached(4999999, 0));
  TEST_ASSERT_EQUAL_INT(true, deadlineReached(5000000, 0));
  const uint8_t input[] = {'a', '"', '\\', 1, 0xff, 0xc3, 0xa9, 0};
  char text[33], hex[65];
  encodeSsid(input, sizeof(input), text, hex);
  TEST_ASSERT_EQUAL_INT(0, strcmp("a\"\\??\xc3\xa9", text));
  TEST_ASSERT_EQUAL_INT(0, strcmp("61225c01ffc3a9", hex));
  uint8_t full[33];
  memset(full, 'x', sizeof(full));
  encodeSsid(full, sizeof(full), text, hex);
  TEST_ASSERT_EQUAL_INT(32, strlen(text));
  TEST_ASSERT_EQUAL_INT(64, strlen(hex));
}

static void test_completion_is_one_shot_and_teardown_rejects_late_events(void)
{
  wifi_scan::CompletionGate gate;
  TEST_ASSERT_EQUAL_INT(false, gate.accept());
  gate.arm();
  TEST_ASSERT_EQUAL_INT(true, gate.accept());
  TEST_ASSERT_EQUAL_INT(false, gate.accept());
  gate.arm();
  gate.close();
  TEST_ASSERT_EQUAL_INT(false, gate.accept());
}

static void test_busy_disconnect_defers_until_scan_releases_the_radio(void)
{
  using namespace wifi_scan;
  using Action = ReconnectController::Action;
  using Event = ReconnectController::StaEvent;
  ReconnectController controller;
  std::atomic<bool> closing{false}, deinitializing{false};
  ReconnectController::Context context{true, closing, deinitializing};

  TEST_ASSERT_EQUAL_INT(Action::ArmRetry, controller.onStaEvent(Event::Disconnected, context, false));
  TEST_ASSERT_EQUAL_INT(Action::PostResume, controller.onResumeRequested(closing));
  TEST_ASSERT_EQUAL_INT(Action::ArmRetry, controller.onStaEvent(Event::Resume, context, false));

  context.busy = false;
  TEST_ASSERT_EQUAL_INT(Action::PostResume, controller.onResumeRequested(closing));
  TEST_ASSERT_EQUAL_INT(Action::RetrySta, controller.onStaEvent(Event::Resume, context, false));
  TEST_ASSERT_EQUAL_INT(Action::None, controller.onStaEvent(Event::Resume, context, false));
  TEST_ASSERT_EQUAL_INT(Action::None, controller.onResumeRequested(closing));
}

static void test_resume_post_failure_and_sta_connect_failure_schedule_one_shot_work(void)
{
  using Controller = wifi_scan::ReconnectController;
  using Action = Controller::Action;
  using Event = Controller::StaEvent;
  Controller controller;
  std::atomic<bool> closing{false}, deinitializing{false};
  const Controller::Context idle{false, closing, deinitializing};

  TEST_ASSERT_EQUAL_INT(Action::NotifyDisconnected, controller.onStaEvent(Event::Disconnected, idle, false));
  TEST_ASSERT_EQUAL_INT(Action::None, controller.onResumeRequested(closing));
  TEST_ASSERT_EQUAL_INT(Action::PostResume, controller.onDisconnectNotified(closing));
  TEST_ASSERT_EQUAL_INT(Action::ArmRetry, controller.defer(closing));  // Posting failed.
  TEST_ASSERT_EQUAL_INT(Action::PostResume, controller.onResumeRequested(closing));
  TEST_ASSERT_EQUAL_INT(Action::RetrySta, controller.onStaEvent(Event::Resume, idle, false));
  TEST_ASSERT_EQUAL_INT(Action::ArmRetry, controller.defer(closing));  // Connect failed.
  TEST_ASSERT_EQUAL_INT(Action::PostResume, controller.onResumeRequested(closing));
  TEST_ASSERT_EQUAL_INT(Action::StartApSwitch, controller.onStaEvent(Event::Resume, idle, false, true));
  TEST_ASSERT_EQUAL_INT(Action::None, controller.onResumeRequested(closing));
}

static void test_ap_only_resume_clears_work_after_scan_restores_mode(void)
{
  using Controller = wifi_scan::ReconnectController;
  using Action = Controller::Action;
  using Event = Controller::StaEvent;
  Controller controller;
  std::atomic<bool> closing{false}, deinitializing{false};
  Controller::Context context{true, closing, deinitializing};

  TEST_ASSERT_EQUAL_INT(Action::ArmRetry, controller.onStaEvent(Event::Disconnected, context, true));
  TEST_ASSERT_EQUAL_INT(Action::ArmRetry, controller.onStaEvent(Event::Resume, context, true));
  context.busy = false;
  TEST_ASSERT_EQUAL_INT(Action::PostResume, controller.onResumeRequested(closing));
  TEST_ASSERT_EQUAL_INT(Action::None, controller.onStaEvent(Event::Resume, context, true));
  TEST_ASSERT_EQUAL_INT(Action::None, controller.onResumeRequested(closing));
  TEST_ASSERT_EQUAL_INT(Action::None, controller.onStaEvent(Event::Disconnected, context, true));
}

static void test_ap_stop_and_timeout_compete_to_finish_once_after_scan(void)
{
  using Controller = wifi_scan::ReconnectController;
  using Action = Controller::Action;
  using Event = Controller::StaEvent;
  Controller controller;
  std::atomic<bool> closing{false}, deinitializing{false};
  Controller::Context context{false, closing, deinitializing};
  int64_t now = 1000;
  const auto clock = [&] { return now; };

  TEST_ASSERT_EQUAL_INT(true, controller.canStartApSwitch(context));
  TEST_ASSERT_EQUAL_INT(Action::ArmRetry, controller.onApDriverStopped(true, now, closing));
  TEST_ASSERT_EQUAL_INT(true, controller.apSwitchPending());
  TEST_ASSERT_EQUAL_INT(Action::CheckApTimeout, controller.onStaEvent(Event::Resume, context, false, true));
  now = 100999;
  TEST_ASSERT_EQUAL_INT(Action::ArmRetry, controller.onApCompletion(context, true, clock));
  context.busy = true;
  TEST_ASSERT_EQUAL_INT(Action::ArmRetry, controller.onApCompletion(context, false, clock));
  TEST_ASSERT_EQUAL_INT(true, controller.apSwitchPending());
  context.busy = false;
  TEST_ASSERT_EQUAL_INT(Action::FinishApSwitch, controller.onApCompletion(context, false, clock));
  now = 101000;
  TEST_ASSERT_EQUAL_INT(Action::None, controller.onApCompletion(context, true, clock));
  TEST_ASSERT_EQUAL_INT(Action::None, controller.onResumeRequested(closing));

  TEST_ASSERT_EQUAL_INT(Action::ArmRetry, controller.onApDriverStopped(true, 1000, closing));
  TEST_ASSERT_EQUAL_INT(Action::FinishApSwitch, controller.onApCompletion(context, true, clock));
  TEST_ASSERT_EQUAL_INT(Action::None, controller.onApCompletion(context, false, clock));
  TEST_ASSERT_EQUAL_INT(Action::FinishApSwitch, controller.onApDriverStopped(false, now, closing));
}

static void test_teardown_suppresses_actions_and_clears_deferred_work_before_reopen(void)
{
  using Controller = wifi_scan::ReconnectController;
  using Action = Controller::Action;
  using Event = Controller::StaEvent;
  Controller controller;
  std::atomic<bool> closing{false}, deinitializing{true};
  Controller::Context context{false, closing, deinitializing};
  const auto clock = [] { return int64_t{101000}; };

  TEST_ASSERT_EQUAL_INT(false, controller.canStartApSwitch(context));
  TEST_ASSERT_EQUAL_INT(Action::PostResume, controller.onResumeRequested(closing));
  deinitializing = false;
  TEST_ASSERT_EQUAL_INT(true, controller.canStartApSwitch(context));
  TEST_ASSERT_EQUAL_INT(Action::ArmRetry, controller.onApDriverStopped(true, 1000, closing));
  deinitializing = true;
  TEST_ASSERT_EQUAL_INT(Action::None, controller.onApCompletion(context, true, clock));
  TEST_ASSERT_EQUAL_INT(false, controller.apSwitchPending());

  deinitializing = false;
  TEST_ASSERT_EQUAL_INT(Action::ArmRetry, controller.onApDriverStopped(true, 1000, closing));
  closing = true;
  context.busy = true;
  TEST_ASSERT_EQUAL_INT(Action::None, controller.onStaEvent(Event::Disconnected, context, false));
  TEST_ASSERT_EQUAL_INT(Action::None, controller.onStaEvent(Event::Resume, context, false));
  TEST_ASSERT_EQUAL_INT(Action::None, controller.onApCompletion(context, false, clock));
  TEST_ASSERT_EQUAL_INT(Action::None, controller.onResumeRequested(closing));
  TEST_ASSERT_EQUAL_INT(true, controller.apSwitchPending());
  controller.cancelApSwitch();
  controller.clearReconnect();
  context.busy = false;
  closing = false;
  TEST_ASSERT_EQUAL_INT(Action::None, controller.onApCompletion(context, false, clock));
  TEST_ASSERT_EQUAL_INT(Action::None, controller.onStaEvent(Event::Resume, context, false));
}

static void test_sta_without_ssid_falls_back_to_ap(void)
{
  TEST_ASSERT_EQUAL_INT(true, wifi_scan::staNeedsApFallback(true, true));
  TEST_ASSERT_EQUAL_INT(false, wifi_scan::staNeedsApFallback(true, false));
  TEST_ASSERT_EQUAL_INT(false, wifi_scan::staNeedsApFallback(false, true));
}

static void test_ap_fallback_waits_for_the_stop_event_once(void)
{
  wifi_scan::ApSwitchGate gate;
  // A stray STA_STOP (plain stop()) must not start the AP.
  TEST_ASSERT_EQUAL_INT(false, gate.complete());
  // Driver was running: wait, then the stop event completes exactly once (a later timeout is stale).
  TEST_ASSERT_EQUAL_INT(false, gate.begin(true, 1000));
  TEST_ASSERT_EQUAL_INT(true, gate.pending());
  TEST_ASSERT_EQUAL_INT(true, gate.complete());
  TEST_ASSERT_EQUAL_INT(false, gate.complete());
  TEST_ASSERT_EQUAL_INT(false, gate.pending());
  // Driver already stopped: proceed at once, nothing armed.
  TEST_ASSERT_EQUAL_INT(true, gate.begin(false, 1000));
  TEST_ASSERT_EQUAL_INT(false, gate.pending());
  // Teardown cancels a pending switch.
  TEST_ASSERT_EQUAL_INT(false, gate.begin(true, 1000));
  gate.cancel();
  TEST_ASSERT_EQUAL_INT(false, gate.complete());
}

static void test_stale_resume_before_the_deadline_does_not_finish_the_ap_switch(void)
{
  wifi_scan::ApSwitchGate gate;
  TEST_ASSERT_EQUAL_INT(false, gate.begin(true, 1000));
  // A RESUME armed before switchToAP() fires early: still waiting for STA_STOP.
  TEST_ASSERT_EQUAL_INT(false, gate.completeOnTimeout(1000 + wifi_scan::kApSwitchWaitUs - 1));
  TEST_ASSERT_EQUAL_INT(true, gate.pending());
  TEST_ASSERT_EQUAL_INT(true, gate.completeOnTimeout(1000 + wifi_scan::kApSwitchWaitUs));
  TEST_ASSERT_EQUAL_INT(false, gate.complete());
}

static void test_scan_route_accepts_only_bodyless_queryless_requests(void)
{
  TEST_ASSERT_EQUAL_INT(true, wifi_scan_http::accepts("/api/v1/wifi/scan", 0, false));
  TEST_ASSERT_EQUAL_INT(false, wifi_scan_http::accepts("/api/v1/wifi/scan?limit=999", 0, false));
  TEST_ASSERT_EQUAL_INT(false, wifi_scan_http::accepts("/api/v1/wifi/scan?", 0, false));
  TEST_ASSERT_EQUAL_INT(false, wifi_scan_http::accepts("/api/v1/wifi/scan", 1, false));
  TEST_ASSERT_EQUAL_INT(false, wifi_scan_http::accepts("/api/v1/wifi/scan", 0, true));
}

namespace
{
// Fake driver: step `failAt` (1-based, in deinit order) fails once. Unregister and destroy calls on a missing object are counted as double releases.
struct FakeOps
{
  enum Step { Cancel = 1, Stop, UnregWifi, UnregIp, Timer, Driver, Drain, Count = Drain };
  int failAt = 0;
  bool inited = true, running = true, mdns = true;
  bool wifiH = true, ipH = true, timer = true, driver = true, internalH = true, netifs = true;
  int doubleReleases = 0, stepsRun = 0;

  int step(Step s) { ++stepsRun; if (failAt == s) { failAt = 0; return 1; } return 0; }
  int cancelScan() { return step(Cancel); }
  bool needsStop() { return running; }
  int stop() { int r = step(Stop); if (r == 0) { running = false; } return r; }
  void stopMdns() { mdns = false; }
  bool initialized() { return inited; }
  int unregisterWifi() { if (!wifiH) { return 0; } int r = step(UnregWifi); if (r == 0) { wifiH = false; } return r; }
  int unregisterIp() { if (!ipH) { return 0; } int r = step(UnregIp); if (r == 0) { ipH = false; } return r; }
  int stopTimer() { if (!timer) { return 0; } int r = step(Timer); if (r == 0) { timer = false; } return r; }
  int driverDeinit() { int r = step(Driver); if (r == 0) { driver = false; } return r; }
  int drainInternal() { if (!internalH) { return 0; } int r = step(Drain); if (r == 0) { internalH = false; } return r; }
  void destroyNetifs() { if (!netifs) { ++doubleReleases; } netifs = false; wifiH = ipH = false; }
  void markUninitialized() { inited = false; }
  void clearState() {}
};
}  // namespace

static void test_deinit_failing_at_any_step_clears_the_flag_and_retry_completes(void)
{
  for (int n = 1; n <= FakeOps::Count; ++n)
  {
    FakeOps ops;
    ops.failAt = n;
    std::atomic<bool> flag{false};
    TEST_ASSERT_EQUAL_INT(1, wifi_scan::runDeinit(flag, ops));
    TEST_ASSERT_EQUAL_INT(false, flag.load());
    TEST_ASSERT_EQUAL_INT(true, ops.inited);
    TEST_ASSERT_EQUAL_INT(0, wifi_scan::runDeinit(flag, ops));
    TEST_ASSERT_EQUAL_INT(false, flag.load());
    TEST_ASSERT_EQUAL_INT(false, ops.inited);
    TEST_ASSERT_EQUAL_INT(false, ops.mdns || ops.wifiH || ops.ipH || ops.timer || ops.driver || ops.internalH || ops.netifs);
    TEST_ASSERT_EQUAL_INT(0, ops.doubleReleases);
  }
}

static void test_deinit_keeps_mdns_up_when_the_driver_stop_fails(void)
{
  FakeOps ops;
  ops.failAt = FakeOps::Stop;
  std::atomic<bool> flag{false};
  TEST_ASSERT_EQUAL_INT(1, wifi_scan::runDeinit(flag, ops));
  TEST_ASSERT_EQUAL_INT(true, ops.mdns);
  TEST_ASSERT_EQUAL_INT(true, ops.running);
}

extern "C" void run_wifi_scan_tests(void)
{
  RUN_TEST(test_open_ap_warning_tracks_published_config);
  RUN_TEST(test_scan_admission);
  RUN_TEST(test_scan_expiry_and_hostile_ssid);
  RUN_TEST(test_completion_is_one_shot_and_teardown_rejects_late_events);
  RUN_TEST(test_busy_disconnect_defers_until_scan_releases_the_radio);
  RUN_TEST(test_resume_post_failure_and_sta_connect_failure_schedule_one_shot_work);
  RUN_TEST(test_ap_only_resume_clears_work_after_scan_restores_mode);
  RUN_TEST(test_ap_stop_and_timeout_compete_to_finish_once_after_scan);
  RUN_TEST(test_teardown_suppresses_actions_and_clears_deferred_work_before_reopen);
  RUN_TEST(test_sta_without_ssid_falls_back_to_ap);
  RUN_TEST(test_ap_fallback_waits_for_the_stop_event_once);
  RUN_TEST(test_stale_resume_before_the_deadline_does_not_finish_the_ap_switch);
  RUN_TEST(test_scan_route_accepts_only_bodyless_queryless_requests);
  RUN_TEST(test_deinit_failing_at_any_step_clears_the_flag_and_retry_completes);
  RUN_TEST(test_deinit_keeps_mdns_up_when_the_driver_stop_fails);
}

#ifdef WIFI_SCAN_STANDALONE
int main() { run_wifi_scan_tests(); }
#endif
