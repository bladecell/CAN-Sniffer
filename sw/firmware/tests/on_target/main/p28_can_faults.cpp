// B53: TX queue saturation, TX-done ordering, cooperative shutdown with a blocked sender, OpGate drain timeout.
// Simulator/loopback only, no production controls: the TX task is parked with vTaskSuspend, the sender task is parked
// inside transmit() the same way. Frames use ids 0x100..0x1FF/0x7FF in self-test loopback; bench only, no vehicle.
#include "harness.hpp"
#include <atomic>
#include <cstdio>
#include "esp_attr.h"
#include "esp_timer.h"
#include "obd2_simulator.hpp"
#include "settings.hpp"

namespace {
constexpr unsigned kQueue = TX_QUEUE_SIZE;
constexpr uint32_t kUrgentId = 0x7FF;
std::atomic<unsigned> doneCount{0};
std::atomic<unsigned> doneFailures{0};
uint32_t doneIds[kQueue + 2];

bool expect(bool condition, const char* label) {
  std::printf("P28 %s %s\n", condition ? "PASS" : "FAIL", label);
  return condition;
}

void IRAM_ATTR onTxDone(void*, uint32_t id, const uint8_t*, uint8_t, bool success) {
  const unsigned i = doneCount.fetch_add(1);
  if (i < sizeof(doneIds) / sizeof(doneIds[0])) doneIds[i] = id;
  if (!success) doneFailures.fetch_add(1);
}

CanDriver::CanFrame frame(uint32_t id) {
  CanDriver::CanFrame f{};
  f.header.id = id;
  f.header.dlc = 1;
  f.data[0] = static_cast<uint8_t>(id);
  f.length = 1;
  return f;
}

struct Sender {
  std::atomic<esp_err_t> result{ESP_FAIL};
  std::atomic<bool> done{false};
  int timeoutMs = 0;
};
void senderEntry(void* arg) {
  auto* s = static_cast<Sender*>(arg);
  auto f = frame(0x300);
  s->result.store(CanDriver::getInstance().transmit(f, s->timeoutMs));
  s->done.store(true);
  vTaskDelete(nullptr);
}

bool waitFor(const std::atomic<bool>& flag, unsigned ms) {
  for (unsigned w = 0; !flag.load() && w < ms; w += 10) vTaskDelay(pdMS_TO_TICKS(10));
  return flag.load();
}

// Parks the TX task, forces CONNECTED, leaves a full queue of kQueue frames (the last one urgent when asked).
bool startHeld(CanDriver& can) {
  auto config = Settings::defaultCanConfig();
  config.debug = true;
  if (can.init(config) != ESP_OK) return expect(false, "init");
  return expect(p28::canHold(true) && p28::canTxSuspended(true), "bus forced connected, TX task parked");
}

void release(CanDriver& can) {
  can.setTxDoneHook(nullptr, nullptr);
  p28::canTxSuspended(false);
  p28::canHold(false);
}

bool saturationAndOrder(CanDriver& can) {
  doneCount.store(0);
  doneFailures.store(0);
  if (!startHeld(can)) return false;
  bool ok = expect(can.setTxDoneHook(onTxDone, nullptr), "TX-done hook installed");
  for (unsigned i = 0; i < kQueue - 1; ++i) {
    auto f = frame(0x100 + i);
    ok = (can.transmit(f, 0) == ESP_OK) && ok;
  }
  auto urgent = frame(kUrgentId);
  ok = expect(can.transmitUrgent(urgent) == ESP_OK, "urgent frame accepted into the last slot") && ok;
  auto over = frame(0x1FF);
  const int64_t start = esp_timer_get_time();
  ok = expect(can.transmit(over, 100) == ESP_FAIL, "transmit on a full queue fails after its timeout") && ok;
  const int64_t waitedUs = esp_timer_get_time() - start;
  ok = expect(waitedUs >= 90000 && waitedUs < 400000, "full-queue wait honoured the 100 ms timeout") && ok;
  ok = expect(can.transmitUrgent(urgent) == ESP_FAIL, "urgent frame on a full queue is dropped, not blocked") && ok;
  p28::canTxSuspended(false);
  for (unsigned w = 0; doneCount.load() < kQueue && w < 2000; w += 10) vTaskDelay(pdMS_TO_TICKS(10));
  std::printf("P28 txdone count=%u failures=%u\n", doneCount.load(), doneFailures.load());
  bool order = doneCount.load() == kQueue && doneIds[0] == kUrgentId;
  for (unsigned i = 1; order && i < kQueue; ++i) order = doneIds[i] == 0x100 + (i - 1);
  ok = expect(order, "TX-done order: urgent first, then the queued frames in submit order") && ok;
  ok = expect(doneCount.load() == kQueue, "exactly one TX-done per accepted frame, none for rejected ones") && ok;
  release(can);
  return p28::cleanupCan() && ok;
}

// Sender blocked on a full queue while deinit runs: the TX task drains, the sender leaves, deinit is cooperative.
bool cooperativeShutdown(CanDriver& can) {
  if (!startHeld(can)) return false;
  bool ok = true;
  for (unsigned i = 0; i < kQueue; ++i) {
    auto f = frame(0x100 + i);
    ok = (can.transmit(f, 0) == ESP_OK) && ok;
  }
  static Sender sender;
  sender.done.store(false);
  sender.timeoutMs = 2000;
  if (xTaskCreate(senderEntry, "b53_send", 4096, &sender, 5, nullptr) != pdPASS) { release(can); p28::cleanupCan(); return false; }
  for (unsigned w = 0; p28::canInFlight() == 0 && w < 500; w += 10) vTaskDelay(pdMS_TO_TICKS(10));
  ok = expect(p28::canInFlight() == 1, "sender is inside transmit() on the full queue") && ok;
  p28::canTxSuspended(false);  // the TX task keeps draining during teardown, so the blocked sender gets through
  p28::canHold(false);
  const int64_t start = esp_timer_get_time();
  const esp_err_t err = can.deinit();
  const int64_t elapsedMs = (esp_timer_get_time() - start) / 1000;
  std::printf("P28 cooperative deinit=%s elapsed_ms=%lld sender=%s\n", esp_err_to_name(err),
              static_cast<long long>(elapsedMs), esp_err_to_name(sender.result.load()));
  ok = expect(err == ESP_OK && elapsedMs < TASK_STOP_TIMEOUT_MS, "deinit finished inside the stop timeout") && ok;
  ok = expect(waitFor(sender.done, 100) && (sender.result.load() == ESP_OK || sender.result.load() == ESP_FAIL),
              "blocked sender returned before the queue was freed") && ok;
  ok = expect(p28::snapshotCan(can).empty() && !can.isInitialized(), "TX and health tasks gone, all resources released") && ok;
  return p28::cleanupCan() && ok;
}

// Sender parked inside transmit(): the gate cannot drain, deinit times out, keeps everything, recovers once released.
bool drainTimeout(CanDriver& can) {
  if (!startHeld(can)) return false;
  bool ok = true;
  for (unsigned i = 0; i < kQueue; ++i) {
    auto f = frame(0x100 + i);
    ok = (can.transmit(f, 0) == ESP_OK) && ok;
  }
  static Sender sender;
  sender.done.store(false);
  sender.timeoutMs = 2000;
  TaskHandle_t handle = nullptr;
  if (xTaskCreate(senderEntry, "b53_stuck", 4096, &sender, 5, &handle) != pdPASS) { release(can); p28::cleanupCan(); return false; }
  for (unsigned w = 0; p28::canInFlight() == 0 && w < 500; w += 10) vTaskDelay(pdMS_TO_TICKS(10));
  vTaskSuspend(handle);  // stays admitted: its leave() cannot run
  ok = expect(p28::canInFlight() == 1 && !sender.done.load(), "sender parked inside transmit()") && ok;
  p28::canTxSuspended(false);
  p28::canHold(false);
  const auto before = p28::snapshotCan(can);
  const int64_t start = esp_timer_get_time();
  const esp_err_t err = can.deinit();
  const int64_t elapsedMs = (esp_timer_get_time() - start) / 1000;
  const auto after = p28::snapshotCan(can);
  std::printf("P28 drain deinit=%s elapsed_ms=%lld in_flight=%u\n", esp_err_to_name(err), static_cast<long long>(elapsedMs),
              static_cast<unsigned>(p28::canInFlight()));
  ok = expect(err == ESP_ERR_TIMEOUT && elapsedMs >= TASK_STOP_TIMEOUT_MS && elapsedMs < TASK_STOP_TIMEOUT_MS + 1500,
              "deinit gave up after the drain bound") && ok;
  ok = expect(before.sameStorage(after) && after.resources && p28::canInFlight() == 1,
              "queues, tasks and node retained while a call is in flight") && ok;
  auto f = frame(0x1FE);
  ok = expect(can.transmit(f, 0) == ESP_ERR_INVALID_STATE, "new calls rejected while draining failed") && ok;
  ok = expect(can.init(Settings::defaultCanConfig()) == ESP_ERR_INVALID_STATE, "reinit rejected while resources retained") && ok;
  vTaskResume(handle);
  ok = expect(waitFor(sender.done, 3000), "released sender finished") && ok;
  ok = expect(p28::canInFlight() == 0, "gate in-flight count back to zero") && ok;
  return p28::cleanupCan() && ok;
}
}  // namespace

namespace p28 {
bool runCanFaults() {
  auto& can = CanDriver::getInstance();
  if (!cleanupCan()) return false;
  can.setSimHooks(start_sim_task, stop_sim_task, sim_notify);
  bool ok = true;
  const bool a = saturationAndOrder(can);
  std::printf("P28 CASE tx-saturation-order %s\n", a ? "PASS" : "FAIL");
  ok = a && ok;
  if (!cleanupCan()) return false;
  const bool b = cooperativeShutdown(can);
  std::printf("P28 CASE cooperative-shutdown %s\n", b ? "PASS" : "FAIL");
  ok = b && ok;
  if (!cleanupCan()) return false;
  const bool c = drainTimeout(can);
  std::printf("P28 CASE drain-timeout %s\n", c ? "PASS" : "FAIL");
  return c && ok && cleanupCan();
}
}  // namespace p28
