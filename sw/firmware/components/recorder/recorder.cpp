#include "recorder.hpp"

#include <dirent.h>
#include <sys/stat.h>

#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <initializer_list>
#include <new>
#include <string>

#include "cJSON.h"
#include "esp_app_desc.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "can_driver.hpp"
#include "freertos/task.h"
#include "obd2.hpp"
#include "recorder_queue.hpp"
#include "sd_card.hpp"

using namespace recorder_core;

namespace
{
constexpr char     TAG[]            = "RECORDER";
constexpr size_t   kQueueDepth      = 256;
constexpr uint32_t kStackBytes      = 6144;  // opendir/readdir, cJSON, float snprintf and PidMeta share it
constexpr uint32_t kDefCheckMs      = 10000;  // how often the PID definitions are re-read to spot a change
constexpr uint32_t kStopWindowMs    = 5000;
constexpr uint32_t kSdWaitMs        = 250;
constexpr uint32_t kStartWaitMs     = 3000;  // start waits this long for the first file; a slower open still counts as started
constexpr size_t   kMaxScanEntries  = 20000;  // writer: once per boot, a hit refuses to record
constexpr uint32_t kTriggerStackBytes = 6144;  // start()/stop() and a PidSel[32] on top of the loop
constexpr uint32_t kTriggerTickMs   = 1000;
constexpr uint32_t kTriggerStopWaitMs = 6000;  // start() may wait 3 s, stop() 5 s
constexpr uint32_t kSampleMaxAgeMs  = 5000;    // an older RPM or speed reading is stale
constexpr uint16_t kPidRpm          = 0x0C;
constexpr uint16_t kPidSpeed        = 0x0D;
constexpr uint32_t kAccelStackBytes = 6144;  // SD write, cJSON and float snprintf
constexpr uint32_t kAccelTickMs     = 200;   // stale, bus-lost and 30 s checks; also how soon a finished run is saved
constexpr uint32_t kAccelPollWaitMs = 3000;  // after armAccel turned polling on, wait this long for the first speed reading
constexpr uint32_t kAccelStopWaitMs = 6000;  // deinit waits this long for a save in progress
constexpr uint32_t kAccelSdWaitMs   = 1000;  // the accel task may wait longer for the SD lease than the 250 ms writer
constexpr size_t   kAccelCsvBytes   = 8192;  // header + kMaxSamples rows of at most 14 bytes
constexpr char     kAccelLabel[]    = "OBD speed based";
constexpr int64_t  kListBudgetUs    = 1500000;  // listing: total SD time; a busy card (5 s sdmmc poll) must not starve the supervisor
constexpr size_t   kMaxListEntries  = 2000;   // listing: short lease so the writer is not starved

uint32_t nowMs()
{
  return pdTICKS_TO_MS(xTaskGetTickCount());  // same base as PIDData_t::lastUpdated
}

struct PidMeta
{
  uint16_t pid;
  uint16_t minSpacingMs;
  bool     known;
  char     name[32];
  char     unit[16];
  char     formula[96];
};

void copyText(char* dst, size_t cap, const std::string& src)
{
  (void)snprintf(dst, cap, "%s", src.c_str());
}

void readDef(const PidSel& sel, PidMeta& out)
{
  out = {};
  out.pid          = sel.pid;
  out.minSpacingMs = sel.minSpacingMs;
  PIDDefinitionData d;
  if (OBD2::getInstance().getDef(sel.pid, d) != ESP_OK) { return; }
  out.known = true;
  copyText(out.name, sizeof(out.name), d.name);
  copyText(out.unit, sizeof(out.unit), d.unit);
  copyText(out.formula, sizeof(out.formula), d.formula);
}

uint32_t hashMeta(const PidMeta& m, uint32_t h)
{
  h = fnv1a32(reinterpret_cast<const char*>(&m.pid), sizeof(m.pid), h);
  h = fnv1a32(reinterpret_cast<const char*>(&m.known), sizeof(m.known), h);
  h = fnv1a32(m.name, strlen(m.name) + 1, h);
  h = fnv1a32(m.unit, strlen(m.unit) + 1, h);
  return fnv1a32(m.formula, strlen(m.formula) + 1, h);
}

bool defaultPids(PidSel* out, size_t& n)
{
  auto& obd = OBD2::getInstance();
  n         = 0;
  for (const uint16_t pid : obd.getPIDs())
  {
    if (n == kMaxPids) { break; }
    if (obd.isSup(pid) && obd.getUpdateInterval(pid) != static_cast<uint16_t>(UPDATE_DISABLED)) { out[n++] = {pid, 0}; }
  }
  return n > 0;
}
}  // namespace

struct Recorder::Session
{
  RowQueue queue;
  PidFilter filter;
  char*    line = nullptr;  // kBatchBytes, filled by the writer
  size_t   lineLen = 0;
  uint32_t pendingRows = 0;
  uint32_t writerDropped = 0;
  PidMeta  meta[kMaxPids];
  size_t   metaCount = 0;
  uint32_t hash = 0;
  bool     fileOpen = false;
  bool     degraded = false;  // the last flush failed: retries are throttled
  uint32_t lastDefCheckMs = 0;
  bool     reopen = false;  // a write failed: the next good write starts a new file
  uint32_t fileIndex = 0;
  uint32_t fileRows = 0;
  uint32_t fileStartMs = 0;
  uint64_t fileBytes = 0;
  char     csvName[24] = {};
  char     jsonName[24] = {};
  char     csvPath[48] = {};
  char     jsonPath[48] = {};
  std::atomic<int> firstOpen{0};  // 0 pending, 1 the first file is open, 2 it could not be opened
  std::atomic<bool> stopReq{false};
  std::atomic<bool> finished{false};

  ~Session() { delete[] line; }
};

Recorder& Recorder::getInstance()
{
  static Recorder instance;
  return instance;
}

Recorder::Recorder()
{
  lock_      = xSemaphoreCreateMutex();
  accelLock_ = xSemaphoreCreateMutex();
}

namespace
{
struct Lock
{
  explicit Lock(SemaphoreHandle_t h) : h_(h) { held_ = h_ && xSemaphoreTake(h_, pdMS_TO_TICKS(kStopWindowMs + 2000)) == pdTRUE; }
  ~Lock() { if (held_) { xSemaphoreGive(h_); } }
  Lock(const Lock&)            = delete;
  Lock& operator=(const Lock&) = delete;
  explicit operator bool() const { return held_; }
  SemaphoreHandle_t h_;
  bool              held_;
};
}  // namespace

esp_err_t Recorder::init()
{
  Lock lock(lock_);
  if (!lock) { return ESP_ERR_TIMEOUT; }
  if (initialized_) { return ESP_OK; }
  if (accel_ == nullptr)
  {
    accel_ = new (std::nothrow) accel_timer::AccelTimer();
    if (accel_ == nullptr) { ESP_LOGW(TAG, "No memory for the 0-100 timer; it is off"); }
  }
  accelGate_.open();
  const uint32_t gen = ++gen_;
  OBD2::getInstance().subscribe([gen](uint16_t pid) { Recorder::getInstance().onPid(pid, gen); });
  initialized_ = true;
  triggerAllowed_.store(true);
  ensureTriggerTask();
  return ESP_OK;
}

esp_err_t Recorder::deinit()
{
  // The trigger task calls start()/stop(), which take lock_: let it finish before this call holds the lock.
  triggerAllowed_.store(false);
  const uint32_t t0 = nowMs();
  while (triggerRunning_.load() && static_cast<uint32_t>(nowMs() - t0) < kTriggerStopWaitMs) { vTaskDelay(pdMS_TO_TICKS(20)); }
  if (triggerRunning_.load())
  {
    triggerAllowed_.store(true);  // still initialized: the task keeps working, retry later
    ensureTriggerTask();
    return ESP_ERR_TIMEOUT;
  }
  Lock lock(lock_);
  if (!lock) { return ESP_ERR_TIMEOUT; }
  const esp_err_t err = stopLocked();
  if (err != ESP_OK) { return err; }
  // The 0-100 task owns accel_ until it exits (it may be saving); then close the door on readers and free it.
  accelStop_.store(true);
  const uint32_t a0 = nowMs();
  while (accelTask_.load() && static_cast<uint32_t>(nowMs() - a0) < kAccelStopWaitMs) { vTaskDelay(pdMS_TO_TICKS(20)); }
  if (accelTask_.load()) { return ESP_ERR_TIMEOUT; }
  accelGate_.close();
  while (!accelGate_.idle() && static_cast<uint32_t>(nowMs() - a0) < kAccelStopWaitMs + kStopWindowMs) { vTaskDelay(1); }
  if (!accelGate_.idle())
  {
    accelGate_.open();
    return ESP_ERR_TIMEOUT;
  }
  delete accel_;
  accel_ = nullptr;
  ++gen_;  // the OBD subscription cannot be removed; this makes the old callback a no-op
  initialized_ = false;
  return ESP_OK;
}

// Runs on the OBD callback thread. Takes only the short PID-map lock inside getData(); never waits on the queue.
void Recorder::onPid(uint16_t pid, uint32_t gen)
{
  if (gen != gen_.load()) { return; }
  if (pid == kPidSpeed) { feedAccel(); }
  if (!gate_.enter()) { return; }
  Session* s = session_;
  PIDData_t d;
  if (s != nullptr && OBD2::getInstance().getData(pid, d) == ESP_OK && s->filter.accept(pid, d.lastUpdated))
  {
    s->queue.push({d.lastUpdated, pid, d.value, d.isValid});
  }
  gate_.leave();
}

Recorder::TriggerConfig Recorder::getTrigger() const
{
  const uint8_t v = trigger_.load();
  return {(v & 1) != 0 ? trip_trigger::Mode::Auto : trip_trigger::Mode::Manual, (v & 2) != 0};
}

void Recorder::setTrigger(const TriggerConfig& config)
{
  trigger_.store(static_cast<uint8_t>((config.mode == trip_trigger::Mode::Auto ? 1 : 0) | (config.continuousPolling ? 2 : 0)));
  if (triggerAllowed_.load()) { ensureTriggerTask(); }
}

void Recorder::ensureTriggerTask()
{
  const TriggerConfig c = getTrigger();
  if (c.mode != trip_trigger::Mode::Auto && !c.continuousPolling) { return; }
  if (triggerRunning_.exchange(true)) { return; }
  if (!triggerAllowed_.load())  // deinit() ran meanwhile; it waits for the flag, so clear it before it gives up
  {
    triggerRunning_.store(false);
    return;
  }
  if (xTaskCreate(triggerEntry, "rec_trigger", kTriggerStackBytes, this, tskIDLE_PRIORITY, nullptr) != pdPASS)
  {
    triggerRunning_.store(false);
    ESP_LOGW(TAG, "No memory for the trip trigger task; automatic trips are off");
  }
}

void Recorder::triggerEntry(void* arg)
{
  static_cast<Recorder*>(arg)->triggerLoop();
  vTaskDelete(nullptr);
}

namespace
{
// A fresh, valid, finite reading of `pid`, else NaN (the trigger treats NaN as "not running").
float sample(uint16_t pid)
{
  PIDData_t d;
  if (OBD2::getInstance().getData(pid, d) != ESP_OK || !d.isValid || !std::isfinite(d.value)) { return NAN; }
  return static_cast<uint32_t>(nowMs() - d.lastUpdated) <= kSampleMaxAgeMs ? d.value : NAN;
}
}  // namespace

// Sets `ok` when the action ran under the gate (or there is none).
template <class F>
static bool runGated(Recorder::ModeGate gate, F&& action)
{
  if (gate == nullptr)
  {
    action();
    return true;
  }
  return gate([](void* c) { (*static_cast<F*>(c))(); }, &action);
}

void Recorder::triggerLoop()
{
  trip_trigger::TripTrigger trigger;
  bool                      ownsPolling = false;  // we turned polling on and nobody has turned it off since
  auto&                     obd         = OBD2::getInstance();
  for (;;)
  {
    vTaskDelay(pdMS_TO_TICKS(kTriggerTickMs));
    const TriggerConfig cfg = getTrigger();
    const bool          wanted = cfg.mode == trip_trigger::Mode::Auto || cfg.continuousPolling;
    if (!triggerAllowed_.load())
    {
      if (ownsPolling && state_.get() == State::Idle && obd.isAutoPoll()) { obd.setAutoPoll(false); }
      break;
    }
    if (!wanted)
    {
      triggerRunning_.store(false);
      // setTrigger may have re-enabled it between the check and the store: take the flag back, or leave if a new task has it.
      const TriggerConfig again = getTrigger();
      const bool          back  = again.mode == trip_trigger::Mode::Auto || again.continuousPolling;
      if (!back || triggerRunning_.exchange(true)) { return; }
      continue;
    }

    const bool busUp = CanDriver::getInstance().isBusConnected();
    const State st   = state_.get();
    if (ownsPolling && !obd.isAutoPoll()) { ownsPolling = false; }
    if (trip_trigger::wantPolling(cfg, busUp))
    {
      if (!obd.isAutoPoll())
      {
        bool on = false;
        runGated(gate_fn_.load(), [&] { on = obd.setAutoPoll(true) == ESP_OK; });
        ownsPolling = on;
      }
    }
    else if (ownsPolling && st == State::Idle)  // never pull polling from under a live session
    {
      obd.setAutoPoll(false);
      ownsPolling = false;
    }

    const bool live = st == State::Recording || st == State::Stopping;
    switch (trigger.step(cfg, {busUp, sample(kPidRpm), sample(kPidSpeed), NAN, live,
                               st != State::Stopping && startRetryAfterMs() == 0, nowMs()}))
    {
      case trip_trigger::Action::Start:
      {
        esp_err_t err = ESP_FAIL;
        if (!runGated(gate_fn_.load(), [&] { err = start({}); })) { err = ESP_ERR_NOT_ALLOWED; }
        if (err != ESP_OK) { ESP_LOGW(TAG, "Automatic start failed: %s", esp_err_to_name(err)); }
        break;
      }
      case trip_trigger::Action::Stop:
        ESP_LOGI(TAG, "Automatic stop: no RPM or speed for %u s", static_cast<unsigned>(trip_trigger::kEndIdleMs / 1000));
        (void)stop();
        break;
      case trip_trigger::Action::None: break;
    }
  }
  triggerRunning_.store(false);
}

esp_err_t Recorder::start(const Config& config)
{
  Lock lock(lock_);
  if (!lock) { return ESP_ERR_TIMEOUT; }
  if (!initialized_) { return ESP_ERR_INVALID_STATE; }
  if (session_ != nullptr) { return ESP_ERR_NOT_FINISHED; }  // live, also when paused in Error: stop first
  if (startCooldownRemainingMs(marked_, nowMs(), markMs_) != 0) { return ESP_ERR_NOT_ALLOWED; }  // before any SD or OBD2 access

  PidSel          pids[kMaxPids];
  size_t          n = 0;
  if (config.pidCount == 0)
  {
    if (!defaultPids(pids, n)) { return ESP_ERR_INVALID_ARG; }
  }
  else if (config.pidCount > kMaxPids) { return ESP_ERR_INVALID_ARG; }
  else
  {
    n = config.pidCount;
    memcpy(pids, config.pids, n * sizeof(PidSel));
  }
  if (validatePidList(pids, n, [](uint16_t pid) { return OBD2::getInstance().pidExists(pid); }) != ListError::Ok)
  {
    return ESP_ERR_INVALID_ARG;
  }

  lastError_.store(ESP_OK);
  trip_.store(0);
  rows_.store(0);
  dropped_.store(0);
  fileBytes_.store(0);

  if (!SDCard::getInstance().is_mounted())
  {
    lastError_.store(ESP_ERR_NOT_FOUND);
    if (state_.get() == State::Idle) { state_.move(State::Idle, State::Error); }
    return ESP_ERR_NOT_FOUND;
  }

  Session* s = new (std::nothrow) Session();
  if (s != nullptr) { s->line = new (std::nothrow) char[kBatchBytes]; }
  if (s == nullptr || s->line == nullptr || !s->queue.create(kQueueDepth) || !s->filter.set(pids, n))
  {
    delete s;
    lastError_.store(ESP_ERR_NO_MEM);
    return ESP_ERR_NO_MEM;
  }

  auto& obd = OBD2::getInstance();
  bool enabledPoll = false;
  if (!obd.isAutoPoll())
  {
    enabledPoll = obd.setAutoPoll(true) == ESP_OK;  // remember: only then do we turn it off again
    if (!enabledPoll) { ESP_LOGW(TAG, "Could not enable auto poll; recording only what is polled"); }
  }
  pollShare_.join(enabledPoll);  // the trip holds polling until it ends, even when a 0-100 run turned it on

  if (!state_.move(State::Idle, State::Recording) && !state_.move(State::Error, State::Recording))
  {
    if (pollShare_.leave() && obd.isAutoPoll()) { obd.setAutoPoll(false); }
    delete s;
    return ESP_ERR_INVALID_STATE;
  }

  session_ = s;
  marked_  = true;
  markMs_  = nowMs();
  if (xTaskCreate(taskEntry, "recorder", kStackBytes, s, tskIDLE_PRIORITY, nullptr) != pdPASS)
  {
    session_ = nullptr;
    state_.move(State::Recording, State::Error);
    lastError_.store(ESP_ERR_NO_MEM);
    if (pollShare_.leave() && obd.isAutoPoll()) { obd.setAutoPoll(false); }
    delete s;
    return ESP_ERR_NO_MEM;
  }
  gate_.open();
  ESP_LOGI(TAG, "Recording %u PIDs", static_cast<unsigned>(n));

  // The writer opens the first file at once: wait briefly so a card that cannot be written is reported, not hidden.
  const uint32_t t0 = nowMs();
  while (s->firstOpen.load() == 0 && static_cast<uint32_t>(nowMs() - t0) < kStartWaitMs) { vTaskDelay(pdMS_TO_TICKS(20)); }
  if (s->firstOpen.load() == 2)
  {
    const esp_err_t cause = lastError_.load();
    if (stopLocked() != ESP_OK) { return ESP_ERR_TIMEOUT; }  // writer stuck on the card: state stays Stopping, stop again
    lastError_.store(cause);
    state_.move(State::Idle, State::Error);
    return ESP_FAIL;
  }
  return ESP_OK;
}

uint32_t Recorder::startRetryAfterMs()
{
  Lock lock(lock_);
  return lock ? startCooldownRemainingMs(marked_, nowMs(), markMs_) : 0;
}

esp_err_t Recorder::stop()
{
  if (stopInFlight_.exchange(true)) { return ESP_ERR_TIMEOUT; }  // a second caller must not park another worker for 5 s
  esp_err_t err = ESP_ERR_TIMEOUT;
  {
    Lock lock(lock_);
    if (lock) { err = stopLocked(); }
  }
  stopInFlight_.store(false);
  return err;
}

esp_err_t Recorder::stopLocked()
{
  Session* s = session_;
  if (s == nullptr)
  {
    state_.move(State::Error, State::Idle);
    return ESP_OK;
  }
  for (int i = 0; i < 3; ++i)
  {
    if (state_.move(State::Recording, State::Stopping) || state_.move(State::Error, State::Stopping)) { break; }
  }
  gate_.close();
  const uint32_t t0 = nowMs();
  auto           elapsed = [t0] { return static_cast<uint32_t>(nowMs() - t0); };
  while (!gate_.idle() && elapsed() < kStopWindowMs) { vTaskDelay(1); }
  if (!gate_.idle()) { return ESP_ERR_TIMEOUT; }  // a callback still holds the queue: free nothing
  s->stopReq.store(true);
  while (!s->finished.load() && elapsed() < kStopWindowMs) { vTaskDelay(pdMS_TO_TICKS(10)); }
  if (!s->finished.load()) { return ESP_ERR_TIMEOUT; }  // the writer still owns the session: retry later

  // Only undo what we did: if someone turned auto poll off meanwhile there is nothing to restore.
  if (pollShare_.leave() && OBD2::getInstance().isAutoPoll()) { OBD2::getInstance().setAutoPoll(false); }
  session_ = nullptr;
  delete s;
  marked_ = true;
  markMs_ = nowMs();
  state_.move(State::Stopping, State::Idle);
  return ESP_OK;
}

bool Recorder::activeFiles(char (&csv)[48], char (&json)[48]) const
{
  if (state_.get() == State::Idle) { return false; }
  char csvName[24];
  char jsonName[24];
  const uint32_t index = trip_.load();
  return formatTripName(csvName, sizeof(csvName), index, false) && formatTripName(jsonName, sizeof(jsonName), index, true) &&
         snprintf(csv, sizeof(csv), "%s/%s", kTripDir, csvName) < static_cast<int>(sizeof(csv)) &&
         snprintf(json, sizeof(json), "%s/%s", kTripDir, jsonName) < static_cast<int>(sizeof(json));
}

Recorder::Status Recorder::getStatus() const
{
  return {state_.get(), lastError_.load(), trip_.load(), rows_.load(), dropped_.load(), fileBytes_.load()};
}

void Recorder::taskEntry(void* arg)
{
  Session& s = *static_cast<Session*>(arg);
  getInstance().writerLoop(s);
  s.finished.store(true);  // last access to the session
  vTaskDelete(nullptr);
}

void Recorder::writerLoop(Session& s)
{
  {
    auto op = SDCard::getInstance().acquire_operation(pdMS_TO_TICKS(kSdWaitMs), true);
    const esp_err_t err = op ? openFile(s) : (op.status() == ESP_OK ? ESP_ERR_INVALID_STATE : op.status());
    if (err != ESP_OK)
    {
      fail(err);  // Error with the reason; start() tears the session down if it is still waiting, else the loop retries
      s.degraded = true;
      s.firstOpen.store(2);
    }
    else { s.firstOpen.store(1); }
  }
  uint32_t lastFlush = nowMs();
  for (;;)
  {
    const bool stopping = s.stopReq.load();
    Row        row;
    if (s.queue.pop(row, stopping ? 0 : pdMS_TO_TICKS(200)))
    {
      char* at = s.line + s.lineLen;
      const size_t n = s.lineLen + kMaxRowBytes <= kBatchBytes ? formatRow(at, kBatchBytes - s.lineLen, row) : 0;
      if (n == 0) { ++s.writerDropped; }  // the card is stuck and the buffer is full
      else
      {
        s.lineLen += n;
        ++s.pendingRows;
      }
    }
    else if (stopping) { break; }
    dropped_.store(s.writerDropped + s.queue.dropped());

    const uint32_t now = nowMs();
    if (shouldFlush(s.lineLen, now, lastFlush) && mayFlush(s.degraded, now, lastFlush))
    {
      flush(s);
      lastFlush = now;
    }
  }
  if (!flush(s)) { s.writerDropped += s.pendingRows; }  // one last attempt; the rest is lost, not retried
  if (s.fileOpen)
  {
    auto op = SDCard::getInstance().acquire_operation(pdMS_TO_TICKS(kSdWaitMs), true);
    if (op) { writeSidecar(s, true); }
    s.fileOpen = false;
  }
  dropped_.store(s.writerDropped + s.queue.dropped());
}

bool Recorder::fail(esp_err_t err)
{
  lastError_.store(err);
  if (state_.move(State::Recording, State::Error)) { ESP_LOGW(TAG, "Recording paused: %s", esp_err_to_name(err)); }
  return false;
}

bool Recorder::flush(Session& s)
{
  if (s.lineLen == 0) { return true; }
  const bool ok = flushBatch(s);
  s.degraded    = !ok;
  return ok;
}

bool Recorder::flushBatch(Session& s)
{
  auto& sd = SDCard::getInstance();
  auto  op = sd.acquire_operation(pdMS_TO_TICKS(kSdWaitMs), true);
  if (!op)
  {
    // Lease busy (a listing or another SD user): keep the batch and retry, do not report an error.
    if (op.status() == ESP_ERR_TIMEOUT) { return false; }
    return fail(op.status() == ESP_OK ? ESP_ERR_INVALID_STATE : op.status());
  }

  bool defsChanged = false;
  if (s.fileOpen && static_cast<uint32_t>(nowMs() - s.lastDefCheckMs) >= kDefCheckMs)
  {
    s.lastDefCheckMs = nowMs();
    defsChanged      = defHash(s) != s.hash;
  }
  if (s.fileOpen && (s.reopen || defsChanged || shouldRotate(s.fileBytes, s.lineLen)))
  {
    writeSidecar(s, true);  // best effort for the file being left
    s.fileOpen = false;
  }
  if (!s.fileOpen)
  {
    const esp_err_t err = openFile(s);
    if (err != ESP_OK) { return fail(err); }
  }
  const esp_err_t err = sd.write_file(s.csvPath, s.line, s.lineLen, true);
  if (err != ESP_OK)
  {
    s.reopen = true;  // part of the batch may be on the card
    return fail(err);
  }
  s.fileBytes += s.lineLen;
  s.fileRows += s.pendingRows;
  rows_.fetch_add(s.pendingRows);
  fileBytes_.store(static_cast<uint32_t>(s.fileBytes));
  s.lineLen     = 0;
  s.pendingRows = 0;
  if (state_.move(State::Error, State::Recording)) { ESP_LOGI(TAG, "Recording resumed"); }
  return true;
}

// Caller holds the SD operation.
esp_err_t Recorder::openFile(Session& s)
{
  auto& sd = SDCard::getInstance();
  s.reopen = false;
  esp_err_t err = sd.create_directory("/logs");
  if (err == ESP_OK) { err = sd.create_directory(kTripDir); }
  if (err != ESP_OK) { return err; }

  if (nextTrip_ == 0)  // scan once per boot; later trips just count up
  {
    char dirPath[64];
    err = sd.get_absolute_path(kTripDir, dirPath, sizeof(dirPath));
    if (err != ESP_OK) { return err; }
    DIR* dir = opendir(dirPath);
    if (dir == nullptr) { return ESP_FAIL; }
    TripScanner scanner;
    size_t      seen = 0;
    while (const dirent* entry = readdir(dir))
    {
      scanner.add(entry->d_name);
      if (++seen >= kMaxScanEntries) { break; }
    }
    closedir(dir);
    uint32_t first = 0;
    // A capped scan may have missed the highest index: refuse rather than risk reusing a trip number.
    if (seen >= kMaxScanEntries || !scanner.next(first)) { return ESP_ERR_INVALID_SIZE; }
    nextTrip_ = first;
  }

  uint32_t index = 0;
  for (int attempt = 0;; ++attempt)  // never overwrite: skip any index whose file already exists (card swapped)
  {
    index = nextTrip_;
    if (index > kMaxTripIndex || attempt == 8) { return ESP_ERR_INVALID_SIZE; }
    if (!formatTripName(s.csvName, sizeof(s.csvName), index, false) ||
        !formatTripName(s.jsonName, sizeof(s.jsonName), index, true) ||
        snprintf(s.csvPath, sizeof(s.csvPath), "%s/%s", kTripDir, s.csvName) >= static_cast<int>(sizeof(s.csvPath)) ||
        snprintf(s.jsonPath, sizeof(s.jsonPath), "%s/%s", kTripDir, s.jsonName) >= static_cast<int>(sizeof(s.jsonPath)))
    {
      return ESP_ERR_INVALID_SIZE;
    }
    struct stat     st;
    const esp_err_t probe = sd.get_file_stat(s.csvPath, &st);
    if (probe == ESP_ERR_NOT_FOUND) { break; }       // free
    if (probe != ESP_OK) { return probe; }           // unknown: refuse rather than guess
    ++nextTrip_;
  }
  err = sd.write_file(s.csvPath, kCsvHeader, sizeof(kCsvHeader) - 1, false);
  if (err != ESP_OK) { return err; }
  ++nextTrip_;

  snapshotMeta(s);
  s.fileIndex   = index;
  s.fileRows    = 0;
  s.fileStartMs = nowMs();
  s.fileBytes   = sizeof(kCsvHeader) - 1;
  s.fileOpen    = true;
  trip_.store(index);
  fileBytes_.store(static_cast<uint32_t>(s.fileBytes));
  writeSidecar(s, false);  // a power cut leaves a sidecar with complete=false
  ESP_LOGI(TAG, "Trip file %s", s.csvName);
  return ESP_OK;
}

void Recorder::snapshotMeta(Session& s)
{
  s.metaCount = s.filter.size();
  s.hash      = 0x811C9DC5u;
  for (size_t i = 0; i < s.metaCount; ++i)
  {
    readDef(s.filter.at(i), s.meta[i]);
    s.hash = hashMeta(s.meta[i], s.hash);
  }
}

uint32_t Recorder::defHash(const Session& s) const
{
  uint32_t h = 0x811C9DC5u;
  PidMeta  m;
  for (size_t i = 0; i < s.filter.size(); ++i)
  {
    readDef(s.filter.at(i), m);
    h = hashMeta(m, h);
  }
  return h;
}

// Caller holds the SD operation.
esp_err_t Recorder::writeSidecar(Session& s, bool complete)
{
  cJSON* root = cJSON_CreateObject();
  cJSON* pids = root ? cJSON_AddArrayToObject(root, "pids") : nullptr;
  bool   ok   = pids != nullptr;
  const std::string vin = OBD2::getInstance().getVIN();
  const esp_app_desc_t* app = esp_app_get_description();
  ok = ok && cJSON_AddNumberToObject(root, "version", 1) && cJSON_AddStringToObject(root, "file", s.csvName) &&
       cJSON_AddNumberToObject(root, "trip", s.fileIndex) &&
       cJSON_AddStringToObject(root, "fw", app ? app->version : "") &&
       cJSON_AddNumberToObject(root, "start_ms", s.fileStartMs) && cJSON_AddNumberToObject(root, "end_ms", nowMs()) &&
       cJSON_AddNumberToObject(root, "rows", s.fileRows) &&
       cJSON_AddNumberToObject(root, "dropped", s.writerDropped + s.queue.dropped()) &&
       cJSON_AddBoolToObject(root, "complete", complete);
  if (ok && !vin.empty()) { ok = cJSON_AddStringToObject(root, "vin", vin.c_str()) != nullptr; }
  for (size_t i = 0; ok && i < s.metaCount; ++i)
  {
    const PidMeta& m    = s.meta[i];
    cJSON*         item = cJSON_CreateObject();
    if (item == nullptr) { ok = false; break; }
    cJSON_AddItemToArray(pids, item);
    ok = cJSON_AddNumberToObject(item, "pid", m.pid) && cJSON_AddStringToObject(item, "name", m.name) &&
         cJSON_AddStringToObject(item, "unit", m.unit) && cJSON_AddStringToObject(item, "formula", m.formula) &&
         cJSON_AddNumberToObject(item, "min_interval_ms", m.minSpacingMs);
  }
  char* text = ok ? cJSON_PrintUnformatted(root) : nullptr;
  cJSON_Delete(root);
  if (text == nullptr) { return ESP_ERR_NO_MEM; }
  const esp_err_t err = SDCard::getInstance().write_file(s.jsonPath, text, strlen(text), false);
  cJSON_free(text);
  if (err != ESP_OK) { ESP_LOGW(TAG, "Sidecar write failed: %s", esp_err_to_name(err)); }
  return err;
}

// OBD callback thread. The lock is held for a few microseconds, never across SD access.
void Recorder::feedAccel()
{
  if (!accelGate_.enter()) { return; }
  PIDData_t d;
  if (accel_ != nullptr && OBD2::getInstance().getData(kPidSpeed, d) == ESP_OK && xSemaphoreTake(accelLock_, pdMS_TO_TICKS(20)) == pdTRUE)
  {
    accel_->feed(d.lastUpdated, d.value, d.isValid);
    xSemaphoreGive(accelLock_);
  }
  accelGate_.leave();
}

esp_err_t Recorder::armAccel()
{
  Lock lock(lock_);
  if (!lock) { return ESP_ERR_TIMEOUT; }
  if (!initialized_ || accel_ == nullptr) { return ESP_ERR_INVALID_STATE; }
  for (int i = 0; i < 25 && accelTask_.load(); ++i) { vTaskDelay(pdMS_TO_TICKS(20)); }  // a task just told to end may still be exiting
  if (accelTask_.load()) { return ESP_ERR_NOT_FINISHED; }  // armed, running, or still saving the last run
  if (!SDCard::getInstance().is_mounted()) { return ESP_ERR_NOT_FOUND; }
  auto& obd         = OBD2::getInstance();
  bool  enabledPoll = false;  // we turned polling on for this arm
  if (!obd.isAutoPoll())
  {
    runGated(gate_fn_.load(), [&] { enabledPoll = obd.setAutoPoll(true) == ESP_OK; });
    if (!enabledPoll) { return ESP_ERR_INVALID_RESPONSE; }  // Raw mode or OBD not running: there will be no speed
  }
  pollShare_.join(enabledPoll);  // held until the run ends, so a trip stopping first does not take the speed away
  auto undoPoll = [&]
  {
    if (pollShare_.leave() && obd.isAutoPoll()) { obd.setAutoPoll(false); }
  };
  accel_timer::ArmResult r = accel_timer::ArmResult::Busy;
  for (uint32_t waited = 0;; waited += 100)
  {
    r = accel_timer::ArmResult::Busy;
    if (xSemaphoreTake(accelLock_, pdMS_TO_TICKS(100)) == pdTRUE)
    {
      r = accel_->arm(nowMs());
      xSemaphoreGive(accelLock_);
    }
    // Polling was just turned on: the first speed reading takes a moment.
    if (r != accel_timer::ArmResult::NoSpeed || !enabledPoll || waited >= kAccelPollWaitMs) { break; }
    vTaskDelay(pdMS_TO_TICKS(100));
  }
  switch (r)
  {
    case accel_timer::ArmResult::Ok: break;
    case accel_timer::ArmResult::Busy: undoPoll(); return ESP_ERR_NOT_FINISHED;
    case accel_timer::ArmResult::NoSpeed: undoPoll(); return ESP_ERR_INVALID_RESPONSE;
    case accel_timer::ArmResult::Moving: undoPoll(); return ESP_ERR_NOT_ALLOWED;
  }
  accelHoldsPoll_.store(true);
  accelStop_.store(false);
  accelRun_.store(0);
  accelError_.store(ESP_OK);
  accelTask_.store(true);
  if (xTaskCreate(accelEntry, "accel", kAccelStackBytes, this, tskIDLE_PRIORITY, nullptr) != pdPASS)
  {
    accelTask_.store(false);
    accelHoldsPoll_.store(false);
    if (xSemaphoreTake(accelLock_, pdMS_TO_TICKS(100)) == pdTRUE)
    {
      accel_->disarm();
      xSemaphoreGive(accelLock_);
    }
    undoPoll();
    return ESP_ERR_NO_MEM;
  }
  ESP_LOGI(TAG, "0-100 armed");
  return ESP_OK;
}

esp_err_t Recorder::disarmAccel()
{
  Lock lock(lock_);
  if (!lock) { return ESP_ERR_TIMEOUT; }
  if (!initialized_ || accel_ == nullptr) { return ESP_ERR_INVALID_STATE; }
  if (xSemaphoreTake(accelLock_, pdMS_TO_TICKS(100)) != pdTRUE) { return ESP_ERR_TIMEOUT; }
  accel_->disarm();  // the task sees the finished run on its next tick and saves it
  xSemaphoreGive(accelLock_);
  return ESP_OK;
}

Recorder::AccelStatus Recorder::getAccelStatus()
{
  AccelStatus out;
  if (!accelGate_.enter()) { return out; }
  if (accel_ != nullptr && xSemaphoreTake(accelLock_, pdMS_TO_TICKS(50)) == pdTRUE)
  {
    out.state     = accel_->state();
    out.reason    = accel_->reason();
    out.hasResult = out.state == accel_timer::State::Done;
    out.resultMs  = accel_->resultMs();
    out.elapsedMs = accel_->elapsedMs(nowMs());
    out.hasSpeed  = accel_->speedKnown();
    out.speedKmh  = accel_->lastKmh();
    xSemaphoreGive(accelLock_);
  }
  accelGate_.leave();
  out.run       = accelRun_.load();
  out.lastError = accelError_.load();
  return out;
}

void Recorder::accelEntry(void* arg)
{
  static_cast<Recorder*>(arg)->accelLoop();
  vTaskDelete(nullptr);
}

// Lives from arm until the run is over and saved. Owns accel_ (deinit waits for it) and, once a run has ended, its samples.
void Recorder::accelLoop()
{
  for (;;)
  {
    vTaskDelay(pdMS_TO_TICKS(kAccelTickMs));
    bool               finished = false;
    accel_timer::State st       = accel_timer::State::Aborted;
    if (xSemaphoreTake(accelLock_, pdMS_TO_TICKS(500)) == pdTRUE)
    {
      if (accelStop_.load()) { accel_->disarm(); }
      accel_->tick(nowMs(), CanDriver::getInstance().isBusConnected());
      finished = accel_->consumeFinished();
      st       = accel_->state();
      xSemaphoreGive(accelLock_);
    }
    else if (accelStop_.load()) { break; }
    else { continue; }  // lock busy: state unknown, try again; never end the loop while a run may be live
    if (finished)
    {
      const esp_err_t err = saveAccel();
      accelError_.store(err);
      if (err != ESP_OK) { ESP_LOGW(TAG, "0-100 run not saved: %s", esp_err_to_name(err)); }
      break;
    }
    if (st != accel_timer::State::Armed && st != accel_timer::State::Running) { break; }  // aborted before the start: nothing to save
  }
  // Run over (saved, aborted or disarmed): give polling back if we were the ones who turned it on.
  if (accelHoldsPoll_.exchange(false) && pollShare_.leave() && OBD2::getInstance().isAutoPoll())
  {
    OBD2::getInstance().setAutoPoll(false);
  }
  accelTask_.store(false);
}

// Accel task only. The run has ended, so its samples no longer change.
esp_err_t Recorder::saveAccel()
{
  auto& sd = SDCard::getInstance();
  if (!sd.is_mounted()) { return ESP_ERR_NOT_FOUND; }
  const accel_timer::AccelTimer& t = *accel_;
  char* csv = new (std::nothrow) char[kAccelCsvBytes];
  if (csv == nullptr) { return ESP_ERR_NO_MEM; }
  size_t len = static_cast<size_t>(snprintf(csv, kAccelCsvBytes, "t_ms,speed\n"));
  for (size_t i = 0; i < t.sampleCount(); ++i)
  {
    const auto   smp = t.sample(i);
    const int    n   = snprintf(csv + len, kAccelCsvBytes - len, "%lu,%.2f\n", static_cast<unsigned long>(smp.tMs), static_cast<double>(smp.kmh));
    if (n < 0 || static_cast<size_t>(n) >= kAccelCsvBytes - len) { break; }
    len += static_cast<size_t>(n);
  }

  esp_err_t err = ESP_ERR_TIMEOUT;
  for (int attempt = 0; attempt < 3 && err == ESP_ERR_TIMEOUT; ++attempt)
  {
    auto op = sd.acquire_operation(pdMS_TO_TICKS(kAccelSdWaitMs), true);
    if (!op)
    {
      err = op.status() == ESP_OK ? ESP_ERR_INVALID_STATE : op.status();
      continue;
    }
    err = sd.create_directory("/logs");
    if (err == ESP_OK) { err = sd.create_directory(kTripDir); }
    if (err != ESP_OK) { break; }

    if (nextPerf_ == 0)
    {
      char dirPath[64];
      err = sd.get_absolute_path(kTripDir, dirPath, sizeof(dirPath));
      if (err != ESP_OK) { break; }
      DIR* dir = opendir(dirPath);
      if (dir == nullptr) { err = ESP_FAIL; break; }
      TripScanner scanner(accel_timer::parsePerfIndex);
      size_t      seen = 0;
      while (const dirent* entry = readdir(dir))
      {
        scanner.add(entry->d_name);
        if (++seen >= kMaxScanEntries) { break; }
      }
      closedir(dir);
      uint32_t first = 0;
      if (seen >= kMaxScanEntries || !scanner.next(first)) { err = ESP_ERR_INVALID_SIZE; break; }
      nextPerf_ = first;
    }

    uint32_t index = 0;
    char     csvName[24], jsonName[24], csvPath[48], jsonPath[48];
    for (int probeTry = 0;; ++probeTry)  // never overwrite
    {
      index = nextPerf_;
      if (index > accel_timer::kMaxPerfIndex || probeTry == 8) { err = ESP_ERR_INVALID_SIZE; break; }
      if (!accel_timer::formatPerfName(csvName, sizeof(csvName), index, false) ||
          !accel_timer::formatPerfName(jsonName, sizeof(jsonName), index, true) ||
          snprintf(csvPath, sizeof(csvPath), "%s/%s", kTripDir, csvName) >= static_cast<int>(sizeof(csvPath)) ||
          snprintf(jsonPath, sizeof(jsonPath), "%s/%s", kTripDir, jsonName) >= static_cast<int>(sizeof(jsonPath)))
      {
        err = ESP_ERR_INVALID_SIZE;
        break;
      }
      struct stat     st;
      const esp_err_t probe = sd.get_file_stat(csvPath, &st);
      if (probe == ESP_ERR_NOT_FOUND) { err = ESP_OK; break; }
      if (probe != ESP_OK) { err = probe; break; }
      ++nextPerf_;
    }
    if (err != ESP_OK) { break; }

    err = sd.write_file(csvPath, csv, len, false);
    if (err != ESP_OK) { break; }
    ++nextPerf_;
    accelRun_.store(index);

    const bool done = t.state() == accel_timer::State::Done;
    cJSON*     root = cJSON_CreateObject();
    bool       ok   = root != nullptr;
    const esp_app_desc_t* app = esp_app_get_description();
    const std::string     vin = OBD2::getInstance().getVIN();
    ok = ok && cJSON_AddNumberToObject(root, "version", 1) && cJSON_AddStringToObject(root, "kind", "perf") &&
         cJSON_AddStringToObject(root, "file", csvName) && cJSON_AddNumberToObject(root, "run", index) &&
         cJSON_AddStringToObject(root, "fw", app ? app->version : "") &&
         cJSON_AddStringToObject(root, "status", done ? "done" : "aborted") &&
         (done ? cJSON_AddNullToObject(root, "reason") : cJSON_AddStringToObject(root, "reason", accel_timer::reasonName(t.reason()))) &&
         (done ? cJSON_AddNumberToObject(root, "result_ms", t.resultMs()) : cJSON_AddNullToObject(root, "result_ms")) &&
         cJSON_AddNumberToObject(root, "target_kmh", accel_timer::kTargetKmh) && cJSON_AddStringToObject(root, "label", kAccelLabel) &&
         cJSON_AddNumberToObject(root, "samples", t.sampleCount()) && cJSON_AddNumberToObject(root, "dropped_samples", t.droppedSamples());
    if (ok && !vin.empty()) { ok = cJSON_AddStringToObject(root, "vin", vin.c_str()) != nullptr; }
    char* text = ok ? cJSON_PrintUnformatted(root) : nullptr;
    cJSON_Delete(root);
    if (text == nullptr) { err = ESP_ERR_NO_MEM; break; }
    err = sd.write_file(jsonPath, text, strlen(text), false);
    cJSON_free(text);
    if (err != ESP_OK) { (void)sd.delete_file(csvPath); accelRun_.store(0); }  // no orphan CSV
    if (err == ESP_OK) { ESP_LOGI(TAG, "0-100 saved as %s (%s)", csvName, done ? "done" : "aborted"); }
    break;
  }
  delete[] csv;
  return err;
}

esp_err_t Recorder::listTrips(TripInfo* out, size_t max, size_t& count, bool& truncated)
{
  count     = 0;
  truncated = false;
  if (out == nullptr) { return ESP_ERR_INVALID_ARG; }
  auto&       sd = SDCard::getInstance();
  NewestTrips newest;
  NewestTrips newestPerf(accel_timer::parsePerfIndex);
  {
    auto op = sd.acquire_operation(pdMS_TO_TICKS(kSdWaitMs), true);  // held for the scan only, then per file below
    if (!op) { return op.status() == ESP_OK ? ESP_ERR_INVALID_STATE : op.status(); }
    char      dirPath[64];
    esp_err_t err = sd.get_absolute_path(kTripDir, dirPath, sizeof(dirPath));
    if (err != ESP_OK) { return err; }
    DIR* dir = opendir(dirPath);
    if (dir == nullptr) { return errno == ENOENT ? ESP_OK : ESP_FAIL; }  // no trips yet
    size_t seen = 0;
    while (const dirent* entry = readdir(dir))
    {
      newest.addName(entry->d_name);
      newestPerf.addName(entry->d_name);
      if (++seen >= kMaxListEntries) { truncated = true; break; }
    }
    closedir(dir);
  }
  struct Fs
  {
    SDCard& sd;
    TripInfo make(bool perf, uint32_t idx) const { return TripInfo{idx, 0, false, perf ? Kind::Perf : Kind::Trip}; }
    Probe size(bool perf, uint32_t idx, bool json, uint32_t& bytes) const
    {
      char name[24];
      char path[48];
      const bool nameOk = perf ? accel_timer::formatPerfName(name, sizeof(name), idx, json) : formatTripName(name, sizeof(name), idx, json);
      if (!nameOk || snprintf(path, sizeof(path), "%s/%s", kTripDir, name) >= static_cast<int>(sizeof(path))) { return Probe::Missing; }
      struct stat     st;
      const esp_err_t err = sd.get_file_stat(path, &st);
      if (err == ESP_OK) { bytes = st.st_size > 0 ? static_cast<uint32_t>(st.st_size) : 0; return Probe::Ok; }
      return err == ESP_ERR_NOT_FOUND ? Probe::Missing : Probe::Fail;
    }
    Probe readResult(uint32_t idx, uint32_t, uint32_t& ms, bool& has) const
    {
      char name[24];
      char path[48];
      char buf[kSidecarReadBytes];
      size_t got = 0;
      if (!accel_timer::formatPerfName(name, sizeof(name), idx, true) ||
          snprintf(path, sizeof(path), "%s/%s", kTripDir, name) >= static_cast<int>(sizeof(path)))
      {
        return Probe::Missing;
      }
      const esp_err_t err = sd.read_file(path, buf, sizeof(buf), &got);
      if (err == ESP_OK) { has = accel_timer::parsePerfResult(buf, got, ms); return Probe::Ok; }
      return err == ESP_ERR_NOT_FOUND ? Probe::Missing : Probe::Fail;
    }
  } fs{sd};
  const bool complete = fillTripDetails(newest, newestPerf, out, max, count, kListBudgetUs, [] { return esp_timer_get_time(); }, fs);
  truncated = truncated || !complete || newest.truncated() || newestPerf.truncated() || newestPerf.count() > kMaxListedPerf;
  return ESP_OK;
}
