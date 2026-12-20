// Trip recorder: subscribes to OBD2 PID updates and appends long-format CSV rows (t_ms,pid,value,valid) to
// /logs/trips/trip_NNNNNN.csv on the SD card, with a trip_NNNNNN.json sidecar. See docs/decisions.md (2026-10-24).
#pragma once
#include <atomic>
#include <cstddef>
#include <cstdint>

#include "accel_timer.hpp"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "recorder_core.hpp"
#include "trip_trigger.hpp"

class Recorder
{
public:
  using State = recorder_core::State;

  struct Config
  {
    recorder_core::PidSel pids[recorder_core::kMaxPids] = {};
    size_t                pidCount                      = 0;  // 0 = every PID OBD2 currently polls (capped at kMaxPids)
  };

  struct Status
  {
    State     state;
    esp_err_t lastError;  // last failure of this or the previous run; ESP_OK after a clean start
    uint32_t  trip;       // index of the current or last trip file, 0 before the first
    uint32_t  rows;       // rows written to the card
    uint32_t  dropped;    // rows lost to a full queue, a stuck card or a full line buffer
    uint32_t  fileBytes;  // size of the current trip CSV
  };

  static Recorder& getInstance();

  // Supervisor lifecycle. init() subscribes to OBD2 (OBD2::deinit clears subscribers, so every init re-subscribes);
  // deinit() stops a running recording first. ESP_ERR_TIMEOUT: the writer did not finish in 5 s, retry.
  esp_err_t init();
  esp_err_t deinit();

  // ESP_ERR_INVALID_STATE: not initialized. ESP_ERR_NOT_FINISHED: a session is live (recording, stopping, or paused in Error). ESP_ERR_INVALID_ARG: bad PID list.
  // ESP_ERR_NOT_ALLOWED: inside the start cooldown (kStartCooldownMs); nothing was touched, see startRetryAfterMs(). Checked after the live-session test and before the PID list.
  // ESP_ERR_NOT_FOUND: no card mounted (state becomes Error). ESP_ERR_NO_MEM: allocation failed.
  // Blocks for the lifecycle lock only; the writer runs in its own task.
  esp_err_t start(const Config& config);
  // Milliseconds until a start is accepted again; 0 when it is allowed now.
  uint32_t startRetryAfterMs();
  // Drains the queue, writes the last batch and the sidecar, frees the writer. Blocks up to 5 s; a second concurrent call returns ESP_ERR_TIMEOUT at once.
  esp_err_t stop();

  enum class Kind : uint8_t
  {
    Trip,
    Perf,  // a 0-100 run, perf_NNNNNN
  };
  struct TripInfo
  {
    uint32_t index;
    uint32_t bytes;  // size of the CSV
    bool     sidecar;
    Kind     kind = Kind::Trip;
    bool     hasResult = false;  // Perf only: the sidecar holds a finished run's result_ms
    uint32_t resultMs  = 0;
  };
  // The newest trips (at most kMaxListedTrips, newest first), then the newest 0-100 runs (at most kMaxListedPerf, newest first),
  // all from /logs/trips and at most `max` entries in total. `truncated`: older ones exist, or the 1.5 s SD time budget ran out or a
  // stat/read failed, so the list is partial (still ESP_OK). Takes the SD lease for up to 250 ms and may be called while recording. No directory yet is an empty list. Perf items also carry the result read from their
  // sidecar (small capped read; a missing or corrupt sidecar just leaves hasResult false).
  esp_err_t listTrips(TripInfo* out, size_t max, size_t& count, bool& truncated);

  // Automatic trips (P3-R6). The trigger task runs only while the mode is Auto or continuous polling is on, once a second:
  // it reads the bus state, RPM (PID 0x0C) and speed (PID 0x0D), and starts or stops a session through start()/stop().
  // It only stops sessions it started. Auto needs polling on (continuous_polling, or auto_poll set by the user) to see RPM.
  // setTrigger may be called before init(); it never blocks.
  using TriggerConfig = trip_trigger::Config;
  // Runs `action(ctx)` while the CAN mode is Monitor (main wires can_mode_service::run). Returns false when it did not run
  // (Raw mode, or a mode change in progress). Without a gate the action runs unguarded.
  using ModeGate = bool (*)(void (*action)(void*), void* ctx);
  void          setModeGate(ModeGate gate) { gate_fn_.store(gate); }
  void          setTrigger(const TriggerConfig& config);
  TriggerConfig getTrigger() const;

  // 0-100 km/h timing (P3-R7). Independent of the trip recorder: it works whether or not a trip is recording and needs only
  // the speed PID (0x0D) to be polled (normal polling, no override). armAccel turns auto poll on when it is off (through the mode
  // gate) and turns it off again when the run ends, is disarmed or aborted, or the arm is refused; deinit waits for that. A task exists only between armAccel() and the end of the
  // save. Arm only at speed 0; a finished run, or one aborted after the start, is saved as /logs/trips/perf_NNNNNN.csv + .json.
  // armAccel: ESP_ERR_INVALID_STATE not initialized (or no memory at init), ESP_ERR_NOT_FINISHED already armed, running or
  // being saved, ESP_ERR_NOT_FOUND no card mounted, ESP_ERR_INVALID_RESPONSE no fresh valid speed reading (also: polling could not be turned on, or no speed within kAccelPollWaitMs),
  // ESP_ERR_NOT_ALLOWED speed is not 0, ESP_ERR_NO_MEM task not created. Never blocks on the SD card.
  esp_err_t armAccel();
  // Idempotent. Armed: nothing is saved. Running: aborted (reason disarmed) and saved. ESP_ERR_INVALID_STATE when not initialized.
  esp_err_t disarmAccel();

  struct AccelStatus
  {
    accel_timer::State  state      = accel_timer::State::Idle;
    accel_timer::Reason reason     = accel_timer::Reason::None;
    bool                hasResult  = false;  // state is Done
    uint32_t            resultMs   = 0;
    uint32_t            elapsedMs  = 0;      // since the first moving sample, while running
    bool                hasSpeed   = false;
    float               speedKmh   = 0.0f;   // last valid reading
    uint32_t            run        = 0;      // perf file number of this run once saved, else 0
    esp_err_t           lastError  = ESP_OK; // the save of the last run failed
  };
  AccelStatus getAccelStatus();

  // Paths of the trip CSV and sidecar being written, for the generic SD delete/upload guard. False when no session is live.
  bool activeFiles(char (&csv)[48], char (&json)[48]) const;

  State  getState() const { return state_.get(); }
  Status getStatus() const;

private:
  struct Session;

  Recorder();
  Recorder(const Recorder&)            = delete;
  Recorder& operator=(const Recorder&) = delete;

  void      onPid(uint16_t pid, uint32_t gen);
  esp_err_t stopLocked();
  static void taskEntry(void* arg);
  void        writerLoop(Session& s);
  bool        flush(Session& s);
  bool        flushBatch(Session& s);
  bool        fail(esp_err_t err);
  esp_err_t   openFile(Session& s);
  esp_err_t   writeSidecar(Session& s, bool complete);
  uint32_t    defHash(const Session& s) const;
  void        snapshotMeta(Session& s);
  void        feedAccel();
  void        accelLoop();
  esp_err_t   saveAccel();
  static void accelEntry(void* arg);
  void        ensureTriggerTask();
  void        triggerLoop();
  static void triggerEntry(void* arg);

  recorder_core::StateMachine state_;
  recorder_core::CallbackGate gate_;
  SemaphoreHandle_t           lock_ = nullptr;
  Session*                    session_ = nullptr;  // written under lock_ while the gate is closed
  bool                        initialized_ = false;
  bool                        marked_ = false;  // a session started or ended since boot; under lock_
  uint32_t                    markMs_ = 0;
  uint32_t                    nextTrip_ = 0;  // 0 = /logs/trips not scanned yet; only the writer task touches it
  std::atomic<uint32_t>       gen_{0};
  std::atomic<bool>           stopInFlight_{false};
  std::atomic<esp_err_t>      lastError_{ESP_OK};
  std::atomic<uint32_t>       trip_{0};
  std::atomic<uint32_t>       rows_{0};
  std::atomic<uint32_t>       dropped_{0};
  std::atomic<uint32_t>       fileBytes_{0};
  std::atomic<uint8_t>        trigger_{0};         // bit 0 Auto, bit 1 continuous polling
  std::atomic<ModeGate>       gate_fn_{nullptr};
  std::atomic<bool>           triggerAllowed_{false};  // between init() and deinit()
  std::atomic<bool>           triggerRunning_{false};

  accel_timer::AccelTimer*    accel_ = nullptr;     // allocated by init(), freed by deinit(); readers go through accelGate_
  SemaphoreHandle_t           accelLock_ = nullptr; // serialises AccelTimer calls; never held across SD access
  recorder_core::CallbackGate accelGate_;           // open between init() and deinit()
  std::atomic<bool>           accelTask_{false};    // the accel task exists (armed, running or saving)
  std::atomic<bool>           accelHoldsPoll_{false};  // armAccel joined pollShare_; the accel task leaves it at its end
  recorder_core::PollShare    pollShare_;           // trip and 0-100 run: the last to leave turns polling off
  std::atomic<bool>           accelStop_{false};    // deinit asks the task to finish
  std::atomic<uint32_t>       accelRun_{0};
  std::atomic<esp_err_t>      accelError_{ESP_OK};
  uint32_t                    nextPerf_ = 0;        // 0 = not scanned yet; only the accel task touches it
};
