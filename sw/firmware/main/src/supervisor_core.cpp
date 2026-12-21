#include "supervisor_core.hpp"

#include "error_policy.hpp"

namespace supervisor
{
esp_err_t Core::registerComponent(const Descriptor& descriptor)
{
    ops_.lock(ops_.context);
    const esp_err_t error = admitting_ ? ESP_ERR_INVALID_STATE : registry_.add(descriptor);
    ops_.unlock(ops_.context);
    return error;
}

esp_err_t Core::init(const SettingsBootstrap& bootstrap)
{
    ops_.lock(ops_.context);
    if (admitting_ || state() != State::UNINITIALIZED)
    {
        ops_.unlock(ops_.context);
        return ESP_ERR_INVALID_STATE;
    }
    if (!bootstrap.initialize || !ops_.powerSettings)
    {
        ops_.unlock(ops_.context);
        return ESP_ERR_INVALID_ARG;
    }
    ops_.unlock(ops_.context);
    countCrashAndBackOff();
    ops_.lock(ops_.context);
    admitting_ = true;
    ops_.unlock(ops_.context);
    // Registration is closed while planning. Status readers only inspect the
    // unchanged records; bounded graph traversal never masks ESP interrupts.
    const esp_err_t admitted = registry_.freeze();
    ops_.lock(ops_.context);
    if (admitted == ESP_OK)
    {
        state_.store(State::STARTING);
        settings_.phase = Phase::STARTING;
    }
    else
    {
        admitting_ = false;
    }
    ops_.unlock(ops_.context);
    if (admitted != ESP_OK)
    {
        return admitted;
    }

    // Infrastructure precedes task publication, never registry validation. NVS
    // remains application-owned; failed bootstrap starts only the ERROR owner.
    const esp_err_t        settingsError = bootstrap.initialize(bootstrap.context);
    power_settings::Config policy{};
    if (settingsError == ESP_OK)
    {
        const auto loaded = ops_.powerSettings(ops_.context);
        if (power_settings::check(loaded) == nullptr)
        {
            policy = loaded;
        }
    }
    ops_.lock(ops_.context);
    settings_ = {settingsError == ESP_OK ? Phase::ACTIVE : Phase::PARTIAL, settingsError, ESP_OK};
    legacy_[0].result.store(settingsError);
    policy_ = policy;
    ops_.unlock(ops_.context);
    ops_.report(ops_.context, Registry::legacyName(0), settingsError, true);
    if (settingsError != ESP_OK)
    {
        enterError();
    }
    const esp_err_t error = ops_.createTask(ops_.context);
    if (error != ESP_OK)
    {
        enterError();
        // No task exists to run ERROR. Use its caller's stack and the same recovery path;
        // never allocate a replacement task or leave ERROR without an owner.
        while (!recoveryIssued_)
        {
            recover();
            if (!recoveryIssued_)
            {
                ops_.delayMs(ops_.context, kLoopMs);
            }
        }
    }
    return error;
}

// Runs first in init, before NVS, tasks or any component: a boot loop must cost one short wake, not a full start. The count
// is incremented before sleeping, so even a sleep that is cut short (power loss clears it via the magic) cannot loop
// without backing off. A timer wake from the deep sleep reports "deep sleep", which is not a crash, so the count is not
// bumped twice. deepSleep does not return on hardware; if it does (host), boot continues normally.
void Core::countCrashAndBackOff()
{
    if (ops_.resetReason == nullptr || !error_policy::isCrashReset(ops_.resetReason(ops_.context)))
    {
        return;
    }
    const uint32_t count = error_policy::nextCount(ops_.readFailures(ops_.context));
    ops_.writeFailures(ops_.context, count);
    const uint32_t sleepS = error_policy::crashBackoffS(count);
    if (sleepS != 0)
    {
        (void)ops_.ledDeinit(ops_.context);  // no-op when never initialised
        (void)ops_.standby(ops_.context, true);  // bus transceiver off for the whole backoff; best effort
        ops_.report(ops_.context, "Crash loop back-off", ESP_FAIL, false);
        ops_.deepSleep(ops_.context, sleepS);
    }
}

Lifecycle Core::status(Id id) const
{
    ops_.lock(ops_.context);
    const Component* c      = registry_.find(id);
    const Lifecycle  result = id == Id::SETTINGS ? settings_ : c ? c->lifecycle : Lifecycle{};
    ops_.unlock(ops_.context);
    return result;
}

power_settings::Config Core::powerPolicy() const
{
    ops_.lock(ops_.context);
    const auto result = policy_;
    ops_.unlock(ops_.context);
    return result;
}

esp_err_t Core::setPolicy(const power_settings::Config& policy)
{
    if (state() == State::UNINITIALIZED)
    {
        return ESP_ERR_INVALID_STATE;
    }
    if (power_settings::check(policy) != nullptr)
    {
        return ESP_ERR_INVALID_ARG;
    }
    ops_.lock(ops_.context);
    policy_ = policy;
    ops_.unlock(ops_.context);
    return ESP_OK;
}

void Core::Hold::set(bool on, uint32_t now)
{
    if (!on)
    {
        active = false;
        return;
    }
    if (policy == Policy::ONCE_PER_WAKE)
    {
        if (armedThisWake)
        {
            return;
        }
        armedThisWake = true;
    }
    active = true;
    sinceMs = now;
}

bool Core::Hold::activeAt(uint32_t now)
{
    if (active && policy != Policy::UPDATE && static_cast<uint32_t>(now - sinceMs) >= kHoldTimeoutMs)
    {
        active = false;  // Observed expiry is permanent, even after the clock wraps again.
    }
    return active;
}

Core::Hold* Core::findHold(uint8_t bit) const
{
    for (auto& hold : holds_)
    {
        if (hold.bit == bit)
        {
            return &hold;
        }
    }
    return nullptr;
}

void Core::setHold(uint8_t bit, bool on)
{
    auto* hold = findHold(bit);
    if (hold == nullptr)
    {
        return;
    }
    const uint32_t now = holdNowMs();
    ops_.lock(ops_.context);
    hold->set(on, now);
    ops_.unlock(ops_.context);
}

bool Core::holdActive(uint8_t bit) const
{
    const uint32_t now = holdNowMs();
    ops_.lock(ops_.context);
    auto* hold = findHold(bit);
    const bool active = hold != nullptr && hold->activeAt(now);
    ops_.unlock(ops_.context);
    return active;
}

bool Core::anyHold() const
{
    const uint32_t now = holdNowMs();
    ops_.lock(ops_.context);
    bool active = false;
    for (auto& hold : holds_)
    {
        if (hold.activeAt(now))
        {
            active = true;
            break;
        }
    }
    ops_.unlock(ops_.context);
    return active;
}

bool Core::holdBlocksExplicitSleepLocked() const
{
    for (const auto& hold : holds_)
    {
        if (hold.blocksExplicitSleep())
        {
            return true;
        }
    }
    return false;
}

void Core::clearHolds()
{
    ops_.lock(ops_.context);
    for (auto& hold : holds_)
    {
        hold.reset();
    }
    ops_.unlock(ops_.context);
}

uint32_t Core::reserveSleepRequest()
{
    ops_.lock(ops_.context);
    const State s     = state();
    uint32_t    token = 0;
    if ((s == State::RUNNING || s == State::NOT_CONNECTED) && stopAck_.load() != StopAck::PENDING &&
        !holdBlocksExplicitSleepLocked() &&
        sleepReservation_ == 0 && nextSleepReservation_ < UINT32_MAX)
    {
        // Do not wrap/reuse a token in this boot: late completions must never alias a new request.
        token             = ++nextSleepReservation_;
        sleepReservation_ = token;
    }
    ops_.unlock(ops_.context);
    return token;
}

bool Core::finishSleepRequest(uint32_t token, bool responseSent)
{
    ops_.lock(ops_.context);
    bool published = false;
    if (token != 0 && token == sleepReservation_)
    {
        sleepReservation_ = 0;
        const State s     = state();
        if (responseSent && (s == State::RUNNING || s == State::NOT_CONNECTED))
        {
            stopAck_.store(StopAck::PENDING);
            published = true;
        }
    }
    ops_.unlock(ops_.context);
    return published;
}

void Core::invalidateSleepReservation()
{
    ops_.lock(ops_.context);
    sleepReservation_ = 0;
    ops_.unlock(ops_.context);
}

esp_err_t Core::initialize(Id id, bool boot)
{
    Component&  c       = *registry_.find(id);
    const auto& d       = c.descriptor;
    bool        blocked = false;
    for (size_t i = 0; i < d.dependencyCount; ++i)
    {
        if (d.dependencies[i].requireSuccess && status(d.dependencies[i].id).phase != Phase::ACTIVE)
        {
            blocked = true;
        }
    }
    ops_.lock(ops_.context);
    c.lifecycle.phase = Phase::STARTING;
    ops_.unlock(ops_.context);
    const bool resume = d.longWait && watched_;
    if (resume)
    {
        watchdog(false);
    }
    feed();
    const esp_err_t error = blocked ? ESP_ERR_INVALID_STATE : d.init(d.context);
    if (resume)
    {
        watchdog(true);
    }
    ops_.lock(ops_.context);
    c.lifecycle = {blocked ? Phase::STOPPED : error == ESP_OK ? Phase::ACTIVE : Phase::PARTIAL, error, ESP_OK};
    ops_.unlock(ops_.context);
    if (boot && d.role != Role::NONE)
    {
        legacy_[static_cast<size_t>(d.role)].result.store(error);
    }
    ops_.report(ops_.context, c.name.data(), error, true);
    return error;
}

esp_err_t Core::deinit(Id id)
{
    Component&  c     = *registry_.find(id);
    const Phase phase = status(id).phase;
    if (!c.descriptor.deinit || phase == Phase::NEVER_STARTED || phase == Phase::STOPPED)
    {
        return ESP_OK;
    }
    ops_.lock(ops_.context);
    c.lifecycle.phase = Phase::STOPPING;
    ops_.unlock(ops_.context);
    const bool resume = c.descriptor.longWait && watched_;
    if (resume)
    {
        watchdog(false);
    }
    feed();
    const esp_err_t error = c.descriptor.deinit(c.descriptor.context);
    if (resume)
    {
        watchdog(true);
    }
    ops_.lock(ops_.context);
    c.lifecycle.phase       = error == ESP_OK ? Phase::STOPPED : Phase::PARTIAL;
    c.lifecycle.deinitError = error;
    ops_.unlock(ops_.context);
    ops_.report(ops_.context, c.name.data(), error, false);
    return error;
}

esp_err_t Core::standby(bool enabled)
{
    const esp_err_t error = ops_.standby(ops_.context, enabled);
    if (error != ESP_OK)
    {
        ops_.report(ops_.context, "CAN standby GPIO", error, false);
    }
    return error;
}

void Core::ledInit()
{
    const esp_err_t error = ops_.ledInit(ops_.context);
    if (error != ESP_OK)
    {
        // The status LED is cosmetic: report and carry on.
        ops_.report(ops_.context, "LED init", error, false);
    }
}

bool Core::ledStop()
{
    const bool ok = ops_.ledDeinit(ops_.context) == ESP_OK;
    ledOff_       = ledOff_ || ok;
    return ok;
}

bool Core::shutdown(bool recovery)
{
    bool clean = true;
    for (size_t i = 0; i < registry_.shutdownCount(); ++i)
    {
        const Id id = registry_.at(registry_.shutdownSlot(i)).descriptor.id;
        if (deinit(id) != ESP_OK)
        {
            clean = false;
            break;
        }
    }
    // Standby cuts off the bus, not provider storage. ERROR must attempt it
    // even while a failed consumer still owns its drivers and queues.
    if (clean || recovery)
    {
        clean = standby(true) == ESP_OK && clean;
    }
    return clean && ledStop();
}

void Core::disconnected()
{
    State expected = State::RUNNING;
    state_.compare_exchange_strong(expected, State::NOT_CONNECTED);
}

bool Core::requestStop()
{
    const State s = state();
    if (s == State::UNINITIALIZED || s == State::ERROR || s == State::SLEEPING)
    {
        return false;
    }
    ops_.lock(ops_.context);
    const bool held = holdBlocksExplicitSleepLocked();
    ops_.unlock(ops_.context);
    if (held)
    {
        return false;  // a firmware update is writing flash: the button must not cut it off
    }
    StopAck expected = stopAck_.load();
    while (expected != StopAck::PENDING)
    {
        if (stopAck_.compare_exchange_weak(expected, StopAck::PENDING))
        {
            return true;
        }
    }
    return false;
}

void Core::enterError()
{
    state_.store(State::ERROR);
    invalidateSleepReservation();
    errorTicks_ = 0;
    if (stopAck_.load() == StopAck::PENDING)
    {
        stopAck_.store(StopAck::RECOVERY);
    }
}

void Core::recover()
{
    if (recoveryIssued_)
    {
        return;
    }
    if (ledOff_)
    {
        // Sleep-cycle failures arrive with the LED already stopped; bring it back once so the blink is visible.
        ledOff_ = false;
        ledInit();
    }
    if (errorTicks_ < error_policy::kBlinkS)
    {
        ++errorTicks_;
        ops_.blink(ops_.context);
        return;
    }
    const uint32_t attempt = ops_.readFailures(ops_.context);
    ops_.writeFailures(ops_.context, error_policy::nextCount(attempt));
    if (!shutdown(true))
    {
        ops_.report(ops_.context, "Unclean recovery; live components retained below", ESP_ERR_INVALID_STATE, false);
    }
    for (size_t i = 0; i < registry_.shutdownCount(); ++i)
    {
        const auto& c = registry_.at(registry_.shutdownSlot(i));
        const auto lifecycle = status(c.descriptor.id);
        if (lifecycle.phase != Phase::STOPPED && lifecycle.phase != Phase::NEVER_STARTED)
        {
            ops_.report(ops_.context, c.name.data(),
                        lifecycle.deinitError != ESP_OK ? lifecycle.deinitError : ESP_ERR_INVALID_STATE, false);
        }
    }
    recoveryIssued_ = true;
    watchdog(false);  // deep sleep never returns; nothing may fire while the CPU powers off
    ops_.deepSleep(ops_.context, error_policy::backoffS(attempt));
}

void Core::sleepCycle()
{
    const float    voltage    = ops_.voltage(ops_.context);
    const power_settings::Config policy = powerPolicy();
    const float    lowVoltage = static_cast<float>(policy.low_battery_voltage_mv) / 1000.0f;
    const uint64_t us         = (voltage < lowVoltage ? policy.low_battery_sleep_interval_s : policy.sleep_interval_s) * 1000000ULL;
    const esp_err_t prepareError = ops_.prepareSleep(ops_.context, us);
    if (prepareError != ESP_OK)
    {
        ops_.report(ops_.context, "Sleep preparation", prepareError, false);
        enterError();
        return;
    }
    if (deinit(registry_.role(Role::BATTERY)) != ESP_OK)
    {
        const esp_err_t rollbackError = ops_.finishSleep(ops_.context);
        if (rollbackError != ESP_OK)
        {
            ops_.report(ops_.context, "Sleep PM rollback", rollbackError, false);
        }
        enterError();
        return;
    }
    const uint32_t sleepMs = static_cast<uint32_t>(us / 1000);
    bool           pressed = false;
    // The SN65HVD233 keeps its receiver active in standby (RS high), so CAN RX wakes without leaving standby.
    const uint8_t sources = static_cast<uint8_t>((policy.button_wake ? kWakeButton : 0) | (policy.can_wake ? kWakeCan : 0));
    if (ops_.waitWake != nullptr && sources != 0)
    {
        pressed = ops_.waitWake(ops_.context, sleepMs, sources);
    }
    else
    {
        ops_.delayMs(ops_.context, sleepMs);
    }
    // A failed battery init is already reported and recorded by initialize(); the device keeps running without it.
    (void)initialize(registry_.role(Role::BATTERY));
    const esp_err_t finishError = ops_.finishSleep(ops_.context);
    if (finishError != ESP_OK)
    {
        ops_.report(ops_.context, "Sleep PM restore", finishError, false);
        enterError();
        return;
    }
    if (standby(false) != ESP_OK)
    {
        enterError();
        return;
    }
    ledOff_ = false;
    ledInit();
    if (initialize(registry_.role(Role::CAN)) != ESP_OK)
    {
        enterError();
        return;
    }
    // A button wake brings the web server up even when the bus is dead: the owner is standing at the device.
    if (pressed || ops_.probeBus(ops_.context))
    {
        for (size_t i = 0; i < registry_.size(); ++i)
        {
            const auto& d = registry_.at(registry_.bootSlot(i)).descriptor;
            if (d.participation != Participation::NORMAL)
            {
                continue;
            }
            const esp_err_t error = initialize(d.id);
            if (error != ESP_OK && d.wakeCritical)
            {
                state_.store(State::STOPPING);
                return;
            }
        }
        state_.store(State::NOT_CONNECTED);
    }
    else
    {
        if (deinit(registry_.role(Role::WEBSERVER)) != ESP_OK || deinit(registry_.role(Role::CAN)) != ESP_OK)
        {
            state_.store(State::STOPPING);
            return;
        }
        if (standby(true) != ESP_OK || !ledStop())
        {
            state_.store(State::STOPPING);
        }
    }
}

// Task watchdog (ROB-3): the supervisor task is subscribed in every state except SLEEPING, whose step blocks for the sleep
// interval (10 s / 60 s) by design. Every awake step measured at most 1.7 s against the 5 s timeout. A failed subscribe is
// retried on the next step (the device keeps running unwatched); a failed unsubscribe leaves nothing that could trip.
void Core::watchdog(bool want)
{
    if (ops_.watch == nullptr || want == watched_)
    {
        return;
    }
    if (want)
    {
        // INVALID_ARG: the task is already subscribed (an earlier unsubscribe failed), so it is covered.
        const esp_err_t error = ops_.watch(ops_.context, Watch::SUBSCRIBE);
        watched_ = error == ESP_OK || error == ESP_ERR_INVALID_ARG;
    }
    else
    {
        (void)ops_.watch(ops_.context, Watch::UNSUBSCRIBE);
        watched_ = false;
    }
}

void Core::feed()
{
    if (watched_)
    {
        (void)ops_.watch(ops_.context, Watch::FEED);
    }
}

void Core::step()
{
    const State before = state();
    watchdog(before != State::SLEEPING);
    feed();
    stepOnce();
    const State after = state();
    if (before == State::SLEEPING && after != State::SLEEPING)
    {
        watchdog(true);  // woke from sleep (the step may then end in STOPPING or NOT_CONNECTED)
    }
    const auto  running = [](State s) { return s == State::NOT_CONNECTED || s == State::RUNNING; };
    if (!running(before) || !running(after))
    {
        stableTicks_ = 0;
        return;
    }
    if (stableTicks_ < error_policy::kStableTicks)
    {
        ++stableTicks_;
        if (stableTicks_ == error_policy::kStableTicks)
        {
            ops_.writeFailures(ops_.context, 0);
        }
    }
}

void Core::stepOnce()
{
    if (stopAck_.load() == StopAck::PENDING)
    {
        const State s = state();
        if (s == State::RUNNING || s == State::NOT_CONNECTED)
        {
            inactiveTicks_ = 0;
            state_.store(State::STOPPING);
        }
        else if (s == State::SLEEPING)
        {
            stopAck_.store(StopAck::SLEEP_READY);
        }
        else if (s == State::ERROR)
        {
            stopAck_.store(StopAck::RECOVERY);
        }
    }
    switch (state())
    {
        case State::UNINITIALIZED:
            break;
        case State::STARTING:
            for (size_t i = 0; i < registry_.size(); ++i)
            {
                const auto&     d     = registry_.at(registry_.bootSlot(i)).descriptor;
                const esp_err_t error = initialize(d.id, true);
                if (error != ESP_OK && d.critical)
                {
                    enterError();
                    return;
                }
            }
            // Not cleared here: only a stable run (kStableTicks) or a clean teardown proves the last episode recovered.
            state_.store(State::NOT_CONNECTED);
            break;
        case State::NOT_CONNECTED:
            if (ops_.busConnected(ops_.context))
            {
                inactiveTicks_ = 0;
                state_.store(State::RUNNING);
            }
            else if (const power_settings::Config policy = powerPolicy();
                     !policy.sleep_enabled || anyHold() ||
                     ops_.voltage(ops_.context) > static_cast<float>(policy.stay_awake_voltage_mv) / 1000.0f)
            {
                inactiveTicks_ = 0;
            }
            else if (++inactiveTicks_ >= policy.inactivity_timeout_s)
            {
                inactiveTicks_ = 0;
                state_.store(State::STOPPING);
            }
            break;
        case State::RUNNING:
            if (!ops_.busConnected(ops_.context))
            {
                disconnected();
            }
            break;
        case State::STOPPING:
            if (++stopAttempts_ > 10)
            {
                enterError();
                return;
            }
            if (shutdown())
            {
                invalidateSleepReservation();
                clearHolds();  // volatile: a hold never carries into the next awake period
                ops_.writeFailures(ops_.context, 0);
                stopAttempts_ = 0;
                state_.store(State::SLEEPING);
                if (stopAck_.load() == StopAck::PENDING)
                {
                    stopAck_.store(StopAck::SLEEP_READY);
                }
            }
            break;
        case State::SLEEPING:
            sleepCycle();
            break;
        case State::ERROR:
            recover();
            break;
    }
}
}  // namespace supervisor
