# Firmware REST API tests

Install the test dependencies and run the read-only integration suite:

```sh
python -m pip install -r requirements-test.txt
pytest -m "integration and not sd_write and not sd_mutating_security and not pid_def_write"
```

The target defaults to `http://can-sniffer.local`. Override it when needed:

```sh
CAN_SNIFFER_URL=http://192.168.4.1 pytest -m "integration and not sd_write and not sd_mutating_security and not pid_def_write"
```

Gated routes need a login. Export the 6-digit PIN in the environment only; it is
never written to a file, log or test output:

```sh
read -rs CAN_SNIFFER_PIN && export CAN_SNIFFER_PIN
pytest -m integration
```

Tests that take the `auth_api` fixture log in once per run (`POST /api/v1/auth/login`),
send `Authorization: Bearer <token>`, and log out at the end so the device's 4 session
slots are not used up. Without `CAN_SNIFFER_PIN` those tests skip. They also skip when
the device is unclaimed, auth is unavailable, or a 429 `Retry-After` exceeds 60 s
(shorter waits are honored, up to 3 attempts). A wrong PIN fails the run and is not
retried, since each wrong PIN lengthens the global login backoff. The `api` fixture stays
unauthenticated, so tests that assert 401/403 without a token are unchanged. The login
helper is covered offline by `tests/rest_api/test_auth_session.py`.

Tests skip clearly when the device or SD card is unavailable. Every request has
bounded connect/read timeouts, ignores proxy environment variables, does not
follow redirects, and is paced at no more than 20 requests/second. HTTP 429 is
reported immediately rather than retried in a burst. The default suite is
strictly read-only; it never invokes POST or DELETE probes, reboot, format,
settings/PID mutation, or DTC clearing endpoints.

The WebSocket PID-stream smoke test is opt-in because it may temporarily start
auto poll. When enabled, it reads `auto_poll` from
`/api/v1/obd2`, starts polling only if it was stopped, and restores that exact
state in a `finally` block (including skips and errors). It skips without
changing polling if that state cannot be read safely:

```sh
CAN_SNIFFER_ENABLE_WEBSOCKET_SMOKE=1 pytest tests/rest_api/test_websocket.py
```

The JSON parser tests send malformed, incomplete, and concatenated/trailing
JSON bodies to a validation-only path. They also send a valid copy-file JSON
object in three deliberate TCP body writes. Its paths are outside `/sdcard`, so
middleware rejects it before any filesystem operation; the test therefore
checks successful body assembly/parsing without mutating device state.

The SD hardening suite is intentionally double-gated and requires a reachable
device with a mounted card. It creates only unique `pytest-*` paths and removes
them in `finally` blocks. It covers encoded filename upload/tree/read/delete,
explicit/missing/malformed upload lengths, header-only 16 MiB + 1 rejection,
file-serving MIME/disposition/security headers, regular-file child rejection,
and self-copy preservation. The separate GET-only path-security suite also
covers strict download-query parsing (valid literal forms and rejected ambiguous
forms):

Malformed `Content-Length` values may be rejected by the ESP-IDF HTTP parser
before the upload route runs, producing a plain-text 400; the test only checks
route-level JSON when that request reaches the route.

```sh
CAN_SNIFFER_ENABLE_SD_WRITE=1 pytest --run-sd-write -m sd_write
```

PID-definition mutation-capable tests are separately double-gated. Every test
that sends a PID-definition `PUT`, including rejected-payload atomicity checks,
requires both the `pid_def_write` marker gate and
`CAN_SNIFFER_ENABLE_PID_DEF_WRITE=1`. They snapshot the complete current
definition set and restore it in a `finally` block when needed; the replacement
test temporarily clears it. The save/load persistence test also requires the SD-write
gate: it uses a unique temporary SD directory/file through the REST API, checks
the saved JSON, loads legacy `len` data, and checks that conflicting aliases do
not change the active set. It also verifies truncated and trailing-corrupt PID
files are rejected while the active definition set is preserved. It never uses
the configured default path and removes its temporary files in a `finally`
block. These tests must only be run against a device where that interruption is
acceptable:

```sh
CAN_SNIFFER_ENABLE_PID_DEF_WRITE=1 CAN_SNIFFER_ENABLE_SD_WRITE=1 \
  pytest --run-pid-def-write --run-sd-write -m pid_def_write
```

`tests/rest_api/test_pid_def_post.py` covers `POST /pid_def` per-item validation
(string caps, non-string fields, empty formula, duplicate pid in a batch, exact-cap
acceptance). It also needs `CAN_SNIFFER_PIN` (gated route). It never PUTs the set: it
adds only derived PIDs (mode 0x45, no CAN request) at free numbers from 61000 up, and
deletes them in teardown, failing if the PID count differs afterwards:

```sh
CAN_SNIFFER_PIN=<pin> CAN_SNIFFER_ENABLE_PID_DEF_WRITE=1 \
  pytest --run-pid-def-write tests/rest_api/test_pid_def_post.py
```

`tests/rest_api/test_auth.py` covers the P2.10 cases that need a real PIN change: `PUT /auth/pin`
round trip (new PIN logs in, old gives 401 `BAD_PIN` with `Retry-After`), wrong old PIN (401, counted as a
failed login), bad `new_pin` format (422), no token (401), the 4-session cap (a fifth login replaces the
oldest; the replaced token answers 401), and a 30 minute idle expiry. The mutating tests are opt-in and
need `CAN_SNIFFER_PIN` (the only source of the PIN; the temporary PIN is generated in-process; no PIN is
printed). They refuse to change anything unless the current PIN first logs in, and restore the original PIN
in a `finally`, waiting out any login backoff. Run them alone: `PUT /auth/pin` ends every session, and a
fifth login can evict the shared `auth_token`. If a restore ever fails the test says so; recovery is a 10 s
BOOT hold on the device (this clears the PIN, so the device must be claimed again):

```sh
CAN_SNIFFER_PIN=<pin> CAN_SNIFFER_ENABLE_AUTH_MUTATING=1 \
  pytest --run-auth-mutating tests/rest_api/test_auth.py
```

The idle test takes about 31 minutes and is a further opt-in (it does not change the PIN). The 12 h
absolute expiry is not tested: the limit is fixed in firmware and a 12 h run is impractical.

```sh
CAN_SNIFFER_PIN=<pin> CAN_SNIFFER_SLOW_AUTH=1 pytest -m auth_slow tests/rest_api/test_auth.py
```

The scenario logic (`auth_scenarios.py`) is covered offline against an in-memory fake device by
`test_auth_scenarios_offline.py`.

GET-only path-security checks run by default and continue to require HTTP 400.
They will fail against older firmware, which is useful evidence that the target
must be reflashed. Potentially destructive POST/DELETE security probes include
root deletion cases and **must only be run after hardened firmware is flashed**.
They have a separate double opt-in:

```sh
CAN_SNIFFER_ENABLE_SD_WRITE=1 pytest --run-mutating-sd-security -m sd_mutating_security
```

The integration harness intentionally does **not** attempt time-based SD-lock
contention, physical card removal during an operation, or injected file-close
failures. Those require timing, hardware, or fault-injection control that the
raw HTTP/device-card tests cannot provide deterministically.

## On-target OBD/CAN lifecycle and fault-path regression app

`tests/on_target` is the sole canonical harness. It links production CAN, OBD,
simulator and settings sources without modifying them. See
[`tests/on_target/README.md`](tests/on_target/README.md) for offline checks,
explicit command admission, durable external NVS backup/recovery, proof limits
and the separately approved correct-slot **app-only** installation procedure.

The app starts no tests or NVS initialization automatically. `unity` enters the
five retained CAN/OBD regressions; `canfaults` runs the B53 TX saturation, TX-done order, cooperative-shutdown and drain-timeout cases (no NVS); `lifecycle` runs P2.8's three simulator
lifecycle/fault cases. The NVS case requires `backup` followed by an explicit
external-backup acknowledgment. Recovery is available before any Unity menu.
No full-flash command is appropriate: the test image uses the production
V1_1/16MB partition layout, preserving OTA, www, coredump and NVS ownership.

All target cases remain hardware-unverified until separately authorized bench
execution. A build/host-test pass does not establish cleanup, heap stability,
NVS behavior, race freedom or normal-image boot-loop avoidance. No vehicle may
be connected: legacy Unity tests initialize real CAN/OBD and can transmit.
