# CAN Sniffer: instructions for agents

This is an ESP32-S3 CAN/OBD-II sniffer. The firmware runs on ESP-IDF 6.1 (Picolibc, GCC 15) with FreeRTOS, in C and C++. It reads PIDs, DTCs and the VIN, records trips to the SD card, and serves a Svelte web frontend. HW v1.2 is the current board; HW v2 adds an LTE modem with GNSS, MQTT and ignition sense.

## Repo layout
```
/                   git root: CLAUDE.md, tools/, docs/, .claude/rules/, plan/ (gitignored)
sw/firmware/        ESP-IDF project (main/, components/, sdkconfig.defaults, partitions.csv, test/host/)
sw/frontend/        Svelte frontend, served by the firmware
```
All paths are relative to the git root. Firmware and frontend conventions are in `.claude/rules/`, and load when you work in those folders.

## Start every session here
1. Task state lives on the board (see **Board workflow** below), not in `plan/todo.md` or `plan/STATUS.md` (both kept as backup, no longer updated for task state). Run `board list in-progress` and `board list todo` for the current and next task, and `board show <id>` for its detail and How to verify. Blockers are the blocked flag on a card.
2. Read the task's phase in `plan/plan.md` and the requirements it serves in `plan/requirements.md`.
3. Read the docs the task touches (see **Docs** below). Find the code itself by reading and searching it.
4. Implement the task, then run `tools/ci.sh`, then run the card's How to verify steps. Only then move the card to verify with `board move <id> verify --notes "what ran + result"`. Never move a card without running its verification.
5. Measured metrics still go in `plan/STATUS.md` -> Metrics. When a requirement is verified met, check it in `plan/requirements.md`.
6. New work enters in this order: a requirement in `requirements.md`, then a phase in `plan.md`, then a card on the board (`board add`, one per plan step, created as soon as the plan exists), then code. Don't start work that isn't a card in todo.
7. Open decisions (`D#` in `plan/plan.md`) are the user's to make. Don't build on an undecided one. Don't ask in chat: put the question on the board as a decision card with options (see **Board workflow**), then pick other work. When one is decided, record it in `docs/decisions.md`.

`plan/` is gitignored and local only. `docs/` is committed.

## Parallel sessions
Several sessions can share this working tree. Before editing or committing, read `plan/LANES.md` (file ownership, commit rules, requests) and update your row when you start or finish. Edit only files your lane owns. Commit with `git commit -m "<task id>: ..." -- <paths>`, never `git add -A`, `git add .` or `git commit -a`. Don't `reset`, `stash` or amend commits another lane may have built on.

## Docs
Read a doc before changing what it describes. If your change alters a contract or behaviour in a doc, update the doc in the same commit. A doc that disagrees with the code is a bug: fix whichever one is wrong.
- `docs/architecture.md`: components, FreeRTOS tasks, data flow, startup order
- `docs/api.md`: REST endpoints and WebSocket messages, the contract between firmware and frontend
- `docs/pid-config.md`: the PID JSON schema, the formula language, `getPID()` and `getBit()`
- `docs/sd-card.md`: the SD card file layout, the trip CSV format and the DTC description bin format
- `docs/power.md`: the supervisor's sleep and wake state machine, wake sources and deinit order
- `docs/hardware.md`: pinouts and the differences between HW v1.2 and v2
- `docs/ota.md`: partition layout, the update flow and rollback
- `docs/decisions.md`: decisions made and why
- `plan/ref/SAE_J1979_2002.txt` (local, gitignored): text of SAE J1979 (OBD-II services $01-$0A, PIDs in Appendix B) extracted from `plan/SAE_OBD_II_ISO_15031-5_(eng).pdf`. Grep it for message formats and PID scaling instead of searching the web.
- `plan/ref/ISO_15765-2_2016.txt` (local, gitignored): text of ISO 15765-2:2016 (ISO-TP: frame types, flow control, error handling) extracted from `plan/ISO-15765-2-2016.pdf`.
- `plan/ref/uds/` (local, gitignored): ISO 14229-1:2013 (UDS), one file per service plus annexes. Open `INDEX.md` first (service ID to file), then only the file you need.

## Frontend UI rules
UI work follows `plan/DESIGN.md`. Read its Surfaces table, "Blur variables and in-flow tiers" and "Reuse before you write CSS" before writing any style.
- **Reuse.** Use the shared classes (`.card`, `.btn`, `.in`, `.seg`, `.chip`, `.float-layer`, `.popup`) and components (`Dialog`, `Sheet`, `Toast`, `SelectMenu`, `RangeSlider`, `SettingRow`, `MasterDetail`). No second dropdown, dialog, sheet, toast, slider or view-prefixed copy of a shared class. If you add a token, class or component, add it to DESIGN.md in the same commit.
- **Tokens.** Fills come from the Surfaces table, radii from `--r-*`, sizes from `--ctl-h` and `--pad-card`. No literal colours, `color-mix` fills or one-off radii.
- **Blur.** Three tokens only: `--blur` (user setting), `--float-blur` (float layers), `--card-blur` (in-flow surfaces; `none` on the plain background, blurred over a generated one). Never write your own `blur()`. Every in-flow fill that sits directly on the page (`--card`, or `--row`/`--card2`/`--ctl` on a top-level panel or button) is followed by `-webkit-backdrop-filter: var(--card-blur); backdrop-filter: var(--card-blur);`.
- **No nesting.** A blurred box never contains another blurred box (Firefox drops the blur). Rows, chips and buttons inside a blurred card get no blur. A panel holding blurred children puts its fill and blur on a `::before` (see `.db-section.editing`).
- **Firefox.** No page cross-fade on Gecko, and no opacity, transform, filter or mask animation on an ancestor of a blurred layer.
- **Flat surfaces.** No borders or outlines on cards, no tinted "selected" backgrounds, no 3D. Shadows: the soft one on floating layers, and the slight `--shadow-card` on every card surface (one selector list in `app.css`; add a new `--card` container there). A selected or active state is a 3px accent bar plus accent text; inside a segmented control or chip the text stays plain, because accent text fails AA on the control fill.
- **Float layers.** Anything drawn over other content, including sticky or fixed bars, uses `.float-layer` or `.popup`. In-flow surfaces use `--card-blur` instead.
- **Copy.** No subtitles or hints that explain how something works. Add text only when needed, short and to the point.
- **Accessibility floor.** Text contrast at least AA 4.5, targets at least 44px on `pointer:coarse`, `:focus-visible` never removed, `prefers-reduced-motion` honoured, status colours always carry an icon or label, light and dark get equal care.
- **Dropdowns.** Native `<select>` is not used: use `SelectMenu`.

## Never crash (outranks feature work)
The device sits in a car unattended. A reboot loop drains the battery, and a hang stops logging. Bad input must produce an error, never an abort.
- **Inputs are hostile.** That covers CAN frames (DLC, ISO-TP lengths and sequence numbers), PID JSON, formulas, HTTP and WebSocket params, files on the SD card, the DTC bin and OTA images. Bounds-check every index and length derived from them, and cap any allocation sized by input.
- **No aborts at runtime.** `ESP_ERROR_CHECK`, `assert` and `abort()` are allowed only in early init, for errors that are truly unrecoverable. Everywhere else, propagate the error with `ESP_RETURN_ON_ERROR`, `ESP_RETURN_ON_FALSE` or `ESP_GOTO_ON_ERROR` from `esp_check.h`.
- **No throwing APIs.** C++ exceptions are off, so a throw aborts. Don't use `std::stoi`, `.at()`, or `new` without `std::nothrow`. Use `strtol` or `std::from_chars`, checked indexing, and check every allocation.
- **Formulas fail safe.** A TinyExpr parse or eval error, NaN, inf or division by zero marks the PID invalid. It must never crash the poll task.
- **Degrade, don't die.** A missing or full SD card, a disconnected bus, or a failed component init means that feature is disabled and the error is reported. The rest of the device keeps running.
- **Prove it.** Every crash fix lands with a host test that reproduces the crash.

## Non-negotiables
- **Battery.** Every component supports `init()` and `deinit()`, because the supervisor tears components down before sleep. Deinit releases its drivers, ISRs, tasks and allocations, so an init/deinit cycle leaks nothing. No busy loops. Keep polling and wake time minimal.
- **Vehicle safety.** Only standard OBD requests go to a real car's bus. Raw CAN transmission, ECU scans and DTC clearing on a real vehicle need explicit approval from the user each time.
- **Layering.** The frontend reaches firmware data only through the REST API and the WebSocket (`docs/api.md`), which go through the web server middleware. Components talk through each other's public headers only.
- **One contract, both sides.** When an endpoint or message format changes, update the firmware, the frontend and `docs/api.md` in the same commit.
- **Config persistence.** PID changes made at runtime are persisted to the PID JSON on the SD card.
- **Quality gate.** `tools/ci.sh` must be green before every commit.
- **Commits.** One task id per commit, e.g. `P2.3: ISO-TP length bounds check`. Commit only green states, and commit small.

## Commands
Run commands from the git root. The IDF environment isn't in a plain shell, so source it in the same command, and point `idf.py` at the project with `-C sw/firmware`:
```sh
. ~/.espressif/tools/activate_idf_v6.1.0.sh && export PATH="$IDF_PATH/tools:$IDF_PYTHON_ENV_PATH/bin:$PATH" && idf.py -C sw/firmware build
```
IDF lives in `~/.espressif/v6.1.0/esp-idf` (installed by eim, tools and venv under `~/.espressif/tools`; the checkout self-reports as IDF 6.2.0). Two traps: (1) the login PATH carries stale `~/.espressif/v6.0/esp-idf/tools` entries and sourcing the activate script does not put the 6.1.0 dirs first — prepend `$IDF_PATH/tools:$IDF_PYTHON_ENV_PATH/bin`, or `idf.py` resolves to v6.0 and `idf_tools.py` dies on the nonexistent `~/.espressif/python_env/idf6.2_py3.14_env`; (2) `activate_idf_v6.1.0.sh -e` prints plain `KEY=VALUE` lines, and eval'ing them creates UNexported shell variables that child processes never see — source the script instead. A build/ dir generated by an older IDF fails its bootloader CMake cache (`source does not match ... used to generate cache`): `rm -rf sw/firmware/build` once. `tools/ci.sh` sources `$IDF_PATH/export.sh` only if `idf.py` is not on PATH, so run it from an activated shell. `~/.esp/esp-idf` is still 5.5.3 and no longer builds this tree.
- Quality gate: `tools/ci.sh`. It runs the frontend check and build, the firmware build (`-Werror`), the size report, cppcheck, clang-tidy and host tests.
- Host tests only: `tools/ci.sh --host`
- Set target (once): `idf.py -C sw/firmware set-target esp32s3`
- Flash: `idf.py -C sw/firmware -p /dev/ttyACM0 flash`
- Logs: `timeout 15 idf.py -C sw/firmware -p /dev/ttyACM0 monitor`. Monitor is long-running, so always wrap it.
- Size: `idf.py -C sw/firmware size`, or `size-components` to see which component grew.
- Crash dump: `idf.py -C sw/firmware -p /dev/ttyACM0 coredump-info`
- Frontend: run in `sw/frontend/` with bun. `bun install --frozen-lockfile`, `bun run dev` (long-running, not a completion check), `bun run build` (writes `dist/index.html.gz`), `bun run check` (svelte-check). No lint script.

## Releasing
Firmware and web are released separately, with their own tags and versions (details: `docs/ota.md`, Releases). The device updates from GitHub releases through the browser, which fetches the files from the `release-mirror` branch. Tag, push and publish only when the user asks.
1. Bump the version and commit with `tools/ci.sh` green. Firmware: `APP_VERSION_*` in `sw/firmware/main/include/utilities.h` (and `API_VERSION` on a breaking change; release the firmware before a web bundle that needs it). Web: `version` in `sw/frontend/package.json`.
2. Tag the commit: `git tag fw-vX.Y.Z` or `git tag web-vX.Y.Z`. The tree must be clean and the tag must be at HEAD.
3. Build the assets: `tools/release.sh fw X.Y.Z` or `tools/release.sh web X.Y.Z` (source IDF first for `fw`). It writes `can-sniffer-<fw|web>-X.Y.Z.bin` and `SHA256SUMS`, never pushes, and prints the commands.
4. Publish: `git push origin <tag>`, then the printed `gh release create ...`.
5. Mirror: `tools/release.sh mirror <tag> --from <assets dir>`, then run the `git -C <dir> push origin release-mirror` it prints. Raw files are cached up to 5 minutes.
6. Check: Settings > Device > Check for updates on a device running the older version.

## Verifying on hardware
- After a firmware change that affects the device's behaviour, flash it and capture the monitor output with `timeout`. Read the log for errors, the reset reason (logged at boot), the free heap and panics.
- If the reset reason is a panic or watchdog, read the core dump with `coredump-info` before changing anything.
- If no car or CAN source is connected, say so. Report bus-dependent checks as unverified rather than passing.
- Record measured numbers in `plan/STATUS.md` → Metrics: sleep current, poll rate, free heap, stack high-water marks and app size.

## Map of the code
`Supervisor` → `CAN driver` (TWAI) → `OBD2` (PID DB, TinyExpr, poll task, DTCs, VIN) → `Web server` (REST, WebSocket, middleware) → Svelte frontend.
Planned: `Recorder` on top of OBD2, `OTA`, and `Modem` (v2) for AT, GNSS, time and MQTT. Details are in `docs/architecture.md`.

<!-- project-board:start -->
## Board workflow
Work is tracked on a local kanban board (`board` command). Data lives in `plan/board/` and is gitignored.
- Visible workflow: Plan, Todo, In progress, Verify, Done. Plan combines the legacy inbox and planned card keys; new cards still use inbox storage. Blocked is a flag, not a column.
- Plan -> Todo is the user's explicit approval. Build only Todo items. The legacy storage keys `inbox` and `planned` remain accepted by existing commands and files.
- At the start of each session run `board list todo` and `board list in-progress`.
- `board start <id>` moves a todo card to in-progress and marks you as working on it; use it (or `claim_card`) before doing any work. When done, move it to verify with `board move <id> verify --notes "what ran + result" --steps "- [ ] check one\n- [ ] check two"` and run `board stop <id>`. Notes are for what you ran and the result; anything the user should check by hand goes in How to verify as `- [ ]` lines (`--steps`).
- Only the user moves cards to done.
- When you verify a card, tick each How to verify step whose whole check you ran and saw pass on the current build (`tick_how_to_verify`, or `board tick <id> <step number>...`). Leave a step unticked if any part is unrun, blocked, reused from an older build or needs the user's judgement; a step naming the device, a car, a phone or a real browser is not met by emulation or a local render. Say in the verify note what each tick rests on. Ticking never moves the card.
- If the `board` MCP server is configured, use its tools instead (`next_card`, `claim_card`, `add_note`, `move_to_verify` with `howToVerify`, `set_how_to_verify`, `tick_how_to_verify`, `add_card`, `merge_cards`, `link_cards`, `release_card`); agents cannot move cards to todo, planned or done.
- Add new items you find with `board add "title"` (or `add_card`); they land in inbox. Use `--needs-you` for unsure items. Both report similar open cards: check them before adding a near-duplicate.
- One piece of work, several cards: when two cards are the same change, or the fix for your card also completes another, fold them with `merge_cards` (`into`, `ids`, `reason`; CLI `board merge <into> <id>... --notes "reason"`). Merged cards leave the board, their How to verify steps move to the target tagged `(#id)`, and they go to done with it, so verify every tagged step too. A card in a different approval state (Plan vs Todo/In progress/Verify) is not merged but proposed, and the user accepts or rejects it. Cards that only touch the same area get `link_cards` (`board link`). Never claim a merged card: work on the card that covers it.
- Always set `type`, `topic`, `lane` and task id (`--task`, `taskId`) on every card you create, decisions and questions included. The topic is the feature or area the card belongs to (`J1979`, `OTA`, `Recorder`); it groups cards on the board and has no order. Reuse a topic already on the board (`board list`) when the work belongs to it; new feature work gets a new topic named after the feature, and the task id starts with it (`J1979.5`). A topic is never a status (`Backlog`, `Todo`, `Later`): unscheduled work is simply a card in Plan. Leave the topic empty only for one-off items that fit no topic. The lane is the code area (firmware, frontend).
- Plan to cards: when a plan is written or changed, every step that has no card gets one in Plan right away (`board add "title" --task <plan id> --topic <topic> --type task`, with the plan step in the description and a testable How to verify). Do not leave work only in plan files; the user explicitly approves work by moving cards from Plan to Todo. Before starting planned work, check `board list` for steps that are missing.
- Questions go on the board, not in chat. When you need a choice from the user (design option, library, scope, an open `D#` decision), do not ask in prose and do not guess. Create a question card with the MCP `add_card`: `type` decision, `options` (2 to 12 short labels, each `"Label :: one-line reason"`), `recommended` (your pick), `multi: true` when several can apply, and enough context in `description`. Never leave the choices only in the title or description: they must be `options`, so the user gets radio buttons or checkboxes. One card per topic, not per question: when a task or plan raises several decisions at once (for one feature: a protocol detail, a UI label, a timeout, a limit), create ONE decision card with `questions` (a list of `{tab, text, options, multi, recommended}`, one entry per decision) instead of `options`. The board shows each as a tab named by `tab` (1 to 3 words) and the user answers them together. Separate decision cards are only for decisions about unrelated work. Collect the questions first, then create the card once. Then continue with unblocked work. The user answers in the board and the card moves to done; read the answer with `board_show` (CLI: `board show <id>`, Answer section) before building on it, and record it in the project's decision log. Without MCP: `board add "question" --type decision --option "A :: why" --option "B :: why" --recommended A` (add `--multi` for pick-several). A decision without options or questions is refused.
<!-- project-board:end -->
