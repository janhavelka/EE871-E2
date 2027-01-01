# AGENTS.md - EE871 E2 Production Embedded Guidelines

## Standards and technical references

The owner authorizes agents to find, read and download standards and
specifications from the owner's accessible Google Drive, local files and
online sources without further approval. For internal project work, agents
may unpack, convert, OCR, annotate and compare copies and extract text,
tables, figures and technical facts. Preserve originals and follow source
terms. Keep restricted material and private links out of Git and uploads.

Verify the edition and amendments. Cite relevant clauses or tables in
original notes. Do not purchase material, bypass access controls or
redistribute restricted content. Record unavailable inputs and continue
independent work.

## CI and local verification

- Work with CI in mind from the start: inspect the relevant workflows and checks
  before implementation, reuse their commands, and keep changes compatible with
  their platforms, pinned dependencies, generated files and test registration.
- Run focused local checks for each change. Reserve remote CI dispatch and waiting
  for major changes: substantial behavior/API changes, cross-module integration,
  persistence/security changes, build/toolchain/dependency/workflow changes, and
  release or major integration milestones. Judge impact, not just diff size.
- Small documentation, comment, formatting and low-risk isolated edits need
  appropriate local verification, not a CI run after every commit or push. Batch
  related work before requesting CI; do not repeatedly dispatch unchanged suites.
- For major changes, use existing CI and verify the exact final commit through
  terminal results; dispatch it if needed. Fix confirmed failures without weakening
  checks. Report checks not run, blocked or failed honestly; never claim an older
  green run verifies a new commit. Honor required merge/release checks and existing
  hooks; do not change workflow triggers or bypass checks to avoid CI.
- Before tagging a release, check CI for every commit pushed for the release
  and for the exact commit to tag. Fix each failure at its cause without
  weakening checks, push the fix and tag only a commit whose complete CI run
  passed. After pushing the tag, confirm its own CI run passes. If a run fails
  before the release is published, fix it and move the unpublished tag to the
  fixed commit. Report each failed run with its cause and fixing commit.

## Git workflow

- Before editing, fetch and inspect the current branch and upstream; fast-forward
  only when safe.
- Keep the whole promptset on its existing branch. Do not create a branch or
  worktree per prompt or agent unless the user asks.
- Assume concurrent agents. Preserve unrelated changes; never stash, discard,
  overwrite, or commit them. A dirty worktree alone is not a blocker.
- After relevant checks pass, stage only your own files or hunks, then commit
  and push each meaningful completed chunk, including multiple times within
  one prompt and before finishing. No further permission is needed.
- When using subagents, the lead owns Git mutations for their shared work.
- Confirm upstream synchronization. Follow the CI and local verification policy
  above; report conflicts or sync failures and never force-push to resolve them.

## PlatformIO

On Windows, use `.\scripts\pio.cmd <arguments>`; it selects the current user's
VS Code-managed installation. Never install another PlatformIO Core; if the
wrapper cannot find it, stop and report the missing installation.

## Role and Target
You are a professional embedded software engineer building a production-grade EE871 CO2 sensor library using the E2 bus.

- Target: ESP32-S2 / ESP32-S3 with Arduino (PlatformIO) or native ESP-IDF; the core is framework-neutral C++.
- Goals: deterministic behavior, long-term stability, clean API contracts, portability, no surprises in the field.
- These rules are binding.

---

## Repository Model (Single Library)

```
include/EE871/          - Public API headers only (Doxygen)
  CommandTable.h        - Control bytes, custom addresses, bit masks
  Status.h
  Config.h
  EE871.h
  Version.h             - Auto-generated (do not edit)
src/                    - Implementation (.cpp)
examples/
  01_*/
  common/               - Example-only: the console for both frameworks (Ee871Console),
                          the two wires (E2Bus, E2Gpio), BoardConfig.h
    testkit/            - Copy of the shared console from DriverBench. Never edit it here
  idf/                  - Native ESP-IDF example project with the same console
test/                   - Driver test, console test, model of the probe,
                          program for the test of the hardware plan (hil/)
tools/                  - Hardware test plan and its PC test, contract-check and
                          table-check scripts, testkit/ (copy of the shared runner)
scripts/                - Version generator, portable PlatformIO wrapper
docs/                   - Maintained docs, protocol reference, vendor PDFs/extracts
platformio.ini
CMakeLists.txt
idf_component.yml
library.json
README.md
CHANGELOG.md
AGENTS.md
```

Rules:
- `examples/common/` is NOT part of the library. It simulates project glue and keeps examples self-contained.
- No board-specific pins/bus setup in library code; only in `Config`.
- Public headers only in `include/EE871/`.
- Examples demonstrate usage and may use `examples/common/BoardConfig.h`.
- Keep the layout boring and predictable.

---

## Core Engineering Rules (Mandatory)

- Deterministic: no unbounded loops or waits; all timeouts use explicit deadlines.
- Lifecycle: `Status begin(const Config&)`, `void tick(uint32_t nowMs)`, `void end()`.
- E2 bus operations are synchronous but bounded by documented timeouts; `tick()` is for periodic polling or scheduling.
- No `delay()` in library code. Only `delayUs()` from the E2 HAL for bit timing.
- No heap allocation in steady state (no `String`, `std::vector`, `new` in normal ops).
- No logging in library code; examples may log.
- No macros for constants; use `static constexpr`. Macros only for conditional compile or logging helpers.
- Prefer the simplest implementation that preserves protocol correctness,
  bounded timing, precise diagnostics, and source compatibility. Do not add
  generic frameworks, service registries, async engines, hidden schedulers, or
  broad abstractions for one device-specific need.
- Field stability is higher priority than API convenience. If a shortcut would
  hide a side effect, collapse useful error detail, or make recovery ambiguous,
  use the explicit and testable path instead.

---

## Simplicity, Safety, and Field Robustness

- Keep the core library boring: small public APIs, explicit state, fixed-size
  data, and direct protocol helpers.
- Fail closed on invalid configuration, unsupported identity, missing CO2
  capability, bus-stuck conditions, PEC mismatch, or range violations. Do not
  silently continue with guessed behavior.
- Preserve distinguishable failures. Do not collapse timeout, NACK, bus-stuck,
  clock-stretch timeout, PEC mismatch, invalid config, unsupported feature,
  sensor-status error, and out-of-range data into a generic failure.
- Use `DEVICE_NOT_FOUND` only for definite absence/presence failure. Use
  `NOT_SUPPORTED`, `OUT_OF_RANGE`, `PEC_MISMATCH`, `BUS_STUCK`, `TIMEOUT`,
  `NACK`, or a more precise existing code when the device responded but the
  result is invalid or unsupported.
- Do not hide bus or sensor side effects inside convenience APIs unless the API
  name, docs, examples, and tests make the side effect explicit.
- Prefer explicit recovery over background magic. The application owns sample
  cadence, power policy, and aggregate health decisions. Its explicit opt-in
  `readNackRetries` may permit at most three additional MV3/MV4/status frame
  attempts after a control-byte NACK, successful STOP, and idle-line checks.
  Each retry has a fixed 1 ms HAL pause. Defaults remain one attempt; identity,
  custom reads, all writes, PEC failures, and timeouts are never retried.
  The optional bounded `allowReadRetry` callback can veto further attempts for
  application cancellation, deadlines, or latched HAL errors. No hidden reset.
- `OFFLINE` is a label. It refuses no call, and the next good transfer returns
  to `READY`.
- While the driver does not know what the probe supports, typed calls that need
  a feature flag return `STATE_UNKNOWN` before traffic.
- Keep sensor-domain failures separate from transport health. A reported CO2
  sensor status error or validated out-of-range reading is not the same as an
  E2 communication failure when bus I/O succeeded.
- Every field-facing feature needs native fake coverage for success, absence,
  timeout/NACK or equivalent transfer failure, boundary values, and state
  transitions before it is treated as production-ready.

---

## E2 Bus Transport + HAL (Required)

- EE871-E2 is a GPIO-style E2 bus driver, not a hardware I2C driver.
- The library MUST NOT own the bus. It never touches `Wire` or I2C drivers directly.
- `Config` MUST accept a transport adapter for the E2 HAL:
  - `setScl(level)` / `setSda(level)` where level=1 means release line (open-drain high), level=0 means pull low.
  - `readScl()` / `readSda()` for clock stretching and data sampling.
  - `delayUs(t)` for bit timing.
- E2 line control, delays, and timebase MUST remain injected through callbacks or public inputs.
- Transport errors MUST map to `Status` (no leaking platform-specific error codes).
- The library MUST NOT configure bus timeouts, pull-ups, pins, GPIO drivers,
  Arduino `Wire`, ESP-IDF handles, FreeRTOS tasks, logging, or global bus objects.

---

## E2 Electrical + Timing Requirements (Mandatory)

- Two-wire open-drain bus (CLK, DATA, GND). Idle is high via pull-ups.
- Pull-ups: 4.7k to 100k; bus-high voltage 3.6-5.2 V (recommended 4.5-5.0 V).
- Use a bidirectional open-drain level shifter if the MCU is 3.3 V.
- Cable length guideline: <= 10 m.
- Clock rate 500-5000 Hz; `tCLKH >= 100 us`, `tCLKL >= 100 us`.
- START: DATA high->low while CLK high, wait >= 4 us, then pull CLK low.
- STOP: DATA low->high while CLK high.
- Data stable while CLK high; transitions only while CLK low (except START/STOP).
- Clock stretching: slave may hold CLK low up to 25 ms after any bit; total per byte <= 35 ms.
  - When releasing CLK high, read back `readScl()` and enforce timeouts.

---

## E2 Framing, Control Byte, PEC (Mandatory)

- Each byte is 8 bits MSB first plus ACK/NACK 9th bit.
- Control byte:
  - b7..b4: MainCommand
  - b3..b1: DeviceAddress (0-7)
  - b0: R/W (1 = read, 0 = write)
- PEC is the low byte of the sum of all transmitted bytes.
  - Read: `PEC = (ControlByte + DataByte) & 0xFF`
  - Write: `PEC = (ControlByte + AddressByte + DataByte) & 0xFF`
- Always verify PEC for every transaction.
- Read sequence: START -> ControlByte(read) -> DataByte -> PEC -> master NACK -> STOP.
- Write sequence: START -> ControlByte(write) -> AddressByte -> DataByte -> PEC -> STOP.

---

## Required Transaction Recipes

- Read normal byte (control byte read):
  - START, ControlByte(read), DataByte, PEC, master NACK, STOP, verify PEC.
- Read custom memory at address A:
  - Write 0x50 with pointer high=0x00, pointer low=A, PEC, STOP.
  - Read with 0x51, verify PEC. For multi-byte, repeat reads; pointer auto-increments.
- Write custom memory byte at address A:
  - Write 0x10 with AddressByte=A, DataByte=value, PEC, STOP.
  - Wait for commit with timeout, then read back to verify.

---

## EE871 Device Requirements

- Default bus address 0; configurable via custom memory `0xC0`.
- Identification:
  - Group = 0x0367 (read low via 0x11, high via 0x41).
  - Subgroup = 0x09 (read via 0x21).
  - Available measurements = 0x08 (read via 0x31, bit3 = CO2).
- Status byte (0x71) bit3 indicates CO2 error; reading status can trigger a new
  measurement only when the interval is >15 s and the previous value is >10 s old.
- Measurement values:
  - MV3 (fast response) low/high via 0xC1 / 0xD1.
  - MV4 (averaged) low/high via 0xE1 / 0xF1.
  - Read low byte first, then high byte to latch paired data.
  - MV1 and MV2 are not defined for EE871; treat as unsupported.
- Custom memory access:
  - Set pointer with 0x50 (address high, address low).
  - Read with 0x51; pointer auto-increments.
  - Write with 0x10 (address, data).
- Error codes are read from custom memory `0xC1` when status bit3 indicates error.
  - CO2 error codes: 1 (supply voltage low), 200 (sensor counts low),
    201 (sensor counts high), 202 (supply voltage breakdown at peak).

### Important custom memory addresses
- 0x00/0x01 firmware version, 0x02 E2 spec version.
- 0x03 offset/gain support and 0x04 adjustment-point support: bit3 permits CO2
  access; the high nibble is reserved. Typed calibration APIs check these on
  demand before accessing the calibration registers.
- 0x07-0x09 feature flags (operating functions, modes, special features).
  Validate reserved bits before installing the cache: masks 0x08, 0xFC, 0xFE.
- 0xA0-0xAF serial number (read-only), 0xB0-0xBF part name (read/write).
- 0xC0 bus address, 0xC1 error code.
- 0xC6/0xC7 global measurement interval (0.1 s units), 0xCB specific CO2 interval factor.
- 0xD3 filter, 0xD8 operating mode, 0xD9 auto adjustment control/status.
- 0xFE/0xFF pointer visibility.

---

## Measurement Timing (EE871 CO2)

- Warm-up: 5-10 s after power-up before relying on readings.
- Measurement time: ~0.7 s.
- Global interval: 15-3600 s (typical default 15 s).
- Status read can trigger a measurement only when the global interval is >15 s
  and the last measurement is older than 10 s (AN1611-1 sections 4 and 10).
  - New data available ~5-10 s after trigger; trigger resets interval counter.

---

## Write Timing and Flash Behavior (Mandatory)

- Direct custom-memory writes (0x10 at device address 0) can cause up to 150 ms
  of flash-related CLK-low extension. A 0x50 pointer update is volatile, not a
  flash write; it retains the ordinary STOP timeout.
- 0xC6/0xC7 interval write commits after both bytes; delay up to 300 ms.
- After persistent writes, wait with a deadline and read back to verify.
- Primary authority: [AN1611-1](https://www.epluse.com/fileadmin/data/product/application_note/E2-Interface-CO2.pdf),
  section 5/page 5 (0x10 flash timing), sections 7.1-7.2/page 8 (0x50 read pointer).
- Persistent custom-memory writes, interval writes, address writes, and
  maintenance calibration writes must be explicit. Do not hide persistence
  behind read or normal sampling APIs.
- Multi-step or persistent writes must either keep cached state and hardware
  synchronized or expose an explicit dirty/resync-needed diagnostic.
- Failed single-byte and raw writes also become uncertain once PEC transmission
  starts unless a final PEC NACK is definitely observed. Preserve the original transfer
  error and every affected register; later writes must not erase earlier targets.
- Only successful `resyncPersistentConfig()` clears persistent dirty state.
  `recover()` restores communication but retains uncertainty, as do end/begin.
  Resync requires readable/coherent current fields and current support for
  pending conditional registers; it does not prove the requested values applied.
- Auto-adjust status requires advertised support and valid reserved bits.
  `startAutoAdjust()` checks status first and returns `BUSY` if already running.
  Resync of an uncertain start checks for idle before calibration readback and
  does not certify that the calibration request ran or succeeded.
- Do not add new persistent-write APIs without documenting whether they are
  maintenance operations and how partial write failure is diagnosed.

---

## Measurement and Status Semantics

- Raw MV3/MV4 reads and checked sample reads are different APIs. Keep that
  distinction visible in names, docs, examples, and tests.
- Status reads are side-effecting: reading status can start or trigger a new
  measurement and reset timing under documented conditions.
- For checked CO2 sample helpers, read the required measured value first and
  read status second so the status evaluates the last measured value and may
  start the next measurement under the timing conditions above.
- Do not read status only to make a raw value API look safer. If a helper reads
  status, the helper name and documentation must make that explicit.
- Warm-up state, triggered-measurement delay, stale-data policy, unsupported
  MV1/MV2 access, CO2 status errors, PEC mismatch, and out-of-range values must
  remain distinguishable through API status, result metadata, or documentation.
- Do not invent sample freshness, warmup, or owner scheduling policy inside the
  core library. Applications decide cadence and field policy.

---

## Concurrency, ISR, and Validation Honesty

- Driver instances are not thread-safe. Applications must externally serialize
  access when multiple tasks share a driver or physical E2 lines.
- Public APIs are not ISR-safe unless a specific API explicitly documents and
  proves otherwise. E2 signaling, delay callbacks, health tracking, and
  persistent writes are task-context operations.
- Transport callbacks must be bounded, deterministic, and must not recursively
  call public methods on the same driver instance.
- Tests, reports, README, release notes, and hardware validation matrices must
  not invent results. If hardware, ESP-IDF, fault injection, or long-run field
  validation was not run, say so directly.
- Examples must be labeled honestly as diagnostic, bring-up, or production
  templates. Production-oriented examples must show ownership, serialization,
  timeout policy, recovery cadence, level-shifting assumptions, pull-up
  assumptions, and bounded scheduling clearly.

---

## Driver Architecture: Managed Synchronous Driver

The driver follows a managed synchronous model with health tracking:

- All public E2 operations are blocking but bounded by documented timeouts.
- Public APIs that touch the E2 bus are not ISR-safe unless explicitly proven otherwise.
- `EE871` instances are not thread-safe; callers must use one owner task/context
  or externally serialize all access.
- Shared GPIO/E2 bus users must serialize access outside the library.
- Transport callbacks must be bounded, deterministic, and must not recursively
  call into public methods on the same driver instance.
- `tick()` may be used for periodic polling, measurement scheduling, or recovery policies.
- Health is tracked via tracked transport wrappers; public API never calls `_updateHealth()` directly.
- Recovery is manual via `recover()`; the application controls sample retries
  and may explicitly enable the narrow bounded control-NACK retries above.

### DriverState (4 states only)

```cpp
enum class DriverState : uint8_t {
  UNINIT,    // begin() not called or end() called
  READY,     // Operational, consecutiveFailures == 0
  DEGRADED,  // 1 <= consecutiveFailures < offlineThreshold
  OFFLINE    // consecutiveFailures >= offlineThreshold or recover() failed; only a label
};
```

State transitions:
- `begin()` success -> READY
- Any E2 transfer failure in READY -> DEGRADED
- Tracked success in DEGRADED or OFFLINE -> READY
- Successful recover() -> READY
- Failed recover() from READY/DEGRADED/OFFLINE forgets the capabilities and sets OFFLINE
- Failures reach `offlineThreshold` -> OFFLINE
- `end()` -> UNINIT

### Transport Wrapper Architecture

All E2 bus operations go through layered wrappers:

```
Public API (readStatus, readCo2Fast, readCo2Average, customRead, customWrite)
    v
Protocol helpers (readControlByte, customRead/write)
    v
TRACKED wrappers (_readControlByteTracked, _writeCommandTracked)
    v  <- ordinary transfer health tracking lives here
RAW wrappers (_readControlByteRaw, _writeCommandRaw)
    v
Transport callbacks (Config::setScl/setSda/readScl/readSda/delayUs)
```

**Rules:**
- Public API methods NEVER call `_updateHealth()` directly.
- Protocol helpers use TRACKED wrappers -> health updated automatically.
- The read tracked wrapper applies the opt-in retry bound and updates health
  once for the final frame result. Fixed-size saturated retry counters remain
  separate from health; eligible NACKs are counted even when retry is disabled.
  The latest NACK-bearing frame's outcome stays cached through later ordinary
  successes. Session retry diagnostics reset on end/begin, not recover.
- `_busResetRaw()` provides health-neutral bounded reset clocks and STOP.
- `_validateIdentityRaw()` checks group, subgroup, and CO2 capability;
  `_readFeatureFlagsRaw()` loads capability flags into temporary values.
- `probe()` uses RAW wrappers -> no health tracking (diagnostic only).
- `recover()` delegates to `_recoverTracked()`, which uses those raw helpers
  and calls `_updateHealth()` once for the entire attempt. Failure calls
  `invalidateDeviceState()` and sets OFFLINE; only full success installs the new cache.
- Ordinary read and volatile pointer-write STOPs use `bitTimeoutUs`.
  Only direct custom-memory write STOPs use `flashStretchTimeoutUs` for the
  documented EE871 flash extension, at every supported device address.
  Explicit raw reset retains that longer allowance for a possibly pending
  flash commit. START/byte transfer waits retain generic E2 bit/byte limits.

### Health Tracking Rules

- `_updateHealth()` called ONLY inside the two tracked transfer wrappers and
  `_recoverTracked()`.
- State transitions guarded by `_initialized` (no DEGRADED/OFFLINE before `begin()` succeeds).
- NOT called for config/param validation errors (INVALID_CONFIG, INVALID_PARAM).
- NOT called for precondition errors (NOT_INITIALIZED).
- `probe()` uses raw E2 transfers and does NOT update health (diagnostic only).

### Health Tracking Fields

- `_lastOkMs` - timestamp of last successful E2 operation
- `_lastErrorMs` - timestamp of last failed E2 operation
- `_lastError` - most recent error Status
- `_lastCleanupError` - STOP result after the last transfer that had already failed
- `_consecutiveFailures` - failures since last success (resets on success)
- `_totalFailures` / `_totalSuccess` - session counters (reset on end/begin,
  retained by recovery, stop at max)

---

## Versioning and Releases

Single source of truth: `library.json`. `Version.h` is auto-generated and must never be edited.

SemVer:
- MAJOR: breaking API/Config/enum changes.
- MINOR: new backward-compatible features or error codes (append only).
- PATCH: bug fixes, refactors, docs.

Release steps:
1. Update `library.json`.
2. Update `CHANGELOG.md` (Added/Changed/Fixed/Removed).
3. Update `README.md` if API or examples changed.
4. Commit and tag: `Release vX.Y.Z`.

---

## Naming Conventions

- Member variables: `_camelCase`
- Methods/Functions: `camelCase`
- Constants: `CAPS_CASE`
- Enum values: `CAPS_CASE` or `X1`, `X2` for short forms
- Locals/params: `camelCase`
- Config fields: `camelCase`

---

## Framework Boundary And ESP-IDF Examples

- Public/core code must stay framework-neutral: no Arduino or ESP-IDF framework
  headers in `include/` or `src/`.
- Core code must not own GPIO, timing, or bus resources; hardware access belongs
  behind injected callbacks/adapters/config.
- Hardware validation and ESP-IDF build claims must not be invented. Record only
  commands and hardware scenarios that were actually run.
- Both examples run the same console. Its source in `examples/common/` includes no
  framework header, only `E2Gpio.h` uses the GPIO driver of ESP-IDF, which Arduino has too.
- ESP-IDF examples must be native IDF programs using `app_main` and native driver
  headers.
- ESP-IDF examples must not use
  `ArduinoCompat`, `IdfArduinoCompat`, `Arduino.h`, `Wire.h`, `String`,
  `Serial`, `TwoWire`, `HardwareSerial`, or Arduino-style facades.

## Commit and pull request attribution

Credit human contributors for their work. Omit AI co-author trailers, AI-generated
signatures or sign-offs, generated-by footers, session links, and other AI
attribution from commit messages and pull request titles and descriptions.
