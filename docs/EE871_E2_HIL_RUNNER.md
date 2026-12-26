# EE871-E2 HIL and Soak Tools

Last updated: 2026-12-26

`tools/ee871_hil_runner.py` drives the example serial CLI and records
repeatable hardware-in-the-loop evidence. Its default plan avoids persistent
writes. A runner PASS means the selected CLI responses matched parser
expectations; CO2 accuracy, calibration, fault tolerance, and long-run claims
need the corresponding bench evidence.

A complete prompt does not prove that the response body arrived intact. The
runner also requires complete, unique health/dirty records, the stress duration,
rate when applicable, all mixed-operation rows and health delta, and complete
measurement/status values. Missing or malformed required fields cannot PASS.
These checks detect omitted records; they are not a checksum over serial text.
Host writes have a two-second timeout and reject short writes. Command completion
uses the response deadline without a separate blocking serial drain.

Completed campaigns, tested versions, and outstanding hardware validation are
maintained in the
[hardware validation matrix](EE871_E2_HARDWARE_VALIDATION_MATRIX.md).

When injecting control NACKs, record the preceding transaction context. The
September 11 EE871 fixture returned ACK plus invalid data/PEC for a
wrong-address frame immediately after an unconsumed custom-pointer update;
the same frame NACKed after a normal custom read consumed that pointer.
Identity-scan absence alone therefore did not guarantee the injection's
expected NACK. This is a recorded fixture observation, not an alternate
addressing contract; the driver rejected both errors without retrying custom
reads. Keep such unexpected observations separate from a harness PASS.

## Setup and Default Run

Build and flash the intended example before attaching the runner. On Windows,
use the repository PlatformIO wrapper, for example
`.\scripts\pio.cmd run -e ex_bringup_s3`; build environments and platform pins
are defined in [platformio.ini](https://github.com/janhavelka/EE871-E2/blob/main/platformio.ini). Close other serial monitors
so the runner owns the port.

**Leave the CLI input empty before attaching any of the three tools.**
The first newline submits any buffered command, including a valid persistent
write. A non-persistent plan cannot prevent an earlier command from running.

Live serial tools require `pyserial` in the active Python environment. Dry
runs and parser tests use the Python standard library.

```powershell
python -m pip install pyserial
python tools/ee871_hil_runner.py --port COM7 --output-dir hil_logs
```

The default sequence is:

```text
version
help
probe
read
selftest
drv
dirty
stress 50
drv
dirty
```

`probe` is health-neutral. `read`, `selftest`, and `stress` contain tracked E2
operations and can change health counters. `selftest` also reads status,
which can trigger a measurement under the conditions below. A normal run
requires clean persistent state.

| Argument | Purpose / default |
|---|---|
| `--port` | Serial port, such as `COM7` or `/dev/ttyUSB0`. |
| `--baud` | 115200. |
| `--timeout` | Initial CLI synchronization timeout, 8 s. |
| `--command-timeout` | Ordinary command timeout, 20 s; long built-in commands have their own bounds. |
| `--idle` | Settle time after a complete prompt, 0.35 s. |
| `--output-dir` | Parent artifact directory, `hil_logs`. |
| `--address` / `--device-address` | Expected E2 address metadata; does not retarget the firmware. |
| `--board`, `--target-name`, `--operator` | Bench metadata. |
| `--dry-run` | Writes the planned artifacts without opening serial; verdict is INCOMPLETE. |

On attachment, the tools open the port with DTR/RTS deasserted and send
`\ndirty\n` once. The `dirty` command itself reads cached state without E2
traffic. Synchronization requires a
`=== Persistent Config Dirty State ===` section containing the dirty flag,
error code and detail, error message and resync flag, followed by a
newline-terminated prompt. Extra records between the section title and its
prompt invalidate the response. An earlier error, startup prompt or driver
health report cannot substitute for it. The protocol cannot distinguish
an identical complete response already queued on the port.

Framing is independent of the flag values. The soak runner also checks for
clean state and crash markers on attachment. During a command, a complete
error can finish the response even when the success value is absent.
A framing timeout stops the remaining HIL plan to prevent shifted responses.

## Manual Checked CO2 Diagnostics

The Arduino and native ESP-IDF bring-up CLIs both provide these explicit
commands:

```text
co2fastsample
co2avgsample
```

They read the selected MV3/MV4 low byte, high byte, then status. Only a CO2
status error with advertised error-code support adds the custom-pointer update
and error-code read. A failed value read stops before status. These commands
are not included in default, extended, niche or soak plans; existing `read`,
`co2fast` and `co2avg` remain raw value commands.

The `Checked CO2 Sample (MV3)` or `(MV4)` section reports the overall `Status`
and `Message`, then evidence for each step:

| Output | Meaning |
| --- | --- |
| `Checked sample valid: yes/no` | Successful requested transfers and clear sensor status. |
| `Value read: attempted=..., valid=...` | Whether the raw word procedure ran and completed; `Raw CO2: N ppm` appears only when valid. |
| `Status read: attempted=..., valid=...` | Whether status was requested and transferred successfully; valid status prints `Sensor status: 0xNN` and `CO2 error: yes/no`. |
| `Error code read: attempted=..., valid=...` | Whether supported error detail was needed and transferred; valid detail prints the raw `Error code: N (name)`. |

Attempted steps include their exact result and message. Unattempted steps
explicitly print `attempted=no, valid=no` without a misleading default OK
result. A later failure preserves successful earlier evidence. A status error
returns `CO2_SENSOR_ERROR` when detail succeeds or is unsupported, retaining
known or unknown codes. If error-detail transfer fails, its exact transfer
failure is the overall result while the sensor-status error remains visible.
Sensor-domain rejection adds no transport-health failure; real transfers and
existing frame retry outcomes keep their ordinary health accounting.

Checked success does not certify warm-up, freshness, accuracy, application
range or product model. All raw 16-bit words, including 0 and 65535, remain
representable; apply an application range separately. Status can trigger the
next measurement and reset its interval counter only when the global interval
is greater than 15 s and the previous value is older than 10 s. Reading the
value before status does not establish that a fresh conversion occurred.

## Requested-Delay Diagnostics

Both CLIs provide `bounds`, a bus-silent diagnostic using the configured
settings and the pure `operationTimingBound()` API. It reports maximum
requested protocol-delay sums without performing the selected operations.
Callback execution, scheduler latency and optional callback overhead are not
included; these are not measured wall-clock limits. The separate `timing`
command runs live bus tests. See the
[API contract and derivation](../README.md#programmatic-requested-delay-bounds).

## Extended and Niche Plans

```powershell
python tools/ee871_hil_runner.py --port COM7 --include-extended --include-niche
```

`--include-extended` (alias `--extended-safe`) adds `stress 500`, repeated reads,
probe/read/selftest cycles, and recovery/health/dirty checks. Use
`--read-loop-count N` and `--cycle-loop-count N` to control repetition.

`--include-niche` adds identity/configuration reads, parameter guards,
GPIO/E2 diagnostics, trace/sniffer checks, and `stress_mix 500`. Guard commands
fail before writing. Neither plan writes calibration, address, interval,
filter, factor, part name, or operating mode.

The niche plan targets a specific fixture. It expects one compatible EE871,
`Available=0x08`, clear CO2 status, and readable error code, serial number,
part name, address, interval, factor and filter. It expects `mode` to return
`NOT_SUPPORTED`. A different capability set can fail this plan even when
the driver handles it correctly. Inspect the scan output to confirm which
address responded. The `--address` option only records metadata.

The `timing` diagnostic tries equal low and high periods of 995, 500, 250,
200, 150 and 100 µs, with 10 µs setup.
The runner checks for a summary and at least one successful identity and
PEC validation. Review the individual results for failed settings. Measuring
waveform timing requires external instrumentation.

## Serial Framing Discriminator

`tools/ee871_serial_discriminator.py` repeats the state-only `dirty` command
without E2 traffic. It checks clean responses and records response-length and
SHA-256 histograms, isolating CLI/native-USB framing from sensor transport.

```powershell
python tools/ee871_serial_discriminator.py --port COM7 `
  --count 10000 --run-dir hil_logs/serial_discriminator_10000 `
  --expected-library-version 1.1.0
```

Choose a new or empty `--run-dir`. Version checks match fields printed by
`version`. Both examples report the EE871 library version. Only the Arduino
example also reports the Arduino and underlying IDF versions, so omit
`--expected-arduino-version` and `--expected-idf-version` on the native IDF
CLI. Record the firmware commit separately because unreleased builds can
share the `1.1.0` version string.

## Soak and Scheduled NACK Policy

`tools/ee871_soak_runner.py` runs a non-persistent soak with scheduled
MV3/MV4/status reads, health/dirty checks, and periodic `stress_mix` blocks:

```powershell
python tools/ee871_soak_runner.py --port COM7 `
  --duration-hours 8 --board ESP32-S3-PSRAM --target-name ex_bringup_s3
```

Defaults are one sample cycle per 60 s and `stress_mix 500` every 30 minutes.
Use `--sample-interval-seconds`, `--stress-period-minutes`, and `--stress-count`
to change these. Status reads can trigger another measurement only when the
global interval is >15 s and the previous measurement is >10 s old.

If supplied, `--run-dir` must be new or empty. Preflight expects the EE871
identity and `Available=0x08`, records the measurement interval and runs
`stress_mix` with at most 100 operations. Periodic and final stress groups
use the full configured count. The final group checks the interval against
the preflight value.

The harness has a separate, narrowly scoped retry policy.

- Only scheduled `co2fast` or `co2avg` commands are eligible.
- The failed attempt must end at a prompt (`wait_reason=prompt`) and contain
  one complete `NACK` status with code 8 and one `Message: Control byte NACK`
  line in the same response. An offline driver can retain code 8 with a
  different message. A NACK alone does not identify its sensor-internal cause.
- Both the first attempt and its retry must have a single, unambiguous
  response. A later OK in the same capture cannot override an earlier NACK.
  Ordinary bus trace lines are allowed.
- One extra command is allowed after `--scheduled-nack-retry-ms` (default
  1500 ms; zero disables it). Both attempts stay in the transcript.
- A successful retry records `SCHEDULED_CONTROL_NACK_RECOVERED`; failure
  remains a hard failure. Preflight, status, health, dirty, maintenance,
  `stress_mix`, and serial framing failures are outside this exception.
  A missing prompt leaves the timeout recorded as a failure. The runner
  closes the port and skips the rest of that group. A later group can
  reconnect, but the soak verdict remains FAIL.

The driver also supports opt-in `Config::readNackRetries`: 0..3 additional
MV3/MV4/status frame attempts after a control-byte NACK, clean STOP/idle checks,
and a fixed 1 ms HAL pause. Its optional application guard can veto retries.
The driver counts each final frame result once in health and retains separate
NACK/retry diagnostics; see the
[protocol retry contract](EE871_E2_Protocol_and_Register_Map.md#134-bounded-read-retries-and-health).
Default example configurations leave driver retries disabled.

Record both policies with the firmware configuration when reporting results.
A harness retry sends another full CLI command and is tracked normally; a
recovered harness result does not demonstrate an internal driver retry. To
isolate driver retry behavior, disable the harness policy with
`--scheduled-nack-retry-ms 0` and capture the driver diagnostics in the target
application.

The soak atomically replaces `checkpoint.json` after every record. Normal
finalization writes `summary.json` and removes the redundant checkpoint.

## Persistent Maintenance

Manual CLI setters can write immediately when admission is open. The
confirmation below applies to the HIL runner. A live persistent plan
requires explicit flags and an interactive confirmation.

```powershell
python tools/ee871_hil_runner.py --port COM7 `
  --include-persistent-writes --confirm-persistent-writes
```

The live prompt requires `RUN EE871 PERSISTENT WRITES`.
`--confirm-persistent-writes` also accepts the exact argument
`I UNDERSTAND EE871 PERSISTENT WRITES` for scripted wrappers; this does not
bypass the live prompt.

| Option | Persistent change |
|---|---|
| `--maintenance-interval <150..36000>` | Interval in deciseconds; omitted means read and rewrite the current value. |
| `--write-co2-offset <-32768..32767>` | CO2 offset. |
| `--write-co2-gain <0..65535>` | CO2 gain. |

Use a bench sensor with recorded original settings. Immediately before each
interval, offset or gain write, the runner requires a complete successful
baseline for that target from the current maintenance preflight and fresh clean
dirty/resync diagnostics. A fresh cache-only `operation` response must also
report open application admission immediately before every destructive send.
This applies to explicitly supplied values too. A
value cached by an earlier safe or niche read cannot supply the baseline. The
default interval rewrite uses only the current preflight baseline.

Diagnostic values and completeness checks use the same bounded current response
section. Unexpected sections or duplicate section headers, including duplicates
with different capitalization, block maintenance. Resync requires exactly one
`Before:` followed by one `After:` inside its own section, with the operation
status between those markers. Only the `After:` fields establish current state.
Clean dirty/resync flags must agree with an `OK` dirty-error name and code zero.
Contradictory diagnostics cannot authorize a write.

The baseline stays separate from the requested value and later observations.
Each admitted write consumes the clean diagnostic observation; another write
requires a successful clean check and a new open `operation` response after it.
The first failed or incomplete maintenance baseline, write, readback, dirty,
resync or operation-admission response latches a
campaign failure. Later clean diagnostics or successful reads cannot reopen
write admission. The original result and the reason for each blocked send stay
in the artifacts. Read-only diagnostics may continue while framing remains
synchronized; a framing timeout stops the remaining plan.

A successful requested-value write is not restoration. The runner does not
automatically restore settings or reconcile uncertain writes. Those require
an operator-owned decision outside this runner, using the recorded baseline,
requested value and actual readback evidence.

Both bring-up CLIs provide a manual `operation` command for the latest
`PersistentOperationResult`. It is cache-only: it does not touch E2, update
health/retry counters, reset state, resync or write. The record identifies the
outer raw or typed operation and complete target range, with up to 16 requested
and observed bytes, validity/progress masks, an effect summary and the exact
original result. Each mask bit refers to its relative target byte. A valid
observation requires a successful read frame; a matching byte proves only the
stored value read. An acknowledged write alone is not verified.

Its `Persistent Operation` section prints `Operation`, `Target`, `Effect`,
the six masks, `Requested bytes` and `Observed bytes` (`--` marks invalid
bytes), `Operation result` and its message, and the current
`Maintenance admission: open|blocked`. The original operation result is
diagnostic history, not the outcome of a new bus operation.

For maintenance admission, the runner requires one current `Persistent
Operation` section and one `Maintenance admission: open` line inside it.
Blocked, malformed, duplicate or missing admission cannot authorize a send.
Later open admission, successful resync or clean diagnostics cannot clear an
existing campaign failure. Only the opted-in persistent plan adds this
pre-write diagnostic; default, extended, niche and soak plans are unchanged.

CLI maintenance admission blocks dirty configuration and any retained possible
effect without matching readback. A possible write to stored address `0xC0`
also blocks later mutations, even with matching readback, because the active
address transition requires an explicit application-owned candidate-session
decision. The diagnostic does not make that decision or provide a reset/admit
command. Recovery and coherence resync retain the operation record, so they
cannot silently reopen admission after an uncertain write. Existing runtime
confirmation and the host campaign failure latch remain separate requirements.

Within one driver instance, the record survives reads, recovery, end/begin
and resync. A reboot loses this RAM record. The next outer core mutation,
including a rejected call, replaces it. Core
writes still permit accumulating multiple pending targets; the record is not
a history or a replacement for the existing dirty bitmap. The application must
keep its baseline, requested values and admission decision across operations.
`operation` adds no HIL campaign or automatic restoration procedure. This
software evidence does not qualify physical persistent writes, address
activation or calibration outcomes.

Typed offset/gain commands now check `0x03` for CO2 adjustment support before
accessing calibration. Unsupported or malformed capability bytes return
`NOT_SUPPORTED`; an opted-in calibration plan expects success and records
that rejection as a failed requested operation. Inspect support before
selecting these maintenance options. Raw calibration-register writes bypass typed
capability checks and are not a substitute for an unsupported typed write.

Dirty state covers uncertain single-byte/raw writes as well as multi-byte
writes. `resync` must read every uncertain target successfully; recovery or
another successful write does not clear the record. A pending auto-adjustment
trigger keeps resync `BUSY` while adjustment runs. A clean resync establishes
readable current configuration, not that the requested values or calibration
were applied. Compare the readback with recorded expected values before
accepting a maintenance result.

## Operator Fault Steps

`--include-unplug-replug`, `--include-stuck-line`, and `--include-power-cycle`
insert operator prompts. At each prompt, enter `done` after applying/restoring
the requested fault. `skip` skips only that prompt. Subsequent checks still
run, including checks for the requested fault. Use `abort` to stop the run.
The tools do not induce faults themselves. Operator steps require review
unless a detected failure takes precedence.

## Artifacts and Verdicts

After argument validation and any required runtime confirmation, the HIL
runner creates a timestamped directory for three reports.

- `serial_transcript.txt`: serial responses and command results.
- `summary.json`: metadata, parsed state, counts, verdict, and compact command
  ledger; abnormal rows retain bounded excerpts. For maintenance,
  `parsed_state.maintenance` keeps target baselines and expected values separate
  from later observations and retains the first campaign failure.
- `summary.md`: readable summary and artifact index.

If the output directory remains writable, the runner also writes these
reports after a serial open, synchronization, command I/O or close failure.
It stops sending commands and returns FAIL (exit 1). The reports retain
completed results and the failing phase. If closing the port also fails,
the original failure and the cleanup error are both recorded.

The transcript retains output received before a disconnect or Ctrl+C.
An operator interrupt alone leaves the run INCOMPLETE. An earlier failure
still takes precedence if the operator interrupts serial cleanup.

An I/O error, timeout or interrupt during a destructive command leaves
its outcome uncertain.
Check the planned and resolved command, baseline, expected value and any
readback before deciding how to proceed. The runner never repeats the
write automatically.

Record the exact firmware/library commits, retry settings, board, sensor
serial/part, wiring, supply, pull-ups, level shifter, and conditions with the
artifacts. Retain concise evidence that supports the validation matrix; raw
serial is particularly useful for unique NACK, timeout, truncation, corruption,
or timing failures. Keep build binaries and redundant successful transcripts
out of maintained documentation.

| Verdict | Meaning | Exit code |
|---|---|---:|
| PASS | Every selected automated command met parser expectations. | 0 |
| FAIL | Serial failure, timeout or detected status, selftest, stress, health, or dirty-state failure. | 1 |
| OPERATOR_REVIEW_REQUIRED | Operator evidence needed or expected token missing. | 2 |
| INCOMPLETE | Dry run, skipped steps, no results, or remaining incomplete outcomes. | 3 |

Host parser tests cover status precedence, split prompt framing, health/dirty
and stress parsing, scheduled control-NACK policy, and persistent confirmation.
Host serial fakes also exercise the real runner loop to check target baselines,
stale-value rejection, latched maintenance failures, and the actual sent command
list. These tests do not qualify a physical sensor or serial link:

```powershell
python -m unittest discover -s test -p "*hil_runner_parser.py"
```
