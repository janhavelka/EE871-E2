# EE871-E2 functional audit of 2026-12-25

## Corrections and regression coverage

All four findings have software fixes. The [runner tests](../test/test_hil_runner_parser.py)
exercise the serial tools with fake ports. The [CLI tests](../test/test_cli_contract.py)
exercise both examples' setter branches with the real driver and a fake E2
transport. This coverage runs on the host.

| ID | Correction | Regression |
| --- | --- | --- |
| 1 | Synchronization waits for the complete dirty-state section and its own prompt. | `test_cli_sync_requires_a_complete_dirty_frame`, `test_main_keeps_sync_reply_out_of_version` |
| 2 | Missing prompts and conflicting replies fail the soak. Only a framed control-byte NACK can enter the scheduled retry path. | `test_soak_missing_prompt_never_retries`, `test_soak_framed_nack_retry_outcomes`, `test_soak_conflicting_diagnostics_never_pass` |
| 3 | Serial failures and operator interrupts retain the three HIL reports, including prior results, interrupted write evidence and any secondary close failure. | `test_main_reports_open_and_sync_failures`, `test_main_reports_command_and_close_failures`, `test_main_preserves_interrupted_dynamic_write`, `test_main_interrupted_close_keeps_primary_verdict` |
| 4 | All seven ESP-IDF setters reject extra arguments before invoking a persistent write. | `test_numeric_setters_require_exactly_one_value_in_both_clis` |

## Findings review before the fixes · 2026-12-26

**Keep all four findings. Prioritize 2 and 4.** Three concern the host tools
and one concerns the ESP-IDF diagnostic CLI. None identifies a defect in the
core E2 driver.

| ID | Decision | Severity | Demonstrated impact |
| --- | --- | --- | --- |
| 1 | Downgrade | Medium → Low | A stale error can satisfy synchronization and put the `dirty` reply in the `version` record. |
| 2 | Keep | Medium | A soak can report `PASS` after a framing timeout. The timeout remains visible in the evidence. |
| 3 | Keep | Low | The HIL runner can fail before it writes any of the three reports. |
| 4 | Keep | Medium | Seven ESP-IDF setters can write the first value despite an extra argument. The maintenance guard still applies. |

The [original audit][original] examined `0e4b63a9933b`. This review checked
the [previous assessment][prior] at `e741cf2f90cc` against the same implementation.
Only the audit and `AGENTS.md` changed between those commits. The ratings
give greater weight to a false test verdict or an unintended persistent write
than to a misplaced or missing diagnostic record.

## 1. A stale error can complete CLI synchronization

The [attachment contract][sync-contract] requires a dirty-state marker before
the prompt. If the last parsed status indicates an error, the
[completion check][completion] returns immediately, before it checks the
command. That lets the [read loop][prompt] end the [handshake][sync] on
a previous command's error and prompt.

**Replay.** Return a complete NACK and prompt in one read, then the requested
`dirty` response and prompt in the next. Synchronization ended on the first
read with `reason=prompt` and `timed_out=False`. The default HIL plan passed
all ten commands, but the transcript put the dirty-state block under
`version`. The real version line was still required and parsed correctly.
With the initial dirty reply omitted entirely, the stale NACK still allowed
the plan to pass. A bare prompt alone timed out.

**Limit.** [HIL][hil-start] and the [serial discriminator][discriminator]
check only the handshake timeout. The [soak runner][soak-start] independently
validated the initial response and closed the port on the NACK-only capture.
The replay showed no continuing command shift or incorrect measurement.

**Regression criterion.** Extend the [queued-prompt tests][sync-test] with a
stale NACK followed by a separate dirty reply and with no reply. Require the
dirty-state response and its terminal prompt before proceeding. Preserve
ordinary commands' ability to complete on a framed error.

## 2. A missing prompt can produce a false soak PASS

The [soak policy][retry-contract] excludes framing failures. The HIL parser
[returns FAIL on timeout][timeout], but the [retry check][eligibility] accepts
a failed scheduled sample with NACK code 8 and `Control byte NACK` even when
`wait_reason=timeout`. The [retry branch][retry] runs before the timeout
handler. A successful retry changes the first result to
`SCHEDULED_CONTROL_NACK_RECOVERED`, which the [final verdict][verdict]
allows.

**Replay.** Run the full soak plan once per command with a simulated clock,
`--duration-hours 0.01 --stress-count 8` and the default 1500 ms retry.
For the first scheduled `co2fast` or `co2avg` reply, send
`Status: NACK (code=8, detail=0)` and `Message: Control byte NACK` without
the terminal prompt. Return a valid response on the retry and successful
responses elsewhere.

| First reply | Retry | Observed verdict for both commands |
| --- | --- | --- |
| Missing prompt | Success | **Incorrect PASS**, exit 0, 17 passes, one recovery, zero failures |
| Missing prompt | Disabled | FAIL, exit 1, remaining commands in the sample group skipped |
| Missing prompt | Another NACK | FAIL, exit 1 |
| Complete NACK with prompt | Success | Permitted PASS, exit 0 |

**Limit.** The recovery reason incorrectly says the first response was fully
framed. The first attempt still carries `wait_reason=timeout` in
`summary.json` and `wait=timeout` in the transcript. This concerns the host
runner's retry policy. The driver's E2 retries were outside the replay.

**Regression criterion.** Require `wait_reason=prompt` and a complete
control-byte NACK for a retry. Supply that field in the [positive fixture][retry-test].
For each missing-prompt case, expect one send of the affected command,
a retained failure, a closed connection and skips for the rest of that group.

## 3. HIL exceptions can leave the output directory empty

The [HIL guide][reports] promises a transcript plus JSON and Markdown summaries.
The [runner][hil-main] creates the directory before opening the port. It catches
`KeyboardInterrupt` and writes the reports after serial cleanup. Other
exceptions can escape before any report writer runs.

**Replay.** Inject an open error, an exception sending `help` after a successful
`version`, a short command write or a close error after the default plan.
Each case left an empty run directory. An initial synchronization timeout
also raised an exception before report generation.

**Limit.** An uncaught exception still fails the process and can identify
the cause on stderr. An ordinary command timeout returned `FAIL` and an
operator interrupt returned `INCOMPLETE`. Both wrote all three reports.

**Regression criterion.** For open, synchronization, command and close
failures, require a nonzero exit and all three artifacts in a writable
directory. Preserve completed commands and the original failure even if
cleanup also fails.

## 4. Seven ESP-IDF setters ignore trailing arguments

The [CLI parity contract][parity] covers both examples. ESP-IDF
[splits the input into tokens][split]. Its [seven setters][idf-setters]
check `argc < 2` and parse only `argv[1]`. The [Arduino setters][arduino-setters]
pass the entire argument string to a [strict parser][arduino-parser].
The affected commands are `addr`, `interval`, `factor`, `filter`, `mode`,
`offset` and `gain`.

**Replay.** With maintenance allowed, `interval 200 300` caused two
`0x10` write frames in the ESP-IDF host probe. The fake interval read back
as 200 deciseconds. The Arduino probe issued zero writes and retained 150.
All seven ESP-IDF branches wrote with a valid first value and a separate
extra token. All seven Arduino branches rejected the extra token.
Both accepted the valid control `interval 201`.

**Limit.** The [maintenance guard][admission] checks persistent state and
operation evidence. It opens automatically when those checks pass. The
[driver's interval checks][interval] still apply. The ESP-IDF probe issued
zero writes for `interval 200bad`, for `interval 149 500` (out of range)
and for a setter blocked after an address write. Physical persistence remains
unverified.

**Regression criterion.** Require exactly two tokens for each numeric setter.
For both CLIs, check valid values, extra tokens, an invalid first token and
blocked maintenance. Preserve the single-token read forms and driver range
diagnostics.

## Evidence limits

The Python 3.13.12 replays used the [fake serial fixture][fixture] and the
actual runner entry points. A temporary C++17 harness exercised the parsing
helpers, admission checks and setter branches extracted from both examples
with the real driver and [fake E2 transport][fake]. It used stub logging and
a minimal substitute for Arduino `String`. All probes ran on the host.
This review included no firmware builds, physical serial tests, sensor writes
or hardware soak.

[original]: https://github.com/janhavelka/EE871-E2/blob/64db8fc0e2e0d84fc12d9c8ff950f5b481ca1cde/docs/functional-audit-2026-12-25.md
[prior]: https://github.com/janhavelka/EE871-E2/blob/e741cf2f90cc01a9736271f7c663f985a9fe3d17/docs/functional-audit-2026-12-25.md
[sync-contract]: https://github.com/janhavelka/EE871-E2/blob/e741cf2f90cc01a9736271f7c663f985a9fe3d17/docs/EE871_E2_HIL_RUNNER.md#L79-L84
[completion]: https://github.com/janhavelka/EE871-E2/blob/e741cf2f90cc01a9736271f7c663f985a9fe3d17/tools/ee871_hil_runner.py#L758-L780
[prompt]: https://github.com/janhavelka/EE871-E2/blob/e741cf2f90cc01a9736271f7c663f985a9fe3d17/tools/ee871_hil_runner.py#L811-L825
[sync]: https://github.com/janhavelka/EE871-E2/blob/e741cf2f90cc01a9736271f7c663f985a9fe3d17/tools/ee871_hil_runner.py#L841-L862
[hil-start]: https://github.com/janhavelka/EE871-E2/blob/e741cf2f90cc01a9736271f7c663f985a9fe3d17/tools/ee871_hil_runner.py#L1474-L1499
[discriminator]: https://github.com/janhavelka/EE871-E2/blob/e741cf2f90cc01a9736271f7c663f985a9fe3d17/tools/ee871_serial_discriminator.py#L117-L144
[soak-start]: https://github.com/janhavelka/EE871-E2/blob/e741cf2f90cc01a9736271f7c663f985a9fe3d17/tools/ee871_soak_runner.py#L480-L506
[sync-test]: https://github.com/janhavelka/EE871-E2/blob/e741cf2f90cc01a9736271f7c663f985a9fe3d17/test/test_hil_runner_parser.py#L1254-L1321
[retry-contract]: https://github.com/janhavelka/EE871-E2/blob/e741cf2f90cc01a9736271f7c663f985a9fe3d17/docs/EE871_E2_HIL_RUNNER.md#L185-L194
[timeout]: https://github.com/janhavelka/EE871-E2/blob/e741cf2f90cc01a9736271f7c663f985a9fe3d17/tools/ee871_hil_runner.py#L693-L703
[eligibility]: https://github.com/janhavelka/EE871-E2/blob/e741cf2f90cc01a9736271f7c663f985a9fe3d17/tools/ee871_soak_runner.py#L308-L319
[retry]: https://github.com/janhavelka/EE871-E2/blob/e741cf2f90cc01a9736271f7c663f985a9fe3d17/tools/ee871_soak_runner.py#L690-L757
[verdict]: https://github.com/janhavelka/EE871-E2/blob/e741cf2f90cc01a9736271f7c663f985a9fe3d17/tools/ee871_soak_runner.py#L813-L829
[retry-test]: https://github.com/janhavelka/EE871-E2/blob/e741cf2f90cc01a9736271f7c663f985a9fe3d17/test/test_hil_runner_parser.py#L1483-L1512
[reports]: https://github.com/janhavelka/EE871-E2/blob/e741cf2f90cc01a9736271f7c663f985a9fe3d17/docs/EE871_E2_HIL_RUNNER.md#L329-L352
[hil-main]: https://github.com/janhavelka/EE871-E2/blob/e741cf2f90cc01a9736271f7c663f985a9fe3d17/tools/ee871_hil_runner.py#L1453-L1528
[parity]: https://github.com/janhavelka/EE871-E2/blob/e741cf2f90cc01a9736271f7c663f985a9fe3d17/docs/IDF_PORT.md#L29-L31
[split]: https://github.com/janhavelka/EE871-E2/blob/e741cf2f90cc01a9736271f7c663f985a9fe3d17/examples/idf/basic_bringup/main/main.cpp#L280-L335
[idf-setters]: https://github.com/janhavelka/EE871-E2/blob/e741cf2f90cc01a9736271f7c663f985a9fe3d17/examples/idf/basic_bringup/main/main.cpp#L2435-L2578
[arduino-parser]: https://github.com/janhavelka/EE871-E2/blob/e741cf2f90cc01a9736271f7c663f985a9fe3d17/examples/01_basic_bringup_cli/main.cpp#L209-L227
[arduino-setters]: https://github.com/janhavelka/EE871-E2/blob/e741cf2f90cc01a9736271f7c663f985a9fe3d17/examples/01_basic_bringup_cli/main.cpp#L1563-L1688
[admission]: https://github.com/janhavelka/EE871-E2/blob/e741cf2f90cc01a9736271f7c663f985a9fe3d17/examples/idf/basic_bringup/main/main.cpp#L617-L625
[interval]: https://github.com/janhavelka/EE871-E2/blob/e741cf2f90cc01a9736271f7c663f985a9fe3d17/src/EE871.cpp#L938-L987
[fixture]: https://github.com/janhavelka/EE871-E2/blob/e741cf2f90cc01a9736271f7c663f985a9fe3d17/test/test_hil_runner_parser.py#L46-L129
[fake]: https://github.com/janhavelka/EE871-E2/blob/e741cf2f90cc01a9736271f7c663f985a9fe3d17/test/support/FakeE2Transport.h#L559-L582
