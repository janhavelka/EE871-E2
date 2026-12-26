# EE871-E2 functional bug audit

2026-12-25 · [`main` at `0e4b63a9933b`](https://github.com/janhavelka/EE871-E2/commit/0e4b63a9933bb719487ea07d514d566a9e958958)

**4 confirmed functional bugs.**

## Scope and evidence

Core E2 signaling, delay bounds, lifecycle, health accounting, feature discovery, persistent writes and resync, checked samples, native and Arduino example command handlers, serial HIL and soak runner framing, verdicts and artifact handling.

Reviewed source, API contracts, CI, protocol notes and host-parser tests. Ran three focused Python 3.12 probes with a fake serial connection. A queued error response and prompt were accepted as synchronization while the dirty response was still unread, a complete NACK message without a terminal prompt produced FAIL/timeout but qualified for the scheduled retry, and a simulated serial-open exception left all three promised artifact files absent. CLI argument handling was checked statically against both firmware paths. No hardware, SDK builds or complete test suites were run.

[`src/EE871.cpp:53-162`](https://github.com/janhavelka/EE871-E2/blob/0e4b63a9933bb719487ea07d514d566a9e958958/src/EE871.cpp#L53-L162) · [`src/EE871.cpp:327-521`](https://github.com/janhavelka/EE871-E2/blob/0e4b63a9933bb719487ea07d514d566a9e958958/src/EE871.cpp#L327-L521) · [`src/EE871.cpp:523-752`](https://github.com/janhavelka/EE871-E2/blob/0e4b63a9933bb719487ea07d514d566a9e958958/src/EE871.cpp#L523-L752) · [`src/EE871.cpp:839-987`](https://github.com/janhavelka/EE871-E2/blob/0e4b63a9933bb719487ea07d514d566a9e958958/src/EE871.cpp#L839-L987) · [`src/EE871.cpp:1045-1080`](https://github.com/janhavelka/EE871-E2/blob/0e4b63a9933bb719487ea07d514d566a9e958958/src/EE871.cpp#L1045-L1080) · [`src/EE871.cpp:1483-1606`](https://github.com/janhavelka/EE871-E2/blob/0e4b63a9933bb719487ea07d514d566a9e958958/src/EE871.cpp#L1483-L1606) · [`src/EE871.cpp:1613-1872`](https://github.com/janhavelka/EE871-E2/blob/0e4b63a9933bb719487ea07d514d566a9e958958/src/EE871.cpp#L1613-L1872) · [`examples/idf/basic_bringup/main/main.cpp:280-335`](https://github.com/janhavelka/EE871-E2/blob/0e4b63a9933bb719487ea07d514d566a9e958958/examples/idf/basic_bringup/main/main.cpp#L280-L335) · [`tools/ee871_hil_runner.py:693-862`](https://github.com/janhavelka/EE871-E2/blob/0e4b63a9933bb719487ea07d514d566a9e958958/tools/ee871_hil_runner.py#L693-L862) · [`tools/ee871_hil_runner.py:1453-1528`](https://github.com/janhavelka/EE871-E2/blob/0e4b63a9933bb719487ea07d514d566a9e958958/tools/ee871_hil_runner.py#L1453-L1528) · [`tools/ee871_soak_runner.py:308-319`](https://github.com/janhavelka/EE871-E2/blob/0e4b63a9933bb719487ea07d514d566a9e958958/tools/ee871_soak_runner.py#L308-L319) · [`tools/ee871_soak_runner.py:690-757`](https://github.com/janhavelka/EE871-E2/blob/0e4b63a9933bb719487ea07d514d566a9e958958/tools/ee871_soak_runner.py#L690-L757)

## 1. Serial synchronization accepts a previous command error instead of its own response

**Medium severity.** A fake serial replay accepted the old NACK and left the actual synchronization reply queued. This can misalign later command results in the test runner.

[`tools/ee871_hil_runner.py:758-778`](https://github.com/janhavelka/EE871-E2/blob/0e4b63a9933bb719487ea07d514d566a9e958958/tools/ee871_hil_runner.py#L758-L778) · [`tools/ee871_hil_runner.py:811-825`](https://github.com/janhavelka/EE871-E2/blob/0e4b63a9933bb719487ea07d514d566a9e958958/tools/ee871_hil_runner.py#L811-L825) · [`tools/ee871_hil_runner.py:841-862`](https://github.com/janhavelka/EE871-E2/blob/0e4b63a9933bb719487ea07d514d566a9e958958/tools/ee871_hil_runner.py#L841-L862) · [`docs/EE871_E2_HIL_RUNNER.md:79-84`](https://github.com/janhavelka/EE871-E2/blob/0e4b63a9933bb719487ea07d514d566a9e958958/docs/EE871_E2_HIL_RUNNER.md#L79-L84)

**Reproduction** Attach with a complete previous-command NACK response and prompt queued, followed in a later serial read by the new dirty response. A fake serial probe returned the NACK response with reason prompt and timed_out=False while one dirty-response chunk remained unread.

**Observed behavior** Synchronization is supposed to wait for the dirty marker and its terminal prompt. The generic non-OK status shortcut sets completion_seen for any command, including dirty. The next command starts with stale data queued and response attribution can shift.

**Recommended fix** Require the complete dirty-state response and its following prompt for synchronization, ignoring earlier command errors and prompts.

**Regression test** Use a fake serial with a previous NACK and prompt in one chunk and a valid dirty response in the next. Assert synchronization consumes the dirty response before returning.

## 2. Soak retries a framing timeout as a scheduled sensor NACK

**Medium severity.** The runner classified an incomplete response as retryable in a fake serial replay. If the retry succeeds, the report can hide a framing failure. The probe did not exercise a complete physical soak.

[`tools/ee871_hil_runner.py:702-703`](https://github.com/janhavelka/EE871-E2/blob/0e4b63a9933bb719487ea07d514d566a9e958958/tools/ee871_hil_runner.py#L702-L703) · [`tools/ee871_hil_runner.py:1143-1155`](https://github.com/janhavelka/EE871-E2/blob/0e4b63a9933bb719487ea07d514d566a9e958958/tools/ee871_hil_runner.py#L1143-L1155) · [`tools/ee871_soak_runner.py:308-319`](https://github.com/janhavelka/EE871-E2/blob/0e4b63a9933bb719487ea07d514d566a9e958958/tools/ee871_soak_runner.py#L308-L319) · [`tools/ee871_soak_runner.py:690-748`](https://github.com/janhavelka/EE871-E2/blob/0e4b63a9933bb719487ea07d514d566a9e958958/tools/ee871_soak_runner.py#L690-L748) · [`docs/EE871_E2_HIL_RUNNER.md:191-194`](https://github.com/janhavelka/EE871-E2/blob/0e4b63a9933bb719487ea07d514d566a9e958958/docs/EE871_E2_HIL_RUNNER.md#L191-L194)

**Reproduction** During scheduled co2fast or co2avg, receive Status: NACK (code=8, detail=0) and Message: Control byte NACK but no terminal CLI prompt. The real run_serial_command returned FAIL with wait_reason=timeout and is_scheduled_control_nack returned True.

**Observed behavior** The soak sends another command on an unsynchronized serial stream. A successful response then reclassifies the initial timeout as a recovered NACK, potentially yielding a passing soak despite a framing failure. The documented recovery applies only to fully framed responses.

**Recommended fix** Require wait_reason=prompt and a complete NACK record before allowing the retry. Preserve framing timeout as a hard failure and use the existing disconnect and skip path.

**Regression test** Run the scheduled sample path with a NACK status and message lacking the prompt. Verify only one sample command was sent, the original timeout remains a failure, and subsequent commands in the group are skipped.

## 3. HIL runner loses its diagnostic artifacts on serial exceptions

**Low severity.** An injected open failure left the output directory empty. This loses the diagnostic record of a failed run. It does not produce a passing verdict.

[`tools/ee871_hil_runner.py:1460-1465`](https://github.com/janhavelka/EE871-E2/blob/0e4b63a9933bb719487ea07d514d566a9e958958/tools/ee871_hil_runner.py#L1460-L1465) · [`tools/ee871_hil_runner.py:1474-1517`](https://github.com/janhavelka/EE871-E2/blob/0e4b63a9933bb719487ea07d514d566a9e958958/tools/ee871_hil_runner.py#L1474-L1517) · [`tools/ee871_hil_runner.py:1518-1528`](https://github.com/janhavelka/EE871-E2/blob/0e4b63a9933bb719487ea07d514d566a9e958958/tools/ee871_hil_runner.py#L1518-L1528) · [`docs/EE871_E2_HIL_RUNNER.md:329-352`](https://github.com/janhavelka/EE871-E2/blob/0e4b63a9933bb719487ea07d514d566a9e958958/docs/EE871_E2_HIL_RUNNER.md#L329-L352)

**Reproduction** Open the runner against a disconnected serial device, or disconnect while commands are running. Patching open_serial to raise OSError produced an uncaught error and a timestamped output directory with no JSON, text or Markdown artifact.

**Observed behavior** The runner skips artifact generation for ordinary serial exceptions because it handles only KeyboardInterrupt. The three reports are never written on this path. An exception after command execution can also leave completed results out of the reports. The exception itself can still appear on stderr.

**Recommended fix** Capture connection, command and close exceptions as failed runner records, retain prior results and emit the three reports before returning a failed exit code.

**Regression test** Run the real main loop with fake serial open failure and then an exception after a successful command. Verify a failed verdict, nonzero exit, all three artifacts, the exception detail and any completed command evidence.

## 4. ESP-IDF numeric setters ignore trailing arguments

**Medium severity.** A malformed numeric setter can reach a persistent-write call after maintenance admission. The driver still enforces its own checks. No change to a physical device was demonstrated.

[`examples/idf/basic_bringup/main/main.cpp:286-295`](https://github.com/janhavelka/EE871-E2/blob/0e4b63a9933bb719487ea07d514d566a9e958958/examples/idf/basic_bringup/main/main.cpp#L286-L295) · [`examples/idf/basic_bringup/main/main.cpp:2435-2450`](https://github.com/janhavelka/EE871-E2/blob/0e4b63a9933bb719487ea07d514d566a9e958958/examples/idf/basic_bringup/main/main.cpp#L2435-L2450) · [`examples/idf/basic_bringup/main/main.cpp:2460-2473`](https://github.com/janhavelka/EE871-E2/blob/0e4b63a9933bb719487ea07d514d566a9e958958/examples/idf/basic_bringup/main/main.cpp#L2460-L2473) · [`examples/01_basic_bringup_cli/main.cpp:214-226`](https://github.com/janhavelka/EE871-E2/blob/0e4b63a9933bb719487ea07d514d566a9e958958/examples/01_basic_bringup_cli/main.cpp#L214-L226) · [`examples/01_basic_bringup_cli/main.cpp:1582-1593`](https://github.com/janhavelka/EE871-E2/blob/0e4b63a9933bb719487ea07d514d566a9e958958/examples/01_basic_bringup_cli/main.cpp#L1582-L1593) · [`docs/IDF_PORT.md:29-31`](https://github.com/janhavelka/EE871-E2/blob/0e4b63a9933bb719487ea07d514d566a9e958958/docs/IDF_PORT.md#L29-L31)

**Reproduction** With maintenance admission open, enter interval 200 300 on the IDF CLI. Tokenization produces three arguments. The handler requires at least two and parses only the first value. The Arduino CLI parses the entire argument string and rejects the same input.

**Observed behavior** With maintenance admission open, the IDF handler passes `200` to `writeMeasurementInterval()` and ignores `300`. The address, factor, filter, mode, offset and gain handlers use the same minimum argument-count test. Whether a persistent change occurs depends on driver checks and the device response.

**Recommended fix** Require exactly two tokens for each typed numeric setter and reject invalid trailing arguments before calling the driver.

**Regression test** Exercise both example command parsers with valid interval 200 and malformed interval 200 300. Assert the valid call reaches the driver and the malformed command causes zero persistent writes.
