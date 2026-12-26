# Fix all four EE871-E2 functional audit findings

Implement, test, review, commit and push all four corrections in one session on
the existing branch. Use the IDs in the [reviewed audit](../functional-audit-2026-12-25.md).
Findings 2 and 4 carry the highest risk. The reference revision is
`d9f10f5d40d8dc33312730c38a35b27e74551da5`. Recheck the current source
before editing. If a fix has landed since the review, demonstrate it with
a regression test and fill only the remaining gaps.

## Start and delegate

1. Read [AGENTS.md](../../AGENTS.md) in full, any applicable nested instructions,
   [CONTRIBUTING.md](../../CONTRIBUTING.md), the [CI workflow](../../.github/workflows/ci.yml),
   [HIL guide](../EE871_E2_HIL_RUNNER.md) and [IDF guide](../IDF_PORT.md).
   Inspect `git status --short --branch`, fetch the upstream remote, inspect
   `git branch -vv` and compare HEAD with its upstream. Fast-forward only
   when safe. Record the starting SHA and unrelated changes.
2. **As lead, spawn three subagents.** Give each this prompt, the repository
   rules and its assignment below. Subagents must not delegate further.
   All work in this checkout. Only the lead may stage,
   commit, push or otherwise change Git state. No new branches or worktrees.
   Preserve unrelated edits, including staged hunks. Never stash, discard,
   overwrite, commit others' work or force-push.
3. Start with failing regressions against the unfixed behavior. Record the
   failing assertion for each ID. Run each test again after the fix. Keep
   tests in the existing unittest discovery path. Use real parsers, command
   loops and report writers with fakes at the I/O boundaries.
4. The lead reviews each diff, integrates the changes, owns documentation and
   runs final verification. Rotate reviewers before committing. Resolve
   substantive objections against the code and tests.

| Owner | Implementation assignment | Independent review |
| --- | --- | --- |
| Agent A | Commit 1, findings 1 and 2. Own both Python runners and `test/test_hil_runner_parser.py`. | Review commit 3. |
| Agent B | Commit 2, finding 3. Start with read-only analysis and temporary probes. Take over the HIL runner and its tests only after A hands them back and commit 1 is pushed. | Review commit 1 before handoff. |
| Agent C | Commit 3, finding 4. Own the native IDF CLI and `test/test_cli_contract.py`. This work can proceed in parallel. | Review commit 2. |

Keep a single writer per file. If concurrency is limited, stagger assignments.
Ask each reviewer to try to break the fix and return specific evidence or an
explicit clean review. The lead must also audit the integrated result personally.

Use fake serial ports, temporary directories and the native E2 fake only.
Do not connect to hardware, upload firmware, run a live soak or send real
persistent writes. Keep the public API, core driver, E2 timing, device retry
policy, package versions, generated headers, dependencies and CI unchanged.
Keep production changes small and local. No new command, protocol, automatic
recovery or framework abstraction is needed.

## Commit 1 · Fix serial synchronization and scheduled soak retry eligibility

### Finding 1 · A previous error must not complete the handshake

Trace `synchronize_cli`, `read_until_ready` and `response_has_completion` in
[the HIL runner](../../tools/ee871_hil_runner.py). Check all consumers,
including [the discriminator](../../tools/ee871_serial_discriminator.py) and
`check_initial_sync` in [the soak runner](../../tools/ee871_soak_runner.py).

- Preserve the single `b"\ndirty\n"` write, short-write detection, existing
  deadline and newline-terminated prompt. A previous non-OK status must
  never satisfy synchronization. Do not flush away startup or crash evidence,
  reset the deadline on input, add sleeps or issue extra commands.
- During synchronization require `=== Persistent Config Dirty State ===`,
  `persistentConfigDirty`, `persistentConfigDirtyError`, its message and
  `resyncNeeded` before that response's terminal prompt. Reuse
  `diagnostic_section` and `capture_integrity_errors` where possible.
  Do not combine fields from different replies or accept a `drv` section.
  Keep raw initial output.
  A structurally complete dirty state can establish framing. The soak
  runner still rejects dirty state, incomplete diagnostics and crash markers.
  Preserve normal command completion on framed errors such as an `interval`
  NACK. An identical queued `dirty` reply cannot be proven fresh by this protocol.
- In [the parser tests](../../test/test_hil_runner_parser.py), extend
  `test_cli_sync_terminates_partial_input_and_requires_dirty_reply`. Replace
  its abbreviated success payload with `MaintenanceSerial().response("dirty").encode()`
  while retaining the existing startup, partial-input and write assertions.
  Supply a stale NACK and prompt, then the dirty response in a separate read.
  Also cover coalesced reads, split prompt/newline, bare prompt, prior `drv`,
  truncated dirty reply and no dirty reply. Missing evidence must time out.
- Exercise the real HIL start and subsequent `version` command. Assert the
  initial capture contains the dirty reply, the version row contains only its
  own response. Test missing synchronization at the handshake boundary.
  In commit 2 verify it stops all planned sends and produces timeout reports.

### Finding 2 · Keep framing timeouts out of scheduled NACK recovery

Trace `run_serial_command` and `classify_response` into
`is_scheduled_control_nack`, `main`'s `run_specs`, `compact_row` and the
final soak verdict. Reproduce the erroneous `PASS` with an absent prompt
and a successful response available for an erroneous retry.

- Require a failed `soak-sample` command, `co2fast` or `co2avg`,
  `wait_reason == "prompt"`, a complete parsed `NACK` with code 8 and
  an unambiguous `Message: Control byte NACK` in that same response.
  Missing wait reason must fail eligibility. Allow CLI indentation, ANSI
  colors, LF/CRLF and ordinary trace output. Reject partial, embedded,
  conflicting or duplicate diagnostics and the latched OFFLINE message.
  Set `wait_reason` to `prompt` in
  `test_soak_recognizes_only_scheduled_sample_control_nack`.
- Keep the existing timeout path. Record the original `FAIL` and `timeout`,
  close the connection and skip the remaining commands in that group.
  Never retry on that stream or relabel the timeout as recovered. Preserve
  later groups' normal reconnect policy and the overall hard failure.
- Use real `soak.main()` with a `MaintenanceSerial` subclass and a shared
  fake monotonic clock for both modules. Advance it on sleeps and empty
  reads. Use `--duration-hours 0.01 --stress-count 8` and the normal 1500 ms
  retry delay. Add valid `id`, `status` and `stress_mix 8` replies to the
  soak fake so preflight and final checks can pass. Test each sample command
  separately. Inspect actual sends, close calls, transcript, JSON attempts,
  recovery count, final verdict and exit code.

| Scheduled sample input | Required observation |
| --- | --- |
| `Status: NACK (code=8, detail=0)` and `Message: Control byte NACK` without prompt | One send, zero recoveries, original timeout retained, four skips after `co2fast` or three after `co2avg` in that cycle, `FAIL` and exit 1. |
| Same valid lines with prompt, then success | Exactly one delayed retry, both attempts linked and retained, one `SCHEDULED_CONTROL_NACK_RECOVERED`, `PASS` and exit 0 when all other checks pass. |
| Valid framed NACK with `--scheduled-nack-retry-ms 0` | One send and hard failure. |
| Valid framed NACK followed by another NACK, timeout or serial exception | Two attempts at most, zero recoveries, final `FAIL`. Disconnect and skip the remainder on timeout or exception. |
| Other groups, other commands, wrong code or missing diagnostic | No scheduled retry. |

## Commit 2 · Preserve HIL evidence on serial exceptions

### Finding 3 · Finalize reports on failure

In `tools/ee871_hil_runner.py` inspect `main`, `result_row`, `MaintenanceAdmission`,
`verdict`, the three report writers and the serial cleanup path.

- Once the run directory exists, turn serial open, synchronization, command
  I/O and close failures into explicit failed records. Include phase, active
  command where applicable, exception type and useful detail. Preserve
  synchronization timeout text and distinguish timeout from an I/O exception.
  Stop further sends. Attempt close once for an acquired port. A secondary
  close error must preserve the primary failure and both causes.
- Use the existing finalization path once. Retain prior rows, parsed state,
  counts and captured output. In a writable directory require
  `serial_transcript.txt`, `summary.json` and `summary.md`, final `FAIL`
  and exit 1 even if every command passed before close failed. Preserve
  compact JSON and the full transcript. Keep failures writing artifacts
  visible. Do not catch `BaseException` or conceal programming errors.
- Preserve exact opt-ins and runtime confirmation, fresh maintenance
  admission, the first failure latch and baseline versus expected values.
  For an interrupted destructive command retain the planned and resolved
  command, group and destructive flag. An attempted send has an uncertain
  outcome. Never claim it was unsent, applied or restored without evidence.
  Do not replay a write.
- Exercise real `main()` with injected open failure, sync timeout and short
  sync write, failed or short command write and read exception after a valid
  `version`, close-only failure, and command plus close failures. Assert the
  files' contents, command order, no later sends and close count. Include
  an admitted fake `interval <current>` resolving to `interval 150` that
  fails during I/O. Inspect the maintenance record and transcript.
- Keep an ordinary command timeout as its original failed row. Preserve
  low-level short-write exceptions, CLI usage and wrong-confirmation rejection
  before opening, dry-run behavior and operator abort. Dry runs and the
  existing `test_main_operator_abort_never_passes_or_sends_later_write`
  scenario remain `INCOMPLETE` with exit 3. Preserve verdict precedence.

## Commit 3 · Reject extra arguments in the seven ESP-IDF setters

### Finding 4 · Enforce one value per typed numeric setter

Inspect `splitTokens`, `parseIntToken`, `processCommand` and
`allowMaintenanceWrite` in [the IDF example](../../examples/idf/basic_bringup/main/main.cpp).
Compare `parseLongToken` and the corresponding [Arduino branches](../../examples/01_basic_bringup_cli/main.cpp).
Replace the `tok.argc < 2` rejection check with `tok.argc != 2` before
parsing `argv[1]`, maintenance admission or mutation. Limit the production
change in this commit to these seven branches.
Keep bare reads, trailing whitespace, existing numeric formats, type bounds,
driver range checks and maintenance guards intact. Preserve native IDF APIs.
Leave free-text, raw, stress and other unrelated commands alone.

| Valid input on a fresh fake | Reject before calling the setter | Valid direct write frames at address 0 |
| --- | --- | ---: |
| `addr 3` | `addr 3 extra` | 1 |
| `interval 200` | `interval 200 300` | 2 |
| `factor -3` | `factor -3 extra` | 1 |
| `filter 5` | `filter 5 extra` | 1 |
| `mode 2` | `mode 2 extra` | 1 |
| `offset -12` | `offset -12 extra` | 2 |
| `gain 32000` | `gain 32000 extra` | 2 |

Extend [the CLI tests](../../test/test_cli_contract.py) using their temporary
`g++ -std=c++17` harness pattern. Execute the actual parser helpers, guards
and dispatch branches from both examples against [the real driver](../../src/EE871.cpp)
and [FakeE2Transport](../../test/support/FakeE2Transport.h). Use test-only
logging and minimal Arduino string stand-ins as needed. Keep compiler and
execution timeouts. Avoid copied parser logic or source matching as the
only proof.

Initialize a fresh device per case with `device.begin(fake.makeConfig())`.
Assert the change in `fake.controlCount(0x10)` and inspect
`device.getLastPersistentOperation()` to catch a setter called without bus I/O.
Malformed input must warn, leave operation evidence unchanged and send zero
direct writes. Verify fake interval memory stays at 150 for `interval 200 300`
and reads back 200 for `interval 200`. Cover invalid `interval 200bad`,
extra whitespace-separated tokens, bare reads and valid signed inputs.
`interval 149` must still reach the driver and report `OUT_OF_RANGE` with
no direct write. In one deliberate two-command case, follow a successful
`addr 3` with `interval 299`. Expect `BUSY` and no additional write.

## Lead self-audit and completion

For each commit, review the entire relevant diff and run focused tests before
staging. Include the relevant `CHANGELOG.md` entry under Unreleased / Fixed
and update the affected guides where behavior needs clarification. Keep the
original audit evidence traceable. Record each disposition with its regression
test name. Do not claim physical validation or change historical bench results.
Use focused conventional commits without AI attribution. Stage only owned
paths or hunks, inspect the staged diff, run `git diff --cached --check`,
then commit and push each completed chunk on the existing branch.

Before the final push, personally compare the integrated changes with the
starting SHA and each audit criterion. Check the fake's send history and
stored artifacts, rule out unintended retries or writes, verify all positive
controls still succeed and check that no tests were weakened or skipped.
Fix any issues, repeat affected checks and complete the following from the
repository root. Run the relevant focused commands earlier for each chunk.

```powershell
python -m unittest discover -s test -p "test_hil_runner_parser.py"
python -m unittest discover -s test -p "test_cli_contract.py"
python -m unittest discover -s test -p "test_*.py"
python tools/check_core_timing_guard.py
python tools/check_cli_contract.py
python tools/check_idf_example_contract.py
python scripts/generate_version.py check
python -c "import json; json.load(open('library.json'))"
.\scripts\pio.cmd test -e native
.\scripts\pio.cmd run -e ex_bringup_s3
.\scripts\pio.cmd run -e ex_bringup_s2
.\scripts\pio.cmd run -e compat_tunnelmonitor_s3
doxygen Doxyfile
git diff --check
```

On Windows use only the repository PlatformIO wrapper. If it cannot find
the managed installation, stop and report that blocker per `AGENTS.md`.
Never install another Core. Check local documentation links and generated
file status. Do not commit generated output, temporary probes or serial logs.

Verify terminal CI results for the **exact final pushed SHA**. Use the
existing push or PR workflow. It has no manual dispatch trigger. Check the
native tests, metadata checks, Arduino S2/S3 builds and ESP-IDF v6.0.1
S2/S3 builds. Fix confirmed failures and verify the replacement SHA.
With GitHub CLI, use `gh run list --workflow ci.yml --commit <full-sha>`
then `gh run view <run-id> --json headSha,status,conclusion,url,jobs`
to check the exact revision and every job after completion.
Do not weaken checks, alter triggers or tag a release. Fetch and confirm
the branch and upstream agree. Report any actual blocker or outstanding
check explicitly.

Return a four-row table with the reproduced failure, fix, regression test
names and result for each ID. Include the independent reviews, your own
audit findings and resolutions, commit SHAs, local results, final CI URL
and conclusion, upstream status and any untested scenarios. Distinguish
host simulation, firmware compilation and physical validation.
