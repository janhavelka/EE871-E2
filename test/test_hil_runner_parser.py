from __future__ import annotations

import importlib.util
import contextlib
import io
import json
import pathlib
import sys
import tempfile
import time
import types
import unittest
from unittest import mock


ROOT = pathlib.Path(__file__).resolve().parents[1]
MODULE_PATH = ROOT / "tools" / "ee871_hil_runner.py"
SPEC = importlib.util.spec_from_file_location("ee871_hil_runner", MODULE_PATH)
assert SPEC is not None
runner = importlib.util.module_from_spec(SPEC)
assert SPEC.loader is not None
sys.modules[SPEC.name] = runner
SPEC.loader.exec_module(runner)
SOAK_MODULE_PATH = ROOT / "tools" / "ee871_soak_runner.py"
SOAK_SPEC = importlib.util.spec_from_file_location(
    "ee871_soak_runner",
    SOAK_MODULE_PATH,
)
assert SOAK_SPEC is not None
soak = importlib.util.module_from_spec(SOAK_SPEC)
assert SOAK_SPEC.loader is not None
sys.modules[SOAK_SPEC.name] = soak
SOAK_SPEC.loader.exec_module(soak)
SERIAL_MODULE_PATH = ROOT / "tools" / "ee871_serial_discriminator.py"
SERIAL_SPEC = importlib.util.spec_from_file_location(
    "ee871_serial_discriminator",
    SERIAL_MODULE_PATH,
)
assert SERIAL_SPEC is not None
serial_discriminator = importlib.util.module_from_spec(SERIAL_SPEC)
assert SERIAL_SPEC.loader is not None
sys.modules[SERIAL_SPEC.name] = serial_discriminator
SERIAL_SPEC.loader.exec_module(serial_discriminator)


class MaintenanceSerial:
    """Host-only CLI fixture exercising the real framing and command sender."""

    OK = "Status: OK (code=0, detail=0)\n"
    NACK = "Status: NACK (code=8, detail=0)\nMessage: Control byte NACK\n> \n"
    CLEAN = ("persistentConfigDirty: no\n"
             "persistentConfigDirtyError: OK (code=0, detail=0)\n"
             "persistentConfigDirtyError message: <none>\nresyncNeeded: no\n")

    def __init__(self, responses=None):
        self.responses = {command: list(rows) for command, rows in (responses or {}).items()}
        self.sent = []
        self.pending = b""
        self.closed = False
        self.values = {"interval": 150, "offset": 0, "gain": 32768}

    @property
    def in_waiting(self):
        return len(self.pending)

    def read(self, size):
        data, self.pending = self.pending[:size], self.pending[size:]
        return data

    def write(self, payload):
        command = payload.decode().strip()
        self.sent.append(command)
        overrides = self.responses.get(command, [])
        if overrides:
            response = overrides.pop(0)
            if isinstance(response, BaseException):
                raise response
            if response is None:
                return len(payload) - 1
        else:
            response = self.response(command)
        self.pending += response.encode()
        return len(payload)

    def close(self):
        self.closed = True

    def response(self, command):
        if command == "dirty":
            body = "=== Persistent Config Dirty State ===\n" + self.CLEAN
        elif command == "operation":
            body = "=== Persistent Operation ===\nMaintenance admission: open\n"
        elif command == "drv":
            body = ("=== Driver Health ===\nState: READY\nOnline: yes\n"
                    "Consecutive failures: 0\nTotal success: 42\nTotal failures: 0\n"
                    "Success rate: 100.0%\nLast OK: 5 ms ago (at 1000 ms)\n"
                    "Last error: never\n" + self.CLEAN)
        elif command == "version":
            body = "EE871 library version: 1.0.1\n"
        elif command == "help":
            body = "EE871-E2 CLI Help\nselftest\n"
        elif command in ("read", "co2avg"):
            body = self.OK + "CO2 avg: 500 ppm\n"
        elif command == "co2fast":
            body = self.OK + "CO2 fast: 500 ppm\n"
        elif command == "selftest":
            body = "Selftest result: pass=12 fail=0 skip=0\n"
        elif command.startswith("stress "):
            count = int(command.split()[1])
            body = (f"=== Stress Summary ===\nTotal: {count}\nSuccess: {count}\nErrors: 0\n"
                    f"Success rate: 100.00%\nDuration: 1000 ms\nRate: {count}.00 ops/s\n"
                    f"Health delta: success +{count}, failures +0\n")
        elif command == "resync":
            body = "=== Persistent Config Resync ===\nBefore:\n" + self.CLEAN + self.OK + "After:\n" + self.CLEAN
        elif command == "interval":
            value = self.values[command]
            body = self.OK + f"Interval: {value} deciseconds ({value / 10:.1f} s)\n"
        elif command == "offset":
            body = self.OK + f"CO2 offset: {self.values[command]} ppm\n"
        elif command == "gain":
            value = self.values[command]
            body = self.OK + f"CO2 gain: {value} (factor={value / 32768:.4f})\n"
        elif command.split()[0] in self.values:
            target, value = command.split()
            self.values[target] = int(value)
            body = self.OK
        else:
            body = self.OK
        return body + "> \n"


class DisconnectingSerial(MaintenanceSerial):
    """Disconnect on the next read after a partial response."""

    def __init__(self, responses, error=None):
        super().__init__(responses)
        self.error = error or ConnectionError("read disconnected")

    def read(self, size):
        if not self.pending:
            raise self.error
        return super().read(size)


class SoakClock:
    def __init__(self):
        self.now = 0.0
        self.sleeps = []

    def monotonic(self):
        return self.now

    def sleep(self, seconds):
        self.sleeps.append(seconds)
        self.now += seconds


class SoakSerial(MaintenanceSerial):
    def __init__(self, clock, responses=None):
        super().__init__(responses)
        self.clock = clock
        self.close_calls = 0

    def read(self, size):
        if not self.pending:
            self.clock.sleep(0.05)
        return super().read(size)

    def close(self):
        self.close_calls += 1
        super().close()

    def response(self, command):
        if command == "id":
            return self.OK + "Group=0x0367, Subgroup=0x09, Available=0x08\n> \n"
        if command == "status":
            return self.OK + "Status: 0x00\nhasCo2Error(): NO\n> \n"
        if command == "stress_mix 8":
            names = ("readStatus", "readCo2Fast", "readCo2Avg", "readGroup",
                     "readSubgroup", "readAvail", "readFw", "readFeatures")
            return ("=== stress_mix summary ===\nTotal: ok=8 fail=0 (100.00%)\n"
                    "Duration: 800 ms\nRate: 10.00 ops/s\n"
                    + "".join(f"{name} ok=1 fail=0\n" for name in names)
                    + "Health delta: success +8, failures +0\n> \n")
        return super().response(command)


class HilRunnerParserTest(unittest.TestCase):
    def run_hil_failure(self, ser, *, opening=None, closing=None, maintenance=False, aborted=False, idle=0):
        with tempfile.TemporaryDirectory() as folder, contextlib.ExitStack() as stack:
            stack.enter_context(contextlib.redirect_stdout(io.StringIO()))
            stack.enter_context(mock.patch.object(runner, "git_value", return_value="fixture"))
            stack.enter_context(mock.patch.object(runner, "open_serial", return_value=ser, side_effect=opening))
            close = stack.enter_context(mock.patch.object(ser, "close", wraps=ser.close, side_effect=closing))
            args = ["--port", "HOST_FAKE", "--output-dir", folder, "--idle", str(idle),
                    "--timeout", "0.01", "--command-timeout", "0.01"]
            if maintenance:
                args.extend(["--include-persistent-writes", "--confirm-persistent-writes"])
                stack.enter_context(mock.patch("builtins.input", return_value=runner.PERSISTENT_RUNTIME_CONFIRM_TEXT))
            try:
                self.assertEqual(3 if aborted else 1, runner.main(args))
            except KeyboardInterrupt:
                self.fail("operator interrupt escaped HIL finalization")
            self.assertEqual(0 if opening else 1, close.call_count)
            directory, = pathlib.Path(folder).iterdir()
            summary = json.loads((directory / "summary.json").read_text(encoding="utf-8"))
            transcript = (directory / "serial_transcript.txt").read_text(encoding="utf-8")
            markdown = (directory / "summary.md").read_text(encoding="utf-8")
        verdict = "INCOMPLETE" if aborted else "FAIL"
        self.assertEqual(verdict, summary["final_verdict"])
        self.assertIn(f"Final verdict: `{verdict}`", markdown)
        expected = "SKIP" if aborted else "FAIL"
        failures = [row for row in summary["commands"] if row["result"] == expected]
        self.assertTrue(failures)
        self.assertEqual(len(failures), summary["counts"][expected])
        for row in failures:
            self.assertIn(row["reason"], transcript)
            self.assertIn(row["reason"], markdown)
        return summary, transcript

    def test_main_reports_open_and_sync_failures(self):
        for error in (OSError("port unavailable"), ValueError("invalid baud")):
            with self.subTest(error=error):
                ser = MaintenanceSerial()
                summary, _ = self.run_hil_failure(ser, opening=error)
                self.assertEqual([], ser.sent)
                row, = summary["commands"]
                self.assertIn("open", row["command"])
                self.assertIn(f"{type(error).__name__}: {error}", row["reason"])
        with mock.patch.dict(sys.modules, {"serial": None}), contextlib.redirect_stderr(io.StringIO()) as stderr:
            summary, _ = self.run_hil_failure(MaintenanceSerial(), opening=runner.open_serial)
            self.assertIn("pyserial is required", summary["commands"][0]["reason"])
            self.assertIn("python -m pip install pyserial", stderr.getvalue())
        for ser, wait, reason in (
            (MaintenanceSerial({"dirty": [None]}), "exception", "OSError: short serial write"),
            (MaintenanceSerial({"dirty": [MaintenanceSerial.NACK]}), "timeout", "synchronization timed out"),
            (DisconnectingSerial({"dirty": ["boot text\n"]}), "exception", "ConnectionError: read disconnected"),
        ):
            with self.subTest(reason=reason):
                summary, transcript = self.run_hil_failure(ser)
                self.assertEqual(["dirty"], ser.sent)
                row, = summary["commands"]
                self.assertIn("sync", row["command"])
                self.assertEqual(wait, row["wait_reason"])
                self.assertIn(reason, row["reason"])
                if wait == "timeout":
                    self.assertIn(ser.NACK, transcript)
                if isinstance(ser, DisconnectingSerial):
                    self.assertTrue(summary["initial_serial_output_present"])
                    self.assertIn("=== initial serial output ===\nboot text\n", transcript)
                    self.assertEqual(1, transcript.count("boot text"))

    def test_main_reports_command_and_close_failures(self):
        for ser, reason, close_error in (
            (MaintenanceSerial({"help": [None]}), "OSError: short serial command write", None),
            (MaintenanceSerial({"help": [OSError("broken")]}), "OSError: broken", None),
            (DisconnectingSerial({"help": ["partial help\n"]}), "ConnectionError: read disconnected", None),
            (DisconnectingSerial({"help": ["partial help\n"]}), "ConnectionError: read disconnected", OSError("close failed")),
            (MaintenanceSerial(), None, OSError("close failed")),
        ):
            with self.subTest(reason=reason, close=close_error):
                summary, transcript = self.run_hil_failure(ser, closing=close_error)
                self.assertEqual("1.0.1", summary["parsed_state"]["library_version"])
                self.assertEqual(1 if reason else len(runner.safe_specs()), summary["counts"]["PASS"])
                self.assertIn(ser.response("version"), transcript)
                failures = [row for row in summary["commands"] if row["result"] == "FAIL"]
                self.assertEqual(int(bool(reason)) + int(bool(close_error)), len(failures))
                if reason:
                    self.assertEqual(["dirty", "version", "help"], ser.sent)
                    self.assertEqual("help", failures[0]["command"])
                    self.assertEqual("exception", failures[0]["wait_reason"])
                    self.assertIn(reason, failures[0]["reason"])
                    if isinstance(ser, DisconnectingSerial):
                        self.assertIn("partial help", transcript)
                        self.assertIn("partial help", failures[0]["failure_excerpt"])
                if close_error:
                    self.assertIn("close", failures[-1]["command"])
                    self.assertIn("OSError: close failed", failures[-1]["reason"])

    def test_main_preserves_interrupted_dynamic_write(self):
        partial = {"interval 150": ["partial write reply\n"]}
        for ser, wait in (
            (DisconnectingSerial(partial), "exception"),
            (MaintenanceSerial({"interval 150": [KeyboardInterrupt("key")]}), "aborted"),
            (DisconnectingSerial(partial, KeyboardInterrupt("key")), "aborted"),
            (MaintenanceSerial(partial), "timeout"),
        ):
            with self.subTest(wait=wait, port=type(ser).__name__):
                summary, transcript = self.run_hil_failure(ser, maintenance=True, aborted=wait == "aborted")
                self.assertEqual(1, ser.sent.count("interval 150"))
                self.assertEqual(["operation", "interval 150"], ser.sent[-2:])
                row = summary["commands"][-1]
                self.assertEqual(("interval <current>", "interval 150", "maintenance", True),
                                 (row["planned_command"], row["command"], row["group"], row["destructive"]))
                self.assertEqual(wait, row["wait_reason"])
                self.assertIn("uncertain", row["reason"])
                evidence = summary["parsed_state"]["maintenance"]
                self.assertEqual({"baseline": 150, "expected": 150}, evidence["targets"]["interval"])
                self.assertIn(row["reason"], evidence["failure"])
                if isinstance(ser, DisconnectingSerial) or wait == "timeout":
                    self.assertIn("partial write reply", transcript)
                    self.assertIn("partial write reply", row["failure_excerpt"])
                if wait == "exception":
                    self.assertIn("ConnectionError: read disconnected", evidence["failure"])

    def test_main_sync_abort_preserves_serial_evidence(self):
        ser = DisconnectingSerial({"dirty": ["boot text\n"]}, KeyboardInterrupt())
        summary, transcript = self.run_hil_failure(ser, aborted=True)
        self.assertEqual(["dirty"], ser.sent)
        self.assertTrue(summary["initial_serial_output_present"])
        self.assertIn("=== initial serial output ===\nboot text\n", transcript)

    def test_cli_sync_cannot_complete_a_previous_capture(self):
        partial = MaintenanceSerial().response("dirty").removesuffix("> \n")
        ser = MaintenanceSerial({"dirty": [partial, "> \n"]})
        capture = []
        for expected in (partial, "> \n"):
            self.assertEqual((expected, "timeout", True), runner.synchronize_cli(ser, 0.01, capture=capture))
            self.assertEqual(expected, "".join(capture))

    def test_main_abort_during_settle_keeps_write_reply(self):
        ser = MaintenanceSerial()

        def interrupt_after_write(seconds):
            if ser.sent[-1] == "interval 150":
                raise KeyboardInterrupt()

        with mock.patch.object(runner.time, "sleep", side_effect=interrupt_after_write):
            summary, transcript = self.run_hil_failure(ser, maintenance=True, aborted=True, idle=0.1)
        self.assertEqual(["operation", "interval 150"], ser.sent[-2:])
        row = summary["commands"][-1]
        self.assertEqual("aborted", row["wait_reason"])
        self.assertIn("uncertain", row["reason"])
        self.assertIn(ser.OK, row["failure_excerpt"])
        self.assertIn(ser.OK, transcript.split(": interval 150 ===")[1])

    def test_main_interrupted_close_keeps_primary_verdict(self):
        for failed in (False, True):
            with self.subTest(failed=failed):
                ser = MaintenanceSerial({"help": [OSError("write failed")]} if failed else None)
                summary, _ = self.run_hil_failure(ser, closing=KeyboardInterrupt(), aborted=not failed)
                last = summary["commands"][-1]
                self.assertEqual(("serial-close", "SKIP", "aborted"),
                                 (last["command"], last["result"], last["wait_reason"]))
                if failed:
                    self.assertEqual(["dirty", "version", "help"], ser.sent)
                    self.assertIn("write failed", summary["commands"][-2]["reason"])

    def run_maintenance(self, values=(), responses=None, niche_interval=False):
        ser = MaintenanceSerial(responses)
        with tempfile.TemporaryDirectory() as folder, contextlib.ExitStack() as stack:
            stack.enter_context(contextlib.redirect_stdout(io.StringIO()))
            stack.enter_context(mock.patch.object(runner, "open_serial", return_value=ser))
            stack.enter_context(mock.patch.object(runner, "git_value", return_value="fixture"))
            confirm = stack.enter_context(mock.patch("builtins.input", return_value=runner.PERSISTENT_RUNTIME_CONFIRM_TEXT))
            if niche_interval:
                # Exercise the real niche interval spec before the current maintenance baseline.
                interval_spec = next(spec for spec in runner.niche_specs() if spec.command == "interval")
                stack.enter_context(mock.patch.object(runner, "niche_specs", return_value=[interval_spec]))
            args = ["--port", "HOST_FAKE", "--idle", "0", "--command-timeout", "0.01",
                    "--output-dir", folder, "--include-persistent-writes",
                    "--confirm-persistent-writes", runner.PERSISTENT_CONFIRM_TEXT, *values]
            if niche_interval:
                args.append("--include-niche")
            code = runner.main(args)
            confirm.assert_called_once()
            self.assertIn(runner.PERSISTENT_RUNTIME_CONFIRM_TEXT, confirm.call_args.args[0])
            summary = json.loads(next(pathlib.Path(folder).glob("*/summary.json")).read_text(encoding="utf-8"))
        self.assertTrue(ser.closed)
        safe_rows = [row for row in summary["commands"] if row["group"] == "safe"]
        self.assertTrue(safe_rows)
        self.assertTrue(all(row["result"] == runner.RESULT_PASS for row in safe_rows), safe_rows)
        return ser, summary, code

    def test_main_failed_interval_baseline_blocks_explicit_serial_write(self):
        ser, summary, code = self.run_maintenance(
            ["--maintenance-interval", "160"], {"interval": [MaintenanceSerial.NACK]},
        )
        self.assertEqual(1, code)
        self.assertNotIn("interval 160", ser.sent)
        failed = next(row for row in summary["commands"]
                      if row["group"] == "maintenance" and row["command"] == "interval")
        self.assertEqual(runner.RESULT_FAIL, failed["result"])
        self.assertEqual("prompt", failed["wait_reason"])
        self.assertIn("NACK", failed["reason"])

    def test_main_operation_evidence_blocks_sends_despite_clean_resync(self):
        open_row = MaintenanceSerial().response("operation")
        blocked = open_row.replace("admission: open", "admission: blocked")
        invalid_rows = [blocked, open_row.replace("open", "unknown"),
                        open_row.replace("Maintenance admission: open", ""),
                        open_row.replace("> ", "Maintenance admission: blocked\n> "),
                        open_row.replace("=== Persistent Operation ===", "=== Driver Health ==="),
                        open_row + open_row]
        for response in invalid_rows:
            with self.subTest(response=response):
                ser, summary, code = self.run_maintenance(
                    ["--maintenance-interval", "160", "--write-co2-offset", "10"],
                    {"operation": [response, open_row]},
                )
                self.assertEqual(1, code)
                self.assertNotIn("interval 160", ser.sent)
                self.assertNotIn("offset 10", ser.sent)
                rows = [row for row in summary["commands"] if row["command"] == "operation"]
                self.assertEqual(runner.RESULT_FAIL, rows[0]["result"])
                if rows[0]["wait_reason"] == "prompt":
                    self.assertIn("resync", ser.sent)
                    self.assertEqual(runner.RESULT_PASS, rows[1]["result"])
                else:
                    self.assertEqual("timeout", rows[0]["wait_reason"])
                    self.assertEqual("operation", ser.sent[-1])

    def test_main_requires_fresh_operation_admission_for_each_write(self):
        open_row = MaintenanceSerial().response("operation")
        ser, summary, code = self.run_maintenance(
            ["--maintenance-interval", "160", "--write-co2-offset", "10", "--write-co2-gain", "33000"],
            {"operation": [open_row, open_row.replace("admission: open", "admission: blocked"), open_row]},
        )
        self.assertEqual(1, code)
        self.assertEqual(1, ser.sent.count("interval 160"))
        self.assertNotIn("offset 10", ser.sent)
        self.assertNotIn("gain 33000", ser.sent)
        self.assertIn("operation", summary["parsed_state"]["maintenance"]["failure"])

    def test_main_dynamic_interval_needs_current_not_niche_baseline(self):
        for niche, explicit in ((False, False), (True, False), (True, True)):
            with self.subTest(niche=niche, explicit=explicit):
                responses = [MaintenanceSerial.NACK]
                if niche:
                    responses.insert(0, MaintenanceSerial.OK + "Interval: 150 deciseconds (15.0 s)\n> \n")
                values = ["--maintenance-interval", "160"] if explicit else []
                ser, summary, code = self.run_maintenance(values, {"interval": responses}, niche_interval=niche)
                self.assertEqual(1, code)
                self.assertFalse(any(command.startswith("interval ") for command in ser.sent))
                blocked = [row for row in summary["commands"] if row.get("destructive")]
                self.assertTrue(blocked)
                self.assertTrue(all(row["wait_reason"] == "not-sent" for row in blocked))

    def test_main_each_target_requires_complete_successful_baseline(self):
        cases = (
            ("interval", "--maintenance-interval", "160", "Interval: 150 deciseconds (15.0 s)"),
            ("offset", "--write-co2-offset", "10", "CO2 offset: 0 ppm"),
            ("gain", "--write-co2-gain", "33000", "CO2 gain: 32768 (factor=1.0000)"),
        )
        for target, flag, value, line in cases:
            invalid = (
                MaintenanceSerial.NACK,
                line + "\n> \n",  # Value without an authoritative successful status.
                MaintenanceSerial.OK + line.split(":")[0] + ": invalid\n> \n",
                MaintenanceSerial.OK + line + " trailing garbage\n> \n",
                MaintenanceSerial.OK + line + "\n" + line + "\n> \n",
                MaintenanceSerial.OK + line + "\n" + line.lower() + "\n> \n",
                "Status: NACK (code=8, detail=0)\n" + MaintenanceSerial.OK + line + "\n> \n",
                "status: NACK (code=8, detail=0)\n" + MaintenanceSerial.OK + line + "\n> \n",
            )
            for response in invalid:
                with self.subTest(target=target, response=response):
                    ser, summary, code = self.run_maintenance([flag, value], {target: [response]})
                    self.assertNotEqual(0, code)
                    self.assertNotIn(f"{target} {value}", ser.sent)
                    row = next(row for row in summary["commands"]
                               if row["command"] == f"{target} {value}")
                    self.assertEqual("not-sent", row["wait_reason"])
                    self.assertTrue(row["reason"])

    def test_main_maintenance_failure_stays_latched_after_clean_diagnostics(self):
        clean = "=== Persistent Config Dirty State ===\n" + MaintenanceSerial.CLEAN + "> \n"
        dirty = clean.replace("persistentConfigDirty: no", "persistentConfigDirty: yes").replace(
            "resyncNeeded: no", "resyncNeeded: yes")
        cases = {
            "write": {"interval 160": [MaintenanceSerial.NACK]},
            "readback": {"interval": [MaintenanceSerial.OK + "Interval: 150 deciseconds (15.0 s)\n> \n",
                                        MaintenanceSerial.OK + "Interval: 161 deciseconds (16.1 s)\n> \n"]},
            "dirty": {"dirty": [clean] * 4 + [dirty]},
            "resync": {"resync": [MaintenanceSerial.NACK]},
            "incomplete_resync": {"resync": ["=== Persistent Config Resync ===\nBefore:\n" +
                                               MaintenanceSerial.CLEAN + MaintenanceSerial.OK + "After:\n> \n"]},
        }
        for cause, responses in cases.items():
            with self.subTest(cause=cause):
                ser, summary, code = self.run_maintenance(
                    ["--maintenance-interval", "160", "--write-co2-offset", "10", "--write-co2-gain", "33000"],
                    responses,
                )
                self.assertNotEqual(0, code)
                self.assertEqual(1, ser.sent.count("interval 160"))
                self.assertNotIn("offset 10", ser.sent)
                self.assertNotIn("gain 33000", ser.sent)
                # Read-only evidence continues after complete failed responses.
                self.assertIn("offset", ser.sent)
                self.assertIn("gain", ser.sent)
                rows = summary["commands"]
                later_clean = [row for row in rows if row["command"] == "dirty"]
                self.assertEqual(runner.RESULT_PASS, later_clean[-1]["result"])
                blocked = [row for row in rows if row["command"] in ("offset 10", "gain 33000")]
                self.assertTrue(all(row["wait_reason"] == "not-sent" for row in blocked))

    def test_main_out_of_range_baselines_cannot_authorize_typed_writes(self):
        cases = (
            ("interval", "--maintenance-interval", "160", "Interval: 149 deciseconds (14.9 s)"),
            ("interval", "--maintenance-interval", "160", "Interval: 36001 deciseconds (3600.1 s)"),
            ("offset", "--write-co2-offset", "10", "CO2 offset: -32769 ppm"),
            ("offset", "--write-co2-offset", "10", "CO2 offset: 32768 ppm"),
            ("gain", "--write-co2-gain", "33000", "CO2 gain: 65536 (factor=2.0000)"),
        )
        for target, flag, value, payload in cases:
            with self.subTest(target=target, payload=payload):
                ser, summary, code = self.run_maintenance(
                    [flag, value], {target: [MaintenanceSerial.OK + payload + "\n> \n"]},
                )
                self.assertNotEqual(0, code)
                self.assertNotIn(f"{target} {value}", ser.sent)
        ser, summary, code = self.run_maintenance(
            responses={"interval": [MaintenanceSerial.OK + "Interval: 149 deciseconds (14.9 s)\n> \n"]},
        )
        self.assertNotEqual(0, code)
        self.assertFalse(any(command.startswith("interval ") for command in ser.sent))

    def test_main_stale_clean_diagnostics_do_not_admit_maintenance(self):
        clean = "=== Persistent Config Dirty State ===\n" + MaintenanceSerial.CLEAN + "> \n"
        incomplete = "=== Persistent Config Dirty State ===\npersistentConfigDirty: no\nresyncNeeded: no\n> \n"
        ser, summary, code = self.run_maintenance(
            ["--maintenance-interval", "160"], {"dirty": [clean] * 3 + [incomplete]},
        )
        self.assertNotEqual(0, code)
        self.assertNotIn("interval 160", ser.sent)

    def test_main_following_section_cannot_replace_dirty_preflight(self):
        clean = "=== Persistent Config Dirty State ===\n" + MaintenanceSerial.CLEAN + "> \n"
        dirty = ("=== Persistent Config Dirty State ===\npersistentConfigDirty: yes\n"
                 "persistentConfigDirtyError: NACK (code=8, detail=0)\n"
                 "persistentConfigDirtyError message: Control byte NACK\nresyncNeeded: yes\n"
                 "=== Driver Health ===\n" + MaintenanceSerial.CLEAN + "> \n")
        ser, summary, code = self.run_maintenance(
            ["--maintenance-interval", "160"], {"dirty": [clean] * 3 + [dirty]},
        )
        self.assertNotIn("interval 160", ser.sent)
        self.assertNotEqual(0, code)
        row = next(row for row in summary["commands"]
                   if row["group"] == "maintenance" and row["command"] == "dirty")
        self.assertNotEqual(runner.RESULT_PASS, row["result"])
        self.assertTrue(row["reason"])

    def test_main_following_section_cannot_supply_missing_resync_after_fields(self):
        resync = ("=== Persistent Config Resync ===\nBefore:\n" + MaintenanceSerial.CLEAN
                  + MaintenanceSerial.OK + "After:\n=== Driver Health ===\n"
                  + MaintenanceSerial.CLEAN + "> \n")
        ser, summary, code = self.run_maintenance(
            ["--maintenance-interval", "160", "--write-co2-offset", "10"],
            {"resync": [resync]},
        )
        self.assertEqual(1, ser.sent.count("interval 160"))
        self.assertNotIn("offset 10", ser.sent)
        self.assertNotEqual(0, code)
        row = next(row for row in summary["commands"] if row["command"] == "resync")
        self.assertNotEqual(runner.RESULT_PASS, row["result"])
        self.assertTrue(row["reason"])

    def test_main_mixed_case_duplicate_dirty_headers_cannot_admit_write(self):
        header = "=== Persistent Config Dirty State ===\n"
        clean = header + MaintenanceSerial.CLEAN + "> \n"
        dirty_fields = MaintenanceSerial.CLEAN.replace(
            "persistentConfigDirty: no", "persistentConfigDirty: yes",
        ).replace("resyncNeeded: no", "resyncNeeded: yes")
        response = header + dirty_fields + header.lower() + MaintenanceSerial.CLEAN + "> \n"
        ser, summary, code = self.run_maintenance(
            ["--maintenance-interval", "160"], {"dirty": [clean] * 3 + [response]},
        )
        self.assertNotIn("interval 160", ser.sent)
        self.assertNotEqual(0, code)
        row = next(row for row in summary["commands"]
                   if row["group"] == "maintenance" and row["command"] == "dirty")
        self.assertNotEqual(runner.RESULT_PASS, row["result"])

    def test_main_contradictory_clean_error_cannot_admit_later_write(self):
        clean = "=== Persistent Config Dirty State ===\n" + MaintenanceSerial.CLEAN + "> \n"
        for error in ("NACK (code=8, detail=0)", "OK (code=8, detail=0)", "NACK (code=0, detail=0)"):
            fields = MaintenanceSerial.CLEAN.replace("OK (code=0, detail=0)", error)
            for command in ("dirty", "resync"):
                with self.subTest(command=command, error=error):
                    if command == "dirty":
                        response = "=== Persistent Config Dirty State ===\n" + fields + "> \n"
                        responses = {command: [clean] * 3 + [response]}
                        blocked = "interval 160"
                    else:
                        response = ("=== Persistent Config Resync ===\nBefore:\n" + MaintenanceSerial.CLEAN
                                    + MaintenanceSerial.OK + "After:\n" + fields + "> \n")
                        responses = {command: [response]}
                        blocked = "offset 10"
                    ser, summary, code = self.run_maintenance(
                        ["--maintenance-interval", "160", "--write-co2-offset", "10"], responses,
                    )
                    self.assertNotIn(blocked, ser.sent)
                    self.assertNotEqual(0, code)
                    row = next(row for row in summary["commands"]
                               if row["group"] == "maintenance" and row["command"] == command)
                    self.assertNotEqual(runner.RESULT_PASS, row["result"])
                    self.assertTrue(row["reason"])
                    # Later clean diagnostics must not erase the rejected record.
                    self.assertEqual(runner.RESULT_PASS, next(
                        row for row in reversed(summary["commands"]) if row["command"] == "dirty"
                    )["result"])

    def test_drv_dirty_fields_come_from_its_own_health_section(self):
        fixture = MaintenanceSerial()
        other = fixture.response("dirty").replace("> \n", "")
        current = fixture.response("drv").replace(
            "persistentConfigDirty: no", "persistentConfigDirty: yes",
        ).replace("resyncNeeded: no", "resyncNeeded: yes").replace(
            "persistentConfigDirtyError: OK (code=0, detail=0)",
            "persistentConfigDirtyError: NACK (code=8, detail=0)",
        )
        for capture in (other + current, current.replace("> \n", "") + other + "> \n"):
            with self.subTest(capture=capture):
                parsed = runner.parse_response("drv", capture)
                self.assertTrue(parsed["persistent_config_dirty"])
                self.assertTrue(parsed["resync_needed"])
                self.assertEqual("NACK", parsed["persistent_config_dirty_error"]["name"])

    def test_main_mixed_case_duplicate_evidence_cannot_admit_write(self):
        clean = "=== Persistent Config Dirty State ===\n" + MaintenanceSerial.CLEAN + "> \n"
        disguised_dirty = clean.replace(
            "persistentConfigDirty: no\n", "persistentConfigDirty: yes\npersistentconfigdirty: no\n",
        )
        cases = (
            {"dirty": [clean] * 3 + [disguised_dirty]},
            {"interval": [MaintenanceSerial.OK + "Interval: 150 deciseconds (15.0 s)\n"
                          "interval: 160 deciseconds (16.0 s)\n> \n"]},
        )
        for responses in cases:
            with self.subTest(responses=responses):
                ser, summary, code = self.run_maintenance(["--maintenance-interval", "160"], responses)
                self.assertNotEqual(0, code)
                self.assertNotIn("interval 160", ser.sent)

    def test_main_message_labels_do_not_replace_authoritative_baselines(self):
        cases = (
            ("interval", [], 150, "Interval: 150 deciseconds (15.0 s)",
             "Interval: 160 deciseconds (16.0 s)", "interval 150"),
            ("offset", ["--write-co2-offset", "10"], 0, "CO2 offset: 0 ppm",
             "CO2 offset: 20 ppm", "offset 10"),
            ("gain", ["--write-co2-gain", "33000"], 32768, "CO2 gain: 32768 (factor=1.0000)",
             "CO2 gain: 40000 (factor=1.2207)", "gain 33000"),
        )
        for target, options, baseline, payload, embedded, command in cases:
            with self.subTest(target=target):
                response = MaintenanceSerial.OK + payload + "\nMessage: " + embedded + "\n> \n"
                ser, summary, code = self.run_maintenance(options, {target: [response]})
                self.assertEqual(0, code, summary)
                self.assertEqual(1, ser.sent.count(command))
                self.assertEqual(baseline, summary["parsed_state"]["maintenance"]["targets"][target]["baseline"])
                if target == "interval":
                    self.assertNotIn("interval 160", ser.sent)

    def test_main_embedded_message_labels_cannot_mask_failure_or_dirty_state(self):
        clean = "=== Persistent Config Dirty State ===\n" + MaintenanceSerial.CLEAN + "> \n"
        dirty = ("=== Persistent Config Dirty State ===\npersistentConfigDirty: yes\n"
                 "persistentConfigDirtyError: NACK (code=8, detail=0)\nresyncNeeded: yes\n"
                 "persistentConfigDirtyError message: persistentConfigDirty: no; resyncNeeded: no\n> \n")
        failed_baseline = ("Status: NACK (code=8, detail=0)\n"
                           "Message: Status: OK (code=0, detail=0)\n"
                           "Interval: 150 deciseconds (15.0 s)\n> \n")
        cases = (("dirty", {"dirty": [clean] * 3 + [dirty]}),
                 ("interval", {"interval": [failed_baseline]}))
        for command, responses in cases:
            with self.subTest(command=command):
                ser, summary, code = self.run_maintenance(["--maintenance-interval", "160"], responses)
                self.assertEqual(1, code)
                self.assertNotIn("interval 160", ser.sent)
                row = next(row for row in summary["commands"]
                           if row["group"] == "maintenance" and row["command"] == command)
                self.assertEqual(runner.RESULT_FAIL, row["result"])
                if command == "dirty":
                    self.assertTrue(row["parsed"]["persistent_config_dirty"])
                    self.assertTrue(row["parsed"]["resync_needed"])
                else:
                    self.assertEqual("NACK", row["parsed"]["status"]["name"])

    def test_maintenance_resync_requires_complete_unique_after_fields(self):
        args = runner.parse_args(["--dry-run", "--include-persistent-writes", "--confirm-persistent-writes"])
        spec = next(spec for spec in runner.maintenance_specs(args) if spec.command == "resync")
        good = MaintenanceSerial().response("resync")
        before, after = good.split("After:\n")
        fields = MaintenanceSerial.CLEAN.splitlines(keepends=True)
        invalid = [good.replace("After:\n", ""), good + "After:\n",
                   good.replace("Before:\n", ""), good.replace("Before:\n", "Before:\nBefore:\n"),
                   good.replace("=== Persistent Config Resync ===\n", ""),
                   good.replace(MaintenanceSerial.OK, MaintenanceSerial.OK * 2)]
        header = "=== Persistent Config Resync ===\n"
        invalid.extend([
            good.replace("Before:\n", "Before:\nbefore:\n"),
            good.replace("After:\n", "After:\nafter:\n"),
            good.replace(header, header + header.lower()),
            "Before:\n" + good.replace("Before:\n", ""),
            header + MaintenanceSerial.OK + "After:\n" + MaintenanceSerial.CLEAN + "Before:\n> \n",
            MaintenanceSerial.OK + good.replace(MaintenanceSerial.OK, ""),
            good.replace(MaintenanceSerial.OK, "").replace("Before:\n", MaintenanceSerial.OK + "Before:\n"),
            good.replace(MaintenanceSerial.OK, "").replace("After:\n", "After:\n" + MaintenanceSerial.OK),
        ])
        for field in fields:
            invalid.append(before + "After:\n" + after.replace(field, ""))
            invalid.append(before + "After:\n" + field + after)
        self.assertEqual(runner.RESULT_PASS, runner.classify_response(
            spec, good, False, runner.parse_response("resync", good),
        )[0])
        for capture in invalid:
            with self.subTest(capture=capture):
                self.assertNotEqual(runner.RESULT_PASS, runner.classify_response(
                    spec, capture, False, runner.parse_response("resync", capture),
                )[0])

    def test_main_authorized_write_has_separate_baseline_and_expected_evidence(self):
        ser, summary, code = self.run_maintenance(["--maintenance-interval", "160"])
        self.assertEqual(0, code, summary)
        self.assertEqual(1, ser.sent.count("interval 160"))
        self.assertEqual(160, summary["parsed_state"]["measurement_interval_ds"])
        evidence = summary["parsed_state"]["maintenance"]["targets"]["interval"]
        self.assertEqual(150, evidence["baseline"])
        self.assertEqual(160, evidence["expected"])

    def test_main_persistent_target_boundaries_and_default_rewrite(self):
        cases = (
            ("interval", "--maintenance-interval", 150),
            ("interval", "--maintenance-interval", 36000),
            ("offset", "--write-co2-offset", -32768),
            ("offset", "--write-co2-offset", 32767),
            ("gain", "--write-co2-gain", 0),
            ("gain", "--write-co2-gain", 65535),
        )
        for target, flag, value in cases:
            with self.subTest(target=target, value=value):
                ser, summary, code = self.run_maintenance([flag, str(value)])
                self.assertEqual(0, code, summary)
                self.assertEqual(1, ser.sent.count(f"{target} {value}"))
        ser, summary, code = self.run_maintenance()
        self.assertEqual(0, code, summary)
        self.assertEqual(1, ser.sent.count("interval 150"))

    def test_main_operator_abort_never_passes_or_sends_later_write(self):
        ser, summary, code = self.run_maintenance(
            ["--maintenance-interval", "160"], {"interval": [KeyboardInterrupt("fixture abort")]},
        )
        self.assertEqual(3, code)
        self.assertEqual(runner.VERDICT_INCOMPLETE, summary["final_verdict"])
        self.assertNotIn("interval 160", ser.sent)
        self.assertEqual("aborted", summary["commands"][-1]["wait_reason"])

    def test_main_baseline_framing_timeout_stops_plan(self):
        ser, summary, code = self.run_maintenance(
            ["--maintenance-interval", "160"], {"interval": [MaintenanceSerial.OK + "Interval: 150 deciseconds (15.0 s)\n"]},
        )
        self.assertEqual(1, code)
        self.assertEqual("interval", ser.sent[-1])
        self.assertEqual("timeout", summary["commands"][-1]["wait_reason"])

    def test_main_persistent_dry_run_opens_no_port_and_never_passes(self):
        with tempfile.TemporaryDirectory() as folder, contextlib.redirect_stdout(io.StringIO()), \
                mock.patch.object(runner, "open_serial") as open_port, \
                mock.patch("builtins.input") as confirm:
            code = runner.main(["--dry-run", "--output-dir", folder,
                                "--include-persistent-writes", "--confirm-persistent-writes",
                                "--maintenance-interval", "160"])
            summary = json.loads(next(pathlib.Path(folder).glob("*/summary.json")).read_text(encoding="utf-8"))
        self.assertEqual(3, code)
        self.assertEqual(runner.VERDICT_INCOMPLETE, summary["final_verdict"])
        open_port.assert_not_called()
        confirm.assert_not_called()

    def test_main_wrong_runtime_confirmation_opens_no_port(self):
        with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()), \
                mock.patch.object(runner, "open_serial") as open_port, \
                mock.patch("builtins.input", return_value="yes"):
            with self.assertRaises(SystemExit) as caught:
                runner.main(["--port", "HOST_FAKE", "--include-persistent-writes",
                             "--confirm-persistent-writes", runner.PERSISTENT_CONFIRM_TEXT])
        self.assertEqual(2, caught.exception.code)
        open_port.assert_not_called()

    def test_nonpersistent_plans_require_no_confirmation_or_destructive_commands(self):
        for options in ([], ["--include-extended"], ["--include-niche"]):
            with self.subTest(options=options), mock.patch("builtins.input") as confirm:
                args = runner.parse_args(["--port", "HOST_FAKE", *options])
                runner.confirm_persistent_runtime(args)
                self.assertFalse(any(spec.destructive for spec in runner.build_plan(args)))
                confirm.assert_not_called()

    def test_main_rejects_invalid_persistent_arguments_before_sender(self):
        common = ["--port", "HOST_FAKE", "--include-persistent-writes", "--confirm-persistent-writes"]
        invalid = (["--port", "HOST_FAKE", "--include-persistent-writes"],
                   [*common, "wrong"],
                   *([*common, flag, str(value)] for flag, value in (
                       ("--maintenance-interval", 149), ("--maintenance-interval", 36001),
                       ("--write-co2-offset", -32769), ("--write-co2-offset", 32768),
                       ("--write-co2-gain", -1), ("--write-co2-gain", 65536))))
        for args in invalid:
            with self.subTest(args=args), contextlib.redirect_stderr(io.StringIO()), \
                    mock.patch.object(runner, "open_serial") as open_port, \
                    mock.patch("builtins.input") as confirm:
                with self.assertRaises(SystemExit):
                    runner.main(args)
                open_port.assert_not_called()
                confirm.assert_not_called()

    def test_health_requires_each_complete_current_line(self) -> None:
        lines = [
            "=== Driver Health ===", "State: READY", "Online: yes",
            "Consecutive failures: 0", "Total success: 42", "Total failures: 0",
            "Success rate: 100.0%", "Last OK: 5 ms ago (at 1000 ms)",
            "Last error: never", "persistentConfigDirty: no",
            "persistentConfigDirtyError: OK (code=0, detail=0)",
            "persistentConfigDirtyError message: <none>", "resyncNeeded: no",
        ]
        spec = soak.health_spec("test")
        def result(rows):
            text = "\n".join(rows) + "\n> \n"
            return runner.classify_response(spec, text, False, runner.parse_response("drv", text))[0]
        self.assertEqual(runner.RESULT_PASS, result(lines))
        for index in range(1, len(lines)):
            with self.subTest(missing=lines[index]):
                self.assertNotEqual(runner.RESULT_PASS, result(lines[:index] + lines[index + 1:]))
            with self.subTest(duplicate=lines[index]):
                self.assertNotEqual(runner.RESULT_PASS, result(lines + [lines[index]]))

    def test_stress_requires_complete_health_delta_and_operation_rows(self) -> None:
        names = ("readStatus", "readCo2Fast", "readCo2Avg", "readGroup",
                 "readSubgroup", "readAvail", "readFw", "readFeatures")
        lines = ["=== stress_mix summary ===", "Total: ok=8 fail=0 (100.00%)",
                 "Duration: 800 ms", "Rate: 10.00 ops/s"]
        lines += [name + " ok=1 fail=0" for name in names]
        lines += ["Health delta: success +8, failures +0"]
        spec = soak.stress_spec(8, "test")
        def result(rows):
            text = "\n".join(rows) + "\n> \n"
            return runner.classify_response(spec, text, False, runner.parse_response(spec.command, text))[0]
        self.assertEqual(runner.RESULT_PASS, result(lines))
        for index in range(2, len(lines)):
            with self.subTest(missing=lines[index]):
                self.assertNotEqual(runner.RESULT_PASS, result(lines[:index] + lines[index + 1:]))
        mismatched = [line.replace("readStatus ok=1 fail=0", "readStatus ok=0 fail=1")
                      for line in lines]
        self.assertNotEqual(runner.RESULT_PASS, result(mismatched))
        self.assertNotEqual(runner.RESULT_PASS, result(lines + lines[:1] + lines[2:]))

    def test_incomplete_latest_summary_does_not_reuse_previous_result(self) -> None:
        lines = ["=== Stress Summary ===", "Total: 8", "Success: 8", "Errors: 0",
                 "Success rate: 100.00%", "Duration: 800 ms", "Rate: 10.00 ops/s",
                 "Health delta: success +8, failures +0"]
        for missing in (1, 2, 3):
            with self.subTest(missing=lines[missing]):
                text = "\n".join(lines + lines[:missing] + lines[missing + 1:]) + "\n> \n"
                self.assertNotIn("stress", runner.parse_stress(text))
        text = ("Selftest result: pass=12 fail=0 skip=0\n"
                "=== EE871 selftest (safe commands) ===\n"
                "Selftest result: pass=12 fail=\n> \n")
        self.assertNotIn("selftest", runner.parse_selftest(text))
        text = ("Selftest result: pass=12 fail=0 skip=0\n"
                "=== EE871 selftest (safe commands) ===\n"
                "  [PASS] probe responds\n> \n")
        self.assertNotIn("selftest", runner.parse_selftest(text))

    def test_historical_health_error_requires_code_and_detail(self) -> None:
        lines = ["=== Driver Health ===", "State: READY", "Online: yes",
                 "Consecutive failures: 0", "Total success: 42", "Total failures: 1",
                 "Success rate: 97.7%", "Last OK: 5 ms ago (at 1000 ms)",
                 "Last error: 10 ms ago (at 995 ms)", "Error code: NACK",
                 "Error detail: 0", "persistentConfigDirty: no",
                 "persistentConfigDirtyError: OK (code=0, detail=0)",
                 "persistentConfigDirtyError message: <none>", "resyncNeeded: no"]
        def errors(rows):
            return runner.capture_integrity_errors("drv", "\n".join(rows) + "\n> \n")
        # The CLI omits Error msg when the stored message pointer is null.
        self.assertEqual([], errors(lines))
        self.assertEqual([], errors([line.replace("Error code: NACK", "Error code: E2_ERROR")
                                     for line in lines]))
        for prefix in ("Error code:", "Error detail:"):
            with self.subTest(missing=prefix):
                self.assertTrue(errors([line for line in lines if not line.startswith(prefix)]))

    def test_initial_sync_requires_clean_complete_current_response(self) -> None:
        lines = ["=== Persistent Config Dirty State ===", "persistentConfigDirty: no",
                 "persistentConfigDirtyError: OK (code=0, detail=0)",
                 "persistentConfigDirtyError message: <none>", "resyncNeeded: no"]
        text = "\n".join(lines) + "\n> \n"
        soak.check_initial_sync(text, False)
        # Earlier startup state is allowed; only the new named response is current.
        soak.check_initial_sync("persistentConfigDirty: no\nresyncNeeded: no\n" + text, False)
        bad = [text.replace("persistentConfigDirty: no", "persistentConfigDirty: yes")]
        bad += ["\n".join(lines[:i] + lines[i + 1:]) + "\n> \n"
                for i in range(1, len(lines))]
        bad += [marker + "\n" + text for marker in ("Guru Meditation", "assert failed", "abort()")]
        bad += ["Status: NACK (code=8, detail=0)\n" + text.replace(
            "persistentConfigDirtyError message: <none>\n", "")]
        for capture in bad:
            with self.subTest(capture=capture):
                with self.assertRaises(RuntimeError):
                    soak.check_initial_sync(capture, False)
        with self.assertRaises(RuntimeError):
            soak.check_initial_sync(text, True)

    def test_rejected_initial_sync_keeps_original_capture_and_closes_port(self) -> None:
        ser = mock.Mock()
        args = soak.parse_args(["--port", "COM20"])
        text = "Guru Meditation\n=== Persistent Config Dirty State ===\n> \n"
        with tempfile.TemporaryDirectory() as folder:
            transcript = pathlib.Path(folder) / "transcript.txt"
            with mock.patch.object(soak.hil, "open_serial", return_value=ser), mock.patch.object(
                soak.hil, "synchronize_cli", return_value=(text, "prompt", False),
            ):
                with self.assertRaises(RuntimeError):
                    soak.open_serial(args, transcript)
            self.assertIn(text, transcript.read_text(encoding="utf-8"))
        ser.close.assert_called_once()

    def test_partial_measurement_and_status_values_do_not_pass(self) -> None:
        cases = (("co2fast", "CO2 fast:"), ("status", "hasCo2Error():"))
        specs = {spec.command: spec for spec in soak.sample_specs()}
        for command, payload in cases:
            with self.subTest(command=command):
                text = "Status: OK (code=0, detail=0)\n" + payload + "\n> \n"
                result, _ = runner.classify_response(specs[command], text, False,
                                                     runner.parse_response(command, text))
                self.assertNotEqual(runner.RESULT_PASS, result)

    def test_raw_status_requires_one_complete_consistent_value(self) -> None:
        spec = next(spec for spec in soak.sample_specs() if spec.command == "status")
        text = "Status: OK (code=0, detail=0)\nStatus: 0x00\nhasCo2Error(): NO\n> \n"
        self.assertEqual(runner.RESULT_PASS, runner.classify_response(
            spec, text, False, runner.parse_response("status", text),
        )[0])
        for bad in (text.replace("hasCo2Error", "Status: 0x0\nhasCo2Error"),
                    text.replace("0x00", "0x0"), text.replace("0x00", "0x08")):
            with self.subTest(capture=bad):
                self.assertNotEqual(runner.RESULT_PASS, runner.classify_response(
                    spec, bad, False, runner.parse_response("status", bad),
                )[0])

    def test_open_serial_deasserts_control_lines_before_open(self) -> None:
        class FakeSerial:
            def __init__(self) -> None:
                self.dtr = True
                self.rts = True
                self.port = None
                self.baudrate = None
                self.timeout = None
                self.write_timeout = None
                self.open_snapshot = None

            def open(self) -> None:
                self.open_snapshot = (self.dtr, self.rts)

        fake_module = types.SimpleNamespace(Serial=FakeSerial)
        args = types.SimpleNamespace(port="COM20", baud=115200)
        with mock.patch.dict(sys.modules, {"serial": fake_module}):
            ser = runner.open_serial(args)

        self.assertEqual((False, False), ser.open_snapshot)
        self.assertEqual("COM20", ser.port)
        self.assertEqual(115200, ser.baudrate)

    def test_parse_version_records_framework_stack(self) -> None:
        text = """
=== Version Info ===
  Example firmware build: Jul 31 2026 12:00:00
  MCU: ESP32-S3 rev 2, flash 4194304 bytes, PSRAM ready (2097152 bytes)
  Arduino-ESP32: 3.3.11
  ESP-IDF: v5.5.5
  EE871 library version: 1.0.1
  EE871 library full: 1.0.1 (0123456, 2026-07-31 12:00:00, clean)
  EE871 library build: 2026-07-31 12:00:00
  EE871 library commit: 0123456 (clean)
> """
        parsed = runner.parse_response("version", text)

        self.assertEqual("3.3.11", parsed["arduino_esp32_version"])
        self.assertEqual("v5.5.5", parsed["esp_idf_version"])
        self.assertEqual("1.0.1", parsed["library_version"])

    def test_parse_selftest_counts_ansi_output(self) -> None:
        text = """
\x1b[36m=== EE871 selftest (safe commands) ===\x1b[0m
  [\x1b[32mPASS\x1b[0m] probe responds
  [\x1b[32mPASS\x1b[0m] probe no-health-side-effects
  [\x1b[33mSKIP\x1b[0m] readErrorCode - not supported
Selftest result: pass=\x1b[32m2\x1b[0m fail=\x1b[32m0\x1b[0m skip=\x1b[33m1\x1b[0m
> """
        parsed = runner.parse_selftest(text)
        self.assertEqual(parsed["selftest"]["pass"], 2)
        self.assertEqual(parsed["selftest"]["fail"], 0)
        self.assertEqual(parsed["selftest"]["skip"], 1)

    def test_parse_selftest_failure_sets_fail_verdict(self) -> None:
        text = """
=== EE871 selftest (safe commands) ===
  [PASS] probe responds
  [FAIL] readGroup - TIMEOUT
Selftest result: pass=1 fail=1 skip=0
> """
        parsed = runner.parse_selftest(text)
        self.assertEqual(parsed["selftest"]["fail"], 1)

    def test_parse_selftest_uses_latest_result_block(self) -> None:
        text = """
Selftest result: pass=10 fail=0 skip=0
noise from previous command
Selftest result: pass=9 fail=1 skip=0
> """
        parsed = runner.parse_response("selftest", text)
        self.assertEqual(parsed["selftest"], {"pass": 9, "fail": 1, "skip": 0})
        result, reason = runner.classify_response(
            runner.CommandSpec("selftest", "selftest", expected_any=("Selftest result:",), validators=("selftest",)),
            text,
            False,
            parsed,
        )
        self.assertEqual(runner.RESULT_FAIL, result)
        self.assertIn("selftest fail=1", reason)

    def test_parse_regular_stress_summary(self) -> None:
        text = """
=== Stress Summary ===
  Total: 50
  Success: \x1b[32m50\x1b[0m
  Errors: \x1b[32m0\x1b[0m
  Success rate: \x1b[32m100.00%\x1b[0m
  Duration: 3400 ms
  Rate: 14.71 ops/s
  Health delta: \x1b[32msuccess +50\x1b[0m, \x1b[32mfailures +0\x1b[0m
> """
        parsed = runner.parse_stress(text)
        self.assertEqual(parsed["stress"]["kind"], "stress")
        self.assertEqual(parsed["stress"]["total"], 50)
        self.assertEqual(parsed["stress"]["success"], 50)
        self.assertEqual(parsed["stress"]["errors"], 0)
        self.assertEqual(parsed["health_delta_success"], 50)
        self.assertEqual(parsed["health_delta_failures"], 0)

    def test_parse_stress_mix_summary(self) -> None:
        text = """
=== stress_mix summary ===
  Total: ok=19 fail=1 (95.00%)
  Duration: 1500 ms
  Rate: 13.33 ops/s
  readStatus  ok=3 fail=0
  readCo2Avg  ok=2 fail=1
  Health delta: success +19, failures +1
> """
        parsed = runner.parse_stress(text)
        self.assertEqual(parsed["stress"]["kind"], "stress_mix")
        self.assertEqual(parsed["stress"]["total"], 20)
        self.assertEqual(parsed["stress"]["success"], 19)
        self.assertEqual(parsed["stress"]["errors"], 1)

    def test_parse_stress_uses_latest_block_and_health_delta(self) -> None:
        text = """
=== Stress Summary ===
  Total: 50
  Success: 50
  Errors: 0
  Health delta: success +50, failures +0
=== Stress Summary ===
  Total: 50
  Success: 50
  Errors: 0
  Health delta: success +49, failures +1
> """
        parsed = runner.parse_response("stress 50", text)
        self.assertEqual(parsed["stress"]["errors"], 0)
        self.assertEqual(parsed["health_delta_failures"], 1)
        failures, reviews = runner.validate_parsed(
            runner.CommandSpec("stress 50", "stress", validators=("stress",)),
            parsed,
        )
        self.assertIn("stress health failures +1", failures)
        self.assertEqual(reviews, [])

    def test_parse_health_and_dirty(self) -> None:
        text = """
=== Driver Health ===
  State: \x1b[32mREADY\x1b[0m
  Online: \x1b[32myes\x1b[0m
  Consecutive failures: \x1b[32m0\x1b[0m
  Total success: \x1b[32m42\x1b[0m
  Total failures: \x1b[32m0\x1b[0m
  Success rate: \x1b[32m100.0%\x1b[0m
  Last OK: 5 ms ago (at 1000 ms)
  Last error: never
  persistentConfigDirty: \x1b[32mno\x1b[0m
  persistentConfigDirtyError: OK (code=0, detail=0)
  persistentConfigDirtyError message: <none>
  resyncNeeded: \x1b[32mno\x1b[0m
> """
        health = runner.parse_health(text)
        dirty = runner.parse_dirty(text)
        self.assertEqual(health["driver_state"], "READY")
        self.assertTrue(health["online"])
        self.assertEqual(health["total_success"], 42)
        self.assertFalse(dirty["persistent_config_dirty"])
        self.assertFalse(dirty["resync_needed"])

    def test_error_names_may_contain_digits(self) -> None:
        text = "Status: E2_ERROR (code=3, detail=17)\nMessage: Write readback mismatch\n> \n"
        parsed = runner.parse_response("co2fast", text)
        self.assertEqual({"name": "E2_ERROR", "code": 3, "detail": 17}, parsed.get("status"))
        spec = runner.CommandSpec("co2fast", "expected fault", expected_any=("Status:",),
                                  validators=("expected_failure",))
        self.assertEqual(runner.RESULT_PASS, runner.classify_response(spec, text, False, parsed)[0])
        dirty = runner.parse_dirty("persistentConfigDirtyError: E2_ERROR (code=3, detail=17)\n")
        self.assertEqual("E2_ERROR", dirty.get("persistent_config_dirty_error", {}).get("name"))

    def test_parse_health_uses_latest_driver_block(self) -> None:
        text = """
=== Driver Health ===
  State: READY
  Online: yes
  Consecutive failures: 0
=== Driver Health ===
  State: OFFLINE
  Online: no
  Consecutive failures: 5
> """
        parsed = runner.parse_response("drv", text)
        self.assertEqual(parsed["driver_state"], "OFFLINE")
        self.assertFalse(parsed["online"])
        self.assertEqual(parsed["consecutive_failures"], 5)

    def test_parse_dirty_uses_after_state_from_resync(self) -> None:
        text = """=== Persistent Config Resync ===
Before:
  persistentConfigDirty: yes
  persistentConfigDirtyError: E2_ERROR (code=3, detail=17)
  persistentConfigDirtyError message: Write verify failed
  resyncNeeded: yes
  Status: OK (code=0, detail=0)
After:
  persistentConfigDirty: no
  persistentConfigDirtyError: OK (code=0, detail=0)
  persistentConfigDirtyError message: OK
  resyncNeeded: no
"""
        parsed = runner.parse_response("resync", text)

        self.assertFalse(parsed["persistent_config_dirty"])
        self.assertFalse(parsed["resync_needed"])
        self.assertEqual("OK", parsed["persistent_config_dirty_error"]["name"])

    def test_missing_dirty_parse_requires_operator_review(self) -> None:
        text = "=== Persistent Config Dirty State ===\n"
        parsed = runner.parse_response("dirty", text)
        result, reason = runner.classify_response(
            runner.CommandSpec(
                "dirty",
                "dirty",
                expected_any=("Persistent Config Dirty State",),
                validators=("dirty_clean",),
            ),
            text,
            False,
            parsed,
        )

        self.assertEqual(runner.RESULT_OPERATOR, result)
        self.assertIn("persistent dirty flag not parsed", reason)

    def test_aggregate_verdict_rules(self) -> None:
        self.assertEqual(runner.VERDICT_INCOMPLETE, runner.verdict([], dry_run=True))
        self.assertEqual(runner.VERDICT_PASS, runner.verdict([{"result": runner.RESULT_PASS}], dry_run=False))
        self.assertEqual(runner.VERDICT_FAIL, runner.verdict([{"result": runner.RESULT_FAIL}], dry_run=False))
        self.assertEqual(
            runner.VERDICT_OPERATOR,
            runner.verdict([{"result": runner.RESULT_OPERATOR}], dry_run=False),
        )
        self.assertEqual(
            runner.VERDICT_INCOMPLETE,
            runner.verdict([{"result": runner.RESULT_SKIP}], dry_run=False),
        )

    def test_dirty_state_fails_safe_run(self) -> None:
        text = """
=== Persistent Config Dirty State ===
  persistentConfigDirty: yes
  persistentConfigDirtyError: VERIFY_FAILED (code=8, detail=199)
  persistentConfigDirtyError message: verify mismatch
  resyncNeeded: yes
> """
        parsed = runner.parse_dirty(text)
        self.assertTrue(parsed["persistent_config_dirty"])
        self.assertEqual(parsed["persistent_config_dirty_error"]["name"], "VERIFY_FAILED")

    def test_validate_parsed_marks_dirty_and_stress_failures(self) -> None:
        dirty_spec = runner.CommandSpec("dirty", "dirty", validators=("dirty_clean",))
        dirty_failures, dirty_reviews = runner.validate_parsed(
            dirty_spec,
            {"persistent_config_dirty": True, "resync_needed": True},
        )
        self.assertIn("persistent config is dirty", dirty_failures)
        self.assertEqual(dirty_reviews, [])

        stress_spec = runner.CommandSpec("stress 50", "stress", validators=("stress",))
        stress_failures, stress_reviews = runner.validate_parsed(
            stress_spec,
            {"stress": {"kind": "stress", "total": 50, "success": 49, "errors": 1}},
        )
        self.assertTrue(any("stress errors=1" in item for item in stress_failures))
        self.assertEqual(stress_reviews, [])

    def test_expected_failure_ok_is_hard_failure(self) -> None:
        spec = runner.CommandSpec("read", "fault read", expected_any=("Status:",), validators=("expected_failure",))
        parsed = runner.parse_response("read", "  Status: OK (code=0, detail=0)\n")
        result, reason = runner.classify_response(spec, "  Status: OK (code=0, detail=0)\n", False, parsed)

        self.assertEqual(runner.RESULT_FAIL, result)
        self.assertIn("command reported OK during operator fault step", reason)

    def test_fault_health_ready_is_hard_failure(self) -> None:
        spec = runner.CommandSpec("drv", "fault health", expected_any=("Driver Health",), validators=("health_faulted",))
        text = """
=== Driver Health ===
  State: READY
  Online: yes
  Consecutive failures: 0
> """
        parsed = runner.parse_response("drv", text)
        result, reason = runner.classify_response(spec, text, False, parsed)

        self.assertEqual(runner.RESULT_FAIL, result)
        self.assertIn("driver health did not reflect induced fault", reason)

    def test_persistent_readbacks_compare_expected_values(self) -> None:
        state = {
            "expected_measurement_interval_ds": 150,
            "expected_co2_offset_ppm": -12,
            "expected_co2_gain": 32768,
        }

        failures, reviews = runner.validate_parsed(
            runner.CommandSpec("interval", "interval", validators=("interval_read", "interval_expected")),
            {"measurement_interval_ds": 151},
            state,
        )
        self.assertIn("measurement interval readback 151 != expected 150", failures)
        self.assertEqual(reviews, [])

        failures, _ = runner.validate_parsed(
            runner.CommandSpec("offset", "offset", validators=("offset_read", "offset_expected")),
            {"co2_offset_ppm": -11},
            state,
        )
        self.assertIn("CO2 offset readback -11 != expected -12", failures)

        failures, _ = runner.validate_parsed(
            runner.CommandSpec("gain", "gain", validators=("gain_read", "gain_expected")),
            {"co2_gain": 32769},
            state,
        )
        self.assertIn("CO2 gain readback 32769 != expected 32768", failures)

    def test_help_requires_header_token(self) -> None:
        parsed = runner.parse_response("help", "selftest\n")
        result, reason = runner.classify_response(
            runner.CommandSpec("help", "help", expected_any=("EE871-E2 CLI Help",)),
            "selftest\n",
            False,
            parsed,
        )

        self.assertEqual(runner.RESULT_OPERATOR, result)
        self.assertIn("expected output token missing", reason)

    def test_expected_all_tokens_and_exact_status_are_enforced(self) -> None:
        spec = runner.CommandSpec(
            "mode",
            "unsupported mode read",
            expected_all=("Status:", "Message:"),
            expected_status="NOT_SUPPORTED",
            validators=("status_expected",),
        )
        good_text = (
            "Status: NOT_SUPPORTED (code=13, detail=0)\n"
            "Message: Operating mode not supported\n"
        )
        parsed = runner.parse_response("mode", good_text)
        result, reason = runner.classify_response(spec, good_text, False, parsed)
        self.assertEqual(runner.RESULT_PASS, result)
        self.assertEqual("", reason)

        wrong_text = "Status: OUT_OF_RANGE (code=12, detail=85)\nMessage: invalid\n"
        result, reason = runner.classify_response(
            spec,
            wrong_text,
            False,
            runner.parse_response("mode", wrong_text),
        )
        self.assertEqual(runner.RESULT_FAIL, result)
        self.assertIn("expected NOT_SUPPORTED", reason)

        missing_text = "Status: NOT_SUPPORTED (code=13, detail=0)\n"
        result, reason = runner.classify_response(
            spec,
            missing_text,
            False,
            runner.parse_response("mode", missing_text),
        )
        self.assertEqual(runner.RESULT_OPERATOR, result)
        self.assertIn("expected output token missing", reason)

    def test_niche_plan_is_fixed_and_has_no_persistent_write(self) -> None:
        args = runner.parse_args(["--dry-run", "--include-niche"])
        plan = runner.build_plan(args)
        niche = [spec for spec in plan if spec.group.startswith("niche-")]

        self.assertGreaterEqual(len(niche), 35)
        self.assertTrue(any(spec.command == "stress_mix 500" for spec in niche))
        self.assertTrue(any(spec.command == "diag" for spec in niche))
        self.assertFalse(any(spec.destructive for spec in niche))

    def test_persistent_read_completion_waits_for_value_line(self) -> None:
        self.assertFalse(runner.response_has_completion("interval", "  Status: OK\n"))
        self.assertFalse(runner.response_has_completion("offset", "  Status: OK\n"))
        self.assertFalse(runner.response_has_completion("gain", "  Status: OK\n"))
        self.assertFalse(runner.response_has_completion("addr", "  Status: OK\n"))

        self.assertTrue(
            runner.response_has_completion(
                "interval",
                "  Status: OK\n  Interval: 150 deciseconds (15.0 s)\n",
            )
        )
        self.assertTrue(
            runner.response_has_completion(
                "offset",
                "  Status: OK\n  CO2 offset: 0 ppm\n",
            )
        )
        self.assertTrue(
            runner.response_has_completion(
                "gain",
                "  Status: OK\n  CO2 gain: 32768 (factor=1.0000)\n",
            )
        )
        self.assertTrue(
            runner.response_has_completion(
                "addr",
                "  Status: OK\n  Bus address: 0\n",
            )
        )

    def test_persistent_writes_require_exact_confirmation(self) -> None:
        with contextlib.redirect_stderr(io.StringIO()):
            with self.assertRaises(SystemExit):
                runner.parse_args(["--dry-run", "--include-persistent-writes", "--confirm-persistent-writes", "yes"])
        args = runner.parse_args(
            [
                "--dry-run",
                "--include-persistent-writes",
                "--confirm-persistent-writes",
                runner.PERSISTENT_CONFIRM_TEXT,
            ]
        )
        self.assertTrue(args.include_persistent_writes)

        args = runner.parse_args(["--dry-run", "--include-persistent-writes", "--confirm-persistent-writes"])
        self.assertTrue(args.include_persistent_writes)

        with contextlib.redirect_stderr(io.StringIO()):
            with self.assertRaises(SystemExit):
                runner.parse_args(
                    [
                        "--dry-run",
                        "--include-persistent-writes",
                        "--confirm-persistent-writes",
                        "--write-co2-offset",
                        "40000",
                    ]
                )

    def observe_maintenance(self, admission, spec, text):
        parsed = runner.parse_response(spec.command, text)
        result, reason = runner.classify_response(spec, text, False, parsed, admission.expected_values())
        row = runner.result_row(spec, spec.command, result, reason, 0, text, "prompt", parsed)
        admission.observe(spec, row)
        return row

    def test_maintenance_admission_requires_current_target_baseline_and_fresh_clean(self):
        args = runner.parse_args(["--dry-run", "--include-persistent-writes", "--confirm-persistent-writes",
                                  "--maintenance-interval", "160", "--write-co2-offset", "10"])
        specs = runner.maintenance_specs(args)
        dirty = next(spec for spec in specs if spec.command == "dirty")
        operation = next(spec for spec in specs if spec.command == "operation")
        baseline = next(spec for spec in specs if spec.command == "interval")
        other_baseline = next(spec for spec in specs if spec.command == "offset")
        write = next(spec for spec in specs if spec.command == "interval 160")
        fixture = MaintenanceSerial()
        for observed in ([], [dirty], [baseline], [dirty, baseline],
                         [dirty, operation], [dirty, operation, other_baseline]):
            with self.subTest(observed=[spec.command for spec in observed]):
                admission = runner.MaintenanceAdmission()
                for spec in observed:
                    self.observe_maintenance(admission, spec, fixture.response(spec.command))
                command, reason = admission.prepare(write)
                self.assertIsNone(command)
                self.assertTrue(reason)
        admission = runner.MaintenanceAdmission()
        for spec in (dirty, baseline, operation):
            self.observe_maintenance(admission, spec, fixture.response(spec.command))
        self.assertEqual(("interval 160", None), admission.prepare(write))
        # An admitted mutation consumes the diagnostic observation.
        command, reason = admission.prepare(write)
        self.assertIsNone(command)
        self.assertIn("clean", reason)

    def test_maintenance_dynamic_rewrite_preserves_baseline_after_later_observation(self):
        args = runner.parse_args(["--dry-run", "--include-persistent-writes", "--confirm-persistent-writes"])
        specs = runner.maintenance_specs(args)
        admission = runner.MaintenanceAdmission()
        fixture = MaintenanceSerial()
        dirty = next(spec for spec in specs if spec.command == "dirty")
        operation = next(spec for spec in specs if spec.command == "operation")
        baseline = next(spec for spec in specs if spec.command == "interval")
        write = next(spec for spec in specs if spec.destructive)
        for spec in (dirty, baseline, operation):
            self.observe_maintenance(admission, spec, fixture.response(spec.command))
        # Even another valid observation cannot replace the captured original value.
        fixture.values["interval"] = 170
        self.observe_maintenance(admission, baseline, fixture.response("interval"))
        self.assertEqual(("interval 150", None), admission.prepare(write))
        self.assertEqual({"expected_measurement_interval_ds": 150}, admission.expected_values())

    def test_non_pass_verdicts_have_nonzero_exit_codes(self) -> None:
        self.assertEqual(0, runner.exit_code_for_verdict(runner.VERDICT_PASS))
        self.assertEqual(1, runner.exit_code_for_verdict(runner.VERDICT_FAIL))
        self.assertEqual(2, runner.exit_code_for_verdict(runner.VERDICT_OPERATOR))
        self.assertEqual(3, runner.exit_code_for_verdict(runner.VERDICT_INCOMPLETE))

    def test_metadata_reports_clean_worktree_for_empty_git_status(self) -> None:
        args = runner.parse_args(["--dry-run"])
        meta = runner.metadata(args, pathlib.Path("hil_logs/example"), "", "branch", "abcdef")

        self.assertEqual("clean", meta["git_worktree"])

    def test_startup_drain_waits_for_prompt_when_required(self) -> None:
        class FakeSerial:
            def __init__(self) -> None:
                self.read_count = 0

            @property
            def in_waiting(self) -> int:
                return 0

            def read(self, _size: int) -> bytes:
                self.read_count += 1
                if self.read_count == 1:
                    return b"booting\r\n"
                if self.read_count < 5:
                    time.sleep(0.002)
                    return b""
                return b"> \r\n"

        text, reason, timed_out = runner.read_until_ready(
            FakeSerial(),
            timeout_s=0.2,
            idle_s=0.001,
            command=None,
            require_prompt=True,
        )

        self.assertFalse(timed_out)
        self.assertEqual("prompt", reason)
        self.assertIn("> ", text)

    def test_cli_sync_terminates_partial_input_and_requires_dirty_reply(self) -> None:
        class FakeSerial:
            def __init__(self) -> None:
                self.written = bytearray()
                self.flush_count = 0
                self.chunks = [
                    b"boot output\r\n> \r\n",
                    b"[W] Unknown command: partial\r\n> \r\n",
                    MaintenanceSerial.NACK.encode(),
                    MaintenanceSerial().response("dirty").encode(),
                ]

            @property
            def in_waiting(self) -> int:
                return 0

            def write(self, data: bytes) -> int:
                self.written.extend(data)
                return len(data)

            def flush(self) -> None:
                self.flush_count += 1

            def read(self, _size: int) -> bytes:
                if self.chunks:
                    return self.chunks.pop(0)
                time.sleep(0.001)
                return b""

        ser = FakeSerial()
        text, reason, timed_out = runner.synchronize_cli(
            ser,
            timeout_s=0.1,
        )

        self.assertFalse(timed_out)
        self.assertEqual("prompt", reason)
        self.assertEqual(b"\ndirty\n", bytes(ser.written))
        self.assertEqual(0, ser.flush_count)
        self.assertIn("Unknown command: partial", text)
        self.assertIn(MaintenanceSerial.NACK, text)
        self.assertIn("persistentConfigDirty: no", text)
        self.assertFalse(ser.chunks)

    def test_cli_sync_requires_a_complete_dirty_frame(self) -> None:
        dirty = MaintenanceSerial().response("dirty")
        previous = MaintenanceSerial().response("drv") + MaintenanceSerial.NACK
        for invalid in (
            previous, MaintenanceSerial.CLEAN + "> \n",
            dirty.replace("resyncNeeded: no\n", ""),
            dirty.replace("\nresyncNeeded:", "\rresyncNeeded:"),
            dirty.replace("resyncNeeded:", "> \nresyncNeeded:"),
            dirty.replace("persistentConfigDirtyError message: <none>\n", ""),
            dirty.removesuffix("> \n") + MaintenanceSerial.NACK,
            dirty.removesuffix("> \n") + "Message: Control byte NACK\n> \n",
            dirty.removesuffix("> \n") + MaintenanceSerial().response("version"),
            runner.DIRTY_HEADER + "\n" + MaintenanceSerial().response("drv").split("\n", 1)[1],
            dirty.rstrip("\n"),
        ):
            with self.subTest(invalid=invalid):
                ser = MaintenanceSerial({"dirty": [invalid]})
                text, reason, timed_out = runner.synchronize_cli(ser, 0.01)
                self.assertEqual((invalid, "timeout", True), (text, reason, timed_out))

        # A dirty device still answers the handshake. Soak admission is separate.
        reply = previous + dirty.replace(": no", ": yes")
        ser = MaintenanceSerial({"dirty": [reply]})
        self.assertEqual((reply, "prompt", False), runner.synchronize_cli(ser, 0.1))
        with self.assertRaises(RuntimeError):
            soak.check_initial_sync(reply, False)

    def test_main_keeps_sync_reply_out_of_version(self) -> None:
        class SplitSerial(MaintenanceSerial):
            def __init__(self):
                super().__init__()
                self.queued = [self.NACK.encode(), self.response("drv").encode()]

            def read(self, size):
                if self.queued:
                    return self.queued.pop(0)
                if self.sent == ["dirty"] and len(self.pending) > 1:
                    size = len(self.pending) - 1  # split the prompt's terminating newline
                return super().read(size)

        ser = SplitSerial()
        with tempfile.TemporaryDirectory() as folder, contextlib.redirect_stdout(io.StringIO()), \
                mock.patch.object(runner, "open_serial", return_value=ser), \
                mock.patch.object(runner, "git_value", return_value="fixture"):
            code = runner.main(["--port", "HOST_FAKE", "--idle", "0", "--timeout", "0.1",
                                "--command-timeout", "0.1", "--output-dir", folder])
            transcript = next(pathlib.Path(folder).glob("*/serial_transcript.txt")).read_text(encoding="utf-8")
        self.assertEqual(0, code)
        initial, commands = transcript.split("=== command 1: version ===")
        self.assertIn(ser.NACK, initial)
        self.assertIn(ser.response("dirty"), initial)
        version = commands.split("=== command 2: help ===")[0]
        self.assertIn(ser.response("version"), version)
        self.assertNotIn("persistentConfigDirty", version)

    def test_cli_sync_does_not_accept_a_queued_prompt_without_reply(self) -> None:
        class FakeSerial:
            @property
            def in_waiting(self) -> int:
                return 0

            def write(self, data: bytes) -> int:
                return len(data)

            def flush(self) -> None:
                pass

            def read(self, _size: int) -> bytes:
                if not hasattr(self, "sent_prompt"):
                    self.sent_prompt = True
                    return b"> \r\n"
                time.sleep(0.001)
                return b""

        text, reason, timed_out = runner.synchronize_cli(
            FakeSerial(),
            timeout_s=0.02,
        )

        self.assertTrue(timed_out)
        self.assertEqual("timeout", reason)
        self.assertEqual("> \r\n", text)

    def test_short_serial_writes_stop_before_reading_or_draining(self) -> None:
        ser = mock.Mock()
        ser.write.side_effect = lambda data: len(data) - 1
        args = types.SimpleNamespace(command_timeout=1, idle=0)
        with self.assertRaises(OSError):
            runner.synchronize_cli(ser, 1)
        with self.assertRaises(OSError):
            runner.run_serial_command(ser, soak.dirty_spec("test"), "dirty", args, {})
        ser.read.assert_not_called()
        ser.flush.assert_not_called()

    def test_command_prompt_requirement_prevents_response_shift(self) -> None:
        class FakeSerial:
            def __init__(self) -> None:
                self.chunks = [
                    b"  Status: OK\n  CO2 offset: 0 ppm\n",
                    b"",
                    b"",
                    b"> \r\n",
                ]

            @property
            def in_waiting(self) -> int:
                return 0

            def read(self, _size: int) -> bytes:
                if not self.chunks:
                    return b""
                chunk = self.chunks.pop(0)
                if not chunk:
                    time.sleep(0.002)
                return chunk

        text, reason, timed_out = runner.read_until_ready(
            FakeSerial(),
            timeout_s=0.2,
            idle_s=0.001,
            command="offset",
            require_prompt=True,
        )

        self.assertFalse(timed_out)
        self.assertEqual("prompt", reason)
        self.assertIn("CO2 offset: 0 ppm", text)
        self.assertIn("> ", text)

    def test_prompt_without_value_line_times_out(self) -> None:
        class FakeSerial:
            def __init__(self) -> None:
                self.chunks = [b"> \r\n"]

            @property
            def in_waiting(self) -> int:
                return 0

            def read(self, _size: int) -> bytes:
                if self.chunks:
                    return self.chunks.pop(0)
                time.sleep(0.001)
                return b""

        text, reason, timed_out = runner.read_until_ready(
            FakeSerial(),
            timeout_s=0.02,
            idle_s=0.001,
            command="offset",
            require_prompt=True,
        )

        self.assertTrue(timed_out)
        self.assertEqual("timeout", reason)
        self.assertEqual("> \r\n", text)

    def test_prompt_framed_value_nack_completes_without_timeout(self) -> None:
        class FakeSerial:
            def __init__(self) -> None:
                self.chunks = [
                    b"  Status: NACK (code=8, detail=0)\r\n",
                    b"  Message: Control byte NACK\r\n> \r\n",
                ]

            @property
            def in_waiting(self) -> int:
                return 0

            def read(self, _size: int) -> bytes:
                if self.chunks:
                    return self.chunks.pop(0)
                time.sleep(0.001)
                return b""

        text, reason, timed_out = runner.read_until_ready(
            FakeSerial(),
            timeout_s=0.1,
            idle_s=0.001,
            command="interval",
            require_prompt=True,
        )

        self.assertFalse(timed_out)
        self.assertEqual("prompt", reason)
        self.assertIn("Status: NACK", text)

    def test_prompt_waits_for_terminating_newline(self) -> None:
        class FakeSerial:
            def __init__(self) -> None:
                self.chunks = [
                    b"  Status: OK\n  CO2 offset: 0 ppm\n> ",
                    b"",
                    b"\r\n",
                ]

            @property
            def in_waiting(self) -> int:
                return 0

            def read(self, _size: int) -> bytes:
                if not self.chunks:
                    return b""
                chunk = self.chunks.pop(0)
                if not chunk:
                    time.sleep(0.002)
                return chunk

        text, reason, timed_out = runner.read_until_ready(
            FakeSerial(),
            timeout_s=0.2,
            idle_s=0.001,
            command="offset",
            require_prompt=True,
        )

        self.assertFalse(timed_out)
        self.assertEqual("prompt", reason)
        self.assertTrue(text.endswith("> \r\n"))

    def test_non_ok_status_is_failure_before_missing_value_review(self) -> None:
        spec = runner.CommandSpec(
            "co2fast",
            "Read MV3.",
            expected_any=("CO2 fast:",),
            validators=("status_ok",),
        )
        text = (
            "  Status: NACK (code=8, detail=0)\r\n"
            "  Message: Control byte NACK\r\n"
            "> \r\n"
        )
        parsed = runner.parse_response("co2fast", text)

        result, reason = runner.classify_response(
            spec,
            text,
            False,
            parsed,
        )

        self.assertEqual(runner.RESULT_FAIL, result)
        self.assertEqual("status is NACK", reason)

    def test_soak_recognizes_only_scheduled_sample_control_nack(self) -> None:
        spec = runner.CommandSpec(
            "co2fast",
            "Read MV3.",
            group="soak-sample",
            expected_any=("CO2 fast:",),
            validators=("status_ok",),
        )
        row = {
            "command": "co2fast",
            "result": runner.RESULT_FAIL,
            "wait_reason": "prompt",
            "raw": (
                "Status: NACK (code=8, detail=0)\r\n"
                "Message: Control byte NACK\r\n> \r\n"
            ),
            "parsed": {"status": {"name": "NACK", "code": 8, "detail": 0}},
        }

        self.assertTrue(soak.is_scheduled_control_nack(spec, row))

        wrong_group = runner.CommandSpec(
            "co2fast",
            "Read MV3.",
            group="soak-final",
        )
        self.assertFalse(soak.is_scheduled_control_nack(wrong_group, row))

        wrong_failure = dict(row)
        wrong_failure["raw"] = "Status: NACK (code=8, detail=0)\r\n> \r\n"
        self.assertFalse(soak.is_scheduled_control_nack(spec, wrong_failure))

        for wait in ("timeout", "exception", None):
            bad = dict(row, wait_reason=wait)
            if wait is None:
                del bad["wait_reason"]
            self.assertFalse(soak.is_scheduled_control_nack(spec, bad))
        self.assertFalse(soak.is_scheduled_control_nack(soak.sample_specs()[2], row))
        valid = ("  Status: \x1b[31mNACK\x1b[0m (code=8, detail=0)\r\n"
                 "  Message: Control byte NACK\r\n[TRACE] STOP\r\n> \r\n")
        self.assertTrue(soak.is_scheduled_control_nack(spec, dict(row, raw=valid)))
        nack = MaintenanceSerial.NACK
        for raw in (
            nack.replace("code=8", "code=9"),
            nack.replace("detail=0)", "detail=0"),
            nack.replace("Message:", "trace: Message:"),
            nack.replace("\nMessage:", "\rMessage:"),
            nack.replace("Control byte NACK", "Driver offline; call recover()"),
            nack.replace("Control byte NACK", "Control byte NACK truncated"),
            nack.replace("Message:", "> \nMessage:"),
            "Message: Control byte NACK\n" + nack,
            "Message: Data byte NACK\n" + nack,
            "Message : Driver offline; call recover()\n" + nack,
            "[TRACE] Status: OK (code=0, detail=0)\n" + nack,
            "stale Message: Control byte NACK\n" + nack,
            "trace: CO2 fast: 500 ppm\n" + nack,
            MaintenanceSerial.OK + nack,
            MaintenanceSerial().response("drv").removesuffix("> \n") + nack,
            nack + nack,
        ):
            with self.subTest(raw=raw):
                bad = dict(row, raw=raw, parsed=runner.parse_response("co2fast", raw))
                self.assertFalse(soak.is_scheduled_control_nack(spec, bad))

    def run_sample_cycle(self, command, replies, *, disable_retry=False):
        clock = SoakClock()
        first = SoakSerial(clock, {command: replies})
        reconnect = SoakSerial(clock)
        with tempfile.TemporaryDirectory() as folder, contextlib.ExitStack() as stack:
            stack.enter_context(contextlib.redirect_stdout(io.StringIO()))
            stack.enter_context(mock.patch.object(runner, "time", clock))
            stack.enter_context(mock.patch.object(soak, "time", clock))
            stack.enter_context(mock.patch.object(runner, "git_value", return_value="fixture"))
            stack.enter_context(mock.patch.object(runner, "open_serial", side_effect=[first, reconnect]))
            args = ["--port", "HOST_FAKE", "--duration-hours", "0.01", "--stress-count", "8",
                    "--idle", "0", "--run-dir", folder]
            if disable_retry:
                args.extend(["--scheduled-nack-retry-ms", "0"])
            code = soak.main(args)
            path = pathlib.Path(folder)
            summary = json.loads((path / "summary.json").read_text(encoding="utf-8"))
            transcript = (path / "serial_transcript.txt").read_text(encoding="utf-8")
        self.assertEqual(1, summary["cycle_count"])
        self.assertEqual(1, first.close_calls)
        self.assertEqual(summary["serial_reconnects"], reconnect.close_calls)
        self.assertTrue(all(row["result"] == runner.RESULT_PASS for row in summary["commands"]
                            if row["group"] != "soak-sample"))
        return code, summary, transcript, first.sent, clock.sleeps

    def test_soak_missing_prompt_never_retries(self) -> None:
        for command, skips in (("co2fast", 4), ("co2avg", 3)):
            with self.subTest(command=command):
                # The fake returns a valid sample if a retry is sent in error.
                code, summary, transcript, sent, sleeps = self.run_sample_cycle(
                    command, [MaintenanceSerial.NACK.removesuffix("> \n")],
                )
                self.assertEqual((1, "FAIL"), (code, summary["final_verdict"]))
                self.assertEqual(1, sent.count(command))
                self.assertEqual(command, sent[-1])
                self.assertNotIn(1.5, sleeps)
                self.assertEqual(1, summary["serial_reconnects"])
                self.assertEqual(0, summary["observations"]["scheduled_control_nack_recoveries"])
                row = next(r for r in summary["commands"] if r["command"] == command)
                self.assertEqual(("FAIL", "timeout", "timeout"),
                                 (row["result"], row["reason"], row["wait_reason"]))
                self.assertEqual(skips, summary["counts"]["SKIP"])
                self.assertIn("wait=timeout", transcript)
                self.assertIn("Message: Control byte NACK", transcript)

    def test_soak_conflicting_diagnostics_never_pass(self) -> None:
        nack = MaintenanceSerial.NACK
        for command in ("co2fast", "co2avg"):
            ok = MaintenanceSerial().response(command)
            for replies in (
                ["[TRACE] Message: Driver offline; call recover()\n" + nack],
                [nack.removesuffix("> \n") + ok],
                [nack, nack + ok],
                [nack, nack.removesuffix("> \n") + ok],
            ):
                with self.subTest(command=command, replies=replies):
                    code, summary, transcript, sent, sleeps = self.run_sample_cycle(command, replies)
                    self.assertEqual((1, "FAIL"), (code, summary["final_verdict"]))
                    self.assertEqual(len(replies), sent.count(command))
                    self.assertEqual(len(replies) - 1, sleeps.count(1.5))
                    self.assertEqual(0, summary["observations"]["scheduled_control_nack_recoveries"])
                    attempts = [r for r in summary["commands"] if r["command"] == command]
                    self.assertEqual(["FAIL"] * len(replies), [r["result"] for r in attempts])
                    self.assertIn(replies[-1], transcript)

    def test_soak_framed_nack_retry_outcomes(self) -> None:
        nack = MaintenanceSerial.NACK
        for command in ("co2fast", "co2avg"):
            for retry, disabled, verdict, reconnects in (
                (MaintenanceSerial().response(command), False, "PASS", 0),
                (MaintenanceSerial().response(command).replace(
                    MaintenanceSerial.OK, MaintenanceSerial.OK + "  Message: OK\n"
                ).replace("> \n", "[BUS] 12345 us SCL=1\n> \n"), False, "PASS", 0),
                (None, True, "FAIL", 0),
                (nack, False, "FAIL", 0),
                ("", False, "FAIL", 1),
                (OSError("retry write"), False, "FAIL", 1),
            ):
                with self.subTest(command=command, retry=retry):
                    code, summary, transcript, sent, sleeps = self.run_sample_cycle(
                        command, [nack, retry], disable_retry=disabled,
                    )
                    recovered = verdict == "PASS"
                    self.assertEqual((0 if recovered else 1, verdict), (code, summary["final_verdict"]))
                    self.assertEqual(1 if disabled else 2, sent.count(command))
                    self.assertEqual(0 if disabled else 1, sleeps.count(1.5))
                    self.assertEqual(reconnects, summary["serial_reconnects"])
                    skips = 4 if command == "co2fast" else 3
                    self.assertEqual(skips if reconnects else 0, summary["counts"]["SKIP"])
                    self.assertEqual(int(recovered), summary["observations"]["scheduled_control_nack_recoveries"])
                    attempts = [r for r in summary["commands"] if r["command"] == command]
                    self.assertEqual(sent.count(command), len(attempts))
                    self.assertEqual(len(attempts), transcript.count(f"command={command} ==="))
                    self.assertEqual(soak.RESULT_SCHEDULED_CONTROL_NACK_RECOVERED if recovered else "FAIL",
                                     attempts[0]["result"])
                    if not disabled:
                        self.assertEqual(attempts[0]["attempt_id"], attempts[1]["retry_of"])
                        self.assertEqual(verdict, attempts[1]["result"])

    def test_soak_counts_scheduled_control_nack_recovery_separately(self) -> None:
        counts = soak.aggregate_counts(
            [
                {"result": runner.RESULT_PASS},
                {"result": soak.RESULT_SCHEDULED_CONTROL_NACK_RECOVERED},
            ]
        )

        self.assertEqual(1, counts[runner.RESULT_PASS])
        self.assertEqual(1, counts[soak.RESULT_SCHEDULED_CONTROL_NACK_RECOVERED])

    def test_soak_compaction_keeps_only_abnormal_excerpt(self) -> None:
        passing = soak.compact_row(
            {
                "command": "dirty",
                "result": runner.RESULT_PASS,
                "raw": "full reply",
                "clean_excerpt": "full reply",
            }
        )
        self.assertNotIn("raw", passing)
        self.assertNotIn("clean_excerpt", passing)
        self.assertNotIn("failure_excerpt", passing)

        failing = soak.compact_row(
            {
                "command": "co2fast",
                "result": runner.RESULT_FAIL,
                "raw": "Status: NACK",
                "clean_excerpt": "Status: NACK",
            }
        )
        self.assertNotIn("raw", failing)
        self.assertNotIn("clean_excerpt", failing)
        self.assertEqual("Status: NACK", failing["failure_excerpt"])

    def test_soak_default_scheduled_nack_retry_is_bounded(self) -> None:
        args = soak.parse_args(["--port", "COM20"])

        self.assertEqual(1500, args.scheduled_nack_retry_ms)

    def test_serial_discriminator_checks_exact_requested_stack(self) -> None:
        args = serial_discriminator.parse_args(
            [
                "--port",
                "COM20",
                "--run-dir",
                "unused",
                "--expected-arduino-version",
                "3.3.11",
                "--expected-idf-version",
                "v5.5.5",
                "--expected-library-version",
                "1.0.1",
            ]
        )
        state = {
            "arduino_esp32_version": "3.3.11",
            "esp_idf_version": "v5.5.5",
            "library_version": "1.0.1",
        }
        self.assertEqual(
            [],
            serial_discriminator.expected_version_failures(state, args),
        )
        state["esp_idf_version"] = "v5.5.4"
        self.assertIn(
            "ESP-IDF 'v5.5.4' != expected 'v5.5.5'",
            serial_discriminator.expected_version_failures(state, args),
        )

if __name__ == "__main__":
    unittest.main()
