#!/usr/bin/env python3
"""Run EE871-E2 serial HIL tests and capture repeatable evidence.

The runner drives the repository diagnostic CLI over a serial port. It does
not flash firmware and it does not claim hardware success from dry-runs.
"""

from __future__ import annotations

import argparse
import json
import re
import subprocess
import sys
import time
from dataclasses import asdict, dataclass, field
from datetime import datetime, timezone
from pathlib import Path
from typing import Any


SCRIPT_VERSION = "1.4"
DEFAULT_BAUD = 115200
DEFAULT_TIMEOUT_S = 8.0
DEFAULT_COMMAND_TIMEOUT_S = 20.0
DEFAULT_IDLE_S = 0.35
DEFAULT_OUTPUT_DIR = Path("hil_logs")
CLI_SYNC_COMMAND = "dirty"
CLI_SYNC_BYTES = b"\ndirty\n"
DIRTY_HEADER = "=== Persistent Config Dirty State ==="
PERSISTENT_CONFIRM_TEXT = "I UNDERSTAND EE871 PERSISTENT WRITES"
PERSISTENT_RUNTIME_CONFIRM_TEXT = "RUN EE871 PERSISTENT WRITES"

RESULT_PASS = "PASS"
RESULT_FAIL = "FAIL"
RESULT_SKIP = "SKIP"
RESULT_OPERATOR = "OPERATOR_REVIEW_REQUIRED"

VERDICT_PASS = "PASS"
VERDICT_FAIL = "FAIL"
VERDICT_OPERATOR = "OPERATOR_REVIEW_REQUIRED"
VERDICT_INCOMPLETE = "INCOMPLETE"

ANSI_RE = re.compile(r"\x1B\[[0-?]*[ -/]*[@-~]")
PROMPT_LINE_RE = re.compile(r"(?m)^>[ \t]*\r?\n")
PROMPT_RE = re.compile(PROMPT_LINE_RE.pattern + r"\Z")
HEADER_RE = re.compile(r"^[ \t]*(=== [^\r\n]+ ===)[ \t]*\r?$", re.MULTILINE)
BOOL_TRUE = {"yes", "true", "1", "on"}
BOOL_FALSE = {"no", "false", "0", "off"}

ROOT = Path(__file__).resolve().parents[1]


@dataclass(frozen=True)
class CommandSpec:
    command: str
    description: str
    group: str = "safe"
    expected_any: tuple[str, ...] = ()
    expected_all: tuple[str, ...] = ()
    expected_status: str | None = None
    validators: tuple[str, ...] = ()
    timeout_s: float | None = None
    send: bool = True
    operator_required: bool = False
    destructive: bool = False
    requires_opt_in: str | None = None
    notes: str = ""
    dynamic: str | None = None
    baseline_target: str | None = None


# Only these typed targets belong to the opted-in maintenance campaign.
MAINTENANCE_TARGETS = {
    "interval": ("measurement_interval_ds", 150, 36000),
    "offset": ("co2_offset_ppm", -32768, 32767),
    "gain": ("co2_gain", 0, 65535),
}


@dataclass
class MaintenanceTarget:
    baseline: int
    expected: int | None = None


@dataclass
class MaintenanceAdmission:
    """One run's admission evidence; ordinary parsed state cannot authorize writes."""

    targets: dict[str, MaintenanceTarget] = field(default_factory=dict)
    clean: bool = False
    application_admitted: bool = False
    failure: str | None = None

    def latch_failure(self, reason: str) -> None:
        if self.failure is None:
            self.failure = reason

    def observe(self, spec: CommandSpec, row: dict[str, Any]) -> None:
        if not spec.group.startswith("maintenance"):
            return
        if row["result"] != RESULT_PASS or row["wait_reason"] != "prompt":
            self.latch_failure(f"{spec.command}: {row['reason'] or 'incomplete response'}")
            return

        parsed = row["parsed"]
        if spec.command == "operation":
            self.application_admitted = parsed.get("maintenance_admission_open") is True
            if not self.application_admitted:
                self.latch_failure("operation: application maintenance admission not open")
        if spec.command in ("dirty", "resync"):
            self.clean = (parsed.get("persistent_config_dirty") is False
                          and parsed.get("resync_needed") is False)
            if not self.clean:
                self.latch_failure(f"{spec.command}: clean diagnostics not established")
        if spec.baseline_target is not None:
            target = spec.baseline_target
            key, minimum, maximum = MAINTENANCE_TARGETS[target]
            value = parsed.get(key)
            if type(value) is not int or not minimum <= value <= maximum:
                self.latch_failure(f"{target}: baseline must be {minimum}..{maximum}")
            else:
                # Later observations/readbacks must never replace the baseline.
                self.targets.setdefault(target, MaintenanceTarget(value))

    def prepare(self, spec: CommandSpec) -> tuple[str | None, str | None]:
        """Resolve and admit one send, consuming its clean diagnostic observation."""
        if not spec.destructive:
            return spec.command, None
        target = spec.command.split()[0]
        evidence = self.targets.get(target)
        if not spec.group.startswith("maintenance") or target not in MAINTENANCE_TARGETS:
            self.latch_failure(f"{spec.command}: unsupported persistent target")
        elif evidence is None:
            self.latch_failure(f"{target}: successful current maintenance baseline missing")
        elif not self.clean:
            self.latch_failure(f"{target}: fresh clean maintenance diagnostics missing")
        elif not self.application_admitted:
            self.latch_failure(f"{target}: fresh application maintenance admission missing")
        if self.failure is not None:
            return None, f"not sent: maintenance admission blocked by {self.failure}"

        if spec.dynamic == "interval_current" and target == "interval":
            value = evidence.baseline
        else:
            match = re.fullmatch(r"(interval|offset|gain) (-?\d+)", spec.command)
            if match is None or spec.dynamic is not None:
                self.latch_failure(f"{spec.command}: invalid persistent command")
                return None, f"not sent: {self.failure}"
            value = int(match.group(2))
        _, minimum, maximum = MAINTENANCE_TARGETS[target]
        if not minimum <= value <= maximum:
            self.latch_failure(f"{target}: requested value must be {minimum}..{maximum}")
            return None, f"not sent: {self.failure}"
        evidence.expected = value
        self.clean = False
        self.application_admitted = False
        return f"{target} {value}", None

    def expected_values(self) -> dict[str, int]:
        """A validation view, separate from the latest observed parsed values."""
        return {f"expected_{MAINTENANCE_TARGETS[target][0]}": evidence.expected
                for target, evidence in self.targets.items() if evidence.expected is not None}


def strip_ansi(text: str) -> str:
    return ANSI_RE.sub("", text)


def iso_timestamp() -> str:
    return datetime.now(timezone.utc).replace(microsecond=0).isoformat().replace("+00:00", "Z")


def decode(data: bytes) -> str:
    return data.decode("utf-8", errors="replace")


def parse_boolish(value: str) -> bool | None:
    lowered = value.strip().lower()
    if lowered in BOOL_TRUE:
        return True
    if lowered in BOOL_FALSE:
        return False
    return None


def last_match(pattern: str, text: str, flags: int = 0) -> re.Match[str] | None:
    matches = list(re.finditer(pattern, text, flags))
    return matches[-1] if matches else None


def header_sections(text: str, header: str) -> list[tuple[int, str]]:
    sections: list[tuple[int, str]] = []
    headers = list(HEADER_RE.finditer(text))
    for index, match in enumerate(headers):
        if match.group(1).lower() == header.lower():
            end = headers[index + 1].start() if index + 1 < len(headers) else len(text)
            sections.append((match.start(), text[match.start():end]))
    return sections


def last_header_section(text: str, header: str) -> str:
    sections = header_sections(text, header)
    return sections[-1][1] if sections else text


def git_value(*args: str, empty_value: str = "unknown") -> str:
    try:
        result = subprocess.run(
            ["git", *args],
            cwd=ROOT,
            check=True,
            capture_output=True,
            text=True,
        )
    except (OSError, subprocess.CalledProcessError):
        return "unknown"
    return result.stdout.strip() or empty_value


def worktree_state() -> str:
    """Three-state worktree summary: clean, dirty, or unknown when git fails."""
    status = git_value("status", "--porcelain", empty_value="")
    if status == "unknown":
        return "unknown"
    return "clean" if not status else "dirty"


def parse_status(text: str) -> dict[str, Any]:
    clean = strip_ansi(text)
    statuses: list[dict[str, Any]] = []
    for match in re.finditer(
        r"^[ \t]*Status:[ \t]*([A-Z][A-Z0-9_]*)[ \t]*\(code=(\d+),[ \t]*detail=(-?\d+)\)",
        clean,
        re.IGNORECASE | re.MULTILINE,
    ):
        statuses.append(
            {
                "name": match.group(1).upper(),
                "code": int(match.group(2)),
                "detail": int(match.group(3)),
            }
        )
    if not statuses:
        return {}
    return {"statuses": statuses, "status": statuses[-1]}


def parse_version(text: str) -> dict[str, Any]:
    clean = strip_ansi(text)
    parsed: dict[str, Any] = {}
    patterns = {
        "firmware_build": r"Example firmware build:\s*([^\r\n]+)",
        "arduino_esp32_version": r"Arduino-ESP32:\s*([^\r\n]+)",
        "esp_idf_version": r"ESP-IDF:\s*([^\r\n]+)",
        "library_version": r"EE871 library version:\s*([^\r\n]+)",
        "library_full": r"EE871 library full:\s*([^\r\n]+)",
        "library_build": r"EE871 library build:\s*([^\r\n]+)",
    }
    for key, pattern in patterns.items():
        match = re.search(pattern, clean, re.IGNORECASE)
        if match:
            parsed[key] = match.group(1).strip()
    match = re.search(r"EE871 library commit:\s*([0-9a-fA-F]+|unknown)(?:\s*\(([^)]+)\))?", clean)
    if match:
        parsed["library_commit"] = match.group(1)
        if match.group(2):
            parsed["library_git_status"] = match.group(2)
    return parsed


def parse_selftest(text: str) -> dict[str, Any]:
    clean = last_header_section(strip_ansi(text), "=== EE871 selftest (safe commands) ===")
    headers = list(re.finditer(r"Selftest result:", clean, re.IGNORECASE))
    if not headers:
        return {}
    latest_line = clean[headers[-1].start():].splitlines()[0].strip()
    match = re.fullmatch(
        r"Selftest result:[ \t]*pass=(\d+)[ \t]+fail=(\d+)[ \t]+skip=(\d+)",
        latest_line,
        re.IGNORECASE,
    )
    if not match:
        return {}
    return {
        "selftest": {
            "pass": int(match.group(1)),
            "fail": int(match.group(2)),
            "skip": int(match.group(3)),
        }
    }


def parse_stress(text: str) -> dict[str, Any]:
    clean = strip_ansi(text)
    parsed: dict[str, Any] = {}
    sections = [(pos, kind, section)
                for kind, header in (("stress", "=== Stress Summary ==="),
                                     ("stress_mix", "=== stress_mix summary ==="))
                for pos, section in header_sections(clean, header)]
    if not sections:
        return parsed
    _, kind, section = max(sections, key=lambda item: item[0])
    # Select the newest block before parsing; an incomplete new result must
    # never inherit counters from an older complete response.
    if kind == "stress":
        total = last_match(r"\bTotal:\s*(\d+)", section)
        success = last_match(r"\bSuccess:\s*(\d+)", section)
        errors = last_match(r"\bErrors:\s*(\d+)", section)
        if total and success and errors:
            parsed["stress"] = {
                "kind": "stress",
                "total": int(total.group(1)),
                "success": int(success.group(1)),
                "errors": int(errors.group(1)),
            }
    else:
        total = last_match(r"\bTotal:\s*ok=(\d+)\s+fail=(\d+)", section, re.IGNORECASE)
        if total:
            ok = int(total.group(1))
            fail = int(total.group(2))
            parsed["stress"] = {
                "kind": "stress_mix",
                "total": ok + fail,
                "success": ok,
                "errors": fail,
            }
    match = last_match(r"Health delta:\s*success\s*\+(\d+),\s*failures\s*\+(\d+)", section, re.IGNORECASE)
    if match:
        parsed["health_delta_success"] = int(match.group(1))
        parsed["health_delta_failures"] = int(match.group(2))
    return parsed


def parse_health(text: str) -> dict[str, Any]:
    clean = strip_ansi(text)
    section = last_header_section(clean, "=== Driver Health ===")
    parsed: dict[str, Any] = {}
    match = last_match(r"\bState:\s*(UNINIT|READY|DEGRADED|OFFLINE)", section, re.IGNORECASE)
    if match:
        parsed["driver_state"] = match.group(1).upper()
    match = last_match(r"\bOnline:\s*(yes|no|true|false|0|1)", section, re.IGNORECASE)
    if match:
        parsed["online"] = parse_boolish(match.group(1))
    match = last_match(r"\bConsecutive failures:\s*(\d+)", section, re.IGNORECASE)
    if match:
        parsed["consecutive_failures"] = int(match.group(1))
    match = last_match(r"\bTotal success:\s*(\d+)", section, re.IGNORECASE)
    if match:
        parsed["total_success"] = int(match.group(1))
    match = last_match(r"\bTotal failures:\s*(\d+)", section, re.IGNORECASE)
    if match:
        parsed["total_failures"] = int(match.group(1))
    match = last_match(r"\bSuccess rate:\s*([0-9]+(?:\.[0-9]+)?)%", section, re.IGNORECASE)
    if match:
        parsed["success_rate_pct"] = float(match.group(1))
    return parsed


def parse_dirty(text: str) -> dict[str, Any]:
    clean = strip_ansi(text)
    parsed: dict[str, Any] = {}
    matches = list(re.finditer(r"^[ \t]*persistentConfigDirty:[ \t]*(yes|no|true|false|0|1)", clean, re.IGNORECASE | re.MULTILINE))
    if matches:
        parsed["persistent_config_dirty"] = parse_boolish(matches[-1].group(1))
    matches = list(re.finditer(
        r"^[ \t]*persistentConfigDirtyError:[ \t]*([A-Z][A-Z0-9_]*)[ \t]*\(code=(\d+),[ \t]*detail=(-?\d+)\)",
        clean,
        re.IGNORECASE | re.MULTILINE,
    ))
    if matches:
        match = matches[-1]
        parsed["persistent_config_dirty_error"] = {
            "name": match.group(1).upper(),
            "code": int(match.group(2)),
            "detail": int(match.group(3)),
        }
    matches = list(re.finditer(r"^[ \t]*persistentConfigDirtyError message:[ \t]*([^\r\n]+)", clean, re.IGNORECASE | re.MULTILINE))
    if matches:
        parsed["persistent_config_dirty_error_message"] = matches[-1].group(1).strip()
    matches = list(re.finditer(r"^[ \t]*resyncNeeded:[ \t]*(yes|no|true|false|0|1)", clean, re.IGNORECASE | re.MULTILINE))
    if matches:
        parsed["resync_needed"] = parse_boolish(matches[-1].group(1))
    return parsed


def parse_measurements(text: str) -> dict[str, Any]:
    clean = strip_ansi(text)
    parsed: dict[str, Any] = {}
    match = last_match(r"\bCO2 avg:\s*(\d+)\s*ppm", clean, re.IGNORECASE)
    if match:
        parsed["co2_avg_ppm"] = int(match.group(1))
    match = last_match(r"\bCO2 fast:\s*(\d+)\s*ppm", clean, re.IGNORECASE)
    if match:
        parsed["co2_fast_ppm"] = int(match.group(1))
    match = last_match(r"^[ \t]*Interval:[ \t]*(\d+)[ \t]*deciseconds", clean, re.IGNORECASE | re.MULTILINE)
    if match:
        parsed["measurement_interval_ds"] = int(match.group(1))
    match = last_match(r"^[ \t]*CO2 offset:[ \t]*(-?\d+)[ \t]*ppm", clean, re.IGNORECASE | re.MULTILINE)
    if match:
        parsed["co2_offset_ppm"] = int(match.group(1))
    match = last_match(r"^[ \t]*CO2 gain:[ \t]*(\d+)", clean, re.IGNORECASE | re.MULTILINE)
    if match:
        parsed["co2_gain"] = int(match.group(1))
    match = last_match(r"\bBus address:\s*(\d+)", clean, re.IGNORECASE)
    if match:
        parsed["device_address"] = int(match.group(1))
    return parsed


def parse_response(command: str, text: str) -> dict[str, Any]:
    parsed: dict[str, Any] = {}
    status_text = resync_records(text)[0] if command == "resync" else text
    parsed.update(parse_status(status_text))
    parsed.update(parse_version(text))
    parsed.update(parse_selftest(text))
    parsed.update(parse_stress(text))
    parsed.update(parse_health(text))
    parsed.update(parse_dirty(diagnostic_section(command, text)))
    parsed.update(parse_measurements(text))
    if command == "operation":
        section = last_header_section(strip_ansi(text), "=== Persistent Operation ===")
        lines = [line.strip() for line in section.splitlines()
                 if line.strip().lower().startswith("maintenance admission:")]
        if len(lines) == 1:
            match = re.fullmatch(r"Maintenance admission:[ \t]+(open|blocked)", lines[0], re.IGNORECASE)
            if match:
                parsed["maintenance_admission_open"] = match.group(1).lower() == "open"
    parsed["command"] = command
    return parsed


def resync_records(text: str) -> tuple[str, str]:
    """Bound the operation status and current diagnostics to their resync records."""
    section = last_header_section(strip_ansi(text), "=== Persistent Config Resync ===")
    parts = re.split(r"(?im)^[ \t]*(Before:|After:)[ \t]*\r?$", section)
    if len(parts) == 5 and parts[1].lower() == "before:" and parts[3].lower() == "after:":
        return parts[2], parts[4]
    return "", ""


def diagnostic_section(command: str, text: str) -> str:
    """Parse and validate dirty fields from the same command-owned section."""
    clean = strip_ansi(text)
    if command == "resync":
        return resync_records(clean)[1]
    header = {
        "dirty": DIRTY_HEADER,
        "drv": "=== Driver Health ===",
    }.get(command)
    return last_header_section(clean, header) if header else clean


def command_count(command: str) -> int | None:
    match = re.search(r"\b(?:stress|stress_mix)\s+(\d+)\b", command)
    return int(match.group(1)) if match else None


def expected_tokens_present(clean: str, spec: CommandSpec) -> bool:
    lowered = clean.lower()
    any_ok = (
        not spec.expected_any
        or any(token.lower() in lowered for token in spec.expected_any)
    )
    all_ok = all(token.lower() in lowered for token in spec.expected_all)
    return any_ok and all_ok


def validate_parsed(
    spec: CommandSpec,
    parsed: dict[str, Any],
    state: dict[str, Any] | None = None,
) -> tuple[list[str], list[str]]:
    failures: list[str] = []
    reviews: list[str] = []
    context = state or {}

    for validator in spec.validators:
        if validator == "version":
            if not parsed.get("library_version"):
                reviews.append("library version not parsed")
        elif validator == "status_ok":
            status = parsed.get("status")
            if not status:
                reviews.append("status line not parsed")
            elif status.get("name") != "OK" or status.get("code") != 0:
                failures.append(f"status is {status.get('name')}")
        elif validator == "status_expected":
            status = parsed.get("status")
            if not status:
                reviews.append("status line not parsed")
            elif not spec.expected_status:
                reviews.append("expected status not configured")
            elif status.get("name") != spec.expected_status:
                failures.append(
                    f"status is {status.get('name')}, expected {spec.expected_status}"
                )
        elif validator == "co2_avg":
            if "co2_avg_ppm" not in parsed:
                reviews.append("CO2 averaged value not parsed")
        elif validator == "selftest":
            data = parsed.get("selftest")
            if not isinstance(data, dict):
                reviews.append("selftest result line not parsed")
            else:
                if data.get("fail", 0) > 0:
                    failures.append(f"selftest fail={data.get('fail')}")
                if data.get("pass", 0) <= 0:
                    reviews.append("selftest pass count is zero or missing")
        elif validator == "stress":
            data = parsed.get("stress")
            expected = command_count(spec.command)
            if not isinstance(data, dict):
                reviews.append("stress summary not parsed")
            else:
                if data.get("errors", 0) > 0:
                    failures.append(f"stress errors={data.get('errors')}")
                if expected is not None and data.get("total") != expected:
                    failures.append(f"stress total {data.get('total')} != requested {expected}")
                if expected is not None and data.get("success") != expected:
                    failures.append(f"stress success {data.get('success')} != requested {expected}")
                if parsed.get("health_delta_failures", 0) > 0:
                    failures.append(f"stress health failures +{parsed.get('health_delta_failures')}")
        elif validator == "health_ready":
            driver_state = parsed.get("driver_state")
            if not driver_state:
                reviews.append("driver state not parsed")
            elif driver_state != "READY":
                failures.append(f"driver state is {driver_state}")
            if "online" not in parsed:
                reviews.append("online flag not parsed")
            elif parsed.get("online") is not True:
                failures.append("driver is not online")
            if "consecutive_failures" not in parsed:
                reviews.append("consecutive failures not parsed")
            elif parsed.get("consecutive_failures") != 0:
                failures.append(f"consecutive failures is {parsed.get('consecutive_failures')}")
        elif validator == "dirty_clean":
            if "persistent_config_dirty" not in parsed:
                reviews.append("persistent dirty flag not parsed")
            elif parsed.get("persistent_config_dirty") is not False:
                failures.append("persistent config is dirty")
            if "resync_needed" not in parsed:
                reviews.append("resync-needed flag not parsed")
            elif parsed.get("resync_needed") is not False:
                failures.append("resync is needed")
        elif validator == "dirty_state":
            if "persistent_config_dirty" not in parsed:
                reviews.append("persistent dirty flag not parsed")
            if "persistent_config_dirty_error" not in parsed:
                reviews.append("persistent dirty error not parsed")
        elif validator == "maintenance_open":
            if parsed.get("maintenance_admission_open") is not True:
                failures.append("application maintenance admission blocked or missing; inspect operation evidence")
        elif validator == "interval_read":
            if "measurement_interval_ds" not in parsed:
                reviews.append("measurement interval not parsed")
        elif validator == "offset_read":
            if "co2_offset_ppm" not in parsed:
                reviews.append("CO2 offset not parsed")
        elif validator == "gain_read":
            if "co2_gain" not in parsed:
                reviews.append("CO2 gain not parsed")
        elif validator == "interval_expected":
            expected = context.get("expected_measurement_interval_ds")
            actual = parsed.get("measurement_interval_ds")
            if not isinstance(expected, int):
                reviews.append("expected measurement interval not recorded")
            elif actual != expected:
                failures.append(f"measurement interval readback {actual} != expected {expected}")
        elif validator == "offset_expected":
            expected = context.get("expected_co2_offset_ppm")
            actual = parsed.get("co2_offset_ppm")
            if not isinstance(expected, int):
                reviews.append("expected CO2 offset not recorded")
            elif actual != expected:
                failures.append(f"CO2 offset readback {actual} != expected {expected}")
        elif validator == "gain_expected":
            expected = context.get("expected_co2_gain")
            actual = parsed.get("co2_gain")
            if not isinstance(expected, int):
                reviews.append("expected CO2 gain not recorded")
            elif actual != expected:
                failures.append(f"CO2 gain readback {actual} != expected {expected}")
        elif validator == "health_faulted":
            driver_state = parsed.get("driver_state")
            consecutive = parsed.get("consecutive_failures")
            online = parsed.get("online")
            if not driver_state:
                reviews.append("driver state not parsed")
            if not isinstance(consecutive, int):
                reviews.append("consecutive failures not parsed")
            if "online" not in parsed:
                reviews.append("online flag not parsed")
            if driver_state == "READY" and consecutive == 0 and online is True:
                failures.append("driver health did not reflect induced fault")
        elif validator == "expected_failure":
            status = parsed.get("status")
            if not status:
                reviews.append("bounded failure status not parsed")
            elif status.get("name") == "OK" and status.get("code") == 0:
                failures.append("command reported OK during operator fault step")
        else:
            reviews.append(f"unknown validator {validator}")

    return failures, reviews


def capture_integrity_errors(command: str, text: str) -> list[str]:
    """Require complete diagnostic records, even when the final prompt survived."""
    clean = diagnostic_section(command, text)
    fields: dict[str, str] = {}
    dirty_fields = {
        "persistentConfigDirty:": r"(?:yes|no|true|false|0|1)",
        "persistentConfigDirtyError:": r"[A-Z][A-Z0-9_]* \(code=\d+, detail=-?\d+\)",
        "persistentConfigDirtyError message:": r".+",
        "resyncNeeded:": r"(?:yes|no|true|false|0|1)",
    }
    if command == "drv":
        fields = {
            "State:": r"(?:UNINIT|READY|DEGRADED|OFFLINE)",
            "Online:": r"(?:yes|no|true|false|0|1)",
            "Consecutive failures:": r"\d+", "Total success:": r"\d+",
            "Total failures:": r"\d+", "Success rate:": r"\d+(?:\.\d+)?%",
            "Last OK:": r"(?:never|\d+ ms ago \(at \d+ ms\))",
            "Last error:": r"(?:never|\d+ ms ago \(at \d+ ms\))",
            **dirty_fields,
        }
        historical_failures = parse_health(clean).get("total_failures", 0)
        if historical_failures or re.search(r"Last error:[ \t]+\d", clean):
            fields.update({"Error code:": r"[A-Z][A-Z0-9_]*", "Error detail:": r"-?\d+"})
        # The example emits message text only when the Status contains it.
        if re.search(r"^[ \t]*Error msg:", clean, re.MULTILINE):
            fields["Error msg:"] = r".+"
    elif command in ("dirty", "resync"):
        fields = dirty_fields
    elif command == "interval":
        fields = {"Interval:": r"\d+ deciseconds(?: \(\d+\.\d s\))?"}
    elif command == "offset":
        fields = {"CO2 offset:": r"-?\d+ ppm"}
    elif command == "gain":
        fields = {"CO2 gain:": r"\d+(?: \(factor=\d+\.\d{4}\))?"}
    elif command in ("co2fast", "co2avg", "read"):
        fields = {"CO2 fast:" if command == "co2fast" else "CO2 avg:": r"\d+ ppm"}
    elif command == "status":
        fields = {"hasCo2Error():": r"(?:YES|NO)"}
    elif re.fullmatch(r"stress(?:_mix)?(?: \d+)?", command):
        mixed = command.startswith("stress_mix")
        clean = last_header_section(clean, "=== stress_mix summary ===" if mixed else "=== Stress Summary ===")
        fields = {"Duration:": r"\d+ ms", "Health delta:": r"success \+\d+, failures \+\d+"}
        if mixed:
            fields["Total:"] = r"ok=\d+[ \t]+fail=\d+ \(\d+(?:\.\d+)?%\)"
        else:
            fields.update({"Total:": r"\d+", "Success:": r"\d+", "Errors:": r"\d+",
                           "Success rate:": r"\d+(?:\.\d+)?%"})
        duration = re.search(r"Duration:[ \t]*(\d+) ms", clean)
        if duration and int(duration.group(1)) > 0:
            fields["Rate:"] = r"\d+(?:\.\d+)? ops/s"
        if mixed:
            for name in ("readStatus", "readCo2Fast", "readCo2Avg", "readGroup",
                         "readSubgroup", "readAvail", "readFw", "readFeatures"):
                fields[name + " "] = r"ok=\d+[ \t]+fail=\d+"

    lines = [line.strip() for line in clean.splitlines()]
    errors = []
    for prefix, value_pattern in fields.items():
        candidates = [line for line in lines if line.lower().startswith(prefix.lower())]
        separator = r"[ \t]*" if prefix.endswith(":") else r"[ \t]+"
        pattern = re.escape(prefix.rstrip()) + separator + value_pattern
        if len(candidates) != 1 or not re.fullmatch(pattern, candidates[0], re.IGNORECASE):
            errors.append("incomplete or duplicate " + prefix.rstrip())
    if command == "status":
        raw_status = [line for line in lines
                      if re.match(r"Status:[ \t]+0x", line, re.IGNORECASE)]
        if len(raw_status) != 1 or not re.fullmatch(
            r"Status:[ \t]+0x[0-9a-f]{2}(?: \(CO2 error\))?", raw_status[0], re.IGNORECASE,
        ):
            errors.append("incomplete or duplicate raw status byte")
        elif not errors:
            status_byte = int(re.search(r"0x([0-9a-f]{2})", raw_status[0], re.IGNORECASE).group(1), 16)
            has_error = next(line for line in lines if line.lower().startswith("hasco2error():")).upper().endswith("YES")
            if bool(status_byte & 0x08) != has_error:
                errors.append("raw CO2 status disagrees with decoded flag")
    if command.startswith("stress_mix") and not errors:
        rows = [re.fullmatch(r"read\w+[ \t]+ok=(\d+)[ \t]+fail=(\d+)", line)
                for line in lines]
        totals = tuple(sum(int(row.group(index)) for row in rows if row) for index in (1, 2))
        aggregate = parse_stress(clean).get("stress", {})
        if totals != (aggregate.get("success"), aggregate.get("errors")):
            errors.append("mixed operation counts disagree with summary")
    return errors


def classify_response(
    spec: CommandSpec,
    text: str,
    timed_out: bool,
    parsed: dict[str, Any],
    state: dict[str, Any] | None = None,
) -> tuple[str, str]:
    if spec.operator_required:
        return RESULT_OPERATOR, "operator evidence required"
    if timed_out:
        return RESULT_FAIL, "timeout"

    clean = strip_ansi(text)
    if not clean.strip():
        return RESULT_OPERATOR, "no serial response captured"

    failures, reviews = validate_parsed(spec, parsed, state)
    if failures:
        return RESULT_FAIL, "; ".join(failures)
    if spec.group.startswith("maintenance"):
        expected_header = {
            "dirty": "=== persistent config dirty state ===",
            "resync": "=== persistent config resync ===",
            "operation": "=== persistent operation ===",
        }.get(spec.command)
        headers = [match.group(1).lower() for match in HEADER_RE.finditer(clean)]
        if headers != ([expected_header] if expected_header else []):
            return RESULT_FAIL, "missing, duplicate or unexpected maintenance response section"
        # Typed commands emit one current status; cache-only diagnostics emit none.
        # Last-match parsing alone could otherwise hide an earlier failure.
        status_lines = [line.strip() for line in clean.splitlines()
                        if line.strip().lower().startswith("status:")]
        if spec.command in ("dirty", "operation"):
            if status_lines:
                return RESULT_FAIL, "unexpected status in maintenance diagnostic response"
        elif len(status_lines) != 1 or not re.fullmatch(
            r"Status:[ \t]+[A-Z][A-Z0-9_]* \(code=\d+, detail=-?\d+\)", status_lines[0], re.IGNORECASE,
        ):
            return RESULT_FAIL, "incomplete or duplicate maintenance status"
        if spec.command in ("dirty", "resync"):
            dirty_error = parsed.get("persistent_config_dirty_error")
            if dirty_error and (dirty_error.get("name") != "OK" or dirty_error.get("code") != 0):
                return RESULT_FAIL, "clean maintenance flags disagree with persistent dirty error"
        if spec.command in MAINTENANCE_TARGETS:
            key, minimum, maximum = MAINTENANCE_TARGETS[spec.command]
            value = parsed.get(key)
            if type(value) is not int or not minimum <= value <= maximum:
                return RESULT_FAIL, f"{spec.command} value must be {minimum}..{maximum}"
    if not expected_tokens_present(clean, spec):
        return RESULT_OPERATOR, "expected output token missing"
    if reviews:
        return RESULT_OPERATOR, "; ".join(reviews)
    # Expected negative commands have no successful measurement payload.
    status = parsed.get("status")
    expected_negative = status and status.get("name") != "OK" and (
        "expected_failure" in spec.validators
        or ("status_expected" in spec.validators and spec.expected_status == status.get("name"))
    )
    if not expected_negative:
        integrity = capture_integrity_errors(spec.command, clean)
        if integrity:
            return RESULT_OPERATOR, "; ".join(integrity)
    return RESULT_PASS, ""


def response_has_completion(command: str, text: str) -> bool:
    clean = strip_ansi(text)
    if not clean.strip():
        return False
    status = parse_status(clean).get("status")
    if status and (status.get("name") != "OK" or status.get("code") != 0):
        return True
    if command.startswith("stress_mix"):
        return "=== stress_mix summary ===" in clean and re.search(r"\bTotal:\s*ok=\d+\s+fail=\d+", clean) is not None
    if command.startswith("stress"):
        return "=== Stress Summary ===" in clean and re.search(r"\bErrors:\s*\d+", clean) is not None
    if command == "selftest":
        return re.search(r"Selftest result:\s*pass=\d+\s+fail=\d+\s+skip=\d+", clean) is not None
    if command == "drv":
        return "=== Driver Health ===" in clean and "persistentConfigDirty" in clean
    if command == "dirty":
        return "persistentConfigDirty" in clean and "resyncNeeded" in clean
    if command == "operation":
        return "=== Persistent Operation ===" in clean and "Maintenance admission:" in clean
    if command == "resync":
        return "=== Persistent Config Resync ===" in clean and "After:" in clean and "resyncNeeded" in clean
    if command == "version":
        return "EE871 library version:" in clean
    if command == "help" or command == "?":
        return "EE871-E2 CLI Help" in clean and "selftest" in clean
    if command == "read":
        return "CO2 avg:" in clean
    if command == "interval":
        return "Interval:" in clean
    if command == "offset":
        return "CO2 offset:" in clean
    if command == "gain":
        return "CO2 gain:" in clean
    if command == "addr":
        return "Bus address:" in clean
    if command in {"probe", "recover"}:
        return "Status:" in clean
    return "Status:" in clean or PROMPT_RE.search(clean) is not None


def prompt_frames(text: str) -> list[str]:
    """Return separate response bodies only when the capture ends at a prompt."""
    parts = PROMPT_LINE_RE.split(strip_ansi(text))
    return parts[:-1] if not parts[-1] else []


def sync_reply_complete(text: str) -> bool:
    """Only the final prompt's own dirty section can establish framing."""
    frames = prompt_frames(text)
    if not frames:
        return False
    headers = list(HEADER_RE.finditer(frames[-1]))
    if not headers or headers[-1].group(1) != DIRTY_HEADER:
        return False
    section = frames[-1][headers[-1].start():]
    # Both CLIs emit only the title and four fields. Extra output could
    # belong to a different command whose prompt survived a lost delimiter.
    lines = [line for line in section.split("\n") if line.strip()]
    return len(lines) == 5 and not capture_integrity_errors(CLI_SYNC_COMMAND, section)


def read_until_ready(
    ser: object,
    timeout_s: float,
    idle_s: float,
    command: str | None = None,
    require_prompt: bool = False,
    *,
    synchronizing: bool = False,
    capture: list[str] | None = None,
) -> tuple[str, str, bool]:
    deadline = time.monotonic() + timeout_s
    last_data_at = time.monotonic()
    data_seen = False
    completion_seen = command is None and not require_prompt
    # A caller-owned buffer keeps the transcript available on disconnect or Ctrl+C.
    chunks = [] if capture is None else capture
    chunks.clear()  # A reused buffer must never contribute to the current reply.

    while time.monotonic() < deadline:
        pending = int(getattr(ser, "in_waiting", 0) or 0)
        data = ser.read(pending or 1)
        if data:
            chunks.append(decode(data))
            data_seen = True
            last_data_at = time.monotonic()
            joined = "".join(chunks)
            if synchronizing:
                if sync_reply_complete(joined):
                    return joined, "prompt", False
                continue
            if command is not None and response_has_completion(command, joined):
                completion_seen = True
            if (
                PROMPT_RE.search(strip_ansi(joined))
                and (command is None or completion_seen)
            ):
                return joined, "prompt", False
            continue
        now = time.monotonic()
        if (
            data_seen
            and completion_seen
            and not require_prompt
            and (now - last_data_at) >= idle_s
        ):
            return "".join(chunks), "completion-idle" if command else "serial-idle", False
        if data_seen and command is None and not require_prompt and (now - last_data_at) >= idle_s:
            return "".join(chunks), "serial-idle", False

    return "".join(chunks), "timeout", True


def synchronize_cli(
    ser: object,
    timeout_s: float,
    idle_s: float = 0.0,
    *,
    capture: list[str] | None = None,
) -> tuple[str, str, bool]:
    """Establish command framing without touching the E2 transport.

    The leading newline terminates any partial command left by a previous host
    session. ``dirty`` is non-empty, so the CLI must answer even though it
    intentionally ignores blank lines. Require the complete named dirty-state
    response and its prompt. The caller decides whether dirty state is allowed.
    """
    if ser.write(CLI_SYNC_BYTES) != len(CLI_SYNC_BYTES):
        raise OSError("short serial write during CLI synchronization")
    return read_until_ready(
        ser,
        timeout_s,
        idle_s,
        require_prompt=True,
        synchronizing=True,
        capture=capture,
    )


def safe_specs() -> list[CommandSpec]:
    return [
        CommandSpec("version", "Print firmware and library version.", expected_any=("EE871 library version:",), validators=("version",)),
        CommandSpec("help", "Capture CLI command surface.", expected_any=("EE871-E2 CLI Help",)),
        CommandSpec("probe", "Probe device without health side effects.", expected_any=("Status:",), validators=("status_ok",)),
        CommandSpec("read", "Read CO2 averaged value.", expected_any=("CO2 avg:",), validators=("status_ok", "co2_avg")),
        CommandSpec("selftest", "Run safe command self-test.", expected_any=("Selftest result:",), validators=("selftest",), timeout_s=60.0),
        CommandSpec("drv", "Capture driver health.", expected_any=("Driver Health",), validators=("health_ready",)),
        CommandSpec("dirty", "Capture persistent dirty-state diagnostics.", expected_any=("persistentConfigDirty",), validators=("dirty_clean",)),
        CommandSpec("stress 50", "Run bounded CO2 read stress.", expected_any=("Stress Summary",), validators=("stress",), timeout_s=90.0),
        CommandSpec("drv", "Capture driver health after stress.", expected_any=("Driver Health",), validators=("health_ready",)),
        CommandSpec("dirty", "Confirm stress did not dirty persistent config.", expected_any=("persistentConfigDirty",), validators=("dirty_clean",)),
    ]


def extended_specs(read_count: int, cycle_count: int) -> list[CommandSpec]:
    specs = [
        CommandSpec("stress 500", "Extended bounded CO2 read stress.", group="extended", expected_any=("Stress Summary",), validators=("stress",), timeout_s=420.0),
    ]
    for _ in range(max(1, read_count)):
        specs.append(CommandSpec("read", "Extended repeated CO2 average read.", group="extended-read-loop", expected_any=("CO2 avg:",), validators=("status_ok", "co2_avg")))
    for _ in range(max(1, cycle_count)):
        specs.extend(
            [
                CommandSpec("probe", "Extended probe/read/selftest loop probe.", group="extended-cycle", expected_any=("Status:",), validators=("status_ok",)),
                CommandSpec("read", "Extended probe/read/selftest loop read.", group="extended-cycle", expected_any=("CO2 avg:",), validators=("status_ok", "co2_avg")),
                CommandSpec("selftest", "Extended probe/read/selftest loop selftest.", group="extended-cycle", expected_any=("Selftest result:",), validators=("selftest",), timeout_s=60.0),
            ]
        )
    specs.extend(
        [
            CommandSpec("recover", "Recover after extended safe sequence.", group="extended", expected_any=("Status:",), validators=("status_ok",), timeout_s=45.0),
            CommandSpec("drv", "Capture driver health after extended recovery.", group="extended", expected_any=("Driver Health",), validators=("health_ready",)),
            CommandSpec("dirty", "Capture dirty state after extended sequence.", group="extended", expected_any=("persistentConfigDirty",), validators=("dirty_clean",)),
        ]
    )
    return specs


def niche_specs() -> list[CommandSpec]:
    """Safe, fixed coverage for identity, guards, bus diagnostics, and tracing."""
    ok = ("status_ok",)
    return [
        CommandSpec("id", "Verify EE871 identity and CO2 capability bits.", group="niche-identity", expected_all=("Status: OK", "Group=0x0367", "Subgroup=0x09", "Available=0x08"), validators=ok),
        CommandSpec("status", "Read the sensor status byte.", group="niche-identity", expected_all=("Status: OK", "hasCo2Error(): NO"), validators=ok),
        CommandSpec("co2fast", "Read MV3 fast CO2.", group="niche-identity", expected_any=("CO2 fast:",), validators=ok),
        CommandSpec("co2avg", "Read MV4 averaged CO2.", group="niche-identity", expected_any=("CO2 avg:",), validators=ok),
        CommandSpec("error", "Read the supported CO2 error-code register.", group="niche-identity", expected_any=("Error code:",), validators=ok),
        CommandSpec("fw", "Read sensor firmware version.", group="niche-identity", expected_any=("Firmware:",), validators=ok),
        CommandSpec("e2spec", "Read E2 specification version.", group="niche-identity", expected_any=("E2 spec version:",), validators=ok),
        CommandSpec("features", "Read and decode feature flags.", group="niche-identity", expected_all=("Status: OK", "Operating functions", "Mode support", "Special features"), validators=ok),
        CommandSpec("caps", "Print cached capability booleans.", group="niche-identity", expected_all=("Capabilities", "hasGlobalInterval:", "hasAutoAdjust:")),
        CommandSpec("serial", "Read the fixed-size sensor serial number.", group="niche-identity", expected_all=("Status: OK", "Serial:", "Hex:"), validators=ok),
        CommandSpec("partname", "Read the fixed-size sensor part name.", group="niche-identity", expected_all=("Status: OK", "Part name:"), validators=ok),
        CommandSpec("addr", "Read the current E2 address.", group="niche-config", expected_any=("Bus address:",), validators=ok),
        CommandSpec("interval", "Read the global measurement interval.", group="niche-config", expected_any=("Interval:",), validators=("status_ok", "interval_read")),
        CommandSpec("factor", "Read the CO2 interval-factor register.", group="niche-config", expected_any=("CO2 interval factor:",), validators=ok),
        CommandSpec("filter", "Read the CO2 filter register.", group="niche-config", expected_any=("CO2 filter:",), validators=ok),
        CommandSpec("mode", "Reject an operating-mode read when capability bits say it is unsupported.", group="niche-guards", expected_any=("Status:",), expected_status="NOT_SUPPORTED", validators=("status_expected",)),
        CommandSpec("addr 8", "Reject an out-of-range address before any persistent write.", group="niche-guards", expected_any=("Status:",), expected_status="OUT_OF_RANGE", validators=("status_expected",)),
        CommandSpec("interval 149", "Reject a below-minimum interval before any persistent write.", group="niche-guards", expected_any=("Status:",), expected_status="OUT_OF_RANGE", validators=("status_expected",)),
        CommandSpec("interval 36001", "Reject an above-maximum interval before any persistent write.", group="niche-guards", expected_any=("Status:",), expected_status="OUT_OF_RANGE", validators=("status_expected",)),
        CommandSpec("mode 4", "Reject invalid operating-mode bits before any persistent write.", group="niche-guards", expected_any=("Status:",), expected_status="OUT_OF_RANGE", validators=("status_expected",)),
        CommandSpec("drv", "Confirm rejected parameters did not degrade transport health.", group="niche-guards", expected_any=("Driver Health",), validators=("health_ready",)),
        CommandSpec("dirty", "Confirm rejected parameters did not dirty persistent state.", group="niche-guards", expected_any=("persistentConfigDirty",), validators=("dirty_clean",)),
        CommandSpec("buscheck", "Verify both E2 lines are idle.", group="niche-bus", expected_all=("Status: OK", "Bus is idle (both lines high)"), validators=ok),
        CommandSpec("levels", "Read physical E2 line levels.", group="niche-bus", expected_all=("SCL: HIGH (idle)", "SDA: HIGH (idle)", "Bus idle (both HIGH)")),
        CommandSpec("clocktest", "Drive and sample ten bounded clock pulses.", group="niche-bus", expected_all=("Results: 10/10 LOW ok, 10/10 HIGH ok",)),
        CommandSpec("scan", "Scan all eight E2 addresses through production identity/status validation.", group="niche-bus", expected_all=("Address 0:", "FOUND compatible EE871", "Found 1 device(s)"), timeout_s=45.0),
        CommandSpec("timing", "Characterize the fixed in-spec diagnostic timing set.", group="niche-bus", expected_all=("Timing Discovery", "identity + PEC validated", "timing(s) worked"), timeout_s=45.0),
        CommandSpec("libtest", "Exercise nine identity, status, and CO2 control-byte reads.", group="niche-bus", expected_all=("Library Command Test", "Passed: 9/9"), timeout_s=45.0),
        CommandSpec("diag", "Run the full GPIO/E2 diagnostic sequence.", group="niche-bus", expected_all=("FULL E2 BUS DIAGNOSTICS", "Bus idle (both HIGH)", "Results: 5/5 LOW ok, 5/5 HIGH ok", "Found 1 device(s)", "DIAGNOSTICS COMPLETE"), timeout_s=90.0),
        CommandSpec("trace clear", "Clear the fixed-capacity bus trace.", group="niche-trace", expected_any=("Bus trace cleared",)),
        CommandSpec("verbose 1", "Enable buffered bus tracing.", group="niche-trace", expected_any=("Verbose mode: ON",)),
        CommandSpec("status", "Generate a traced E2 transaction.", group="niche-trace", expected_all=("Status: OK", "hasCo2Error(): NO"), validators=ok),
        CommandSpec("trace stats", "Verify the trace drained without drops.", group="niche-trace", expected_all=("Bus Trace", "Pending: 0", "Dropped: 0", "Capacity: 512")),
        CommandSpec("verbose 0", "Disable buffered bus tracing.", group="niche-trace", expected_any=("Verbose mode: OFF",)),
        CommandSpec("sniff", "Enable the protocol sniffer.", group="niche-trace", expected_any=("[SNIFF] ON",)),
        CommandSpec("status", "Generate a transaction for the protocol sniffer.", group="niche-trace", expected_all=("Status: OK", "hasCo2Error(): NO"), validators=ok),
        CommandSpec("sniff", "Disable the protocol sniffer and report captured edges.", group="niche-trace", expected_any=("[SNIFF] OFF",)),
        CommandSpec("stress_mix 500", "Run 500 mixed safe protocol reads.", group="niche-stress", expected_any=("stress_mix summary",), validators=("stress",), timeout_s=420.0),
        CommandSpec("drv", "Confirm READY health after niche coverage.", group="niche-final", expected_any=("Driver Health",), validators=("health_ready",)),
        CommandSpec("dirty", "Confirm clean persistent state after niche coverage.", group="niche-final", expected_any=("persistentConfigDirty",), validators=("dirty_clean",)),
    ]


def maintenance_specs(args: argparse.Namespace) -> list[CommandSpec]:
    specs = [
        CommandSpec("dirty", "Confirm clean dirty state before persistent writes.", group="maintenance", expected_any=("persistentConfigDirty",), validators=("dirty_clean",), requires_opt_in="--include-persistent-writes"),
        CommandSpec("interval", "Read measurement interval before write.", group="maintenance", expected_any=("Interval:",), validators=("status_ok", "interval_read"), requires_opt_in="--include-persistent-writes", baseline_target="interval"),
    ]
    if args.maintenance_interval is None:
        specs.append(
            CommandSpec(
                "interval <current>",
                "Rewrite the currently reported measurement interval.",
                group="maintenance",
                expected_any=("Status:",),
                validators=("status_ok",),
                destructive=True,
                requires_opt_in="--include-persistent-writes --confirm-persistent-writes",
                dynamic="interval_current",
                notes="Uses the successful current maintenance baseline, not cached observations.",
            )
        )
    else:
        specs.append(
            CommandSpec(
                f"interval {args.maintenance_interval}",
                "Write requested measurement interval.",
                group="maintenance",
                expected_any=("Status:",),
                validators=("status_ok",),
                destructive=True,
                requires_opt_in="--include-persistent-writes --confirm-persistent-writes",
            )
        )
    specs.extend(
        [
            CommandSpec("interval", "Read measurement interval after write.", group="maintenance", expected_any=("Interval:",), validators=("status_ok", "interval_read", "interval_expected"), requires_opt_in="--include-persistent-writes"),
            CommandSpec("dirty", "Capture dirty state after interval write.", group="maintenance", expected_any=("persistentConfigDirty",), validators=("dirty_clean",), requires_opt_in="--include-persistent-writes"),
            CommandSpec("resync", "Run explicit persistent config resync.", group="maintenance", expected_any=("Persistent Config Resync",), validators=("status_ok", "dirty_clean"), timeout_s=45.0, requires_opt_in="--include-persistent-writes"),
            CommandSpec("dirty", "Capture dirty state after resync.", group="maintenance", expected_any=("persistentConfigDirty",), validators=("dirty_clean",), requires_opt_in="--include-persistent-writes"),
        ]
    )
    if args.write_co2_offset is not None:
        specs.extend(
            [
                CommandSpec("offset", "Read CO2 offset before write.", group="maintenance-calibration", expected_any=("CO2 offset:",), validators=("status_ok", "offset_read"), requires_opt_in="--include-persistent-writes", baseline_target="offset"),
                CommandSpec(f"offset {args.write_co2_offset}", "Write persistent CO2 offset.", group="maintenance-calibration", expected_any=("Status:",), validators=("status_ok",), destructive=True, requires_opt_in="--include-persistent-writes --confirm-persistent-writes"),
                CommandSpec("offset", "Read CO2 offset after write.", group="maintenance-calibration", expected_any=("CO2 offset:",), validators=("status_ok", "offset_read", "offset_expected"), requires_opt_in="--include-persistent-writes"),
                CommandSpec("dirty", "Capture dirty state after CO2 offset write.", group="maintenance-calibration", expected_any=("persistentConfigDirty",), validators=("dirty_clean",), requires_opt_in="--include-persistent-writes"),
            ]
        )
    if args.write_co2_gain is not None:
        specs.extend(
            [
                CommandSpec("gain", "Read CO2 gain before write.", group="maintenance-calibration", expected_any=("CO2 gain:",), validators=("status_ok", "gain_read"), requires_opt_in="--include-persistent-writes", baseline_target="gain"),
                CommandSpec(f"gain {args.write_co2_gain}", "Write persistent CO2 gain.", group="maintenance-calibration", expected_any=("Status:",), validators=("status_ok",), destructive=True, requires_opt_in="--include-persistent-writes --confirm-persistent-writes"),
                CommandSpec("gain", "Read CO2 gain after write.", group="maintenance-calibration", expected_any=("CO2 gain:",), validators=("status_ok", "gain_read", "gain_expected"), requires_opt_in="--include-persistent-writes"),
                CommandSpec("dirty", "Capture dirty state after CO2 gain write.", group="maintenance-calibration", expected_any=("persistentConfigDirty",), validators=("dirty_clean",), requires_opt_in="--include-persistent-writes"),
            ]
        )
    plan = []
    for spec in specs:
        if spec.destructive:
            plan.append(CommandSpec(
                "operation", "Check cache-only application admission immediately before write.",
                group=spec.group, expected_any=("Maintenance admission:",),
                validators=("maintenance_open",), requires_opt_in="--include-persistent-writes",
            ))
        plan.append(spec)
    return plan


def operator_fault_specs(args: argparse.Namespace) -> list[CommandSpec]:
    specs: list[CommandSpec] = []
    if args.include_unplug_replug:
        specs.extend(
            [
                CommandSpec("operator: unplug EE871", "Operator disconnects EE871 power or E2 lines.", group="fault-unplug", send=False, operator_required=True, requires_opt_in="--include-unplug-replug"),
                CommandSpec("read", "Expect bounded read failure while unplugged.", group="fault-unplug", expected_any=("Status:",), validators=("expected_failure",), timeout_s=30.0, requires_opt_in="--include-unplug-replug"),
                CommandSpec("drv", "Capture health after unplug failure.", group="fault-unplug", expected_any=("Driver Health",), validators=("health_faulted", "dirty_state"), requires_opt_in="--include-unplug-replug"),
                CommandSpec("operator: replug EE871", "Operator reconnects EE871 and waits for lines to idle.", group="fault-unplug", send=False, operator_required=True, requires_opt_in="--include-unplug-replug"),
                CommandSpec("recover", "Recover after replug.", group="fault-unplug", expected_any=("Status:",), validators=("status_ok",), timeout_s=45.0, requires_opt_in="--include-unplug-replug"),
                CommandSpec("drv", "Capture health after replug recovery.", group="fault-unplug", expected_any=("Driver Health",), validators=("health_ready",), requires_opt_in="--include-unplug-replug"),
            ]
        )
    if args.include_stuck_line:
        specs.extend(
            [
                CommandSpec("operator: apply stuck E2 line", "Operator applies a safe SCL/SDA stuck-line fault jig.", group="fault-stuck-line", send=False, operator_required=True, requires_opt_in="--include-stuck-line"),
                CommandSpec("buscheck", "Capture bounded bus-idle failure while line is stuck.", group="fault-stuck-line", expected_any=("Status:",), validators=("expected_failure",), timeout_s=30.0, requires_opt_in="--include-stuck-line"),
                CommandSpec("operator: release stuck E2 line", "Operator removes the stuck-line fault and confirms pull-ups recover.", group="fault-stuck-line", send=False, operator_required=True, requires_opt_in="--include-stuck-line"),
                CommandSpec("recover", "Recover after stuck-line fault.", group="fault-stuck-line", expected_any=("Status:",), validators=("status_ok",), timeout_s=45.0, requires_opt_in="--include-stuck-line"),
                CommandSpec("drv", "Capture health after stuck-line recovery.", group="fault-stuck-line", expected_any=("Driver Health",), validators=("health_ready",), requires_opt_in="--include-stuck-line"),
            ]
        )
    if args.include_power_cycle:
        specs.extend(
            [
                CommandSpec("operator: power-cycle target", "Operator power-cycles the EE871 and controller if required.", group="fault-power-cycle", send=False, operator_required=True, requires_opt_in="--include-power-cycle"),
                CommandSpec("version", "Capture firmware identity after power cycle.", group="fault-power-cycle", expected_any=("EE871 library version:",), validators=("version",), timeout_s=30.0, requires_opt_in="--include-power-cycle"),
                CommandSpec("drv", "Capture driver health after power cycle.", group="fault-power-cycle", expected_any=("Driver Health",), validators=("health_ready",), requires_opt_in="--include-power-cycle"),
                CommandSpec("dirty", "Capture dirty state after power cycle.", group="fault-power-cycle", expected_any=("persistentConfigDirty",), validators=("dirty_clean",), requires_opt_in="--include-power-cycle"),
            ]
        )
    return specs


def build_plan(args: argparse.Namespace) -> list[CommandSpec]:
    specs = safe_specs()
    if args.include_extended:
        specs.extend(extended_specs(args.read_loop_count, args.cycle_loop_count))
    if args.include_niche:
        specs.extend(niche_specs())
    if args.include_persistent_writes:
        specs.extend(maintenance_specs(args))
    specs.extend(operator_fault_specs(args))
    return specs


def confirm_persistent_runtime(args: argparse.Namespace) -> None:
    if not args.include_persistent_writes or args.dry_run:
        return
    print()
    print("Persistent EE871 writes may change sensor configuration across power cycles.")
    print("Run them only on a bench sensor where the original values have been recorded.")
    answer = input(f"Type '{PERSISTENT_RUNTIME_CONFIRM_TEXT}' to continue: ").strip()
    if answer != PERSISTENT_RUNTIME_CONFIRM_TEXT:
        print("Persistent-write confirmation was not provided.", file=sys.stderr)
        raise SystemExit(2)


def result_row(
    spec: CommandSpec,
    command: str,
    result: str,
    reason: str,
    elapsed_s: float,
    raw: str,
    wait_reason: str,
    parsed: dict[str, Any],
) -> dict[str, Any]:
    if spec.destructive and wait_reason in ("exception", "aborted", "timeout"):
        reason += " (persistent write outcome uncertain)"
    return {
        "command": command,
        "planned_command": spec.command,
        "description": spec.description,
        "group": spec.group,
        "result": result,
        "reason": reason,
        "elapsed_s": round(elapsed_s, 3),
        "wait_reason": wait_reason,
        "destructive": spec.destructive,
        "operator_required": spec.operator_required,
        "requires_opt_in": spec.requires_opt_in,
        "notes": spec.notes,
        "parsed": parsed,
        "raw": raw,
        "clean_excerpt": strip_ansi(raw)[-1600:],
    }


def dry_run_row(spec: CommandSpec) -> dict[str, Any]:
    if spec.operator_required:
        return result_row(spec, spec.command, RESULT_OPERATOR, "operator evidence required; dry-run did not execute", 0.0, "", "dry-run", {})
    return result_row(spec, spec.command, RESULT_SKIP, "dry-run did not execute serial command", 0.0, "", "dry-run", {})


def run_operator_step(spec: CommandSpec) -> dict[str, Any]:
    print()
    print(f"Operator step: {spec.description}")
    print("Type 'done' after performing the step, 'skip' to skip it, or 'abort' to stop.")
    try:
        answer = input("operator> ").strip().lower()
    except EOFError:
        answer = ""
    if answer == "abort":
        raise KeyboardInterrupt("operator aborted HIL run")
    if answer == "skip":
        return result_row(spec, spec.command, RESULT_SKIP, "operator skipped step", 0.0, "", "operator", {})
    if answer != "done":
        return result_row(spec, spec.command, RESULT_OPERATOR, "operator did not confirm step", 0.0, "", "operator", {})
    return result_row(spec, spec.command, RESULT_OPERATOR, "operator reported step done; external evidence required", 0.0, "", "operator", {})


def run_serial_command(
    ser: object,
    spec: CommandSpec,
    command: str,
    args: argparse.Namespace,
    state: dict[str, Any],
    *,
    capture: list[str] | None = None,
) -> dict[str, Any]:
    timeout_s = spec.timeout_s if spec.timeout_s is not None else args.command_timeout
    start = time.monotonic()
    payload = (command + "\n").encode("utf-8")
    if ser.write(payload) != len(payload):
        raise OSError("short serial command write")
    response, wait_reason, timed_out = read_until_ready(
        ser,
        timeout_s,
        args.idle,
        command,
        require_prompt=True,
        capture=capture,
    )
    elapsed = time.monotonic() - start
    if wait_reason == "prompt" and args.idle > 0:
        time.sleep(args.idle)
    parsed = parse_response(command, response)
    result, reason = classify_response(spec, response, timed_out, parsed, state)
    return result_row(spec, command, result, reason, elapsed, response, wait_reason, parsed)


def update_state(state: dict[str, Any], row: dict[str, Any]) -> None:
    parsed = row.get("parsed") or {}
    for key in (
        "firmware_build",
        "arduino_esp32_version",
        "esp_idf_version",
        "library_version",
        "library_full",
        "library_build",
        "library_commit",
        "library_git_status",
        "driver_state",
        "online",
        "consecutive_failures",
        "total_success",
        "total_failures",
        "persistent_config_dirty",
        "resync_needed",
        "measurement_interval_ds",
        "co2_offset_ppm",
        "co2_gain",
        "device_address",
    ):
        if key in parsed:
            state[key] = parsed[key]
    if "selftest" in parsed:
        state["last_selftest"] = parsed["selftest"]
    if "stress" in parsed:
        state["last_stress"] = parsed["stress"]


def verdict(results: list[dict[str, Any]], dry_run: bool) -> str:
    if dry_run:
        return VERDICT_INCOMPLETE
    if not results:
        return VERDICT_INCOMPLETE
    values = {row.get("result") for row in results}
    if RESULT_FAIL in values:
        return VERDICT_FAIL
    if RESULT_OPERATOR in values:
        return VERDICT_OPERATOR
    if RESULT_SKIP in values:
        return VERDICT_INCOMPLETE
    return VERDICT_PASS if values == {RESULT_PASS} else VERDICT_INCOMPLETE


def exit_code_for_verdict(final: str) -> int:
    if final == VERDICT_PASS:
        return 0
    if final == VERDICT_FAIL:
        return 1
    if final == VERDICT_OPERATOR:
        return 2
    return 3


def counts(results: list[dict[str, Any]]) -> dict[str, int]:
    out = {RESULT_PASS: 0, RESULT_FAIL: 0, RESULT_SKIP: 0, RESULT_OPERATOR: 0}
    for row in results:
        result = str(row.get("result", ""))
        out[result] = out.get(result, 0) + 1
    return out


def make_log_dir(output_dir: Path) -> Path:
    stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    candidate = output_dir / f"ee871_{stamp}"
    suffix = 1
    while candidate.exists():
        suffix += 1
        candidate = output_dir / f"ee871_{stamp}_{suffix}"
    candidate.mkdir(parents=True)
    return candidate


def metadata(
    args: argparse.Namespace,
    log_dir: Path,
    git_status: str,
    git_branch: str,
    git_commit: str,
) -> dict[str, Any]:
    return {
        "tool": "ee871_hil_runner.py",
        "tool_version": SCRIPT_VERSION,
        "timestamp_utc": iso_timestamp(),
        "port": args.port or "<dry-run>",
        "baud": args.baud,
        "timeout_s": args.timeout,
        "command_timeout_s": args.command_timeout,
        "idle_s": args.idle,
        "output_dir": str(log_dir),
        "dry_run": bool(args.dry_run),
        "board": args.board,
        "target_name": args.target_name,
        "operator": args.operator,
        "expected_device_address": args.device_address,
        "git_branch": git_branch,
        "git_commit": git_commit,
        "git_worktree": "unknown" if git_status == "unknown" else ("clean" if not git_status else "dirty"),
    }


def write_transcript(path: Path, meta: dict[str, Any], initial_output: str, results: list[dict[str, Any]]) -> None:
    with path.open("w", encoding="utf-8", newline="\n") as fh:
        fh.write("EE871-E2 serial HIL transcript\n")
        for key in ("timestamp_utc", "port", "baud", "dry_run", "git_branch", "git_commit", "git_worktree"):
            fh.write(f"{key}={meta.get(key)}\n")
        fh.write("\n")
        if initial_output:
            fh.write("=== initial serial output ===\n")
            fh.write(initial_output)
            if not initial_output.endswith("\n"):
                fh.write("\n")
            fh.write("\n")
        for idx, row in enumerate(results, 1):
            fh.write(f"=== command {idx}: {row['command']} ===\n")
            fh.write(f"result={row['result']} reason={row['reason']} elapsed_s={row['elapsed_s']} wait={row['wait_reason']}\n")
            raw = row.get("raw") or ""
            fh.write(raw)
            if raw and not raw.endswith("\n"):
                fh.write("\n")
            fh.write("\n")


def write_summary_json(
    path: Path,
    meta: dict[str, Any],
    results: list[dict[str, Any]],
    final: str,
    state: dict[str, Any],
    initial_output: str,
    aggregate_counts: dict[str, int],
) -> None:
    def compact_summary_row(row: dict[str, Any]) -> dict[str, Any]:
        compact = {
            key: row[key]
            for key in (
                "command",
                "group",
                "result",
                "elapsed_s",
                "wait_reason",
            )
            if key in row
        }
        if row.get("planned_command") != row.get("command"):
            compact["planned_command"] = row.get("planned_command")
        for key in ("reason", "requires_opt_in", "notes"):
            if row.get(key):
                compact[key] = row[key]
        for key in ("destructive", "operator_required"):
            if row.get(key):
                compact[key] = True
        if row.get("result") != RESULT_PASS:
            if row.get("parsed"):
                compact["parsed"] = row["parsed"]
        if row.get("result") != RESULT_PASS and row.get("clean_excerpt"):
            compact["failure_excerpt"] = row["clean_excerpt"]
        return compact

    payload = {
        "metadata": meta,
        "final_verdict": final,
        "counts": aggregate_counts,
        "parsed_state": state,
        "initial_serial_output_present": bool(initial_output.strip()),
        "claim_boundary": (
            "PASS is limited to the selected automated serial EE871 CLI command groups. "
            "It does not prove CO2 accuracy, warm-up suitability, persistent-write safety, "
            "fault tolerance, long-soak stability, calibration validity, or production readiness."
        ),
        "commands": [compact_summary_row(row) for row in results],
    }
    path.write_text(json.dumps(payload, indent=2), encoding="utf-8")


def write_summary_md(
    path: Path,
    meta: dict[str, Any],
    results: list[dict[str, Any]],
    final: str,
    state: dict[str, Any],
    aggregate_counts: dict[str, int],
) -> None:
    with path.open("w", encoding="utf-8", newline="\n") as fh:
        fh.write("# EE871-E2 HIL Summary\n\n")
        fh.write(f"Final verdict: `{final}`\n\n")
        fh.write("PASS is limited to the selected automated serial EE871 CLI command groups. It does not prove CO2 accuracy, warm-up suitability, persistent-write safety, fault tolerance, long-soak stability, calibration validity, or production readiness.\n\n")
        fh.write("## Run Metadata\n\n")
        for key in ("timestamp_utc", "port", "baud", "dry_run", "board", "target_name", "operator", "expected_device_address", "git_branch", "git_commit", "git_worktree"):
            fh.write(f"- {key}: `{meta.get(key)}`\n")
        fh.write("\n## Counts\n\n")
        for key in (RESULT_PASS, RESULT_FAIL, RESULT_SKIP, RESULT_OPERATOR):
            fh.write(f"- {key}: `{aggregate_counts.get(key, 0)}`\n")
        fh.write("\n## Parsed State\n\n")
        fh.write("```json\n")
        fh.write(json.dumps(state, indent=2))
        fh.write("\n```\n\n")
        fh.write("## Commands\n\n")
        fh.write("| # | Command | Group | Result | Elapsed s | Reason |\n")
        fh.write("| --- | --- | --- | --- | --- | --- |\n")
        for idx, row in enumerate(results, 1):
            reason = str(row.get("reason", "")).replace("|", "\\|")
            fh.write(
                f"| {idx} | `{row.get('command')}` | `{row.get('group')}` | `{row.get('result')}` | `{row.get('elapsed_s')}` | {reason} |\n"
            )
        fh.write("\n## Artifacts\n\n")
        fh.write("- `serial_transcript.txt`\n")
        fh.write("- `summary.json`\n")
        fh.write("- `summary.md`\n")


def open_serial(args: argparse.Namespace) -> object:
    try:
        import serial  # type: ignore
    except ImportError as exc:
        message = "pyserial is required for real serial HIL runs. Install it with: python -m pip install pyserial"
        print(message, file=sys.stderr)
        raise ImportError(f"{message} ({exc})") from exc
    ser = serial.Serial()
    try:
        ser.dtr = False
        ser.rts = False
    except (AttributeError, OSError):
        pass
    ser.port = args.port
    ser.baudrate = args.baud
    ser.timeout = 0.05
    ser.write_timeout = 2.0
    ser.open()
    return ser


def parse_args(argv: list[str]) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", help="Serial port, for example COM5 or /dev/ttyUSB0.")
    parser.add_argument("--baud", type=int, default=DEFAULT_BAUD)
    parser.add_argument("--timeout", type=float, default=DEFAULT_TIMEOUT_S, help="Initial CLI synchronization timeout in seconds.")
    parser.add_argument("--command-timeout", type=float, default=DEFAULT_COMMAND_TIMEOUT_S)
    parser.add_argument("--idle", type=float, default=DEFAULT_IDLE_S, help="Settle delay after a complete CLI prompt before sending the next command.")
    parser.add_argument("--output-dir", type=Path, default=DEFAULT_OUTPUT_DIR)
    parser.add_argument("--address", "--device-address", dest="device_address", default="0", help="Expected E2 device address metadata. This does not retarget firmware.")
    parser.add_argument("--dry-run", action="store_true")
    parser.add_argument("--include-extended", "--extended-safe", dest="include_extended", action="store_true")
    parser.add_argument("--include-niche", action="store_true", help="Run safe identity, guard, bus-diagnostic, trace, and mixed-stress coverage.")
    parser.add_argument("--read-loop-count", type=int, default=10)
    parser.add_argument("--cycle-loop-count", type=int, default=3)
    parser.add_argument("--include-persistent-writes", action="store_true")
    parser.add_argument(
        "--confirm-persistent-writes",
        nargs="?",
        const=PERSISTENT_CONFIRM_TEXT,
        default="",
        help=(
            "Required with --include-persistent-writes. May be passed as a flag; "
            f"an explicit value must match {PERSISTENT_CONFIRM_TEXT!r}."
        ),
    )
    parser.add_argument("--maintenance-interval", type=int, help="Measurement interval deciseconds to write; defaults to rewriting the parsed current value.")
    parser.add_argument("--write-co2-offset", type=int, help="Optional persistent CO2 offset write value. Requires persistent-write flags.")
    parser.add_argument("--write-co2-gain", type=int, help="Optional persistent CO2 gain write value. Requires persistent-write flags.")
    parser.add_argument("--include-unplug-replug", action="store_true")
    parser.add_argument("--include-stuck-line", action="store_true")
    parser.add_argument("--include-power-cycle", action="store_true")
    parser.add_argument("--board", default="unspecified")
    parser.add_argument("--target-name", default="unspecified")
    parser.add_argument("--operator", default="unspecified")
    args = parser.parse_args(argv)

    if not args.dry_run and not args.port:
        parser.error("--port is required unless --dry-run is used")
    if args.include_persistent_writes and args.confirm_persistent_writes != PERSISTENT_CONFIRM_TEXT:
        parser.error(
            "--include-persistent-writes requires "
            f"--confirm-persistent-writes {PERSISTENT_CONFIRM_TEXT!r}"
        )
    if (args.maintenance_interval is not None or args.write_co2_offset is not None or args.write_co2_gain is not None) and not (
        args.include_persistent_writes and args.confirm_persistent_writes
    ):
        parser.error("persistent write values require --include-persistent-writes --confirm-persistent-writes")
    if args.maintenance_interval is not None and not (150 <= args.maintenance_interval <= 36000):
        parser.error("--maintenance-interval must be 150..36000 deciseconds")
    if args.write_co2_offset is not None and not (-32768 <= args.write_co2_offset <= 32767):
        parser.error("--write-co2-offset must be -32768..32767")
    if args.write_co2_gain is not None and not (0 <= args.write_co2_gain <= 65535):
        parser.error("--write-co2-gain must be 0..65535")
    try:
        args.device_address = int(str(args.device_address), 0)
    except ValueError:
        parser.error("--address/--device-address must be an integer")
    if not (0 <= args.device_address <= 7):
        parser.error("--address/--device-address must be 0..7")
    return args


def serial_interruption(
    phase: str,
    error: OSError | ValueError | ImportError | KeyboardInterrupt,
    started: float,
    spec: CommandSpec | None = None,
    command: str | None = None,
    raw: str = "",
) -> dict[str, Any]:
    if spec is None:
        spec = CommandSpec(f"serial-{phase}", f"Serial {phase} failed.", group="runner")
    if isinstance(error, KeyboardInterrupt):
        result, wait = RESULT_SKIP, "aborted"
        reason = str(error) or "operator aborted"
    else:
        result, wait = RESULT_FAIL, "exception"
        reason = f"serial {phase} {type(error).__name__}: {error}"
    return result_row(spec, command or spec.command, result, reason,
                      time.monotonic() - started, raw, wait, {})


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv or sys.argv[1:])
    confirm_persistent_runtime(args)
    plan = build_plan(args)
    git_status = git_value("status", "--short", empty_value="")
    git_branch = git_value("branch", "--show-current")
    git_commit = git_value("rev-parse", "--short=12", "HEAD")
    log_dir = make_log_dir(args.output_dir)
    meta = metadata(args, log_dir, git_status, git_branch, git_commit)
    results: list[dict[str, Any]] = []
    state: dict[str, Any] = {}
    admission = MaintenanceAdmission()
    initial_output = ""
    ser = None
    synchronized = False

    try:
        if args.dry_run:
            for spec in plan:
                row = dry_run_row(spec)
                results.append(row)
                update_state(state, row)
        else:
            started = time.monotonic()
            try:
                ser = open_serial(args)
            except (OSError, ValueError, ImportError) as exc:
                results.append(serial_interruption("open", exc, started))

        if ser is not None:
            started = time.monotonic()
            capture: list[str] = []
            try:
                initial_output, _, sync_timed_out = synchronize_cli(ser, args.timeout, args.idle, capture=capture)
            except (OSError, KeyboardInterrupt) as exc:
                initial_output = "".join(capture)
                results.append(serial_interruption("sync", exc, started))
            else:
                synchronized = not sync_timed_out
                if sync_timed_out:
                    sync = CommandSpec("serial-sync", "Synchronize CLI.", group="runner")
                    results.append(result_row(sync, sync.command, RESULT_FAIL,
                                              "serial CLI synchronization timed out",
                                              time.monotonic() - started, "", "timeout", {}))

        if synchronized:
            if args.idle > 0:
                time.sleep(args.idle)
            for spec in plan:
                if spec.operator_required or not spec.send:
                    row = run_operator_step(spec)
                else:
                    command, reason = admission.prepare(spec)
                    if reason:
                        row = result_row(spec, spec.command, RESULT_FAIL, reason, 0.0, "", "not-sent", {})
                    else:
                        started = time.monotonic()
                        capture = []
                        try:
                            row = run_serial_command(ser, spec, command or spec.command, args,
                                                     state | admission.expected_values(), capture=capture)
                        except (OSError, KeyboardInterrupt) as exc:
                            row = serial_interruption("command", exc, started, spec, command, "".join(capture))
                results.append(row)
                update_state(state, row)
                admission.observe(spec, row)
                if row["wait_reason"] in ("timeout", "exception", "aborted"):
                    break
    except KeyboardInterrupt as exc:
        results.append(
            result_row(
                CommandSpec("operator abort", "Operator aborted run.", group="runner"),
                "operator abort",
                RESULT_SKIP,
                str(exc) or "operator aborted",
                0.0,
                "",
                "aborted",
                {},
            )
        )
    finally:
        close = getattr(ser, "close", None)
        if callable(close):
            started = time.monotonic()
            try:
                close()
            except (OSError, KeyboardInterrupt) as exc:
                results.append(serial_interruption("close", exc, started))

    if args.include_persistent_writes:
        state["maintenance"] = asdict(admission)
    final = verdict(results, args.dry_run)
    aggregate_counts = counts(results)
    write_transcript(log_dir / "serial_transcript.txt", meta, initial_output, results)
    write_summary_json(log_dir / "summary.json", meta, results, final, state, initial_output, aggregate_counts)
    write_summary_md(log_dir / "summary.md", meta, results, final, state, aggregate_counts)

    print(f"Output directory: {log_dir}")
    print(f"Final verdict: {final}")
    return exit_code_for_verdict(final)


if __name__ == "__main__":
    raise SystemExit(main())
