#!/usr/bin/env python3
"""Compare the driver tables with the code.

1. Every constant of CommandTable.h has a literal row in the native test.
2. The header table of storing calls names exactly the calls that write the flash.
3. Every chip function of the documents has its README row, and each row names
   existing calls or says why there is none.
4. Every declared public call has a definition.
5. The console of the examples uses every public call, or one that does the same.

The check then breaks its own input in memory. Each fault must be found.
"""
from __future__ import annotations

import collections
import pathlib
import re

ROOT = pathlib.Path(__file__).resolve().parents[1]
HEADER = "include/EE871/EE871.h"
SOURCE = "src/EE871.cpp"
TEST = "test/test_driver/test_basic.cpp"
CONSOLE = "examples/common/Ee871Console.cpp"
CONSTANT_RE = re.compile(r"^static constexpr uint(?:8|16|32)_t (\w+)\s*=", re.MULTILINE)
ROW_RE = re.compile(r'^\s*CONSTANT\((\w+), (?:0x[0-9A-F]+|\d+)U, "[^"]+"\)', re.MULTILINE)
BODY_RE = re.compile(
    r"^[\w:]+(?: [\w:]+)* EE871::(\w+)\([^;{]*?\)(?: const)? \{\n(.*?)^\}",
    re.MULTILINE | re.DOTALL,
)
CALL_RE = re.compile(r"\b(\w+)\s*\(")
NAME_RE = re.compile(r"(\w+)\(\)")
DECLARATION_RE = re.compile(r"\b(\w+)\([^;{}()]*\)(?: const)?\s*;")
DEFINITION_RE = re.compile(r"^[\w:]+(?: [\w:]+)* EE871::(\w+)\([^;{}()]*\)(?: const)? \{", re.MULTILINE)
FLASH_WRITE = "control = cmd::makeControlWrite(cmd::MAIN_CUSTOM_WRITE,"

# E2 v4.1 and AN1611-1, read independently of the README: place and function with
# the calls that must stand in the row. "": the driver has no call for it.
CHIP_FUNCTIONS = {
    "Control 0x11, 0x41 Sensor group": "readGroup",
    "Control 0x21 Sensor subgroup": "readSubgroup",
    "Control 0x31 Available physical measurements": "readAvailableMeasurements",
    "Control 0x50 Custom pointer": "setCustomPointer",
    "Control 0x51 Read at the custom pointer": "customRead",
    "Control 0x10 Direct write to the custom memory": "customWrite",
    "Control 0x71 Status byte and measurement trigger": "readStatus",
    "Control 0x81 to 0xB1 Measurement values 1 and 2": "",
    "Control 0xC1, 0xD1 Measurement value 3": "readCo2Fast",
    "Control 0xE1, 0xF1 Measurement value 4": "readCo2Average",
    "Address 0x00, 0x01 Firmware version": "readFirmwareVersion",
    "Address 0x02 E2 specification version": "readE2SpecVersion",
    "Address 0x03 to 0x06 Support of adjustment values and dates": "readAdjustmentSupport",
    "Address 0x07 Support of operating functions": "readOperatingFunctions",
    "Address 0x08 Support of operating modes": "readOperatingModeSupport hasLowPowerMode hasE2Priority",
    "Address 0x09 Support of special features": "readSpecialFeatures hasAutoAdjust",
    "Address 0x40 to 0x57 Adjustment of humidity": "",
    "Address 0x58, 0x59 CO2 offset": "readCo2Offset writeCo2Offset",
    "Address 0x5A, 0x5B CO2 gain": "readCo2Gain writeCo2Gain",
    "Address 0x5C to 0x5F CO2 adjustment points": "readCo2CalPoints writeCo2CalPoints",
    "Address 0x80 to 0x82 Date of the last adjustment": "readGlobalAdjustmentDate writeGlobalAdjustmentDate",
    "Address 0x83 to 0x8B Adjustment dates of humidity": "",
    "Address 0x8C to 0x8E Date of the last CO2 adjustment": "readCo2AdjustmentDate writeCo2AdjustmentDate",
    "Address 0xA0 to 0xAF Serial number": "readSerialNumber",
    "Address 0xB0 to 0xBF Part name": "readPartName writePartName",
    "Address 0xC0 Bus address": "readBusAddress writeBusAddress",
    "Address 0xC1 Error code": "readErrorCode",
    "Address 0xC6, 0xC7 Global measurement interval": "readMeasurementInterval writeMeasurementInterval",
    "Address 0xC8 to 0xCA Interval factors of humidity": "",
    "Address 0xCB CO2 interval factor": "readCo2IntervalFactor writeCo2IntervalFactor",
    "Address 0xD0 to 0xD2 Filters of humidity": "",
    "Address 0xD3 CO2 filter": "readCo2Filter writeCo2Filter",
    "Address 0xD8 Operating mode": "readOperatingMode writeOperatingMode",
    "Address 0xD9 Auto adjustment": "readAutoAdjustStatus startAutoAdjust",
    "Address 0xFE, 0xFF Value of the custom pointer": "",
}

# Second names of a call, and the call that the console uses.
SAME_CALLS = {
    "driverState": "state",
    "healthState": "state",
    "isOnline": "state",
    "offlineThreshold": "getConfig",
}

texts: dict[str, str] = {}


class CheckFailed(Exception):
    pass


def read(path: str) -> str:
    if path not in texts:
        texts[path] = (ROOT / path).read_text(encoding="utf-8")
    return texts[path]


def without_comments(text: str) -> str:
    return re.sub(r"//[^\n]*|/\*.*?\*/", "", text, flags=re.DOTALL)


def fail(message: str) -> None:
    raise CheckFailed(message)


def compare(what: str, expected: set[str], found: set[str]) -> None:
    if expected != found:
        fail(f"{what}: missing {sorted(expected - found)}, unknown {sorted(found - expected)}")


def check_constants() -> int:
    constants = CONSTANT_RE.findall(without_comments(read("include/EE871/CommandTable.h")))
    rows = ROW_RE.findall(without_comments(read(TEST)))
    if not constants or len(rows) != len(set(rows)):
        fail("no constants found or a constant has two rows")
    compare("constants in the test table", set(constants), set(rows))
    return len(rows)


def public_calls() -> tuple[set[str], str]:
    text = read(HEADER)
    start = text.index("\nclass EE871 {")
    code = without_comments(text[start:text.index("\nprivate:", start)])
    declared = set(re.findall(r"\b(\w+)\([^;{]*\)(?: const)?\s*(?:;|\{)", code))
    return declared - {"EE871"}, code


def storing_calls(public: set[str]) -> set[str]:
    bodies: dict[str, str] = {}
    for name, body in BODY_RE.findall(without_comments(read(SOURCE))):
        bodies[name] = bodies.get(name, "") + body
    writers = {name for name, body in bodies.items() if FLASH_WRITE in body}
    if not writers:
        fail("no flash write found in the driver source")
    while True:
        more = {
            name for name, body in bodies.items()
            if name not in writers and writers & set(CALL_RE.findall(body))
        }
        if not more:
            return writers & public
        writers |= more


def check_storing_calls(public: set[str]) -> int:
    rows = re.findall(r"^/// \| (.+?) \| .+? \| .+? \|$", read(HEADER), re.MULTILINE)
    listed = {name for row in rows for name in NAME_RE.findall(row)}
    compare("storing calls in the header table", storing_calls(public), listed)
    return len(listed)


def check_chip_functions(public: set[str]) -> int:
    section = read("README.md").split("\n## Chip Functions\n", 1)
    if len(section) != 2:
        fail("README has no chip function table")
    rows = re.findall(r"^\| ((?:Control|Address) .+?) \| (.+?) \| (.+?) \|$",
                      section[1].split("\n## ", 1)[0], re.MULTILINE)
    found = [f"{place.replace('`', '')} {re.split('[,:]', function)[0]}"
             for place, function, _ in rows]
    compare("chip functions in the README", set(CHIP_FUNCTIONS), set(found))
    if len(found) != len(CHIP_FUNCTIONS):
        fail("a chip function has two rows")
    for key, (_, _, calls) in zip(found, rows):
        names = set(NAME_RE.findall(calls))
        if names - public:
            fail(f"{key}: unknown calls {sorted(names - public)}")
        for call in CHIP_FUNCTIONS[key].split():
            if call not in names:
                fail(f"{key}: {call}() is missing")
        if not names and not calls.startswith("No call: "):
            fail(f"{key}: neither a call nor a reason")
    return len(rows)


def check_definitions(header_code: str) -> int:
    code = re.sub(r"\{[^{}]*\}", "{}", header_code)  # An inline body is no declaration.
    declared = collections.Counter(DECLARATION_RE.findall(code))
    defined = collections.Counter(DEFINITION_RE.findall(without_comments(read(SOURCE))))
    if not declared or declared - defined:
        fail(f"declared without a definition: {sorted(declared - defined)}")
    return sum(declared.values())


def check_console(public: set[str]) -> int:
    code = without_comments(read(CONSOLE))
    used = set(re.findall(r"\b(?:chip\(\)|known\(\)|d|app->driver)\.(\w+)\(", code))
    used |= set(re.findall(r"\be2::EE871::(\w+)", code))
    compare("public calls in the console", public, used | {
        name for name, same in SAME_CALLS.items() if same in used})
    return len(public)


def check_all() -> str:
    public, header_code = public_calls()
    constants = check_constants()
    storing = check_storing_calls(public)
    functions = check_chip_functions(public)
    definitions = check_definitions(header_code)
    calls = check_console(public)
    return (f"{constants} constants, {storing} storing calls, {functions} chip functions, "
            f"{definitions} definitions, {calls} calls in the console")


def must_find(path: str, old: str, new: str, message: str) -> None:
    original = read(path)
    broken = re.sub(old, lambda _: new, original, count=1, flags=re.MULTILINE)
    if broken == original:
        fail(f"negative control changed nothing: {old}")
    texts[path] = broken
    try:
        check_all()
    except CheckFailed as error:
        if message not in str(error):
            fail(f"negative control for '{message}' found something else: {error}")
    else:
        fail(f"negative control not found: {message}")
    finally:
        texts[path] = original


def commented(text: str) -> str:
    return f"/*\n{text}\n*/\n"


def main() -> int:
    filter_row = r"^\| Address `0xD3` .*\n"
    try:
        summary = check_all()
        must_find(TEST, r"^ *CONSTANT\(MAIN_STATUS.*\n", "", "missing ['MAIN_STATUS']")
        must_find(TEST, r"^ *CONSTANT\(MAIN_STATUS.*\n", commented('CONSTANT(MAIN_STATUS, 0x7U, "x"),'),
                  "missing ['MAIN_STATUS']")
        must_find("include/EE871/CommandTable.h", r"^static constexpr uint8_t MAIN_STATUS =",
                  "static constexpr uint8_t MAIN_OTHER = 0;\nstatic constexpr uint8_t MAIN_STATUS =",
                  "missing ['MAIN_OTHER']")
        must_find(HEADER, r"^/// \| writeCo2Filter\(\) .*\n", "", "missing ['writeCo2Filter']")
        must_find(SOURCE, r"^  return customRead\(cmd::CUSTOM_E2_SPEC_VERSION, version\);",
                  "  return _customWriteDirect(0, 0);", "missing ['readE2SpecVersion']")
        must_find("README.md", filter_row, "", "missing ['Address 0xD3 CO2 filter']")
        must_find("README.md", filter_row, "| Address `0xD3` | CO2 filter | `readCo2Filter()` |\n",
                  "writeCo2Filter() is missing")
        must_find("README.md", filter_row, "| Address `0xD3` | CO2 filter | `writeCo2Filter()` |\n",
                  "readCo2Filter() is missing")
        must_find("README.md", r"`readCo2Filter\(\)`", "`noSuchCall()`", "['noSuchCall']")
        must_find(SOURCE, r"^Status EE871::readCo2Filter\(", "Status EE871::other(",
                  "definition: ['readCo2Filter']")
        must_find(SOURCE, r"^Status EE871::readCo2Filter\((?:.*\n)*?}\n",
                  commented("Status EE871::readCo2Filter(uint8_t& filter) {\n}"), "definition: ['readCo2Filter']")
        must_find(CONSOLE, r"chip\(\)\.setCustomPointer\(", "answerOf(", "missing ['setCustomPointer']")
    except CheckFailed as error:
        print(f"Driver table check FAILED: {error}")
        return 1
    print(f"Driver table check PASSED: {summary}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
