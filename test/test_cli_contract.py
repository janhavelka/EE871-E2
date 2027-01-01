from __future__ import annotations

import contextlib
import io
import pathlib
import re
import shutil
import subprocess
import sys
import tempfile
import unittest
from unittest import mock

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))

import check_cli_contract as arduino
import check_idf_example_contract as idf
import ee871_hil_runner as runner


class CliContractTests(unittest.TestCase):
    def check_mutation(self, old: str, new: str, expected: str) -> None:
        for checker, relative in (
            (arduino, "examples/common/E2Diagnostics.h"),
            (idf, "examples/idf/basic_bringup/main/main.cpp"),
        ):
            with self.subTest(checker=checker.__name__):
                target = ROOT / relative
                original_read = pathlib.Path.read_text
                source = target.read_text(encoding="utf-8")
                self.assertIn(old, source)
                mutated = source.replace(old, new, 1)

                def read(path: pathlib.Path, *args, **kwargs) -> str:
                    if path == target:
                        return mutated
                    return original_read(path, *args, **kwargs)

                output = io.StringIO()
                with mock.patch.object(pathlib.Path, "read_text", read), contextlib.redirect_stdout(output):
                    with self.assertRaises(SystemExit) as raised:
                        checker.main()
                self.assertEqual(1, raised.exception.code)
                self.assertIn(expected, output.getvalue())

    def test_current_contracts_pass(self) -> None:
        with contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(0, arduino.main())
            self.assertEqual(0, idf.main())

    def test_requested_delay_contract_rejects_bus_calls_and_wall_time_claims(self) -> None:
        for relative in (
            "examples/01_basic_bringup_cli/main.cpp",
            "examples/idf/basic_bringup/main/main.cpp",
        ):
            source = (ROOT / relative).read_text(encoding="utf-8")
            mutations = (
                (
                    "void printRequestedDelayBounds(const EE871::Config& config) {",
                    "void printRequestedDelayBounds(const EE871::Config& config) { config.readScl(config.busUser);",
                    "must not invoke driver or transport callbacks",
                ),
                (
                    "void printRequestedDelayBounds(const EE871::Config& config) {",
                    "void printRequestedDelayBounds(const EE871::Config& config) { device.recover();",
                    "must not invoke driver or transport callbacks",
                ),
                ("Not a wall-clock bound:", "Wall-clock bound:", "must explain"),
                ("EE871::EE871::operationTimingBound(config,", "calculateFakeBound(config,", "pure explicit-config calculator"),
                ("bound.requestedDelayUs", "0", "wide microsecond result"),
            )
            for old, new, expected in mutations:
                with self.subTest(source=relative, mutation=old):
                    self.assertIn(old, source)
                    errors = arduino.requested_delay_cli_errors(source.replace(old, new, 1))
                    self.assertTrue(any(expected in error for error in errors), errors)

    def test_requested_delay_formatters_use_real_calculator_without_io(self) -> None:
        # Compile the actual helpers against the real core, without a device
        # object. GPIO, delay, yield and retry callbacks are counter traps.
        compiler = shutil.which("g++")
        self.assertIsNotNone(compiler, "Native bounds formatter regression requires g++")
        source = r'''
#include "EE871/EE871.h"
#include <cassert>
#include <cstdarg>
#include <cstdio>
#include <cstring>
struct FakeSerial {
  void printf(const char* format, ...) {
    va_list args; va_start(args, format); std::vprintf(format, args); va_end(args);
  }
} Serial;
unsigned callbackCalls = 0;
unsigned statusPrints = 0;
void setLine(bool, void*) { ++callbackCalls; }
bool readLine(void*) { ++callbackCalls; return true; }
void delayTime(uint32_t, void*) { ++callbackCalls; }
void yieldTask(void*) { ++callbackCalls; }
bool allowRetry(void*) { ++callbackCalls; return true; }
void printStatus(const EE871::Status& status) {
  ++statusPrints;
  assert(status.code == EE871::Err::INVALID_CONFIG);
  std::printf("  Status: INVALID_CONFIG (code=%u, detail=%ld)\n",
              static_cast<unsigned>(status.code), static_cast<long>(status.detail));
}
'''
        for name, relative in (
            ("arduino", "examples/01_basic_bringup_cli/main.cpp"),
            ("idf", "examples/idf/basic_bringup/main/main.cpp"),
        ):
            text = (ROOT / relative).read_text(encoding="utf-8")
            formatter = arduino.extract_section(text, "void printRequestedDelayBounds", "void printVersionInfo")
            source += f"namespace {name} {{\n" + formatter + "\n}\n"
        source += r'''
int main() {
  void (*formatters[])(const EE871::Config&) = {
      arduino::printRequestedDelayBounds, idf::printRequestedDelayBounds};
  for (unsigned implementation = 0; implementation < 2; ++implementation) {
    for (unsigned scenario = 0; scenario < 5; ++scenario) {
      EE871::Config config;
      if (scenario != 3) {
        config.setScl = config.setSda = setLine;
        config.readScl = config.readSda = readLine;
        config.delayUs = config.delayMs = delayTime;
        config.yield = yieldTask;
        config.allowReadRetry = allowRetry;
      }
      if (scenario == 1) config.readNackRetries = 3;
      if (scenario == 2) config.writeDelayMs = config.intervalWriteDelayMs = 0;
      if (scenario == 4) config.longDelaySliceMs = 0;
      unsigned char before[sizeof(config)];
      std::memcpy(before, &config, sizeof(config));
      for (unsigned repeat = 0; repeat < 2; ++repeat) {
        std::printf("CASE %u:%u:%u\n", implementation, scenario, repeat);
        statusPrints = 0;
        formatters[implementation](config);
        assert(statusPrints == (scenario == 4 ? 1U : 0U));
        assert(callbackCalls == 0);
        assert(std::memcmp(before, &config, sizeof(config)) == 0);
      }
    }
  }
}
'''
        with tempfile.TemporaryDirectory(prefix="ee871-bounds-cli-") as directory:
            cpp = pathlib.Path(directory) / "bounds.cpp"
            executable = pathlib.Path(directory) / "bounds.exe"
            cpp.write_text(source, encoding="utf-8")
            build = subprocess.run(
                [compiler, "-std=c++17", "-I", str(ROOT / "include"), str(cpp),
                 str(ROOT / "src" / "EE871.cpp"), "-o", str(executable)],
                capture_output=True, text=True, timeout=60,
            )
            self.assertEqual(0, build.returncode, build.stdout + build.stderr)
            run = subprocess.run([str(executable)], capture_output=True, text=True, timeout=10)
            self.assertEqual(0, run.returncode, run.stdout + run.stderr)
        captures = re.split(r"CASE \d:\d:\d\n", run.stdout)[1:]
        self.assertEqual(20, len(captures))
        for scenario in range(5):
            capture = captures[scenario * 2]
            self.assertEqual(capture, captures[scenario * 2 + 1])
            self.assertEqual(capture, captures[10 + scenario * 2])
            self.assertEqual(capture, captures[11 + scenario * 2])
            self.assertIn("no bus I/O", capture)
            self.assertIn("Not a wall-clock bound:", capture)
            values = {label: int(value) for label, value in re.findall(r"^  (.+): (\d+) us$", capture, re.M)}
            if scenario == 4:
                self.assertEqual({}, values)
                self.assertIn("bound unavailable", capture)
                self.assertEqual("INVALID_CONFIG", runner.parse_status(capture)["status"]["name"])
                continue
            # Independent review of the operation graph gives START 25,300 us,
            # ordinary STOP 25,310 us, read 155,610 us and pointer 190,610 us.
            # A retry adds one control-NACK frame (85,610 us) plus a 1,000 us pause.
            # Custom memory is read in two passes, each with its own pointer.
            # Persistent pairs differ: interval shares one readback block,
            # while offset/gain verify each byte with its own block.
            expected = {
                "Control read (group low)": 155610,
                "Status read (configured retries)": 415440 if scenario == 1 else 155610,
                "Raw MV3/MV4 pair": 830880 if scenario == 1 else 311220,
                "Checked sample (including error detail)": 1938760 if scenario == 1 else 1159270,
                "Volatile custom pointer": 190610,
                "Custom block read (0x00..0xFF)": 80053540,
                "Verified custom byte (filter)": 1208050 if scenario == 2 else 1358050,
                "Raw interval byte (companion + pair)": 2727320 if scenario == 2 else 3027320,
                "Interval pair write": 2034880 if scenario == 2 else 2334880,
                "Offset/gain read (including support)": 1696100,
                "Calibration points read (including support)": 2318540,
                "Offset/gain write (including support)": 3108540 if scenario == 2 else 3408540,
                "Part-name write (16 bytes)": 19328800 if scenario == 2 else 21728800,
                "Auto-adjust preflight + request": 1900490 if scenario == 2 else 2050490,
                "Begin (including possible reset)": 5439430,
                "Probe": 622440,
                "Recover": 5439430,
                "Bus reset": 3502110,
                # Baseline interval, auto-adjust idle, adjustment support and
                # calibration/name blocks, 256 pending reads, four point and two date
                # support reads.
                "Persistent resync (all 256 pending targets)": 190794660,
            }
            self.assertEqual(expected, values)
            self.assertEqual([], runner.parse_status(capture).get("statuses", []))

    def test_checked_sample_commands_remain_manual(self) -> None:
        for options in ([], ["--include-niche"], ["--include-extended"],
                        ["--include-niche", "--include-extended"]):
            with self.subTest(options=options):
                args = runner.parse_args(["--dry-run", *options])
                commands = {spec.command for spec in runner.build_plan(args)}
                self.assertTrue(commands.isdisjoint({"co2fastsample", "co2avgsample"}))

    def test_persistent_cli_contract_rejects_unguarded_mutations_and_bus_calls(self) -> None:
        methods = (
            "customWrite", "writePartName", "writeBusAddress", "writeMeasurementInterval",
            "writeCo2IntervalFactor", "writeCo2Filter", "writeOperatingMode", "writeCo2Offset",
            "writeCo2Gain", "startAutoAdjust",
        )
        for relative, end in (
            ("examples/01_basic_bringup_cli/main.cpp", "void setup"),
            ("examples/idf/basic_bringup/main/main.cpp", "void configureConsoleInput"),
        ):
            source = (ROOT / relative).read_text(encoding="utf-8")
            command = arduino.extract_section(source, "void processCommand", end)
            for method in methods:
                with self.subTest(source=relative, method=method):
                    position = command.index(f"auto st = device.{method}(")
                    guard = command.rfind("if (!allowMaintenanceWrite())", 0, position)
                    self.assertGreaterEqual(guard, 0)
                    mutated = command[:guard] + command[guard:].replace(
                        "if (!allowMaintenanceWrite())", "if (false)", 1
                    )
                    errors = arduino.persistent_cli_errors(source, mutated)
                    self.assertTrue(any(f"every {method} call" in error for error in errors), errors)
            for bus_call in ("probe()", "recover()", "resyncPersistentConfig()", "customWrite(0, 0)"):
                with self.subTest(source=relative, bus_call=bus_call):
                    mutated = source.replace(
                        "void printPersistentOperation() {",
                        f"void printPersistentOperation() {{ device.{bus_call};", 1,
                    )
                    self.assertIn(
                        "operation diagnostics and admission must use only cache accessors",
                        arduino.persistent_cli_errors(mutated, command),
                    )

    def test_numeric_setters_require_exactly_one_value_in_both_clis(self) -> None:
        # Compile both dispatch paths with the real driver. Only logging and
        # Arduino's string operations need stand-ins on the host.
        compiler = shutil.which("g++")
        self.assertIsNotNone(compiler, "Native CLI setter regression requires g++")
        source = r'''
#include "EE871/EE871.h"
#include "support/FakeE2Transport.h"
#include <cassert>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <optional>
#include <string>

struct String : std::string {
  using std::string::string;
  bool isEmpty() const { return empty(); }
  bool startsWith(const char* prefix) const { return rfind(prefix, 0) == 0; }
  String substring(size_t start) const { return c_str() + start; }
  void trim() {
    erase(0, find_first_not_of(" \t\r\n"));
    erase(find_last_not_of(" \t\r\n") + 1);
  }
};

struct Cli {
  EE871::EE871 device;
  bool warned = false;
  std::optional<EE871::Err> status;
  void printStatus(const EE871::Status& result) { status = result.code; }
  void logWarn(const char*, ...) { warned = true; }
  void LOGW(const char*, ...) { warned = true; }
  void logInfo(const char*, ...) {}
  void LOGI(const char*, ...) {}
  struct { void printf(const char*, ...) {} } Serial;
};
'''
        for name, path in (("Arduino", idf.ARDUINO_MAIN), ("Idf", idf.IDF_MAIN)):
            text = path.read_text(encoding="utf-8")

            def section(start: str, end: str) -> str:
                return arduino.extract_section(text, start, end)

            source += f"struct {name} : Cli {{\n"
            source += section("bool persistentAddressMayHaveChanged", "void printPersistentOperationBytes")
            source += section("bool allowMaintenanceWrite()", "bool ensureProbeOk()")
            if name == "Arduino":
                source += section("bool parseLongToken", "bool parseU16Token")
                source += section("void processCommand", "if (trimmed == cli_shell::LINE_TOO_LONG_MARKER)")
                source += section('if (trimmed == "addr")', 'else if (trimmed == "calpoints")')
            else:
                source += section("static constexpr size_t MAX_LINE_LENGTH", "static constexpr const char* LINE_TOO_LONG")
                source += section("char* trimInPlace", "const char* errToStr")
                source += section("void processCommand", "if (std::strcmp(trimmed, LINE_TOO_LONG_MARKER)")
                source += section('if (std::strcmp(trimmed, "addr")', 'else if (std::strcmp(trimmed, "calpoints")')
            source += "\n}\n};\n"
        source += r'''
template<class Shell>
void exercise(const char* name) {
  using Op = EE871::PersistentOperation;
  using EE871::Err;
  auto check = [name](const char* input, Op expected, unsigned writes,
                      std::optional<Err> status = Err::OK, unsigned interval = 150) {
    std::fprintf(stderr, "%s: %s\n", name, input);
    EE871Test::FakeE2Transport fake;
    fake.setDeviceAddress(0);
    Shell cli;
    assert(cli.device.begin(fake.makeConfig()).ok());
    const auto before = fake.controlCount(0x10);
    const auto reads = fake.controlCount(0x51);
    cli.processCommand(input);
    const auto actual = fake.controlCount(0x10) - before;
    if (actual != writes) {
      std::fprintf(stderr, "Expected %u direct writes, got %u\n", writes, unsigned(actual));
      std::exit(1);
    }
    const auto operation = cli.device.getLastPersistentOperation();
    assert(operation.operation == expected);
    assert(cli.warned == !status.has_value());
    assert(cli.status == status);
    if (expected == Op::NONE) {
      // Bare commands read custom memory. Invalid arguments must not reach it.
      assert((fake.controlCount(0x51) > reads) == status.has_value());
    }
    if (expected == Op::CO2_INTERVAL_FACTOR) assert(operation.requested[0] == uint8_t(-3));
    if (expected == Op::CO2_OFFSET) {
      assert(operation.requested[0] == uint8_t(-12) && operation.requested[1] == 0xFF);
    }
    assert(fake.memory(EE871::cmd::CUSTOM_INTERVAL_L) == interval);
    assert(fake.memory(EE871::cmd::CUSTOM_INTERVAL_H) == 0);
  };
  for (const char* input : {"interval 200 300", "addr 3 extra", "factor -3 extra",
                            "filter 5 extra", "mode 2 extra", "offset -12 extra",
                            "gain 32000 extra", "interval 200bad", "interval 200\t300"}) {
    check(input, Op::NONE, 0, std::nullopt);
  }
  for (const char* input : {"addr", "interval", "factor", "filter", "mode", "offset", "gain"}) {
    check(input, Op::NONE, 0);
  }
  check("addr 3", Op::BUS_ADDRESS, 1);
  check("interval 200", Op::MEASUREMENT_INTERVAL, 2, Err::OK, 200);
  check("interval  0xC8 \t", Op::MEASUREMENT_INTERVAL, 2, Err::OK, 200);
  check("factor -3", Op::CO2_INTERVAL_FACTOR, 1);
  check("filter 5", Op::CO2_FILTER, 1);
  check("mode 2", Op::OPERATING_MODE, 1);
  check("offset -12", Op::CO2_OFFSET, 2);
  check("gain 32000", Op::CO2_GAIN, 2);
  check("interval 149", Op::MEASUREMENT_INTERVAL, 0, Err::OUT_OF_RANGE);

  EE871Test::FakeE2Transport fake;
  fake.setDeviceAddress(0);
  Shell cli;
  assert(cli.device.begin(fake.makeConfig()).ok());
  cli.processCommand("addr 3");
  assert(cli.status == Err::OK);
  const auto before = fake.controlCount(0x10);
  cli.processCommand("interval 299");
  assert(cli.status == Err::BUSY);
  assert(fake.controlCount(0x10) == before);
  assert(cli.device.getLastPersistentOperation().operation == Op::BUS_ADDRESS);
}

int main() {
  exercise<Arduino>("Arduino");
  exercise<Idf>("ESP-IDF");
}
'''
        with tempfile.TemporaryDirectory(prefix="ee871-setters-") as directory:
            cpp = pathlib.Path(directory) / "setters.cpp"
            executable = pathlib.Path(directory) / "setters.exe"
            cpp.write_text(source, encoding="utf-8")
            build = subprocess.run(
                [compiler, "-std=c++17", "-I", str(ROOT / "include"), "-I", str(ROOT / "test"),
                 str(cpp), str(ROOT / "src" / "EE871.cpp"), "-o", str(executable)],
                capture_output=True, text=True, timeout=60,
            )
            self.assertEqual(0, build.returncode, build.stdout + build.stderr)
            run = subprocess.run([str(executable)], capture_output=True, text=True, timeout=10)
            self.assertEqual(0, run.returncode, run.stdout + run.stderr)

    def test_persistent_operation_cli_preserves_evidence_and_gates_without_io(self) -> None:
        # Compile the actual shipped helpers with a fake exposing only cache
        # accessors. A hidden read, write, recovery or resync cannot compile.
        compiler = shutil.which("g++")
        self.assertIsNotNone(compiler, "Native persistent CLI regression requires g++")
        source = r'''
#include "EE871/EE871.h"
#include <cassert>
#include <cstdarg>
#include <cstdio>
struct FakeSerial {
  void printf(const char* format, ...) {
    va_list args; va_start(args, format); std::vprintf(format, args); va_end(args);
  }
} Serial;
struct FakeDriver {
  EE871::PersistentOperationResult operation;
  bool dirty = false;
  mutable unsigned operationReads = 0, dirtyReads = 0;
  EE871::PersistentOperationResult getLastPersistentOperation() const {
    ++operationReads; return operation;
  }
  bool persistentConfigDirty() const { ++dirtyReads; return dirty; }
};
unsigned statusPrints = 0;
EE871::Status lastStatus;
const char* errToStr(EE871::Err code) {
  switch (code) {
    case EE871::Err::OK: return "OK";
    case EE871::Err::NACK: return "NACK";
    case EE871::Err::TIMEOUT: return "TIMEOUT";
    case EE871::Err::BUSY: return "BUSY";
    case EE871::Err::OUT_OF_RANGE: return "OUT_OF_RANGE";
    case EE871::Err::E2_ERROR: return "E2_ERROR";
    default: return "OTHER";
  }
}
void printStatus(const EE871::Status& status) { ++statusPrints; lastStatus = status; }
'''
        for name, relative in (
            ("arduino", "examples/01_basic_bringup_cli/main.cpp"),
            ("idf", "examples/idf/basic_bringup/main/main.cpp"),
        ):
            text = (ROOT / relative).read_text(encoding="utf-8")
            helpers = arduino.extract_section(text, "const char* persistentOperationName", "bool ensureProbeOk")
            source += f"namespace {name} {{ FakeDriver device;\n" + helpers + "\n}\n"
        source += r'''
int main() {
  using EE871::Err;
  using EE871::Status;
  using EE871::PersistentOperation;
  FakeDriver* drivers[] = {&arduino::device, &idf::device};
  void (*formatters[])() = {arduino::printPersistentOperation, idf::printPersistentOperation};
  bool (*gates[])() = {arduino::allowMaintenanceWrite, idf::allowMaintenanceWrite};
  const bool expectedAllowed[] = {true, true, true, false, false, false, true,
                                 false, false, false, true, false, false, true};
  for (unsigned implementation = 0; implementation < 2; ++implementation) {
    for (unsigned scenario = 0; scenario < 14; ++scenario) {
      auto& device = *drivers[implementation];
      device = FakeDriver{};
      auto& operation = device.operation;
      if (scenario != 0) {
        operation.operation = PersistentOperation::MEASUREMENT_INTERVAL;
        operation.startAddress = 0xC6;
        operation.length = 2;
        operation.requested[0] = 0xBC; operation.requested[1] = 0x02;
        operation.requestedValidMask = 3;
      }
      if (scenario == 1) operation.result = Status::Error(Err::OUT_OF_RANGE, "rejected", 150);
      if (scenario == 2) {
        operation.attemptedMask = 1;
        operation.result = Status::Error(Err::NACK, "control NACK", 77);
      }
      if (scenario == 3) {
        operation.attemptedMask = operation.possibleEffectMask = 1;
        operation.result = Status::Error(Err::TIMEOUT, "PEC timeout", 88);
      }
      if (scenario >= 4) {
        operation.attemptedMask = operation.possibleEffectMask = operation.acknowledgedMask = 3;
      }
      if (scenario >= 5) {
        operation.observed[0] = 0xBC; operation.observed[1] = 0;
        operation.observedValidMask = 3; operation.matchedMask = 1;
        operation.result = Status::Error(Err::E2_ERROR, "mismatch", 99);
      }
      if (scenario >= 6) {
        operation.observed[1] = 2; operation.matchedMask = 3;
        operation.result = Status::Ok();
      }
      device.dirty = scenario == 7;
      if (scenario >= 8 && scenario <= 11) {
        operation.operation = scenario == 8 ? PersistentOperation::BUS_ADDRESS :
                              scenario == 9 ? PersistentOperation::CUSTOM_WRITE :
                              PersistentOperation::AUTO_ADJUST;
        operation.startAddress = scenario <= 9 ? 0xC0 : 0xD9;
        operation.length = 1;
        operation.requested[0] = operation.observed[0] = 1;
        operation.requestedValidMask = operation.attemptedMask = operation.possibleEffectMask = 1;
        operation.acknowledgedMask = operation.observedValidMask = operation.matchedMask = 1;
        if (scenario == 11) {
          operation.acknowledgedMask = operation.observedValidMask = operation.matchedMask = 0;
          operation.result = Status::Error(Err::TIMEOUT, "uncertain start", 100);
        }
      }
      if (scenario == 12) {
        operation.operation = PersistentOperation::PART_NAME;
        operation.startAddress = 0xB0; operation.length = 16;
        for (unsigned i = 0; i < 16; ++i) {
          operation.requested[i] = static_cast<uint8_t>(0x40 + i);
          operation.observed[i] = static_cast<uint8_t>(0x40 + i);
        }
        operation.requestedValidMask = 0xFFFF; operation.attemptedMask = 0x3F;
        operation.possibleEffectMask = operation.acknowledgedMask = 0x1F;
        operation.observedValidMask = operation.matchedMask = 7;
        operation.result = Status::Error(Err::NACK, "part name interrupted", 101);
      }
      if (scenario == 13) {
        operation.operation = PersistentOperation::CUSTOM_WRITE;
        operation.startAddress = 0xC1;
      }
      std::printf("CASE %u:%u\n", implementation, scenario);
      statusPrints = 0;
      formatters[implementation]();
      assert(statusPrints == 0);
      assert(device.operationReads == 1 && device.dirtyReads == 1);
      const bool allowed = gates[implementation]();
      assert(allowed == expectedAllowed[scenario]);
      assert(statusPrints == (allowed ? 0U : 1U));
      assert(allowed || lastStatus.code == Err::BUSY);
      assert(device.operationReads == 2 && device.dirtyReads == 2);
      assert(operation.result.detail == device.getLastPersistentOperation().result.detail);
    }
  }
}
'''
        with tempfile.TemporaryDirectory(prefix="ee871-persistent-cli-") as directory:
            cpp = pathlib.Path(directory) / "persistent.cpp"
            executable = pathlib.Path(directory) / "persistent.exe"
            cpp.write_text(source, encoding="utf-8")
            build = subprocess.run(
                [compiler, "-std=c++17", "-I", str(ROOT / "include"), str(cpp), "-o", str(executable)],
                capture_output=True, text=True, timeout=60,
            )
            self.assertEqual(0, build.returncode, build.stdout + build.stderr)
            run = subprocess.run([str(executable)], capture_output=True, text=True, timeout=10)
            self.assertEqual(0, run.returncode, run.stdout + run.stderr)
        captures = re.split(r"CASE \d:\d+\n", run.stdout)[1:]
        self.assertEqual(28, len(captures))
        for scenario in range(14):
            self.assertEqual(captures[scenario], captures[14 + scenario])
            self.assertEqual([], runner.parse_status(captures[scenario]).get("statuses", []))
        self.assertIn("Target: <none>", captures[0])
        self.assertIn("Effect: NONE", captures[2])
        self.assertIn("Effect: POSSIBLE", captures[3])
        self.assertIn("Operation result: TIMEOUT (code=", captures[3])
        self.assertIn("detail=88)", captures[3])
        self.assertIn("Operation result message: PEC timeout", captures[3])
        self.assertIn("Observed bytes: -- --", captures[3])
        self.assertIn("Effect: ACKNOWLEDGED", captures[4])
        self.assertIn("Requested bytes: BC 02", captures[5])
        self.assertIn("Observed bytes: BC 00", captures[5])
        self.assertIn("Matched mask: 0x0001", captures[5])
        self.assertIn("Maintenance admission: blocked", captures[5])
        self.assertIn("Effect: VERIFIED", captures[6])
        self.assertIn("Maintenance admission: open", captures[6])
        self.assertIn("Maintenance admission: blocked", captures[7])
        for scenario in (8, 9):
            self.assertIn("Effect: VERIFIED", captures[scenario])
            self.assertIn("Maintenance admission: blocked", captures[scenario])
            self.assertIn("does not establish active address", captures[scenario])
        self.assertIn("Maintenance admission: open", captures[10])
        self.assertIn("does not establish calibration completion or success", captures[10])
        self.assertIn("Maintenance admission: blocked", captures[11])
        self.assertIn("Target: 0xB0..0xBF (length=16)", captures[12])
        self.assertIn("Requested bytes: " + " ".join(f"{value:02X}" for value in range(0x40, 0x50)), captures[12])
        self.assertIn("Observed bytes: 40 41 42" + " --" * 13, captures[12])
        self.assertIn("Maintenance admission: open", captures[13])

    def test_checked_sample_formatters_preserve_evidence_and_overall_status(self) -> None:
        # Execute the shipped formatters with fixed driver evidence. This checks
        # both native output parity and compatibility with the runner's generic
        # Status parser without adding side-effecting commands to a live plan.
        compiler = shutil.which("g++")
        self.assertIsNotNone(compiler, "Native sample formatter regression requires g++")
        source = '''
#include "EE871/EE871.h"
#include <cassert>
#include <cstdarg>
#include <cstdio>
struct FakeSerial {
  void printf(const char* format, ...) {
    va_list args; va_start(args, format); std::vprintf(format, args); va_end(args);
  }
} Serial;
struct FakeDriver {
  EE871::Co2ReadResult sample;
  EE871::Status result;
  unsigned fastReads = 0, averageReads = 0;
  EE871::Status readCo2FastSample(EE871::Co2ReadResult& out) {
    ++fastReads; out = sample; return result;
  }
  EE871::Status readCo2AverageSample(EE871::Co2ReadResult& out) {
    ++averageReads; out = sample; return result;
  }
};
const char* errToStr(EE871::Err code) {
  switch (code) {
    case EE871::Err::OK: return "OK";
    case EE871::Err::NACK: return "NACK";
    case EE871::Err::CO2_SENSOR_ERROR: return "CO2_SENSOR_ERROR";
    default: return "OTHER";
  }
}
void printStatus(const EE871::Status& st) {
  std::printf("  Status: %s (code=%u, detail=%ld)\\n", errToStr(st.code),
              static_cast<unsigned>(st.code), static_cast<long>(st.detail));
}
'''
        for name, relative in (
            ("arduino", "examples/01_basic_bringup_cli/main.cpp"),
            ("idf", "examples/idf/basic_bringup/main/main.cpp"),
        ):
            text = (ROOT / relative).read_text(encoding="utf-8")
            formatter = arduino.extract_section(text, "void printSampleStep", "void printPersistentDirtyFields")
            source += f"namespace {name} {{ FakeDriver device;\n" + formatter + "\n}\n"
        source += '''
int main() {
  using EE871::Err;
  using EE871::Status;
  FakeDriver* drivers[] = {&arduino::device, &idf::device};
  void (*formatters[])(bool) = {arduino::printCo2Sample, idf::printCo2Sample};
  for (unsigned implementation = 0; implementation < 2; ++implementation) {
    auto& device = *drivers[implementation];
    for (unsigned scenario = 0; scenario < 4; ++scenario) {
      device.sample = EE871::Co2ReadResult{};
      auto& sample = device.sample;
      sample.valueReadAttempted = true;
      sample.valueValid = scenario != 3;
      sample.ppm = sample.valueValid ? 65535 : 0;
      sample.statusReadAttempted = sample.statusValid = sample.valueValid;
      sample.ppmValid = scenario == 0;
      sample.co2Error = scenario == 1 || scenario == 2;
      sample.statusByte = sample.co2Error ? 8 : 0;
      sample.errorCodeReadAttempted = sample.co2Error;
      sample.errorCodeValid = scenario == 1;
      sample.errorCode = sample.errorCodeValid ? 255 : 0;
      device.result = Status::Ok();
      if (scenario == 1) device.result = Status::Error(Err::CO2_SENSOR_ERROR, "sensor", 255);
      if (scenario == 2) {
        sample.errorCodeReadStatus = Status::Error(Err::NACK, "detail read failed", 77);
        device.result = sample.errorCodeReadStatus;
      }
      if (scenario == 3) {
        sample.valueReadStatus = Status::Error(Err::NACK, "value read failed", 88);
        device.result = sample.valueReadStatus;
      }
      std::printf("CASE %u:%u\\n", implementation, scenario);
      formatters[implementation](scenario % 2 == 0);
    }
    assert(device.fastReads == 2 && device.averageReads == 2);
  }
}
'''
        with tempfile.TemporaryDirectory(prefix="ee871-checked-cli-") as directory:
            cpp = pathlib.Path(directory) / "formatter.cpp"
            executable = pathlib.Path(directory) / "formatter.exe"
            cpp.write_text(source, encoding="utf-8")
            build = subprocess.run(
                [compiler, "-std=c++17", "-I", str(ROOT / "include"), str(cpp), "-o", str(executable)],
                capture_output=True, text=True, timeout=60,
            )
            self.assertEqual(0, build.returncode, build.stdout + build.stderr)
            run = subprocess.run([str(executable)], capture_output=True, text=True, timeout=10)
            self.assertEqual(0, run.returncode, run.stdout + run.stderr)
        captures = re.split(r"CASE \d:\d\n", run.stdout)[1:]
        self.assertEqual(8, len(captures))
        for scenario in range(4):
            self.assertEqual(captures[scenario], captures[4 + scenario])
        expected = (("OK", 0), ("CO2_SENSOR_ERROR", 255), ("NACK", 77), ("NACK", 88))
        for scenario, capture in enumerate(captures[:4]):
            parsed = runner.parse_status(capture)
            self.assertEqual(1, len(parsed["statuses"]))
            self.assertEqual(expected[scenario], (parsed["status"]["name"], parsed["status"]["detail"]))
            self.assertIn("Checked sample valid: " + ("yes" if scenario == 0 else "no"), capture)
            if scenario == 3:
                self.assertNotIn("Raw CO2:", capture)
                self.assertIn("Status read: attempted=no, valid=no", capture)
                self.assertNotIn("Status read result:", capture)
            else:
                self.assertIn("Raw CO2: 65535 ppm", capture)
            if scenario == 0 or scenario == 3:
                self.assertIn("Error code read: attempted=no, valid=no", capture)
                self.assertNotIn("Error code read result:", capture)
            if scenario == 1:
                self.assertIn("Error code: 255", capture)
            if scenario == 2:
                self.assertIn("CO2 error: yes", capture)
                self.assertIn("Error code read: attempted=yes, valid=no", capture)
                self.assertIn("detail read failed", capture)
                self.assertNotIn("  Error code:", capture)

    def test_scanner_cannot_demote_incompatible_identity(self) -> None:
        self.check_mutation(
            "lastError[addr].code != EE871::Err::NOT_SUPPORTED",
            "true", "never demote NOT_SUPPORTED",
        )

    def test_scanner_error_retention_native(self) -> None:
        # Compile the actual decision block from each example so the runtime
        # regression tests the shipped condition, not a copied implementation.
        compiler = shutil.which("g++")
        self.assertIsNotNone(compiler, "Native scanner regression requires g++")
        functions = []
        for name, relative in (
            ("arduino", "examples/common/E2Diagnostics.h"),
            ("idf", "examples/idf/basic_bringup/main/main.cpp"),
        ):
            source = arduino.strip_cpp_non_code((ROOT / relative).read_text(encoding="utf-8"))
            scanner = arduino.extract_section(source, "void scanAddresses", "struct TimingResult")
            block = re.search(r"if\s*\(\s*lastError\[addr\].*?lastError\[addr\]\s*=\s*st;\s*\}", scanner, re.S)
            self.assertIsNotNone(block)
            functions.append(
                f"EE871::Status {name}(EE871::Status previous, EE871::Status st) {{\n"
                "EE871::Status lastError[1] = {previous}; const int addr = 0;\n"
                + block.group() + "\nreturn lastError[0];\n}"
            )
        source = '#include "EE871/Status.h"\n#include <cassert>\n' + "\n".join(functions)
        source += '''
int main() {
  using EE871::Err;
  using EE871::Status;
  const auto incompatible = Status::Error(Err::NOT_SUPPORTED, "wrong subgroup", 8);
  const auto nack = Status::Error(Err::NACK, "absent");
  const Err laterErrors[] = {Err::BUS_STUCK, Err::TIMEOUT, Err::PEC_MISMATCH, Err::NACK};
  using Retain = Status (*)(Status, Status);
  const Retain implementations[] = {arduino, idf};
  for (Retain retain : implementations) {
    for (Err code : laterErrors) {
      auto result = retain(incompatible, Status::Error(code, "later fault", 99));
      assert(result.code == Err::NOT_SUPPORTED && result.detail == 8);
      assert(result.msg == incompatible.msg);
    }
    assert(retain(Status::Ok(), nack).code == Err::NACK);
    assert(retain(nack, incompatible).code == Err::NOT_SUPPORTED);
    const auto timeout = Status::Error(Err::TIMEOUT, "stretch");
    assert(retain(nack, timeout).code == Err::TIMEOUT);
    assert(retain(timeout, nack).code == Err::TIMEOUT);
    assert(retain(nack, Status::Ok()).ok());
  }
}
'''
        with tempfile.TemporaryDirectory(prefix="ee871-scanner-") as directory:
            cpp = pathlib.Path(directory) / "scanner.cpp"
            executable = pathlib.Path(directory) / "scanner.exe"
            cpp.write_text(source, encoding="utf-8")
            build = subprocess.run(
                [compiler, "-std=c++17", "-I", str(ROOT / "include"), str(cpp), "-o", str(executable)],
                capture_output=True, text=True, timeout=60,
            )
            self.assertEqual(0, build.returncode, build.stdout + build.stderr)
            run = subprocess.run([str(executable)], capture_output=True, text=True, timeout=10)
            self.assertEqual(0, run.returncode, run.stdout + run.stderr)

    def test_scanner_cannot_count_ack_only_responses(self) -> None:
        for increment in ("found ++;", "++ found;"):
            self.check_mutation("candidate.end();", f"candidate.end(); {increment}", "ACK-only")

    def test_libtest_requires_production_read(self) -> None:
        self.check_mutation("driver.readControlByte(", "readByteRaw(", "production control-byte path")

    def test_libtest_rejects_raw_traffic_alongside_production_read(self) -> None:
        self.check_mutation(
            "driver.readControlByte(tests[i].mainCmd, data);",
            "driver.readControlByte(tests[i].mainCmd, data); sendStart(cfg);",
            "raw diagnostic call",
        )

    def test_libtest_explains_health_effects(self) -> None:
        self.check_mutation(
            "Reads are tracked; OFFLINE returns the latched status without bus traffic.",
            "", "explain tracked reads",
        )

    def test_timing_rejects_old_candidates_and_commented_correct_list(self) -> None:
        self.check_mutation(
            "{995, 500, 250, 200, 150, 100}",
            "{1000, 500, 250, 200, 150, 100, 75, 50}; // timings[] = {995, 500, 250, 200, 150, 100}",
            "six in-spec candidates",
        )

    def test_timing_requires_data_setup_in_frequency(self) -> None:
        self.check_mutation(
            "1000000.0f / (10.0f + 2.0f * clockUs)",
            "1000000.0f / (2.0f * clockUs)", "10 us data setup",
        )


if __name__ == "__main__":
    unittest.main()
