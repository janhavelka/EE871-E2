"""Tests the plan of run_ee871_hil.py on this PC, against the shipped console with a model of the probe. Needs g++ (or CXX).
Usage: python tools/test_ee871_plan.py [part of a name ...], or --program FILE to build only the program."""
import contextlib
import io
import os
import sys
import tempfile
from pathlib import Path

from run_ee871_hil import plan
from testkit import cli, ports
from testkit.plan_test import SETTINGS, Run, main

ROOT = Path(__file__).resolve().parents[1]
CONSOLE, PROGRAM = "examples/common/Ee871Console.cpp", "test/hil/program.cpp"
COMMIT = "0123456789abcdef0123456789abcdef01234567"         # of program.cpp


def probe(functions, modes, special, adjust, points, global_date, co2_date, others=0, here=0):
    """Bench file and program for a probe with these support bytes, and for more probes on the wires."""
    names = ("functions", "modes", "special", "adjust", "points", "global_date", "co2_date")
    values = (functions, modes, special, adjust, points, global_date, co2_date)
    bench = dict(probe=dict(start_addr=str(here), group="0x0367", subgroup="0x09", **{name: f"0x{value:02x}" for name, value in zip(names, values)}),
                 other_devices=[dict(addr=str((here + 1 + i) & 7), name="another EE871", general_call_ok=True) for i in range(others)])
    return dict(bench=bench, arguments=(SETTINGS, bytes(values).hex(), str(others)))


KEPT = (SETTINGS,)
FULL = (0xF7, 0x03, 0x01, 0x08, 0x08, 0x01, 0x08)
NOTHING = (0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00)
FRAME, PORT = "  wires.beforeStart = [&] {", "  ModelPort port(wires);"       # of program.cpp: before each frame, and the line of the ESP32
CO2 = ("--full", "--soak-cycles", "100")


def writes_nothing(function, name):
    """The console says that the value is stored, but never sends it."""
    begin = f"Result {function}(Call& c) {{"
    return Run(f"{name} writes nothing", CONSOLE, begin, f"{begin} c.effect(Effect::Changed); c.verified(true); return {{}};", "readback", **probe(*FULL))


def line(code):
    """What the serial line of the ESP32 does."""
    return dict(file=PROGRAM, old=PORT, new=f"  struct : ModelPort {{ using ModelPort::ModelPort; {code} }} port(wires);")


def when(command, number, code):
    """What happens on the wires before this command runs for the n-th time."""
    return line(f"""std::string typed;
    int n = 0;
    int read() override {{
      const int c = ModelPort::read();
      if (c == NONE) return c;  // also in the middle of a line
      if (c != '\\n') return typed += static_cast<char>(c), c;
      auto& chip = wires_.chip;
      if (typed.find(" {command} *") != typed.npos && ++n == {number}) {{ {code} }}
      (void)chip;
      typed.clear();
      return c;
    }}""")


RUNS = [
    # ---------------------------------------------------------------- good boards
    Run("good probe", arguments=KEPT),
    Run("a probe that can do everything", **probe(*FULL)),
    Run("a probe that can do nothing", **probe(*NOTHING)),
    Run("a probe that takes a new address at its next start", PROGRAM, "probe.setDeviceAddress(probe.memory(cmd::CUSTOM_BUS_ADDRESS));", "", **probe(*FULL)),
    Run("all eight addresses are in use", **probe(*FULL, others=7)),
    Run("a probe at address 3, and another one at 4", "examples/common/BoardConfig.h", "#define EE871_E2_ADDRESS 0", "#define EE871_E2_ADDRESS 3", **probe(*FULL, others=1, here=3)),
    Run("one of 100 fast values is refused", **when("read fast", 7, "chip.nackNextReadMainCommand(0xC);"), options=CO2, arguments=KEPT),
    Run("the driver had an error before the run", PROGRAM, "  console.start();\n", """  console.start();
  uint16_t ppm = 0;
  probe.nackNextReadMainCommand(0xC);
  (void)console.driver.readCo2Fast(ppm);
"""),
    Run("one fast value of stress is refused", **when("stress 300", 1, "chip.nackNextReadMainCommand(0xC);"), arguments=KEPT),
    Run("the probe is still warming up", **when("flags", "n", "chip.setStatus(n < 4 ? 8 : 0);"), arguments=KEPT),
    # ---------------------------------------------------------------- the console says something that is not true
    *(writes_nothing(*x) for x in (("setInterval", "interval"), ("setFactor", "factor"), ("setFilter", "filter"), ("setMode", "mode"), ("setOffset", "offset"), ("setGain", "gain"),
                                   ("setPoints", "calpoints"), ("setCo2Date", "date co2"), ("setGlobalDate", "date global"), ("setPartName", "partname"), ("setPartBytes", "partname hex"),
                                   ("setAddress", "setaddr"))),
    Run("reg write writes nothing", CONSOLE, "return stored(c, chip().customWrite(address, argument<uint8_t>(c, 1)));", "c.effect(Effect::Changed), c.verified(true); return {};", "restore"),
    Run("interval loses its tenths", CONSOLE, "writeMeasurementInterval(argument<uint16_t>(c, 0))", "writeMeasurementInterval(static_cast<uint16_t>(c.integer(0) / 10 * 10))", "readback"),
    Run("interval shows seconds", CONSOLE, 'c.value("interval_ds", ds,', 'c.value("interval_ds", ds / 10,', "interval"),
    Run("date changes day and month", CONSOLE, "{argument<uint8_t>(c, 0), argument<uint8_t>(c, 1), argument<uint8_t>(c, 2)}", "{argument<uint8_t>(c, 0), argument<uint8_t>(c, 2), argument<uint8_t>(c, 1)}", "date global"),
    Run("config shows the gain as the offset", CONSOLE, "showOffset, showGain, showPoints", "showOffset, showOffset, showPoints", "value"),
    Run("gain without a confirm", CONSOLE, 'Row("gain", "<0..65535>", Class::Stored, "adjust", "Set the gain of CO2, 32768 is 1", setGain).change(ADJUSTMENT).example("gain 32768 confirm")',
        'Row("gain", "<0..65535>", Class::Setting, "adjust", "Set the gain of CO2, 32768 is 1", setGain)', "help"),
    Run("reg write takes the bus address", CONSOLE, "  if (address == cmd::CUSTOM_BUS_ADDRESS) return", "  if (address == cmd::CUSTOM_BUS_ADDRESS && c.integer(1) > 7) return", "wrong words"),
    Run("reg reads the next byte", CONSOLE, "chip().customRead(argument<uint8_t>(c, 0), value)", "chip().customRead(static_cast<uint8_t>(c.integer(0) + 1), value)", "bytes"),
    Run("word changes its bytes", CONSOLE, "chip().readU16(argument<uint8_t>(c, 0), argument<uint8_t>(c, 1), value)", "chip().readU16(argument<uint8_t>(c, 1), argument<uint8_t>(c, 0), value)", "bytes"),
    Run("probe looks at the used address", CONSOLE, "answer(lookAt(address, app->next.clockLowUs))", "answer(lookAt(app->next.deviceAddress, app->next.clockLowUs))", "identity"),
    Run("init keeps the old clock", CONSOLE, "app->next.clockLowUs = app->next.clockHighUs = argument<uint16_t>(c, 0);", "app->next.clockLowUs = argument<uint16_t>(c, 0);", "driver settings"),
    Run("end does nothing", CONSOLE, "Result end(Call&) {\n  chip().end();", "Result end(Call&) {", "stop and start"),
    Run("invalidate does nothing", CONSOLE, "return answer(chip().invalidateDeviceState());", "return {};", "unknown probe"),
    Run("selftest hides what is missing", CONSOLE, "missing += isMissing;", "", "driver settings"),
    Run("stress takes one sample less", CONSOLE, "for (uint32_t i = 0; i < count && c.keepGoing(); ++i) {\n    e2::Co2", "for (uint32_t i = 1; i < count && c.keepGoing(); ++i) {\n    e2::Co2", "driver settings"),
    Run("stress mix does not stop", CONSOLE, "i < count && c.keepGoing(); ++i) {\n    const Check&", "i < 9999999 && (c.keepGoing(), true); ++i) {\n    const Check&", "no_done"),
    # ---------------------------------------------------------------- the probe or the wires do something wrong
    Run("another kind of probe than the bench file says", arguments=(SETTINGS, "83000008080108"), found_by="chip"),
    Run("another device with an E2 bus", PROGRAM, "  probe.setMv3(812);", "  probe.setMv3(812), probe.setSubgroup(0x0A);", "chip"),
    Run("a second probe", arguments=(SETTINGS, "93000008080108", "1"), found_by="identity"),
    Run("the probe starts again in the soak", **when("read", 7, "chip.setStatus(8), chip.setMv3(0), chip.setMv4(0);"), found_by="co2", arguments=KEPT),
    Run("the probe stays in its warm up", **when("flags", 1, "chip.setStatus(8);"), found_by="warm up", arguments=KEPT),
    Run("a fast value is refused two times in a row", **when("read fast", 7, "chip.nackNextReadMainCommand(0xC, 2);"), options=CO2, found_by="co2", arguments=KEPT),
    Run("two of 100 fast values are refused", **when("read fast", 7, "chip.nackNextReadMainCommand(0xC), n = 0;"), options=CO2, found_by="co2", arguments=KEPT),
    Run("one average is refused", **when("read", 7, "chip.nackNextReadMainCommand(0xE);"), options=CO2, found_by="co2", arguments=KEPT),
    Run("one status byte is refused", **when("flags", 7, "chip.nackNextReadMainCommand(0x7);"), options=CO2, found_by="co2", arguments=KEPT),
    Run("one wrong bit in the soak", **when("flags", 5, "wires_.wrongFrame = wires_.frames + 1, wires_.wrongClock = 12, wires_.isFromProbe = true;"), found_by="co2", is_short=True, arguments=KEPT),
    Run("an impossible CO2 value", **when("read", 7, "chip.setMv4(9000);"), found_by="co2"),
    Run("the probe is gone during stress", **when("stress 300", 1, "chip.setDevicePresent(false);"), found_by="driver settings"),
    Run("the data wire stays low", **when("busreset confirm", 1, "chip.setSdaStuckLow(true);"), found_by="bus reset"),
    Run("the probe refuses one byte of the gain", **when("gain 32000 confirm", 1, "chip.failNextWriteToAddress(0x5B);"), found_by="gain"),
    Run("one byte of the part name cannot change", PROGRAM, FRAME, f"{FRAME} probe.setMemory(0xB5, '1');", "partname"),
    Run("the filter changes by itself", **when("gain 32000 confirm", 1, "chip.setMemory(0xD3, 9);"), found_by="restore"),
    # no setting, so only the look at all bytes finds it
    *(Run(f"{name} changes", **when("gain 32000 confirm", 1, f"chip.setMemory({place}, 9);"), found_by="memory") for name, place in
      (("the serial number", "0xA3"), ("a support byte", "0x07"), ("a reserved byte", "0x20"), ("the last byte", "0xFF"))),
    Run("the error code changes", **when("gain 32000 confirm", 1, "chip.setMemory(0xC1, 9);"), arguments=()),
    # ---------------------------------------------------------------- the ESP32 or its line does something wrong
    Run("the ESP32 starts again", PROGRAM, "  port.run([&] {\n    console.poll();", """  while (probe.memory(cmd::CUSTOM_CO2_GAIN_H) == 0x80) console.poll();
  Ee871Console second(console.board);
  second.start();
  port.run([&] {
    second.poll();""", "restart"),
    # the second byte of a record. Without the end of its line the runner waits for the record and says no_done
    Run("a byte is lost", **line("""size_t sent = 0;
    bool isLost = false;
    size_t write(const char* data, size_t size) override {
      sent += size;
      if (isLost || sent < 20000 || *data != '@') return ModelPort::write(data, size);
      isLost = true;
      return ModelPort::write(data, 1) + ModelPort::write(data + 2, size - 2) + 1;
    }"""), found_by="stream"),
    Run("the firmware is from another commit", PROGRAM, '"0123456789abcdef', '"1123456789abcdef', "identity"),
    # ---------------------------------------------------------------- what happens after the answer to a command
    Run("Ctrl+C after a stored value", stop=("ctrl_c", "interval 30.5 confirm"), arguments=KEPT),
    Run("Ctrl+C at a new address", stop=("ctrl_c", "setaddr 7 confirm"), **probe(*FULL)),
    Run("port lost after a date", stop=("port_lost", "date global 26 12 31 confirm"), arguments=KEPT),
    Run("port lost at another clock", stop=("port_lost", "clock 250"), arguments=KEPT),
    Run("runner killed after a stored value", stop=("restore-from", "calpoints 400 2000 confirm"), arguments=KEPT),
    Run("runner killed after a raw byte", stop=("restore-from", "reg write 0xb0 0x68 confirm"), arguments=KEPT),
    Run("runner killed at a new address", stop=("restore-from", "setaddr 7 confirm"), **probe(*FULL)),
    Run("Ctrl+C without a driver", stop=("ctrl_c", "end"), arguments=KEPT),
    Run("port lost without the state of the probe", stop=("port_lost", "invalidate"), arguments=KEPT),
    Run("runner killed after a bus reset", stop=("release", "busreset confirm"), arguments=KEPT),
]

SCRIPT, BENCH, OPTIONS = "tools/run_ee871_hil.py", "docs/hil/bench.example.json", ("--full", "--soak-cycles", "20")


def on_one_console(program, folder):
    """Nobody starts the ESP32 again between two runs, so the driver still knows its last error and its last write. The whole plan as new, after a good
    run, stopped by Ctrl+C, and after that. Returns what is wrong."""
    boards, stop = [], ""

    class Board(ports.ProgramPort):
        def open(self):
            return bool(self.link) or super().open()

        def close(self):
            """The console goes on."""

        def write(self, line):
            super().write(line)
            self.interrupts.count += bool(stop) and f" {stop} *" in line

    def same_board(*how):
        boards[:] = boards or [Board(*how)]
        _, boards[0].person, boards[0].interrupts, boards[0].note = how
        return boards[0]

    cli.ProgramPort = same_board
    os.environ.update(HOME=str(folder), USERPROFILE=str(folder))        # the claim of the board lies there
    for name, stop, wanted in (("first run", "", 0), ("second run", "", 0), ("run with Ctrl+C", "gain 32000 confirm", 3), ("run after Ctrl+C", "", 0)):
        with contextlib.redirect_stdout(io.StringIO()) as said:
            code = cli.main(dict(normal=plan), ROOT / SCRIPT, ["--bench", str(ROOT / BENCH), "--framework", "arduino", "--expect-commit", COMMIT, "--out", str(folder), *OPTIONS,
                                                              "--program", program])
        if code != wanted:
            break
    boards[0].link.close()
    return "" if code == wanted else f"{name}: exit code {code}\n{said.getvalue()[-3000:]}"


if __name__ == "__main__":
    def programs(args):
        return main(ROOT, SCRIPT, BENCH, RUNS, COMMIT, options=OPTIONS, never_sent=["command color <on|off>"], args=args,
                    sources=["src/EE871.cpp", "examples/common/testkit/testkit_console.cpp", "examples/common/E2Bus.cpp", CONSOLE, PROGRAM],
                    flags=["-std=c++17", "-O1", "-Iinclude", "-Iexamples", "-Iexamples/common", "-Iexamples/common/testkit"])

    bad = programs(sys.argv[1:])
    if not sys.argv[1:]:
        with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as name:
            programs(["--program", f"{name}/console.exe"])
            wrong = on_one_console(f"{name}/console.exe", Path(name))
        print(f"{'BAD ' if wrong else 'good'} four runs on one console {wrong}")
        bad = bad or bool(wrong)
    sys.exit(bad)
