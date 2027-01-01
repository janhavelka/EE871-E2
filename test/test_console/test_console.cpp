// The shipped console on the PC with a modelled probe: every row, every frame lost or wrong once, a stop at any time, a
// probe that is gone. "--write" writes the stored session and the list of commands in README.md.
#include <unity.h>

#include <cstdlib>
#include <map>

#include "../testkit/testkit_rig.h"
#include "ModelBoard.h"
#include "common/Ee871Console.h"

using namespace testkit;
namespace cmd = EE871::cmd;

void setUp() {}
void tearDown() {}

namespace {

const std::string ROOT = folderOf(__FILE__) + "../../";
bool isWriting = false;

Table table() {
  size_t rows = 0;
  const Row* const first = Ee871Console::table(rows);
  return {first, first + rows};
}

/// A board with one probe and somebody at its port. Only the newest one works, because the rows reach it through a pointer.
struct Bench {
  ModelWires wires;
  Rig rig{[this] { return static_cast<uint32_t>(wires.us / 1000); }, [this] { wires.delayUs(1000); }, [this] { console.poll(); }};
  Ee871Console console{{rig, wires, "0123456789abcdef0123456789abcdef01234567", "clean", 0}};
  std::string startText;

  explicit Bench(const std::function<void(Bench&)>& before = nullptr) {
    auto& probe = wires.chip;
    for (size_t i = 0; i < 16; ++i) probe.setMemory(static_cast<uint8_t>(cmd::CUSTOM_PART_NAME_START + i), static_cast<uint8_t>("EE871-HV1       "[i]));
    for (size_t i = 0; i < 16; ++i) probe.setMemory(static_cast<uint8_t>(cmd::CUSTOM_SERIAL_START + i), static_cast<uint8_t>("1234567890ABCDEF"[i]));
    probe.setMemory(0x00, 1);
    probe.setMemory(0x01, 4);
    probe.setMemory(0x02, 4);
    probe.setMemory(0x05, 1);
    probe.setMemory(0x06, 8);
    probe.setMemory(cmd::CUSTOM_CO2_GAIN_H, 0x80);
    probe.setMv3(812);
    probe.setMv4(805);
    if (before) before(*this);
    console.start();
    startText = rig.say("");
  }
  /// So that "result" has something to show.
  Bench& used() { return rig.ask("flags"), *this; }
  /// The program did not answer as expected if this is not "".
  std::string wants(const std::string& line, const std::string& part) {
    const std::string text = rig.ask(line);
    return has(text, part) ? "" : line + "\n  wanted: " + part + "\n  seen:   " + text;
  }
  std::string flash() const {
    std::string all;
    for (int i = 0; i < 256; ++i) all += static_cast<char>(wires.chip.memory(static_cast<uint8_t>(i)));
    return all;
  }
  /// Frames that can store a byte.
  uint32_t flashFrames() const {
    uint32_t n = 0;
    for (uint8_t address = 0; address < 8; ++address) n += wires.chip.controlCount(static_cast<uint8_t>(0x10 | address << 1));
    return n;
  }
  bool isFree() { return wires.chip.masterSclReleased() && wires.chip.masterSdaReleased(); }
};

#define GOOD(wrong) TEST_ASSERT_EQUAL_STRING("", std::string(wrong).c_str())
#define HAS(text, part) GOOD(has(text, part) ? std::string() : "wanted: " + std::string(part) + "\n  seen:   " + (text))
#define HAS_NO(text, part) GOOD(!has(text, part) ? std::string() : "not wanted: " + std::string(part) + "\n  seen:   " + (text))

/// The value behind the first key from there on.
std::string valueOf(const std::string& text, const std::string& key, size_t from = 0) {
  size_t at = text.find(" " + key + "=", from);
  if (at == std::string::npos) return "(none)";
  at += key.size() + 2;
  return text.substr(at, text.find_first_of(" \n", at) - at);
}
/// A value of the last end.
std::string end(const std::string& text, const std::string& key) {
  const size_t from = text.rfind(" type=done ");
  return from == std::string::npos ? "(no end)" : valueOf(text, key, from);
}

/// A program refuses a record that has a key twice. Gives the first one, or "".
std::string doubleKey(const std::string& text) {
  for (const std::string& line : linesOf(text)) {
    std::map<std::string, int> seen;
    for (size_t at = line.find(" type="); at != std::string::npos; at = line.find(' ', at + 1)) {
      const std::string key = line.substr(at + 1, line.find_first_of(" =", at + 1) - at - 1);
      if (!key.empty() && ++seen[key] > 1) return key + " twice in " + line;
    }
  }
  return "";
}

// ---------------------------------------------------------------- documents
void test_the_session_is_as_stored() {
  Bench b;
  GOOD(session(b.rig, b.startText, table(), ROOT + "test/test_console/session.txt", isWriting));
}
void test_the_readme_has_the_list_of_commands() {
  Bench b;
  GOOD(commandList(b.rig, ROOT + "README.md", isWriting));
}
void test_the_console_takes_the_commands_of_the_documents() {
  Bench b;
  GOOD(documented(b.rig, ROOT));
}

// ---------------------------------------------------------------- rows
void test_each_row_does_what_its_class_says() {
  for (const Row& row : table()) {
    const std::string line = lineOf(row);
    Bench b;
    const std::string before = b.used().flash();
    const uint32_t frames = b.wires.frames;
    const std::string text = b.rig.ask(line);
    TEST_ASSERT_EQUAL_STRING_MESSAGE("OK", end(text, "code").c_str(), line.c_str());
    GOOD(doubleKey(text));
    const bool isStored = row.cls == Class::Stored || row.cls == Class::Address;
    TEST_ASSERT_EQUAL_MESSAGE(isStored, b.flashFrames() != 0, line.c_str());
    if (!isStored) TEST_ASSERT_TRUE_MESSAGE(b.flash() == before, line.c_str());
    if (row.cls == Class::Cached) TEST_ASSERT_EQUAL_UINT32_MESSAGE(frames, b.wires.frames, line.c_str());
    TEST_ASSERT_EQUAL_STRING_MESSAGE(isStored ? "changed" : "none", end(text, "effect").c_str(), line.c_str());
    if (isStored) {
      TEST_ASSERT_EQUAL_STRING_MESSAGE("yes", end(text, "verified").c_str(), line.c_str());
      TEST_ASSERT_EQUAL_STRING_MESSAGE(std::to_string(b.flashFrames()).c_str(), end(text, "writes").c_str(), line.c_str());
    }
    TEST_ASSERT_TRUE_MESSAGE(b.isFree(), line.c_str());
    TEST_ASSERT_LESS_OR_EQUAL_UINT32_MESSAGE(100, b.rig.longestGapMs, line.c_str());
  }
}
void test_nothing_is_sent_without_confirm() {
  for (const Row& row : table()) {
    if (!needsConfirm(row.cls)) continue;
    std::string line = lineOf(row);
    line.resize(line.size() - std::string(" confirm").size());
    Bench b;
    const uint32_t frames = b.wires.frames;
    GOOD(b.wants(line, " code=CONFIRM_MISSING "));
    HAS(b.rig.say(line), "type: " + line + " confirm");
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(frames, b.wires.frames, line.c_str());
  }
}
void test_wrong_words_send_nothing() {
  Bench b;
  const uint32_t frames = b.wires.frames;
  for (const char* const line : {
           "tx 71", "tx 0x1", "tx 0x171", "tx 0x1g", "tx 0x7 1", "tx -0x1", "tx 0x71 1",                                           // (7)
           "reg write -4294967120 65 confirm", "reg write 176 -4294967231 confirm", "reg -1", "interval -4294966996 confirm",       // (8)
           "reg write 0xb0 256 confirm", "reg 256", "reg dump 255 2", "reg dump 0 0", "interval 14.9 confirm",
           "interval 3600.1 confirm", "interval nan confirm", "interval 1e2 confirm", "gain 65536 confirm", "offset 32768 confirm",
           "factor 128 confirm", "mode 4 confirm", "setaddr 8 confirm", "probe 8", "date co2 26 13 1 confirm", "date co2 26 1 32 confirm",
           "partname 12345678901234567 confirm", "partname hex 00 confirm", "calpoints 400 confirm",
           "reg write 0xc0 1 confirm", "reg write 0xd9 1 confirm"}) {
    GOOD(b.wants(line, " code=BAD_ARGUMENT "));
  }
  for (const char* const line : {"stress_extra 500", "stress_mix 5", "readfast", "interval200 confirm"}) GOOD(b.wants(line, " code=UNKNOWN_COMMAND "));  // (6)
  b.rig.type(std::string("interval 20.0\0 300 confirm\n", 27));  // (9)
  HAS(b.rig.say("interval"), "interval: 15.0 s");
  TEST_ASSERT_EQUAL_UINT32(0, b.flashFrames());
  TEST_ASSERT_EQUAL_UINT32(frames + 6, b.wires.frames);  // only those of "interval"
}
/// 0600 is 600 or refused, never octal.
void test_a_leading_zero_changes_nothing() {
  Bench b;
  GOOD(b.wants("interval 0600 confirm", " code=OK "));
  GOOD(b.wants("interval", " interval_ds=6000 "));
  GOOD(b.wants("reg 0198", " value=0x70 "));
}

// ---------------------------------------------------------------- the probe or the wires fail
void test_without_a_probe_every_row_ends_and_none_invents_a_value() {
  for (const Row& row : table()) {
    const std::string line = lineOf(row);
    Bench b;
    b.used().wires.chip.setDevicePresent(false);
    const uint32_t frames = b.wires.frames;
    const std::string before = b.flash(), text = b.rig.ask(line), code = end(text, "code");
    const bool isSilent = b.wires.frames == frames || row.cls == Class::Bus;
    const bool isSearch = line == "scan" || row.cls == Class::Cached || line == "listen 1000" || line == "pins" || line == "tx 0x71";
    TEST_ASSERT_TRUE_MESSAGE((code == "OK") == (isSilent || isSearch), (line + "\n" + text).c_str());
    TEST_ASSERT_EQUAL_STRING_MESSAGE("none", end(text, "effect").c_str(), line.c_str());
    TEST_ASSERT_TRUE_MESSAGE(b.flash() == before, line.c_str());
    HAS_NO(text, "ppm=8");
    b.wires.chip.setDevicePresent(true);
    TEST_ASSERT_TRUE(b.isFree());
    GOOD(b.wants("init", " code=OK "));
  }
}
/// The records of an answer without numbers and times of the session.
std::string valuesOf(const std::string& text) {
  std::string values;
  for (const std::string& line : linesOf(text)) {
    if (has(line, " type=row ")) values += line.substr(line.find(" type=row "), line.rfind(" *") - line.find(" type=row ")) + "\n";
  }
  return values;
}
/// One bit of each frame of each row is wrong once, on its way to the probe or back. Whatever the console then says must be true.
void test_one_wrong_bit_never_makes_a_wrong_answer() {
  struct Flip {
    bool isFromProbe;
    uint32_t clock;
  };
  // Back: acknowledge of the control byte, data, checksum. To the probe: command, address, read or write, register, data, checksum
  constexpr Flip FLIPS[] = {{true, 9}, {true, 12}, {true, 22}, {false, 2}, {false, 6}, {false, 8}, {false, 12}, {false, 22}, {false, 33}};
  uint32_t runs = 0, told = 0;
  for (const Row& row : table()) {
    const std::string line = lineOf(row);
    if (row.cls == Class::Cached) continue;
    uint32_t frames = 0;
    std::string good, flash;
    {
      Bench b;
      frames = b.wires.frames;
      good = valuesOf(b.rig.ask(line));
      frames = b.wires.frames - frames;
      flash = b.flash();
    }
    const uint32_t step = 1 + frames / 60;
    for (uint32_t frame = 1; frame <= frames; frame += step) {
      for (const Flip& flip : FLIPS) {
        Bench b;
        const std::string before = b.flash();
        b.wires.wrongFrame = b.wires.frames + frame;
        b.wires.wrongClock = flip.clock;
        b.wires.isFromProbe = flip.isFromProbe;
        const std::string text = b.rig.ask(line);
        const std::string where = line + ", frame " + std::to_string(frame) + ", clock " + std::to_string(flip.clock) + (flip.isFromProbe ? " from" : " to") + " the probe\n" + text;
        ++runs;
        const bool isOk = end(text, "code") == "OK";
        told += !isOk;
        // These rows say themselves what each look has given
        const bool isLook = line == "scan" || line == "speeds" || starts(line, "stress") || starts(line, "tx ");
        if (isOk && !isLook) TEST_ASSERT_EQUAL_STRING_MESSAGE(good.c_str(), valuesOf(text).c_str(), where.c_str());
        const std::string effect = end(text, "effect");
        if (effect == "none") TEST_ASSERT_TRUE_MESSAGE(b.flash() == before, where.c_str());
        if (end(text, "verified") == "yes") TEST_ASSERT_TRUE_MESSAGE(b.flash() == flash, where.c_str());
        if (isOk && row.cls >= Class::Stored) TEST_ASSERT_EQUAL_STRING_MESSAGE("yes", end(text, "verified").c_str(), where.c_str());
        TEST_ASSERT_TRUE_MESSAGE(b.isFree(), where.c_str());
        TEST_ASSERT_EQUAL_STRING_MESSAGE("OK", end(b.rig.ask("init"), "code").c_str(), where.c_str());
      }
    }
  }
  TEST_ASSERT_GREATER_THAN_UINT32(5000, runs);
  TEST_ASSERT_GREATER_THAN_UINT32(runs / 4, told);
}
/// "cancel" between any two frames of any row: nothing hangs, no wire stays low, and the end is true.
void test_a_stop_at_any_time_leaves_nothing_behind() {
  for (const Row& row : table()) {
    const std::string line = lineOf(row);
    if (row.cls == Class::Cached) continue;
    std::string flash;
    {
      Bench b;
      b.rig.ask(line);
      flash = b.flash();
    }
    uint32_t stops = 0;
    for (uint32_t stopAt = 1;; stopAt += 1 + stopAt / 8) {
      Bench b;
      const std::string before = b.flash();
      uint32_t frame = 0;
      b.wires.beforeStart = [&] {
        if (++frame == stopAt) b.rig.type("cancel\n");
      };
      const std::string text = b.rig.ask(line), code = end(text, "code"), where = line + ", stop at frame " + std::to_string(stopAt) + "\n" + text;
      if (frame < stopAt) break;
      TEST_ASSERT_TRUE_MESSAGE(code == "OK" || code == "CANCELLED", where.c_str());
      stops += code == "CANCELLED";
      // The driver ends a write that has begun, so each setting is the old or the new one
      TEST_ASSERT_TRUE_MESSAGE(b.flash() == before || b.flash() == flash, where.c_str());
      if (row.cls >= Class::Stored) TEST_ASSERT_TRUE_MESSAGE((end(text, "effect") == "changed") == (b.flash() == flash && b.flashFrames()), where.c_str());
      TEST_ASSERT_TRUE_MESSAGE(b.isFree(), where.c_str());
      GOOD(b.wants("init", " code=OK "));
    }
    if (line == "selftest" || line == "scan" || line == "speeds" || line == "stress 10" || line == "stress mix 50" || line == "config" || line == "resync") {
      TEST_ASSERT_GREATER_THAN_UINT32_MESSAGE(5, stops, line.c_str());
    }
  }
}
void test_a_held_wire_is_told_and_recover_works_afterwards() {
  for (const bool isClock : {true, false}) {
    const auto hold = [isClock](Bench& b, bool low) { isClock ? b.wires.chip.setHoldSclLow(low) : b.wires.chip.setSdaStuckLow(low); };
    Bench b([&](Bench& x) { hold(x, true); });
    HAS(b.startText, "init: BUS_STUCK");
    GOOD(b.wants("levels", isClock ? " clock=low data=high " : " clock=high data=low "));
    for (const char* const line : {"levels", "pins", "tx 0x71", "init", "probe 0"}) GOOD(b.wants(line, " code=BUS_STUCK "));
    TEST_ASSERT_TRUE(b.isFree());
    hold(b, false);
    GOOD(b.wants("init", " code=OK "));
    GOOD(b.wants("pins", " clock_pulled=low data_pulled=low "));
  }
}

// ---------------------------------------------------------------- single commands
void test_features_shows_the_bytes_read_now_and_caps_those_of_init() {  // (1) (2)
  Bench b;
  b.wires.chip.setMemory(cmd::CUSTOM_OPERATING_FUNCTIONS, 0x01);
  b.wires.chip.setMemory(cmd::CUSTOM_OPERATING_MODE_SUPPORT, 0x02);
  b.wires.chip.setMemory(cmd::CUSTOM_SPECIAL_FEATURES, 0x00);
  GOOD(b.wants("features", " functions=0x01 modes=0x02 special=0x00 serial_number=yes part_name=no set_address=no set_interval=no set_factor=no set_filter=no "
                           "error_code=no low_power=no e2_priority=yes auto_adjust=no "));
  GOOD(b.wants("caps", " functions=0xf7 modes=0x03 special=0x01 serial_number=yes part_name=yes set_address=yes set_interval=yes set_factor=yes set_filter=yes "
                       "error_code=yes low_power=yes e2_priority=yes auto_adjust=yes "));
  GOOD(b.wants("recover", " code=OK "));
  GOOD(b.wants("caps", " functions=0x01 modes=0x02 special=0x00 serial_number=yes part_name=no "));
  for (const uint8_t address : {0x07, 0x08, 0x09}) {
    b.wires.chip.corruptNextCustomReadPec(address);
    const std::string text = b.rig.ask("features");
    TEST_ASSERT_EQUAL_STRING("PEC_MISMATCH", end(text, "code").c_str());
    HAS_NO(text, "type=row");
  }
}
void test_another_probe_is_an_error_and_not_a_missing_value() {
  Bench b;
  b.wires.chip.setGroup(0x0366);
  b.wires.chip.setSubgroup(8);
  const std::string text = b.rig.ask("info");
  TEST_ASSERT_EQUAL_STRING("NOT_SUPPORTED", end(text, "code").c_str());
  TEST_ASSERT_EQUAL_STRING("870", end(text, "detail").c_str());
  HAS_NO(text, " group=");
  HAS_NO(text, " subgroup=");
  HAS(text, " firmware=1 ");
  HAS(b.rig.ask("scan"), " addr=0 identity=other look=NOT_SUPPORTED ");
  GOOD(b.wants("init", " code=NOT_SUPPORTED detail=870 "));
}
void test_selftest_runs_each_read_and_judges_it_alone() {  // (3) (4)
  {
    Bench b;
    b.wires.chip.corruptNextCustomReadPec(cmd::CUSTOM_OPERATING_FUNCTIONS);
    const std::string text = b.rig.ask("selftest");
    HAS(text, " functions=PEC_MISMATCH ");
    HAS(text, " modes=OK ");
    TEST_ASSERT_EQUAL_STRING("PEC_MISMATCH", end(text, "code").c_str());
    TEST_ASSERT_EQUAL_STRING("23", end(text, "good").c_str());
    TEST_ASSERT_EQUAL_STRING("0", end(text, "missing").c_str());
  }
  struct Case {
    uint8_t support, mode;
    const char *look, *code;
  };
  for (const Case& c : {Case{0, 0, "none", "OK"}, {0, 1, "none", "OK"}, {1, 0, "OK", "OK"}, {1, 1, "OK", "OK"}, {1, 2, "OUT_OF_RANGE", "OUT_OF_RANGE"},
                        {2, 1, "OUT_OF_RANGE", "OUT_OF_RANGE"}, {2, 2, "OK", "OK"}, {3, 3, "OK", "OK"}, {3, 4, "OUT_OF_RANGE", "OUT_OF_RANGE"}}) {
    Bench b([&](Bench& x) {
      x.wires.chip.setMemory(cmd::CUSTOM_OPERATING_MODE_SUPPORT, c.support);
      x.wires.chip.setMemory(cmd::CUSTOM_OPERATING_MODE, c.mode);
    });
    const std::string text = b.rig.ask("selftest"), where = std::to_string(c.support) + " " + std::to_string(c.mode) + "\n" + text;
    TEST_ASSERT_TRUE_MESSAGE(has(text, std::string(" mode=") + c.look + " "), where.c_str());
    TEST_ASSERT_EQUAL_STRING_MESSAGE(c.code, end(text, "code").c_str(), where.c_str());
    TEST_ASSERT_EQUAL_STRING_MESSAGE(c.look == std::string("none") ? "1" : "0", end(text, "missing").c_str(), where.c_str());
  }
}
void test_the_error_register_says_that_it_can_be_old() {  // (5)
  Bench b;
  b.wires.chip.setMemory(cmd::CUSTOM_ERROR_CODE, 1);
  const uint32_t looks = b.wires.chip.controlCount(0x71);
  const std::string text = b.rig.say("error");
  HAS(text, "error_code: 1\n");
  HAS(text, "It counts only while flags says co2_error: yes");
  TEST_ASSERT_EQUAL_UINT32(looks, b.wires.chip.controlCount(0x71));
  HAS_NO(b.rig.say("read"), "error_code");
  b.wires.chip.setStatus(cmd::STATUS_CO2_ERROR_MASK);
  const std::string read = b.rig.ask("read");
  HAS(read, " co2_error=yes error_code=1 ");
  HAS_NO(read, " co2_ppm=805 ");
  TEST_ASSERT_EQUAL_STRING("CO2_SENSOR_ERROR", end(read, "code").c_str());
}
void test_trace_shows_reads_and_writes_as_they_were() {  // (10) (11)
  Bench b;
  b.rig.ask("pointer 7");
  b.rig.ask("tx 0x51");
  b.rig.ask("tx 0x13");
  b.rig.ask("filter 1 confirm");
  const std::string text = b.rig.say("trace");
  HAS(text, "50000757 aaaa ok\n  51f748 aan ok\n  13 n none\n");  // the ESP32 does not acknowledge the checksum
  HAS(text, "10d301e4 aaaa ok\n");
}
/// The frames that E2Bus sees are those that the probe sees, also if the probe holds the clock. (12) (13)
void test_trace_and_tx_work_with_a_held_clock() {
  Bench b;
  for (uint8_t clock = 1; clock <= 28; ++clock) {
    b.wires.chip.stretchClockReleaseAfter(clock, 2000);
    const std::string text = b.rig.ask("tx 0x11");
    HAS(text, " bytes=116778 ");
    HAS(text, " pec=ok ");
    b.wires.chip.stretchClockReleaseAfter(clock, 2000);
    GOOD(b.wants("control 1", " value=0x67 "));
    HAS(b.rig.say("trace"), "116778 aan ok\n  116778 aan ok\n[I]");
  }
  b.wires.chip.stretchClockReleaseAfter(5, 30000);
  GOOD(b.wants("tx 0x11", " code=BUS_STUCK "));
  TEST_ASSERT_TRUE(b.isFree());
}
/// Each read has its own time, also in the middle of a job. (16)
void test_health_shows_the_time_of_the_last_transfer() {
  Bench b;
  b.rig.ask("stress mix 200");
  const long now = static_cast<long>(b.wires.us / 1000), ok = std::atol(valueOf(b.rig.ask("health"), "last_ok_ms").c_str());
  TEST_ASSERT_GREATER_THAN(10000, now);
  TEST_ASSERT_GREATER_THAN(now - 100, ok);
}
void test_offline_is_only_a_label() {
  Bench b;
  b.wires.chip.setDevicePresent(false);
  for (int i = 0; i < 6; ++i) GOOD(b.wants("flags", " code=NACK "));
  GOOD(b.wants("status", " state=OFFLINE "));
  b.wires.chip.setDevicePresent(true);
  GOOD(b.wants("read", " co2_ppm=805 "));
  GOOD(b.wants("status", " state=READY "));
}
void test_only_cached_rows_run_during_a_write() {
  Bench b;
  const std::string text = b.rig.ask("partname probe 1 confirm", {"status", "interval 20 confirm", "trace"});
  HAS(text, " type=accepted cmd=partname ");
  HAS(text, " cmd=status code=OK ");
  HAS(text, " cmd=interval code=BUSY ");
  HAS(text, " cmd=trace code=OK ");
  TEST_ASSERT_EQUAL_STRING("OK", end(text, "code").c_str());
  TEST_ASSERT_EQUAL_STRING("16", end(text, "writes").c_str());
}

// ---------------------------------------------------------------- the address
/// The specification does not say when the probe takes its new address. isNow: with the next frame, else after power off and on.
void takeAddress(Bench& b, bool isNow) {
  if (!isNow) return;
  b.wires.beforeStart = [&b] { b.wires.chip.setDeviceAddress(b.wires.chip.memory(cmd::CUSTOM_BUS_ADDRESS)); };
}
void test_setaddr_says_which_address_works_now() {
  {
    Bench b;
    takeAddress(b, true);
    const std::string text = b.rig.ask("setaddr 3 confirm");
    HAS(text, " old_addr=0 old_answers=no new_addr=3 new_answers=yes ");
    TEST_ASSERT_EQUAL_STRING("OK", end(text, "code").c_str());
    TEST_ASSERT_EQUAL_STRING("changed", end(text, "effect").c_str());
    TEST_ASSERT_EQUAL_STRING("yes", end(text, "verified").c_str());
    GOOD(b.wants("addr", " addr=3 used=3 "));
    GOOD(b.wants("status", " state=READY addr=3 dirty=no "));
    GOOD(b.wants("read", " co2_ppm=805 "));
  }
  {
    Bench b;
    takeAddress(b, false);
    HAS(b.rig.say("setaddr 3 confirm"), "takes the new address when it is switched off and on");
    GOOD(b.wants("addr", " addr=0 used=0 "));
    GOOD(b.wants("read", " co2_ppm=805 "));
    GOOD(b.wants("setaddr", " stored_addr=3 "));
  }
  {
    Bench b;
    const std::string text = b.rig.ask("setaddr 0 confirm");
    TEST_ASSERT_EQUAL_STRING("OK", end(text, "code").c_str());
    HAS_NO(text, "old_addr");
  }
}
void test_setaddr_writes_nothing_if_the_new_address_is_not_free() {
  Bench b;
  b.wires.chip.setDeviceAddress(0xFF);  // answers at all of them
  const std::string text = b.rig.ask("setaddr 3 confirm");
  TEST_ASSERT_EQUAL_STRING("ADDRESS_IN_USE", end(text, "code").c_str());
  TEST_ASSERT_EQUAL_STRING("none", end(text, "effect").c_str());
  TEST_ASSERT_EQUAL_UINT32(0, b.flashFrames());
}
/// Whatever happens after the write went out, the text names the way back, and no address is given for sure.
void test_setaddr_with_a_lost_answer_tells_what_to_do() {
  for (const bool isNow : {true, false}) {
    for (const uint32_t clock : {27, 36}) {
      Bench b;
      takeAddress(b, isNow);
      b.wires.isFromProbe = true;
      b.wires.wrongClock = clock;
      const auto take = b.wires.beforeStart;
      b.wires.beforeStart = [&b, take] {
        if (take) take();
        if (!b.flashFrames()) b.wires.wrongFrame = b.wires.frames;  // the last one is the write
      };
      const std::string text = b.rig.say("setaddr 3 confirm");
      HAS(text, "setaddr: ");
      HAS_NO(text, "setaddr: OK");
      if (has(text, "effect=none")) continue;
      HAS(text, "Switch the probe off and on and type scan");
    }
  }
}

}  // namespace

int main(int argc, char** argv) {
  isWriting = argc > 1 && std::string(argv[1]) == "--write";
  UNITY_BEGIN();
  RUN_TEST(test_the_session_is_as_stored);
  RUN_TEST(test_the_readme_has_the_list_of_commands);
  RUN_TEST(test_the_console_takes_the_commands_of_the_documents);
  RUN_TEST(test_each_row_does_what_its_class_says);
  RUN_TEST(test_nothing_is_sent_without_confirm);
  RUN_TEST(test_wrong_words_send_nothing);
  RUN_TEST(test_a_leading_zero_changes_nothing);
  RUN_TEST(test_without_a_probe_every_row_ends_and_none_invents_a_value);
  RUN_TEST(test_one_wrong_bit_never_makes_a_wrong_answer);
  RUN_TEST(test_a_stop_at_any_time_leaves_nothing_behind);
  RUN_TEST(test_a_held_wire_is_told_and_recover_works_afterwards);
  RUN_TEST(test_features_shows_the_bytes_read_now_and_caps_those_of_init);
  RUN_TEST(test_another_probe_is_an_error_and_not_a_missing_value);
  RUN_TEST(test_selftest_runs_each_read_and_judges_it_alone);
  RUN_TEST(test_the_error_register_says_that_it_can_be_old);
  RUN_TEST(test_trace_shows_reads_and_writes_as_they_were);
  RUN_TEST(test_trace_and_tx_work_with_a_held_clock);
  RUN_TEST(test_health_shows_the_time_of_the_last_transfer);
  RUN_TEST(test_offline_is_only_a_label);
  RUN_TEST(test_only_cached_rows_run_during_a_write);
  RUN_TEST(test_setaddr_says_which_address_works_now);
  RUN_TEST(test_setaddr_writes_nothing_if_the_new_address_is_not_free);
  RUN_TEST(test_setaddr_with_a_lost_answer_tells_what_to_do);
  return UNITY_END();
}
