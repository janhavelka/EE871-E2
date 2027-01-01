// The shipped console with a model of the probe as a program on stdin and stdout. tools/test_ee871_plan.py runs the plan against it.
// Usage: program [file for the settings [bytes 07h, 08h, 09h, 03h to 06h of the probe in hex [how many more probes on the wires]]]
#include <string>

#include "../test_console/ModelBoard.h"
#include "common/BoardConfig.h"
#include "common/Ee871Console.h"
#include "common/testkit/testkit_program.h"

namespace {

namespace cmd = EE871::cmd;
constexpr uint8_t PLACES[] = {7, 8, 9, 3, 4, 5, 6};
std::string what = "93000008080108";  // the probe of docs/hil/bench.example.json

void fill(EE871Test::FakeE2Transport& probe, uint8_t address) {
  for (size_t i = 0; i < sizeof PLACES; ++i) probe.setMemory(PLACES[i], static_cast<uint8_t>(std::stoi(what.substr(2 * i, 2), nullptr, 16)));
  for (uint8_t i = 0; i < 3; ++i) probe.setMemory(i, "\1\4\4"[i]);
  for (uint8_t i = 0; i < 16; ++i) probe.setMemory(static_cast<uint8_t>(cmd::CUSTOM_PART_NAME_START + i), static_cast<uint8_t>("EE871-HV1       "[i]));
  probe.setMemory(cmd::CUSTOM_CO2_GAIN_H, 0x80);
  probe.setMemory(cmd::CUSTOM_BUS_ADDRESS, address);
  probe.setDeviceAddress(address);
  probe.setMv3(812);
  probe.setMv4(805);
}

/// The time of the model. Waits of the driver take no real time, waits for the next command do. The runner cancels a job after some real time, so
/// a command that takes more than a minute goes on in real time, else a fast PC would end it before.
class ModelPort : public testkit::ProgramPort {
 public:
  explicit ModelPort(ModelWires& wires) : wires_(wires) {}
  uint32_t now() override { return static_cast<uint32_t>(wires_.us / 1000); }
  int read() override {
    const int c = ProgramPort::read();
    if (c == '\n') lineUs_ = wires_.us;
    return c;
  }
  void sleep() override {
    wires_.us += 1000;
    quiet_ = wires_.frames == seen_ ? quiet_ + 1 : 0;
    seen_ = wires_.frames;
    const bool isLong = wires_.us - lineUs_ > 60000000;
    if (quiet_ <= 400 && ++pauses_ % 64 && !isLong) return;  // longer than a flash write. The second one: a long job can be cancelled
    std::fflush(stdout);
    for (int ms = isLong ? 50 : 1; ms > 0; --ms) waitForLine();  // a job pauses each 50 ms
  }

 protected:
  ModelWires& wires_;

 private:
  uint64_t lineUs_ = 0;  // when the last line came
  uint32_t seen_ = 0, quiet_ = 0, pauses_ = 0;
};

}  // namespace

int main(int argc, char** argv) {
  ModelWires wires;
  auto& probe = wires.chip;
  if (argc > 2) what = argv[2];
  fill(probe, board::E2_ADDRESS);
  for (int i = argc > 3 ? std::atoi(argv[3]) : 0; i > 0; --i) fill(wires.others.emplace_back(), static_cast<uint8_t>((board::E2_ADDRESS + i) & 7));
  ModelPort port(wires);
  Ee871Console console({port, wires, "0123456789abcdef0123456789abcdef01234567", "clean", board::E2_ADDRESS});

  // One line with all that a run can change, at the start and after each change: the flash, then what console and driver know
  std::FILE* const file = argc > 1 ? std::fopen(argv[1], "w") : nullptr;
  std::string last;
  const auto note = [&] {
    if (!file) return;
    std::string line;
    for (int i = 0; i < 256; ++i) line += std::to_string(probe.memory(static_cast<uint8_t>(i))) + ' ';
    const EE871::Config &next = console.next, &used = console.driver.getConfig();
    for (const EE871::Config* c : {&next, &used}) line += "addr " + std::to_string(c->deviceAddress) + " clock " + std::to_string(c->clockLowUs) + " retries " + std::to_string(c->readNackRetries) + ' ';
    line += "driver " + std::to_string(static_cast<int>(console.driver.state())) + " known " + std::to_string(console.driver.capabilitiesKnown()) + " dirty " + std::to_string(console.driver.persistentConfigDirty());
    if (line == last) return;
    std::fprintf(file, "%s\n", line.c_str());
    std::fflush(file);
    last = line;
  };
  // The real probe takes a new address at some time after the write, nobody says when. This one takes it at once
  wires.beforeStart = [&] { probe.setDeviceAddress(probe.memory(cmd::CUSTOM_BUS_ADDRESS)); };
  console.start();
  note();
  port.run([&] {
    console.poll();
    note();
  });
}
