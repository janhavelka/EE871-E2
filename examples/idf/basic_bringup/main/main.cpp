// Diagnostic console of the EE871 on ESP-IDF. Its commands are in examples/common/Ee871Console.cpp.
#include "BoardConfig.h"
#include "E2Gpio.h"
#include "Ee871Console.h"
#include "testkit/testkit_port.h"

namespace {
testkit::BoardPort port;
E2Gpio lines;
Ee871Console console({port, lines, EE871::GIT_COMMIT, EE871::GIT_STATUS, board::E2_ADDRESS});
}  // namespace

extern "C" void app_main() {
  port.begin();
  (void)lines.begin(board::E2_DATA, board::E2_CLOCK);  // the console tells an error
  console.start();
  while (true) console.poll();
}
