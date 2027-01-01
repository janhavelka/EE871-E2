// Diagnostic console of the EE871 on Arduino. Its commands are in examples/common/Ee871Console.cpp.
#include <Arduino.h>

#include "../common/BoardConfig.h"
#include "../common/E2Gpio.h"
#include "../common/Ee871Console.h"
#include "../common/testkit/testkit_port.h"

namespace {
testkit::BoardPort port;
E2Gpio lines;
Ee871Console console({port, lines, EE871::GIT_COMMIT, EE871::GIT_STATUS, board::E2_ADDRESS});
}  // namespace

void setup() {
  port.begin();
  (void)lines.begin(board::E2_DATA, board::E2_CLOCK);  // the console tells an error
  console.start();
}

void loop() { console.poll(); }
