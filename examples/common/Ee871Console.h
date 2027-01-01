// Diagnostic console of the EE871, one source for Arduino, ESP-IDF and the PC test.
#pragma once

#include <EE871/EE871.h>

#include "E2Bus.h"
#include "testkit/testkit_console.h"

/// What the main program gives to the console.
struct Ee871Board {
  testkit::Port& port;
  E2Lines& lines;
  const char* commit;     // 40 digits or "unknown"
  const char* gitStatus;  // clean, dirty or unknown
  uint8_t address = 0;    // of the probe at the start
};

/// One object per program, because the rows of the table reach it through a pointer.
class Ee871Console {
 public:
  explicit Ee871Console(const Ee871Board& mainBoard);

  /// Starts the driver. Port and wires must have begun. Nothing is written to the probe.
  void start();
  /// One turn of the loop.
  void poll() { console.poll(); }
  /// For the PC test.
  static const testkit::Row* table(size_t& rows);

  // ---------------------------------------------------------------- for the rows
  /// Lets the console read its input between two frames, and tells it what could have been stored.
  class ReportedBus final : public E2Bus {
   public:
    ReportedBus(E2Lines& itsLines, testkit::Console& itsConsole) : E2Bus(itsLines), console_(itsConsole) {}

   private:
    void onIdle() override;
    void onFrame(const E2Frame& frame) override;

    testkit::Console& console_;
  };

  const Ee871Board board;
  const testkit::Identity identity;
  testkit::Console console;
  ReportedBus bus;
  EE871::EE871 driver;
  EE871::Config next;  // for the next init
};
