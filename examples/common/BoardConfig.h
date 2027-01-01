// Pins of the examples, for Arduino and ESP-IDF. Change them for your board.
#pragma once

// The probe that the examples use, 0 as delivered. Also as build define.
#ifndef EE871_E2_ADDRESS
#define EE871_E2_ADDRESS 0
#endif

namespace board {

constexpr int E2_DATA = 6;
constexpr int E2_CLOCK = 7;
constexpr unsigned char E2_ADDRESS = EE871_E2_ADDRESS;
static_assert(EE871_E2_ADDRESS >= 0 && EE871_E2_ADDRESS <= 7, "An E2 address goes from 0 to 7");

}  // namespace board
