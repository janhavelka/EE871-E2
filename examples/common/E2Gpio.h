// The wires of an E2 bus on two pins, for Arduino and ESP-IDF. E2 is no I2C, so Wire and the I2C driver cannot be used.
// The bus needs pull-ups outside of the ESP32.
#pragma once

#include <driver/gpio.h>
#include <esp_rom_sys.h>

#include <initializer_list>

#include "E2Bus.h"

class E2Gpio final : public E2Lines {
 public:
  /// False: a pin cannot pull a wire low, or both are the same one. Then both wires look low.
  bool begin(int dataPin, int clockPin) {
    if (!GPIO_IS_VALID_OUTPUT_GPIO(dataPin) || !GPIO_IS_VALID_OUTPUT_GPIO(clockPin) || dataPin == clockPin) return false;
    for (const int pin : {dataPin, clockPin}) {
      (void)gpio_set_level(static_cast<gpio_num_t>(pin), 1);  // first, else the pin pulls the wire low for a moment
      gpio_config_t config = {};
      config.pin_bit_mask = 1ULL << pin;
      config.mode = GPIO_MODE_INPUT_OUTPUT_OD;  // without INPUT the level would always read as low
      if (gpio_config(&config) != ESP_OK) return false;
    }
    data_ = static_cast<gpio_num_t>(dataPin);
    clock_ = static_cast<gpio_num_t>(clockPin);
    return true;
  }
  void setClock(bool high) override { set(clock_, high); }
  void setData(bool high) override { set(data_, high); }
  bool clock() override { return isHigh(clock_); }
  bool data() override { return isHigh(data_); }
  void delayUs(uint32_t us) override { esp_rom_delay_us(us); }

 private:
  static void set(gpio_num_t pin, bool high) {
    if (pin != GPIO_NUM_NC) (void)gpio_set_level(pin, high);
  }
  static bool isHigh(gpio_num_t pin) { return pin != GPIO_NUM_NC && gpio_get_level(pin) != 0; }

  gpio_num_t data_ = GPIO_NUM_NC, clock_ = GPIO_NUM_NC;
};
