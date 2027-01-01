# EE871 console on ESP-IDF

The same diagnostic console as the Arduino example, as a native ESP-IDF project. Its
commands are in the [library README](../../../README.md#console-commands).

## Wiring

- DATA GPIO 6, CLOCK GPIO 7, address 0. Change them in `examples/common/BoardConfig.h`.
- The E2 bus is no I2C. The example switches both pins itself, open drain.
- Pull-ups outside of the ESP32 are needed: 4.7 kOhm to 100 kOhm, bus high at 3.6 to
  5.2 V (recommended 4.5 to 5.0 V), so also an open-drain level shifter. The cable has
  at most 10 m.

Check the connector and the supply of your probe in the
[protocol reference](../../../docs/EE871_E2_Protocol_and_Register_Map.md).

## Build and run

From the repository root with ESP-IDF 6.0.1 or 6.1:

```sh
idf.py -C examples/idf/basic_bringup set-target esp32s3 build
idf.py -C examples/idf/basic_bringup -p PORT flash monitor
```

`esp32s2` is the other target. The console comes over the USB port of the chip. The
files `sdkconfig.defaults*` select it and give the console enough buffer and stack.

## Limits

It is a diagnostic tool for one owner of the two wires, no production bus manager.
A command that stores waits with `vTaskDelay()`, and during this time only `cached`
commands run. The bits themselves are a busy wait. The
[hardware test guide](../../../docs/EE871_E2_HIL_RUNNER.md) says how to test a board
with it, the [ESP-IDF guide](../../../docs/IDF_PORT.md) how to use the driver in your
own project.
