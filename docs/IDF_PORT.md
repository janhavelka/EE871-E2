# ESP-IDF integration guide

The library is a C++17 ESP-IDF component for ESP32-S2 and ESP32-S3. The
[component manifest](https://github.com/janhavelka/EE871-E2/blob/main/idf_component.yml) requires ESP-IDF 6.0.1 or later;
[CI](https://github.com/janhavelka/EE871-E2/blob/main/.github/workflows/ci.yml) builds the native diagnostic example for both
targets using ESP-IDF 6.0.1 and 6.1. Build and hardware results belong in the
[validation matrix](EE871_E2_HARDWARE_VALIDATION_MATRIX.md); support metadata and
a configured CI job do not establish hardware qualification for an application.

## Component and application boundary

The root [CMakeLists.txt](https://github.com/janhavelka/EE871-E2/blob/main/CMakeLists.txt) registers `src/EE871.cpp` and the
public `include/` directory and requires C++17. The core has no Arduino or
ESP-IDF dependencies. It implements E2 framing, PEC validation, bounded timing,
identity and feature checks, persistent-write verification, and driver health.

An application supplies open-drain GPIO callbacks through `EE871::Config`.
The driver never configures pins, pull-ups, peripheral handles, tasks, or locks.
EE871 E2 uses GPIO-style signaling; it cannot use the hardware I2C peripheral.

The adapter for the two pins remains example code:

| File | Purpose |
| --- | --- |
| [examples/common/E2Gpio.h](https://github.com/janhavelka/EE871-E2/blob/main/examples/common/E2Gpio.h) | The two pins with the GPIO driver of ESP-IDF, for both frameworks. |
| [examples/common/E2Bus.h](https://github.com/janhavelka/EE871-E2/blob/main/examples/common/E2Bus.h) | Connects the pins to the callbacks of the driver and remembers the last 32 frames. |
| [examples/idf/basic_bringup/main/main.cpp](https://github.com/janhavelka/EE871-E2/blob/main/examples/idf/basic_bringup/main/main.cpp) | `app_main` with the console, 20 lines. |

The [IDF contract checker](https://github.com/janhavelka/EE871-E2/blob/main/tools/check_idf_example_contract.py) keeps the two
examples the same console. Its [PC test](https://github.com/janhavelka/EE871-E2/blob/main/test/test_console/test_console.cpp) runs
every command against a model of the probe.

## Build and flash the diagnostic example

Use an initialized ESP-IDF environment and run these commands from the
repository root:

```sh
idf.py -C examples/idf/basic_bringup set-target esp32s3 build
idf.py -C examples/idf/basic_bringup flash monitor
```

For ESP32-S2, replace `esp32s3` with `esp32s2` in the first command. Select the
serial port with `-p PORT` when necessary. Changing targets reconfigures the
example build; retain any application-specific configuration before doing so.

The example project locates the library through
`EXTRA_COMPONENT_DIRS "../../.."`. Its main component names no dependencies, so it sees
all components. The main component of your project names them:

```cmake
idf_component_register(
  SRCS "main.cpp"
  REQUIRES "EE871-E2" esp_driver_gpio esp_rom freertos
)
```

The component has the name of its folder, here `EE871-E2`. For your own project add
the library folder to `EXTRA_COMPONENT_DIRS` or place it under `components/`. The
core component needs no framework component. Name those that your adapter uses in
your own component.

See the [example README](../examples/idf/basic_bringup/README.md) for the wiring
and the [library README](../README.md#console-commands) for the commands.

## GPIO adapter contract

`E2Gpio` sets up both pins and `E2Bus::connect()` writes the callbacks into the
`Config`. In the console both also keep a trace. A product needs only five small
callbacks for its pins. Keep the object behind `busUser` alive until `end()`.

- Configure both lines as `GPIO_MODE_INPUT_OUTPUT_OD`. The input buffer must
  stay enabled so `gpio_get_level()` can observe idle levels and clock stretching.
  Set the level to 1 before, else the pin pulls its wire low for a moment.
- A callback level of `false` pulls the line low; `true` releases it for the
  external pull-up. Read callbacks return the physical line level.
- Use `esp_rom_delay_us()` for `delayUs`. Protocol signaling, polling of the clock
  and the optional 1 ms pause before a retry stay on this path.
- Give `delayMs` a `vTaskDelay()`, so that other tasks run during the long waits
  after a write: `vTaskDelay(pdMS_TO_TICKS(ms) + 1)` with at least 1000 ticks per
  second, else round up first. The extra tick is for a start just before the next
  tick. Without `delayMs` the driver calls `delayUs(1000)` for each millisecond.
  `yield` is called after each slice and can stay empty.
- External pull-ups are required. Those in the ESP32 are too weak and go to 3.3 V.
- Callbacks are bounded and must not recursively call the driver. GPIO setup
  failures are reported before `begin()`; the line callbacks themselves have no
  `esp_err_t` return channel.

Use a bidirectional open-drain level shifter between 3.3 V ESP32 GPIOs and the
sensor-side E2 bus. The sensor-side pull-ups are 4.7 kOhm to 100 kOhm, with bus
high at 3.6-5.2 V (recommended 4.5-5.0 V). Keep cable length within the 10 m
guideline. Consult the [protocol reference](EE871_E2_Protocol_and_Register_Map.md) and
retained vendor documentation for the full electrical requirements.

## Timing, ownership, and recovery

Use one owner task or externally serialize every driver operation and all
other users of the physical E2 lines. The adapter provides no mutex. Retain
ownership throughout synchronous calls, including quiet waits and callbacks.
Bus operations are task-context only; persistent writes can occupy the caller
through flash stretching, commit waits and verification.

The diagnostic example uses 100 us clock-low/high times, a 25 ms per-bit
stretch limit, a 35 ms byte deadline, 150/300 ms custom/interval write waits,
and the default 350 ms flash STOP/reset allowance. Ordinary reads and volatile
pointer writes keep the ordinary STOP limit. `readNackRetries` remains zero.

A call blocks its task for the whole time. At the default clock a checked sample
needs about 19 ms, or 48 ms when the probe reports an error and the error code
is read too. Custom memory is read twice: 1 byte needs about 29 ms, 16 bytes
217 ms, the whole memory 3.2 s. A write of one byte needs about 187 ms, the
interval 358 ms, the part name 3 s. Clock stretching and GPIO time come on top.
The bit timing is a busy wait, so a long read holds its core. See the
[time per call](EE871_E2_Protocol_and_Register_Map.md#36-time-per-call).

Only post-write quiet waits use the optional millisecond/yield callbacks.
The default 10 ms slices preserve the configured requested total; valid slice
sizes are 1..50 ms. Delay precedes yield, including the final partial slice;
zero waits invoke neither. Protocol signaling, flash STOP stretching and the
fixed retry pause still use microsecond timing. The adapter's tick rounding
above avoids under-waiting, but scheduler and callback overhead can increase
elapsed time. Void callbacks cannot report failure or let the core verify
elapsed time; no hardware scheduler or watchdog improvement is established.

The console gives the driver the time with `tick()` before each call. It has no
production sampling or automatic recovery policy. The application owns
warm-up, freshness, status-read side effects and explicit recovery. OFFLINE is
a label and refuses no call. A good transfer returns to READY.

The framework-independent contracts are maintained in the library README:

- [Timing and blocking](../README.md#timing-and-blocking): callback limits,
  bounded read retries and caller-owned scheduling overhead.
- [Persistent configuration writes](../README.md#persistent-configuration-writes):
  dirty-state retention, cache-only operation evidence, and coherence resync
  versus verification of the requested outcome.
- [Requested-delay bounds](../README.md#programmatic-requested-delay-bounds):
  the calculation behind the console command `bounds`.

## Verification

Run the framework and CLI checks from the repository root:

```sh
python tools/check_core_timing_guard.py
python tools/check_driver_tables.py
python tools/check_cli_contract.py
python tools/check_idf_example_contract.py
python tools/testkit/check_copy.py
python tools/test_ee871_plan.py
```

On Windows, use the repository's VS Code-managed PlatformIO wrapper for host
tests and Arduino builds:

```powershell
.\scripts\pio.cmd test -e native
.\scripts\pio.cmd run -e ex_bringup_s3
.\scripts\pio.cmd run -e ex_bringup_s2
```

Native IDF builds use the `idf.py` commands above or the CI matrix. Record the
commit and actual target results when qualifying a candidate. Arduino hardware
evidence does not establish that the native IDF adapter was hardware-tested.
The [validation matrix](EE871_E2_HARDWARE_VALIDATION_MATRIX.md) records completed
scenarios and the remaining gaps; the [hardware test guide](EE871_E2_HIL_RUNNER.md)
says how to test a board.
