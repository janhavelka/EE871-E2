# EE871-E2 Hardware Test Guide

`tools/run_ee871_hil.py` tests a probe on a board over the console of the examples.
It sends every command, compares the answers and all settings, puts the old settings
back and ends with one verdict. Results lie in `hil_logs/`, which Git ignores. What
was tested on hardware until now is in the
[validation matrix](EE871_E2_HARDWARE_VALIDATION_MATRIX.md). The present console and
plan have run only against a model of the probe on a PC.

## What to wire

One EE871 with the E2 interface at DATA GPIO 6 and CLOCK GPIO 7, through an open-drain
level shifter, with pull-ups of 4.7 kOhm to 100 kOhm on the side of the probe, supply
and ground. Other pins are in `examples/common/BoardConfig.h`. Nobody has to do anything
during the run. Keep the probe in normal room air, because the CO2 values must lie in
the ranges of the bench file.

No other master may use the two wires during the run.

## The bench file

Copy `docs/hil/bench.example.json` from the repository to a place outside of it, one
file for each probe, and change:

| Field | What to write |
| --- | --- |
| `board` | The six digits that `version` shows as `board` |
| `label` | Your name for the board, as it is written on it |
| `target` | `esp32s3` or `esp32s2` |
| `dtr` | `true` for the ESP32-S2 with Arduino, whose USB port sends nothing without DTR, else `false` |
| `part` | Type of the probe as its label says |
| `probe` | What the command `probe` shows. `start_addr` is the address in the firmware. For another one than 0 build it with the define `EE871_E2_ADDRESS` |
| `supply_mv`, `wiring` | What you measured and connected |
| `other_devices` | Every other probe on the wires as `{"addr": "1", "name": "second EE871", "general_call_ok": true}`. The last part is needed with the class `bus`, which only sends nine clocks and a STOP |
| `allowed_classes` | Leave out what nobody may do with this probe: `stored` writes its settings, `address` its address |
| `ranges` | Lowest and highest CO2 value that the air around the probe can have |
| `operator` | Your initials |

The bytes `functions` to `co2_date` say which settings the probe has. The plan writes
only those, and tests that the driver refuses the others.

## Run a target

Flash the console from a clean checkout, close every terminal and run from this same
checkout (`python -m pip install pyserial` is needed for a port):

```text
python tools/run_ee871_hil.py --bench <BENCH_FILE> --dry-run --full
python tools/run_ee871_hil.py --bench <BENCH_FILE> --port <PORT> --framework arduino --full
```

The first line opens nothing and lists every command. `--framework esp-idf` is for the
ESP-IDF example. `--help` lists all options.

| Option | What it allows |
| --- | --- |
| none | Only reads. The status byte is read too, and that can start a measurement |
| `--allow-setting` | Settings of the driver, for example its clock |
| `--allow-bus` | Nine clocks and a STOP |
| `--allow-stored` | Settings in the flash of the probe. Each one is written, compared and put back |
| `--allow-address` | Another bus address, if the probe can have one, and back. Every other probe on the wires must stand in `other_devices`, because one that measures at this moment can be overlooked |
| `--full` | All that the bench file allows |
| `--soak-cycles <N>`, `--soak-seconds <S>` | A longer soak, up to 7 days. Each cycle reads both CO2 values and the status |
| `--command-limit-s <S>` | The limit for commands without their own one, 5 s. It also counts for the write-back of a setting, see below |
| `--max-writes <N>` | Most writes to one place in the flash in one run, 10. No document of the probe names a number |

| Verdict | Exit code | Meaning |
| --- | --- | --- |
| PASS | 0 | Everything that the options allow ran and was good, and the settings are as before |
| FAIL | 1 | Board, probe or library did something wrong, for example a restart or a late answer |
| BLOCKED | 2 | Nothing was tested, for example wrong firmware or a wrong bench file |
| INCONCLUSIVE | 3 | Nobody can tell, for example after Ctrl+C or a lost port |

`result.json` in `hil_logs/<run_id>/` has every step, and in `not_tested` what this run
says nothing about. Store the result of the newest full run for each target and
framework as `docs/hil/<run_id>.json` and add a line to the validation matrix.

The runner opens the port once. If opening it or anything else restarts the ESP32, the
run ends with FAIL, because each start has its own number. Between two runs nobody has
to start the ESP32 again.

## What the plan knows about the probe

- After power on the value is 0 ppm and the status says error for about 5 s. The plan
  waits up to 15 s for a good status. Later a 0 or an error fails the soak, so it finds
  a restart of the probe alone.
- A healthy probe can refuse the fast CO2 value with a NACK. In the soak of July 30 it
  refused 11 of 480 fast reads (2.3 %), one read a minute, and never the average or the
  status. The soak of this plan reads the fast value once in a cycle and asks once again
  after a NACK, but at most in 1 % of its cycles, which is the limit of the shared runner.
  With the 2.3 % of July 30 the case `co2` fails. How often a probe refuses at one read each
  2 s is not known. `asked_again` in `result.json` counts it. With fewer than 100 cycles the
  runner never asks again. Each other refused read fails the soak at once. The jobs
  `stress` and `stress mix` run with two retries of the driver, which `health` counts.
- The last case `memory` reads all 256 bytes again and compares them with those of the
  start, so it also finds a write to a wrong place. It leaves out `0xc1`, the code of the
  last error, and `0xd9`, which says if an auto adjustment runs, because the probe changes
  both by itself. If the case fails, the result names the places.
- Right after `pointer` the probe answers also at a wrong address, with a wrong
  checksum. This was seen on September 11. So the plan always reads the byte first.
- A value that was just written is the setting, not the result: a new interval or
  filter changes the CO2 value only with the next measurements.

## When a run was stopped

- After Ctrl+C or a lost port the runner puts the settings back itself. If it was
  killed, start it again with `--restore-from <FOLDER>`. `restore: equal` says that the
  settings are back, also if the run says FAIL.
- If this run says BLOCKED `chip`, or `restore: open` with NOT_INITIALIZED in `result.json`,
  then the driver does not run at the address of the probe. This happens for example if
  the ESP32 was started again while the probe had another address. Type `scan`, `addr` with
  the address that it shows, and `init`. Then start the runner with `--restore-from` again.
- If `scan` then still shows the other address, the probe takes the old one only at its
  next start. Switch the probe off and on, type `addr` with the old address and `init`,
  and start a new run.
- The part name is 16 bytes, and writing it back takes 3 s. If the probe holds the clock
  for long it can need more than the limit of 5 s. Then use `--command-limit-s 10`.

## On this PC

`python tools/test_ee871_plan.py` runs the same plan against the console with a model of
the probe: good probes with many and few functions, one fault each that must not
pass, runs that are stopped in the middle, and four runs on one console. CI runs it too.
With `--program <FILE>` it only builds this console, which the runner takes with its own
`--program <FILE>`. This is no hardware evidence.

## What the first runs on a board must show

- How often the probe refuses the fast value at one read each 2 s: `asked_again`.
- Which of the 256 bytes change by themselves. On a real probe only 30 were compared until
  now. If `memory` fails, read the named places some times with `reg`. One that changes
  without a write belongs into `CHANGE_ALONE` in `tools/run_ee871_hil.py`.
- When a probe takes a new address, at once or at its next start. The probe of the tests
  until now cannot change its address.

## What only a person with instruments can see

- Levels, edges and the clock stretching of the probe need an oscilloscope.
- The accuracy of CO2 needs a reference.
- A probe that refuses a write with a very short clock pulse at its last acknowledge
  looks refused, but can have stored the byte. Sign: the command says NACK and
  `effect=none`, and the next read shows the new value.
- If the probe loses the pointer of both passes of a custom read, the driver reads
  another byte. Sign: a setting shows a possible but wrong value one time, without an
  error, and the next read shows the right one.
