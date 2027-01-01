# EE871 E2 Protocol + Register Map (Implementation Reference)

This guide covers the wired EE871 CO2 probe with E2 interface. The EE871
addendum lists models up to 10,000 ppm. The digital interface guide also
lists a **5% CO2 (50,000 ppm)** variant. Check the ordered model. The driver
returns the full unsigned 16-bit value and the application enforces its range.

Reviewed 2026-12-26 against the vendor documents in Section 14.
See the [validation matrix](EE871_E2_HARDWARE_VALIDATION_MATRIX.md) for
tested firmware, bench results and limitations.

---

## 1) Quick mental model

E2 is a **2-wire synchronous, open-drain** bus (Clock + Data + GND), similar in electrical principles to I2C/SMBus but with:
- **Much slower clock** (500...5000 Hz)
- **Different "addressing"** embedded into the first byte ("Control Byte")
- **Checksum ("PEC")** appended to every transfer
- Slave **can clock-stretch** (hold clock low) up to 25 ms after any bit

E2 is master-driven: the **slave never initiates** communication.

---

## 2) Physical layer (wiring + electrical levels)

### 2.1 Signals
- **Clock (SCL/CLK)**: driven by master, open-drain with pull-up
- **Data (SDA/DATA)**: bidirectional, open-drain with pull-up
- **GND**: reference potential

From the E2 specification:
- Both lines are **open-drain** and pulled up to operating voltage via resistors; idle = HIGH.  
- Change of DATA level is allowed **only while clock is LOW**, except for START/STOP.  
- START = DATA falling edge while clock HIGH; STOP = DATA rising edge while clock HIGH.

### 2.2 EE871 connector / pins (M12x1)
From EE871 user guide ("Modbus / E2" wiring diagram):
- **Pin 1:** GND  
- **Pin 2:** +UB (supply)  
- **Pin 3:** DATA  
- **Pin 4:** CLOCK

Confirm this mapping against the ordered E2 probe drawing. The Modbus variant
uses different pin assignments; wireless-system specifications do not define
the wired E2 driver's range or behavior.

### 2.3 Voltage levels and limits (E2 spec)
Let VDD be the E2 bus pull-up voltage.

**Electrical levels (E2 Interface Specification v4.1):**
- Input high threshold: **VIH >= 0.8 × VDD** (max VIH = VDD + 0.3 V)
- Input low threshold: **VIL <= 0.2 × VDD** (or <=0.8 V, whichever is smaller)
- Output low level: **VOL <= 0.7 V @ IOL = 0.5 mA**
- Line capacitance to ground: **Cline <= 1 nF** (example condition @ Rup = 22 kΩ)

AN1611-1 Section 2 and the EE871 addendum (p. 1) specify **3.6–5.2 V**
for bus high, with **4.5–5.0 V** recommended. The pull-up rail sets that
level. Use a bidirectional open-drain level shifter that allows clock
stretching between this bus and a 3.3 V MCU.

### 2.4 Pull-ups and bus constraints
- Use **4.7–100 kΩ** for the EE871. The generic E2 range starts at 1 kΩ.
  Count parallel pull-ups on each line when determining the effective
  resistance (E2 v4.1, p. 4).
- Clock frequency depends on line capacitance + pull-ups.
- EE871 E2 cable length guideline: **<= 10 m**.

### 2.5 Probe supply and communication load

The wired EE871 user guide (p. 2) specifies **4.75...7.5 VDC** probe supply and
average current from **120 uA at a 1 h interval to 4.3 mA at 15 s**. The probe
supply (+UB) and E2 pull-ups have separate limits. A shared rail must
satisfy both, so keep it within **4.75–5.2 V** including supply tolerance.
Size the supply for the ordered probe's peak current.

AN1611-1 describes communication as a separate power state. Unnecessary bus
traffic can prevent return to sleep; applications own polling and power policy.

---

## 3) Timing requirements (what the master must respect)

### 3.1 Clock frequency
- **fCLK = 500...5000 Hz**
- Minimum times:
  - **tCLKH >= 100 us** (clock high)
  - **tCLKL >= 100 us** (clock low)

### 3.2 START condition timing
From the E2 spec (bit transfer description):
- Create START by pulling **DATA HIGH->LOW while CLK is HIGH**
- Wait **>= 4 us**
- Then pull **CLK LOW** to begin shifting the first data bit (MSB first)

The driver waits `max(startHoldUs, 100)` us after observing CLK high
before pulling DATA low. It then waits `startHoldUs`. This preserves
the minimum clock-high time between frames even with 4 us holds
(E2 v4.1 pp. 4–5). CLK must be high immediately before and after the DATA
edge, else the probe has seen no START and the driver returns `BUS_STUCK`.

At STOP the driver checks CLK immediately before and after releasing DATA.
A low sample releases both lines and returns `BUS_STUCK` unless an earlier
error takes precedence. The STOP helper makes no further CLK check after
the final hold. Flash programming can extend CLK low then.

### 3.3 Bit validity / sampling
- Data must be **stable during the HIGH phase of CLK**
- DATA transitions are allowed only during **CLK LOW**, except START/STOP.
- The driver samples DATA in the middle of the high phase. If CLK is low then,
  the level means nothing and the call returns `BUS_STUCK`.

### 3.4 Clock stretching ("Clock Low Extension")
The slave may hold CLK LOW:
- Up to **25 ms after every transmitted data bit**
- Total transmission time for a complete byte must not exceed **35 ms**

Your master must therefore:
- When releasing CLK to HIGH, **read back CLK** (or wait until it actually becomes HIGH)
- Apply timeouts: per-bit stretch timeout <= 25 ms; per-byte timeout <= 35 ms

In this library, ordinary read and volatile `0x50` pointer-write STOPs use
`Config::bitTimeoutUs` (default 25 ms). Direct custom-memory write STOPs use
`flashStretchTimeoutUs` at every supported device address; explicit bus reset
also uses that longer budget because a flash commit may still be pending.
The default flash budget is 350 ms and the accepted range is 300 ms to 5 s.
START and byte transfers retain their ordinary bit/byte limits. The flash
STOP allowance does not replace the bounded post-write delay and readback
verification described in Section 10.

### 3.5 Requested-delay calculation

`EE871::EE871::operationTimingBound()` is a pure calculation from explicit `Config`,
available before initialization with no callbacks installed. It returns a
checked `uint64_t` microsecond sum in `OperationTimingBound::requestedDelayUs`,
without issuing protocol operations. The [README derivation](../README.md#programmatic-requested-delay-bounds)
maps every selector to current transfer paths, including address/range checks.
The console of the examples shows it with `bounds`.

The contract is the sum of maximum requested protocol waits/delays under the
configured callback contract. Byte budgets already include nominal setup,
high/low and ACK/NACK phases. Ordinary STOP includes a full low phase and uses
the bit timeout; direct-write STOP uses the separate flash allowance. Failure
cleanup also contributes STOP. Reset reserves nine flash-tolerant releases and
one flash-tolerant STOP. Quiet-wait slices retain their exact configured sum.

Default bounds are 155,610 us per ordinary read, 190,610 us per volatile
pointer write, and 3,502,110 us per reset. A confirmed single custom byte
requires two pointer frames and two reads, bounded by 692,440 us with
defaults. Each allowed control-NACK retry adds
at most 85,610 us plus its fixed 1,000 us pause to an eligible final read;
identity/custom reads and writes do not acquire retries. Compound selectors
include support checks, readback, the checked sample's possible error-detail
path, and every one of 256 potential resync targets. Unknown capabilities use
the conservative supported path. Callback execution and optional callback
overhead, scheduler preemption and latency are outside the sum; applications
own those additional bounds for any wall-clock admission decision. No measured
electrical timing, sensor readiness or completed calibration is implied.

### 3.6 Time per call

A call blocks for this time at the default clock (100 us low, 100 us high),
without clock stretching and GPIO time. Custom memory is read twice, so these
calls need twice the frames. The upper limits are in the
[README](../README.md#programmatic-requested-delay-bounds).

| Call | Frames | Time |
| --- | ---: | ---: |
| `readStatus()` | 1 | 6 ms |
| `readCo2Fast()`, `readCo2Average()` | 2 | 13 ms |
| `readCo2FastSample()`, `readCo2AverageSample()` | 3 | 19 ms |
| The same when the probe reports an error, with the error code | 7 | 48 ms |
| `probe()` | 4 | 25 ms |
| `begin()` on a free bus | 12 | 79 ms |
| `recover()`, with a bus reset | 12 | 81 ms |
| `customRead()` of 1, 2, 16 or 256 bytes | 4, 6, 34, 514 | 29, 41, 217, 3232 ms |
| `readCo2Offset()`, `readCo2Gain()` with the support check | 10 | 70 ms |
| `readCo2CalPoints()` | 14 | 95 ms |
| `readGlobalAdjustmentDate()`, `readCo2AdjustmentDate()` | 12 | 83 ms |
| Write of one byte, with 150 ms for the flash and the readback | 5 | 187 ms |
| `writeBusAddress()` with the present address | 9 | 216 ms |
| `writeBusAddress()` with a free address | 10 | 218 ms |
| `writeMeasurementInterval()`, with 300 ms for the flash | 8 | 358 ms |
| `writeCo2Offset()`, `writeCo2Gain()` | 14 | 403 ms |
| `writeCo2CalPoints()` | 24 | 777 ms |
| `writeGlobalAdjustmentDate()`, `writeCo2AdjustmentDate()` | 19 | 590 ms |
| `writePartName()` | 80 | 2993 ms |

---

## 4) Layer 2: Byte framing, ACK/NACK, PEC

### 4.1 Byte transfer & ACK/NACK
- Transmission is in **bytes (8 bits)**, MSB first.
- Each byte is followed by an **ACK/NACK 9th bit**:
  - **ACK** = receiver pulls DATA LOW
  - **NACK** = receiver leaves DATA HIGH

### 4.2 Control Byte structure
The first transmitted byte is always the **Control Byte** sent **master -> slave**.

ControlByte bits (b7..b0):
- b7..b4: **MainCommand** (4 bits)
- b3..b1: **DeviceAddress** (3 bits, 0...7)
- b0: **R/W** (1 = Read, 0 = Write)

All control-byte examples below use device address zero. For device address
`n` in 0..7, use `base | (n << 1)` and include that encoded byte in the PEC.

### 4.3 PEC / checksum ("Packet Error Code")
Checksum byte is always the **last byte** in every transmission.

From spec:
- Checksum is the **low byte of the sum** of the bytes preceding the PEC.

Formulas:
- **Read:** `PEC = (ControlByte + DataByte) & 0xFF`
- **Write:** `PEC = (ControlByte + AddressByte + DataByte) & 0xFF`

---

## 5) Layer 3: Protocol commands (Main Commands)

### 5.1 Read Byte from Slave (generic read)
**Structure:**
`START -> ControlByte(read) -> slave ACK -> DATA -> master ACK -> PEC -> master NACK -> STOP`

Notes:
- For READ commands, b0 (R/W) in ControlByte is always **1**
- Read terminates with master **NACK** then **STOP**

**Defined read main commands (ControlByte high nibble):**
- `0x1?` Sensor type (group L-byte)  (control byte base **0x11**)
- `0x2?` Sensor type (subgroup)      (base **0x21**)
- `0x3?` Available physical measurements (base **0x31**)
- `0x4?` Sensor type (group H-byte)  (base **0x41**)
- `0x5?` Read from internal custom address (base **0x51**)  <- reads data at internal pointer
- `0x7?` Status byte (base **0x71**) <- can trigger measurement under the conditions in Sec. 8
- `0x8?`...`0xF?` Measurement value bytes:
  - 0x81 / 0x91 = MV1 low/high
  - 0xA1 / 0xB1 = MV2 low/high
  - 0xC1 / 0xD1 = MV3 low/high
  - 0xE1 / 0xF1 = MV4 low/high

If a main command is not implemented, slave may answer **0x55 or 0xFF**.

### 5.2 Write Byte to Slave
**Structure:**
`START -> ControlByte(write) -> ACK -> AddressByte -> ACK -> DataByte -> ACK -> PEC -> ACK -> STOP`

The slave acknowledges each byte, including the PEC. The master checks each
ACK, attempts STOP on a NACK and reports the failure. Verify persistent
storage separately by readback. For ACK and framing rules, see E2 v4.1
Sections 2.2.2–2.2.4 and 2.3.2.

Defined write main commands:
- `0x10` Direct write to custom area (one byte at explicit custom address)
- `0x50` Set internal custom pointer (sets pointer used by 0x51 reads)

### 5.3 Custom address pointer behavior
The pointer defaults to `0x0000` at power-up. A `0x50` command sets it to
`(AddressByte << 8) | DataByte`. For EE871 use `0x00` for the high byte.
A `0x51` read increments the pointer after each byte. The generic flowchart
also shows an increment for a direct `0x10` write, whatever becomes of its byte. Always set the pointer
explicitly before a new read block (E2 v4.1 Section 2.3.2.5 and pp. 19–20).

The probe acknowledges a write before validating its checksum (E2 v4.1
Section 2.3.2, p. 10). An acknowledged pointer update can therefore be
discarded. Reading `0xFE` and `0xFF` first requires selecting `0xFE`.
That cannot confirm a previous address. The raw `setCustomPointer()` and
`readControlByte(cmd::MAIN_CUSTOM_PTR, data)` calls leave the address
unproven. See Section 11.2 for the driver's confirmation procedure.

---

## 6) EE871: Identification, supported measurements, measurement values

### 6.1 Sensor type (group) for EE871
EE871 group value is **0x0367** (decimal 871).  
Read sequence:
- Read group LOW byte with control byte **0x11** -> returns **0x67**
- Read group HIGH byte with control byte **0x41** -> returns **0x03**
Combine: `group = low + (high<<8)`.

### 6.2 Subgroup, available physical measurements
From CO2 E2 addendum:
- Subgroup = **0x09**
- Available physical measurement bits byte = **0x08** (bit 3 set -> CO2 supported)

`begin()`, `probe()` and `recover()` require bit 3 and reject reserved
bits 4..7 with `NOT_SUPPORTED` (E2 v4.1 pp. 7–8). Bits 0..2 are allowed.
`readAvailableMeasurements()` returns the raw byte.

### 6.3 Status byte (control byte 0x71)
Status byte bit meanings match "Available physical measurements".
- For EE871, only **bit 3 (CO2)** is relevant:
  - bit3 = 0 -> last CO2 measurement OK
  - bit3 = 1 -> last measurement failed. Read error detail only if supported (Section 7.4.5).

Bits 4..7 are reserved (E2 v4.1 p. 9 and EE871 addendum p. 1).
`readStatus()` returns the raw byte. Checked samples reject a nonzero high
nibble with `OUT_OF_RANGE` before interpreting bit 3. They retain the raw
word and status, leave `ppmValid` and `co2Error` false and skip error detail.

Reading status can start a new measurement and reset the interval counter
only when the global interval is **>15 s** and the previous measurement is
**>10 s old** (AN1611-1 Sections 4 and 10; see Sec. 8).
For a checked sample, read the required measured value first and status
second, so status evaluates the last measured value. Raw MV3/MV4 APIs do not
read status or impose warm-up/freshness policy.

### 6.4 Measurement values for EE871 CO2
From the EE871 addendum (p. 1) and AN1611-1 Section 8:
- Measurement values 1 and 2: **not defined**
- **Measurement value 3:** CO2 "fast response" (raw, no averaging), unsigned 16-bit, in ppm
- **Measurement value 4:** CO2 averaged value (moving average of last 11 measurements), unsigned 16-bit, in ppm

Read any 16-bit measured value as:
1) read LOW byte (control byte for low)  
2) read HIGH byte (control byte for high)  
This "captures" the paired bytes consistently in the slave.

---

## 7) Custom memory map (register map)

Custom memory is addressed by an **8-bit address 0x00...0xFF** (some are reserved).  
To read:
1) Set pointer with 0x50  
2) Read each byte with a complete 0x51 frame and verify its PEC (Section 11.2).
3) The driver repeats both steps from the same address and compares every byte.

To write:
- Use 0x10 for direct writes. Follow Section 11.3 for verification and paired interval writes.

### 7.1 Overview / capabilities discovery
Feature bits occupy `0x03..0x09`. A set bit indicates support for that
function. Addresses `0x0A..0x3F` are reserved (E2 v4.1 Section 2.4.1, p. 12).

Key bytes:
- **0x00** Firmware main version
- **0x01** Firmware sub version
- **0x02** E2 spec version used by device
- **0x03** Offset/gain adjustment support by physical quantity; bit3 is CO2
- **0x04** Adjustment-point support by physical quantity; bit3 is CO2
- **0x05** Global adjustment date support in bit 0. Bits 1..7 are reserved.
- **0x06** Adjustment date support by physical quantity, CO2 in bit 3. Bits 4..7 are reserved.
- **0x07** Operating functions supported bits (see Sec. 7.4.1)
- **0x08** Operating mode supported bits (see Sec. 7.4.2)
- **0x09** Special features supported bits (see Sec. 7.4.3)

The driver validates `0x07..0x09` together before installing its capability
cache during `begin()` or `recover()`. Reserved bits (`0x08`, `0xFC`, and
`0xFE` respectively) cause `NOT_SUPPORTED`; transport failures retain their
original status. A failed recovery clears the cache and sets OFFLINE. Then the
typed calls that need a feature flag return `STATE_UNKNOWN`.
`readAdjustmentSupport()` reads `0x03..0x06` on demand. The four queries in
`AdjustmentSupport` each require clear reserved bits in the corresponding byte.

### 7.2 Firmware / spec identification
- `0x00` Firmware-Version main
- `0x01` Firmware-Version sub
- `0x02` E2-Spec version (e.g., 4 = spec v4)

### 7.3 Calibration/adjustment registers (Offset/Gain and points)
These exist per physical quantity; for EE871 CO2, relevant block is:

**CO2 adjustment (ppm):**
- `0x58` CO2 Offset L (signed int, unit ppm)
- `0x59` CO2 Offset H
- `0x5A` CO2 Gain L (unsigned int; gain = GainValue / 32768)
- `0x5B` CO2 Gain H
- `0x5C` CO2 point_L L (unsigned int, ppm) last "lower" adjustment point
- `0x5D` CO2 point_L H
- `0x5E` CO2 point_U L (unsigned int, ppm) last "upper" adjustment point
- `0x5F` CO2 point_U H

The generic E2 specification conditions offset/gain access on bit3 of `0x03`,
and adjustment-point access on bit3 of `0x04`. Bits4..7 of both support bytes
are reserved. The driver's typed offset/gain reads and writes check `0x03`
before touching `0x58..0x5B`. Both `readCo2CalPoints()` and
`writeCo2CalPoints()` check `0x04` before accessing `0x5C..0x5F`.
Missing CO2 support or set reserved bits return `NOT_SUPPORTED`.
Each support check uses two pointer writes and two read frames.
The point writer stores two unsigned ppm values, low byte first, without
an ordering constraint. It does not perform calibration (E2 v4.1
pp. 12–13 and Section 2.4.1.2, EE871 addendum p. 1).

**Last adjustment dates** (E2 v4.1 pp. 12, 14–15 and EE871 addendum p. 1)

| Stored year, month, day | Required support | Typed access |
| --- | --- | --- |
| Global `0x80..0x82` | `0x05 == 0x01` | `readGlobalAdjustmentDate()`, `writeGlobalAdjustmentDate()` |
| CO2 `0x8C..0x8E` | `0x06` bit 3, high nibble clear | `readCo2AdjustmentDate()`, `writeCo2AdjustmentDate()` |

The year byte counts from 2000, so 6 means 2006. Date reads preserve
the stored bytes even for invalid dates. `AdjustmentDate::isValid()`
checks only month 1..12 and day 1..31. Writes reject invalid dates before
traffic. The driver checks the relevant support byte on each typed access.
Point and date writes verify each byte separately. An uncertain operation
retains the entire target span for resync.

Raw `customRead()`/`customWrite()` do not enforce these typed capability gates;
the caller must establish that the selected register exists and permits the
requested access.

### 7.4 Operating/configuration registers

#### 7.4.1 Feature support flags: address 0x07 (bitfield)
Meaning (bit set = supported):
- bit0: E+E serial number readable
- bit1: Part name (16 bytes) readable/writable
- bit2: E2 bus address configurable (0...7)
- bit3: reserved
- bit4: Global measurement interval configurable
- bit5: Specific measurement interval configurable
- bit6: Measurement value filter configurable
- bit7: Error code available when status indicates error

#### 7.4.2 Operating mode support: address 0x08 (bitfield)
- bit0: Low power mode supported
- bit1: E2 priority supported (measurement vs comm priority)
(others reserved)

#### 7.4.3 Special features support: address 0x09 (bitfield)
- bit0: Manual "auto adjustment" supported
- bits1..7: reserved

#### 7.4.4 Device identity strings
- `0xA0...0xAF` (R): **E+E serial number** (16 bytes)
- `0xB0...0xBF` (R/W): **Part name** (16 bytes; default filled e.g. "EE871")

#### 7.4.5 Bus address and error handling
- `0xC0` (R/W): **Bus-address** (0...7). Default 0.
- `0xC1` (R/W): **Error code** (meaning depends on product addendum; for CO2 see Sec. 9)

Bit 2 of `0x07` advertises address configuration and bit 7 advertises error
detail (E2 v4.1, pp. 12 and 14). `writeBusAddress()` checks bit 2.
`readBusAddress()` reads the stored byte even for fixed addresses and leaves
range validation to the caller. `readErrorCode()` requires bit 7.

`writeBusAddress()` reads `0xC0` first, so that no unused pointer is left: with a
fresh one the probe was seen to acknowledge the next control byte for any
address. Then it reads the group byte at the new address. An answer there
returns `ADDRESS_IN_USE` and nothing is written. No answer does not prove that the
address is free: a probe can refuse to answer while it measures (E2 v4.1, 2.4.1.4).
Two probes would then end at the same address, so change an address only with one probe
on the wires. The call verifies the stored value
using the configured session address. It does not retarget the session, and the retained vendor sources do
not establish when the new address becomes active. A lost response after the
write can therefore leave persistent state dirty; establish the responding
address before restarting communication and resynchronizing.

#### 7.4.6 Measurement interval
Global measurement interval (unsigned 16-bit, unit = **0.1 s**):
- `0xC6` low byte
- `0xC7` high byte

Specific interval factors (signed 8-bit convention described as):
- `0xCB` Specific interval CO2: Positive = global interval multiplier; Negative = global interval divider  
(Other quantities are at 0xC8..0xCA; usually irrelevant for EE871 CO2-only.)

`readCo2IntervalFactor()` and `writeCo2IntervalFactor()` require bit 5 of
`0x07` (E2 v4.1 Section 2.4.1.3). If clear, they return `NOT_SUPPORTED`
without traffic. Use `customRead(0xCB, raw)` for the uninterpreted byte.
The EE871 CO2 notes do not establish the factor's exact signed encoding or
reset value. Generic map semantics alone are not product qualification.

#### 7.4.7 Measurement value filtering
- `0xD3` Filter CO2 (details product-specific; see device addendum / datasheet)

The retained EE871 CO2 notes do not define the numeric filter choices.

#### 7.4.8 Runtime operating mode register
- `0xD8` Operating mode (bitfield):
  - bit0 Measuremode: 0 = freerunning/trigger mode, 1 = low power mode (measure after status read)
  - bit1 E2 priority: 0 = measurement priority (NACK during measurement), 1 = communication priority

The typed read and write helpers require each active bit's corresponding
`0x08` capability. Unsupported active bits return `NOT_SUPPORTED`; reserved
runtime bits return `OUT_OF_RANGE`. A failed typed read leaves its output
unchanged.

The generic E2 specification permits a control-byte NACK during a
measurement-priority window, but AN0105 names EE871 among the devices that can
process enquiries while measuring. In addition, runtime mode `0xD8` is not
meaningful when neither capability bit is advertised. Therefore, an observed
NACK is a precise result for that request but does not, by itself, prove sensor
absence or measurement activity. The driver defaults to one attempt. An
application can explicitly enable the narrow control-byte NACK retry policy
in Section 13.4; it still owns sample cadence and recovery.

#### 7.4.9 Special features register
- `0xD9` Auto adjustment control/status:
  - bit0 read=1 -> auto adjustment running; read=0 -> normal operation
  - bit0 set=1 -> start auto adjustment
  - bit0 set=0 -> cannot stop/interrupt
  - bits1..7 are reserved
  - During auto adjustment, measurement values are held at last value.

`readAutoAdjustStatus()` requires the advertised `0x09` support bit and
rejects reserved status bits with `OUT_OF_RANGE`, leaving its output unchanged
on failure. `startAutoAdjust()` checks that status first and returns `BUSY`
without writing if adjustment is already running. A failed trigger write
may still have started adjustment; use the persistent diagnostics below
instead of blindly repeating the command.

#### 7.4.10 Address pointer visibility
- `0xFE` (R) Address pointer low byte
- `0xFF` (R) Address pointer high byte

---

## 8) Measurement timing (EE871 CO2 behavior)

AN1611-1 Sections 4 and 6 give the following sequence.

- Stabilization takes **4.3–9.3 s**, followed by about **0.7 s** for measurement.
- Allow **5–10 s** from power-up for the first reading. The 4.3 s figure
  describes the earliest start of measurement.
- The global interval is **15–3600 s**. The wired guide lists a 15 s factory setting.

### 8.1 Triggering a measurement via status byte
Reading **status (0x71)** can trigger a measurement only when the global
interval exceeds **15 s** and the previous measurement is older than **10 s**
(AN1611-1 Sections 4 and 10).

Triggered measurement behavior:
- New measurement value available typically **5...10 s** after trigger.
- After each triggered measurement, the interval counter is reset to 0.

### 8.2 Selecting output value (MV3 vs MV4)
- MV4 (averaged, last 11 measurements) is standard, low-noise, suitable for control loops.
- MV3 is "fast response" but noisier (typ. +/-30 ppm noise mentioned) and reflects disturbances immediately.

---

## 9) Error codes (EE871 CO2 addendum)
Interpret the supported `0xC1` custom register when status bit 3 reports
an error. The `0xC1` read control byte for MV3 belongs to a different
address space.

CO2 error list (addendum):
- 1: Supply Voltage Low detected
- 200: Sensor Counts Low (possible damage of electronic or sensor-cell)
- 201: Sensor Counts High (possible damage of electronic or sensor-cell)
- 202: Supply Voltage Breakdown at current peak for measurement (supply internal resistance too high)

---

## 10) Write timing and flash behavior

AN1611-1 Sections 5 and 7.3 describe the flash timing and interval exception.
- Writing one byte with control byte **0x10** can take **<= 150 ms** (flash write).
- During flash write, E2 communication interrupts are disabled.
- If master tries to communicate during flash write, slave will **hold clock low** (clock stretching) until write finishes.

**Special case: writing measurement interval (0xC6 and 0xC7):**
- Both bytes are committed together.
- Writing starts **after both bytes are sent**.
- Total delay can be **<= 300 ms**.

The `0x50` pointer update is volatile and does not use the flash delay or the
flash STOP budget. Persistent maintenance APIs wait with bounded delays and
verify the stored value by readback. A partial write or uncertain commit must
remain visible through persistent dirty/resync diagnostics until
`resyncPersistentConfig()` succeeds.

Optional `Config::delayMs`/`yield` callbacks apply only to the post-write quiet
wait before readback, in validated 1..50 ms slices (default 10 ms). Delay runs
before optional yield after every completed slice; requested slices sum exactly
to the configured wait. Null callbacks retain one `delayUs(1000)` per quiet-wait
millisecond and zero waits remain empty. These callbacks do not enter flash
STOP stretching or other protocol phases. See
[timing and blocking](../README.md#timing-and-blocking) for ownership and void
callback limitations.

A single-byte or raw custom write becomes uncertain when
PEC transmission, the final ACK, STOP, or readback fails after the write may
have applied. A definitely sampled final PEC NACK does not newly dirty a
previously clean single-byte write. The first error and all uncertain register
targets survive later successful operations, `recover()`, and `end()`/`begin()`
within the same driver instance. Save baselines and intent externally if
they must survive a reboot.

`resyncPersistentConfig()` reads and validates the global interval, reads
advertised offset/gain and part-name fields, and reads every uncertain target.
Missing support for pending calibration, part-name or interval-factor
targets keeps the dirty state latched. Pending date bytes require one valid
support check per affected group at `0x05` or `0x06`. Any failure retains
the original error and every target. Pending address, mode and auto-adjustment
registers receive their value and status checks. An uncertain adjustment must report idle, otherwise
resync returns `BUSY`. Only a complete successful resync clears the record.
This is a bounded maintenance operation whose traffic grows with pending
targets; see the [README timing guidance](../README.md#persistent-configuration-writes).

Resync establishes readable, coherent current configuration. It does not
restore previous values or prove that a requested change or calibration ran
successfully. The application must compare with its recorded baseline before
accepting the result.

---

## 11) Required transaction recipes

Use the encoded control byte for the selected address (Section 4.2).
Each read or write frame below has its own START and STOP.

### 11.1 Read a normal byte

Use one frame per identity, availability, status or measurement byte.

1. Issue START, send the read control byte and check the slave ACK.
2. Read the data byte and send a master ACK.
3. Read the PEC, send a master NACK and issue STOP.
4. Accept the data only if `PEC == ((ControlByte + DataByte) & 0xFF)`.

### 11.2 Read custom memory

1. Set the pointer with a complete Section 5.2 write frame. Use control
   base `0x50`, address byte `0x00` and data byte `A` for the starting register.
   Check the slave ACK after every byte, including PEC. This update is volatile.
2. For **each byte**, use the entire Section 11.1 sequence with control base
   `0x51`, including the final NACK, STOP and PEC check. The pointer increments
   automatically. Stop on the first failure and never read past `0xFF`.
3. Repeat steps 1 and 2 from the same starting address. Compare each byte
   with the first pass. A difference returns `E2_ERROR` with message
   `Custom read not confirmed` and detail `(address << 8) | secondValue`
   for that register. This adds no separate transport failure.

AN1611-1 Sections 7.1–7.2 show the pointer and read transactions.
The driver adds the second pass for confirmation. A successful custom read
needs twice the frames, including feature loading and write verification.
There is no third pass.

These registers change by themselves, so two good passes can differ: `0xC1`
(error code), `0xD9` (running bit) and `0x58..0x5F`, `0x80..0x8E` when an auto
adjustment ends. The result is then the same `E2_ERROR`. Read again. In a
checked sample the error of the sensor stays the result.

### 11.3 Write and verify custom memory

For a supported writable register, send a Section 5.2 frame using control base
`0x10`, address byte `A` and the requested data. Send
`PEC = (ControlByte + A + DataByte) & 0xFF` and check all four slave ACKs.
After STOP, allow for the flash write (default quiet wait 150 ms), then
read the register using Section 11.2 and compare it with the requested byte.

**Global interval exception.** Validate 150–36000 deciseconds, then write
`0xC6` low and `0xC7` high in two complete frames. The device commits the
pair after both bytes arrive. Wait once after the second STOP (default
300 ms), read back both bytes and compare the pair. Even `customWrite()`
on just one interval register first reads the other byte, validates the
combined interval and uses this two-frame procedure (AN1611-1 Sections 5
and 7.3).

---

## 12) Vendor implementation examples

[AN0105](https://github.com/janhavelka/EE871-E2/blob/main/docs/E2_interface_utilising_AN0105.pdf) includes the original 8051 master
examples for START/STOP, bytes, ACK/NACK, and checksum handling.

Those examples demonstrate framing; their broad retry loop and
processor-dependent delays do not define this library's timing, diagnostics,
or retry contract. Use the bounded callback-based implementation and the
current requirements in Section 13 when integrating this driver.

---

## 13) Library design requirements (so it composes in a larger project)

### 13.1 Required HAL (platform abstraction)
The driver accepts callbacks through `Config`:

- `setScl(level)` / `setSda(level)` where **level=1 means release line** (open-drain high), level=0 means pull low
- `readScl()` / `readSda()` to support clock stretching checks
- `delayUs(t)` to control bit timing and bounded waits

Optional `delayMs(ms)` and `yield()` callbacks support only post-write quiet
waits. The millisecond callback must wait at least its positive requested slice;
the driver cannot independently verify wall-clock adherence or callback failure.

All callbacks also receive `busUser`. The application owns GPIO setup,
pull-ups, timebase, and serialization of all driver/shared-bus access.
Callbacks must be bounded and must not recursively call the driver. Bus
operations are synchronous, bounded, and task-context operations.

### 13.2 Current C++ API mapping

Driver reads and writes return `EE871::Status` with transport, validation, capability
and protocol failures. The main entry points are listed below.

- Protocol/custom memory: `readControlByte()`, `readU16()`,
  `setCustomPointer()`, `customRead()`, and `customWrite()`.
- Raw measurements: `readCo2Fast()` for MV3 and `readCo2Average()` for MV4.
- Checked measurements: `readCo2FastSample()` / `readCo2AverageSample()` retain
  per-step evidence in `Co2ReadResult`, reading value before side-effecting
  status and optional supported error detail. `CO2_SENSOR_ERROR` rejects sensor
  status independently of transport health. Checked success does not establish
  warm-up, freshness, accuracy or a product/application range.
- Status/error: `readStatus()`, `hasCo2Error()`, and `readErrorCode()`.
- Lifecycle/recovery: `begin()`, `tick()`, `end()`, `probe()`, `recover()`,
  `busReset()`, and `checkBusIdle()`.
- Persistent maintenance: typed helpers such as
  `writeMeasurementInterval()`, with dirty/resync diagnostics for uncertain
  single-byte, multi-byte, and raw custom-memory writes. Cache-only
  `getLastPersistentOperation()` separately reports the latest operation's
  intent, phase evidence, readback and precise result.

### 13.3 Mandatory robustness rules
- Timeouts for clock stretching:
  - <= 25 ms per bit, <= 35 ms per byte
- Always verify PEC for every read/write transaction
- After persistent custom-memory writes (0x10), read back to verify; 0x50 only
  updates the volatile read pointer and does not need a flash delay.
- After 0x10 writes, allow up to 150 ms (up to 300 ms for the 0xC6/0xC7 pair)

### 13.4 Bounded read retries and health

`Config::readNackRetries` accepts **0..3 additional attempts per tracked
frame**, with zero as the default. Only MV3 low/high, MV4 low/high, and status
are eligible, and only when the slave NACKs the control byte before any data.
Identity reads, custom-memory reads (including their pointer updates), all
writes, PEC failures, timeouts, and other transfer failures are never retried.

Before each retry, the failed frame must complete STOP successfully, both
lines must be idle, and the HAL performs a fixed **1 ms** pause. The driver
checks idle again after the pause. Optional `allowReadRetry(busUser)` guards
before and after the pause and after the final idle check let the application
veto further traffic for cancellation, deadlines, or latched HAL errors. The
callback must be bounded and perform no bus I/O or recursive driver calls.
No retry performs a reset. A high-byte retry retains the low-byte latch; a
failed low byte prevents a high-byte read.

Health updates once for the final result of each tracked frame. A NACK that
recovers through an enabled retry therefore contributes one tracked success.
`ReadRetryDiagnostics`, available without bus traffic through
`readRetryDiagnostics()` or `getSettings()`, separately preserves:

- Saturating counts of eligible control NACKs, actual extra attempts, recovered
  frames, and exhausted enabled retries. NACKs count even with retries disabled
  or when cleanup fails.
- The latest frame that encountered a NACK: control byte, retries used, final
  result, cleanup failure, application veto, and recovery outcome. Later
  ordinary successes retain that event. `end()`/`begin()` reset these session
  diagnostics; `recover()` preserves them.

STOP/idle failure or an application veto stops further attempts while retaining
the original control-byte NACK; cleanup status remains separately observable
through `lastCleanupError` and `cleanupBlocked`. OFFLINE is only a label: every
call still goes to the bus, and a good transfer returns to READY. CO2 status errors
and validated out-of-range values remain sensor-domain failures when the
underlying transport succeeded.

### 13.5 Persistent operation evidence and admission

`PersistentOperationResult` retains the latest outer mutation only. Its
operation, start address and length describe the complete target; 16-byte
requested/observed arrays and relative validity/progress masks preserve partial
pair and part-name results. Internal writes and volatile pointer updates do
not start separate user operations. `result` preserves the original returned
code, detail and message. A byte becomes valid only when both passes agree
and both of its read frames pass PEC and STOP.

The direct-write transport helper owns effect classification. Before PEC
starts, the write has no possible persistent effect. Starting PEC transmission
makes acceptance uncertain until the final ACK bit is sampled: an ACK records
acknowledgement, while a definite NACK proves rejection. A later clock-low or
STOP failure cannot undo that sampled evidence. An unsampled final ACK and
interrupted PEC remain uncertain. Original transfer errors take precedence
over cleanup errors, and each tracked frame retains its existing health update.

`possibleEffectMask` includes acknowledged bytes; `acknowledgedMask` records
sampled final ACKs. `observedValidMask` and `matchedMask` distinguish successful
reads from values matching `requestedValidMask`/`requested`. The derived
`effect()` summary is `NONE`, `POSSIBLE`, `ACKNOWLEDGED` or `VERIFIED`; partial
progress remains available in the masks. Interval writes retain their two-byte
commit and final pair readback. Offset, gain, point, date and part-name writes
use per-byte waits and confirmed readbacks.

The existing pending-target bitmap and sticky first error are the sole owner
of unresolved configuration. Latest-operation evidence survives recovery,
end/begin and resync, but the next outer mutation, including a rejection,
replaces it. Core writes continue to permit multiple pending targets.
`resyncPersistentConfig()` clears dirty state only after all required current
fields are readable/coherent; it does not revise the latest operation into
success when the observed configuration differs from the requested one.
Applications retain longer-lived baseline/intent and control maintenance
admission. The example CLIs block dirty state, possible unmatched effects and
possible address effects; their `operation` command only reads the cache.

Stored address readback does not establish active-address change timing.
Choosing and validating a candidate session remains explicit application work.
Auto-adjust is a one-shot operation: the existing status preflight prevents a
duplicate request while running, and uncertain-start resync remains `BUSY`
until idle. A matching running-status byte is not proof of successful
calibration; later idle does not prove that an uncertain request ran. No
recovery, diagnostic or resync helper replays the request.

---

## 14) Source documents used

| Local edition | Relevant material |
| --- | --- |
| [E2 Interface Specification v4.1](https://github.com/janhavelka/EE871-E2/blob/main/docs/E2_interface_specification_v4_1.pdf), approved 2011-05-20 | Physical layer, framing, control bytes and memory map in Sections 2.2–2.4, transaction diagrams on pp. 19–20. |
| [AN0105 Rev. 1.2](https://github.com/janhavelka/EE871-E2/blob/main/docs/E2_interface_utilising_AN0105.pdf), April 2017 | Master implementation examples and measurement-time communication behavior. |
| [EE871 E2 addendum v1.1](https://github.com/janhavelka/EE871-E2/blob/main/docs/EE871_E2_interface_addendum.pdf), released 2012-06-04 | EE871 identity, capabilities, electrical limits and error codes. |
| [AN1611-1 Rev. 1.0](https://github.com/janhavelka/EE871-E2/blob/main/docs/EE871_E2_CO2_interface_AN1611-1.pdf), November 2016 | Electrical limits in Section 2, measurement and triggering in Sections 4 and 10, write timing in Section 5, power modes in Section 6, custom transactions in Section 7 and MV3/MV4 in Section 8. |
| [EE871 digital interface user guide v1.2](https://github.com/janhavelka/EE871-E2/blob/main/docs/EE871_digital_interface_user_guide.pdf) | Wired connector on p. 1 and product ranges, supply and intervals on p. 2. |
