/// @file EE871.cpp
/// @brief Implementation of the EE871 E2 driver

#include "EE871/EE871.h"

#include <cstring>
#include <limits>

namespace EE871 {
namespace {

static constexpr uint32_t kPollStepUs = 5;
static constexpr uint32_t kDataSetupUs = 10;
static constexpr uint32_t kMinClockFrequencyHz = 500;
static constexpr uint32_t kMaxNominalBitTimeUs = 1000000U / kMinClockFrequencyHz;
static constexpr uint32_t kBitsPerByte = 9;
static constexpr uint32_t kMaxBitTimeoutUs = 25000;
static constexpr uint32_t kMaxByteTimeoutUs = 35000;
static constexpr uint8_t LONG_DELAY_SLICE_MAX_MS = 50;

inline void setScl(const Config& cfg, bool level) {
  cfg.setScl(level, cfg.busUser);
}

inline void setSda(const Config& cfg, bool level) {
  cfg.setSda(level, cfg.busUser);
}

inline bool readScl(const Config& cfg) {
  return cfg.readScl(cfg.busUser);
}

inline bool readSda(const Config& cfg) {
  return cfg.readSda(cfg.busUser);
}

inline void releaseBusLines(const Config& cfg) {
  setSda(cfg, true);
  setScl(cfg, true);
}

inline uint32_t nominalBitTimeUs(const Config& cfg) {
  return kDataSetupUs + static_cast<uint32_t>(cfg.clockHighUs) + cfg.clockLowUs;
}

inline void delayUs(const Config& cfg, uint32_t us, uint32_t* elapsedUs) {
  cfg.delayUs(us, cfg.busUser);
  if (elapsedUs != nullptr) {
    const uint32_t room = std::numeric_limits<uint32_t>::max() - *elapsedUs;
    *elapsedUs = (us > room) ? std::numeric_limits<uint32_t>::max() : (*elapsedUs + us);
  }
}

static Status requireByteBudget(const Config& cfg, uint32_t requiredUs,
                                const uint32_t* elapsedUs) {
  if (elapsedUs == nullptr) {
    return Status::Ok();
  }
  const uint32_t remaining =
      (*elapsedUs < cfg.byteTimeoutUs) ? (cfg.byteTimeoutUs - *elapsedUs) : 0U;
  if (requiredUs > remaining) {
    return Status::Error(Err::TIMEOUT, "Byte timeout", static_cast<int32_t>(*elapsedUs));
  }
  return Status::Ok();
}

static Status waitSclHigh(const Config& cfg, uint32_t timeoutUs, uint32_t* elapsedUs,
                          uint32_t reservedAfterWaitUs = 0) {
  uint32_t waitedUs = 0;
  while (!readScl(cfg)) {
    if (waitedUs >= timeoutUs) {
      return Status::Error(Err::TIMEOUT, "Clock stretch timeout", static_cast<int32_t>(waitedUs));
    }
    uint32_t stepUs = kPollStepUs;
    const uint32_t bitRemainingUs = timeoutUs - waitedUs;
    if (stepUs > bitRemainingUs) {
      stepUs = bitRemainingUs;
    }
    if (elapsedUs != nullptr) {
      const uint32_t remaining =
          (*elapsedUs < cfg.byteTimeoutUs) ? (cfg.byteTimeoutUs - *elapsedUs) : 0U;
      if (remaining <= reservedAfterWaitUs) {
        return Status::Error(Err::TIMEOUT, "Byte timeout", static_cast<int32_t>(*elapsedUs));
      }
      const uint32_t waitRemainingUs = remaining - reservedAfterWaitUs;
      if (stepUs > waitRemainingUs) {
        stepUs = waitRemainingUs;
      }
    }
    delayUs(cfg, stepUs, elapsedUs);
    waitedUs += stepUs;
  }
  return Status::Ok();
}

static uint32_t idleBeforeStartUs(const Config& cfg) {
  return cfg.startHoldUs < 100U ? 100U : cfg.startHoldUs;
}

static Status e2Start(const Config& cfg) {
  releaseBusLines(cfg);
  Status st = waitSclHigh(cfg, cfg.bitTimeoutUs, nullptr);
  if (!st.ok()) {
    releaseBusLines(cfg);
    return st;
  }
  delayUs(cfg, idleBeforeStartUs(cfg), nullptr);
  if (!readSda(cfg)) {
    releaseBusLines(cfg);
    return Status::Error(Err::BUS_STUCK, "SDA stuck low before START");
  }
  // START is the falling SDA edge while SCL is high. Without it nobody listens, and the missing
  // ACK would look like an address that nobody uses.
  bool isClockHigh = readScl(cfg);
  setSda(cfg, false);
  isClockHigh = readScl(cfg) && isClockHigh;
  if (!isClockHigh) {
    releaseBusLines(cfg);
    return Status::Error(Err::BUS_STUCK, "SCL fell before START");
  }
  delayUs(cfg, cfg.startHoldUs, nullptr);
  if (readSda(cfg)) {
    releaseBusLines(cfg);
    return Status::Error(Err::BUS_STUCK, "SDA did not go low for START");
  }
  setScl(cfg, false);
  delayUs(cfg, cfg.clockLowUs, nullptr);
  if (readScl(cfg)) {
    releaseBusLines(cfg);
    return Status::Error(Err::BUS_STUCK, "SCL did not go low for START");
  }
  return Status::Ok();
}

static Status e2Stop(const Config& cfg, uint32_t stretchTimeoutUs) {
  // Establish a complete low phase so cleanup is safe from any transfer stage.
  setScl(cfg, false);
  delayUs(cfg, cfg.clockLowUs, nullptr);
  if (readScl(cfg)) {
    releaseBusLines(cfg);
    return Status::Error(Err::BUS_STUCK, "SCL did not go low for STOP");
  }
  setSda(cfg, false);
  delayUs(cfg, kDataSetupUs, nullptr);
  if (readSda(cfg)) {
    releaseBusLines(cfg);
    return Status::Error(Err::BUS_STUCK, "SDA did not go low for STOP");
  }
  setScl(cfg, true);
  Status st = waitSclHigh(cfg, stretchTimeoutUs, nullptr);
  if (!st.ok()) {
    releaseBusLines(cfg);
    return st;
  }
  delayUs(cfg, cfg.stopHoldUs, nullptr);
  if (!readScl(cfg)) {
    releaseBusLines(cfg);
    return Status::Error(Err::BUS_STUCK, "SCL fell during STOP");
  }
  setSda(cfg, true);
  if (!readScl(cfg)) {
    releaseBusLines(cfg);
    return Status::Error(Err::BUS_STUCK, "SCL fell during STOP");
  }
  // Flash programming can pull SCL low after the valid STOP edge.
  delayUs(cfg, cfg.stopHoldUs, nullptr);
  if (!readSda(cfg)) {
    releaseBusLines(cfg);
    return Status::Error(Err::BUS_STUCK, "SDA did not release after STOP");
  }
  return Status::Ok();
}

static Status finishWithStop(const Config& cfg, const Status& transferStatus,
                             uint8_t controlByte, Status& cleanupError) {
  // AN1611-1 section 5 permits flash stretching for direct custom writes
  // (0x10 at address 0). Reads and volatile 0x50 pointer updates keep the
  // ordinary timeout, including cleanup after a transfer failure.
  const uint32_t stretchTimeoutUs =
      controlByte == cmd::makeControlWrite(cmd::MAIN_CUSTOM_WRITE, cfg.deviceAddress)
          ? cfg.flashStretchTimeoutUs : cfg.bitTimeoutUs;
  const Status stopStatus = e2Stop(cfg, stretchTimeoutUs);
  if (transferStatus.ok()) return stopStatus;
  cleanupError = stopStatus;
  return transferStatus;
}

static bool permitsReadNackRetry(uint8_t controlByte) {
  if ((controlByte & cmd::RW_READ) == 0U) return false;
  const uint8_t mainCommand = controlByte >> cmd::MAIN_SHIFT;
  return mainCommand == cmd::MAIN_STATUS || mainCommand == cmd::MAIN_MV3_LO ||
         mainCommand == cmd::MAIN_MV3_HI || mainCommand == cmd::MAIN_MV4_LO ||
         mainCommand == cmd::MAIN_MV4_HI;
}

static void incrementSaturated(uint32_t& value) {
  if (value != std::numeric_limits<uint32_t>::max()) ++value;
}

static Status finishClockLow(const Config& cfg, uint32_t* elapsedUs) {
  setScl(cfg, false);
  delayUs(cfg, cfg.clockLowUs, elapsedUs);
  if (readScl(cfg)) {
    releaseBusLines(cfg);
    return Status::Error(Err::BUS_STUCK, "SCL did not go low");
  }
  return Status::Ok();
}

static Status writeBit(const Config& cfg, bool bit, uint32_t* elapsedUs) {
  Status st = requireByteBudget(cfg, nominalBitTimeUs(cfg), elapsedUs);
  if (!st.ok()) {
    return st;
  }
  // SCL is already low from previous bit or START
  setSda(cfg, bit);
  delayUs(cfg, kDataSetupUs, elapsedUs);
  setScl(cfg, true);
  st = waitSclHigh(cfg, cfg.bitTimeoutUs, elapsedUs,
                   static_cast<uint32_t>(cfg.clockHighUs) + cfg.clockLowUs);
  if (!st.ok()) {
    return st;
  }
  delayUs(cfg, cfg.clockHighUs, elapsedUs);
  return finishClockLow(cfg, elapsedUs);
}

// SDA counts only while SCL is high (E2 v4.1 section 2.2.1). False if SCL has already fallen.
static bool sampleSda(const Config& cfg, bool& high, uint32_t* elapsedUs) {
  const uint32_t sampleDelay = cfg.clockHighUs / 2;
  delayUs(cfg, sampleDelay, elapsedUs);
  high = readSda(cfg);
  const bool valid = readScl(cfg);
  delayUs(cfg, cfg.clockHighUs - sampleDelay, elapsedUs);
  return valid;
}

static Status readBit(const Config& cfg, bool& bit, uint32_t* elapsedUs) {
  Status st = requireByteBudget(cfg, nominalBitTimeUs(cfg), elapsedUs);
  if (!st.ok()) {
    return st;
  }
  // SCL is already low from previous bit
  setSda(cfg, true);  // Release SDA for slave to drive
  delayUs(cfg, kDataSetupUs, elapsedUs);
  setScl(cfg, true);
  st = waitSclHigh(cfg, cfg.bitTimeoutUs, elapsedUs,
                   static_cast<uint32_t>(cfg.clockHighUs) + cfg.clockLowUs);
  if (!st.ok()) {
    return st;
  }
  if (!sampleSda(cfg, bit, elapsedUs)) {
    return Status::Error(Err::BUS_STUCK, "SCL fell during a data bit");
  }
  return finishClockLow(cfg, elapsedUs);
}

static Status writeByte(const Config& cfg, uint8_t value, uint32_t* elapsedUs) {
  for (uint8_t mask = 0x80; mask != 0; mask >>= 1) {
    Status st = writeBit(cfg, (value & mask) != 0, elapsedUs);
    if (!st.ok()) {
      return st;
    }
  }
  return Status::Ok();
}

static Status readByte(const Config& cfg, uint8_t& value, uint32_t* elapsedUs) {
  value = 0;
  for (uint8_t mask = 0x80; mask != 0; mask >>= 1) {
    bool bit = false;
    Status st = readBit(cfg, bit, elapsedUs);
    if (!st.ok()) {
      return st;
    }
    if (bit) {
      value |= mask;
    }
  }
  return Status::Ok();
}

static Status readAck(const Config& cfg, bool& acked, uint32_t* elapsedUs,
                      bool* sampled = nullptr) {
  if (sampled != nullptr) {
    *sampled = false;
  }
  Status st = requireByteBudget(cfg, nominalBitTimeUs(cfg), elapsedUs);
  if (!st.ok()) {
    return st;
  }
  // SCL is already low from last data bit
  setSda(cfg, true);  // Release SDA for slave to drive ACK
  delayUs(cfg, kDataSetupUs, elapsedUs);
  setScl(cfg, true);
  st = waitSclHigh(cfg, cfg.bitTimeoutUs, elapsedUs,
                   static_cast<uint32_t>(cfg.clockHighUs) + cfg.clockLowUs);
  if (!st.ok()) {
    return st;
  }
  bool high = true;
  if (!sampleSda(cfg, high, elapsedUs)) {
    return Status::Error(Err::BUS_STUCK, "SCL fell during ACK");
  }
  acked = !high;  // ACK = SDA low
  if (sampled != nullptr) {
    *sampled = true;
  }
  return finishClockLow(cfg, elapsedUs);
}

static Status sendAck(const Config& cfg, bool ack, uint32_t* elapsedUs) {
  Status st = requireByteBudget(cfg, nominalBitTimeUs(cfg), elapsedUs);
  if (!st.ok()) {
    return st;
  }
  // SCL is already low from last data bit
  setSda(cfg, !ack);  // ACK = SDA low, NACK = SDA high
  delayUs(cfg, kDataSetupUs, elapsedUs);
  setScl(cfg, true);
  st = waitSclHigh(cfg, cfg.bitTimeoutUs, elapsedUs,
                   static_cast<uint32_t>(cfg.clockHighUs) + cfg.clockLowUs);
  if (!st.ok()) {
    return st;
  }
  delayUs(cfg, cfg.clockHighUs, elapsedUs);
  st = finishClockLow(cfg, elapsedUs);
  setSda(cfg, true);  // Release SDA
  return st;
}

static uint8_t calcPecRead(uint8_t controlByte, uint8_t dataByte) {
  return static_cast<uint8_t>((controlByte + dataByte) & 0xFF);
}

static uint8_t calcPecWrite(uint8_t controlByte, uint8_t addressByte, uint8_t dataByte) {
  return static_cast<uint8_t>((controlByte + addressByte + dataByte) & 0xFF);
}

static void waitAfterWriteMs(const Config& cfg, uint32_t remainingMs) {
  while (remainingMs != 0U) {
    const uint32_t sliceMs = remainingMs < cfg.longDelaySliceMs
        ? remainingMs : cfg.longDelaySliceMs;
    if (cfg.delayMs != nullptr) {
      cfg.delayMs(sliceMs, cfg.busUser);
    } else {
      // Preserve the existing fallback's requested delays and call granularity.
      for (uint32_t ms = 0; ms < sliceMs; ++ms) {
        cfg.delayUs(1000, cfg.busUser);
      }
    }
    if (cfg.yield != nullptr) {
      (cfg.yield)(cfg.busUser);
    }
    remainingMs -= sliceMs;
  }
}

// Shared pure validation. Only begin requires callback pointers; neither path invokes them.
static Status validateConfig(const Config& config, bool requireCallbacks) {
  if (config.readNackRetries > cmd::READ_NACK_RETRIES_MAX) {
    return Status::Error(Err::INVALID_CONFIG, "Read NACK retries must be <=3");
  }
  if (config.longDelaySliceMs == 0 || config.longDelaySliceMs > LONG_DELAY_SLICE_MAX_MS) {
    return Status::Error(Err::INVALID_CONFIG, "Long delay slice must be 1-50 ms");
  }

  if (requireCallbacks && (config.setScl == nullptr || config.setSda == nullptr ||
      config.readScl == nullptr || config.readSda == nullptr ||
      config.delayUs == nullptr)) {
    return Status::Error(Err::INVALID_CONFIG, "Missing E2 callbacks");
  }
  if (config.deviceAddress > cmd::DEVICE_ADDRESS_MAX) {
    return Status::Error(Err::INVALID_CONFIG, "Invalid device address");
  }
  if (config.clockLowUs < 100 || config.clockHighUs < 100) {
    return Status::Error(Err::INVALID_CONFIG, "Clock timing below spec");
  }
  const uint32_t configuredBitTimeUs = nominalBitTimeUs(config);
  if (configuredBitTimeUs > kMaxNominalBitTimeUs) {
    return Status::Error(Err::INVALID_CONFIG, "Clock frequency below spec");
  }
  if (config.startHoldUs < 4 || config.stopHoldUs < 4) {
    return Status::Error(Err::INVALID_CONFIG, "Start/stop hold below spec");
  }
  if (config.bitTimeoutUs == 0 || config.byteTimeoutUs == 0) {
    return Status::Error(Err::INVALID_CONFIG, "Timeouts must be non-zero");
  }
  if (config.bitTimeoutUs > kMaxBitTimeoutUs ||
      config.byteTimeoutUs > kMaxByteTimeoutUs) {
    return Status::Error(Err::INVALID_CONFIG, "Timeout exceeds E2 specification");
  }
  if (config.byteTimeoutUs < config.bitTimeoutUs) {
    return Status::Error(Err::INVALID_CONFIG, "byteTimeoutUs must be >= bitTimeoutUs");
  }
  const uint32_t nominalByteTimeUs = kBitsPerByte * configuredBitTimeUs;
  if (nominalByteTimeUs >= config.byteTimeoutUs) {
    return Status::Error(Err::INVALID_CONFIG, "byteTimeoutUs must exceed nominal byte time");
  }
  if (config.writeDelayMs > cmd::WRITE_DELAY_MAX_MS) {
    return Status::Error(Err::INVALID_CONFIG, "writeDelayMs exceeds safe limit");
  }
  if (config.intervalWriteDelayMs > cmd::INTERVAL_WRITE_DELAY_MAX_MS) {
    return Status::Error(Err::INVALID_CONFIG, "intervalWriteDelayMs exceeds safe limit");
  }
  // AN1611-1 permits up to 300 ms of clock extension during interval commits.
  if (config.flashStretchTimeoutUs < 300000U ||
      config.flashStretchTimeoutUs > cmd::WRITE_DELAY_MAX_MS * 1000U ||
      config.flashStretchTimeoutUs > cmd::INTERVAL_WRITE_DELAY_MAX_MS * 1000U) {
    return Status::Error(Err::INVALID_CONFIG, "Flash stretch timeout outside safe limits");
  }
  return Status::Ok();
}

static bool addRequestedDelay(uint64_t& total, uint64_t cost, uint64_t count) {
  if (count != 0 && cost > (std::numeric_limits<uint64_t>::max() - total) / count) {
    return false;
  }
  total += cost * count;
  return true;
}

} // namespace

Status EE871::operationTimingBound(const Config& config, OperationKind operation,
                                    OperationTimingBound& out, uint16_t target, size_t count) {
  const Status validation = validateConfig(config, false);
  if (!validation.ok()) return validation;

  if (count == 0 || (operation != OperationKind::CUSTOM_READ && count != 1)) {
    return Status::Error(Err::INVALID_PARAM, "Operation requires one item or a nonempty custom read");
  }
  if (operation == OperationKind::CONTROL_READ) {
    if (target > 0x0F) return Status::Error(Err::INVALID_PARAM, "Invalid main command", target);
    if (!cmd::isReadMainCommandSupported(static_cast<uint8_t>(target))) {
      return Status::Error(Err::NOT_SUPPORTED, "Unsupported EE871 main command", target);
    }
  } else if (operation == OperationKind::CUSTOM_POINTER ||
             operation == OperationKind::CUSTOM_READ || operation == OperationKind::CUSTOM_WRITE) {
    if (target >= cmd::CUSTOM_MEMORY_SIZE ||
        count > static_cast<size_t>(cmd::CUSTOM_MEMORY_SIZE - target)) {
      return Status::Error(Err::OUT_OF_RANGE, "Operation exceeds custom memory map");
    }
  } else if (target != 0) {
    return Status::Error(Err::INVALID_PARAM, "Operation does not accept a target");
  }

  // Counts describe the current public paths, reserving supported capability
  // branches and all pending targets. They do not execute protocol operations.
  uint16_t reads = 0;
  uint16_t retryableReads = 0;
  uint16_t pointers = 0;
  uint16_t writes = 0;
  uint16_t writeWaits = 0;
  uint16_t intervalWaits = 0;
  uint16_t resets = 0;
  // Each custom block needs two independent pointer and data passes.
  const auto customBlocks = [&](uint16_t blocks, uint16_t bytes) {
    pointers = static_cast<uint16_t>(2U * blocks);
    reads = static_cast<uint16_t>(reads + 2U * bytes);
  };
  switch (operation) {
    case OperationKind::CONTROL_READ:
      if (permitsReadNackRetry(cmd::makeControlRead(static_cast<uint8_t>(target), config.deviceAddress))) {
        retryableReads = 1;
      } else {
        reads = 1;
      }
      break;
    case OperationKind::CO2_PAIR_READ:
      retryableReads = 2;
      break;
    case OperationKind::CUSTOM_POINTER:
      pointers = 1;
      break;
    case OperationKind::CUSTOM_READ:
      customBlocks(1, static_cast<uint16_t>(count));
      break;
    case OperationKind::CUSTOM_WRITE:
      if (target == cmd::CUSTOM_INTERVAL_L || target == cmd::CUSTOM_INTERVAL_H) {
        // Read the companion byte, then the same pair path as INTERVAL_WRITE.
        customBlocks(2, 3); writes = 2; intervalWaits = 1;
      } else {
        customBlocks(1, 1); writes = 1; writeWaits = 1;
        if (target == cmd::CUSTOM_BUS_ADDRESS) {
          customBlocks(2, 1); ++reads; // writeBusAddress() also looks at the old and the new address.
        }
      }
      break;
    case OperationKind::INTERVAL_WRITE:
      customBlocks(1, 2); writes = 2; intervalWaits = 1;
      break;
    case OperationKind::CO2_ADJUSTMENT_READ:
      customBlocks(2, 3); // Support byte, then offset/gain pair.
      break;
    case OperationKind::CO2_CAL_POINTS_READ:
      customBlocks(2, 5); // Support byte, then four adjustment-point bytes.
      break;
    case OperationKind::CO2_ADJUSTMENT_WRITE:
      customBlocks(3, 3); writes = 2; writeWaits = 2;
      break;
    case OperationKind::CO2_CAL_POINTS_WRITE:
      customBlocks(5, 5); writes = 4; writeWaits = 4;
      break;
    case OperationKind::ADJUSTMENT_DATE_READ:
      customBlocks(2, 4);
      break;
    case OperationKind::ADJUSTMENT_DATE_WRITE:
      customBlocks(4, 4); writes = 3; writeWaits = 3;
      break;
    case OperationKind::PART_NAME_WRITE:
      customBlocks(cmd::CUSTOM_PART_NAME_LEN, cmd::CUSTOM_PART_NAME_LEN);
      writes = writeWaits = cmd::CUSTOM_PART_NAME_LEN;
      break;
    case OperationKind::AUTO_ADJUST_START:
      customBlocks(2, 2); writes = 1; writeWaits = 1;
      break;
    case OperationKind::BEGIN:
    case OperationKind::RECOVER:
      resets = 1; reads = 4; customBlocks(1, 3); // Identity, then capabilities.
      break;
    case OperationKind::PROBE:
      reads = 4;
      break;
    case OperationKind::BUS_RESET:
      resets = 1;
      break;
    case OperationKind::PERSISTENT_RESYNC: {
      const uint16_t pointTargets = cmd::CUSTOM_CO2_POINT_U_H - cmd::CUSTOM_CO2_POINT_L_L + 1;
      // Interval(2), preflight idle(1), support(1), calibration(4), part name(16),
      // every pending target, support for each point target and both date groups.
      const uint16_t singles = cmd::CUSTOM_MEMORY_SIZE + pointTargets + 2;
      customBlocks(5 + singles, 8 + cmd::CUSTOM_PART_NAME_LEN + singles);
      break;
    }
    case OperationKind::CO2_CHECKED_SAMPLE:
      retryableReads = 3; customBlocks(1, 1); // Value pair, status, optional error code.
      break;
    default:
      return Status::Error(Err::INVALID_PARAM, "Unknown operation kind");
  }

  // Validated primitive fields are bounded well below uint64_t capacity. A byte
  // deadline already includes every setup/high/low phase; do not add them again.
  const uint64_t start = config.bitTimeoutUs + idleBeforeStartUs(config) +
                         config.startHoldUs + config.clockLowUs;
  const uint64_t stopPhases = config.clockLowUs + uint64_t{kDataSetupUs} + 2ULL * config.stopHoldUs;
  const uint64_t ordinaryStop = stopPhases + config.bitTimeoutUs;
  const uint64_t flashStop = stopPhases + config.flashStretchTimeoutUs;
  const uint64_t read = start + 3ULL * config.byteTimeoutUs + ordinaryStop;
  const uint64_t pointer = start + 4ULL * config.byteTimeoutUs + ordinaryStop;
  const uint64_t write = start + 4ULL * config.byteTimeoutUs + flashStop;
  const uint64_t nack = start + config.byteTimeoutUs + ordinaryStop;
  // Only prior control-NACK frames can lead to another attempt. The final frame
  // may consume a full read, including cleanup; veto/idle/cleanup failures stop early.
  const uint64_t retryableRead = read + config.readNackRetries * (nack + cmd::READ_NACK_RETRY_DELAY_US);
  const uint64_t reset = cmd::BUS_RESET_CLOCKS *
      (uint64_t{config.clockLowUs} + config.clockHighUs + config.flashStretchTimeoutUs) + flashStop;

  uint64_t total = 0;
  if (!addRequestedDelay(total, read, reads) ||
      !addRequestedDelay(total, retryableRead, retryableReads) ||
      !addRequestedDelay(total, pointer, pointers) ||
      !addRequestedDelay(total, write, writes) ||
      !addRequestedDelay(total, 1000ULL * config.writeDelayMs, writeWaits) ||
      !addRequestedDelay(total, 1000ULL * config.intervalWriteDelayMs, intervalWaits) ||
      !addRequestedDelay(total, reset, resets)) {
    return Status::Error(Err::OUT_OF_RANGE, "Requested-delay bound overflow");
  }
  out.requestedDelayUs = total;
  return Status::Ok();
}

Status EE871::begin(const Config& config) {
  // Prevent double-init without explicit end()
  if (_initialized) {
    return Status::Error(Err::ALREADY_INITIALIZED, "Call end() first");
  }

  _resetStoppedState();

  const Status validation = validateConfig(config, true);
  if (!validation.ok()) return validation;

  Config normalized = config;
  if (normalized.offlineThreshold == 0) {
    normalized.offlineThreshold = 1;
  }
  _config = normalized;

  // Check bus is idle before probing
  if (!readScl(_config) || !readSda(_config)) {
    Status st = _busResetRaw();
    if (!st.ok()) {
      _resetStoppedState();
      return st;
    }
  }

  Status st = _validateIdentityRaw();
  if (!st.ok()) return _stopAfterFailedBegin(st);

  // Read feature flags into locals so a partial read cannot update the cache.
  uint8_t operatingFunctions = 0;
  uint8_t operatingModeSupport = 0;
  uint8_t specialFeatures = 0;
  st = _readFeatureFlagsRaw(operatingFunctions, operatingModeSupport,
                            specialFeatures);
  if (!st.ok()) return _stopAfterFailedBegin(st);
  _operatingFunctions = operatingFunctions;
  _operatingModeSupport = operatingModeSupport;
  _specialFeatures = specialFeatures;
  _capabilitiesKnown = true;

  _initialized = true;
  _driverState = DriverState::READY;
  return Status::Ok();
}

Status EE871::_stopAfterFailedBegin(const Status& st) {
  const Status cleanup = _lastCleanupError;
  _resetStoppedState();
  _lastCleanupError = cleanup;
  return st;
}

void EE871::tick(uint32_t nowMs) {
  _nowMs = nowMs;
}

void EE871::end() {
  _resetStoppedState();
}

Status EE871::getSettings(SettingsSnapshot& out) const {
  out.config = _config;
  out.state = _driverState;
  out.initialized = _initialized;
  out.nowMs = _nowMs;
  out.operatingFunctions = _operatingFunctions;
  out.operatingModeSupport = _operatingModeSupport;
  out.specialFeatures = _specialFeatures;
  out.capabilitiesKnown = _capabilitiesKnown;
  out.lastOkMs = _lastOkMs;
  out.lastErrorMs = _lastErrorMs;
  out.lastError = _lastError;
  out.consecutiveFailures = _consecutiveFailures;
  out.totalFailures = _totalFailures;
  out.totalSuccess = _totalSuccess;
  out.persistentConfigDirty = _persistentConfigDirty;
  out.persistentConfigDirtyError = _persistentConfigDirtyError;
  out.readRetry = _readRetry;
  return Status::Ok();
}

SettingsSnapshot EE871::getSettings() const {
  SettingsSnapshot out;
  (void)getSettings(out);
  return out;
}

void EE871::_resetStoppedState() {
  _config = Config{};
  _initialized = false;
  _driverState = DriverState::UNINIT;
  _nowMs = 0;
  _operatingFunctions = 0;
  _operatingModeSupport = 0;
  _specialFeatures = 0;
  _capabilitiesKnown = false;
  _lastOkMs = 0;
  _lastErrorMs = 0;
  _lastError = Status::Ok();
  _lastCleanupError = Status::Ok();
  _consecutiveFailures = 0;
  _totalFailures = 0;
  _totalSuccess = 0;
  _readRetry = ReadRetryDiagnostics{};
}

void EE871::_markPersistentConfigDirty(const Status& st, uint8_t address, uint8_t length) {
  for (uint16_t i = address; i < static_cast<uint16_t>(address) + length; ++i) {
    _pendingPersistentReads[i / 8] |= static_cast<uint8_t>(1U << (i % 8));
  }
  if (!_persistentConfigDirty) {
    _persistentConfigDirty = true;
    _persistentConfigDirtyError = st;
  }
}

void EE871::_clearPersistentConfigDirty() {
  _persistentConfigDirty = false;
  _persistentConfigDirtyError = Status::Ok();
  for (auto& pending : _pendingPersistentReads) {
    pending = 0;
  }
}

Status EE871::probe() {
  if (!_initialized) {
    return Status::Error(Err::NOT_INITIALIZED, "Driver not initialized");
  }

  return _validateIdentityRaw();
}

Status EE871::recover() {
  if (!_initialized) {
    return Status::Error(Err::NOT_INITIALIZED, "Driver not initialized");
  }

  return _recoverTracked();
}

Status EE871::invalidateDeviceState() {
  if (!_initialized) {
    return Status::Error(Err::NOT_INITIALIZED, "Driver not initialized");
  }
  _operatingFunctions = 0;
  _operatingModeSupport = 0;
  _specialFeatures = 0;
  _capabilitiesKnown = false;
  return Status::Ok();
}

Status EE871::resyncPersistentConfig() {
  if (!_initialized) {
    return Status::Error(Err::NOT_INITIALIZED, "Driver not initialized");
  }
  if (!_capabilitiesKnown) return _missingFeature("");

  uint16_t interval = 0;
  Status st = readMeasurementInterval(interval);
  if (!st.ok()) {
    return st;
  }
  if (interval < cmd::INTERVAL_MIN_DECISEC ||
      interval > cmd::INTERVAL_MAX_DECISEC) {
    return Status::Error(Err::OUT_OF_RANGE, "Interval out of range", interval);
  }

  if ((_pendingPersistentReads[cmd::CUSTOM_AUTO_ADJUST / 8] &
       (1U << (cmd::CUSTOM_AUTO_ADJUST % 8))) != 0U) {
    bool running = false;
    st = readAutoAdjustStatus(running);
    if (!st.ok()) {
      return st;
    }
    if (running) {
      return Status::Error(Err::BUSY, "Auto adjustment running");
    }
  }

  uint8_t adjustmentSupport = 0;
  st = customRead(cmd::CUSTOM_ADJUSTMENT_SUPPORT, adjustmentSupport);
  if (!st.ok()) {
    return st;
  }
  if ((adjustmentSupport & cmd::ADJUSTMENT_SUPPORT_RESERVED_MASK) != 0U) {
    return Status::Error(Err::NOT_SUPPORTED, "Invalid adjustment support bits", adjustmentSupport);
  }
  if ((adjustmentSupport & cmd::ADJUSTMENT_CO2_MASK) != 0U) {
    uint8_t calibration[4] = {};
    st = customRead(cmd::CUSTOM_CO2_OFFSET_L, calibration, sizeof(calibration));
    if (!st.ok()) {
      return st;
    }
  }

  if (hasPartName()) {
    uint8_t partName[cmd::CUSTOM_PART_NAME_LEN] = {};
    st = readPartName(partName);
    if (!st.ok()) {
      return st;
    }
  }

  // Re-read every uncertain target before clearing any of them. The bitmap
  // also covers raw customWrite targets and multiple failures in one session.
  bool globalDateChecked = false;
  bool co2DateChecked = false;
  for (uint16_t address = 0; address < cmd::CUSTOM_MEMORY_SIZE; ++address) {
    if ((_pendingPersistentReads[address / 8] & (1U << (address % 8))) == 0U) {
      continue;
    }
    if (address >= cmd::CUSTOM_CO2_OFFSET_L && address <= cmd::CUSTOM_CO2_GAIN_H &&
        (adjustmentSupport & cmd::ADJUSTMENT_CO2_MASK) == 0U) {
      return Status::Error(Err::NOT_SUPPORTED, "Pending CO2 adjustment not supported");
    }
    if (address >= cmd::CUSTOM_CO2_POINT_L_L && address <= cmd::CUSTOM_CO2_POINT_U_H) {
      st = _requireCo2AdjustmentSupport(cmd::CUSTOM_ADJUSTMENT_POINT_SUPPORT);
      if (!st.ok()) {
        return st;
      }
    }
    if (address == cmd::CUSTOM_CO2_INTERVAL_FACTOR && !hasSpecificInterval()) {
      return _missingFeature("Specific interval not supported");
    }
    if (!globalDateChecked && address >= cmd::CUSTOM_GLOBAL_ADJUSTMENT_DATE &&
        address < cmd::CUSTOM_GLOBAL_ADJUSTMENT_DATE + cmd::ADJUSTMENT_DATE_LEN) {
      st = _requireDateSupport(cmd::CUSTOM_GLOBAL_ADJUSTMENT_DATE);
      if (!st.ok()) return st;
      globalDateChecked = true;
    }
    if (!co2DateChecked && address >= cmd::CUSTOM_CO2_ADJUSTMENT_DATE &&
        address < cmd::CUSTOM_CO2_ADJUSTMENT_DATE + cmd::ADJUSTMENT_DATE_LEN) {
      st = _requireDateSupport(cmd::CUSTOM_CO2_ADJUSTMENT_DATE);
      if (!st.ok()) return st;
      co2DateChecked = true;
    }
    if (address >= cmd::CUSTOM_PART_NAME_START &&
        address < cmd::CUSTOM_PART_NAME_START + cmd::CUSTOM_PART_NAME_LEN && !hasPartName()) {
      return _missingFeature("Pending part name not supported");
    }
    uint8_t value = 0;
    if (address == cmd::CUSTOM_OPERATING_MODE) {
      st = readOperatingMode(value);
    } else if (address == cmd::CUSTOM_AUTO_ADJUST) {
      bool running = false;
      st = readAutoAdjustStatus(running);
      if (st.ok() && running) {
        st = Status::Error(Err::BUSY, "Auto adjustment running");
      }
    } else {
      st = customRead(static_cast<uint8_t>(address), value);
      if (st.ok() && address == cmd::CUSTOM_BUS_ADDRESS && value > cmd::BUS_ADDRESS_MAX) {
        st = Status::Error(Err::OUT_OF_RANGE, "Invalid stored bus address", value);
      }
    }
    if (!st.ok()) {
      return st;
    }
  }

  _clearPersistentConfigDirty();
  return Status::Ok();
}

Status EE871::readControlByte(uint8_t mainCommandNibble, uint8_t& data) {
  if (!_initialized) {
    return Status::Error(Err::NOT_INITIALIZED, "Driver not initialized");
  }
  if (mainCommandNibble > 0x0F) {
    return Status::Error(Err::INVALID_PARAM, "Invalid main command");
  }
  if (!cmd::isReadMainCommandSupported(mainCommandNibble)) {
    return Status::Error(Err::NOT_SUPPORTED, "Unsupported EE871 main command",
                         mainCommandNibble);
  }
  const uint8_t control = cmd::makeControlRead(mainCommandNibble, _config.deviceAddress);
  return _readControlByteTracked(control, data);
}

Status EE871::readU16(uint8_t mainCommandLow, uint8_t mainCommandHigh, uint16_t& value) {
  if (!_initialized) {
    return Status::Error(Err::NOT_INITIALIZED, "Driver not initialized");
  }
  if (mainCommandLow > 0x0F || mainCommandHigh > 0x0F) {
    return Status::Error(Err::INVALID_PARAM, "Invalid main command");
  }
  if (!cmd::isReadMainCommandSupported(mainCommandLow) ||
      !cmd::isReadMainCommandSupported(mainCommandHigh)) {
    return Status::Error(Err::NOT_SUPPORTED, "Unsupported EE871 main command");
  }

  uint8_t low = 0;
  uint8_t high = 0;
  Status st = readControlByte(mainCommandLow, low);
  if (!st.ok()) {
    return st;
  }
  st = readControlByte(mainCommandHigh, high);
  if (!st.ok()) {
    return st;
  }
  value = static_cast<uint16_t>(low) | (static_cast<uint16_t>(high) << 8);
  return Status::Ok();
}

Status EE871::setCustomPointer(uint16_t address) {
  if (!_initialized) {
    return Status::Error(Err::NOT_INITIALIZED, "Driver not initialized");
  }
  if (address > 0xFF) {
    return Status::Error(Err::OUT_OF_RANGE, "Custom pointer > 0xFF",
                         static_cast<int32_t>(address));
  }
  const uint8_t control = cmd::makeControlWrite(cmd::MAIN_CUSTOM_PTR, _config.deviceAddress);
  const uint8_t addrHigh = static_cast<uint8_t>(address >> 8);
  const uint8_t addrLow = static_cast<uint8_t>(address & 0xFF);
  return _writeCommandTracked(control, addrHigh, addrLow);
}

Status EE871::customRead(uint8_t address, uint8_t& data) {
  uint8_t value = 0;
  const Status st = customRead(address, &value, 1);
  if (st.ok()) data = value;
  return st;
}

Status EE871::customRead(uint8_t address, uint8_t* buf, size_t len) {
  if (!_initialized) {
    return Status::Error(Err::NOT_INITIALIZED, "Driver not initialized");
  }
  if (buf == nullptr || len == 0) {
    return Status::Error(Err::INVALID_PARAM, "Invalid buffer");
  }
  const size_t maxLen = static_cast<size_t>(cmd::CUSTOM_MEMORY_SIZE) -
                        static_cast<size_t>(address);
  if (len > maxLen) {
    return Status::Error(Err::OUT_OF_RANGE, "Read exceeds custom memory map");
  }
  // The first pass has its own memory, so the caller's buffer changes only after success.
  uint8_t bytes[cmd::CUSTOM_MEMORY_SIZE];
  const Status st = _readCustomConfirmed(address, bytes, len, CustomReadMode::TRACKED);
  if (st.ok()) std::memcpy(buf, bytes, len);
  return st;
}

Status EE871::customWrite(uint8_t address, uint8_t value) {
  const bool intervalByte = address == cmd::CUSTOM_INTERVAL_L || address == cmd::CUSTOM_INTERVAL_H;
  _beginPersistentOperation(PersistentOperation::CUSTOM_WRITE,
                            intervalByte ? cmd::CUSTOM_INTERVAL_L : address,
                            intervalByte ? nullptr : &value, intervalByte ? 2 : 1);
  if (intervalByte) {
    const uint8_t index = address - cmd::CUSTOM_INTERVAL_L;
    _lastPersistentOperation.requested[index] = value;
    _lastPersistentOperation.requestedValidMask = static_cast<uint16_t>(1U << index);
  }
  if (!_initialized) {
    return _finishPersistentOperation(Status::Error(Err::NOT_INITIALIZED, "Driver not initialized"));
  }
  if (intervalByte) {
    uint8_t other = 0;
    const uint8_t otherAddr = (address == cmd::CUSTOM_INTERVAL_L)
                                  ? cmd::CUSTOM_INTERVAL_H
                                  : cmd::CUSTOM_INTERVAL_L;
    Status st = customRead(otherAddr, other);
    if (!st.ok()) {
      return _finishPersistentOperation(st);
    }
    _lastPersistentOperation.requested[otherAddr - cmd::CUSTOM_INTERVAL_L] = other;
    _lastPersistentOperation.requestedValidMask = 0x03;
    const uint16_t interval = (address == cmd::CUSTOM_INTERVAL_L)
                                  ? static_cast<uint16_t>(value) |
                                        (static_cast<uint16_t>(other) << 8)
                                  : static_cast<uint16_t>(other) |
                                        (static_cast<uint16_t>(value) << 8);
    return _finishPersistentOperation(_writeMeasurementInterval(interval));
  }

  return _finishPersistentOperation(_customWriteDirect(address, value));
}

void EE871::_beginPersistentOperation(PersistentOperation operation, uint8_t address,
                                      const uint8_t* requested, uint8_t length) {
  _lastPersistentOperation = PersistentOperationResult{};
  _lastPersistentOperation.operation = operation;
  _lastPersistentOperation.startAddress = address;
  _lastPersistentOperation.length = length;
  if (requested != nullptr) {
    for (uint8_t i = 0; i < length; ++i) {
      _lastPersistentOperation.requested[i] = requested[i];
      _lastPersistentOperation.requestedValidMask |= static_cast<uint16_t>(uint32_t{1} << i);
    }
  }
}

Status EE871::_finishPersistentOperation(const Status& st) {
  _lastPersistentOperation.result = st;
  // One outer boundary owns both the result and the whole pending target span.
  // A later operation replaces evidence, never an earlier pending target/error.
  if (!st.ok() && _lastPersistentOperation.possibleEffectMask != 0) {
    _markPersistentConfigDirty(st, _lastPersistentOperation.startAddress,
                               _lastPersistentOperation.length);
  }
  return st;
}

Status EE871::_readPersistentBack(uint8_t address, uint8_t* data, uint8_t length) {
  return _readCustomConfirmed(address, data, length, CustomReadMode::READBACK);
}

Status EE871::_readCustomConfirmed(uint8_t address, uint8_t* data, size_t length,
                                   CustomReadMode mode) {
  // E2 v4.1 section 2.3.2 places the pointer ACK before checksum validation.
  // Select the block independently on each pass. data holds pass one.
  const uint8_t pointer = cmd::makeControlWrite(cmd::MAIN_CUSTOM_PTR, _config.deviceAddress);
  const uint8_t read = cmd::makeControlRead(cmd::MAIN_CUSTOM_PTR, _config.deviceAddress);
  const bool raw = mode == CustomReadMode::RAW;
  for (uint8_t pass = 0; pass < 2; ++pass) {
    Status st = raw ? _writeCommandRaw(pointer, 0, address)
                    : _writeCommandTracked(pointer, 0, address);
    if (!st.ok()) return st;
    for (size_t i = 0; i < length; ++i) {
      uint8_t value = 0;
      st = raw ? _readControlByteRaw(read, value) : _readControlByteTracked(read, value);
      if (!st.ok()) return st;
      if (pass == 0) {
        data[i] = value;
        continue;
      }
      if (value != data[i]) {
        const int32_t detail = (static_cast<int32_t>(address + i) << 8) | value;
        return Status::Error(Err::E2_ERROR, "Custom read not confirmed", detail);
      }
      if (mode == CustomReadMode::READBACK) {
        const size_t index = address + i - _lastPersistentOperation.startAddress;
        const uint16_t bit = static_cast<uint16_t>(uint32_t{1} << index);
        _lastPersistentOperation.observed[index] = value;
        _lastPersistentOperation.observedValidMask |= bit;
        if ((_lastPersistentOperation.requestedValidMask & bit) != 0 &&
            value == _lastPersistentOperation.requested[index]) {
          _lastPersistentOperation.matchedMask |= bit;
        }
      }
    }
  }
  return Status::Ok();
}

Status EE871::_customWriteDirect(uint8_t address, uint8_t value) {
  const uint8_t control = cmd::makeControlWrite(cmd::MAIN_CUSTOM_WRITE, _config.deviceAddress);
  Status st = _writeCommandTracked(control, address, value);
  if (!st.ok()) {
    return st;
  }

  waitAfterWriteMs(_config, _config.writeDelayMs);

  uint8_t verify = 0;
  st = _readPersistentBack(address, &verify, 1);
  if (!st.ok()) {
    return st;
  }
  if (verify != value) {
    return Status::Error(Err::E2_ERROR, "Write verify failed", verify);
  }
  return Status::Ok();
}

Status EE871::writeMeasurementInterval(uint16_t intervalDeciSeconds) {
  const uint8_t requested[2] = {static_cast<uint8_t>(intervalDeciSeconds),
                                static_cast<uint8_t>(intervalDeciSeconds >> 8)};
  _beginPersistentOperation(PersistentOperation::MEASUREMENT_INTERVAL,
                            cmd::CUSTOM_INTERVAL_L, requested, 2);
  return _finishPersistentOperation(_writeMeasurementInterval(intervalDeciSeconds));
}

Status EE871::_writeMeasurementInterval(uint16_t intervalDeciSeconds) {
  if (!_initialized) {
    return Status::Error(Err::NOT_INITIALIZED, "Driver not initialized");
  }

  // Validate range: 15.0s - 3600.0s (150 - 36000 deciseconds)
  if (intervalDeciSeconds < cmd::INTERVAL_MIN_DECISEC ||
      intervalDeciSeconds > cmd::INTERVAL_MAX_DECISEC) {
    return Status::Error(Err::OUT_OF_RANGE, "Interval must be 150-36000 (15-3600s)",
                         intervalDeciSeconds);
  }
  if (!hasGlobalInterval()) {
    return _missingFeature("Global interval not supported");
  }

  const uint8_t control = cmd::makeControlWrite(cmd::MAIN_CUSTOM_WRITE, _config.deviceAddress);
  const uint8_t low = static_cast<uint8_t>(intervalDeciSeconds & 0xFF);
  const uint8_t high = static_cast<uint8_t>(intervalDeciSeconds >> 8);

  Status st = _writeCommandTracked(control, cmd::CUSTOM_INTERVAL_L, low);
  if (!st.ok()) {
    return st;
  }
  st = _writeCommandTracked(control, cmd::CUSTOM_INTERVAL_H, high);
  if (!st.ok()) {
    return st;
  }

  waitAfterWriteMs(_config, _config.intervalWriteDelayMs);

  uint8_t verifyBuf[2] = {0};
  st = _readPersistentBack(cmd::CUSTOM_INTERVAL_L, verifyBuf, 2);
  if (!st.ok()) {
    return st;
  }
  const uint16_t verify = static_cast<uint16_t>(verifyBuf[0]) |
                          (static_cast<uint16_t>(verifyBuf[1]) << 8);
  if (verify != intervalDeciSeconds) {
    return Status::Error(Err::E2_ERROR, "Interval verify failed", verify);
  }
  return Status::Ok();
}

Status EE871::readGroup(uint16_t& group) {
  uint16_t value = 0;
  Status st = readU16(cmd::MAIN_TYPE_LO, cmd::MAIN_TYPE_HI, value);
  if (!st.ok()) {
    return st;
  }
  if (value != cmd::SENSOR_GROUP_ID) {
    return Status::Error(Err::NOT_SUPPORTED, "Unexpected group id", value);
  }
  group = value;
  return Status::Ok();
}

Status EE871::readSubgroup(uint8_t& subgroup) {
  uint8_t value = 0;
  Status st = readControlByte(cmd::MAIN_TYPE_SUB, value);
  if (!st.ok()) {
    return st;
  }
  if (value != cmd::SENSOR_SUBGROUP_ID) {
    return Status::Error(Err::NOT_SUPPORTED, "Unexpected subgroup id", value);
  }
  subgroup = value;
  return Status::Ok();
}

Status EE871::readAvailableMeasurements(uint8_t& bits) {
  return readControlByte(cmd::MAIN_AVAIL_MEAS, bits);
}

Status EE871::readStatus(uint8_t& status) {
  return readControlByte(cmd::MAIN_STATUS, status);
}

Status EE871::readErrorCode(uint8_t& code) {
  if (!_initialized) {
    return Status::Error(Err::NOT_INITIALIZED, "Driver not initialized");
  }
  if (!hasErrorCode()) {
    return _missingFeature("Error code not supported");
  }
  return customRead(cmd::CUSTOM_ERROR_CODE, code);
}

Status EE871::readCo2Fast(uint16_t& ppm) {
  return readU16(cmd::MAIN_MV3_LO, cmd::MAIN_MV3_HI, ppm);
}

Status EE871::readCo2Average(uint16_t& ppm) {
  return readU16(cmd::MAIN_MV4_LO, cmd::MAIN_MV4_HI, ppm);
}

Status EE871::readCo2FastSample(Co2ReadResult& out) {
  return _readCo2Sample(true, out);
}

Status EE871::readCo2AverageSample(Co2ReadResult& out) {
  return _readCo2Sample(false, out);
}

Status EE871::_readCo2Sample(bool fast, Co2ReadResult& out) {
  out = Co2ReadResult{};
  out.valueReadAttempted = true;
  out.valueReadStatus = fast ? readCo2Fast(out.ppm) : readCo2Average(out.ppm);
  if (!out.valueReadStatus.ok()) {
    return out.valueReadStatus;
  }
  out.valueValid = true;

  uint8_t status = 0;
  out.statusReadAttempted = true;
  out.statusReadStatus = readStatus(status);
  if (!out.statusReadStatus.ok()) {
    return out.statusReadStatus;
  }
  out.statusByte = status;
  out.statusValid = true;
  if ((status & cmd::STATUS_RESERVED_MASK) != 0U) {
    return Status::Error(Err::OUT_OF_RANGE, "Invalid status bits", status);
  }
  out.co2Error = hasCo2Error(status);
  if (out.co2Error) {
    if (hasErrorCode()) {
      uint8_t code = 0;
      out.errorCodeReadAttempted = true;
      out.errorCodeReadStatus = readErrorCode(code);
      // The probe can change this register between the two passes. That is no bus fault.
      const bool changed = out.errorCodeReadStatus.code == Err::E2_ERROR;
      if (!out.errorCodeReadStatus.ok() && !changed) {
        return out.errorCodeReadStatus;
      }
      out.errorCode = code;
      out.errorCodeValid = !changed;
    }
    return Status::Error(Err::CO2_SENSOR_ERROR, "CO2 sensor status error",
                         out.errorCodeValid ? out.errorCode : out.statusByte);
  }

  out.ppmValid = true;
  return Status::Ok();
}

// ============================================================================
// Firmware / Spec Version
// ============================================================================

Status EE871::readFirmwareVersion(uint8_t& main, uint8_t& sub) {
  uint8_t buf[2] = {0};
  Status st = customRead(cmd::CUSTOM_FW_VERSION_MAIN, buf, 2);
  if (!st.ok()) {
    return st;
  }
  main = buf[0];
  sub = buf[1];
  return Status::Ok();
}

Status EE871::readE2SpecVersion(uint8_t& version) {
  return customRead(cmd::CUSTOM_E2_SPEC_VERSION, version);
}

// ============================================================================
// Feature Discovery
// ============================================================================

Status EE871::readOperatingFunctions(uint8_t& bits) {
  return customRead(cmd::CUSTOM_OPERATING_FUNCTIONS, bits);
}

Status EE871::readOperatingModeSupport(uint8_t& bits) {
  return customRead(cmd::CUSTOM_OPERATING_MODE_SUPPORT, bits);
}

Status EE871::readSpecialFeatures(uint8_t& bits) {
  return customRead(cmd::CUSTOM_SPECIAL_FEATURES, bits);
}

// ============================================================================
// Identity Strings
// ============================================================================

Status EE871::readSerialNumber(uint8_t* buf) {
  if (!_initialized) {
    return Status::Error(Err::NOT_INITIALIZED, "Driver not initialized");
  }
  if (buf == nullptr) {
    return Status::Error(Err::INVALID_PARAM, "Null buffer");
  }
  if (!hasSerialNumber()) {
    return _missingFeature("Serial number not supported");
  }
  return customRead(cmd::CUSTOM_SERIAL_START, buf, cmd::CUSTOM_SERIAL_LEN);
}

Status EE871::readPartName(uint8_t* buf) {
  if (!_initialized) {
    return Status::Error(Err::NOT_INITIALIZED, "Driver not initialized");
  }
  if (buf == nullptr) {
    return Status::Error(Err::INVALID_PARAM, "Null buffer");
  }
  if (!hasPartName()) {
    return _missingFeature("Part name not supported");
  }
  return customRead(cmd::CUSTOM_PART_NAME_START, buf, cmd::CUSTOM_PART_NAME_LEN);
}

Status EE871::writePartName(const uint8_t* buf) {
  _beginPersistentOperation(PersistentOperation::PART_NAME, cmd::CUSTOM_PART_NAME_START,
                            nullptr, cmd::CUSTOM_PART_NAME_LEN);
  if (!_initialized) {
    return _finishPersistentOperation(Status::Error(Err::NOT_INITIALIZED, "Driver not initialized"));
  }
  if (buf == nullptr) {
    return _finishPersistentOperation(Status::Error(Err::INVALID_PARAM, "Null buffer"));
  }
  if (!hasPartName()) {
    return _finishPersistentOperation(_missingFeature("Part name not supported"));
  }
  // Preserve precondition rejection without accessing the caller's buffer.
  for (uint8_t i = 0; i < cmd::CUSTOM_PART_NAME_LEN; ++i) {
    _lastPersistentOperation.requested[i] = buf[i];
  }
  _lastPersistentOperation.requestedValidMask = 0xFFFF;
  for (uint8_t i = 0; i < cmd::CUSTOM_PART_NAME_LEN; ++i) {
    Status st = _customWriteDirect(cmd::CUSTOM_PART_NAME_START + i, buf[i]);
    if (!st.ok()) {
      return _finishPersistentOperation(st);
    }
  }
  return _finishPersistentOperation(Status::Ok());
}

// ============================================================================
// Bus Address
// ============================================================================

Status EE871::readBusAddress(uint8_t& address) {
  // Address can always be read, guard only applies to write
  return customRead(cmd::CUSTOM_BUS_ADDRESS, address);
}

Status EE871::writeBusAddress(uint8_t address) {
  _beginPersistentOperation(PersistentOperation::BUS_ADDRESS, cmd::CUSTOM_BUS_ADDRESS, &address, 1);
  if (!_initialized) {
    return _finishPersistentOperation(Status::Error(Err::NOT_INITIALIZED, "Driver not initialized"));
  }
  if (address > cmd::BUS_ADDRESS_MAX) {
    return _finishPersistentOperation(Status::Error(Err::OUT_OF_RANGE, "Address must be 0-7", address));
  }
  if (!hasAddressConfig()) {
    return _finishPersistentOperation(_missingFeature("Address config not supported"));
  }
  // Still reachable here? This also uses up the custom pointer: with a fresh one the probe
  // acknowledges the next control byte for any address.
  uint8_t stored = 0;
  Status st = customRead(cmd::CUSTOM_BUS_ADDRESS, stored);
  if (st.ok() && address != _config.deviceAddress) st = _requireFreeAddress(address);
  if (st.ok()) st = _customWriteDirect(cmd::CUSTOM_BUS_ADDRESS, address);
  return _finishPersistentOperation(st);
}

Status EE871::_requireFreeAddress(uint8_t address) {
  uint8_t value = 0;
  ReadAttemptInfo attempt;
  const Status st = _readControlByteRaw(cmd::makeControlRead(cmd::MAIN_TYPE_LO, address), value, &attempt);
  if (attempt.controlNack) return attempt.stopStatus;
  if (st.ok() || st.code == Err::PEC_MISMATCH) {
    return Status::Error(Err::ADDRESS_IN_USE, "Another device answers at the new address", address);
  }
  return st;
}

// ============================================================================
// Measurement Interval
// ============================================================================

Status EE871::readMeasurementInterval(uint16_t& intervalDeciSeconds) {
  // Interval can always be read, guard only applies to write
  uint8_t buf[2] = {0};
  Status st = customRead(cmd::CUSTOM_INTERVAL_L, buf, 2);
  if (!st.ok()) {
    return st;
  }
  intervalDeciSeconds = static_cast<uint16_t>(buf[0]) | (static_cast<uint16_t>(buf[1]) << 8);
  return Status::Ok();
}

Status EE871::readCo2IntervalFactor(int8_t& factor) {
  if (!_initialized) {
    return Status::Error(Err::NOT_INITIALIZED, "Driver not initialized");
  }
  if (!hasSpecificInterval()) {
    return _missingFeature("Specific interval not supported");
  }
  uint8_t raw = 0;
  Status st = customRead(cmd::CUSTOM_CO2_INTERVAL_FACTOR, raw);
  if (!st.ok()) {
    return st;
  }
  factor = static_cast<int8_t>(raw);
  return Status::Ok();
}

Status EE871::writeCo2IntervalFactor(int8_t factor) {
  const uint8_t raw = static_cast<uint8_t>(factor);
  _beginPersistentOperation(PersistentOperation::CO2_INTERVAL_FACTOR,
                            cmd::CUSTOM_CO2_INTERVAL_FACTOR, &raw, 1);
  if (!_initialized) {
    return _finishPersistentOperation(Status::Error(Err::NOT_INITIALIZED, "Driver not initialized"));
  }
  if (!hasSpecificInterval()) {
    return _finishPersistentOperation(_missingFeature("Specific interval not supported"));
  }
  return _finishPersistentOperation(_customWriteDirect(cmd::CUSTOM_CO2_INTERVAL_FACTOR, raw));
}

// ============================================================================
// Filter / Operating Mode
// ============================================================================

Status EE871::readCo2Filter(uint8_t& filter) {
  // Filter can always be read, guard only applies to write
  return customRead(cmd::CUSTOM_FILTER_CO2, filter);
}

Status EE871::writeCo2Filter(uint8_t filter) {
  _beginPersistentOperation(PersistentOperation::CO2_FILTER, cmd::CUSTOM_FILTER_CO2, &filter, 1);
  if (!_initialized) {
    return _finishPersistentOperation(Status::Error(Err::NOT_INITIALIZED, "Driver not initialized"));
  }
  if (!hasFilterConfig()) {
    return _finishPersistentOperation(_missingFeature("Filter config not supported"));
  }
  return _finishPersistentOperation(_customWriteDirect(cmd::CUSTOM_FILTER_CO2, filter));
}

Status EE871::readOperatingMode(uint8_t& mode) {
  if (!_initialized) {
    return Status::Error(Err::NOT_INITIALIZED, "Driver not initialized");
  }
  if (!hasLowPowerMode() && !hasE2Priority()) {
    return _missingFeature("Operating mode not supported");
  }

  uint8_t value = 0;
  Status st = customRead(cmd::CUSTOM_OPERATING_MODE, value);
  if (!st.ok()) {
    return st;
  }
  if ((value & static_cast<uint8_t>(~0x03U)) != 0U) {
    return Status::Error(Err::OUT_OF_RANGE, "Invalid operating mode bits", value);
  }
  if ((value & cmd::OPERATING_MODE_MEASUREMODE_MASK) != 0U && !hasLowPowerMode()) {
    return _missingFeature("Low power mode not supported", value);
  }
  if ((value & cmd::OPERATING_MODE_E2_PRIORITY_MASK) != 0U && !hasE2Priority()) {
    return _missingFeature("E2 priority not supported", value);
  }
  mode = value;
  return Status::Ok();
}

Status EE871::writeOperatingMode(uint8_t mode) {
  _beginPersistentOperation(PersistentOperation::OPERATING_MODE, cmd::CUSTOM_OPERATING_MODE, &mode, 1);
  if (!_initialized) {
    return _finishPersistentOperation(Status::Error(Err::NOT_INITIALIZED, "Driver not initialized"));
  }
  // Only bits 0 and 1 are valid.
  if (mode > 0x03) {
    return _finishPersistentOperation(Status::Error(Err::OUT_OF_RANGE, "Invalid mode bits", mode));
  }
  if (!hasLowPowerMode() && !hasE2Priority()) {
    return _finishPersistentOperation(_missingFeature("Operating mode not supported"));
  }
  // Check if requested mode bits are supported
  if ((mode & cmd::OPERATING_MODE_MEASUREMODE_MASK) && !hasLowPowerMode()) {
    return _finishPersistentOperation(_missingFeature("Low power mode not supported"));
  }
  if ((mode & cmd::OPERATING_MODE_E2_PRIORITY_MASK) && !hasE2Priority()) {
    return _finishPersistentOperation(_missingFeature("E2 priority not supported"));
  }
  return _finishPersistentOperation(_customWriteDirect(cmd::CUSTOM_OPERATING_MODE, mode));
}

// ============================================================================
// Auto Adjustment
// ============================================================================

Status EE871::readAutoAdjustStatus(bool& running) {
  if (!_initialized) {
    return Status::Error(Err::NOT_INITIALIZED, "Driver not initialized");
  }
  if (!hasAutoAdjust()) {
    return _missingFeature("Auto adjust not supported");
  }
  uint8_t raw = 0;
  Status st = customRead(cmd::CUSTOM_AUTO_ADJUST, raw);
  if (!st.ok()) {
    return st;
  }
  if ((raw & cmd::AUTO_ADJUST_RESERVED_MASK) != 0U) {
    return Status::Error(Err::OUT_OF_RANGE, "Invalid auto adjust status bits", raw);
  }
  running = (raw & cmd::AUTO_ADJUST_RUNNING_MASK) != 0;
  return Status::Ok();
}

Status EE871::startAutoAdjust() {
  const uint8_t request = 0x01;
  _beginPersistentOperation(PersistentOperation::AUTO_ADJUST, cmd::CUSTOM_AUTO_ADJUST, &request, 1);
  bool running = false;
  Status st = readAutoAdjustStatus(running);
  if (!st.ok()) {
    return _finishPersistentOperation(st);
  }
  if (running) {
    return _finishPersistentOperation(Status::Error(Err::BUSY, "Auto adjustment already running"));
  }
  // Writing 1 starts auto adjustment (cannot be stopped)
  return _finishPersistentOperation(_customWriteDirect(cmd::CUSTOM_AUTO_ADJUST, request));
}

// ============================================================================
// Calibration
// ============================================================================

Status EE871::readCo2Offset(int16_t& offset) {
  Status st = _requireCo2AdjustmentSupport(cmd::CUSTOM_ADJUSTMENT_SUPPORT);
  if (!st.ok()) {
    return st;
  }
  uint8_t buf[2] = {0};
  st = customRead(cmd::CUSTOM_CO2_OFFSET_L, buf, 2);
  if (!st.ok()) {
    return st;
  }
  offset = static_cast<int16_t>(static_cast<uint16_t>(buf[0]) |
                                (static_cast<uint16_t>(buf[1]) << 8));
  return Status::Ok();
}

Status EE871::writeCo2Offset(int16_t offset) {
  const uint16_t raw = static_cast<uint16_t>(offset);
  const uint8_t requested[2] = {static_cast<uint8_t>(raw), static_cast<uint8_t>(raw >> 8)};
  _beginPersistentOperation(PersistentOperation::CO2_OFFSET, cmd::CUSTOM_CO2_OFFSET_L, requested, 2);
  return _finishPersistentOperation(_writeCo2AdjustmentPair(cmd::CUSTOM_CO2_OFFSET_L, raw));
}

Status EE871::readCo2Gain(uint16_t& gain) {
  Status st = _requireCo2AdjustmentSupport(cmd::CUSTOM_ADJUSTMENT_SUPPORT);
  if (!st.ok()) {
    return st;
  }
  uint8_t buf[2] = {0};
  st = customRead(cmd::CUSTOM_CO2_GAIN_L, buf, 2);
  if (!st.ok()) {
    return st;
  }
  gain = static_cast<uint16_t>(buf[0]) | (static_cast<uint16_t>(buf[1]) << 8);
  return Status::Ok();
}

Status EE871::writeCo2Gain(uint16_t gain) {
  const uint8_t requested[2] = {static_cast<uint8_t>(gain), static_cast<uint8_t>(gain >> 8)};
  _beginPersistentOperation(PersistentOperation::CO2_GAIN, cmd::CUSTOM_CO2_GAIN_L, requested, 2);
  return _finishPersistentOperation(_writeCo2AdjustmentPair(cmd::CUSTOM_CO2_GAIN_L, gain));
}

Status EE871::_writeCo2AdjustmentPair(uint8_t lowAddress, uint16_t value) {
  Status st = _requireCo2AdjustmentSupport(cmd::CUSTOM_ADJUSTMENT_SUPPORT);
  if (!st.ok()) {
    return st;
  }
  // Offset and gain commit/verify each byte separately. The interval pair has
  // a different commit boundary and deliberately does not use this helper.
  st = _customWriteDirect(lowAddress, static_cast<uint8_t>(value));
  if (!st.ok()) return st;
  return _customWriteDirect(lowAddress + 1, static_cast<uint8_t>(value >> 8));
}

Status EE871::readCo2CalPoints(uint16_t& lower, uint16_t& upper) {
  Status st = _requireCo2AdjustmentSupport(cmd::CUSTOM_ADJUSTMENT_POINT_SUPPORT);
  if (!st.ok()) {
    return st;
  }
  uint8_t buf[4] = {0};
  st = customRead(cmd::CUSTOM_CO2_POINT_L_L, buf, 4);
  if (!st.ok()) {
    return st;
  }
  lower = static_cast<uint16_t>(buf[0]) | (static_cast<uint16_t>(buf[1]) << 8);
  upper = static_cast<uint16_t>(buf[2]) | (static_cast<uint16_t>(buf[3]) << 8);
  return Status::Ok();
}

Status EE871::writeCo2CalPoints(uint16_t lower, uint16_t upper) {
  const uint8_t bytes[] = {static_cast<uint8_t>(lower), static_cast<uint8_t>(lower >> 8),
                           static_cast<uint8_t>(upper), static_cast<uint8_t>(upper >> 8)};
  _beginPersistentOperation(PersistentOperation::CO2_CAL_POINTS, cmd::CUSTOM_CO2_POINT_L_L,
                            bytes, sizeof(bytes));
  Status st = _requireCo2AdjustmentSupport(cmd::CUSTOM_ADJUSTMENT_POINT_SUPPORT);
  for (uint8_t i = 0; st.ok() && i < sizeof(bytes); ++i) {
    st = _customWriteDirect(cmd::CUSTOM_CO2_POINT_L_L + i, bytes[i]);
  }
  return _finishPersistentOperation(st);
}

Status EE871::readAdjustmentSupport(AdjustmentSupport& out) {
  uint8_t flags[4] = {};
  const Status st = customRead(cmd::CUSTOM_ADJUSTMENT_SUPPORT, flags, sizeof(flags));
  if (!st.ok()) return st;
  out.offsetGain = flags[0];
  out.calPoints = flags[1];
  out.globalDate = flags[2];
  out.co2Date = flags[3];
  return Status::Ok();
}

Status EE871::_requireDateSupport(uint8_t start) {
  if (start == cmd::CUSTOM_CO2_ADJUSTMENT_DATE) {
    return _requireCo2AdjustmentSupport(cmd::CUSTOM_CO2_DATE_SUPPORT);
  }
  uint8_t flags = 0;
  const Status st = customRead(cmd::CUSTOM_GLOBAL_DATE_SUPPORT, flags);
  if (!st.ok()) return st;
  if (flags != cmd::GLOBAL_DATE_MASK) {
    const int32_t detail = (static_cast<int32_t>(cmd::CUSTOM_GLOBAL_DATE_SUPPORT) << 8) | flags;
    return Status::Error(Err::NOT_SUPPORTED, "Global adjustment date not supported", detail);
  }
  return Status::Ok();
}

Status EE871::readGlobalAdjustmentDate(AdjustmentDate& out) {
  return _readAdjustmentDate(cmd::CUSTOM_GLOBAL_ADJUSTMENT_DATE, out);
}

Status EE871::readCo2AdjustmentDate(AdjustmentDate& out) {
  return _readAdjustmentDate(cmd::CUSTOM_CO2_ADJUSTMENT_DATE, out);
}

Status EE871::_readAdjustmentDate(uint8_t start, AdjustmentDate& out) {
  Status st = _requireDateSupport(start);
  if (!st.ok()) return st;
  uint8_t bytes[cmd::ADJUSTMENT_DATE_LEN] = {};
  st = customRead(start, bytes, sizeof(bytes));
  if (!st.ok()) return st;
  out.year = bytes[0];
  out.month = bytes[1];
  out.day = bytes[2];
  return Status::Ok();
}

Status EE871::writeGlobalAdjustmentDate(const AdjustmentDate& date) {
  return _writeAdjustmentDate(cmd::CUSTOM_GLOBAL_ADJUSTMENT_DATE, date);
}

Status EE871::writeCo2AdjustmentDate(const AdjustmentDate& date) {
  return _writeAdjustmentDate(cmd::CUSTOM_CO2_ADJUSTMENT_DATE, date);
}

Status EE871::_writeAdjustmentDate(uint8_t start, const AdjustmentDate& date) {
  const auto operation = start == cmd::CUSTOM_GLOBAL_ADJUSTMENT_DATE
      ? PersistentOperation::GLOBAL_ADJUSTMENT_DATE : PersistentOperation::CO2_ADJUSTMENT_DATE;
  const uint8_t bytes[] = {date.year, date.month, date.day};
  _beginPersistentOperation(operation, start, bytes, sizeof(bytes));
  if (!_initialized) {
    return _finishPersistentOperation(Status::Error(Err::NOT_INITIALIZED, "Driver not initialized"));
  }
  if (!date.isValid()) {
    return _finishPersistentOperation(Status::Error(Err::OUT_OF_RANGE, "Invalid adjustment date"));
  }
  Status st = _requireDateSupport(start);
  for (uint8_t i = 0; st.ok() && i < sizeof(bytes); ++i) {
    st = _customWriteDirect(start + i, bytes[i]);
  }
  return _finishPersistentOperation(st);
}

// ============================================================================
// Bus Safety
// ============================================================================

Status EE871::busReset() {
  if (!_initialized) {
    return Status::Error(Err::NOT_INITIALIZED, "Driver not initialized");
  }

  return _busResetRaw();
}

Status EE871::_busResetRaw() {
  // Clock out 9+ pulses with SDA high to reset slave state machine
  setSda(_config, true);
  for (uint8_t i = 0; i < cmd::BUS_RESET_CLOCKS; ++i) {
    setScl(_config, false);
    delayUs(_config, _config.clockLowUs, nullptr);
    if (readScl(_config)) {
      releaseBusLines(_config);
      return Status::Error(Err::BUS_STUCK, "SCL did not go low during reset");
    }
    setScl(_config, true);
    Status st = waitSclHigh(_config, _config.flashStretchTimeoutUs, nullptr);
    if (!st.ok()) {
      releaseBusLines(_config);
      return Status::Error(Err::BUS_STUCK, "SCL stuck during reset");
    }
    delayUs(_config, _config.clockHighUs, nullptr);
  }

  // Generate a stretch-aware STOP; e2Stop establishes its own full low phase.
  Status stopStatus = e2Stop(_config, _config.flashStretchTimeoutUs);
  if (!stopStatus.ok()) {
    if (stopStatus.code == Err::TIMEOUT) {
      return Status::Error(Err::BUS_STUCK, "SCL stuck during reset STOP");
    }
    return stopStatus;
  }

  // Verify bus is now idle
  if (!readScl(_config) || !readSda(_config)) {
    return Status::Error(Err::BUS_STUCK, "Bus stuck after reset");
  }

  return Status::Ok();
}

Status EE871::checkBusIdle() {
  if (!_initialized) {
    return Status::Error(Err::NOT_INITIALIZED, "Driver not initialized");
  }

  const bool sclHigh = readScl(_config);
  const bool sdaHigh = readSda(_config);

  if (!sclHigh && !sdaHigh) {
    return Status::Error(Err::BUS_STUCK, "Both SCL and SDA stuck low");
  }
  if (!sclHigh) {
    return Status::Error(Err::BUS_STUCK, "SCL stuck low");
  }
  if (!sdaHigh) {
    return Status::Error(Err::BUS_STUCK, "SDA stuck low");
  }

  return Status::Ok();
}

Status EE871::_validateIdentityRaw() {
  uint8_t groupLow = 0;
  uint8_t groupHigh = 0;
  uint8_t subgroup = 0;
  uint8_t availableMeasurements = 0;

  Status st = _readControlByteRaw(
      cmd::makeControlRead(cmd::MAIN_TYPE_LO, _config.deviceAddress), groupLow);
  if (!st.ok()) {
    return st;
  }
  st = _readControlByteRaw(
      cmd::makeControlRead(cmd::MAIN_TYPE_HI, _config.deviceAddress), groupHigh);
  if (!st.ok()) {
    return st;
  }
  const uint16_t group =
      static_cast<uint16_t>(groupLow) | (static_cast<uint16_t>(groupHigh) << 8);
  if (group != cmd::SENSOR_GROUP_ID) {
    return Status::Error(Err::NOT_SUPPORTED, "Unexpected group id", group);
  }

  st = _readControlByteRaw(
      cmd::makeControlRead(cmd::MAIN_TYPE_SUB, _config.deviceAddress), subgroup);
  if (!st.ok()) {
    return st;
  }
  if (subgroup != cmd::SENSOR_SUBGROUP_ID) {
    return Status::Error(Err::NOT_SUPPORTED, "Unexpected subgroup id", subgroup);
  }

  st = _readControlByteRaw(
      cmd::makeControlRead(cmd::MAIN_AVAIL_MEAS, _config.deviceAddress),
      availableMeasurements);
  if (!st.ok()) {
    return st;
  }
  if ((availableMeasurements & cmd::AVAILABLE_MEAS_RESERVED_MASK) != 0U) {
    return Status::Error(Err::NOT_SUPPORTED, "Invalid availability bits", availableMeasurements);
  }
  if ((availableMeasurements & cmd::AVAILABLE_MEAS_MASK) == 0U) {
    return Status::Error(Err::NOT_SUPPORTED, "CO2 measurement not available",
                         availableMeasurements);
  }
  return Status::Ok();
}

Status EE871::_requireCo2AdjustmentSupport(uint8_t address) {
  uint8_t flags = 0;
  Status st = customRead(address, flags);
  if (!st.ok()) {
    return st;
  }
  const int32_t detail = (static_cast<int32_t>(address) << 8) | flags;
  if ((flags & cmd::ADJUSTMENT_SUPPORT_RESERVED_MASK) != 0U) {
    return Status::Error(Err::NOT_SUPPORTED, "Invalid adjustment support flags", detail);
  }
  if ((flags & cmd::ADJUSTMENT_CO2_MASK) == 0U) {
    return Status::Error(Err::NOT_SUPPORTED, "CO2 adjustment function not supported", detail);
  }
  return Status::Ok();
}

Status EE871::_readFeatureFlagsRaw(uint8_t& operatingFunctions,
                                   uint8_t& operatingModeSupport,
                                   uint8_t& specialFeatures) {
  uint8_t flags[3] = {};
  const Status st = _readCustomConfirmed(cmd::CUSTOM_OPERATING_FUNCTIONS, flags,
                                        sizeof(flags), CustomReadMode::RAW);
  if (!st.ok()) return st;
  static constexpr uint8_t RESERVED_MASKS[] = {
      cmd::OPERATING_FUNCTIONS_RESERVED_MASK,
      cmd::MODE_SUPPORT_RESERVED_MASK,
      cmd::SPECIAL_FEATURES_RESERVED_MASK};
  for (uint8_t i = 0; i < 3U; ++i) {
    if ((flags[i] & RESERVED_MASKS[i]) != 0U) {
      const int32_t detail =
          (static_cast<int32_t>(cmd::CUSTOM_OPERATING_FUNCTIONS + i) << 8) | flags[i];
      return Status::Error(Err::NOT_SUPPORTED, "Invalid feature support flags", detail);
    }
  }
  operatingFunctions = flags[0];
  operatingModeSupport = flags[1];
  specialFeatures = flags[2];
  return Status::Ok();
}

Status EE871::_recoverTracked() {
  Status st = _busResetRaw();
  if (st.ok()) {
    st = _validateIdentityRaw();
  }
  uint8_t operatingFunctions = 0;
  uint8_t operatingModeSupport = 0;
  uint8_t specialFeatures = 0;
  if (st.ok()) {
    st = _readFeatureFlagsRaw(operatingFunctions, operatingModeSupport,
                              specialFeatures);
  }
  if (st.ok()) {
    _operatingFunctions = operatingFunctions;
    _operatingModeSupport = operatingModeSupport;
    _specialFeatures = specialFeatures;
    _capabilitiesKnown = true;
  } else {
    (void)invalidateDeviceState();
  }
  _updateHealth(st);
  if (!st.ok()) _driverState = DriverState::OFFLINE;
  return st;
}

Status EE871::_missingFeature(const char* text, int32_t detail) const {
  if (!_capabilitiesKnown) {
    return Status::Error(Err::STATE_UNKNOWN, "Capabilities unknown; call recover()");
  }
  return Status::Error(Err::NOT_SUPPORTED, text, detail);
}

Status EE871::_readControlByteRaw(uint8_t controlByte, uint8_t& data,
                                  ReadAttemptInfo* attempt) {
  if (attempt != nullptr) *attempt = ReadAttemptInfo{};
  Status st = e2Start(_config);
  if (!st.ok()) {
    return st;
  }

  uint32_t elapsedUs = 0;
  st = writeByte(_config, controlByte, &elapsedUs);
  if (!st.ok()) {
    return finishWithStop(_config, st, controlByte, _lastCleanupError);
  }

  bool acked = false;
  st = readAck(_config, acked, &elapsedUs);
  if (!st.ok()) {
    return finishWithStop(_config, st, controlByte, _lastCleanupError);
  }
  if (!acked) {
    st = finishWithStop(_config, Status::Error(Err::NACK, "Control byte NACK"), controlByte, _lastCleanupError);
    if (attempt != nullptr) *attempt = {true, _lastCleanupError};
    return st;
  }

  uint8_t value = 0;
  elapsedUs = 0;
  st = readByte(_config, value, &elapsedUs);
  if (!st.ok()) {
    return finishWithStop(_config, st, controlByte, _lastCleanupError);
  }
  st = sendAck(_config, true, &elapsedUs);
  if (!st.ok()) {
    return finishWithStop(_config, st, controlByte, _lastCleanupError);
  }

  uint8_t pec = 0;
  elapsedUs = 0;
  st = readByte(_config, pec, &elapsedUs);
  if (!st.ok()) {
    return finishWithStop(_config, st, controlByte, _lastCleanupError);
  }
  st = sendAck(_config, false, &elapsedUs);
  if (!st.ok()) {
    return finishWithStop(_config, st, controlByte, _lastCleanupError);
  }

  const uint8_t expected = calcPecRead(controlByte, value);
  st = finishWithStop(_config, pec == expected
      ? Status::Ok() : Status::Error(Err::PEC_MISMATCH, "PEC mismatch", pec),
      controlByte, _lastCleanupError);
  if (st.ok()) data = value;
  return st;
}

Status EE871::_readControlByteTracked(uint8_t controlByte, uint8_t& data) {
  if (!permitsReadNackRetry(controlByte)) {
    return _updateHealth(_readControlByteRaw(controlByte, data));
  }

  Status st = Status::Ok();
  bool sawNack = false;
  for (uint8_t retry = 0; retry <= _config.readNackRetries; ++retry) {
    if (retry != 0U) incrementSaturated(_readRetry.retries);
    ReadAttemptInfo attempt;
    st = _readControlByteRaw(controlByte, data, &attempt);
    if (attempt.controlNack) {
      incrementSaturated(_readRetry.controlNacks);
      if (!sawNack) {
        _readRetry.lastControlByte = controlByte;
        _readRetry.lastCleanupError = Status::Ok();
        _readRetry.cleanupBlocked = false;
        _readRetry.retryVetoed = false;
        _readRetry.lastRecovered = false;
        sawNack = true;
      }
    }
    if (sawNack) {
      _readRetry.lastRetriesUsed = retry;
      _readRetry.lastError = st;
    }
    if (st.ok()) {
      if (retry != 0U) {
        incrementSaturated(_readRetry.recovered);
        _readRetry.lastRecovered = true;
      }
      break;
    }
    if (!attempt.controlNack) break;
    if (!attempt.stopStatus.ok()) {
      _readRetry.cleanupBlocked = true;
      _readRetry.lastCleanupError = attempt.stopStatus;
      break;
    }
    if (retry == _config.readNackRetries) {
      if (retry != 0U) incrementSaturated(_readRetry.exhausted);
      break;
    }

    // HAL failures/deadlines are application-owned; the optional guard lets
    // that owner veto further bus traffic without replacing the original NACK.
    if (_config.allowReadRetry != nullptr && !_config.allowReadRetry(_config.busUser)) {
      _readRetry.retryVetoed = true;
      break;
    }
    Status idle = checkBusIdle();
    if (!idle.ok()) {
      _readRetry.cleanupBlocked = true;
      _readRetry.lastCleanupError = idle;
      break;
    }
    delayUs(_config, cmd::READ_NACK_RETRY_DELAY_US, nullptr);
    if (_config.allowReadRetry != nullptr && !_config.allowReadRetry(_config.busUser)) {
      _readRetry.retryVetoed = true;
      break;
    }
    idle = checkBusIdle();
    if (!idle.ok()) {
      _readRetry.cleanupBlocked = true;
      _readRetry.lastCleanupError = idle;
      break;
    }
    // The idle read callbacks can themselves latch an application HAL error.
    if (_config.allowReadRetry != nullptr && !_config.allowReadRetry(_config.busUser)) {
      _readRetry.retryVetoed = true;
      break;
    }
  }
  return _updateHealth(st);
}

Status EE871::_writeCommandRaw(uint8_t controlByte, uint8_t addressByte, uint8_t dataByte,
                               PersistentEffect* effect) {
  if (effect != nullptr) {
    *effect = PersistentEffect::NONE;
  }

  Status st = e2Start(_config);
  if (!st.ok()) {
    return st;
  }

  uint32_t elapsedUs = 0;
  st = writeByte(_config, controlByte, &elapsedUs);
  if (!st.ok()) {
    return finishWithStop(_config, st, controlByte, _lastCleanupError);
  }
  bool acked = false;
  st = readAck(_config, acked, &elapsedUs);
  if (!st.ok()) {
    return finishWithStop(_config, st, controlByte, _lastCleanupError);
  }
  if (!acked) {
    return finishWithStop(_config, Status::Error(Err::NACK, "Control byte NACK"),
                          controlByte, _lastCleanupError);
  }

  elapsedUs = 0;
  st = writeByte(_config, addressByte, &elapsedUs);
  if (!st.ok()) {
    return finishWithStop(_config, st, controlByte, _lastCleanupError);
  }
  st = readAck(_config, acked, &elapsedUs);
  if (!st.ok()) {
    return finishWithStop(_config, st, controlByte, _lastCleanupError);
  }
  if (!acked) {
    return finishWithStop(_config, Status::Error(Err::NACK, "Address byte NACK"),
                          controlByte, _lastCleanupError);
  }

  elapsedUs = 0;
  st = writeByte(_config, dataByte, &elapsedUs);
  if (!st.ok()) {
    return finishWithStop(_config, st, controlByte, _lastCleanupError);
  }
  st = readAck(_config, acked, &elapsedUs);
  if (!st.ok()) {
    return finishWithStop(_config, st, controlByte, _lastCleanupError);
  }
  if (!acked) {
    return finishWithStop(_config, Status::Error(Err::NACK, "Data byte NACK"),
                          controlByte, _lastCleanupError);
  }

  const uint8_t pec = calcPecWrite(controlByte, addressByte, dataByte);
  elapsedUs = 0;
  // Once PEC transmission starts, a timeout cannot prove the device rejected
  // the write. Conservatively retain uncertainty until a definite PEC NACK.
  if (effect != nullptr) {
    *effect = PersistentEffect::POSSIBLE;
  }
  st = writeByte(_config, pec, &elapsedUs);
  if (!st.ok()) {
    return finishWithStop(_config, st, controlByte, _lastCleanupError);
  }
  bool ackSampled = false;
  st = readAck(_config, acked, &elapsedUs, &ackSampled);
  if (ackSampled && effect != nullptr) {
    *effect = acked ? PersistentEffect::ACKNOWLEDGED : PersistentEffect::NONE;
  }
  if (!st.ok()) {
    return finishWithStop(_config, st, controlByte, _lastCleanupError);
  }
  if (!acked) {
    return finishWithStop(_config, Status::Error(Err::NACK, "PEC NACK"), controlByte, _lastCleanupError);
  }

  return finishWithStop(_config, Status::Ok(), controlByte, _lastCleanupError);
}

Status EE871::_writeCommandTracked(uint8_t controlByte, uint8_t addressByte, uint8_t dataByte) {
  PersistentEffect effect = PersistentEffect::NONE;
  Status st = _writeCommandRaw(controlByte, addressByte, dataByte, &effect);
  if (controlByte == cmd::makeControlWrite(cmd::MAIN_CUSTOM_WRITE, _config.deviceAddress)) {
    const uint8_t index = addressByte - _lastPersistentOperation.startAddress;
    const uint16_t bit = static_cast<uint16_t>(uint32_t{1} << index);
    _lastPersistentOperation.attemptedMask |= bit;
    if (effect != PersistentEffect::NONE) _lastPersistentOperation.possibleEffectMask |= bit;
    if (effect == PersistentEffect::ACKNOWLEDGED) _lastPersistentOperation.acknowledgedMask |= bit;
  }
  return _updateHealth(st);
}

Status EE871::_updateHealth(const Status& st) {
  if (!_initialized) {
    return st;
  }
  if (st.inProgress()) {
    return st;
  }

  if (st.ok()) {
    _lastOkMs = _nowMs;
    _consecutiveFailures = 0;
    incrementSaturated(_totalSuccess);
    _driverState = DriverState::READY;
  } else {
    _lastErrorMs = _nowMs;
    _lastError = st;
    incrementSaturated(_totalFailures);
    if (_consecutiveFailures != std::numeric_limits<uint8_t>::max()) {
      _consecutiveFailures++;
    }
    // Only a success ends OFFLINE, also the one of a failed recover() below the threshold.
    if (_consecutiveFailures >= _config.offlineThreshold) {
      _driverState = DriverState::OFFLINE;
    } else if (_driverState != DriverState::OFFLINE) {
      _driverState = DriverState::DEGRADED;
    }
  }

  return st;
}

} // namespace EE871
