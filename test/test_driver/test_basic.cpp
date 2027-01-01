/// @file test_basic.cpp
/// @brief Native contract tests for EE871 validation and lifecycle guards.

#include <cstdio>
#include <cstring>
#include <initializer_list>
#include <type_traits>

#include <unity.h>

#include "EE871/Config.h"
#include "EE871/EE871.h"
#include "EE871/Status.h"
#include "../support/FakeE2Transport.h"

using namespace EE871;
using EE871Test::FakeE2Transport;

static_assert(!std::is_copy_constructible_v<EE871::EE871>);
static_assert(!std::is_copy_assignable_v<EE871::EE871>);
static_assert(!std::is_move_constructible_v<EE871::EE871>);
static_assert(!std::is_move_assignable_v<EE871::EE871>);

void setUp() {}
void tearDown() {}

static Status beginFakeDevice(EE871::EE871& dev,
                              FakeE2Transport& fake,
                              uint8_t offlineThreshold = 5) {
  Config cfg = fake.makeConfig(offlineThreshold);
  return dev.begin(cfg);
}

static void assertSameStatus(const Status& expected, const Status& actual) {
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(expected.code),
                          static_cast<uint8_t>(actual.code));
  TEST_ASSERT_EQUAL_INT32(expected.detail, actual.detail);
  TEST_ASSERT_EQUAL_STRING(expected.msg, actual.msg);
}

static void assertSamePersistentOperation(const PersistentOperationResult& expected,
                                           const PersistentOperationResult& actual) {
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(expected.operation),
                          static_cast<uint8_t>(actual.operation));
  TEST_ASSERT_EQUAL_UINT8(expected.startAddress, actual.startAddress);
  TEST_ASSERT_EQUAL_UINT8(expected.length, actual.length);
  TEST_ASSERT_EQUAL_UINT8_ARRAY(expected.requested, actual.requested,
                                PersistentOperationResult::CAPACITY);
  TEST_ASSERT_EQUAL_UINT8_ARRAY(expected.observed, actual.observed,
                                PersistentOperationResult::CAPACITY);
  TEST_ASSERT_EQUAL_HEX16(expected.requestedValidMask, actual.requestedValidMask);
  TEST_ASSERT_EQUAL_HEX16(expected.attemptedMask, actual.attemptedMask);
  TEST_ASSERT_EQUAL_HEX16(expected.possibleEffectMask, actual.possibleEffectMask);
  TEST_ASSERT_EQUAL_HEX16(expected.acknowledgedMask, actual.acknowledgedMask);
  TEST_ASSERT_EQUAL_HEX16(expected.observedValidMask, actual.observedValidMask);
  TEST_ASSERT_EQUAL_HEX16(expected.matchedMask, actual.matchedMask);
  assertSameStatus(expected.result, actual.result);
}

static void assertPersistentOperation(const EE871::EE871& dev,
                                       PersistentOperation operation,
                                       uint8_t address, uint8_t length,
                                       const Status& result) {
  const PersistentOperationResult evidence = dev.getLastPersistentOperation();
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(operation),
                          static_cast<uint8_t>(evidence.operation));
  TEST_ASSERT_EQUAL_HEX8(address, evidence.startAddress);
  TEST_ASSERT_EQUAL_UINT8(length, evidence.length);
  assertSameStatus(result, evidence.result);
}

static void assertDirtyWithOriginalError(const EE871::EE871& dev, const Status& st) {
  TEST_ASSERT_TRUE(dev.persistentConfigDirty());
  assertSameStatus(st, dev.persistentConfigDirtyError());

  SettingsSnapshot snap;
  TEST_ASSERT_TRUE(dev.getSettings(snap).ok());
  TEST_ASSERT_TRUE(snap.persistentConfigDirty);
  assertSameStatus(st, snap.persistentConfigDirtyError);
}

static Status callCalibrationHelper(EE871::EE871& dev, uint8_t operation,
                                    int16_t& offset, uint16_t& gain,
                                    uint16_t& lower, uint16_t& upper) {
  switch (operation) {
    case 0: return dev.readCo2Offset(offset);
    case 1: return dev.writeCo2Offset(offset);
    case 2: return dev.readCo2Gain(gain);
    case 3: return dev.writeCo2Gain(gain);
    default: return dev.readCo2CalPoints(lower, upper);
  }
}

void test_calibration_guards_reject_missing_or_malformed_support_without_writes() {
  const uint8_t unsupportedFlags[] = {0, 0x07, 0x55, 0xFF, 0x18};
  for (uint8_t flags : unsupportedFlags) {
    FakeE2Transport fake;
    fake.setMemory(cmd::CUSTOM_ADJUSTMENT_SUPPORT, flags);
    fake.setMemory(cmd::CUSTOM_ADJUSTMENT_POINT_SUPPORT, flags);
    EE871::EE871 dev;
    TEST_ASSERT_TRUE(beginFakeDevice(dev, fake).ok());
    const uint32_t failuresBefore = dev.totalFailures();
    for (uint8_t operation = 0; operation < 5; ++operation) {
      int16_t offset = -123;
      uint16_t gain = 456;
      uint16_t lower = 789;
      uint16_t upper = 987;
      const uint32_t readsBefore = fake.controlCount(0x51);
      const Status st = callCalibrationHelper(dev, operation, offset, gain, lower, upper);
      TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::NOT_SUPPORTED),
                              static_cast<uint8_t>(st.code));
      const uint8_t address = operation == 4 ? cmd::CUSTOM_ADJUSTMENT_POINT_SUPPORT
                                             : cmd::CUSTOM_ADJUSTMENT_SUPPORT;
      TEST_ASSERT_EQUAL_INT32((static_cast<int32_t>(address) << 8) | flags, st.detail);
      TEST_ASSERT_EQUAL_UINT32(readsBefore + 2, fake.controlCount(0x51));
      TEST_ASSERT_EQUAL_INT16(-123, offset);
      TEST_ASSERT_EQUAL_UINT16(456, gain);
      TEST_ASSERT_EQUAL_UINT16(789, lower);
      TEST_ASSERT_EQUAL_UINT16(987, upper);
    }
    TEST_ASSERT_EQUAL_UINT32(0, fake.controlCount(0x10));
    TEST_ASSERT_FALSE(dev.persistentConfigDirty());
    TEST_ASSERT_EQUAL_UINT32(failuresBefore, dev.totalFailures());
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::READY),
                            static_cast<uint8_t>(dev.state()));
  }
}

void test_calibration_support_is_read_on_demand_and_independent() {
  FakeE2Transport fake;
  EE871::EE871 dev;
  TEST_ASSERT_TRUE(beginFakeDevice(dev, fake).ok());
  fake.setMemory(cmd::CUSTOM_ADJUSTMENT_SUPPORT, 0);
  uint16_t gain = 123;
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::NOT_SUPPORTED),
                          static_cast<uint8_t>(dev.readCo2Gain(gain).code));
  uint16_t lower = 123;
  uint16_t upper = 456;
  TEST_ASSERT_TRUE(dev.readCo2CalPoints(lower, upper).ok());
  fake.setMemory(cmd::CUSTOM_ADJUSTMENT_SUPPORT, cmd::ADJUSTMENT_CO2_MASK);
  fake.setMemory(cmd::CUSTOM_ADJUSTMENT_POINT_SUPPORT, 0);
  TEST_ASSERT_TRUE(dev.readCo2Gain(gain).ok());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::NOT_SUPPORTED),
                          static_cast<uint8_t>(dev.readCo2CalPoints(lower, upper).code));
}

void test_supported_calibration_helpers_preserve_full_value_ranges() {
  FakeE2Transport fake;
  EE871::EE871 dev;
  TEST_ASSERT_TRUE(beginFakeDevice(dev, fake).ok());
  const int16_t offsets[] = {-32768, -1, 0, 32767};
  for (int16_t expected : offsets) {
    TEST_ASSERT_TRUE(dev.writeCo2Offset(expected).ok());
    int16_t actual = 123;
    TEST_ASSERT_TRUE(dev.readCo2Offset(actual).ok());
    TEST_ASSERT_EQUAL_INT16(expected, actual);
  }
  const uint16_t gains[] = {0, 32768, 65535};
  for (uint16_t expected : gains) {
    TEST_ASSERT_TRUE(dev.writeCo2Gain(expected).ok());
    uint16_t actual = 123;
    TEST_ASSERT_TRUE(dev.readCo2Gain(actual).ok());
    TEST_ASSERT_EQUAL_UINT16(expected, actual);
  }
  fake.setMemory(cmd::CUSTOM_CO2_POINT_U_L, 0xFF);
  fake.setMemory(cmd::CUSTOM_CO2_POINT_U_H, 0xFF);
  uint16_t lower = 123;
  uint16_t upper = 456;
  TEST_ASSERT_TRUE(dev.readCo2CalPoints(lower, upper).ok());
  TEST_ASSERT_EQUAL_UINT16(0, lower);
  TEST_ASSERT_EQUAL_UINT16(65535, upper);
  TEST_ASSERT_FALSE(dev.persistentConfigDirty());
}

void test_calibration_support_transfer_failures_preserve_outputs_and_count_each_call() {
  for (uint8_t operation = 0; operation < 5; ++operation) {
    for (uint8_t fault = 0; fault < 4; ++fault) {
      FakeE2Transport fake;
      EE871::EE871 dev;
      TEST_ASSERT_TRUE(beginFakeDevice(dev, fake, 1).ok());
      const uint8_t address = operation == 4 ? cmd::CUSTOM_ADJUSTMENT_POINT_SUPPORT
                                             : cmd::CUSTOM_ADJUSTMENT_SUPPORT;
      if (fault == 0) fake.setDevicePresent(false);
      if (fault == 1) fake.nackNextReadMainCommand(cmd::MAIN_CUSTOM_PTR);
      if (fault == 2) fake.corruptNextCustomReadPec(address);
      if (fault == 3) fake.setHoldSclLow(true);
      int16_t offset = -123;
      uint16_t gain = 456;
      uint16_t lower = 789;
      uint16_t upper = 987;
      const Err expected[] = {Err::NACK, Err::NACK, Err::PEC_MISMATCH, Err::TIMEOUT};
      const Status st = callCalibrationHelper(dev, operation, offset, gain, lower, upper);
      TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(expected[fault]),
                              static_cast<uint8_t>(st.code));
      TEST_ASSERT_EQUAL_INT16(-123, offset);
      TEST_ASSERT_EQUAL_UINT16(456, gain);
      TEST_ASSERT_EQUAL_UINT16(789, lower);
      TEST_ASSERT_EQUAL_UINT16(987, upper);
      TEST_ASSERT_EQUAL_UINT32(0, fake.controlCount(0x10));
      TEST_ASSERT_FALSE(dev.persistentConfigDirty());
      TEST_ASSERT_EQUAL_UINT32(1, dev.totalFailures());
      TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::OFFLINE),
                              static_cast<uint8_t>(dev.state()));
      // OFFLINE refuses nothing: the same fault costs the same time and counts again.
      const uint32_t elapsedBefore = fake.elapsedUs();
      if (fault == 1) fake.nackNextReadMainCommand(cmd::MAIN_CUSTOM_PTR);
      if (fault == 2) fake.corruptNextCustomReadPec(address);
      assertSameStatus(st, callCalibrationHelper(dev, operation, offset, gain, lower, upper));
      TEST_ASSERT_TRUE(fake.elapsedUs() > elapsedBefore);
      TEST_ASSERT_EQUAL_UINT32(2, dev.totalFailures());
    }
  }
}

void test_calibration_payload_failures_do_not_publish_partial_values() {
  const uint8_t operations[] = {0, 2, 4};
  const uint8_t corruptAddresses[] = {
      cmd::CUSTOM_CO2_OFFSET_H, cmd::CUSTOM_CO2_GAIN_H, cmd::CUSTOM_CO2_POINT_U_H};
  for (uint8_t i = 0; i < 3; ++i) {
    FakeE2Transport fake;
    EE871::EE871 dev;
    TEST_ASSERT_TRUE(beginFakeDevice(dev, fake).ok());
    fake.corruptNextCustomReadPec(corruptAddresses[i]);
    int16_t offset = -123;
    uint16_t gain = 456;
    uint16_t lower = 789;
    uint16_t upper = 987;
    const Status st = callCalibrationHelper(dev, operations[i], offset, gain, lower, upper);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::PEC_MISMATCH),
                            static_cast<uint8_t>(st.code));
    TEST_ASSERT_EQUAL_INT16(-123, offset);
    TEST_ASSERT_EQUAL_UINT16(456, gain);
    TEST_ASSERT_EQUAL_UINT16(789, lower);
    TEST_ASSERT_EQUAL_UINT16(987, upper);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::DEGRADED),
                            static_cast<uint8_t>(dev.state()));
  }
}

void test_malformed_feature_flags_fail_begin_and_recovery_closed() {
  const uint8_t addresses[] = {cmd::CUSTOM_OPERATING_FUNCTIONS,
                             cmd::CUSTOM_OPERATING_MODE_SUPPORT,
                             cmd::CUSTOM_SPECIAL_FEATURES};
  const uint8_t reservedBits[] = {0x08, 0x04, 0x02};
  for (uint8_t i = 0; i < 3; ++i) {
    const uint8_t malformed[] = {reservedBits[i], 0xFF};
    for (uint8_t flags : malformed) {
      FakeE2Transport beginFake;
      beginFake.setMemory(addresses[i], flags);
      EE871::EE871 beginDev;
      const Status beginStatus = beginFakeDevice(beginDev, beginFake);
      TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::NOT_SUPPORTED),
                              static_cast<uint8_t>(beginStatus.code));
      TEST_ASSERT_EQUAL_INT32((static_cast<int32_t>(addresses[i]) << 8) | flags,
                              beginStatus.detail);
      TEST_ASSERT_FALSE(beginDev.isInitialized());
      TEST_ASSERT_FALSE(beginDev.hasGlobalInterval());
      TEST_ASSERT_FALSE(beginDev.hasLowPowerMode());
      TEST_ASSERT_FALSE(beginDev.hasAutoAdjust());
      TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::UNINIT),
                              static_cast<uint8_t>(beginDev.state()));

      FakeE2Transport recoverFake;
      EE871::EE871 recoverDev;
      TEST_ASSERT_TRUE(beginFakeDevice(recoverDev, recoverFake).ok());
      const uint8_t originalFlags = recoverFake.memory(addresses[i]);
      recoverFake.setMemory(addresses[i], flags);
      const Status recovered = recoverDev.recover();
      assertSameStatus(beginStatus, recovered);
      TEST_ASSERT_FALSE(recoverDev.hasGlobalInterval());
      TEST_ASSERT_FALSE(recoverDev.hasLowPowerMode());
      TEST_ASSERT_FALSE(recoverDev.hasAutoAdjust());
      TEST_ASSERT_EQUAL_UINT32(1, recoverDev.totalFailures());
      TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::OFFLINE),
                              static_cast<uint8_t>(recoverDev.state()));
      recoverFake.setMemory(addresses[i], originalFlags);
      TEST_ASSERT_TRUE(recoverDev.recover().ok());
      TEST_ASSERT_TRUE(recoverDev.hasGlobalInterval());
      TEST_ASSERT_TRUE(recoverDev.hasLowPowerMode());
      TEST_ASSERT_TRUE(recoverDev.hasAutoAdjust());
      TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::READY),
                              static_cast<uint8_t>(recoverDev.state()));
    }
  }
}

void test_operating_mode_rejects_active_unadvertised_mode_bits() {
  const uint8_t supported[] = {cmd::MODE_SUPPORT_LOW_POWER, cmd::MODE_SUPPORT_E2_PRIORITY};
  const uint8_t unsupported[] = {cmd::OPERATING_MODE_E2_PRIORITY_MASK,
                               cmd::OPERATING_MODE_MEASUREMODE_MASK};
  for (uint8_t i = 0; i < 2; ++i) {
    FakeE2Transport fake;
    fake.setMemory(cmd::CUSTOM_OPERATING_MODE_SUPPORT, supported[i]);
    EE871::EE871 dev;
    TEST_ASSERT_TRUE(beginFakeDevice(dev, fake).ok());
    fake.setMemory(cmd::CUSTOM_OPERATING_MODE, unsupported[i]);
    uint8_t mode = 0xA5;
    Status st = dev.readOperatingMode(mode);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::NOT_SUPPORTED),
                            static_cast<uint8_t>(st.code));
    TEST_ASSERT_EQUAL_INT32(unsupported[i], st.detail);
    TEST_ASSERT_EQUAL_HEX8(0xA5, mode);
    TEST_ASSERT_EQUAL_UINT32(0, dev.totalFailures());
    fake.setMemory(cmd::CUSTOM_OPERATING_MODE, supported[i]);
    TEST_ASSERT_TRUE(dev.readOperatingMode(mode).ok());
    TEST_ASSERT_EQUAL_HEX8(supported[i], mode);
    fake.setMemory(cmd::CUSTOM_OPERATING_MODE, 0);
    TEST_ASSERT_TRUE(dev.readOperatingMode(mode).ok());
    TEST_ASSERT_EQUAL_HEX8(0, mode);
  }
}

void test_auto_adjust_status_requires_supported_valid_register() {
  FakeE2Transport unsupportedFake;
  unsupportedFake.setMemory(cmd::CUSTOM_SPECIAL_FEATURES, 0);
  unsupportedFake.setMemory(cmd::CUSTOM_AUTO_ADJUST, 0x55);
  EE871::EE871 unsupportedDev;
  TEST_ASSERT_TRUE(beginFakeDevice(unsupportedDev, unsupportedFake).ok());
  bool running = false;
  const uint32_t elapsedBefore = unsupportedFake.elapsedUs();
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::NOT_SUPPORTED),
                          static_cast<uint8_t>(unsupportedDev.readAutoAdjustStatus(running).code));
  TEST_ASSERT_FALSE(running);
  TEST_ASSERT_EQUAL_UINT32(elapsedBefore, unsupportedFake.elapsedUs());
  TEST_ASSERT_EQUAL_UINT32(0, unsupportedDev.totalFailures());

  FakeE2Transport fake;
  EE871::EE871 dev;
  TEST_ASSERT_TRUE(beginFakeDevice(dev, fake).ok());
  for (uint8_t valid = 0; valid < 2; ++valid) {
    fake.setMemory(cmd::CUSTOM_AUTO_ADJUST, valid);
    running = valid == 0;
    TEST_ASSERT_TRUE(dev.readAutoAdjustStatus(running).ok());
    TEST_ASSERT_EQUAL(valid != 0, running);
  }
  const uint8_t invalid[] = {0x02, 0x55, 0xFF};
  for (uint8_t raw : invalid) {
    fake.setMemory(cmd::CUSTOM_AUTO_ADJUST, raw);
    running = false;
    const Status st = dev.readAutoAdjustStatus(running);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::OUT_OF_RANGE),
                            static_cast<uint8_t>(st.code));
    TEST_ASSERT_EQUAL_INT32(raw, st.detail);
    TEST_ASSERT_FALSE(running);
  }
  TEST_ASSERT_EQUAL_UINT32(0, dev.totalFailures());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::READY),
                          static_cast<uint8_t>(dev.state()));
}

void test_auto_adjust_status_transport_failures_preserve_output() {
  for (uint8_t fault = 0; fault < 3; ++fault) {
    FakeE2Transport fake;
    EE871::EE871 dev;
    TEST_ASSERT_TRUE(beginFakeDevice(dev, fake, 1).ok());
    if (fault == 0) fake.setDevicePresent(false);
    if (fault == 1) fake.corruptNextCustomReadPec(cmd::CUSTOM_AUTO_ADJUST);
    if (fault == 2) fake.setHoldSclLow(true);
    bool running = true;
    const Err expected[] = {Err::NACK, Err::PEC_MISMATCH, Err::TIMEOUT};
    const Status st = dev.readAutoAdjustStatus(running);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(expected[fault]),
                            static_cast<uint8_t>(st.code));
    TEST_ASSERT_TRUE(running);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::OFFLINE),
                            static_cast<uint8_t>(dev.state()));
    fake.setDevicePresent(true);
    fake.setHoldSclLow(false);
    TEST_ASSERT_TRUE(dev.readAutoAdjustStatus(running).ok());
    TEST_ASSERT_FALSE(running);
    TEST_ASSERT_TRUE(dev.state() == DriverState::READY);
  }
}

void test_calibration_and_auto_adjust_guards_require_initialized_session() {
  EE871::EE871 dev;
  int16_t offset = -123;
  uint16_t gain = 456;
  uint16_t lower = 789;
  uint16_t upper = 987;
  for (uint8_t operation = 0; operation < 5; ++operation) {
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::NOT_INITIALIZED),
        static_cast<uint8_t>(callCalibrationHelper(dev, operation, offset, gain, lower, upper).code));
  }
  bool running = false;
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::NOT_INITIALIZED),
                          static_cast<uint8_t>(dev.readAutoAdjustStatus(running).code));
}

void test_status_ok() {
  Status st = Status::Ok();
  TEST_ASSERT_TRUE(st.ok());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::OK), static_cast<uint8_t>(st.code));
}

void test_status_error() {
  Status st = Status::Error(Err::E2_ERROR, "Test error", 42);
  TEST_ASSERT_FALSE(st.ok());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::E2_ERROR), static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_INT32(42, st.detail);
}

void test_status_in_progress() {
  Status st{Err::IN_PROGRESS, 0, "In progress"};
  TEST_ASSERT_FALSE(st.ok());
  TEST_ASSERT_TRUE(st.inProgress());
}

void test_config_defaults() {
  Config cfg;
  TEST_ASSERT_NULL(cfg.setScl);
  TEST_ASSERT_NULL(cfg.setSda);
  TEST_ASSERT_NULL(cfg.readScl);
  TEST_ASSERT_NULL(cfg.readSda);
  TEST_ASSERT_NULL(cfg.delayUs);
  TEST_ASSERT_EQUAL_UINT8(0, cfg.deviceAddress);
  TEST_ASSERT_EQUAL_UINT16(100, cfg.clockLowUs);
  TEST_ASSERT_EQUAL_UINT16(100, cfg.clockHighUs);
  TEST_ASSERT_EQUAL_UINT32(25000u, cfg.bitTimeoutUs);
  TEST_ASSERT_EQUAL_UINT32(35000u, cfg.byteTimeoutUs);
  TEST_ASSERT_EQUAL_UINT32(350000u, cfg.flashStretchTimeoutUs);
  TEST_ASSERT_EQUAL_UINT32(150u, cfg.writeDelayMs);
  TEST_ASSERT_EQUAL_UINT32(300u, cfg.intervalWriteDelayMs);
  TEST_ASSERT_EQUAL_UINT8(5, cfg.offlineThreshold);
}

void test_command_table_control_bytes_and_support() {
  TEST_ASSERT_EQUAL_UINT8(0xC5, cmd::makeControlRead(cmd::MAIN_MV3_LO, 2));
  TEST_ASSERT_EQUAL_UINT8(0x50, cmd::makeControlWrite(cmd::MAIN_CUSTOM_PTR, 0));
  TEST_ASSERT_TRUE(cmd::isReadMainCommandSupported(cmd::MAIN_MV3_LO));
  TEST_ASSERT_TRUE(cmd::isReadMainCommandSupported(cmd::MAIN_MV4_HI));
  TEST_ASSERT_FALSE(cmd::isReadMainCommandSupported(cmd::MAIN_MV1_LO));
  TEST_ASSERT_FALSE(cmd::isReadMainCommandSupported(0x06));
}

void test_co2_error_code_names() {
  TEST_ASSERT_EQUAL_STRING("supply voltage low",
                           cmd::co2ErrorCodeName(cmd::CO2_ERROR_SUPPLY_VOLTAGE_LOW));
  TEST_ASSERT_EQUAL_STRING("sensor counts low",
                           cmd::co2ErrorCodeName(cmd::CO2_ERROR_SENSOR_COUNTS_LOW));
  TEST_ASSERT_EQUAL_STRING("sensor counts high",
                           cmd::co2ErrorCodeName(cmd::CO2_ERROR_SENSOR_COUNTS_HIGH));
  TEST_ASSERT_EQUAL_STRING("supply voltage breakdown at peak",
                           cmd::co2ErrorCodeName(cmd::CO2_ERROR_SUPPLY_VOLTAGE_BREAKDOWN));
  TEST_ASSERT_EQUAL_STRING("unknown CO2 error", cmd::co2ErrorCodeName(7));
}

void test_begin_rejects_missing_callbacks() {
  EE871::EE871 dev;
  Config cfg;
  Status st = dev.begin(cfg);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::INVALID_CONFIG),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::UNINIT),
                          static_cast<uint8_t>(dev.state()));
}

void test_begin_rejects_invalid_device_address() {
  EE871::EE871 dev;
  Config cfg;
  cfg.setScl = [](bool, void*) {};
  cfg.setSda = [](bool, void*) {};
  cfg.readScl = [](void*) { return true; };
  cfg.readSda = [](void*) { return true; };
  cfg.delayUs = [](uint32_t, void*) {};
  cfg.deviceAddress = 8;
  Status st = dev.begin(cfg);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::INVALID_CONFIG),
                          static_cast<uint8_t>(st.code));
}

void test_begin_rejects_clock_timing_below_spec() {
  EE871::EE871 dev;
  Config cfg;
  cfg.setScl = [](bool, void*) {};
  cfg.setSda = [](bool, void*) {};
  cfg.readScl = [](void*) { return true; };
  cfg.readSda = [](void*) { return true; };
  cfg.delayUs = [](uint32_t, void*) {};
  cfg.clockLowUs = 99;
  cfg.clockHighUs = 100;
  Status st = dev.begin(cfg);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::INVALID_CONFIG),
                          static_cast<uint8_t>(st.code));

  cfg.clockLowUs = 100;
  cfg.clockHighUs = 99;
  st = dev.begin(cfg);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::INVALID_CONFIG),
                          static_cast<uint8_t>(st.code));
}

void test_begin_validates_generated_clock_period() {
  FakeE2Transport fake;
  Config cfg = fake.makeConfig();

  cfg.clockLowUs = 100;
  cfg.clockHighUs = 1890;
  EE871::EE871 boundaryDev;
  TEST_ASSERT_TRUE(boundaryDev.begin(cfg).ok());
  boundaryDev.end();

  cfg.clockHighUs = 1891;
  EE871::EE871 belowFrequencyDev;
  Status st = belowFrequencyDev.begin(cfg);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::INVALID_CONFIG),
                          static_cast<uint8_t>(st.code));

  cfg.clockLowUs = 1000;
  cfg.clockHighUs = 1000;
  EE871::EE871 setupMakesPeriodTooLongDev;
  st = setupMakesPeriodTooLongDev.begin(cfg);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::INVALID_CONFIG),
                          static_cast<uint8_t>(st.code));

  cfg.clockLowUs = UINT16_MAX;
  cfg.clockHighUs = UINT16_MAX;
  EE871::EE871 maximumTimingDev;
  st = maximumTimingDev.begin(cfg);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::INVALID_CONFIG),
                          static_cast<uint8_t>(st.code));
}

void test_begin_validates_nominal_byte_deadline() {
  FakeE2Transport fake;
  Config cfg = fake.makeConfig();
  cfg.byteTimeoutUs = 1890;

  EE871::EE871 equalDeadlineDev;
  Status st = equalDeadlineDev.begin(cfg);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::INVALID_CONFIG),
                          static_cast<uint8_t>(st.code));

  cfg.byteTimeoutUs = 1889;
  EE871::EE871 belowDeadlineDev;
  st = belowDeadlineDev.begin(cfg);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::INVALID_CONFIG),
                          static_cast<uint8_t>(st.code));

  cfg.byteTimeoutUs = 1891;
  EE871::EE871 aboveDeadlineDev;
  TEST_ASSERT_TRUE(aboveDeadlineDev.begin(cfg).ok());
}

void test_begin_rejects_timeouts_above_e2_limits() {
  FakeE2Transport fake;
  Config cfg = fake.makeConfig();

  cfg.bitTimeoutUs = 25001;
  EE871::EE871 bitTimeoutDev;
  Status st = bitTimeoutDev.begin(cfg);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::INVALID_CONFIG),
                          static_cast<uint8_t>(st.code));

  cfg = fake.makeConfig();
  cfg.byteTimeoutUs = 35001;
  EE871::EE871 byteTimeoutDev;
  st = byteTimeoutDev.begin(cfg);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::INVALID_CONFIG),
                          static_cast<uint8_t>(st.code));

  cfg = fake.makeConfig();
  cfg.bitTimeoutUs = 25000;
  cfg.byteTimeoutUs = 35000;
  EE871::EE871 boundaryDev;
  TEST_ASSERT_TRUE(boundaryDev.begin(cfg).ok());
}

void test_begin_bus_reset_reports_stuck_lines_precisely() {
  FakeE2Transport sclFake;
  sclFake.setHoldSclLow(true);
  EE871::EE871 sclDev;
  Config sclCfg = sclFake.makeConfig();
  sclCfg.bitTimeoutUs = 27;
  sclCfg.flashStretchTimeoutUs = 300003;
  Status st = sclDev.begin(sclCfg);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::BUS_STUCK),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_STRING("SCL stuck during reset", st.msg);
  TEST_ASSERT_FALSE(sclDev.isInitialized());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::UNINIT),
                          static_cast<uint8_t>(sclDev.state()));
  TEST_ASSERT_EQUAL_UINT32(sclCfg.clockLowUs + sclCfg.flashStretchTimeoutUs, sclFake.elapsedUs());

  FakeE2Transport sdaLowFake;
  sdaLowFake.setSdaStuckLow(true);
  EE871::EE871 sdaLowDev;
  st = sdaLowDev.begin(sdaLowFake.makeConfig());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::BUS_STUCK),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_STRING("SDA did not release after STOP", st.msg);
  TEST_ASSERT_FALSE(sdaLowDev.isInitialized());

  FakeE2Transport sdaHighFake;
  sdaHighFake.setSdaStuckHigh(true);
  EE871::EE871 sdaHighDev;
  st = sdaHighDev.begin(sdaHighFake.makeConfig());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::BUS_STUCK),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_STRING("SDA did not go low for START", st.msg);
  TEST_ASSERT_FALSE(sdaHighDev.isInitialized());

  FakeE2Transport sclHighFake;
  sclHighFake.setSclStuckHigh(true);
  EE871::EE871 sclHighDev;
  st = sclHighDev.begin(sclHighFake.makeConfig());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::BUS_STUCK),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_STRING("SCL did not go low for START", st.msg);
  TEST_ASSERT_TRUE(sclHighFake.masterSclReleased());
  TEST_ASSERT_TRUE(sclHighFake.masterSdaReleased());
}

void test_begin_validates_full_ee871_identity_and_co2_capability() {
  FakeE2Transport wrongGroupFake;
  wrongGroupFake.setGroup(0x1234);
  EE871::EE871 wrongGroupDev;
  Status st = wrongGroupDev.begin(wrongGroupFake.makeConfig());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::NOT_SUPPORTED),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_INT32(0x1234, st.detail);
  TEST_ASSERT_FALSE(wrongGroupDev.isInitialized());

  FakeE2Transport wrongSubgroupFake;
  wrongSubgroupFake.setSubgroup(0x08);
  EE871::EE871 wrongSubgroupDev;
  st = wrongSubgroupDev.begin(wrongSubgroupFake.makeConfig());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::NOT_SUPPORTED),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_INT32(0x08, st.detail);
  TEST_ASSERT_FALSE(wrongSubgroupDev.isInitialized());

  FakeE2Transport noCo2Fake;
  noCo2Fake.setAvailableMeasurements(0);
  EE871::EE871 noCo2Dev;
  st = noCo2Dev.begin(noCo2Fake.makeConfig());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::NOT_SUPPORTED),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_STRING("CO2 measurement not available", st.msg);
  TEST_ASSERT_FALSE(noCo2Dev.isInitialized());

  FakeE2Transport absentFake;
  absentFake.setDevicePresent(false);
  EE871::EE871 absentDev;
  st = absentDev.begin(absentFake.makeConfig());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::NACK),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_FALSE(absentDev.isInitialized());
}

void test_begin_recovers_sda_released_by_reset_clocks() {
  FakeE2Transport fake;
  fake.releaseSdaAfterClockRises(3);
  EE871::EE871 dev;

  Status st = dev.begin(fake.makeConfig());

  TEST_ASSERT_TRUE(st.ok());
  TEST_ASSERT_TRUE(dev.isInitialized());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::READY),
                          static_cast<uint8_t>(dev.state()));
}

void test_begin_normalizes_zero_offline_threshold() {
  FakeE2Transport fake;
  EE871::EE871 dev;
  Config cfg = fake.makeConfig();
  cfg.offlineThreshold = 0;
  Status st = dev.begin(cfg);
  TEST_ASSERT_TRUE(st.ok());
  TEST_ASSERT_TRUE(dev.isInitialized());
  TEST_ASSERT_EQUAL_UINT8(1, dev.offlineThreshold());
}

void test_default_health_aliases() {
  EE871::EE871 dev;
  TEST_ASSERT_FALSE(dev.isInitialized());
  TEST_ASSERT_FALSE(dev.isOnline());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::UNINIT),
                          static_cast<uint8_t>(dev.state()));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(dev.state()),
                          static_cast<uint8_t>(dev.driverState()));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(dev.driverState()),
                          static_cast<uint8_t>(dev.healthState()));
  TEST_ASSERT_EQUAL_UINT8(5, dev.offlineThreshold());

  SettingsSnapshot snap;
  TEST_ASSERT_TRUE(dev.getSettings(snap).ok());
  TEST_ASSERT_FALSE(snap.initialized);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::UNINIT),
                          static_cast<uint8_t>(snap.state));
  TEST_ASSERT_EQUAL_UINT8(5, snap.config.offlineThreshold);
  TEST_ASSERT_EQUAL_UINT32(0u, snap.totalFailures);
  TEST_ASSERT_EQUAL_UINT32(0u, snap.totalSuccess);
  TEST_ASSERT_FALSE(snap.persistentConfigDirty);
  TEST_ASSERT_TRUE(snap.persistentConfigDirtyError.ok());
  TEST_ASSERT_FALSE(dev.persistentConfigDirty());
  TEST_ASSERT_TRUE(dev.persistentConfigDirtyError().ok());

  const SettingsSnapshot byValue = dev.getSettings();
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(snap.state),
                          static_cast<uint8_t>(byValue.state));
  TEST_ASSERT_EQUAL_UINT8(snap.config.offlineThreshold, byValue.config.offlineThreshold);
  TEST_ASSERT_FALSE(byValue.persistentConfigDirty);
}

void test_probe_requires_begin() {
  EE871::EE871 dev;
  Status st = dev.probe();
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::NOT_INITIALIZED),
                          static_cast<uint8_t>(st.code));
}

void test_recover_requires_begin() {
  EE871::EE871 dev;
  Status st = dev.recover();
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::NOT_INITIALIZED),
                          static_cast<uint8_t>(st.code));

  st = dev.resyncPersistentConfig();
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::NOT_INITIALIZED),
                          static_cast<uint8_t>(st.code));
}

void test_high_level_helpers_check_initialization_first() {
  EE871::EE871 dev;
  uint8_t byte = 0;
  uint8_t buf[16] = {};

  Status st = dev.customRead(0, nullptr, 1);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::NOT_INITIALIZED),
                          static_cast<uint8_t>(st.code));

  st = dev.readErrorCode(byte);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::NOT_INITIALIZED),
                          static_cast<uint8_t>(st.code));

  st = dev.readSerialNumber(nullptr);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::NOT_INITIALIZED),
                          static_cast<uint8_t>(st.code));

  st = dev.readPartName(buf);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::NOT_INITIALIZED),
                          static_cast<uint8_t>(st.code));

  st = dev.writePartName(nullptr);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::NOT_INITIALIZED),
                          static_cast<uint8_t>(st.code));

  st = dev.writeBusAddress(0);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::NOT_INITIALIZED),
                          static_cast<uint8_t>(st.code));

  st = dev.writeCo2IntervalFactor(1);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::NOT_INITIALIZED),
                          static_cast<uint8_t>(st.code));

  st = dev.writeCo2Filter(0);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::NOT_INITIALIZED),
                          static_cast<uint8_t>(st.code));

  st = dev.writeOperatingMode(0xFF);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::NOT_INITIALIZED),
                          static_cast<uint8_t>(st.code));

  st = dev.startAutoAdjust();
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::NOT_INITIALIZED),
                          static_cast<uint8_t>(st.code));
}

void test_fake_transport_begin_succeeds() {
  FakeE2Transport fake;
  EE871::EE871 dev;

  Status st = beginFakeDevice(dev, fake);

  TEST_ASSERT_TRUE(st.ok());
  TEST_ASSERT_TRUE(dev.isInitialized());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::READY),
                          static_cast<uint8_t>(dev.state()));
  TEST_ASSERT_TRUE(dev.hasGlobalInterval());
}

// Adjacent register pairs are read with one pointer set plus auto-increment
// reads, so a swapped byte order would be silent on zero-valued defaults.
void test_adjacent_register_pairs_assemble_in_low_high_order() {
  FakeE2Transport fake;
  fake.setMemory(cmd::CUSTOM_FW_VERSION_MAIN, 0x0A);
  fake.setMemory(cmd::CUSTOM_FW_VERSION_SUB, 0x0B);
  fake.setMemory(cmd::CUSTOM_CO2_OFFSET_L, 0x34);
  fake.setMemory(cmd::CUSTOM_CO2_OFFSET_H, 0x12);
  fake.setMemory(cmd::CUSTOM_CO2_GAIN_L, 0x78);
  fake.setMemory(cmd::CUSTOM_CO2_GAIN_H, 0x56);
  fake.setMemory(cmd::CUSTOM_CO2_POINT_L_L, 0xBC);
  fake.setMemory(cmd::CUSTOM_CO2_POINT_L_H, 0x9A);
  fake.setMemory(cmd::CUSTOM_CO2_POINT_U_L, 0xF0);
  fake.setMemory(cmd::CUSTOM_CO2_POINT_U_H, 0xDE);
  EE871::EE871 dev;
  TEST_ASSERT_TRUE(beginFakeDevice(dev, fake).ok());

  uint8_t main = 0;
  uint8_t sub = 0;
  TEST_ASSERT_TRUE(dev.readFirmwareVersion(main, sub).ok());
  TEST_ASSERT_EQUAL_UINT8(0x0A, main);
  TEST_ASSERT_EQUAL_UINT8(0x0B, sub);

  int16_t offset = 0;
  TEST_ASSERT_TRUE(dev.readCo2Offset(offset).ok());
  TEST_ASSERT_EQUAL_INT16(0x1234, offset);

  uint16_t gain = 0;
  TEST_ASSERT_TRUE(dev.readCo2Gain(gain).ok());
  TEST_ASSERT_EQUAL_UINT16(0x5678, gain);

  uint16_t lower = 0;
  uint16_t upper = 0;
  TEST_ASSERT_TRUE(dev.readCo2CalPoints(lower, upper).ok());
  TEST_ASSERT_EQUAL_UINT16(0x9ABC, lower);
  TEST_ASSERT_EQUAL_UINT16(0xDEF0, upper);

  uint16_t interval = 0;
  TEST_ASSERT_TRUE(dev.readMeasurementInterval(interval).ok());
  TEST_ASSERT_EQUAL_UINT16(cmd::INTERVAL_MIN_DECISEC, interval);
}

void test_feature_cache_failure_fails_begin_closed() {
  FakeE2Transport fake;
  EE871::EE871 dev;
  fake.corruptNextCustomReadPec(cmd::CUSTOM_OPERATING_MODE_SUPPORT);

  const Status st = dev.begin(fake.makeConfig());

  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::PEC_MISMATCH),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_FALSE(dev.isInitialized());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::UNINIT),
                          static_cast<uint8_t>(dev.state()));
  TEST_ASSERT_FALSE(dev.hasSerialNumber());
  TEST_ASSERT_FALSE(dev.hasPartName());
  TEST_ASSERT_FALSE(dev.hasAddressConfig());
  TEST_ASSERT_FALSE(dev.hasGlobalInterval());
  TEST_ASSERT_FALSE(dev.hasSpecificInterval());
  TEST_ASSERT_FALSE(dev.hasFilterConfig());
  TEST_ASSERT_FALSE(dev.hasErrorCode());
  TEST_ASSERT_FALSE(dev.hasLowPowerMode());
  TEST_ASSERT_FALSE(dev.hasE2Priority());
  TEST_ASSERT_FALSE(dev.hasAutoAdjust());
}

void test_persistent_write_ranges_precede_capability_checks() {
  FakeE2Transport fake;
  fake.setMemory(cmd::CUSTOM_OPERATING_FUNCTIONS, 0);
  EE871::EE871 dev;
  TEST_ASSERT_TRUE(beginFakeDevice(dev, fake).ok());

  const uint32_t successBefore = dev.totalSuccess();
  const uint32_t failuresBefore = dev.totalFailures();

  Status st = dev.writeBusAddress(cmd::BUS_ADDRESS_MAX + 1);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::OUT_OF_RANGE),
                          static_cast<uint8_t>(st.code));

  st = dev.writeMeasurementInterval(cmd::INTERVAL_MIN_DECISEC - 1);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::OUT_OF_RANGE),
                          static_cast<uint8_t>(st.code));

  st = dev.writeMeasurementInterval(cmd::INTERVAL_MAX_DECISEC + 1);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::OUT_OF_RANGE),
                          static_cast<uint8_t>(st.code));

  TEST_ASSERT_EQUAL_UINT32(successBefore, dev.totalSuccess());
  TEST_ASSERT_EQUAL_UINT32(failuresBefore, dev.totalFailures());
}

void test_operating_mode_access_fails_closed() {
  FakeE2Transport unsupportedFake;
  unsupportedFake.setMemory(cmd::CUSTOM_OPERATING_MODE_SUPPORT, 0);
  unsupportedFake.setMemory(cmd::CUSTOM_OPERATING_MODE, 0x55);
  EE871::EE871 unsupportedDev;
  TEST_ASSERT_TRUE(beginFakeDevice(unsupportedDev, unsupportedFake).ok());

  const uint32_t successBefore = unsupportedDev.totalSuccess();
  const uint32_t failuresBefore = unsupportedDev.totalFailures();
  uint8_t mode = 0xA5;
  Status st = unsupportedDev.readOperatingMode(mode);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::NOT_SUPPORTED),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_HEX8(0xA5, mode);
  TEST_ASSERT_EQUAL_UINT32(successBefore, unsupportedDev.totalSuccess());
  TEST_ASSERT_EQUAL_UINT32(failuresBefore, unsupportedDev.totalFailures());

  st = unsupportedDev.writeOperatingMode(0);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::NOT_SUPPORTED),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_UINT32(successBefore, unsupportedDev.totalSuccess());
  TEST_ASSERT_EQUAL_UINT32(failuresBefore, unsupportedDev.totalFailures());

  FakeE2Transport invalidFake;
  invalidFake.setMemory(cmd::CUSTOM_OPERATING_MODE, 0x04);
  EE871::EE871 invalidDev;
  TEST_ASSERT_TRUE(beginFakeDevice(invalidDev, invalidFake).ok());
  mode = 0xA5;
  st = invalidDev.readOperatingMode(mode);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::OUT_OF_RANGE),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_HEX8(0xA5, mode);

  invalidFake.setMemory(cmd::CUSTOM_OPERATING_MODE, 0x03);
  st = invalidDev.readOperatingMode(mode);
  TEST_ASSERT_TRUE(st.ok());
  TEST_ASSERT_EQUAL_HEX8(0x03, mode);
}

void test_clock_stretch_timeout_is_bounded_and_tracked() {
  FakeE2Transport fake;
  EE871::EE871 dev;
  TEST_ASSERT_TRUE(beginFakeDevice(dev, fake).ok());

  fake.resetElapsed();
  fake.setHoldSclLow(true);
  uint8_t status = 0;
  Status st = dev.readStatus(status);

  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::TIMEOUT),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_TRUE(fake.elapsedUs() <= 30U);
  TEST_ASSERT_EQUAL_UINT8(1, dev.consecutiveFailures());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::DEGRADED),
                          static_cast<uint8_t>(dev.state()));
}

void test_byte_deadline_includes_nominal_phases_after_stretch() {
  FakeE2Transport fake;
  EE871::EE871 dev;
  Config cfg = fake.makeConfig();
  cfg.byteTimeoutUs = 1900;
  TEST_ASSERT_TRUE(dev.begin(cfg).ok());

  fake.resetElapsed();
  fake.stretchClockReleaseAfter(2, 10);
  uint8_t status = 0;
  TEST_ASSERT_TRUE(dev.readStatus(status).ok());

  fake.resetElapsed();
  fake.stretchClockReleaseAfter(2, 11);
  Status st = dev.readStatus(status);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::TIMEOUT),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_STRING("Byte timeout", st.msg);
  TEST_ASSERT_EQUAL_UINT8(1, dev.consecutiveFailures());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::DEGRADED),
                          static_cast<uint8_t>(dev.state()));
  TEST_ASSERT_TRUE(fake.masterSclReleased());
  TEST_ASSERT_TRUE(fake.masterSdaReleased());
}

void test_start_allows_configured_high_settle_before_sampling_sda() {
  FakeE2Transport fake;
  EE871::EE871 dev;
  TEST_ASSERT_TRUE(beginFakeDevice(dev, fake).ok());

  fake.releaseSdaAfterUs(4);
  uint8_t status = 0;
  TEST_ASSERT_TRUE(dev.readStatus(status).ok());
}

void test_stop_timeout_releases_both_master_lines() {
  FakeE2Transport fake;
  EE871::EE871 dev;
  TEST_ASSERT_TRUE(beginFakeDevice(dev, fake).ok());

  fake.stretchClockReleaseAfter(29, dev.getConfig().bitTimeoutUs + 1U);
  uint8_t status = 0;
  Status st = dev.readStatus(status);

  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::TIMEOUT),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_TRUE(fake.masterSclReleased());
  TEST_ASSERT_TRUE(fake.masterSdaReleased());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::DEGRADED),
                          static_cast<uint8_t>(dev.state()));
}

void test_bus_safety_checks_cover_sda_and_do_not_track_reset() {
  EE871::EE871 uninitializedDev;
  Status st = uninitializedDev.busReset();
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::NOT_INITIALIZED),
                          static_cast<uint8_t>(st.code));

  FakeE2Transport fake;
  EE871::EE871 dev;
  TEST_ASSERT_TRUE(beginFakeDevice(dev, fake).ok());

  const uint32_t successBefore = dev.totalSuccess();
  const uint32_t failuresBefore = dev.totalFailures();
  TEST_ASSERT_TRUE(dev.busReset().ok());
  TEST_ASSERT_EQUAL_UINT32(successBefore, dev.totalSuccess());
  TEST_ASSERT_EQUAL_UINT32(failuresBefore, dev.totalFailures());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::READY),
                          static_cast<uint8_t>(dev.state()));

  fake.setSdaStuckLow(true);
  st = dev.checkBusIdle();
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::BUS_STUCK),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_STRING("SDA stuck low", st.msg);
  TEST_ASSERT_EQUAL_UINT32(successBefore, dev.totalSuccess());
  TEST_ASSERT_EQUAL_UINT32(failuresBefore, dev.totalFailures());

  fake.setSdaStuckLow(false);
  fake.setHoldSclLow(true);
  st = dev.busReset();
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::BUS_STUCK),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_STRING("SCL stuck during reset", st.msg);
  TEST_ASSERT_EQUAL_UINT32(successBefore, dev.totalSuccess());
  TEST_ASSERT_EQUAL_UINT32(failuresBefore, dev.totalFailures());

  fake.setHoldSclLow(false);
  fake.setSclStuckHigh(true);
  st = dev.busReset();
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::BUS_STUCK),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_STRING("SCL did not go low during reset", st.msg);
  TEST_ASSERT_TRUE(fake.masterSclReleased());
  TEST_ASSERT_TRUE(fake.masterSdaReleased());
  TEST_ASSERT_EQUAL_UINT32(successBefore, dev.totalSuccess());
  TEST_ASSERT_EQUAL_UINT32(failuresBefore, dev.totalFailures());

  fake.setSclStuckHigh(false);
  fake.stretchClockReleaseAfter(10, dev.getConfig().flashStretchTimeoutUs + 1U);
  st = dev.busReset();
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::BUS_STUCK),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_STRING("SCL stuck during reset STOP", st.msg);
  TEST_ASSERT_EQUAL_UINT32(successBefore, dev.totalSuccess());
  TEST_ASSERT_EQUAL_UINT32(failuresBefore, dev.totalFailures());
}

void test_start_requires_sda_high_to_low_edge() {
  FakeE2Transport fake;
  EE871::EE871 dev;
  TEST_ASSERT_TRUE(beginFakeDevice(dev, fake).ok());
  fake.setSdaStuckLow(true);

  uint8_t status = 0;
  Status st = dev.readStatus(status);

  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::BUS_STUCK),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_STRING("SDA stuck low before START", st.msg);
  TEST_ASSERT_EQUAL_UINT8(1, dev.consecutiveFailures());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::DEGRADED),
                          static_cast<uint8_t>(dev.state()));
}

void test_measurement_reads_cover_values_boundaries_and_high_byte_failure() {
  FakeE2Transport fake;
  EE871::EE871 dev;
  TEST_ASSERT_TRUE(beginFakeDevice(dev, fake).ok());

  fake.setMv3(0x1234);
  fake.setMv4(0xABCD);
  const uint32_t successBefore = dev.totalSuccess();
  uint16_t ppm = 0;
  TEST_ASSERT_TRUE(dev.readCo2Fast(ppm).ok());
  TEST_ASSERT_EQUAL_UINT16(0x1234, ppm);
  TEST_ASSERT_TRUE(dev.readCo2Average(ppm).ok());
  TEST_ASSERT_EQUAL_UINT16(0xABCD, ppm);
  TEST_ASSERT_EQUAL_UINT32(successBefore + 4U, dev.totalSuccess());

  fake.setMv3(0);
  TEST_ASSERT_TRUE(dev.readCo2Fast(ppm).ok());
  TEST_ASSERT_EQUAL_UINT16(0, ppm);
  fake.setMv4(UINT16_MAX);
  TEST_ASSERT_TRUE(dev.readCo2Average(ppm).ok());
  TEST_ASSERT_EQUAL_UINT16(UINT16_MAX, ppm);

  ppm = 0xBEEF;
  const uint32_t failuresBefore = dev.totalFailures();
  fake.nackNextReadMainCommand(cmd::MAIN_MV3_HI);
  Status st = dev.readCo2Fast(ppm);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::NACK),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_UINT16(0xBEEF, ppm);
  TEST_ASSERT_EQUAL_UINT32(failuresBefore + 1U, dev.totalFailures());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::DEGRADED),
                          static_cast<uint8_t>(dev.state()));
}

// Observe complete control bytes at the public HAL boundary. Faults are armed
// after a selected control byte, keeping earlier sample evidence undisturbed.
struct CheckedSampleBus {
  FakeE2Transport fake;
  Config hal = fake.makeConfig();
  uint32_t seen[256] = {};
  uint8_t controls[16] = {};
  uint8_t count = 0;
  uint8_t faultControl = 0;
  uint8_t fault = 0; // 1: PEC, 2: ACK timeout, 3: read STOP timeout, 4: NACK STOP timeout.
  bool observing = false;

  Config config(uint8_t retries = 0, uint8_t offlineThreshold = 5) {
    Config cfg = hal;
    cfg.busUser = this;
    cfg.readNackRetries = retries;
    cfg.offlineThreshold = offlineThreshold;
    cfg.setScl = [](bool level, void* user) {
      auto& bus = *static_cast<CheckedSampleBus*>(user);
      bus.hal.setScl(level, bus.hal.busUser);
    };
    cfg.setSda = [](bool level, void* user) {
      auto& bus = *static_cast<CheckedSampleBus*>(user);
      bus.hal.setSda(level, bus.hal.busUser);
    };
    cfg.readScl = [](void* user) {
      auto& bus = *static_cast<CheckedSampleBus*>(user);
      return bus.hal.readScl(bus.hal.busUser);
    };
    cfg.readSda = [](void* user) {
      auto& bus = *static_cast<CheckedSampleBus*>(user);
      return bus.hal.readSda(bus.hal.busUser);
    };
    cfg.delayUs = [](uint32_t us, void* user) {
      auto& bus = *static_cast<CheckedSampleBus*>(user);
      bus.hal.delayUs(us, bus.hal.busUser);
      if (!bus.observing) return;
      const uint8_t watched[] = {0xC1, 0xD1, 0xE1, 0xF1, 0x71, 0x50, 0x51};
      for (uint8_t control : watched) {
        const uint32_t now = bus.fake.controlCount(control);
        if (now == bus.seen[control]) continue;
        bus.seen[control] = now;
        TEST_ASSERT_LESS_THAN_UINT8(sizeof(bus.controls), bus.count);
        bus.controls[bus.count++] = control;
        if (control != bus.faultControl) continue;
        if (bus.fault == 1) bus.fake.setCorruptReadPec(true);
        if (bus.fault == 2) bus.fake.stretchClockReleaseAfter(1, bus.hal.bitTimeoutUs + 1U);
        // Eight control clocks have completed; ACK + data/PEC + STOP remain.
        if (bus.fault == 3) bus.fake.stretchClockReleaseAfter(20, bus.hal.bitTimeoutUs + 1U);
        if (bus.fault == 4) bus.fake.stretchClockReleaseAfter(2, bus.hal.bitTimeoutUs + 1U);
      }
    };
    return cfg;
  }

  void observe() {
    count = 0;
    for (uint16_t control = 0; control < 256; ++control) {
      seen[control] = fake.controlCount(static_cast<uint8_t>(control));
    }
    observing = true;
  }
};

static Status readCheckedSample(EE871::EE871& dev, bool average, Co2ReadResult& out) {
  return average ? dev.readCo2AverageSample(out) : dev.readCo2FastSample(out);
}

void test_checked_samples_reject_sensor_error_while_raw_reads_still_succeed() {
  const bool modes[] = {false, true};
  for (bool average : modes) {
    FakeE2Transport fake;
    EE871::EE871 dev;
    TEST_ASSERT_TRUE(beginFakeDevice(dev, fake).ok());
    fake.setMv3(0x1234);
    fake.setMv4(0x1234);
    fake.setStatus(cmd::STATUS_CO2_ERROR_MASK);
    fake.setMemory(cmd::CUSTOM_ERROR_CODE, 200);
    uint16_t ppm = 0;
    TEST_ASSERT_TRUE((average ? dev.readCo2Average(ppm) : dev.readCo2Fast(ppm)).ok());
    TEST_ASSERT_EQUAL_UINT16(0x1234, ppm);
    TEST_ASSERT_EQUAL_UINT32(0, fake.controlCount(0x71));

    Co2ReadResult result;
    const Status st = average ? dev.readCo2AverageSample(result) : dev.readCo2FastSample(result);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::CO2_SENSOR_ERROR), static_cast<uint8_t>(st.code));
    TEST_ASSERT_TRUE(result.valueValid);
    TEST_ASSERT_EQUAL_UINT16(0x1234, result.ppm);
    TEST_ASSERT_FALSE(result.ppmValid);
    TEST_ASSERT_TRUE(result.statusValid);
    TEST_ASSERT_TRUE(result.co2Error);
    TEST_ASSERT_TRUE(result.errorCodeValid);
    TEST_ASSERT_EQUAL_UINT8(200, result.errorCode);
  }
}

void test_checked_samples_accept_full_word_range_in_value_then_status_order() {
  const bool modes[] = {false, true};
  const uint16_t values[] = {0, 50001, UINT16_MAX};
  for (bool average : modes) {
    for (uint16_t value : values) {
      CheckedSampleBus bus;
      EE871::EE871 dev;
      TEST_ASSERT_TRUE(dev.begin(bus.config()).ok());
      bus.fake.setMv3(value);
      bus.fake.setMv4(value);
      bus.observe();
      Co2ReadResult result;
      TEST_ASSERT_TRUE(readCheckedSample(dev, average, result).ok());
      TEST_ASSERT_EQUAL_UINT16(value, result.ppm);
      TEST_ASSERT_TRUE(result.valueValid);
      TEST_ASSERT_TRUE(result.ppmValid);
      TEST_ASSERT_TRUE(result.valueReadAttempted);
      TEST_ASSERT_TRUE(result.valueReadStatus.ok());
      TEST_ASSERT_TRUE(result.statusReadAttempted);
      TEST_ASSERT_TRUE(result.statusReadStatus.ok());
      TEST_ASSERT_TRUE(result.statusValid);
      TEST_ASSERT_EQUAL_UINT8(0, result.statusByte);
      TEST_ASSERT_FALSE(result.co2Error);
      TEST_ASSERT_FALSE(result.errorCodeReadAttempted);
      TEST_ASSERT_FALSE(result.errorCodeValid);
      const uint8_t expected[] = {static_cast<uint8_t>(average ? 0xE1 : 0xC1),
                                 static_cast<uint8_t>(average ? 0xF1 : 0xD1), 0x71};
      TEST_ASSERT_EQUAL_UINT8(3, bus.count);
      TEST_ASSERT_EQUAL_UINT8_ARRAY(expected, bus.controls, sizeof(expected));
      TEST_ASSERT_EQUAL_UINT32(3, dev.totalSuccess());
      TEST_ASSERT_EQUAL_UINT32(0, dev.totalFailures());
    }
  }
}

void test_checked_samples_short_circuit_low_or_high_failure_without_partial_value() {
  const bool modes[] = {false, true};
  for (bool average : modes) {
    for (uint8_t byte = 0; byte < 2; ++byte) {
      for (uint8_t fault = 0; fault < 4; ++fault) {
        CheckedSampleBus bus;
        EE871::EE871 dev;
        TEST_ASSERT_TRUE(dev.begin(bus.config(3)).ok());
        const uint8_t low = average ? 0xE1 : 0xC1;
        const uint8_t high = average ? 0xF1 : 0xD1;
        bus.faultControl = byte == 0 ? low : high;
        bus.fault = fault;
        if (fault == 0) bus.fake.nackNextReadMainCommand(bus.faultControl >> 4, 4);
        bus.observe();
        Co2ReadResult result;
        const Status st = readCheckedSample(dev, average, result);
        const Err expected = fault == 0 ? Err::NACK : fault == 1 ? Err::PEC_MISMATCH : Err::TIMEOUT;
        TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(expected), static_cast<uint8_t>(st.code));
        assertSameStatus(st, result.valueReadStatus);
        TEST_ASSERT_TRUE(result.valueReadAttempted);
        TEST_ASSERT_FALSE(result.valueValid);
        TEST_ASSERT_FALSE(result.ppmValid);
        TEST_ASSERT_EQUAL_UINT16(0, result.ppm);
        TEST_ASSERT_FALSE(result.statusReadAttempted);
        TEST_ASSERT_FALSE(result.statusValid);
        TEST_ASSERT_FALSE(result.errorCodeReadAttempted);
        TEST_ASSERT_FALSE(result.errorCodeValid);
        TEST_ASSERT_EQUAL_UINT32(0, bus.fake.controlCount(0x71));
        TEST_ASSERT_EQUAL_UINT32(byte, dev.totalSuccess());
        TEST_ASSERT_EQUAL_UINT32(1, dev.totalFailures());
        TEST_ASSERT_EQUAL_UINT32(byte == 0 && fault == 0 ? 4 : 1,
                                bus.fake.controlCount(low));
        TEST_ASSERT_EQUAL_UINT32(byte == 0 ? 0 : fault == 0 ? 4 : 1,
                                bus.fake.controlCount(high));
        TEST_ASSERT_TRUE(bus.fake.masterSclReleased());
        TEST_ASSERT_TRUE(bus.fake.masterSdaReleased());
      }
    }
  }
}

void test_checked_samples_preserve_value_and_exact_status_transfer_failure() {
  const bool modes[] = {false, true};
  for (bool average : modes) {
    for (uint8_t fault = 0; fault < 4; ++fault) {
      CheckedSampleBus bus;
      EE871::EE871 dev;
      TEST_ASSERT_TRUE(dev.begin(bus.config()).ok());
      bus.fake.setMv3(1234);
      bus.fake.setMv4(1234);
      bus.faultControl = 0x71;
      bus.fault = fault;
      if (fault == 0) bus.fake.nackNextReadMainCommand(cmd::MAIN_STATUS);
      bus.observe();
      Co2ReadResult result;
      const Status st = readCheckedSample(dev, average, result);
      const Err expected = fault == 0 ? Err::NACK : fault == 1 ? Err::PEC_MISMATCH : Err::TIMEOUT;
      TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(expected), static_cast<uint8_t>(st.code));
      assertSameStatus(st, result.statusReadStatus);
      if (fault >= 2) {
        TEST_ASSERT_EQUAL_INT32(bus.hal.bitTimeoutUs, st.detail);
        TEST_ASSERT_EQUAL_STRING("Clock stretch timeout", st.msg);
      }
      TEST_ASSERT_TRUE(result.valueValid);
      TEST_ASSERT_EQUAL_UINT16(1234, result.ppm);
      TEST_ASSERT_TRUE(result.valueReadStatus.ok());
      TEST_ASSERT_TRUE(result.statusReadAttempted);
      TEST_ASSERT_FALSE(result.statusValid);
      TEST_ASSERT_FALSE(result.ppmValid);
      TEST_ASSERT_FALSE(result.errorCodeReadAttempted);
      TEST_ASSERT_FALSE(result.errorCodeValid);
      TEST_ASSERT_EQUAL_UINT8(3, bus.count);
      TEST_ASSERT_EQUAL_UINT32(2, dev.totalSuccess());
      TEST_ASSERT_EQUAL_UINT32(1, dev.totalFailures());
      TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::DEGRADED), static_cast<uint8_t>(dev.state()));
    }
  }
}

void test_checked_samples_preserve_known_and_unknown_sensor_codes_without_health_failure() {
  const bool modes[] = {false, true};
  const uint8_t codes[] = {0, 1, 200, 201, 202, 99, 255};
  for (bool average : modes) {
    for (uint8_t code : codes) {
      CheckedSampleBus bus;
      EE871::EE871 dev;
      TEST_ASSERT_TRUE(dev.begin(bus.config()).ok());
      bus.fake.setStatus(cmd::STATUS_CO2_ERROR_MASK);
      bus.fake.setMemory(cmd::CUSTOM_ERROR_CODE, code);
      bus.observe();
      Co2ReadResult result;
      const Status st = readCheckedSample(dev, average, result);
      TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::CO2_SENSOR_ERROR), static_cast<uint8_t>(st.code));
      TEST_ASSERT_EQUAL_INT32(code, st.detail);
      TEST_ASSERT_TRUE(result.valueValid);
      TEST_ASSERT_FALSE(result.ppmValid);
      TEST_ASSERT_TRUE(result.statusValid);
      TEST_ASSERT_EQUAL_UINT8(cmd::STATUS_CO2_ERROR_MASK, result.statusByte);
      TEST_ASSERT_TRUE(result.co2Error);
      TEST_ASSERT_TRUE(result.errorCodeReadAttempted);
      TEST_ASSERT_TRUE(result.errorCodeReadStatus.ok());
      TEST_ASSERT_TRUE(result.errorCodeValid);
      TEST_ASSERT_EQUAL_UINT8(code, result.errorCode);
      const uint8_t expected[] = {static_cast<uint8_t>(average ? 0xE1 : 0xC1),
                                 static_cast<uint8_t>(average ? 0xF1 : 0xD1), 0x71, 0x50, 0x51, 0x50, 0x51};
      TEST_ASSERT_EQUAL_UINT8(7, bus.count);
      TEST_ASSERT_EQUAL_UINT8_ARRAY(expected, bus.controls, sizeof(expected));
      TEST_ASSERT_EQUAL_UINT32(7, dev.totalSuccess());
      TEST_ASSERT_EQUAL_UINT32(0, dev.totalFailures());
      TEST_ASSERT_TRUE(dev.lastError().ok());
      TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::READY), static_cast<uint8_t>(dev.state()));
    }
  }
}

void test_checked_samples_skip_unadvertised_error_detail() {
  const bool modes[] = {false, true};
  for (bool average : modes) {
    CheckedSampleBus bus;
    bus.fake.setMemory(cmd::CUSTOM_OPERATING_FUNCTIONS,
        static_cast<uint8_t>(bus.fake.memory(cmd::CUSTOM_OPERATING_FUNCTIONS) & ~cmd::FEATURE_ERROR_CODE));
    EE871::EE871 dev;
    TEST_ASSERT_TRUE(dev.begin(bus.config()).ok());
    TEST_ASSERT_FALSE(dev.hasErrorCode());
    bus.fake.setStatus(cmd::STATUS_CO2_ERROR_MASK);
    bus.observe();
    Co2ReadResult result;
    const Status st = readCheckedSample(dev, average, result);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::CO2_SENSOR_ERROR), static_cast<uint8_t>(st.code));
    TEST_ASSERT_EQUAL_INT32(cmd::STATUS_CO2_ERROR_MASK, st.detail);
    TEST_ASSERT_TRUE(result.valueValid);
    TEST_ASSERT_TRUE(result.statusValid);
    TEST_ASSERT_TRUE(result.co2Error);
    TEST_ASSERT_FALSE(result.ppmValid);
    TEST_ASSERT_FALSE(result.errorCodeReadAttempted);
    TEST_ASSERT_FALSE(result.errorCodeValid);
    TEST_ASSERT_EQUAL_UINT8(3, bus.count);
    TEST_ASSERT_EQUAL_UINT32(3, dev.totalSuccess());
    TEST_ASSERT_EQUAL_UINT32(0, dev.totalFailures());
  }
}

void test_checked_samples_keep_sensor_evidence_when_error_detail_transfer_fails() {
  const bool modes[] = {false, true};
  for (bool average : modes) {
    for (uint8_t fault = 0; fault < 5; ++fault) {
      CheckedSampleBus bus;
      EE871::EE871 dev;
      TEST_ASSERT_TRUE(dev.begin(bus.config(3)).ok());
      bus.fake.setStatus(cmd::STATUS_CO2_ERROR_MASK);
      bus.fake.setMemory(cmd::CUSTOM_ERROR_CODE, 202);
      bus.faultControl = fault == 4 ? 0x50 : 0x51;
      bus.fault = fault == 4 ? 2 : fault;
      if (fault == 0) bus.fake.nackNextReadMainCommand(cmd::MAIN_CUSTOM_PTR, 4);
      bus.observe();
      Co2ReadResult result;
      const Status st = readCheckedSample(dev, average, result);
      const Err expected = fault == 0 ? Err::NACK : fault == 1 ? Err::PEC_MISMATCH : Err::TIMEOUT;
      TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(expected), static_cast<uint8_t>(st.code));
      assertSameStatus(st, result.errorCodeReadStatus);
      TEST_ASSERT_TRUE(result.valueValid);
      TEST_ASSERT_TRUE(result.statusValid);
      TEST_ASSERT_TRUE(result.statusReadStatus.ok());
      TEST_ASSERT_TRUE(result.co2Error);
      TEST_ASSERT_TRUE(result.errorCodeReadAttempted);
      TEST_ASSERT_FALSE(result.errorCodeValid);
      TEST_ASSERT_EQUAL_UINT8(0, result.errorCode);
      TEST_ASSERT_FALSE(result.ppmValid);
      TEST_ASSERT_EQUAL_UINT32(fault == 4 ? 3 : 4, dev.totalSuccess());
      TEST_ASSERT_EQUAL_UINT32(1, dev.totalFailures());
      TEST_ASSERT_EQUAL_UINT32(0, dev.readRetryDiagnostics().controlNacks);
      TEST_ASSERT_EQUAL_UINT32(0, dev.readRetryDiagnostics().retries);
      TEST_ASSERT_EQUAL_UINT8(fault == 4 ? 4 : 5, bus.count);
    }
  }
}

void test_checked_samples_require_initialized_session_and_go_on_while_offline() {
  const bool modes[] = {false, true};
  for (bool average : modes) {
    FakeE2Transport fake;
    EE871::EE871 dev;
    Co2ReadResult result;
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::NOT_INITIALIZED),
                           static_cast<uint8_t>(readCheckedSample(dev, average, result).code));
    TEST_ASSERT_TRUE(result.valueReadAttempted);
    TEST_ASSERT_FALSE(result.valueValid);
    TEST_ASSERT_FALSE(result.statusReadAttempted);
    TEST_ASSERT_FALSE(result.errorCodeReadAttempted);
    Config invalid = fake.makeConfig();
    invalid.deviceAddress = 8;
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::INVALID_CONFIG), static_cast<uint8_t>(dev.begin(invalid).code));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::NOT_INITIALIZED),
                           static_cast<uint8_t>(readCheckedSample(dev, average, result).code));
    TEST_ASSERT_EQUAL_UINT32(0, fake.elapsedUs());

    TEST_ASSERT_TRUE(beginFakeDevice(dev, fake, 1).ok());
    fake.setDevicePresent(false);
    const Status absent = readCheckedSample(dev, average, result);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::NACK), static_cast<uint8_t>(absent.code));
    TEST_ASSERT_FALSE(result.valueValid);
    TEST_ASSERT_FALSE(result.statusReadAttempted);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::OFFLINE), static_cast<uint8_t>(dev.state()));
    fake.resetElapsed();
    const uint32_t failures = dev.totalFailures();
    assertSameStatus(absent, readCheckedSample(dev, average, result));
    assertSameStatus(absent, result.valueReadStatus);
    TEST_ASSERT_TRUE(fake.elapsedUs() > 0);
    TEST_ASSERT_EQUAL_UINT32(failures + 1U, dev.totalFailures());
    TEST_ASSERT_EQUAL_UINT32(0, fake.controlCount(0x71));
    fake.setDevicePresent(true);
    TEST_ASSERT_TRUE(readCheckedSample(dev, average, result).ok());
    TEST_ASSERT_TRUE(dev.state() == DriverState::READY);
    TEST_ASSERT_TRUE(result.ppmValid);
  }
}

void test_checked_samples_clear_reused_result_after_success_and_failure() {
  FakeE2Transport fake;
  EE871::EE871 dev;
  TEST_ASSERT_TRUE(beginFakeDevice(dev, fake).ok());
  Co2ReadResult result;
  fake.setStatus(cmd::STATUS_CO2_ERROR_MASK);
  fake.setMemory(cmd::CUSTOM_ERROR_CODE, 201);
  TEST_ASSERT_FALSE(dev.readCo2FastSample(result).ok());
  TEST_ASSERT_TRUE(result.errorCodeValid);
  TEST_ASSERT_TRUE(result.errorCodeReadAttempted);
  fake.setStatus(0);
  fake.setMv4(4321);
  TEST_ASSERT_TRUE(dev.readCo2AverageSample(result).ok());
  TEST_ASSERT_EQUAL_UINT16(4321, result.ppm);
  TEST_ASSERT_TRUE(result.ppmValid);
  TEST_ASSERT_FALSE(result.co2Error);
  TEST_ASSERT_EQUAL_UINT8(0, result.statusByte);
  TEST_ASSERT_FALSE(result.errorCodeValid);
  TEST_ASSERT_FALSE(result.errorCodeReadAttempted);
  TEST_ASSERT_EQUAL_UINT8(0, result.errorCode);
  TEST_ASSERT_TRUE(result.errorCodeReadStatus.ok());

  fake.nackNextReadMainCommand(cmd::MAIN_MV3_LO);
  TEST_ASSERT_FALSE(dev.readCo2FastSample(result).ok());
  TEST_ASSERT_EQUAL_UINT16(0, result.ppm);
  TEST_ASSERT_FALSE(result.valueValid);
  TEST_ASSERT_FALSE(result.ppmValid);
  TEST_ASSERT_FALSE(result.statusValid);
  TEST_ASSERT_FALSE(result.statusReadAttempted);
  TEST_ASSERT_TRUE(result.statusReadStatus.ok());
  TEST_ASSERT_FALSE(result.errorCodeValid);
  TEST_ASSERT_FALSE(result.errorCodeReadAttempted);

  TEST_ASSERT_TRUE(dev.readCo2AverageSample(result).ok());
  fake.nackNextReadMainCommand(cmd::MAIN_STATUS);
  TEST_ASSERT_FALSE(dev.readCo2FastSample(result).ok());
  TEST_ASSERT_TRUE(result.valueValid);
  TEST_ASSERT_FALSE(result.ppmValid);
  TEST_ASSERT_FALSE(result.statusValid);
  TEST_ASSERT_FALSE(result.co2Error);
  TEST_ASSERT_FALSE(result.errorCodeReadAttempted);
  TEST_ASSERT_TRUE(dev.readCo2AverageSample(result).ok());
  TEST_ASSERT_TRUE(result.valueReadStatus.ok());
  TEST_ASSERT_TRUE(result.statusReadStatus.ok());
  TEST_ASSERT_TRUE(result.ppmValid);

  fake.setStatus(cmd::STATUS_CO2_ERROR_MASK);
  fake.corruptNextCustomReadPec(cmd::CUSTOM_ERROR_CODE);
  TEST_ASSERT_FALSE(dev.readCo2FastSample(result).ok());
  TEST_ASSERT_TRUE(result.errorCodeReadAttempted);
  TEST_ASSERT_FALSE(result.errorCodeReadStatus.ok());
  TEST_ASSERT_FALSE(result.errorCodeValid);
  fake.setStatus(0);
  TEST_ASSERT_TRUE(dev.readCo2AverageSample(result).ok());
  TEST_ASSERT_FALSE(result.errorCodeReadAttempted);
  TEST_ASSERT_FALSE(result.errorCodeValid);
  TEST_ASSERT_TRUE(result.errorCodeReadStatus.ok());
}

void test_checked_samples_reuse_frame_retry_limits_and_sticky_diagnostics() {
  const bool modes[] = {false, true};
  const uint8_t limits[] = {0, 3};
  for (bool average : modes) {
    for (uint8_t retries : limits) {
      const uint8_t commands[] = {static_cast<uint8_t>(average ? cmd::MAIN_MV4_LO : cmd::MAIN_MV3_LO),
                                  static_cast<uint8_t>(average ? cmd::MAIN_MV4_HI : cmd::MAIN_MV3_HI),
                                  cmd::MAIN_STATUS};
      for (uint8_t step = 0; step < 3; ++step) {
        FakeE2Transport fake;
        Config cfg = fake.makeConfig();
        cfg.readNackRetries = retries;
        EE871::EE871 dev;
        TEST_ASSERT_TRUE(dev.begin(cfg).ok());
        fake.nackNextReadMainCommand(commands[step], retries == 0 ? 1 : 3);
        Co2ReadResult result;
        const Status st = readCheckedSample(dev, average, result);
        TEST_ASSERT_EQUAL(retries != 0, st.ok());
        TEST_ASSERT_EQUAL(retries != 0, result.ppmValid);
        for (uint8_t index = 0; index < 3; ++index) {
          const uint32_t count = index == step ? (retries == 0 ? 1U : 4U)
              : retries != 0 || index < step ? 1U : 0U;
          TEST_ASSERT_EQUAL_UINT32(count, fake.controlCount(cmd::makeControlRead(commands[index], 0)));
        }
        TEST_ASSERT_EQUAL_UINT32(retries == 0 ? step : 3U, dev.totalSuccess());
        TEST_ASSERT_EQUAL_UINT32(retries == 0 ? 1U : 0U, dev.totalFailures());
        const ReadRetryDiagnostics diagnostics = dev.readRetryDiagnostics();
        TEST_ASSERT_EQUAL_UINT32(retries == 0 ? 1U : 3U, diagnostics.controlNacks);
        TEST_ASSERT_EQUAL_UINT32(retries, diagnostics.retries);
        TEST_ASSERT_EQUAL_UINT32(retries == 0 ? 0U : 1U, diagnostics.recovered);
        TEST_ASSERT_EQUAL_UINT8(cmd::makeControlRead(commands[step], 0), diagnostics.lastControlByte);
        TEST_ASSERT_EQUAL_UINT8(retries, diagnostics.lastRetriesUsed);
        TEST_ASSERT_EQUAL(retries != 0, diagnostics.lastRecovered);
      }
    }
  }
}

void test_checked_samples_preserve_latched_word_when_high_byte_is_retried() {
  const bool modes[] = {false, true};
  for (bool average : modes) {
    FakeE2Transport fake;
    Config cfg = fake.makeConfig();
    cfg.readNackRetries = 3;
    cfg.allowReadRetry = [](void* user) {
      auto& bus = *static_cast<FakeE2Transport*>(user);
      bus.setMv3(0xABCD);
      bus.setMv4(0xABCD);
      return true;
    };
    EE871::EE871 dev;
    TEST_ASSERT_TRUE(dev.begin(cfg).ok());
    fake.setMv3(0x1234);
    fake.setMv4(0x1234);
    const uint8_t low = average ? cmd::MAIN_MV4_LO : cmd::MAIN_MV3_LO;
    const uint8_t high = average ? cmd::MAIN_MV4_HI : cmd::MAIN_MV3_HI;
    fake.nackNextReadMainCommand(high, 3);
    Co2ReadResult result;
    TEST_ASSERT_TRUE(readCheckedSample(dev, average, result).ok());
    TEST_ASSERT_EQUAL_UINT16(0x1234, result.ppm);
    TEST_ASSERT_TRUE(result.ppmValid);
    TEST_ASSERT_EQUAL_UINT32(1, fake.controlCount(cmd::makeControlRead(low, 0)));
    TEST_ASSERT_EQUAL_UINT32(4, fake.controlCount(cmd::makeControlRead(high, 0)));
    TEST_ASSERT_EQUAL_UINT32(1, fake.controlCount(0x71));
    TEST_ASSERT_EQUAL_UINT8(cmd::makeControlRead(high, 0), dev.readRetryDiagnostics().lastControlByte);
    TEST_ASSERT_EQUAL_UINT32(3, dev.totalSuccess());
    TEST_ASSERT_EQUAL_UINT32(0, dev.totalFailures());
  }
}

void test_checked_samples_do_not_replay_after_retry_veto_or_failed_cleanup() {
  const uint8_t controls[] = {0xD1, 0x71};
  const bool cleanupFailures[] = {false, true};
  for (uint8_t control : controls) {
    for (bool cleanupFailure : cleanupFailures) {
      CheckedSampleBus bus;
      Config cfg = bus.config(3);
      if (!cleanupFailure) {
        cfg.allowReadRetry = [](void*) { return false; };
      }
      EE871::EE871 dev;
      TEST_ASSERT_TRUE(dev.begin(cfg).ok());
      bus.fake.nackNextReadMainCommand(control >> 4, 4);
      if (cleanupFailure) {
        bus.faultControl = control;
        bus.fault = 4;
      }
      bus.observe();
      Co2ReadResult result;
      const Status st = dev.readCo2FastSample(result);
      TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::NACK), static_cast<uint8_t>(st.code));
      TEST_ASSERT_FALSE(result.ppmValid);
      TEST_ASSERT_EQUAL(control == 0x71, result.valueValid);
      TEST_ASSERT_EQUAL(control == 0x71, result.statusReadAttempted);
      TEST_ASSERT_FALSE(result.errorCodeReadAttempted);
      const ReadRetryDiagnostics diagnostics = dev.readRetryDiagnostics();
      TEST_ASSERT_EQUAL(cleanupFailure, diagnostics.cleanupBlocked);
      TEST_ASSERT_EQUAL(!cleanupFailure, diagnostics.retryVetoed);
      TEST_ASSERT_EQUAL_UINT32(0, diagnostics.retries);
      TEST_ASSERT_EQUAL_UINT32(1, diagnostics.controlNacks);
      if (cleanupFailure) {
        TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::TIMEOUT), static_cast<uint8_t>(diagnostics.lastCleanupError.code));
        TEST_ASSERT_EQUAL_INT32(cfg.bitTimeoutUs, diagnostics.lastCleanupError.detail);
      }
      TEST_ASSERT_EQUAL_UINT32(1, bus.fake.controlCount(control));
      TEST_ASSERT_EQUAL_UINT32(control == 0x71 ? 2U : 1U, dev.totalSuccess());
      TEST_ASSERT_EQUAL_UINT32(1, dev.totalFailures());
    }
  }
}

void test_pec_mismatch_probe_is_raw_but_tracked_read_updates_health() {
  FakeE2Transport fake;
  EE871::EE871 dev;
  TEST_ASSERT_TRUE(beginFakeDevice(dev, fake).ok());

  const uint32_t totalFailuresBeforeProbe = dev.totalFailures();
  const uint8_t consecutiveBeforeProbe = dev.consecutiveFailures();
  fake.setCorruptReadPec(true);

  Status st = dev.probe();
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::PEC_MISMATCH),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_UINT32(totalFailuresBeforeProbe, dev.totalFailures());
  TEST_ASSERT_EQUAL_UINT8(consecutiveBeforeProbe, dev.consecutiveFailures());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::READY),
                          static_cast<uint8_t>(dev.state()));

  uint8_t status = 0;
  st = dev.readStatus(status);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::PEC_MISMATCH),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_UINT32(totalFailuresBeforeProbe + 1U, dev.totalFailures());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::DEGRADED),
                          static_cast<uint8_t>(dev.state()));
}

void test_device_absent_probe_has_no_health_side_effect_tracked_read_fails() {
  FakeE2Transport fake;
  EE871::EE871 dev;
  TEST_ASSERT_TRUE(beginFakeDevice(dev, fake).ok());

  fake.setDevicePresent(false);
  const uint32_t totalFailuresBeforeProbe = dev.totalFailures();
  const uint32_t totalSuccessBeforeProbe = dev.totalSuccess();
  Status st = dev.probe();
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::NACK),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_UINT32(totalFailuresBeforeProbe, dev.totalFailures());
  TEST_ASSERT_EQUAL_UINT32(totalSuccessBeforeProbe, dev.totalSuccess());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::READY),
                          static_cast<uint8_t>(dev.state()));

  uint8_t status = 0;
  st = dev.readStatus(status);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::NACK),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_UINT32(totalFailuresBeforeProbe + 1U, dev.totalFailures());
  TEST_ASSERT_EQUAL_UINT8(1, dev.consecutiveFailures());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::DEGRADED),
                          static_cast<uint8_t>(dev.state()));
}

void test_probe_validates_full_identity_without_health_side_effects() {
  FakeE2Transport fake;
  EE871::EE871 dev;
  TEST_ASSERT_TRUE(beginFakeDevice(dev, fake).ok());

  const uint32_t failuresBefore = dev.totalFailures();
  const uint32_t successesBefore = dev.totalSuccess();
  fake.setSubgroup(0x08);
  Status st = dev.probe();
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::NOT_SUPPORTED),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_STRING("Unexpected subgroup id", st.msg);

  fake.setSubgroup(cmd::SENSOR_SUBGROUP_ID);
  fake.setAvailableMeasurements(0);
  st = dev.probe();
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::NOT_SUPPORTED),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_STRING("CO2 measurement not available", st.msg);

  TEST_ASSERT_EQUAL_UINT32(failuresBefore, dev.totalFailures());
  TEST_ASSERT_EQUAL_UINT32(successesBefore, dev.totalSuccess());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::READY),
                          static_cast<uint8_t>(dev.state()));
}

void test_absent_sampling_burst_short_circuits_to_three_failures() {
  FakeE2Transport fake;
  EE871::EE871 dev;
  TEST_ASSERT_TRUE(beginFakeDevice(dev, fake, 5).ok());
  fake.setDevicePresent(false);

  const uint32_t failuresBefore = dev.totalFailures();
  uint16_t ppm = 0;
  uint8_t status = 0;
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::NACK),
                          static_cast<uint8_t>(dev.readCo2Fast(ppm).code));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::NACK),
                          static_cast<uint8_t>(dev.readCo2Average(ppm).code));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::NACK),
                          static_cast<uint8_t>(dev.readStatus(status).code));

  TEST_ASSERT_EQUAL_UINT32(failuresBefore + 3U, dev.totalFailures());
  TEST_ASSERT_EQUAL_UINT8(3, dev.consecutiveFailures());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::DEGRADED),
                          static_cast<uint8_t>(dev.state()));
}

void test_custom_write_verify_mismatch_returns_precise_error() {
  FakeE2Transport fake;
  EE871::EE871 dev;
  TEST_ASSERT_TRUE(beginFakeDevice(dev, fake).ok());

  const uint8_t address = cmd::CUSTOM_FILTER_CO2;
  fake.setMemory(address, 0x11);
  fake.dropWritesToAddress(address, true);

  Status st = dev.customWrite(address, 0x5A);

  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::E2_ERROR),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_STRING("Write verify failed", st.msg);
  TEST_ASSERT_EQUAL_INT32(0x11, st.detail);
}

void test_offline_is_a_label_that_a_good_transfer_clears() {
  FakeE2Transport fake;
  EE871::EE871 dev;
  TEST_ASSERT_TRUE(beginFakeDevice(dev, fake, 2).ok());

  fake.setDevicePresent(false);
  uint8_t status = 0;
  dev.tick(100);
  Status st = dev.readStatus(status);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::NACK),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::DEGRADED),
                          static_cast<uint8_t>(dev.state()));
  TEST_ASSERT_EQUAL_UINT8(1, dev.consecutiveFailures());

  dev.tick(200);
  st = dev.readStatus(status);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::NACK),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::OFFLINE),
                          static_cast<uint8_t>(dev.state()));
  TEST_ASSERT_EQUAL_UINT8(2, dev.consecutiveFailures());

  fake.setDevicePresent(true);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::OFFLINE),
                          static_cast<uint8_t>(dev.state()));

  const uint32_t failuresBeforeProbe = dev.totalFailures();
  const uint32_t successesBeforeProbe = dev.totalSuccess();
  TEST_ASSERT_TRUE(dev.probe().ok());
  TEST_ASSERT_EQUAL_UINT32(failuresBeforeProbe, dev.totalFailures());
  TEST_ASSERT_EQUAL_UINT32(successesBeforeProbe, dev.totalSuccess());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::OFFLINE),
                          static_cast<uint8_t>(dev.state()));

  dev.tick(300);
  fake.resetElapsed();
  TEST_ASSERT_TRUE(dev.customWrite(cmd::CUSTOM_FILTER_CO2, 10).ok());
  TEST_ASSERT_TRUE(fake.elapsedUs() > 0);
  TEST_ASSERT_EQUAL_UINT8(10, fake.memory(cmd::CUSTOM_FILTER_CO2));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::READY),
                          static_cast<uint8_t>(dev.state()));
  TEST_ASSERT_EQUAL_UINT8(0, dev.consecutiveFailures());
  TEST_ASSERT_EQUAL_UINT32(successesBeforeProbe + 5U, dev.totalSuccess());
  TEST_ASSERT_EQUAL_UINT32(300, dev.lastOkMs());
  TEST_ASSERT_TRUE(dev.capabilitiesKnown());
}

void test_failed_recovery_is_atomic_and_sets_offline() {
  FakeE2Transport fake;
  EE871::EE871 dev;
  TEST_ASSERT_TRUE(beginFakeDevice(dev, fake, 1).ok());

  fake.setDevicePresent(false);
  uint8_t status = 0;
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::NACK),
                          static_cast<uint8_t>(dev.readStatus(status).code));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::OFFLINE),
                          static_cast<uint8_t>(dev.state()));

  fake.setDevicePresent(true);
  fake.setGroup(0x1234);
  const uint32_t failuresBefore = dev.totalFailures();
  const uint32_t successesBefore = dev.totalSuccess();
  Status st = dev.recover();
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::NOT_SUPPORTED),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_UINT32(failuresBefore + 1U, dev.totalFailures());
  TEST_ASSERT_EQUAL_UINT32(successesBefore, dev.totalSuccess());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::OFFLINE),
                          static_cast<uint8_t>(dev.state()));

  fake.setGroup(cmd::SENSOR_GROUP_ID);
  st = dev.recover();
  TEST_ASSERT_TRUE(st.ok());
  TEST_ASSERT_EQUAL_UINT32(successesBefore + 1U, dev.totalSuccess());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::READY),
                          static_cast<uint8_t>(dev.state()));
}

void test_recovery_refreshes_feature_cache_atomically() {
  FakeE2Transport fake;
  EE871::EE871 dev;
  TEST_ASSERT_TRUE(beginFakeDevice(dev, fake, 1).ok());
  TEST_ASSERT_TRUE(dev.hasGlobalInterval());
  TEST_ASSERT_TRUE(dev.hasLowPowerMode());
  TEST_ASSERT_TRUE(dev.hasAutoAdjust());

  fake.setDevicePresent(false);
  uint8_t status = 0;
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::NACK),
                          static_cast<uint8_t>(dev.readStatus(status).code));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::OFFLINE),
                          static_cast<uint8_t>(dev.state()));

  fake.setDevicePresent(true);
  fake.setMemory(cmd::CUSTOM_OPERATING_FUNCTIONS, 0);
  fake.setMemory(cmd::CUSTOM_OPERATING_MODE_SUPPORT, 0);
  fake.setMemory(cmd::CUSTOM_SPECIAL_FEATURES, 0);
  fake.corruptNextCustomReadPec(cmd::CUSTOM_OPERATING_MODE_SUPPORT);
  const uint32_t failuresBefore = dev.totalFailures();
  const uint32_t successesBefore = dev.totalSuccess();
  Status st = dev.recover();
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::PEC_MISMATCH),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_UINT32(failuresBefore + 1U, dev.totalFailures());
  TEST_ASSERT_EQUAL_UINT32(successesBefore, dev.totalSuccess());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::OFFLINE),
                          static_cast<uint8_t>(dev.state()));
  TEST_ASSERT_FALSE(dev.hasGlobalInterval());
  TEST_ASSERT_FALSE(dev.hasLowPowerMode());
  TEST_ASSERT_FALSE(dev.hasAutoAdjust());

  st = dev.recover();
  TEST_ASSERT_TRUE(st.ok());
  TEST_ASSERT_EQUAL_UINT32(successesBefore + 1U, dev.totalSuccess());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::READY),
                          static_cast<uint8_t>(dev.state()));
  TEST_ASSERT_FALSE(dev.hasGlobalInterval());
  TEST_ASSERT_FALSE(dev.hasLowPowerMode());
  TEST_ASSERT_FALSE(dev.hasAutoAdjust());
}

void test_interval_low_byte_write_failure_does_not_dirty() {
  FakeE2Transport fake;
  EE871::EE871 dev;
  TEST_ASSERT_TRUE(beginFakeDevice(dev, fake).ok());

  fake.failNextWriteToAddress(cmd::CUSTOM_INTERVAL_L);
  Status st = dev.writeMeasurementInterval(300);

  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::NACK),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_STRING("Address byte NACK", st.msg);
  TEST_ASSERT_FALSE(dev.persistentConfigDirty());
  TEST_ASSERT_TRUE(dev.persistentConfigDirtyError().ok());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(cmd::INTERVAL_MIN_DECISEC & 0xFF),
                          fake.memory(cmd::CUSTOM_INTERVAL_L));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(cmd::INTERVAL_MIN_DECISEC >> 8),
                          fake.memory(cmd::CUSTOM_INTERVAL_H));
}

void test_interval_high_byte_write_failure_sets_dirty() {
  FakeE2Transport fake;
  EE871::EE871 dev;
  TEST_ASSERT_TRUE(beginFakeDevice(dev, fake).ok());

  fake.failNextWriteToAddress(cmd::CUSTOM_INTERVAL_H);
  Status st = dev.writeMeasurementInterval(300);

  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::NACK),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_STRING("Address byte NACK", st.msg);
  assertDirtyWithOriginalError(dev, st);
  TEST_ASSERT_EQUAL_UINT8(0x2C, fake.memory(cmd::CUSTOM_INTERVAL_L));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(cmd::INTERVAL_MIN_DECISEC >> 8),
                          fake.memory(cmd::CUSTOM_INTERVAL_H));
}

void test_interval_partial_write_resync_proves_coherence_not_requested_value() {
  FakeE2Transport fake;
  EE871::EE871 dev;
  TEST_ASSERT_TRUE(beginFakeDevice(dev, fake).ok());

  // The low byte can apply even though the complete interval request fails.
  // 0x00BC (188) remains in range, unlike the requested 0x02BC (700).
  fake.failNextWriteToAddress(cmd::CUSTOM_INTERVAL_H);
  const Status failedWrite = dev.writeMeasurementInterval(700);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::NACK),
                          static_cast<uint8_t>(failedWrite.code));
  TEST_ASSERT_EQUAL_STRING("Address byte NACK", failedWrite.msg);
  assertDirtyWithOriginalError(dev, failedWrite);
  TEST_ASSERT_EQUAL_UINT8(0xBC, fake.memory(cmd::CUSTOM_INTERVAL_L));
  TEST_ASSERT_EQUAL_UINT8(0x00, fake.memory(cmd::CUSTOM_INTERVAL_H));
  const PersistentOperationResult failedEvidence = dev.getLastPersistentOperation();
  assertPersistentOperation(dev, PersistentOperation::MEASUREMENT_INTERVAL,
                            cmd::CUSTOM_INTERVAL_L, 2, failedWrite);
  TEST_ASSERT_EQUAL_HEX16(3, failedEvidence.requestedValidMask);
  TEST_ASSERT_EQUAL_HEX8(0xBC, failedEvidence.requested[0]);
  TEST_ASSERT_EQUAL_HEX8(0x02, failedEvidence.requested[1]);
  TEST_ASSERT_EQUAL_HEX16(3, failedEvidence.attemptedMask);
  TEST_ASSERT_EQUAL_HEX16(1, failedEvidence.possibleEffectMask);
  TEST_ASSERT_EQUAL_HEX16(1, failedEvidence.acknowledgedMask);
  TEST_ASSERT_EQUAL_HEX16(0, failedEvidence.observedValidMask);
  TEST_ASSERT_EQUAL_HEX16(0, failedEvidence.matchedMask);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(PersistentEffect::POSSIBLE),
                          static_cast<uint8_t>(failedEvidence.effect()));

  TEST_ASSERT_TRUE(dev.recover().ok());
  assertDirtyWithOriginalError(dev, failedWrite);
  assertSamePersistentOperation(failedEvidence, dev.getLastPersistentOperation());
  uint16_t currentInterval = 0;
  TEST_ASSERT_TRUE(dev.readMeasurementInterval(currentInterval).ok());
  TEST_ASSERT_EQUAL_UINT16(188, currentInterval);
  TEST_ASSERT_NOT_EQUAL(700, currentInterval);

  // Resync promises coherent current state, not retrospective request success.
  TEST_ASSERT_TRUE(dev.resyncPersistentConfig().ok());
  TEST_ASSERT_FALSE(dev.persistentConfigDirty());
  TEST_ASSERT_TRUE(dev.persistentConfigDirtyError().ok());
  TEST_ASSERT_TRUE(dev.readMeasurementInterval(currentInterval).ok());
  TEST_ASSERT_EQUAL_UINT16(188, currentInterval);
  assertSamePersistentOperation(failedEvidence, dev.getLastPersistentOperation());
}

void test_interval_verify_failure_sets_dirty_and_unrelated_read_does_not_clear() {
  FakeE2Transport fake;
  EE871::EE871 dev;
  TEST_ASSERT_TRUE(beginFakeDevice(dev, fake).ok());

  fake.dropNextWriteCommitToAddress(cmd::CUSTOM_INTERVAL_H);
  Status st = dev.writeMeasurementInterval(300);

  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::E2_ERROR),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_STRING("Interval verify failed", st.msg);
  TEST_ASSERT_EQUAL_INT32(0x2C, st.detail);
  assertDirtyWithOriginalError(dev, st);

  uint8_t status = 0;
  TEST_ASSERT_TRUE(dev.readStatus(status).ok());
  assertDirtyWithOriginalError(dev, st);
}

void test_co2_offset_high_byte_failure_sets_dirty() {
  FakeE2Transport fake;
  EE871::EE871 dev;
  TEST_ASSERT_TRUE(beginFakeDevice(dev, fake).ok());

  fake.failNextWriteToAddress(cmd::CUSTOM_CO2_OFFSET_H);
  Status st = dev.writeCo2Offset(0x1234);

  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::NACK),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_STRING("Address byte NACK", st.msg);
  assertDirtyWithOriginalError(dev, st);
  TEST_ASSERT_EQUAL_UINT8(0x34, fake.memory(cmd::CUSTOM_CO2_OFFSET_L));
}

void test_co2_offset_low_byte_verify_failure_sets_dirty() {
  FakeE2Transport fake;
  EE871::EE871 dev;
  TEST_ASSERT_TRUE(beginFakeDevice(dev, fake).ok());

  fake.dropNextWriteCommitToAddress(cmd::CUSTOM_CO2_OFFSET_L);
  Status st = dev.writeCo2Offset(0x1234);

  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::E2_ERROR),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_STRING("Write verify failed", st.msg);
  assertDirtyWithOriginalError(dev, st);
}

void test_co2_gain_high_byte_failure_sets_dirty() {
  FakeE2Transport fake;
  EE871::EE871 dev;
  TEST_ASSERT_TRUE(beginFakeDevice(dev, fake).ok());

  fake.failNextWriteToAddress(cmd::CUSTOM_CO2_GAIN_H);
  Status st = dev.writeCo2Gain(0x5678);

  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::NACK),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_STRING("Address byte NACK", st.msg);
  assertDirtyWithOriginalError(dev, st);
  TEST_ASSERT_EQUAL_UINT8(0x78, fake.memory(cmd::CUSTOM_CO2_GAIN_L));
}

void test_co2_gain_low_byte_verify_failure_sets_dirty() {
  FakeE2Transport fake;
  EE871::EE871 dev;
  TEST_ASSERT_TRUE(beginFakeDevice(dev, fake).ok());

  fake.dropNextWriteCommitToAddress(cmd::CUSTOM_CO2_GAIN_L);
  Status st = dev.writeCo2Gain(0x5678);

  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::E2_ERROR),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_STRING("Write verify failed", st.msg);
  assertDirtyWithOriginalError(dev, st);
}

void test_part_name_first_byte_verify_failure_sets_dirty() {
  FakeE2Transport fake;
  EE871::EE871 dev;
  TEST_ASSERT_TRUE(beginFakeDevice(dev, fake).ok());

  const uint8_t partName[cmd::CUSTOM_PART_NAME_LEN] = {
      'E', 'E', '8', '7', '1', ' ', 'B', 'E',
      'N', 'C', 'H', ' ', '0', '0', '0', '1'};
  fake.dropNextWriteCommitToAddress(cmd::CUSTOM_PART_NAME_START);
  Status st = dev.writePartName(partName);

  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::E2_ERROR),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_STRING("Write verify failed", st.msg);
  assertDirtyWithOriginalError(dev, st);
}

void test_dirty_error_preserves_first_failure() {
  FakeE2Transport fake;
  EE871::EE871 dev;
  TEST_ASSERT_TRUE(beginFakeDevice(dev, fake).ok());

  fake.dropNextWriteCommitToAddress(cmd::CUSTOM_INTERVAL_H);
  Status first = dev.writeMeasurementInterval(300);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::E2_ERROR),
                          static_cast<uint8_t>(first.code));
  assertDirtyWithOriginalError(dev, first);

  fake.failNextWriteToAddress(cmd::CUSTOM_CO2_GAIN_H);
  Status second = dev.writeCo2Gain(0x5678);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::NACK),
                          static_cast<uint8_t>(second.code));
  assertDirtyWithOriginalError(dev, first);
}

void test_resync_persistent_config_clears_only_when_coherent() {
  FakeE2Transport fake;
  EE871::EE871 dev;
  TEST_ASSERT_TRUE(beginFakeDevice(dev, fake).ok());

  fake.failNextWriteToAddress(cmd::CUSTOM_INTERVAL_H);
  Status dirtyCause = dev.writeMeasurementInterval(300);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::NACK),
                          static_cast<uint8_t>(dirtyCause.code));
  assertDirtyWithOriginalError(dev, dirtyCause);

  Status st = dev.resyncPersistentConfig();
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::OUT_OF_RANGE),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_TRUE(dev.persistentConfigDirty());

  fake.setMemory(cmd::CUSTOM_INTERVAL_L, 0x2C);
  fake.setMemory(cmd::CUSTOM_INTERVAL_H, 0x01);
  st = dev.resyncPersistentConfig();
  TEST_ASSERT_TRUE(st.ok());
  TEST_ASSERT_FALSE(dev.persistentConfigDirty());
  TEST_ASSERT_TRUE(dev.persistentConfigDirtyError().ok());
}

void test_dirty_state_survives_offline() {
  FakeE2Transport fake;
  EE871::EE871 dev;
  TEST_ASSERT_TRUE(beginFakeDevice(dev, fake, 2).ok());

  fake.failNextWriteToAddress(cmd::CUSTOM_CO2_OFFSET_H);
  Status dirtyCause = dev.writeCo2Offset(0x1234);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::NACK),
                          static_cast<uint8_t>(dirtyCause.code));
  assertDirtyWithOriginalError(dev, dirtyCause);

  fake.setDevicePresent(false);
  uint8_t status = 0;
  Status st = dev.readStatus(status);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::NACK),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::OFFLINE),
                          static_cast<uint8_t>(dev.state()));
  assertDirtyWithOriginalError(dev, dirtyCause);
}

void test_transfer_failure_survives_cleanup_stop_timeout() {
  for (uint8_t scenario = 0; scenario < 4; ++scenario) {
    FakeE2Transport fake;
    EE871::EE871 dev;
    TEST_ASSERT_TRUE(beginFakeDevice(dev, fake).ok());
    const bool badPec = scenario == 2;
    fake.setDevicePresent(badPec);
    fake.setCorruptReadPec(badPec);
    fake.resetElapsed();
    const uint32_t stopTimeoutUs = scenario == 1
        ? dev.getConfig().flashStretchTimeoutUs : dev.getConfig().bitTimeoutUs;
    // START release + 9 control bits (or 27 read bits) + STOP release.
    fake.stretchClockReleaseAfter(badPec ? 29 : 11, stopTimeoutUs + 1U);
    uint8_t value = 0;
    const Status st = scenario == 1
        ? dev.customWrite(cmd::CUSTOM_FILTER_CO2, 10)
        : scenario == 3 ? dev.setCustomPointer(cmd::CUSTOM_FILTER_CO2)
                        : dev.readStatus(value);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(badPec ? Err::PEC_MISMATCH : Err::NACK),
                            static_cast<uint8_t>(st.code));
    TEST_ASSERT_EQUAL_STRING(badPec ? "PEC mismatch" : "Control byte NACK", st.msg);
    TEST_ASSERT_EQUAL_INT32(badPec ? 0x70 : 0, st.detail);
    // Fake defaults: START 204 us, each bit 210 us, failed STOP 110 us.
    TEST_ASSERT_EQUAL_UINT32(204U + (badPec ? 27U : 9U) * 210U +
                                110U + stopTimeoutUs, fake.elapsedUs());
    TEST_ASSERT_TRUE(fake.masterSclReleased());
    TEST_ASSERT_TRUE(fake.masterSdaReleased());
    TEST_ASSERT_EQUAL_UINT32(1, dev.totalFailures());
    TEST_ASSERT_FALSE(dev.persistentConfigDirty());
  }
}

void test_failed_recover_clears_capabilities_and_sets_offline_from_ready_or_degraded() {
  const uint8_t thresholds[] = {1, 5, 255};
  for (uint8_t threshold : thresholds) {
    for (uint8_t failure = 0; failure < 4; ++failure) {
      FakeE2Transport fake;
      EE871::EE871 dev;
      TEST_ASSERT_TRUE(beginFakeDevice(dev, fake, threshold).ok());
      if (threshold != 1) {
        fake.setDevicePresent(false);
        uint8_t value = 0;
        TEST_ASSERT_FALSE(dev.readStatus(value).ok());
        fake.setDevicePresent(true);
        TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::DEGRADED),
                                static_cast<uint8_t>(dev.state()));
      }
      if (failure == 0) fake.setSubgroup(0x08);
      if (failure == 1) fake.setDevicePresent(false);
      if (failure == 2) fake.setHoldSclLow(true);
      if (failure == 3) fake.corruptNextCustomReadPec(cmd::CUSTOM_OPERATING_MODE_SUPPORT);
      const uint32_t failuresBefore = dev.totalFailures();
      const uint32_t successesBefore = dev.totalSuccess();
      const Status st = dev.recover();
      const Err expected[] = {Err::NOT_SUPPORTED, Err::NACK, Err::BUS_STUCK, Err::PEC_MISMATCH};
      TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(expected[failure]), static_cast<uint8_t>(st.code));
      TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::OFFLINE),
                              static_cast<uint8_t>(dev.state()));
      TEST_ASSERT_EQUAL_UINT32(failuresBefore + 1U, dev.totalFailures());
      TEST_ASSERT_EQUAL_UINT32(successesBefore, dev.totalSuccess());
      TEST_ASSERT_EQUAL_UINT8(failuresBefore + 1U, dev.consecutiveFailures());
      TEST_ASSERT_FALSE(dev.hasSerialNumber());
      TEST_ASSERT_FALSE(dev.hasPartName());
      TEST_ASSERT_FALSE(dev.hasAddressConfig());
      TEST_ASSERT_FALSE(dev.hasGlobalInterval());
      TEST_ASSERT_FALSE(dev.hasSpecificInterval());
      TEST_ASSERT_FALSE(dev.hasFilterConfig());
      TEST_ASSERT_FALSE(dev.hasErrorCode());
      TEST_ASSERT_FALSE(dev.hasLowPowerMode());
      TEST_ASSERT_FALSE(dev.hasE2Priority());
      TEST_ASSERT_FALSE(dev.hasAutoAdjust());
      const SettingsSnapshot snap = dev.getSettings();
      TEST_ASSERT_EQUAL_UINT8(0, snap.operatingFunctions);
      TEST_ASSERT_EQUAL_UINT8(0, snap.operatingModeSupport);
      TEST_ASSERT_EQUAL_UINT8(0, snap.specialFeatures);

      fake.setSubgroup(cmd::SENSOR_SUBGROUP_ID);
      fake.setDevicePresent(true);
      fake.setHoldSclLow(false);
      fake.resetElapsed();
      TEST_ASSERT_TRUE(dev.startAutoAdjust().code == Err::STATE_UNKNOWN);
      TEST_ASSERT_TRUE(dev.resyncPersistentConfig().code == Err::STATE_UNKNOWN);
      TEST_ASSERT_EQUAL_UINT32(0, fake.elapsedUs());
      TEST_ASSERT_EQUAL_UINT32(failuresBefore + 1U, dev.totalFailures());
      TEST_ASSERT_EQUAL_UINT32(successesBefore, dev.totalSuccess());
      uint8_t value = 0;
      fake.setCorruptReadPec(false);
      TEST_ASSERT_TRUE(dev.readStatus(value).ok());
      TEST_ASSERT_TRUE(dev.state() == DriverState::READY);
      TEST_ASSERT_FALSE(dev.capabilitiesKnown());
      TEST_ASSERT_TRUE(dev.recover().ok());
      TEST_ASSERT_TRUE(dev.capabilitiesKnown());
      TEST_ASSERT_TRUE(dev.hasAutoAdjust());
      TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::READY),
                              static_cast<uint8_t>(dev.state()));
    }
  }
}

void test_offline_session_keeps_the_last_error_and_goes_on() {
  FakeE2Transport fake;
  EE871::EE871 dev;
  TEST_ASSERT_TRUE(beginFakeDevice(dev, fake, 1).ok());
  dev.tick(123);
  fake.setCorruptReadPec(true);
  uint8_t value = 0;
  const Status failure = dev.readStatus(value);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::PEC_MISMATCH), static_cast<uint8_t>(failure.code));
  TEST_ASSERT_NOT_EQUAL(0, failure.detail);
  fake.setCorruptReadPec(false);
  TEST_ASSERT_TRUE(dev.busReset().ok());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::OFFLINE), static_cast<uint8_t>(dev.state()));
  dev.tick(456);
  TEST_ASSERT_TRUE(dev.readStatus(value).ok());
  TEST_ASSERT_TRUE(dev.customWrite(cmd::CUSTOM_FILTER_CO2, 10).ok());
  TEST_ASSERT_TRUE(dev.resyncPersistentConfig().ok());
  const SettingsSnapshot snap = dev.getSettings();
  TEST_ASSERT_TRUE(snap.state == DriverState::READY);
  assertSameStatus(failure, snap.lastError);
  TEST_ASSERT_EQUAL_UINT32(123, snap.lastErrorMs);
  TEST_ASSERT_EQUAL_UINT32(456, snap.lastOkMs);
  TEST_ASSERT_EQUAL_UINT32(1, snap.totalFailures);
}

void test_flash_stretch_config_boundaries() {
  const uint32_t invalid[] = {0, 299999, 5000001, UINT32_MAX};
  for (uint32_t timeout : invalid) {
    FakeE2Transport fake;
    Config cfg = fake.makeConfig();
    cfg.flashStretchTimeoutUs = timeout;
    EE871::EE871 dev;
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::INVALID_CONFIG),
                            static_cast<uint8_t>(dev.begin(cfg).code));
    TEST_ASSERT_EQUAL_UINT32(0, fake.elapsedUs());
  }
  const uint32_t valid[] = {300000, 350000, 5000000};
  for (uint32_t timeout : valid) {
    FakeE2Transport fake;
    Config cfg = fake.makeConfig();
    cfg.flashStretchTimeoutUs = timeout;
    EE871::EE871 dev;
    TEST_ASSERT_TRUE(dev.begin(cfg).ok());
  }
}

void test_flash_write_stop_stretches_commit_and_verify() {
  const uint8_t addresses[] = {0, 7};
  const uint32_t stretches[] = {150000, 300000, 350000, 350001};
  for (uint8_t address : addresses) {
    for (uint32_t stretch : stretches) {
      for (uint8_t operation = 0; operation < 2; ++operation) {
        FakeE2Transport fake;
        EE871::EE871 dev;
        Config cfg = fake.makeConfig();
        cfg.deviceAddress = address;
        TEST_ASSERT_TRUE(dev.begin(cfg).ok());
        // Each write uses START + 36 bits + STOP. Interval commits on write two.
        fake.stretchClockReleaseAfter(operation == 1 ? 76 : 38, stretch);
        Status st;
        if (operation == 0) st = dev.customWrite(cmd::CUSTOM_FILTER_CO2, 10);
        if (operation == 1) st = dev.writeMeasurementInterval(300);
        if (stretch <= dev.getConfig().flashStretchTimeoutUs) {
          TEST_ASSERT_TRUE(st.ok());
          TEST_ASSERT_FALSE(dev.persistentConfigDirty());
          TEST_ASSERT_EQUAL_UINT32(0, dev.totalFailures());
          if (operation == 0) TEST_ASSERT_EQUAL_UINT8(10, fake.memory(cmd::CUSTOM_FILTER_CO2));
          if (operation == 1) {
            uint16_t interval = 0;
            TEST_ASSERT_TRUE(dev.readMeasurementInterval(interval).ok());
            TEST_ASSERT_EQUAL_UINT16(300, interval);
          }
        } else {
          TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::TIMEOUT), static_cast<uint8_t>(st.code));
          TEST_ASSERT_EQUAL_INT32(dev.getConfig().flashStretchTimeoutUs, st.detail);
          if (operation == 1) TEST_ASSERT_TRUE(dev.persistentConfigDirty());
          TEST_ASSERT_TRUE(fake.masterSclReleased());
          TEST_ASSERT_TRUE(fake.masterSdaReleased());
        }
      }
    }
  }
}

void test_accepted_interval_low_byte_stop_failure_marks_dirty() {
  const uint8_t addresses[] = {0, 7};
  for (uint8_t address : addresses) {
    FakeE2Transport fake;
    Config cfg = fake.makeConfig();
    cfg.deviceAddress = address;
    EE871::EE871 dev;
    TEST_ASSERT_TRUE(dev.begin(cfg).ok());
    fake.stretchClockReleaseAfter(38, cfg.flashStretchTimeoutUs + 1U);
    const Status st = dev.writeMeasurementInterval(300);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::TIMEOUT),
                           static_cast<uint8_t>(st.code));
    TEST_ASSERT_EQUAL_INT32(cfg.flashStretchTimeoutUs, st.detail);
    assertDirtyWithOriginalError(dev, st);
    TEST_ASSERT_EQUAL_UINT8(0x2C, fake.memory(cmd::CUSTOM_INTERVAL_L));
    TEST_ASSERT_EQUAL_UINT8(0, fake.memory(cmd::CUSTOM_INTERVAL_H));
    TEST_ASSERT_EQUAL_UINT32(1, dev.totalFailures());
    TEST_ASSERT_TRUE(fake.masterSclReleased());
    TEST_ASSERT_TRUE(fake.masterSdaReleased());
  }
}

void test_read_and_pointer_stop_use_ordinary_timeout() {
  const uint8_t addresses[] = {0, 7};
  const uint32_t timeouts[] = {27, 25000};
  const bool operations[] = {false, true};
  for (uint8_t address : addresses) {
    for (uint32_t timeout : timeouts) {
      const uint32_t stretches[] = {
          timeout - timeout % 5U - 5U, timeout, timeout + 1U, 350000U};
      for (uint32_t stretch : stretches) {
        for (bool pointer : operations) {
          FakeE2Transport fake;
          Config cfg = fake.makeConfig();
          cfg.deviceAddress = address;
          cfg.startHoldUs = 100;
          cfg.stopHoldUs = 100;
          cfg.bitTimeoutUs = timeout;
          EE871::EE871 dev;
          TEST_ASSERT_TRUE(dev.begin(cfg).ok());
          fake.setMemory(cmd::CUSTOM_FILTER_CO2, 42);
          fake.resetElapsed();
          // START + 27 read / 36 write bit clocks + STOP.
          fake.stretchClockReleaseAfter(pointer ? 38 : 29, stretch);
          uint8_t value = 0xFF;
          const Status st = pointer ? dev.setCustomPointer(cmd::CUSTOM_FILTER_CO2)
                                    : dev.readStatus(value);
          const uint32_t nominalUs = pointer ? 8170U : 6280U;
          if (stretch <= timeout) {
            TEST_ASSERT_TRUE(st.ok());
            TEST_ASSERT_EQUAL_UINT32(nominalUs + stretch, fake.elapsedUs());
            TEST_ASSERT_EQUAL_UINT32(1, dev.totalSuccess());
            TEST_ASSERT_EQUAL_UINT32(0, dev.totalFailures());
            if (pointer) {
              TEST_ASSERT_TRUE(dev.readControlByte(cmd::MAIN_CUSTOM_PTR, value).ok());
              TEST_ASSERT_EQUAL_UINT8(42, value);
            } else {
              TEST_ASSERT_EQUAL_UINT8(0, value);
            }
          } else {
            TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::TIMEOUT),
                                   static_cast<uint8_t>(st.code));
            TEST_ASSERT_EQUAL_STRING("Clock stretch timeout", st.msg);
            TEST_ASSERT_EQUAL_INT32(timeout, st.detail);
            // An unsuccessful STOP omits both 100 us hold phases.
            TEST_ASSERT_EQUAL_UINT32(nominalUs + timeout - 200U, fake.elapsedUs());
            TEST_ASSERT_EQUAL_UINT32(0, dev.totalSuccess());
            TEST_ASSERT_EQUAL_UINT32(1, dev.totalFailures());
            TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::DEGRADED),
                                   static_cast<uint8_t>(dev.state()));
          }
          TEST_ASSERT_FALSE(dev.persistentConfigDirty());
          TEST_ASSERT_TRUE(fake.masterSclReleased());
          TEST_ASSERT_TRUE(fake.masterSdaReleased());
        }
      }
    }
  }
}

void test_bus_reset_flash_stretch_is_bounded_and_health_neutral() {
  const uint8_t releases[] = {1, 9, 10};
  const uint32_t stretches[] = {300000, 350000, 350001};
  for (uint8_t release : releases) {
    for (uint32_t stretch : stretches) {
      FakeE2Transport fake;
      EE871::EE871 dev;
      TEST_ASSERT_TRUE(beginFakeDevice(dev, fake).ok());
      fake.resetElapsed();
      fake.stretchClockReleaseAfter(release, stretch);
      const Status st = dev.busReset();
      TEST_ASSERT_EQUAL(stretch <= 350000U, st.ok());
      if (!st.ok()) TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::BUS_STUCK), static_cast<uint8_t>(st.code));
      TEST_ASSERT_TRUE(fake.elapsedUs() <= 352000U);
      TEST_ASSERT_EQUAL_UINT32(0, dev.totalFailures());
      TEST_ASSERT_EQUAL_UINT32(0, dev.totalSuccess());
      TEST_ASSERT_TRUE(fake.masterSclReleased());
      TEST_ASSERT_TRUE(fake.masterSdaReleased());
    }
  }
}

void test_flash_budget_does_not_relax_bit_transfer_deadline() {
  FakeE2Transport fake;
  Config cfg = fake.makeConfig();
  cfg.bitTimeoutUs = 25000;
  EE871::EE871 dev;
  TEST_ASSERT_TRUE(dev.begin(cfg).ok());
  fake.stretchClockReleaseAfter(2, 25001);
  uint8_t value = 0;
  const Status st = dev.readStatus(value);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::TIMEOUT), static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_INT32(25000, st.detail);
  TEST_ASSERT_EQUAL_STRING("Clock stretch timeout", st.msg);
  TEST_ASSERT_EQUAL_UINT32(1, dev.totalFailures());
}

static Config retryConfig(FakeE2Transport& fake, uint8_t retries = 3) {
  Config cfg = fake.makeConfig(1);
  cfg.bitTimeoutUs = 25000;
  cfg.startHoldUs = 100;
  cfg.stopHoldUs = 100;
  cfg.readNackRetries = retries;
  return cfg;
}

void test_read_retry_config_rejects_invalid_without_io() {
  const uint8_t invalid[] = {4, 255};
  for (uint8_t retries : invalid) {
    FakeE2Transport fake;
    fake.setHoldSclLow(true);
    EE871::EE871 dev;
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::INVALID_CONFIG),
        static_cast<uint8_t>(dev.begin(retryConfig(fake, retries)).code));
    TEST_ASSERT_EQUAL_UINT32(0, fake.elapsedUs());
    TEST_ASSERT_FALSE(dev.isInitialized());
  }
  TEST_ASSERT_EQUAL_UINT8(0, Config{}.readNackRetries);
  TEST_ASSERT_NULL(Config{}.allowReadRetry);
}

void test_measurement_status_retries_recover_on_each_allowed_attempt() {
  const uint8_t commands[] = {cmd::MAIN_MV3_LO, cmd::MAIN_MV3_HI,
      cmd::MAIN_MV4_LO, cmd::MAIN_MV4_HI, cmd::MAIN_STATUS};
  const uint8_t addresses[] = {0, 7};
  for (uint8_t address : addresses) {
    for (uint8_t mainCommand : commands) {
      for (uint8_t nacks = 1; nacks <= 3; ++nacks) {
        FakeE2Transport fake;
        Config cfg = retryConfig(fake);
        cfg.deviceAddress = address;
        EE871::EE871 dev;
        TEST_ASSERT_TRUE(dev.begin(cfg).ok());
        fake.nackNextReadMainCommand(mainCommand, nacks);
        fake.resetElapsed();
        uint8_t value = 0;
        TEST_ASSERT_TRUE(dev.readControlByte(mainCommand, value).ok());
        const uint8_t control = cmd::makeControlRead(mainCommand, address);
        TEST_ASSERT_EQUAL_UINT32(nacks + 1U, fake.controlCount(control));
        TEST_ASSERT_EQUAL_UINT32(6280U + nacks * (2500U + 1000U), fake.elapsedUs());
        TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::READY),
                               static_cast<uint8_t>(dev.state()));
        TEST_ASSERT_EQUAL_UINT32(1, dev.totalSuccess());
        TEST_ASSERT_EQUAL_UINT32(0, dev.totalFailures());
        const ReadRetryDiagnostics stats = dev.readRetryDiagnostics();
        TEST_ASSERT_EQUAL_UINT32(nacks, stats.controlNacks);
        TEST_ASSERT_EQUAL_UINT32(nacks, stats.retries);
        TEST_ASSERT_EQUAL_UINT32(1, stats.recovered);
        TEST_ASSERT_EQUAL_UINT32(0, stats.exhausted);
        TEST_ASSERT_EQUAL_UINT8(control, stats.lastControlByte);
        TEST_ASSERT_EQUAL_UINT8(nacks, stats.lastRetriesUsed);
        TEST_ASSERT_TRUE(stats.lastError.ok());
        TEST_ASSERT_TRUE(stats.lastRecovered);
        TEST_ASSERT_FALSE(stats.cleanupBlocked);
        TEST_ASSERT_FALSE(stats.retryVetoed);
        TEST_ASSERT_EQUAL_UINT32(stats.controlNacks, dev.getSettings().readRetry.controlNacks);
      }
    }
  }
}

void test_retry_exhaustion_counts_one_health_failure_and_preserves_session() {
  FakeE2Transport fake;
  EE871::EE871 dev;
  TEST_ASSERT_TRUE(dev.begin(retryConfig(fake)).ok());
  fake.nackNextReadMainCommand(cmd::MAIN_STATUS, 4);
  fake.resetElapsed();
  uint8_t value = 0;
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::NACK),
      static_cast<uint8_t>(dev.readStatus(value).code));
  TEST_ASSERT_EQUAL_UINT32(4, fake.controlCount(0x71));
  TEST_ASSERT_EQUAL_UINT32(13000, fake.elapsedUs());
  TEST_ASSERT_EQUAL_UINT32(1, dev.totalFailures());
  TEST_ASSERT_EQUAL_UINT32(0, dev.totalSuccess());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::OFFLINE),
                         static_cast<uint8_t>(dev.state()));
  const ReadRetryDiagnostics stats = dev.readRetryDiagnostics();
  TEST_ASSERT_EQUAL_UINT32(4, stats.controlNacks);
  TEST_ASSERT_EQUAL_UINT32(3, stats.retries);
  TEST_ASSERT_EQUAL_UINT32(1, stats.exhausted);
  TEST_ASSERT_EQUAL_UINT32(0, stats.recovered);
  TEST_ASSERT_EQUAL_UINT8(3, stats.lastRetriesUsed);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::NACK), static_cast<uint8_t>(stats.lastError.code));
  // OFFLINE refuses nothing. The next read is a new one.
  TEST_ASSERT_TRUE(dev.readStatus(value).ok());
  TEST_ASSERT_TRUE(dev.state() == DriverState::READY);
  TEST_ASSERT_EQUAL_UINT32(4, dev.readRetryDiagnostics().controlNacks);
  TEST_ASSERT_TRUE(dev.recover().ok());
  TEST_ASSERT_EQUAL_UINT32(4, dev.readRetryDiagnostics().controlNacks);
  TEST_ASSERT_TRUE(dev.readStatus(value).ok());
  TEST_ASSERT_EQUAL_UINT32(1, dev.readRetryDiagnostics().exhausted);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::NACK),
      static_cast<uint8_t>(dev.readRetryDiagnostics().lastError.code));
  dev.end();
  TEST_ASSERT_EQUAL_UINT32(0, dev.readRetryDiagnostics().controlNacks);
  TEST_ASSERT_EQUAL_UINT8(0, dev.readRetryDiagnostics().lastControlByte);
  TEST_ASSERT_TRUE(dev.begin(retryConfig(fake)).ok());
  TEST_ASSERT_EQUAL_UINT32(0, dev.getSettings().readRetry.retries);
}

void test_disabled_retry_still_counts_nack_and_metadata_keeps_event() {
  FakeE2Transport fake;
  EE871::EE871 dev;
  Config cfg = retryConfig(fake, 0);
  cfg.offlineThreshold = 5;
  TEST_ASSERT_TRUE(dev.begin(cfg).ok());
  fake.nackNextReadMainCommand(cmd::MAIN_STATUS);
  uint8_t value = 0;
  TEST_ASSERT_FALSE(dev.readStatus(value).ok());
  TEST_ASSERT_EQUAL_UINT32(1, fake.controlCount(0x71));
  TEST_ASSERT_EQUAL_UINT32(1, dev.readRetryDiagnostics().controlNacks);
  TEST_ASSERT_EQUAL_UINT32(0, dev.readRetryDiagnostics().retries);
  TEST_ASSERT_EQUAL_UINT32(0, dev.readRetryDiagnostics().exhausted);
  uint8_t fwMain = 0, fwSub = 0;
  TEST_ASSERT_TRUE(dev.readFirmwareVersion(fwMain, fwSub).ok());
  TEST_ASSERT_EQUAL_UINT8(0x71, dev.readRetryDiagnostics().lastControlByte);
  TEST_ASSERT_EQUAL_UINT32(1, dev.readRetryDiagnostics().controlNacks);
}

void test_retry_respects_smaller_configured_limit() {
  for (uint8_t retries = 1; retries <= 2; ++retries) {
    FakeE2Transport fake;
    EE871::EE871 dev;
    TEST_ASSERT_TRUE(dev.begin(retryConfig(fake, retries)).ok());
    fake.nackNextReadMainCommand(cmd::MAIN_STATUS, 4);
    uint8_t value = 0;
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::NACK),
        static_cast<uint8_t>(dev.readStatus(value).code));
    TEST_ASSERT_EQUAL_UINT32(retries + 1U, fake.controlCount(0x71));
    TEST_ASSERT_EQUAL_UINT32(retries, dev.readRetryDiagnostics().retries);
    TEST_ASSERT_EQUAL_UINT32(1, dev.readRetryDiagnostics().exhausted);
    TEST_ASSERT_EQUAL_UINT32(1, dev.totalFailures());
  }
}

void test_retry_stops_on_later_transfer_timeout() {
  FakeE2Transport fake;
  Config cfg = retryConfig(fake);
  cfg.allowReadRetry = [](void* user) {
    auto& bus = *static_cast<FakeE2Transport*>(user);
    // The next frame reaches START, then its first control-byte clock times out.
    bus.stretchClockReleaseAfter(2, 25001);
    return true;
  };
  EE871::EE871 dev;
  TEST_ASSERT_TRUE(dev.begin(cfg).ok());
  fake.nackNextReadMainCommand(cmd::MAIN_STATUS);
  uint8_t value = 0;
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::TIMEOUT),
      static_cast<uint8_t>(dev.readStatus(value).code));
  const auto stats = dev.readRetryDiagnostics();
  TEST_ASSERT_EQUAL_UINT32(1, stats.controlNacks);
  TEST_ASSERT_EQUAL_UINT32(1, stats.retries);
  TEST_ASSERT_EQUAL_UINT32(0, stats.recovered);
  TEST_ASSERT_EQUAL_UINT32(0, stats.exhausted);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::TIMEOUT),
      static_cast<uint8_t>(stats.lastError.code));
  TEST_ASSERT_EQUAL_UINT32(1, dev.totalFailures());
  TEST_ASSERT_TRUE(fake.masterSclReleased());
  TEST_ASSERT_TRUE(fake.masterSdaReleased());
}

void test_retry_never_replays_identity_custom_reads_or_writes() {
  const uint8_t commands[] = {cmd::MAIN_TYPE_LO, cmd::MAIN_TYPE_HI,
      cmd::MAIN_TYPE_SUB, cmd::MAIN_AVAIL_MEAS, cmd::MAIN_CUSTOM_PTR};
  for (uint8_t command : commands) {
    FakeE2Transport fake;
    EE871::EE871 dev;
    TEST_ASSERT_TRUE(dev.begin(retryConfig(fake)).ok());
    const uint8_t control = cmd::makeControlRead(command, 0);
    const uint32_t before = fake.controlCount(control);
    fake.nackNextReadMainCommand(command, 4);
    uint8_t value = 0;
    TEST_ASSERT_FALSE(dev.readControlByte(command, value).ok());
    TEST_ASSERT_EQUAL_UINT32(before + 1, fake.controlCount(control));
    TEST_ASSERT_EQUAL_UINT32(0, dev.readRetryDiagnostics().controlNacks);
    TEST_ASSERT_EQUAL_UINT32(0, dev.readRetryDiagnostics().retries);
  }
  for (uint8_t operation = 0; operation < 3; ++operation) {
    FakeE2Transport fake;
    EE871::EE871 dev;
    TEST_ASSERT_TRUE(dev.begin(retryConfig(fake)).ok());
    const uint32_t pointerBefore = fake.controlCount(0x50);
    if (operation == 0) fake.setDevicePresent(false);
    if (operation == 1) fake.failNextWriteToAddress(cmd::CUSTOM_FILTER_CO2);
    if (operation == 2) fake.nackNextReadMainCommand(cmd::MAIN_CUSTOM_PTR, 4);
    uint8_t value = 0;
    Status st;
    if (operation == 0) st = dev.setCustomPointer(cmd::CUSTOM_FILTER_CO2);
    if (operation == 1) st = dev.customWrite(cmd::CUSTOM_FILTER_CO2, 42);
    if (operation == 2) st = dev.customRead(cmd::CUSTOM_FILTER_CO2, value);
    TEST_ASSERT_FALSE(st.ok());
    TEST_ASSERT_EQUAL_UINT32(operation == 1 ? 1 : 0, fake.controlCount(0x10));
    TEST_ASSERT_EQUAL_UINT32(pointerBefore + (operation == 1 ? 0 : 1), fake.controlCount(0x50));
    TEST_ASSERT_EQUAL_UINT32(0, dev.readRetryDiagnostics().controlNacks);
    TEST_ASSERT_EQUAL_UINT32(0, dev.readRetryDiagnostics().retries);
  }
}

void test_retry_does_not_replay_pec_timeout_or_failed_cleanup() {
  for (uint8_t scenario = 0; scenario < 4; ++scenario) {
    FakeE2Transport fake;
    Config cfg = retryConfig(fake);
    EE871::EE871 dev;
    TEST_ASSERT_TRUE(dev.begin(cfg).ok());
    if (scenario == 0 || scenario == 1) fake.setCorruptReadPec(true);
    if (scenario == 1 || scenario == 3) fake.nackNextReadMainCommand(cmd::MAIN_STATUS);
    if (scenario == 2) fake.stretchClockReleaseAfter(2, cfg.bitTimeoutUs + 1U);
    if (scenario == 3) fake.stretchClockReleaseAfter(11, cfg.bitTimeoutUs + 1U);
    uint8_t value = 0;
    const Status st = dev.readStatus(value);
    const Err expected[] = {Err::PEC_MISMATCH, Err::PEC_MISMATCH, Err::TIMEOUT, Err::NACK};
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(expected[scenario]), static_cast<uint8_t>(st.code));
    const ReadRetryDiagnostics stats = dev.readRetryDiagnostics();
    TEST_ASSERT_EQUAL_UINT32(scenario == 1 ? 1 : 0, stats.retries);
    TEST_ASSERT_EQUAL_UINT32(scenario == 1 || scenario == 3 ? 1 : 0, stats.controlNacks);
    TEST_ASSERT_EQUAL_UINT32(0, stats.recovered);
    TEST_ASSERT_EQUAL_UINT32(0, stats.exhausted);
    TEST_ASSERT_EQUAL_UINT32(1, dev.totalFailures());
    TEST_ASSERT_TRUE(fake.masterSclReleased());
    TEST_ASSERT_TRUE(fake.masterSdaReleased());
    if (scenario == 1) TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::PEC_MISMATCH), static_cast<uint8_t>(stats.lastError.code));
    if (scenario == 3) {
      TEST_ASSERT_TRUE(stats.cleanupBlocked);
      TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::TIMEOUT), static_cast<uint8_t>(stats.lastCleanupError.code));
      TEST_ASSERT_EQUAL_INT32(cfg.bitTimeoutUs, stats.lastCleanupError.detail);
      TEST_ASSERT_EQUAL_UINT32(1, fake.controlCount(0x71));
    }
  }
}

void test_retry_guard_vetoes_before_and_after_pause() {
  const uint8_t vetoCalls[] = {1, 2, 3};
  for (uint8_t vetoCall : vetoCalls) {
    FakeE2Transport fake;
    Config cfg = retryConfig(fake);
    cfg.allowReadRetry = [](void* user) {
      return static_cast<FakeE2Transport*>(user)->allowReadRetry();
    };
    fake.vetoReadRetryOnCall(vetoCall);
    EE871::EE871 dev;
    TEST_ASSERT_TRUE(dev.begin(cfg).ok());
    fake.nackNextReadMainCommand(cmd::MAIN_STATUS, 4);
    fake.resetElapsed();
    uint8_t value = 0;
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::NACK), static_cast<uint8_t>(dev.readStatus(value).code));
    TEST_ASSERT_EQUAL_UINT32(vetoCall == 1 ? 2500 : 3500, fake.elapsedUs());
    TEST_ASSERT_EQUAL_UINT32(1, fake.controlCount(0x71));
    const ReadRetryDiagnostics stats = dev.readRetryDiagnostics();
    TEST_ASSERT_TRUE(stats.retryVetoed);
    TEST_ASSERT_FALSE(stats.cleanupBlocked);
    TEST_ASSERT_EQUAL_UINT32(0, stats.retries);
    TEST_ASSERT_EQUAL_UINT8(0, stats.lastRetriesUsed);
    TEST_ASSERT_EQUAL_UINT32(0, stats.exhausted);
  }
}

void test_retry_rechecks_idle_after_pause() {
  FakeE2Transport fake;
  Config cfg = retryConfig(fake);
  cfg.allowReadRetry = [](void* user) {
    auto& bus = *static_cast<FakeE2Transport*>(user);
    (void)bus.allowReadRetry();
    if (bus.retryGuardCalls() == 2U) bus.setHoldSclLow(true);
    return true;
  };
  EE871::EE871 dev;
  TEST_ASSERT_TRUE(dev.begin(cfg).ok());
  fake.nackNextReadMainCommand(cmd::MAIN_STATUS);
  uint8_t value = 0;
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::NACK), static_cast<uint8_t>(dev.readStatus(value).code));
  const auto stats = dev.readRetryDiagnostics();
  TEST_ASSERT_TRUE(stats.cleanupBlocked);
  TEST_ASSERT_FALSE(stats.retryVetoed);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::BUS_STUCK), static_cast<uint8_t>(stats.lastCleanupError.code));
  TEST_ASSERT_EQUAL_UINT32(0, stats.retries);
  TEST_ASSERT_EQUAL_UINT32(1, fake.controlCount(0x71));
}

void test_high_byte_retry_preserves_latch_and_sticky_low_event() {
  const bool modes[] = {false, true};
  for (bool average : modes) {
    FakeE2Transport fake;
    Config cfg = retryConfig(fake);
    cfg.allowReadRetry = [](void* user) {
      auto& bus = *static_cast<FakeE2Transport*>(user);
      bus.setMv3(0xABCD);
      bus.setMv4(0xABCD);
      return true;
    };
    EE871::EE871 dev;
    TEST_ASSERT_TRUE(dev.begin(cfg).ok());
    fake.setMv3(0x1234);
    fake.setMv4(0x1234);
    const uint8_t low = average ? cmd::MAIN_MV4_LO : cmd::MAIN_MV3_LO;
    const uint8_t high = average ? cmd::MAIN_MV4_HI : cmd::MAIN_MV3_HI;
    fake.nackNextReadMainCommand(high, 3);
    uint16_t ppm = 0;
    TEST_ASSERT_TRUE((average ? dev.readCo2Average(ppm) : dev.readCo2Fast(ppm)).ok());
    TEST_ASSERT_EQUAL_UINT16(0x1234, ppm);
    TEST_ASSERT_EQUAL_UINT32(1, fake.controlCount(cmd::makeControlRead(low, 0)));
    TEST_ASSERT_EQUAL_UINT32(4, fake.controlCount(cmd::makeControlRead(high, 0)));
    TEST_ASSERT_EQUAL_UINT8(cmd::makeControlRead(high, 0), dev.readRetryDiagnostics().lastControlByte);
    uint8_t status = 0;
    TEST_ASSERT_TRUE(dev.readStatus(status).ok());
    TEST_ASSERT_EQUAL_UINT8(cmd::makeControlRead(high, 0), dev.readRetryDiagnostics().lastControlByte);
    fake.nackNextReadMainCommand(low, 1);
    TEST_ASSERT_TRUE((average ? dev.readCo2Average(ppm) : dev.readCo2Fast(ppm)).ok());
    TEST_ASSERT_EQUAL_UINT8(cmd::makeControlRead(low, 0), dev.readRetryDiagnostics().lastControlByte);
    TEST_ASSERT_TRUE(dev.readRetryDiagnostics().lastRecovered);
    TEST_ASSERT_EQUAL_UINT8(1, dev.readRetryDiagnostics().lastRetriesUsed);
    TEST_ASSERT_EQUAL_UINT32(2, dev.readRetryDiagnostics().recovered);
  }
}

static Status callEvidenceMutation(EE871::EE871& dev, uint8_t operation,
                                  const uint8_t* partName) {
  switch (operation) {
    case 0: return dev.customWrite(0xFD, 0x5A);
    case 1: return dev.writeMeasurementInterval(700);
    case 2: return dev.writePartName(partName);
    case 3: return dev.writeBusAddress(3);
    case 4: return dev.writeCo2IntervalFactor(-2);
    case 5: return dev.writeCo2Filter(42);
    case 6: return dev.writeOperatingMode(3);
    case 7: return dev.startAutoAdjust();
    case 8: return dev.writeCo2Offset(-321);
    default: return dev.writeCo2Gain(0x1234);
  }
}

static constexpr PersistentOperation EVIDENCE_OPERATIONS[] = {
    PersistentOperation::CUSTOM_WRITE, PersistentOperation::MEASUREMENT_INTERVAL,
    PersistentOperation::PART_NAME, PersistentOperation::BUS_ADDRESS,
    PersistentOperation::CO2_INTERVAL_FACTOR, PersistentOperation::CO2_FILTER,
    PersistentOperation::OPERATING_MODE, PersistentOperation::AUTO_ADJUST,
    PersistentOperation::CO2_OFFSET, PersistentOperation::CO2_GAIN};
static constexpr uint8_t EVIDENCE_ADDRESSES[] = {
    0xFD, cmd::CUSTOM_INTERVAL_L, cmd::CUSTOM_PART_NAME_START, cmd::CUSTOM_BUS_ADDRESS,
    cmd::CUSTOM_CO2_INTERVAL_FACTOR, cmd::CUSTOM_FILTER_CO2, cmd::CUSTOM_OPERATING_MODE,
    cmd::CUSTOM_AUTO_ADJUST, cmd::CUSTOM_CO2_OFFSET_L, cmd::CUSTOM_CO2_GAIN_L};
static constexpr uint8_t EVIDENCE_LENGTHS[] = {1, 2, 16, 1, 1, 1, 1, 1, 2, 2};
static constexpr uint16_t EVIDENCE_MASKS[] = {1, 3, 0xFFFF, 1, 1, 1, 1, 1, 3, 3};
static constexpr uint8_t EVIDENCE_PART_NAME[16] = {
    'E', 'E', '8', '7', '1', '-', 'E', '2', 0, 0, 0, 0, 0, 0, 0x80, 0xFF};

void test_persistent_operation_success_preserves_outer_api_and_all_requested_bytes() {
  static_assert(PersistentOperationResult::CAPACITY == cmd::CUSTOM_PART_NAME_LEN);
  for (uint8_t operation = 0; operation < 10; ++operation) {
    FakeE2Transport fake;
    fake.setDeviceAddress(0);
    EE871::EE871 dev;
    TEST_ASSERT_TRUE(beginFakeDevice(dev, fake).ok());
    const Status st = callEvidenceMutation(dev, operation, EVIDENCE_PART_NAME);
    TEST_ASSERT_TRUE(st.ok());
    assertPersistentOperation(dev, EVIDENCE_OPERATIONS[operation], EVIDENCE_ADDRESSES[operation],
                              EVIDENCE_LENGTHS[operation], st);
    const PersistentOperationResult evidence = dev.getLastPersistentOperation();
    TEST_ASSERT_EQUAL_HEX16(EVIDENCE_MASKS[operation], evidence.requestedValidMask);
    TEST_ASSERT_EQUAL_HEX16(EVIDENCE_MASKS[operation], evidence.attemptedMask);
    TEST_ASSERT_EQUAL_HEX16(EVIDENCE_MASKS[operation], evidence.possibleEffectMask);
    TEST_ASSERT_EQUAL_HEX16(EVIDENCE_MASKS[operation], evidence.acknowledgedMask);
    TEST_ASSERT_EQUAL_HEX16(EVIDENCE_MASKS[operation], evidence.observedValidMask);
    TEST_ASSERT_EQUAL_HEX16(EVIDENCE_MASKS[operation], evidence.matchedMask);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(PersistentEffect::VERIFIED),
                            static_cast<uint8_t>(evidence.effect()));
    for (uint8_t i = 0; i < evidence.length; ++i) {
      TEST_ASSERT_EQUAL_UINT8(fake.memory(evidence.startAddress + i), evidence.requested[i]);
      TEST_ASSERT_EQUAL_UINT8(evidence.requested[i], evidence.observed[i]);
    }
    if (operation == 2) {
      TEST_ASSERT_EQUAL_UINT8_ARRAY(EVIDENCE_PART_NAME, evidence.requested, 16);
    }
    // Stored-address readback does not change the application's active session.
    TEST_ASSERT_EQUAL_UINT8(0, dev.getConfig().deviceAddress);
    TEST_ASSERT_FALSE(dev.persistentConfigDirty());
  }
}

void test_persistent_operation_guards_record_no_effect_and_replace_stale_evidence() {
  for (uint8_t operation = 0; operation < 10; ++operation) {
    EE871::EE871 dev;
    const Status st = callEvidenceMutation(dev, operation, EVIDENCE_PART_NAME);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::NOT_INITIALIZED),
                            static_cast<uint8_t>(st.code));
    assertPersistentOperation(dev, EVIDENCE_OPERATIONS[operation], EVIDENCE_ADDRESSES[operation],
                              EVIDENCE_LENGTHS[operation], st);
    const PersistentOperationResult evidence = dev.getLastPersistentOperation();
    TEST_ASSERT_EQUAL_HEX16(operation == 2 ? 0 : EVIDENCE_MASKS[operation], evidence.requestedValidMask);
    TEST_ASSERT_EQUAL_HEX16(0, evidence.attemptedMask);
    TEST_ASSERT_EQUAL_HEX16(0, evidence.possibleEffectMask);
    TEST_ASSERT_EQUAL_HEX16(0, evidence.acknowledgedMask);
    TEST_ASSERT_EQUAL_HEX16(0, evidence.observedValidMask);
    TEST_ASSERT_EQUAL_HEX16(0, evidence.matchedMask);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(PersistentEffect::NONE),
                            static_cast<uint8_t>(evidence.effect()));
    TEST_ASSERT_FALSE(dev.persistentConfigDirty());
  }
  for (uint8_t guard = 0; guard < 4; ++guard) {
    FakeE2Transport fake;
    EE871::EE871 dev;
    TEST_ASSERT_TRUE(beginFakeDevice(dev, fake).ok());
    TEST_ASSERT_TRUE(dev.writeCo2Filter(42).ok());
    const uint32_t elapsed = fake.elapsedUs();
    const uint32_t successes = dev.totalSuccess();
    const Status st = guard == 0 ? dev.writeMeasurementInterval(149)
                    : guard == 1 ? dev.writeBusAddress(8)
                    : guard == 2 ? dev.writeOperatingMode(4)
                                 : dev.writePartName(nullptr);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(guard == 3 ? Err::INVALID_PARAM : Err::OUT_OF_RANGE),
                            static_cast<uint8_t>(st.code));
    const uint8_t operation = guard == 0 ? 1 : guard == 1 ? 3 : guard == 2 ? 6 : 2;
    assertPersistentOperation(dev, EVIDENCE_OPERATIONS[operation], EVIDENCE_ADDRESSES[operation],
                              EVIDENCE_LENGTHS[operation], st);
    const PersistentOperationResult evidence = dev.getLastPersistentOperation();
    TEST_ASSERT_EQUAL_HEX16(guard == 3 ? 0 : EVIDENCE_MASKS[operation], evidence.requestedValidMask);
    TEST_ASSERT_EQUAL_HEX16(0, evidence.attemptedMask);
    TEST_ASSERT_EQUAL_HEX16(0, evidence.possibleEffectMask);
    TEST_ASSERT_EQUAL_HEX16(0, evidence.acknowledgedMask);
    TEST_ASSERT_EQUAL_HEX16(0, evidence.observedValidMask);
    TEST_ASSERT_EQUAL_HEX16(0, evidence.matchedMask);
    TEST_ASSERT_EQUAL_UINT32(elapsed, fake.elapsedUs());
    TEST_ASSERT_EQUAL_UINT32(successes, dev.totalSuccess());
    TEST_ASSERT_EQUAL_UINT32(0, dev.totalFailures());
    TEST_ASSERT_FALSE(dev.persistentConfigDirty());
  }
}

void test_persistent_operation_capability_guards_never_attempt_mutation() {
  for (uint8_t operation = 1; operation < 10; ++operation) {
    FakeE2Transport fake;
    fake.setMemory(cmd::CUSTOM_OPERATING_FUNCTIONS, 0);
    fake.setMemory(cmd::CUSTOM_OPERATING_MODE_SUPPORT, 0);
    fake.setMemory(cmd::CUSTOM_SPECIAL_FEATURES, 0);
    fake.setMemory(cmd::CUSTOM_ADJUSTMENT_SUPPORT, 0);
    EE871::EE871 dev;
    TEST_ASSERT_TRUE(beginFakeDevice(dev, fake).ok());
    const uint32_t elapsed = fake.elapsedUs();
    const Status st = callEvidenceMutation(dev, operation, EVIDENCE_PART_NAME);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::NOT_SUPPORTED), static_cast<uint8_t>(st.code));
    assertPersistentOperation(dev, EVIDENCE_OPERATIONS[operation], EVIDENCE_ADDRESSES[operation],
                              EVIDENCE_LENGTHS[operation], st);
    const PersistentOperationResult evidence = dev.getLastPersistentOperation();
    TEST_ASSERT_EQUAL_HEX16(operation == 2 ? 0 : EVIDENCE_MASKS[operation], evidence.requestedValidMask);
    TEST_ASSERT_EQUAL_HEX16(0, evidence.attemptedMask);
    TEST_ASSERT_EQUAL_HEX16(0, evidence.possibleEffectMask);
    TEST_ASSERT_EQUAL_HEX16(0, evidence.observedValidMask);
    TEST_ASSERT_EQUAL_UINT32(0, fake.controlCount(0x10));
    TEST_ASSERT_EQUAL_UINT32(0, dev.totalFailures());
    TEST_ASSERT_FALSE(dev.persistentConfigDirty());
    // Calibration support is intentionally queried on demand; cached guards are bus-silent.
    if (operation < 8) TEST_ASSERT_EQUAL_UINT32(elapsed, fake.elapsedUs());
  }
}

void test_persistent_operation_partial_pairs_and_names_keep_outer_progress() {
  for (uint8_t operation : {uint8_t{8}, uint8_t{9}}) {
    FakeE2Transport fake;
    EE871::EE871 dev;
    TEST_ASSERT_TRUE(beginFakeDevice(dev, fake).ok());
    fake.failNextWriteToAddress(EVIDENCE_ADDRESSES[operation] + 1);
    const Status st = callEvidenceMutation(dev, operation, EVIDENCE_PART_NAME);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::NACK), static_cast<uint8_t>(st.code));
    assertPersistentOperation(dev, EVIDENCE_OPERATIONS[operation], EVIDENCE_ADDRESSES[operation], 2, st);
    const PersistentOperationResult evidence = dev.getLastPersistentOperation();
    TEST_ASSERT_EQUAL_HEX16(3, evidence.requestedValidMask);
    TEST_ASSERT_EQUAL_HEX16(3, evidence.attemptedMask);
    TEST_ASSERT_EQUAL_HEX16(1, evidence.possibleEffectMask);
    TEST_ASSERT_EQUAL_HEX16(1, evidence.acknowledgedMask);
    TEST_ASSERT_EQUAL_HEX16(1, evidence.observedValidMask);
    TEST_ASSERT_EQUAL_HEX16(1, evidence.matchedMask);
    TEST_ASSERT_EQUAL_UINT8(operation == 8 ? 0xBF : 0x34, evidence.requested[0]);
    TEST_ASSERT_EQUAL_UINT8(operation == 8 ? 0xFE : 0x12, evidence.requested[1]);
    TEST_ASSERT_EQUAL_UINT8(evidence.requested[0], evidence.observed[0]);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(PersistentEffect::POSSIBLE),
                            static_cast<uint8_t>(evidence.effect()));
    assertDirtyWithOriginalError(dev, st);
  }
  const uint8_t failureOffsets[] = {0, 1, 8, 15};
  const uint16_t prefixMasks[] = {0, 1, 0xFF, 0x7FFF};
  const uint16_t attemptedMasks[] = {1, 3, 0x1FF, 0xFFFF};
  for (uint8_t scenario = 0; scenario < 4; ++scenario) {
    FakeE2Transport fake;
    EE871::EE871 dev;
    TEST_ASSERT_TRUE(beginFakeDevice(dev, fake).ok());
    fake.failNextWriteToAddress(cmd::CUSTOM_PART_NAME_START + failureOffsets[scenario]);
    const Status st = dev.writePartName(EVIDENCE_PART_NAME);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::NACK), static_cast<uint8_t>(st.code));
    assertPersistentOperation(dev, PersistentOperation::PART_NAME, cmd::CUSTOM_PART_NAME_START, 16, st);
    const PersistentOperationResult evidence = dev.getLastPersistentOperation();
    TEST_ASSERT_EQUAL_UINT8_ARRAY(EVIDENCE_PART_NAME, evidence.requested, 16);
    TEST_ASSERT_EQUAL_HEX16(0xFFFF, evidence.requestedValidMask);
    TEST_ASSERT_EQUAL_HEX16(attemptedMasks[scenario], evidence.attemptedMask);
    TEST_ASSERT_EQUAL_HEX16(prefixMasks[scenario], evidence.possibleEffectMask);
    TEST_ASSERT_EQUAL_HEX16(prefixMasks[scenario], evidence.acknowledgedMask);
    TEST_ASSERT_EQUAL_HEX16(prefixMasks[scenario], evidence.observedValidMask);
    TEST_ASSERT_EQUAL_HEX16(prefixMasks[scenario], evidence.matchedMask);
    if (failureOffsets[scenario] != 0) {
      TEST_ASSERT_EQUAL_UINT8_ARRAY(EVIDENCE_PART_NAME, evidence.observed, failureOffsets[scenario]);
      assertDirtyWithOriginalError(dev, st);
    } else {
      TEST_ASSERT_FALSE(dev.persistentConfigDirty());
    }
    TEST_ASSERT_EQUAL_UINT32(failureOffsets[scenario] + 1U, fake.controlCount(0x10));
  }
}

void test_persistent_operation_interval_readback_keeps_validated_byte_evidence() {
  for (uint8_t fault = 0; fault < 3; ++fault) {
    FakeE2Transport fake;
    EE871::EE871 dev;
    TEST_ASSERT_TRUE(beginFakeDevice(dev, fake).ok());
    if (fault == 0) fake.dropNextWriteCommitToAddress(cmd::CUSTOM_INTERVAL_H);
    if (fault == 1) fake.corruptReadPecAfterNextWrite(cmd::CUSTOM_INTERVAL_L);
    if (fault == 2) fake.corruptNextCustomReadPec(0xC7, 1); // Fail after confirming the low byte.
    const Status st = dev.writeMeasurementInterval(700);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(fault == 0 ? Err::E2_ERROR : Err::PEC_MISMATCH),
                            static_cast<uint8_t>(st.code));
    assertPersistentOperation(dev, PersistentOperation::MEASUREMENT_INTERVAL, cmd::CUSTOM_INTERVAL_L, 2, st);
    const PersistentOperationResult evidence = dev.getLastPersistentOperation();
    TEST_ASSERT_EQUAL_HEX16(3, evidence.requestedValidMask);
    TEST_ASSERT_EQUAL_HEX16(3, evidence.attemptedMask);
    TEST_ASSERT_EQUAL_HEX16(3, evidence.possibleEffectMask);
    TEST_ASSERT_EQUAL_HEX16(3, evidence.acknowledgedMask);
    TEST_ASSERT_EQUAL_HEX16(fault == 0 ? 3 : fault == 1 ? 0 : 1, evidence.observedValidMask);
    TEST_ASSERT_EQUAL_HEX16(fault == 1 ? 0 : 1, evidence.matchedMask);
    TEST_ASSERT_EQUAL_UINT8(0xBC, evidence.requested[0]);
    TEST_ASSERT_EQUAL_UINT8(0x02, evidence.requested[1]);
    if (fault != 1) TEST_ASSERT_EQUAL_UINT8(0xBC, evidence.observed[0]);
    if (fault == 0) {
      TEST_ASSERT_EQUAL_UINT8(0, evidence.observed[1]);
      TEST_ASSERT_EQUAL_INT32(188, st.detail);
    }
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(PersistentEffect::ACKNOWLEDGED),
                            static_cast<uint8_t>(evidence.effect()));
    assertDirtyWithOriginalError(dev, st);
  }
}

void test_persistent_operation_raw_interval_retains_outer_request_and_complement_validity() {
  for (uint8_t byte = 0; byte < 2; ++byte) {
    for (bool failComplement : {false, true}) {
      FakeE2Transport fake;
      EE871::EE871 dev;
      TEST_ASSERT_TRUE(beginFakeDevice(dev, fake).ok());
      if (failComplement) fake.nackNextReadMainCommand(cmd::MAIN_CUSTOM_PTR);
      const uint8_t address = byte == 0 ? cmd::CUSTOM_INTERVAL_L : cmd::CUSTOM_INTERVAL_H;
      const uint8_t value = byte == 0 ? 0xBC : 0x02;
      const Status st = dev.customWrite(address, value);
      TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(failComplement ? Err::NACK : Err::OK),
                              static_cast<uint8_t>(st.code));
      assertPersistentOperation(dev, PersistentOperation::CUSTOM_WRITE, cmd::CUSTOM_INTERVAL_L, 2, st);
      const PersistentOperationResult evidence = dev.getLastPersistentOperation();
      TEST_ASSERT_EQUAL_UINT8(value, evidence.requested[byte]);
      TEST_ASSERT_EQUAL_HEX16(failComplement ? (byte == 0 ? 1 : 2) : 3, evidence.requestedValidMask);
      TEST_ASSERT_EQUAL_HEX16(failComplement ? 0 : 3, evidence.attemptedMask);
      TEST_ASSERT_EQUAL_HEX16(failComplement ? 0 : 3, evidence.possibleEffectMask);
      TEST_ASSERT_EQUAL_HEX16(failComplement ? 0 : 3, evidence.acknowledgedMask);
      TEST_ASSERT_EQUAL_HEX16(failComplement ? 0 : 3, evidence.observedValidMask);
      TEST_ASSERT_EQUAL_HEX16(failComplement ? 0 : 3, evidence.matchedMask);
      TEST_ASSERT_EQUAL_UINT32(failComplement ? 0 : 2, fake.controlCount(0x10));
      TEST_ASSERT_FALSE(dev.persistentConfigDirty());
    }
  }
}

void test_persistent_operation_diagnostic_is_bus_silent_and_health_neutral_in_every_state() {
  for (uint8_t scenario = 0; scenario < 4; ++scenario) {
    FakeE2Transport fake;
    EE871::EE871 dev;
    if (scenario != 0) {
      Config cfg = fake.makeConfig(scenario == 3 ? 1 : 5);
      cfg.readNackRetries = 1;
      TEST_ASSERT_TRUE(dev.begin(cfg).ok());
      dev.tick(1234);
      fake.nackNextReadMainCommand(cmd::MAIN_STATUS);
      uint8_t status = 0;
      TEST_ASSERT_TRUE(dev.readStatus(status).ok());
      TEST_ASSERT_TRUE(dev.writeCo2Filter(42).ok());
      if (scenario >= 2) {
        fake.setDevicePresent(false);
        TEST_ASSERT_FALSE(dev.writeCo2Filter(43).ok());
      }
    }
    const DriverState expectedStates[] = {
        DriverState::UNINIT, DriverState::READY, DriverState::DEGRADED, DriverState::OFFLINE};
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(expectedStates[scenario]),
                            static_cast<uint8_t>(dev.state()));
    const SettingsSnapshot before = dev.getSettings();
    const uint32_t elapsed = fake.elapsedUs();
    const PersistentOperationResult evidence = dev.getLastPersistentOperation();
    for (uint8_t repeat = 0; repeat < 3; ++repeat) {
      assertSamePersistentOperation(evidence, dev.getLastPersistentOperation());
    }
    // A returned copy is caller-owned; changing it cannot rewrite the cache.
    PersistentOperationResult edited = dev.getLastPersistentOperation();
    edited.requested[0] = static_cast<uint8_t>(edited.requested[0] ^ 0xFF);
    edited.result = Status::Error(Err::INVALID_PARAM, "caller copy");
    edited.possibleEffectMask = 1;
    edited.length = 0xFF;
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(PersistentEffect::POSSIBLE),
                            static_cast<uint8_t>(edited.effect()));
    edited.length = 0;
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(PersistentEffect::POSSIBLE),
                            static_cast<uint8_t>(edited.effect()));
    assertSamePersistentOperation(evidence, dev.getLastPersistentOperation());
    const SettingsSnapshot after = dev.getSettings();
    TEST_ASSERT_EQUAL_UINT32(elapsed, fake.elapsedUs());
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(before.state), static_cast<uint8_t>(after.state));
    TEST_ASSERT_EQUAL(before.initialized, after.initialized);
    TEST_ASSERT_EQUAL_UINT32(before.nowMs, after.nowMs);
    TEST_ASSERT_EQUAL_UINT32(before.lastOkMs, after.lastOkMs);
    TEST_ASSERT_EQUAL_UINT32(before.lastErrorMs, after.lastErrorMs);
    TEST_ASSERT_EQUAL_UINT8(before.consecutiveFailures, after.consecutiveFailures);
    TEST_ASSERT_EQUAL_UINT32(before.totalSuccess, after.totalSuccess);
    TEST_ASSERT_EQUAL_UINT32(before.totalFailures, after.totalFailures);
    assertSameStatus(before.lastError, after.lastError);
    TEST_ASSERT_EQUAL(before.persistentConfigDirty, after.persistentConfigDirty);
    assertSameStatus(before.persistentConfigDirtyError, after.persistentConfigDirtyError);
    TEST_ASSERT_EQUAL_UINT32(before.readRetry.controlNacks, after.readRetry.controlNacks);
    TEST_ASSERT_EQUAL_UINT32(before.readRetry.retries, after.readRetry.retries);
    TEST_ASSERT_EQUAL_UINT32(before.readRetry.recovered, after.readRetry.recovered);
    TEST_ASSERT_EQUAL_UINT32(before.readRetry.exhausted, after.readRetry.exhausted);
    TEST_ASSERT_EQUAL_UINT8(before.readRetry.lastControlByte, after.readRetry.lastControlByte);
    TEST_ASSERT_EQUAL_UINT8(before.readRetry.lastRetriesUsed, after.readRetry.lastRetriesUsed);
    TEST_ASSERT_EQUAL(before.readRetry.cleanupBlocked, after.readRetry.cleanupBlocked);
    TEST_ASSERT_EQUAL(before.readRetry.retryVetoed, after.readRetry.retryVetoed);
    TEST_ASSERT_EQUAL(before.readRetry.lastRecovered, after.readRetry.lastRecovered);
    assertSameStatus(before.readRetry.lastError, after.readRetry.lastError);
    assertSameStatus(before.readRetry.lastCleanupError, after.readRetry.lastCleanupError);
    if (scenario == 0) {
      TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(PersistentOperation::NONE),
                              static_cast<uint8_t>(evidence.operation));
      TEST_ASSERT_EQUAL_UINT8(0, evidence.length);
      TEST_ASSERT_EQUAL_HEX16(0, evidence.requestedValidMask);
      TEST_ASSERT_EQUAL_HEX16(0, evidence.attemptedMask);
      TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(PersistentEffect::NONE),
                              static_cast<uint8_t>(evidence.effect()));
    }
  }
}

static Status callSinglePersistentWrite(EE871::EE871& dev, uint8_t operation) {
  switch (operation) {
    case 0: return dev.writeCo2Filter(42);
    case 1: return dev.writeOperatingMode(1);
    case 2: return dev.writeBusAddress(3);
    default: return dev.customWrite(0xFD, 0x5A);
  }
}

void test_single_persistent_write_failures_retain_uncertainty() {
  const uint8_t targets[] = {
      cmd::CUSTOM_FILTER_CO2, cmd::CUSTOM_OPERATING_MODE, cmd::CUSTOM_BUS_ADDRESS, 0xFD};
  const uint8_t values[] = {42, 1, 3, 0x5A};
  const PersistentOperation operations[] = {
      PersistentOperation::CO2_FILTER, PersistentOperation::OPERATING_MODE,
      PersistentOperation::BUS_ADDRESS, PersistentOperation::CUSTOM_WRITE};
  for (uint8_t operation = 0; operation < 4; ++operation) {
    for (uint8_t fault = 0; fault < 6; ++fault) {
      FakeE2Transport fake;
      fake.setDeviceAddress(0);
      Config cfg = fake.makeConfig();
      EE871::EE871 dev;
      TEST_ASSERT_TRUE(dev.begin(cfg).ok());
      // The address write looks first: a custom read of two passes (134 clocks) and a NACK (11).
      const uint8_t before = operation == 2 ? 145 : 0;
      if (fault == 0) fake.dropNextWriteCommitToAddress(targets[operation]);
      if (fault == 1) fake.corruptReadPecAfterNextWrite(targets[operation]);
      if (fault == 2) fake.stretchClockReleaseAfter(before + 38, cfg.flashStretchTimeoutUs + 1U);
      if (fault == 3) fake.stretchClockReleaseAfter(before + 37, cfg.bitTimeoutUs + 1U);
      if (fault == 4) fake.stretchClockReleaseAfter(before + 32, cfg.bitTimeoutUs + 1U);
      // Write frame (38 clocks), pointer frame (38), then read frame STOP (29).
      if (fault == 5) fake.stretchClockReleaseAfter(before + 105, cfg.bitTimeoutUs + 1U);
      const uint32_t failuresBefore = dev.totalFailures();
      const Status st = callSinglePersistentWrite(dev, operation);
      const Err expected = fault == 0 ? Err::E2_ERROR
                           : fault == 1 ? Err::PEC_MISMATCH : Err::TIMEOUT;
      TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(expected), static_cast<uint8_t>(st.code));
      assertDirtyWithOriginalError(dev, st);
      assertPersistentOperation(dev, operations[operation], targets[operation], 1, st);
      const PersistentOperationResult evidence = dev.getLastPersistentOperation();
      TEST_ASSERT_EQUAL_UINT8(values[operation], evidence.requested[0]);
      TEST_ASSERT_EQUAL_HEX16(1, evidence.requestedValidMask);
      TEST_ASSERT_EQUAL_HEX16(1, evidence.attemptedMask);
      TEST_ASSERT_EQUAL_HEX16(1, evidence.possibleEffectMask);
      TEST_ASSERT_EQUAL_HEX16(fault <= 2 || fault == 5 ? 1 : 0, evidence.acknowledgedMask);
      TEST_ASSERT_EQUAL_HEX16(fault == 0 ? 1 : 0, evidence.observedValidMask);
      TEST_ASSERT_EQUAL_HEX16(0, evidence.matchedMask);
      if (fault == 0) TEST_ASSERT_EQUAL_UINT8(0, evidence.observed[0]);
      TEST_ASSERT_EQUAL_UINT8(
          static_cast<uint8_t>(fault <= 2 || fault == 5 ? PersistentEffect::ACKNOWLEDGED
                                          : PersistentEffect::POSSIBLE),
          static_cast<uint8_t>(evidence.effect()));
      TEST_ASSERT_EQUAL_UINT32(failuresBefore + (fault == 0 ? 0U : 1U), dev.totalFailures());
      TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(fault == 0 ? DriverState::READY
                                                                           : DriverState::DEGRADED),
                              static_cast<uint8_t>(dev.state()));
      TEST_ASSERT_TRUE(fake.masterSclReleased());
      TEST_ASSERT_TRUE(fake.masterSdaReleased());
      if (fault == 1 || fault == 2) {
        TEST_ASSERT_EQUAL_UINT8(values[operation], fake.memory(targets[operation]));
      }
    }
  }
}

void test_single_persistent_write_success_and_definite_rejection_stay_clean() {
  const uint8_t targets[] = {
      cmd::CUSTOM_FILTER_CO2, cmd::CUSTOM_OPERATING_MODE, cmd::CUSTOM_BUS_ADDRESS, 0xFD};
  const uint8_t values[] = {42, 1, 3, 0x5A};
  const PersistentOperation operations[] = {
      PersistentOperation::CO2_FILTER, PersistentOperation::OPERATING_MODE,
      PersistentOperation::BUS_ADDRESS, PersistentOperation::CUSTOM_WRITE};
  for (uint8_t operation = 0; operation < 4; ++operation) {
    for (uint8_t fault = 0; fault < 6; ++fault) {
      FakeE2Transport fake;
      fake.setDeviceAddress(0);
      Config cfg = fake.makeConfig();
      EE871::EE871 dev;
      TEST_ASSERT_TRUE(dev.begin(cfg).ok());
      const bool looksFirst = operation == 2;  // and finds no probe if it is gone
      if (fault == 1) fake.setDevicePresent(false);
      if (fault == 2) fake.failNextWriteToAddress(targets[operation]);
      if (fault == 3 || fault == 4) fake.nackNextWritePec();
      if (fault == 4) fake.stretchClockReleaseAfter(looksFirst ? 145 + 38 : 38, cfg.flashStretchTimeoutUs + 1U);
      if (fault == 5) fake.nackNextWriteData();
      const Status st = callSinglePersistentWrite(dev, operation);
      TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(fault == 0 ? Err::OK : Err::NACK),
                              static_cast<uint8_t>(st.code));
      if (fault == 3 || fault == 4) TEST_ASSERT_EQUAL_STRING("PEC NACK", st.msg);
      if (fault == 5) TEST_ASSERT_EQUAL_STRING("Data byte NACK", st.msg);
      TEST_ASSERT_FALSE(dev.persistentConfigDirty());
      TEST_ASSERT_TRUE(dev.persistentConfigDirtyError().ok());
      assertPersistentOperation(dev, operations[operation], targets[operation], 1, st);
      const PersistentOperationResult evidence = dev.getLastPersistentOperation();
      TEST_ASSERT_EQUAL_UINT8(values[operation], evidence.requested[0]);
      TEST_ASSERT_EQUAL_HEX16(1, evidence.requestedValidMask);
      TEST_ASSERT_EQUAL_HEX16(looksFirst && fault == 1 ? 0 : 1, evidence.attemptedMask);
      TEST_ASSERT_EQUAL_HEX16(fault == 0 ? 1 : 0, evidence.possibleEffectMask);
      TEST_ASSERT_EQUAL_HEX16(fault == 0 ? 1 : 0, evidence.acknowledgedMask);
      TEST_ASSERT_EQUAL_HEX16(fault == 0 ? 1 : 0, evidence.observedValidMask);
      TEST_ASSERT_EQUAL_HEX16(fault == 0 ? 1 : 0, evidence.matchedMask);
      TEST_ASSERT_EQUAL_UINT8(
          static_cast<uint8_t>(fault == 0 ? PersistentEffect::VERIFIED : PersistentEffect::NONE),
          static_cast<uint8_t>(evidence.effect()));
      TEST_ASSERT_EQUAL_UINT8(fault == 0 ? values[operation] : 0, fake.memory(targets[operation]));
      TEST_ASSERT_EQUAL_UINT32(fault == 0 ? 0U : 1U, dev.totalFailures());
      TEST_ASSERT_TRUE(fake.masterSclReleased());
      TEST_ASSERT_TRUE(fake.masterSdaReleased());
    }
  }
}

void test_uncertain_interval_pec_ack_requires_resync() {
  FakeE2Transport fake;
  Config cfg = fake.makeConfig();
  EE871::EE871 dev;
  TEST_ASSERT_TRUE(dev.begin(cfg).ok());
  fake.stretchClockReleaseAfter(37, cfg.bitTimeoutUs + 1U);
  const Status st = dev.writeMeasurementInterval(300);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::TIMEOUT), static_cast<uint8_t>(st.code));
  assertDirtyWithOriginalError(dev, st);
  TEST_ASSERT_EQUAL_UINT32(1, fake.controlCount(0x10));
  TEST_ASSERT_EQUAL_UINT32(1, dev.totalFailures());
}

void test_final_pec_sample_controls_uncertainty_when_clock_low_fails() {
  for (bool nack : {false, true}) {
    FakeE2Transport fake;
    EE871::EE871 dev;
    TEST_ASSERT_TRUE(beginFakeDevice(dev, fake).ok());
    if (nack) fake.nackNextWritePec();
    fake.holdSclHighAfterNextWritePecAck();
    const Status st = dev.writeCo2Filter(42);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::BUS_STUCK),
                            static_cast<uint8_t>(st.code));
    TEST_ASSERT_EQUAL_STRING("SCL did not go low", st.msg);
    TEST_ASSERT_EQUAL_UINT32(1, dev.totalFailures());
    TEST_ASSERT_EQUAL(!nack, dev.persistentConfigDirty());
    assertPersistentOperation(dev, PersistentOperation::CO2_FILTER, cmd::CUSTOM_FILTER_CO2, 1, st);
    const PersistentOperationResult evidence = dev.getLastPersistentOperation();
    TEST_ASSERT_EQUAL_HEX16(1, evidence.attemptedMask);
    TEST_ASSERT_EQUAL_HEX16(nack ? 0 : 1, evidence.possibleEffectMask);
    TEST_ASSERT_EQUAL_HEX16(nack ? 0 : 1, evidence.acknowledgedMask);
    TEST_ASSERT_EQUAL_HEX16(0, evidence.observedValidMask);
    TEST_ASSERT_EQUAL_HEX16(0, evidence.matchedMask);
    TEST_ASSERT_EQUAL_UINT8(
        static_cast<uint8_t>(nack ? PersistentEffect::NONE : PersistentEffect::ACKNOWLEDGED),
        static_cast<uint8_t>(evidence.effect()));
    if (!nack) assertDirtyWithOriginalError(dev, st);
  }
}

void test_persistent_operation_rejection_keeps_earlier_pending_target_and_cause() {
  for (uint8_t threshold : {5, 1}) {
    FakeE2Transport fake;
    EE871::EE871 dev;
    TEST_ASSERT_TRUE(beginFakeDevice(dev, fake, threshold).ok());
    fake.corruptReadPecAfterNextWrite(cmd::CUSTOM_FILTER_CO2);
    const Status first = dev.writeCo2Filter(42);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::PEC_MISMATCH), static_cast<uint8_t>(first.code));
    fake.nackNextWritePec();
    const Status rejected = dev.customWrite(0xFD, 0x5A);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::NACK), static_cast<uint8_t>(rejected.code));
    assertPersistentOperation(dev, PersistentOperation::CUSTOM_WRITE, 0xFD, 1, rejected);
    const PersistentOperationResult evidence = dev.getLastPersistentOperation();
    TEST_ASSERT_EQUAL_HEX16(1, evidence.requestedValidMask);
    TEST_ASSERT_EQUAL_HEX16(1, evidence.attemptedMask);
    TEST_ASSERT_EQUAL_HEX16(0, evidence.possibleEffectMask);
    TEST_ASSERT_EQUAL_HEX16(0, evidence.acknowledgedMask);
    TEST_ASSERT_EQUAL_HEX16(0, evidence.observedValidMask);
    TEST_ASSERT_EQUAL_HEX16(0, evidence.matchedMask);
    assertDirtyWithOriginalError(dev, first);
    TEST_ASSERT_TRUE(dev.recover().ok());
    fake.corruptNextCustomReadPec(cmd::CUSTOM_FILTER_CO2);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::PEC_MISMATCH),
                            static_cast<uint8_t>(dev.resyncPersistentConfig().code));
    assertDirtyWithOriginalError(dev, first);
    // The rejected target must not enter the pending set.
    fake.corruptNextCustomReadPec(0xFD);
    TEST_ASSERT_TRUE(dev.resyncPersistentConfig().ok());
    uint8_t ignored = 0;
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::PEC_MISMATCH),
                            static_cast<uint8_t>(dev.customRead(0xFD, ignored).code));
    assertSamePersistentOperation(evidence, dev.getLastPersistentOperation());
  }
}

void test_resync_preserves_all_pending_targets_until_entire_pass_succeeds() {
  FakeE2Transport fake;
  EE871::EE871 dev;
  TEST_ASSERT_TRUE(beginFakeDevice(dev, fake).ok());
  fake.dropNextWriteCommitToAddress(0x00);
  const Status first = dev.customWrite(0x00, 0x12);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::E2_ERROR), static_cast<uint8_t>(first.code));
  const PersistentOperationResult firstEvidence = dev.getLastPersistentOperation();
  assertPersistentOperation(dev, PersistentOperation::CUSTOM_WRITE, 0x00, 1, first);
  fake.corruptReadPecAfterNextWrite(0xFF);
  const Status second = dev.customWrite(0xFF, 0x34);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::PEC_MISMATCH), static_cast<uint8_t>(second.code));
  assertPersistentOperation(dev, PersistentOperation::CUSTOM_WRITE, 0xFF, 1, second);
  TEST_ASSERT_EQUAL_HEX8(0x12, firstEvidence.requested[0]);
  assertSameStatus(first, firstEvidence.result);
  assertDirtyWithOriginalError(dev, first);

  // Neither a successful rewrite nor a partial resync resolves earlier targets.
  TEST_ASSERT_TRUE(dev.customWrite(0x00, 0x12).ok());
  TEST_ASSERT_TRUE(dev.writeCo2Filter(42).ok());
  assertDirtyWithOriginalError(dev, first);
  const PersistentOperationResult latestEvidence = dev.getLastPersistentOperation();
  assertPersistentOperation(dev, PersistentOperation::CO2_FILTER, cmd::CUSTOM_FILTER_CO2, 1, Status::Ok());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(PersistentEffect::VERIFIED),
                          static_cast<uint8_t>(latestEvidence.effect()));
  const uint8_t failures[] = {0x00, 0xFF, 0x00};
  for (uint8_t target : failures) {
    fake.corruptNextCustomReadPec(target);
    const Status st = dev.resyncPersistentConfig();
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::PEC_MISMATCH), static_cast<uint8_t>(st.code));
    assertDirtyWithOriginalError(dev, first);
    assertSamePersistentOperation(latestEvidence, dev.getLastPersistentOperation());
  }
  TEST_ASSERT_TRUE(dev.resyncPersistentConfig().ok());
  TEST_ASSERT_FALSE(dev.persistentConfigDirty());
  TEST_ASSERT_TRUE(dev.persistentConfigDirtyError().ok());
  assertSamePersistentOperation(latestEvidence, dev.getLastPersistentOperation());

  // A completed resync clears the target set as well as the public diagnostic.
  fake.corruptNextCustomReadPec(0xFF);
  TEST_ASSERT_TRUE(dev.resyncPersistentConfig().ok());
  uint8_t value = 0;
  const Status deferred = dev.customRead(0xFF, value);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::PEC_MISMATCH), static_cast<uint8_t>(deferred.code));
}

void test_pending_single_write_survives_offline_recovery_and_reinitialization() {
  FakeE2Transport fake;
  Config cfg = fake.makeConfig(1);
  EE871::EE871 dev;
  TEST_ASSERT_TRUE(dev.begin(cfg).ok());
  fake.corruptReadPecAfterNextWrite(cmd::CUSTOM_FILTER_CO2);
  const Status first = dev.writeCo2Filter(42);
  const PersistentOperationResult evidence = dev.getLastPersistentOperation();
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::PEC_MISMATCH), static_cast<uint8_t>(first.code));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::OFFLINE), static_cast<uint8_t>(dev.state()));
  assertDirtyWithOriginalError(dev, first);
  TEST_ASSERT_TRUE(dev.recover().ok());
  assertDirtyWithOriginalError(dev, first);
  assertSamePersistentOperation(evidence, dev.getLastPersistentOperation());
  fake.corruptNextCustomReadPec(cmd::CUSTOM_FILTER_CO2);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::PEC_MISMATCH),
                          static_cast<uint8_t>(dev.resyncPersistentConfig().code));
  assertDirtyWithOriginalError(dev, first);

  dev.end();
  assertDirtyWithOriginalError(dev, first);
  assertSamePersistentOperation(evidence, dev.getLastPersistentOperation());
  fake.setDevicePresent(false);
  TEST_ASSERT_FALSE(dev.begin(cfg).ok());
  assertDirtyWithOriginalError(dev, first);
  assertSamePersistentOperation(evidence, dev.getLastPersistentOperation());
  fake.setDevicePresent(true);
  TEST_ASSERT_TRUE(dev.begin(cfg).ok());
  assertDirtyWithOriginalError(dev, first);
  assertSamePersistentOperation(evidence, dev.getLastPersistentOperation());
  fake.corruptNextCustomReadPec(cmd::CUSTOM_FILTER_CO2);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::PEC_MISMATCH),
                          static_cast<uint8_t>(dev.resyncPersistentConfig().code));
  assertDirtyWithOriginalError(dev, first);
  TEST_ASSERT_TRUE(dev.recover().ok());
  TEST_ASSERT_TRUE(dev.resyncPersistentConfig().ok());
  TEST_ASSERT_FALSE(dev.persistentConfigDirty());
  assertSamePersistentOperation(evidence, dev.getLastPersistentOperation());
}

void test_resync_validates_pending_address_and_mode_values() {
  const uint8_t targets[] = {cmd::CUSTOM_BUS_ADDRESS, cmd::CUSTOM_OPERATING_MODE};
  for (uint8_t target : targets) {
    FakeE2Transport fake;
    EE871::EE871 dev;
    TEST_ASSERT_TRUE(beginFakeDevice(dev, fake).ok());
    fake.corruptReadPecAfterNextWrite(target);
    const Status first = dev.customWrite(target, 0xFF);
    const PersistentOperationResult evidence = dev.getLastPersistentOperation();
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::PEC_MISMATCH), static_cast<uint8_t>(first.code));
    const Status st = dev.resyncPersistentConfig();
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::OUT_OF_RANGE), static_cast<uint8_t>(st.code));
    TEST_ASSERT_EQUAL_INT32(0xFF, st.detail);
    assertDirtyWithOriginalError(dev, first);
    assertSamePersistentOperation(evidence, dev.getLastPersistentOperation());
    TEST_ASSERT_EQUAL_UINT32(1, dev.totalFailures());
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::READY), static_cast<uint8_t>(dev.state()));
    fake.setMemory(target, target == cmd::CUSTOM_BUS_ADDRESS ? 7 : 3);
    TEST_ASSERT_TRUE(dev.resyncPersistentConfig().ok());
    TEST_ASSERT_FALSE(dev.persistentConfigDirty());
    assertSamePersistentOperation(evidence, dev.getLastPersistentOperation());
  }
}

void test_resync_skips_unsupported_calibration_for_unrelated_dirty_write() {
  FakeE2Transport fake;
  fake.setMemory(cmd::CUSTOM_ADJUSTMENT_SUPPORT, 0);
  EE871::EE871 dev;
  TEST_ASSERT_TRUE(beginFakeDevice(dev, fake).ok());
  fake.corruptReadPecAfterNextWrite(cmd::CUSTOM_FILTER_CO2);
  const Status first = dev.writeCo2Filter(42);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::PEC_MISMATCH), static_cast<uint8_t>(first.code));
  fake.corruptNextCustomReadPec(cmd::CUSTOM_CO2_OFFSET_L);
  TEST_ASSERT_TRUE(dev.resyncPersistentConfig().ok());
  TEST_ASSERT_FALSE(dev.persistentConfigDirty());
  uint8_t value = 0;
  const Status deferred = dev.customRead(cmd::CUSTOM_CO2_OFFSET_L, value);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::PEC_MISMATCH), static_cast<uint8_t>(deferred.code));
}

void test_auto_adjust_preflight_prevents_invalid_or_duplicate_requests() {
  const uint8_t states[] = {1, 2, 0x55, 0xFF};
  for (uint8_t state : states) {
    FakeE2Transport fake;
    fake.setMemory(cmd::CUSTOM_AUTO_ADJUST, state);
    EE871::EE871 dev;
    TEST_ASSERT_TRUE(beginFakeDevice(dev, fake).ok());
    const Status st = dev.startAutoAdjust();
    assertPersistentOperation(dev, PersistentOperation::AUTO_ADJUST, cmd::CUSTOM_AUTO_ADJUST, 1, st);
    const PersistentOperationResult evidence = dev.getLastPersistentOperation();
    TEST_ASSERT_EQUAL_UINT8(1, evidence.requested[0]);
    TEST_ASSERT_EQUAL_HEX16(1, evidence.requestedValidMask);
    TEST_ASSERT_EQUAL_HEX16(0, evidence.attemptedMask);
    TEST_ASSERT_EQUAL_HEX16(0, evidence.possibleEffectMask);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(state == 1 ? Err::BUSY : Err::OUT_OF_RANGE),
                            static_cast<uint8_t>(st.code));
    TEST_ASSERT_EQUAL_UINT32(0, fake.controlCount(0x10));
    TEST_ASSERT_EQUAL_UINT32(0, dev.totalFailures());
    TEST_ASSERT_FALSE(dev.persistentConfigDirty());
    TEST_ASSERT_EQUAL_UINT8(state, fake.memory(cmd::CUSTOM_AUTO_ADJUST));
  }

  FakeE2Transport fake;
  EE871::EE871 dev;
  TEST_ASSERT_TRUE(beginFakeDevice(dev, fake).ok());
  TEST_ASSERT_TRUE(dev.startAutoAdjust().ok());
  TEST_ASSERT_EQUAL_UINT8(1, fake.memory(cmd::CUSTOM_AUTO_ADJUST));
  TEST_ASSERT_EQUAL_UINT32(1, fake.controlCount(0x10));
  TEST_ASSERT_FALSE(dev.persistentConfigDirty());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::BUSY), static_cast<uint8_t>(dev.startAutoAdjust().code));
  TEST_ASSERT_EQUAL_UINT32(1, fake.controlCount(0x10));
}

void test_auto_adjust_preflight_transfer_failure_does_not_write_or_dirty() {
  for (uint8_t fault = 0; fault < 3; ++fault) {
    FakeE2Transport fake;
    Config cfg = fake.makeConfig(1);
    EE871::EE871 dev;
    TEST_ASSERT_TRUE(dev.begin(cfg).ok());
    if (fault == 0) fake.setDevicePresent(false);
    if (fault == 1) fake.corruptNextCustomReadPec(cmd::CUSTOM_AUTO_ADJUST);
    if (fault == 2) fake.stretchClockReleaseAfter(2, cfg.bitTimeoutUs + 1U);
    const Status st = dev.startAutoAdjust();
    assertPersistentOperation(dev, PersistentOperation::AUTO_ADJUST, cmd::CUSTOM_AUTO_ADJUST, 1, st);
    const PersistentOperationResult evidence = dev.getLastPersistentOperation();
    TEST_ASSERT_EQUAL_HEX16(0, evidence.attemptedMask);
    TEST_ASSERT_EQUAL_HEX16(0, evidence.possibleEffectMask);
    TEST_ASSERT_EQUAL_HEX16(0, evidence.observedValidMask);
    const Err expected = fault == 0 ? Err::NACK : fault == 1 ? Err::PEC_MISMATCH : Err::TIMEOUT;
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(expected), static_cast<uint8_t>(st.code));
    TEST_ASSERT_EQUAL_UINT32(0, fake.controlCount(0x10));
    TEST_ASSERT_FALSE(dev.persistentConfigDirty());
    TEST_ASSERT_EQUAL_UINT32(1, dev.totalFailures());
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::OFFLINE), static_cast<uint8_t>(dev.state()));
  }
}

void test_uncertain_auto_adjust_resync_waits_for_idle_before_reading_calibration() {
  FakeE2Transport fake;
  EE871::EE871 dev;
  TEST_ASSERT_TRUE(beginFakeDevice(dev, fake).ok());
  fake.corruptReadPecAfterNextWrite(cmd::CUSTOM_AUTO_ADJUST);
  const Status first = dev.startAutoAdjust();
  const PersistentOperationResult evidence = dev.getLastPersistentOperation();
  assertPersistentOperation(dev, PersistentOperation::AUTO_ADJUST, cmd::CUSTOM_AUTO_ADJUST, 1, first);
  TEST_ASSERT_EQUAL_HEX16(1, evidence.attemptedMask);
  TEST_ASSERT_EQUAL_HEX16(1, evidence.possibleEffectMask);
  TEST_ASSERT_EQUAL_HEX16(1, evidence.acknowledgedMask);
  TEST_ASSERT_EQUAL_HEX16(0, evidence.observedValidMask);
  TEST_ASSERT_EQUAL_HEX16(0, evidence.matchedMask);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::PEC_MISMATCH), static_cast<uint8_t>(first.code));
  TEST_ASSERT_EQUAL_UINT8(1, fake.memory(cmd::CUSTOM_AUTO_ADJUST));
  assertDirtyWithOriginalError(dev, first);
  TEST_ASSERT_EQUAL_UINT32(1, fake.controlCount(0x10));

  fake.corruptNextCustomReadPec(cmd::CUSTOM_CO2_OFFSET_L);
  const Status busy = dev.resyncPersistentConfig();
  assertSamePersistentOperation(evidence, dev.getLastPersistentOperation());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::BUSY), static_cast<uint8_t>(busy.code));
  assertDirtyWithOriginalError(dev, first);
  TEST_ASSERT_EQUAL_UINT32(1, dev.totalFailures());

  fake.setMemory(cmd::CUSTOM_AUTO_ADJUST, 0);
  const Status calibrationFailure = dev.resyncPersistentConfig();
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::PEC_MISMATCH),
                          static_cast<uint8_t>(calibrationFailure.code));
  assertDirtyWithOriginalError(dev, first);
  TEST_ASSERT_TRUE(dev.resyncPersistentConfig().ok());
  TEST_ASSERT_FALSE(dev.persistentConfigDirty());
  TEST_ASSERT_EQUAL_UINT32(1, fake.controlCount(0x10));
  // Later idle/coherent values never certify that this one-shot request completed.
  assertSamePersistentOperation(evidence, dev.getLastPersistentOperation());
}

void test_resync_retains_pending_fields_when_their_support_disappears() {
  for (uint8_t target = 0; target < 2; ++target) {
    FakeE2Transport fake;
    EE871::EE871 dev;
    TEST_ASSERT_TRUE(beginFakeDevice(dev, fake).ok());
    Status first;
    if (target == 0) {
      fake.failNextWriteToAddress(cmd::CUSTOM_CO2_OFFSET_H);
      first = dev.writeCo2Offset(0x1234);
      TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::NACK), static_cast<uint8_t>(first.code));
      fake.setMemory(cmd::CUSTOM_ADJUSTMENT_SUPPORT, 0);
    } else {
      const uint8_t partName[cmd::CUSTOM_PART_NAME_LEN] = {'E', 'E', '8', '7', '1'};
      fake.corruptReadPecAfterNextWrite(cmd::CUSTOM_PART_NAME_START);
      first = dev.writePartName(partName);
      TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::PEC_MISMATCH), static_cast<uint8_t>(first.code));
      fake.setMemory(cmd::CUSTOM_OPERATING_FUNCTIONS,
                     fake.memory(cmd::CUSTOM_OPERATING_FUNCTIONS) &
                         static_cast<uint8_t>(~cmd::FEATURE_PART_NAME));
      TEST_ASSERT_TRUE(dev.recover().ok());
    }
    assertDirtyWithOriginalError(dev, first);
    const PersistentOperationResult evidence = dev.getLastPersistentOperation();
    const Status st = dev.resyncPersistentConfig();
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::NOT_SUPPORTED), static_cast<uint8_t>(st.code));
    assertDirtyWithOriginalError(dev, first);
    assertSamePersistentOperation(evidence, dev.getLastPersistentOperation());
    if (target == 0) {
      fake.setMemory(cmd::CUSTOM_ADJUSTMENT_SUPPORT, cmd::ADJUSTMENT_CO2_MASK);
    } else {
      fake.setMemory(cmd::CUSTOM_OPERATING_FUNCTIONS,
                     fake.memory(cmd::CUSTOM_OPERATING_FUNCTIONS) | cmd::FEATURE_PART_NAME);
      TEST_ASSERT_TRUE(dev.recover().ok());
    }
    TEST_ASSERT_TRUE(dev.resyncPersistentConfig().ok());
    TEST_ASSERT_FALSE(dev.persistentConfigDirty());
    assertSamePersistentOperation(evidence, dev.getLastPersistentOperation());
  }
}

void test_pending_auto_adjust_resync_needs_known_capabilities() {
  FakeE2Transport fake;
  EE871::EE871 dev;
  TEST_ASSERT_TRUE(beginFakeDevice(dev, fake).ok());
  fake.corruptReadPecAfterNextWrite(cmd::CUSTOM_AUTO_ADJUST);
  const Status first = dev.startAutoAdjust();
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::PEC_MISMATCH), static_cast<uint8_t>(first.code));
  fake.setDevicePresent(false);
  const Status failedRecovery = dev.recover();
  TEST_ASSERT_FALSE(failedRecovery.ok());
  TEST_ASSERT_FALSE(dev.hasAutoAdjust());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::OFFLINE), static_cast<uint8_t>(dev.state()));
  const uint32_t elapsedBefore = fake.elapsedUs();
  const uint32_t failuresBefore = dev.totalFailures();
  TEST_ASSERT_TRUE(dev.resyncPersistentConfig().code == Err::STATE_UNKNOWN);
  TEST_ASSERT_EQUAL_UINT32(elapsedBefore, fake.elapsedUs());
  TEST_ASSERT_EQUAL_UINT32(failuresBefore, dev.totalFailures());
  assertDirtyWithOriginalError(dev, first);
}

struct MaintenanceWaitBus {
  FakeE2Transport fake;
  Config hal = fake.makeConfig();
  uint32_t oneMsDelays = 0;
  uint32_t ioCalls = 0;
  uint32_t longDelayCalls = 0;
  uint32_t yieldCalls = 0;
  uint32_t longDelayTotalMs = 0;
  uint8_t slices[5000] = {};
  uint32_t yieldAtMs[5000] = {};
  uint8_t events[10000] = {};
  uint32_t eventCount = 0;
  uint32_t writesAtWait = UINT32_MAX;
  uint32_t pointerBeforeWait = 0;

  void expectWaitAfterWrites(uint32_t writeFrames) {
    writesAtWait = fake.controlCount(0x10) + writeFrames;
    pointerBeforeWait = fake.controlCount(0x50);
  }

  void assertQuietBoundary() const {
    TEST_ASSERT_TRUE(fake.masterSclReleased());
    TEST_ASSERT_TRUE(fake.masterSdaReleased());
    TEST_ASSERT_EQUAL_UINT32(writesAtWait, fake.controlCount(0x10));
    TEST_ASSERT_EQUAL_UINT32(pointerBeforeWait, fake.controlCount(0x50));
  }

  void recordEvent(uint8_t event) {
    TEST_ASSERT_LESS_THAN_UINT32(sizeof(events), eventCount);
    events[eventCount++] = event;
  }

  Config config(bool useDelay = false, bool useYield = false) {
    Config cfg = hal;
    cfg.busUser = this;
    cfg.setScl = [](bool level, void* user) {
      auto& bus = *static_cast<MaintenanceWaitBus*>(user);
      ++bus.ioCalls;
      bus.hal.setScl(level, bus.hal.busUser);
    };
    cfg.setSda = [](bool level, void* user) {
      auto& bus = *static_cast<MaintenanceWaitBus*>(user);
      ++bus.ioCalls;
      bus.hal.setSda(level, bus.hal.busUser);
    };
    cfg.readScl = [](void* user) {
      auto& bus = *static_cast<MaintenanceWaitBus*>(user);
      ++bus.ioCalls;
      return bus.hal.readScl(bus.hal.busUser);
    };
    cfg.readSda = [](void* user) {
      auto& bus = *static_cast<MaintenanceWaitBus*>(user);
      ++bus.ioCalls;
      return bus.hal.readSda(bus.hal.busUser);
    };
    cfg.delayUs = [](uint32_t us, void* user) {
      auto& bus = *static_cast<MaintenanceWaitBus*>(user);
      if (us == 1000U) ++bus.oneMsDelays;
      bus.hal.delayUs(us, bus.hal.busUser);
    };
    if (useDelay) {
      cfg.delayMs = [](uint32_t ms, void* user) {
        auto& bus = *static_cast<MaintenanceWaitBus*>(user);
        bus.assertQuietBoundary();
        TEST_ASSERT_GREATER_THAN_UINT32(0, ms);
        TEST_ASSERT_LESS_OR_EQUAL_UINT32(50, ms);
        TEST_ASSERT_LESS_THAN_UINT32(sizeof(bus.slices), bus.longDelayCalls);
        bus.slices[bus.longDelayCalls++] = static_cast<uint8_t>(ms);
        bus.longDelayTotalMs += ms;
        bus.recordEvent(1);
        bus.hal.delayUs(ms * 1000U, bus.hal.busUser);
      };
    }
    if (useYield) {
      cfg.yield = [](void* user) {
        auto& bus = *static_cast<MaintenanceWaitBus*>(user);
        bus.assertQuietBoundary();
        TEST_ASSERT_LESS_THAN_UINT32(5000, bus.yieldCalls);
        bus.yieldAtMs[bus.yieldCalls] = bus.longDelayTotalMs + bus.oneMsDelays;
        ++bus.yieldCalls;
        bus.recordEvent(2);
      };
    }
    return cfg;
  }
};

static Status performMaintenanceWrite(EE871::EE871& dev, bool interval) {
  return interval ? dev.writeMeasurementInterval(300)
                  : dev.customWrite(cmd::CUSTOM_FILTER_CO2, 42);
}

void test_maintenance_wait_fallback_preserves_one_micro_delay_per_millisecond() {
  TEST_ASSERT_NULL(Config{}.delayMs);
  TEST_ASSERT_NULL(Config{}.yield);
  TEST_ASSERT_EQUAL_UINT32(150, Config{}.writeDelayMs);
  TEST_ASSERT_EQUAL_UINT32(300, Config{}.intervalWriteDelayMs);
  const uint32_t waits[] = {0, 1, 10, 13, 5000};
  for (bool interval : {false, true}) {
    for (uint32_t wait : waits) {
      MaintenanceWaitBus bus;
      Config cfg = bus.config();
      cfg.writeDelayMs = wait;
      cfg.intervalWriteDelayMs = wait;
      EE871::EE871 dev;
      TEST_ASSERT_TRUE(dev.begin(cfg).ok());
      bus.oneMsDelays = 0;
      TEST_ASSERT_TRUE(performMaintenanceWrite(dev, interval).ok());
      TEST_ASSERT_EQUAL_UINT32(wait, bus.oneMsDelays);
      TEST_ASSERT_EQUAL_UINT32(interval ? 2 : 1, bus.fake.controlCount(0x10));
      TEST_ASSERT_EQUAL_UINT32(interval ? 8 : 5, dev.totalSuccess());
      TEST_ASSERT_EQUAL_UINT32(0, dev.totalFailures());
      TEST_ASSERT_EQUAL_UINT32(0, bus.longDelayCalls);
      TEST_ASSERT_EQUAL_UINT32(0, bus.yieldCalls);
      TEST_ASSERT_FALSE(dev.persistentConfigDirty());
    }
  }
}

void test_maintenance_wait_callbacks_cover_slice_boundaries_and_order() {
  const uint32_t waits[] = {0, 1, 10, 11, 5000};
  const uint32_t counts[] = {0, 1, 1, 2, 500};
  const uint8_t lastSlices[] = {0, 1, 10, 1, 10};
  for (bool interval : {false, true}) {
    for (uint8_t mode = 1; mode <= 3; ++mode) {
      const bool useDelay = (mode & 1U) != 0;
      const bool useYield = (mode & 2U) != 0;
      for (uint8_t scenario = 0; scenario < 5; ++scenario) {
        MaintenanceWaitBus bus;
        Config cfg = bus.config(useDelay, useYield);
        TEST_ASSERT_EQUAL_UINT8(10, cfg.longDelaySliceMs);
        cfg.writeDelayMs = waits[scenario];
        cfg.intervalWriteDelayMs = waits[scenario];
        EE871::EE871 dev;
        TEST_ASSERT_TRUE(dev.begin(cfg).ok());
        bus.expectWaitAfterWrites(interval ? 2 : 1);
        bus.oneMsDelays = 0;
        TEST_ASSERT_TRUE(performMaintenanceWrite(dev, interval).ok());
        TEST_ASSERT_EQUAL_UINT32(useDelay ? counts[scenario] : 0, bus.longDelayCalls);
        TEST_ASSERT_EQUAL_UINT32(useYield ? counts[scenario] : 0, bus.yieldCalls);
        TEST_ASSERT_EQUAL_UINT32(useDelay ? waits[scenario] : 0, bus.longDelayTotalMs);
        TEST_ASSERT_EQUAL_UINT32(useDelay ? 0 : waits[scenario], bus.oneMsDelays);
        if (useYield) {
          for (uint32_t slice = 0; slice < counts[scenario]; ++slice) {
            const uint32_t expectedMs = slice + 1U == counts[scenario]
                ? waits[scenario] : (slice + 1U) * 10U;
            TEST_ASSERT_EQUAL_UINT32(expectedMs, bus.yieldAtMs[slice]);
          }
        }
        if (useDelay && counts[scenario] != 0) {
          TEST_ASSERT_EQUAL_UINT8(lastSlices[scenario], bus.slices[counts[scenario] - 1U]);
          for (uint32_t slice = 0; slice + 1 < counts[scenario]; ++slice) {
            TEST_ASSERT_EQUAL_UINT8(10, bus.slices[slice]);
          }
        }
        if (mode == 3) {
          TEST_ASSERT_EQUAL_UINT32(counts[scenario] * 2U, bus.eventCount);
          for (uint32_t event = 0; event < bus.eventCount; event += 2) {
            TEST_ASSERT_EQUAL_UINT8(1, bus.events[event]);
            TEST_ASSERT_EQUAL_UINT8(2, bus.events[event + 1U]);
          }
        }
        TEST_ASSERT_EQUAL_UINT32(interval ? 8 : 5, dev.totalSuccess());
        TEST_ASSERT_EQUAL_UINT32(0, dev.totalFailures());
        TEST_ASSERT_FALSE(dev.persistentConfigDirty());
      }
    }
  }
  const uint8_t slices[] = {1, 50};
  for (uint8_t slice : slices) {
    MaintenanceWaitBus bus;
    Config cfg = bus.config(true, true);
    cfg.longDelaySliceMs = slice;
    cfg.writeDelayMs = 51;
    EE871::EE871 dev;
    TEST_ASSERT_TRUE(dev.begin(cfg).ok());
    bus.expectWaitAfterWrites(1);
    TEST_ASSERT_TRUE(performMaintenanceWrite(dev, false).ok());
    TEST_ASSERT_EQUAL_UINT32(51, bus.longDelayTotalMs);
    TEST_ASSERT_EQUAL_UINT32(slice == 1 ? 51 : 2, bus.longDelayCalls);
    TEST_ASSERT_EQUAL_UINT32(bus.longDelayCalls, bus.yieldCalls);
    TEST_ASSERT_EQUAL_UINT8(1, bus.slices[bus.longDelayCalls - 1U]);
  }
}

void test_maintenance_wait_config_rejects_invalid_without_io_and_preserves_active_session() {
  const uint8_t invalidSlices[] = {0, 51, 255};
  for (bool callbacks : {false, true}) {
    for (uint8_t slice : invalidSlices) {
      MaintenanceWaitBus bus;
      Config cfg = bus.config(callbacks, callbacks);
      cfg.longDelaySliceMs = slice;
      EE871::EE871 dev;
      TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::INVALID_CONFIG),
                             static_cast<uint8_t>(dev.begin(cfg).code));
      TEST_ASSERT_EQUAL_UINT32(0, bus.ioCalls);
      TEST_ASSERT_EQUAL_UINT32(0, bus.fake.elapsedUs());
      TEST_ASSERT_EQUAL_UINT32(0, bus.eventCount);
      TEST_ASSERT_FALSE(dev.isInitialized());
      TEST_ASSERT_NULL(dev.getConfig().delayMs);
      TEST_ASSERT_EQUAL_UINT8(10, dev.getConfig().longDelaySliceMs);
    }
  }
  for (bool interval : {false, true}) {
    MaintenanceWaitBus bus;
    Config cfg = bus.config(true, true);
    if (interval) cfg.intervalWriteDelayMs = 5001;
    else cfg.writeDelayMs = 5001;
    EE871::EE871 dev;
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::INVALID_CONFIG),
                           static_cast<uint8_t>(dev.begin(cfg).code));
    TEST_ASSERT_EQUAL_UINT32(0, bus.ioCalls);
    TEST_ASSERT_EQUAL_UINT32(0, bus.eventCount);
  }
  {
    MaintenanceWaitBus missingBus;
    Config missing = missingBus.config(true, true);
    missing.delayUs = nullptr; // Task delays never replace the required bit-timing HAL.
    EE871::EE871 missingDev;
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::INVALID_CONFIG),
                           static_cast<uint8_t>(missingDev.begin(missing).code));
    TEST_ASSERT_EQUAL_UINT32(0, missingBus.ioCalls);
    TEST_ASSERT_EQUAL_UINT32(0, missingBus.eventCount);
  }
  MaintenanceWaitBus bus;
  Config active = bus.config(true, true);
  active.longDelaySliceMs = 7;
  active.writeDelayMs = 13;
  EE871::EE871 dev;
  TEST_ASSERT_TRUE(dev.begin(active).ok());
  const uint32_t ioBefore = bus.ioCalls;
  Config invalid = active;
  invalid.longDelaySliceMs = 0;
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::ALREADY_INITIALIZED),
                         static_cast<uint8_t>(dev.begin(invalid).code));
  TEST_ASSERT_EQUAL_UINT32(ioBefore, bus.ioCalls);
  TEST_ASSERT_EQUAL_UINT8(7, dev.getConfig().longDelaySliceMs);
  TEST_ASSERT_EQUAL_UINT32(13, dev.getConfig().writeDelayMs);
  TEST_ASSERT_TRUE(dev.getConfig().delayMs == active.delayMs);
  TEST_ASSERT_TRUE(dev.getConfig().yield == active.yield);
  TEST_ASSERT_TRUE(dev.getConfig().busUser == active.busUser);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::READY), static_cast<uint8_t>(dev.state()));
}

void test_maintenance_wait_callbacks_never_run_during_reads_pointer_retry_or_stretch() {
  MaintenanceWaitBus bus;
  Config cfg = bus.config(true, true);
  cfg.readNackRetries = 3;
  cfg.writeDelayMs = 13;
  EE871::EE871 dev;
  TEST_ASSERT_TRUE(dev.begin(cfg).ok());
  uint8_t byte = 0;
  uint16_t ppm = 0;
  TEST_ASSERT_TRUE(dev.readStatus(byte).ok());
  TEST_ASSERT_TRUE(dev.readCo2Fast(ppm).ok());
  TEST_ASSERT_TRUE(dev.setCustomPointer(cmd::CUSTOM_FILTER_CO2).ok());
  TEST_ASSERT_TRUE(dev.customRead(cmd::CUSTOM_FILTER_CO2, byte).ok());
  bus.fake.nackNextReadMainCommand(cmd::MAIN_STATUS);
  bus.oneMsDelays = 0;
  TEST_ASSERT_TRUE(dev.readStatus(byte).ok());
  TEST_ASSERT_EQUAL_UINT32(1, bus.oneMsDelays);
  TEST_ASSERT_EQUAL_UINT32(1, dev.readRetryDiagnostics().retries);
  TEST_ASSERT_EQUAL_UINT32(0, bus.eventCount);
  // A successful flash STOP can stretch before any quiet-wait callback.
  bus.fake.stretchClockReleaseAfter(38, 150000);
  bus.expectWaitAfterWrites(1);
  TEST_ASSERT_TRUE(performMaintenanceWrite(dev, false).ok());
  TEST_ASSERT_EQUAL_UINT32(2, bus.longDelayCalls);
  TEST_ASSERT_EQUAL_UINT32(2, bus.yieldCalls);
  TEST_ASSERT_EQUAL_UINT32(13, bus.longDelayTotalMs);
  // With a zero quiet wait, flash stretching and explicit reset remain purely
  // microsecond signaling even when both optional callbacks are configured.
  MaintenanceWaitBus zeroBus;
  Config zero = zeroBus.config(true, true);
  EE871::EE871 zeroDev;
  TEST_ASSERT_TRUE(zeroDev.begin(zero).ok());
  zeroBus.fake.stretchClockReleaseAfter(38, 150000);
  TEST_ASSERT_TRUE(performMaintenanceWrite(zeroDev, false).ok());
  zeroBus.fake.stretchClockReleaseAfter(1, 150000);
  TEST_ASSERT_TRUE(zeroDev.busReset().ok());
  TEST_ASSERT_EQUAL_UINT32(0, zeroBus.eventCount);
}

void test_maintenance_wait_transfer_failure_skips_quiet_wait_and_verify() {
  for (bool interval : {false, true}) {
    for (uint8_t fault = 0; fault < (interval ? 5 : 3); ++fault) {
      MaintenanceWaitBus bus;
      Config cfg = bus.config(true, true);
      cfg.writeDelayMs = 13;
      cfg.intervalWriteDelayMs = 13;
      EE871::EE871 dev;
      TEST_ASSERT_TRUE(dev.begin(cfg).ok());
      if (fault == 0) bus.fake.setDevicePresent(false);
      if (fault == 1) bus.fake.nackNextWritePec();
      if (fault == 2) bus.fake.stretchClockReleaseAfter(38, cfg.flashStretchTimeoutUs + 1U);
      if (fault == 3) bus.fake.failNextWriteToAddress(cmd::CUSTOM_INTERVAL_H);
      if (fault == 4) bus.fake.stretchClockReleaseAfter(76, cfg.flashStretchTimeoutUs + 1U);
      const uint32_t pointers = bus.fake.controlCount(0x50);
      const uint32_t reads = bus.fake.controlCount(0x51);
      const Status st = performMaintenanceWrite(dev, interval);
      TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(fault == 2 || fault == 4 ? Err::TIMEOUT : Err::NACK),
                             static_cast<uint8_t>(st.code));
      TEST_ASSERT_EQUAL_UINT32(0, bus.eventCount);
      TEST_ASSERT_EQUAL_UINT32(pointers, bus.fake.controlCount(0x50));
      TEST_ASSERT_EQUAL_UINT32(reads, bus.fake.controlCount(0x51));
      TEST_ASSERT_EQUAL_UINT32(1, dev.totalFailures());
      TEST_ASSERT_EQUAL_UINT32(fault >= 3 ? 1 : 0, dev.totalSuccess());
      TEST_ASSERT_EQUAL_UINT32(fault >= 3 ? 2 : 1, bus.fake.controlCount(0x10));
      TEST_ASSERT_EQUAL(fault >= 2, dev.persistentConfigDirty());
      if (fault >= 2) assertDirtyWithOriginalError(dev, st);
    }
  }
}

void test_maintenance_wait_readback_failures_retain_dirty_and_exact_status() {
  for (bool interval : {false, true}) {
    for (uint8_t fault = 0; fault < 3; ++fault) {
      MaintenanceWaitBus bus;
      Config cfg = bus.config(true, true);
      cfg.writeDelayMs = 13;
      cfg.intervalWriteDelayMs = 13;
      EE871::EE871 dev;
      TEST_ASSERT_TRUE(dev.begin(cfg).ok());
      const uint8_t address = interval ? cmd::CUSTOM_INTERVAL_L : cmd::CUSTOM_FILTER_CO2;
      if (fault == 0) bus.fake.corruptReadPecAfterNextWrite(address);
      if (fault == 1) bus.fake.dropNextWriteCommitToAddress(address);
      if (fault == 2) bus.fake.nackNextReadMainCommand(cmd::MAIN_CUSTOM_PTR);
      bus.expectWaitAfterWrites(interval ? 2 : 1);
      const Status st = performMaintenanceWrite(dev, interval);
      const Err expected[] = {Err::PEC_MISMATCH, Err::E2_ERROR, Err::NACK};
      TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(expected[fault]), static_cast<uint8_t>(st.code));
      if (fault == 1) {
        TEST_ASSERT_EQUAL_INT32(interval ? 406 : 0, st.detail);
        TEST_ASSERT_EQUAL_STRING(interval ? "Interval verify failed" : "Write verify failed", st.msg);
      } else {
        assertSameStatus(st, dev.lastError());
      }
      assertDirtyWithOriginalError(dev, st);
      TEST_ASSERT_EQUAL_UINT32(13, bus.longDelayTotalMs);
      TEST_ASSERT_EQUAL_UINT32(2, bus.longDelayCalls);
      TEST_ASSERT_EQUAL_UINT32(2, bus.yieldCalls);
      TEST_ASSERT_EQUAL_UINT32(fault == 1 ? 0 : 1, dev.totalFailures());
    }
  }
}

// This recorder observes requested delays at the public callback boundary.
// Stretch schedules name physical SCL releases, independently of the bound API.
struct RequestedDelayBus {
  struct Stretch { uint32_t release; uint32_t us; };
  FakeE2Transport fake;
  Config hal = fake.makeConfig();
  uint64_t requestedUs = 0;
  uint32_t callbackCalls = 0;
  uint32_t releases = 0;
  uint32_t taskDelayCalls = 0;
  uint32_t yieldCalls = 0;
  Stretch stretches[112] = {};
  size_t stretchCount = 0;
  uint32_t scheduledReleases = 0;

  void record(std::initializer_list<Stretch> schedule = {}) {
    requestedUs = 0;
    callbackCalls = 0;
    releases = 0;
    taskDelayCalls = 0;
    yieldCalls = 0;
    stretchCount = 0;
    scheduledReleases = 0;
    for (const Stretch& stretch : schedule) {
      TEST_ASSERT_LESS_THAN_UINT32(112, stretchCount);
      stretches[stretchCount++] = stretch;
    }
  }

  void appendDefaultFrame(uint8_t bytes, uint32_t stopStretch = 25000) {
    // One START release, nine releases per byte, one STOP release. A default
    // byte reaches 35 ms with 25 ms on bit 1 and 8,110 us on bit 2.
    TEST_ASSERT_LESS_OR_EQUAL_UINT32(112, stretchCount + 2U + 2U * bytes);
    stretches[stretchCount++] = {++scheduledReleases, 25000};
    for (uint8_t byte = 0; byte < bytes; ++byte) {
      stretches[stretchCount++] = {scheduledReleases + 1U, 25000};
      stretches[stretchCount++] = {scheduledReleases + 2U, 8110};
      scheduledReleases += 9;
    }
    stretches[stretchCount++] = {++scheduledReleases, stopStretch};
  }

  Config config(bool taskWaits = false) {
    Config cfg; // Real public defaults, not the fake's accelerated timing.
    cfg.busUser = this;
    cfg.setScl = [](bool level, void* user) {
      auto& bus = *static_cast<RequestedDelayBus*>(user);
      ++bus.callbackCalls;
      if (level) {
        ++bus.releases;
        for (size_t i = 0; i < bus.stretchCount; ++i) {
          if (bus.stretches[i].release == bus.releases) {
            bus.fake.stretchClockReleaseAfter(1, bus.stretches[i].us);
          }
        }
      }
      bus.hal.setScl(level, bus.hal.busUser);
    };
    cfg.setSda = [](bool level, void* user) {
      auto& bus = *static_cast<RequestedDelayBus*>(user);
      ++bus.callbackCalls;
      bus.hal.setSda(level, bus.hal.busUser);
    };
    cfg.readScl = [](void* user) {
      auto& bus = *static_cast<RequestedDelayBus*>(user);
      ++bus.callbackCalls;
      return bus.hal.readScl(bus.hal.busUser);
    };
    cfg.readSda = [](void* user) {
      auto& bus = *static_cast<RequestedDelayBus*>(user);
      ++bus.callbackCalls;
      return bus.hal.readSda(bus.hal.busUser);
    };
    cfg.delayUs = [](uint32_t us, void* user) {
      auto& bus = *static_cast<RequestedDelayBus*>(user);
      ++bus.callbackCalls;
      bus.requestedUs += us;
      bus.hal.delayUs(us, bus.hal.busUser);
    };
    cfg.allowReadRetry = [](void* user) {
      auto& bus = *static_cast<RequestedDelayBus*>(user);
      ++bus.callbackCalls;
      return bus.fake.allowReadRetry();
    };
    if (taskWaits) {
      cfg.delayMs = [](uint32_t ms, void* user) {
        auto& bus = *static_cast<RequestedDelayBus*>(user);
        ++bus.callbackCalls;
        ++bus.taskDelayCalls;
        bus.requestedUs += uint64_t{ms} * 1000U;
        bus.hal.delayUs(ms * 1000U, bus.hal.busUser);
      };
      cfg.yield = [](void* user) {
        auto& bus = *static_cast<RequestedDelayBus*>(user);
        ++bus.callbackCalls;
        ++bus.yieldCalls;
      };
    }
    return cfg;
  }
};

static uint64_t requestedBound(const Config& cfg, OperationKind kind,
                               uint16_t target = 0, size_t count = 1) {
  OperationTimingBound out;
  TEST_ASSERT_TRUE(EE871::EE871::operationTimingBound(cfg, kind, out, target, count).ok());
  return out.requestedDelayUs;
}

static void setRequestedDelayProfile(Config& cfg, uint8_t profile) {
  if (profile == 1) {
    cfg.startHoldUs = 4;
    cfg.stopHoldUs = 4;
    cfg.bitTimeoutUs = 1;
    cfg.byteTimeoutUs = 1891;
    cfg.flashStretchTimeoutUs = 300000;
    cfg.writeDelayMs = 0;
    cfg.intervalWriteDelayMs = 0;
  } else if (profile == 2) {
    cfg.clockLowUs = 1890;
    cfg.clockHighUs = 100;
    cfg.startHoldUs = 65535;
    cfg.stopHoldUs = 65535;
    cfg.bitTimeoutUs = 25000;
    cfg.byteTimeoutUs = 35000;
    cfg.flashStretchTimeoutUs = 5000000;
    cfg.writeDelayMs = 5000;
    cfg.intervalWriteDelayMs = 5000;
  }
}

void test_requested_delay_bounds_match_independent_operation_examples() {
  // Derived before implementing the calculator from START, byte deadlines,
  // command-specific STOPs and the public call graph. Values are microseconds.
  struct Case {
    OperationKind kind;
    uint16_t target;
    size_t count;
    uint64_t expected[3]; // defaults, minimum accepted waits, maximum waits
  };
  const Case cases[] = {
      {OperationKind::CONTROL_READ, cmd::MAIN_TYPE_LO, 1, {155610, 5997, 420930}},
      {OperationKind::CO2_PAIR_READ, 0, 1, {311220, 11994, 841860}},
      {OperationKind::CUSTOM_POINTER, 255, 1, {190610, 7888, 455930}},
      {OperationKind::CUSTOM_READ, 255, 1, {692440, 27770, 1753720}},
      {OperationKind::CUSTOM_READ, 0, 256, {80053540, 3086240, 216428020}},
      {OperationKind::CUSTOM_WRITE, cmd::CUSTOM_FILTER_CO2, 1, {1358050, 335657, 12184650}},
      {OperationKind::CUSTOM_WRITE, cmd::CUSTOM_BUS_ADDRESS, 1, {2206100, 369424, 14359300}},
      {OperationKind::CUSTOM_WRITE, cmd::CUSTOM_INTERVAL_L, 1, {3027320, 683308, 20211160}},
      {OperationKind::CUSTOM_WRITE, cmd::CUSTOM_INTERVAL_H, 1, {3027320, 683308, 20211160}},
      {OperationKind::INTERVAL_WRITE, 0, 1, {2334880, 655538, 18457440}},
      {OperationKind::CO2_ADJUSTMENT_READ, 0, 1, {1696100, 67534, 4349300}},
      {OperationKind::CO2_CAL_POINTS_READ, 0, 1, {2318540, 91522, 6033020}},
      {OperationKind::CO2_ADJUSTMENT_WRITE, 0, 1, {3408540, 699084, 26123020}},
      {OperationKind::PART_NAME_WRITE, 0, 1, {21728800, 5370512, 194954400}},
      {OperationKind::AUTO_ADJUST_START, 0, 1, {2050490, 363427, 13938370}},
      {OperationKind::BEGIN, 0, 1, {5439430, 3077664, 55272040}},
      {OperationKind::PROBE, 0, 1, {622440, 23988, 1683720}},
      {OperationKind::RECOVER, 0, 1, {5439430, 3077664, 55272040}},
      {OperationKind::BUS_RESET, 0, 1, {3502110, 3001918, 50150880}},
      {OperationKind::PERSISTENT_RESYNC, 0, 1, {190794660, 7642476, 484238580}},
      {OperationKind::CO2_CHECKED_SAMPLE, 0, 1, {1159270, 45761, 3016510}},
  };
  for (uint8_t profile = 0; profile < 3; ++profile) {
    RequestedDelayBus bus;
    Config cfg = bus.config(true);
    setRequestedDelayProfile(cfg, profile);
    for (const Case& entry : cases) {
      TEST_ASSERT_EQUAL_UINT64(entry.expected[profile],
          requestedBound(cfg, entry.kind, entry.target, entry.count));
    }
    TEST_ASSERT_EQUAL_UINT32(0, bus.callbackCalls);
    TEST_ASSERT_EQUAL_UINT64(0, bus.requestedUs);
    EE871::EE871 dev;
    TEST_ASSERT_TRUE(dev.begin(cfg).ok());
  }
  // No adapter is needed for planning before begin().
  TEST_ASSERT_EQUAL_UINT64(155610,
      requestedBound(Config{}, OperationKind::CONTROL_READ, cmd::MAIN_TYPE_LO));
}

void test_requested_delay_bounds_reject_selectors_counts_and_ranges_without_output() {
  const Config cfg;
  struct Case { OperationKind kind; uint16_t target; size_t count; Err error; };
  const Case cases[] = {
      {static_cast<OperationKind>(255), 0, 1, Err::INVALID_PARAM},
      {OperationKind::CONTROL_READ, 16, 1, Err::INVALID_PARAM},
      {OperationKind::CONTROL_READ, cmd::MAIN_MV1_LO, 1, Err::NOT_SUPPORTED},
      {OperationKind::CONTROL_READ, cmd::MAIN_MV2_HI, 1, Err::NOT_SUPPORTED},
      {OperationKind::CUSTOM_POINTER, 256, 1, Err::OUT_OF_RANGE},
      {OperationKind::CUSTOM_READ, 256, 1, Err::OUT_OF_RANGE},
      {OperationKind::CUSTOM_WRITE, 256, 1, Err::OUT_OF_RANGE},
      {OperationKind::CUSTOM_READ, 0, 0, Err::INVALID_PARAM},
      {OperationKind::CUSTOM_READ, 0, 257, Err::OUT_OF_RANGE},
      {OperationKind::CUSTOM_READ, 255, 2, Err::OUT_OF_RANGE},
      {OperationKind::CUSTOM_READ, 1, 256, Err::OUT_OF_RANGE},
      {OperationKind::CUSTOM_READ, 0, static_cast<size_t>(-1), Err::OUT_OF_RANGE},
      {OperationKind::PART_NAME_WRITE, 0, 16, Err::INVALID_PARAM},
      {OperationKind::CO2_PAIR_READ, 0, 2, Err::INVALID_PARAM},
      {OperationKind::PERSISTENT_RESYNC, 0, 256, Err::INVALID_PARAM},
      {OperationKind::INTERVAL_WRITE, 1, 1, Err::INVALID_PARAM},
  };
  for (const Case& entry : cases) {
    OperationTimingBound out;
    out.requestedDelayUs = UINT64_MAX;
    const Status st = EE871::EE871::operationTimingBound(
        cfg, entry.kind, out, entry.target, entry.count);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(entry.error), static_cast<uint8_t>(st.code));
    TEST_ASSERT_EQUAL_UINT64(UINT64_MAX, out.requestedDelayUs);
  }
  for (uint8_t operation = 0; operation <= static_cast<uint8_t>(OperationKind::CO2_CHECKED_SAMPLE);
       ++operation) {
    const auto kind = static_cast<OperationKind>(operation);
    const uint16_t target = kind == OperationKind::CONTROL_READ ? cmd::MAIN_TYPE_LO : 0;
    OperationTimingBound out;
    out.requestedDelayUs = 123;
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::INVALID_PARAM),
        static_cast<uint8_t>(EE871::EE871::operationTimingBound(cfg, kind, out, target, 0).code));
    TEST_ASSERT_EQUAL_UINT64(123, out.requestedDelayUs);
    if (kind != OperationKind::CONTROL_READ && kind != OperationKind::CUSTOM_POINTER &&
        kind != OperationKind::CUSTOM_READ && kind != OperationKind::CUSTOM_WRITE) {
      TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::INVALID_PARAM),
          static_cast<uint8_t>(EE871::EE871::operationTimingBound(cfg, kind, out, 1).code));
      TEST_ASSERT_EQUAL_UINT64(123, out.requestedDelayUs);
    }
  }
}

void test_requested_delay_validation_agrees_with_begin_and_preserves_zero_waits() {
  using Change = void (*)(Config&);
  const Change invalid[] = {
      [](Config& c) { c.readNackRetries = 4; },
      [](Config& c) { c.longDelaySliceMs = 0; },
      [](Config& c) { c.longDelaySliceMs = 51; },
      [](Config& c) { c.deviceAddress = 8; },
      [](Config& c) { c.clockLowUs = 99; },
      [](Config& c) { c.clockHighUs = 99; },
      [](Config& c) { c.clockLowUs = 1000; c.clockHighUs = 1000; },
      [](Config& c) { c.clockLowUs = UINT16_MAX; c.clockHighUs = UINT16_MAX; },
      [](Config& c) { c.startHoldUs = 3; },
      [](Config& c) { c.stopHoldUs = 3; },
      [](Config& c) { c.bitTimeoutUs = 0; },
      [](Config& c) { c.byteTimeoutUs = 0; },
      [](Config& c) { c.bitTimeoutUs = 25001; },
      [](Config& c) { c.byteTimeoutUs = 35001; },
      [](Config& c) { c.byteTimeoutUs = 24999; },
      [](Config& c) { c.bitTimeoutUs = 1; c.byteTimeoutUs = 1890; },
      [](Config& c) { c.writeDelayMs = 5001; },
      [](Config& c) { c.intervalWriteDelayMs = 5001; },
      [](Config& c) { c.writeDelayMs = UINT32_MAX; },
      [](Config& c) { c.intervalWriteDelayMs = UINT32_MAX; },
      [](Config& c) { c.flashStretchTimeoutUs = 299999; },
      [](Config& c) { c.flashStretchTimeoutUs = 5000001; },
      [](Config& c) { c.flashStretchTimeoutUs = UINT32_MAX; },
  };
  for (Change change : invalid) {
    RequestedDelayBus bus;
    Config cfg = bus.config(true);
    change(cfg);
    OperationTimingBound out;
    out.requestedDelayUs = UINT64_MAX;
    const Status calculated = EE871::EE871::operationTimingBound(
        cfg, OperationKind::BEGIN, out);
    EE871::EE871 dev;
    const Status begun = dev.begin(cfg);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::INVALID_CONFIG),
                            static_cast<uint8_t>(calculated.code));
    assertSameStatus(begun, calculated);
    TEST_ASSERT_EQUAL_UINT64(UINT64_MAX, out.requestedDelayUs);
    TEST_ASSERT_EQUAL_UINT32(0, bus.callbackCalls);
  }
  for (uint8_t slice : {1, 50}) {
    RequestedDelayBus bus;
    Config cfg = bus.config(true);
    cfg.offlineThreshold = 0;
    cfg.longDelaySliceMs = slice;
    cfg.writeDelayMs = 0;
    cfg.intervalWriteDelayMs = 0;
    TEST_ASSERT_EQUAL_UINT64(1208050,
        requestedBound(cfg, OperationKind::CUSTOM_WRITE, cmd::CUSTOM_FILTER_CO2));
    TEST_ASSERT_EQUAL_UINT64(2034880, requestedBound(cfg, OperationKind::INTERVAL_WRITE));
    TEST_ASSERT_EQUAL_UINT32(0, bus.callbackCalls);
    TEST_ASSERT_EQUAL_UINT8(0, cfg.offlineThreshold);
    EE871::EE871 dev;
    TEST_ASSERT_TRUE(dev.begin(cfg).ok());
    TEST_ASSERT_EQUAL_UINT8(1, dev.getConfig().offlineThreshold);
    bus.record();
    TEST_ASSERT_TRUE(dev.writeCo2Filter(42).ok());
    TEST_ASSERT_TRUE(dev.writeMeasurementInterval(300).ok());
    TEST_ASSERT_EQUAL_UINT32(0, bus.taskDelayCalls);
    TEST_ASSERT_EQUAL_UINT32(0, bus.yieldCalls);
  }
}

void test_requested_delay_primitives_reach_their_hand_derived_bounds() {
  const uint64_t readExpected[] = {155610, 5997, 420930};
  const uint64_t pointerExpected[] = {190610, 7888, 455930};
  for (uint8_t profile = 0; profile < 3; ++profile) {
    RequestedDelayBus bus;
    Config cfg = bus.config();
    setRequestedDelayProfile(cfg, profile);
    EE871::EE871 dev;
    TEST_ASSERT_TRUE(dev.begin(cfg).ok());
    for (bool pointer : {false, true}) {
      if (profile == 0) {
        bus.record({{1, 25000}, {2, 25000}, {3, 8110}, {11, 25000}, {12, 8110},
                    {20, 25000}, {21, 8110}, {29, 25000}, {30, 8110}, {38, 25000}});
      } else if (profile == 1) {
        bus.record({{1, 1}, {2, 1}, {11, 1}, {20, 1}, {29, 1}, {38, 1}});
      } else {
        bus.record({{1, 25000}, {2, 17000}, {11, 17000}, {20, 17000},
                    {29, pointer ? 17000U : 25000U}, {38, 25000}});
      }
      uint8_t byte = 0;
      const Status st = pointer ? dev.setCustomPointer(255)
                                : dev.readControlByte(cmd::MAIN_TYPE_LO, byte);
      TEST_ASSERT_TRUE(st.ok());
      const uint64_t expected = pointer ? pointerExpected[profile] : readExpected[profile];
      TEST_ASSERT_EQUAL_UINT64(expected, bus.requestedUs);
      TEST_ASSERT_EQUAL_UINT64(expected, requestedBound(cfg,
          pointer ? OperationKind::CUSTOM_POINTER : OperationKind::CONTROL_READ,
          pointer ? 255 : cmd::MAIN_TYPE_LO));
    }
  }
  // A PEC error still consumes the complete read and ordinary STOP allowance.
  RequestedDelayBus bus;
  const Config cfg = bus.config();
  EE871::EE871 dev;
  TEST_ASSERT_TRUE(dev.begin(cfg).ok());
  bus.fake.setCorruptReadPec(true);
  bus.record({{1, 25000}, {2, 25000}, {3, 8110}, {11, 25000}, {12, 8110},
              {20, 25000}, {21, 8110}, {29, 25000}});
  uint8_t byte = 0;
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::PEC_MISMATCH),
      static_cast<uint8_t>(dev.readStatus(byte).code));
  TEST_ASSERT_EQUAL_UINT64(155610, bus.requestedUs);
}

void test_requested_delay_retry_bounds_cover_last_success_exhaustion_and_high_latch() {
  const uint64_t successful[] = {155610, 242220, 328830, 415440};
  const uint64_t exhausted[] = {85610, 172220, 258830, 345440};
  const uint64_t pairs[] = {311220, 484440, 657660, 830880};
  const uint64_t checked[] = {1159270, 1419100, 1678930, 1938760};
  for (uint8_t retries = 0; retries <= 3; ++retries) {
    for (bool exhaust : {false, true}) {
      RequestedDelayBus bus;
      Config cfg = bus.config();
      cfg.readNackRetries = retries;
      EE871::EE871 dev;
      TEST_ASSERT_TRUE(dev.begin(cfg).ok());
      bus.fake.nackNextReadMainCommand(cmd::MAIN_STATUS, retries + (exhaust ? 1 : 0));
      bus.record();
      for (uint8_t frame = 0; frame < retries; ++frame) bus.appendDefaultFrame(1);
      bus.appendDefaultFrame(exhaust ? 1 : 3);
      uint8_t status = 0;
      const Status st = dev.readStatus(status);
      TEST_ASSERT_EQUAL(!exhaust, st.ok());
      if (exhaust) TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::NACK), static_cast<uint8_t>(st.code));
      TEST_ASSERT_EQUAL_UINT64(exhaust ? exhausted[retries] : successful[retries], bus.requestedUs);
      TEST_ASSERT_EQUAL_UINT64(successful[retries],
          requestedBound(cfg, OperationKind::CONTROL_READ, cmd::MAIN_STATUS));
      TEST_ASSERT_EQUAL_UINT64(pairs[retries], requestedBound(cfg, OperationKind::CO2_PAIR_READ));
      TEST_ASSERT_EQUAL_UINT64(checked[retries], requestedBound(cfg, OperationKind::CO2_CHECKED_SAMPLE));
      TEST_ASSERT_EQUAL_UINT64(155610,
          requestedBound(cfg, OperationKind::CONTROL_READ, cmd::MAIN_TYPE_LO));
      TEST_ASSERT_EQUAL_UINT64(692440,
          requestedBound(cfg, OperationKind::CUSTOM_READ, cmd::CUSTOM_FILTER_CO2));
      TEST_ASSERT_EQUAL_UINT64(1358050,
          requestedBound(cfg, OperationKind::CUSTOM_WRITE, cmd::CUSTOM_FILTER_CO2));
      TEST_ASSERT_EQUAL_UINT64(5439430, requestedBound(cfg, OperationKind::BEGIN));
      TEST_ASSERT_EQUAL_UINT64(190794660, requestedBound(cfg, OperationKind::PERSISTENT_RESYNC));
      TEST_ASSERT_EQUAL_UINT32(retries, dev.readRetryDiagnostics().retries);
    }
  }
  for (bool fast : {false, true}) {
    RequestedDelayBus bus;
    Config cfg = bus.config();
    cfg.readNackRetries = 3;
    EE871::EE871 dev;
    TEST_ASSERT_TRUE(dev.begin(cfg).ok());
    const uint8_t highCommand = fast ? cmd::MAIN_MV3_HI : cmd::MAIN_MV4_HI;
    bus.fake.nackNextReadMainCommand(highCommand, 3);
    bus.record();
    bus.appendDefaultFrame(3); // Latched low byte is read only once.
    for (uint8_t frame = 0; frame < 3; ++frame) bus.appendDefaultFrame(1);
    bus.appendDefaultFrame(3);
    uint16_t value = 0;
    TEST_ASSERT_TRUE((fast ? dev.readCo2Fast(value) : dev.readCo2Average(value)).ok());
    TEST_ASSERT_EQUAL_UINT64(571050, bus.requestedUs);
    TEST_ASSERT_LESS_OR_EQUAL_UINT64(requestedBound(cfg, OperationKind::CO2_PAIR_READ), bus.requestedUs);
    TEST_ASSERT_EQUAL_UINT32(1, bus.fake.controlCount(fast ? 0xC1 : 0xE1));
    TEST_ASSERT_EQUAL_UINT32(4, bus.fake.controlCount(fast ? 0xD1 : 0xF1));
    TEST_ASSERT_EQUAL_UINT16(fast ? 600 : 650, value);
  }
}

void test_requested_delay_bounds_cover_failed_cleanup_veto_and_later_timeout() {
  for (uint8_t scenario = 0; scenario < 6; ++scenario) {
    RequestedDelayBus bus;
    Config cfg = bus.config();
    cfg.readNackRetries = 3;
    EE871::EE871 dev;
    TEST_ASSERT_TRUE(dev.begin(cfg).ok());
    bus.fake.nackNextReadMainCommand(cmd::MAIN_STATUS, scenario == 5 ? 1 : 4);
    bus.record();
    if (scenario < 3) bus.fake.vetoReadRetryOnCall(scenario + 1);
    if (scenario == 3) bus.fake.stretchClockReleaseAfter(11, 25001); // NACK cleanup timeout.
    if (scenario == 4) bus.fake.stretchClockReleaseAfter(2, 25001); // First byte timeout.
    if (scenario == 5) bus.fake.stretchClockReleaseAfter(13, 25001); // First retried byte.
    uint8_t byte = 0;
    const Status st = dev.readStatus(byte);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(scenario >= 4 ? Err::TIMEOUT : Err::NACK),
                            static_cast<uint8_t>(st.code));
    TEST_ASSERT_LESS_OR_EQUAL_UINT64(
        requestedBound(cfg, OperationKind::CONTROL_READ, cmd::MAIN_STATUS), bus.requestedUs);
    if (scenario < 3) {
      TEST_ASSERT_TRUE(dev.readRetryDiagnostics().retryVetoed);
      TEST_ASSERT_EQUAL_UINT64(scenario == 0 ? 2500 : 3500, bus.requestedUs);
    }
    if (scenario == 3) TEST_ASSERT_TRUE(dev.readRetryDiagnostics().cleanupBlocked);
    TEST_ASSERT_EQUAL_UINT32(scenario == 5 ? 1 : 0, dev.readRetryDiagnostics().retries);
  }
}

void test_requested_delay_verified_write_reaches_bound_including_flash_stop_and_quiet_wait() {
  for (bool taskWaits : {false, true}) {
    RequestedDelayBus bus;
    Config cfg = bus.config(taskWaits);
    cfg.longDelaySliceMs = 7;
    EE871::EE871 dev;
    TEST_ASSERT_TRUE(dev.begin(cfg).ok());
    bus.record();
    bus.appendDefaultFrame(4, 350000);
    bus.appendDefaultFrame(4);
    bus.appendDefaultFrame(3);
    bus.appendDefaultFrame(4);
    bus.appendDefaultFrame(3);
    TEST_ASSERT_TRUE(dev.writeCo2Filter(42).ok());
    TEST_ASSERT_EQUAL_UINT64(1358050, bus.requestedUs);
    TEST_ASSERT_EQUAL_UINT64(1358050,
        requestedBound(cfg, OperationKind::CUSTOM_WRITE, cmd::CUSTOM_FILTER_CO2));
    TEST_ASSERT_EQUAL_UINT32(taskWaits ? 22 : 0, bus.taskDelayCalls);
    TEST_ASSERT_EQUAL_UINT32(taskWaits ? 22 : 0, bus.yieldCalls);
  }
  RequestedDelayBus bus;
  const Config cfg = bus.config(true);
  EE871::EE871 dev;
  TEST_ASSERT_TRUE(dev.begin(cfg).ok());
  bus.record();
  bus.appendDefaultFrame(4, 350001);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::TIMEOUT),
      static_cast<uint8_t>(dev.writeCo2Filter(42).code));
  TEST_ASSERT_EQUAL_UINT64(515410, bus.requestedUs);
  TEST_ASSERT_LESS_OR_EQUAL_UINT64(
      requestedBound(cfg, OperationKind::CUSTOM_WRITE, cmd::CUSTOM_FILTER_CO2), bus.requestedUs);
  TEST_ASSERT_TRUE(dev.persistentConfigDirty());
  TEST_ASSERT_EQUAL_UINT32(0, bus.taskDelayCalls);
}

void test_requested_delay_compound_bounds_cover_executed_operations_and_failures() {
  struct Case { OperationKind kind; uint16_t target; uint32_t writes; uint32_t pointers;
                uint32_t reads; uint32_t quietMs; };
  const Case cases[] = {
      {OperationKind::CUSTOM_WRITE, cmd::CUSTOM_BUS_ADDRESS, 1, 4, 4, 150},
      {OperationKind::CUSTOM_WRITE, cmd::CUSTOM_OPERATING_MODE, 1, 2, 2, 150},
      {OperationKind::CUSTOM_WRITE, cmd::CUSTOM_CO2_INTERVAL_FACTOR, 1, 2, 2, 150},
      {OperationKind::CUSTOM_WRITE, cmd::CUSTOM_FILTER_CO2, 1, 2, 2, 150},
      {OperationKind::INTERVAL_WRITE, 0, 2, 2, 4, 300},
      {OperationKind::CUSTOM_WRITE, cmd::CUSTOM_INTERVAL_L, 2, 4, 6, 300},
      {OperationKind::CUSTOM_WRITE, cmd::CUSTOM_INTERVAL_H, 2, 4, 6, 300},
      {OperationKind::CO2_ADJUSTMENT_WRITE, 0, 2, 6, 6, 300},
      {OperationKind::PART_NAME_WRITE, 0, 16, 32, 32, 2400},
      {OperationKind::AUTO_ADJUST_START, 0, 1, 4, 4, 150},
      {OperationKind::CO2_ADJUSTMENT_READ, 0, 0, 4, 6, 0},
      {OperationKind::CO2_CAL_POINTS_READ, 0, 0, 4, 10, 0},
  };
  for (uint8_t profile : {0, 2}) {
    for (uint8_t i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i) {
      const Case& entry = cases[i];
      RequestedDelayBus bus;
      Config cfg = bus.config(true);
      setRequestedDelayProfile(cfg, profile);
      cfg.readNackRetries = 3;
      bus.fake.setDeviceAddress(cfg.deviceAddress);
      EE871::EE871 dev;
      TEST_ASSERT_TRUE(dev.begin(cfg).ok());
      const uint32_t pointersBefore = bus.fake.controlCount(0x50);
      const uint32_t readsBefore = bus.fake.controlCount(0x51);
      bus.record();
      uint8_t name[16] = {};
      int16_t offset = 0;
      uint16_t lower = 0, upper = 0;
      Status st;
      switch (i) {
        case 0: st = dev.writeBusAddress(3); break;
        case 1: st = dev.writeOperatingMode(1); break;
        case 2: st = dev.writeCo2IntervalFactor(-2); break;
        case 3: st = dev.writeCo2Filter(42); break;
        case 4: st = dev.writeMeasurementInterval(300); break;
        case 5: st = dev.customWrite(cmd::CUSTOM_INTERVAL_L, 151); break;
        case 6: st = dev.customWrite(cmd::CUSTOM_INTERVAL_H, 1); break;
        case 7: st = dev.writeCo2Offset(-123); break;
        case 8: st = dev.writePartName(name); break;
        case 9: st = dev.startAutoAdjust(); break;
        case 10: st = dev.readCo2Offset(offset); break;
        default: st = dev.readCo2CalPoints(lower, upper); break;
      }
      TEST_ASSERT_TRUE(st.ok());
      TEST_ASSERT_LESS_OR_EQUAL_UINT64(requestedBound(cfg, entry.kind, entry.target), bus.requestedUs);
      TEST_ASSERT_EQUAL_UINT32(entry.writes, bus.fake.controlCount(0x10));
      TEST_ASSERT_EQUAL_UINT32(entry.pointers, bus.fake.controlCount(0x50) - pointersBefore);
      TEST_ASSERT_EQUAL_UINT32(entry.reads, bus.fake.controlCount(0x51) - readsBefore);
      TEST_ASSERT_EQUAL_UINT32(0, dev.readRetryDiagnostics().retries);
      const uint32_t quietMs = profile == 0 ? entry.quietMs
          : (i == 4 || i == 5 || i == 6 ? 5000U : entry.writes * 5000U);
      TEST_ASSERT_EQUAL_UINT32(quietMs / 10U, bus.taskDelayCalls);
      TEST_ASSERT_EQUAL_UINT32(bus.taskDelayCalls, bus.yieldCalls);
    }
  }
  // Late failures retain all earlier requests, waits, and readback work.
  for (uint8_t scenario = 0; scenario < 4; ++scenario) {
    RequestedDelayBus bus;
    const Config cfg = bus.config(true);
    EE871::EE871 dev;
    TEST_ASSERT_TRUE(dev.begin(cfg).ok());
    bus.record();
    if (scenario == 0) bus.fake.corruptNextCustomReadPec(cmd::CUSTOM_INTERVAL_H);
    if (scenario == 1) bus.fake.failNextWriteToAddress(cmd::CUSTOM_CO2_GAIN_H);
    if (scenario == 2) bus.fake.failNextWriteToAddress(cmd::CUSTOM_PART_NAME_START + 15);
    if (scenario == 3) bus.fake.setMemory(cmd::CUSTOM_AUTO_ADJUST, 1);
    uint8_t name[16] = {};
    Status st;
    if (scenario == 0) st = dev.writeMeasurementInterval(300);
    if (scenario == 1) st = dev.writeCo2Gain(100);
    if (scenario == 2) st = dev.writePartName(name);
    if (scenario == 3) st = dev.startAutoAdjust();
    const OperationKind kinds[] = {OperationKind::INTERVAL_WRITE, OperationKind::CO2_ADJUSTMENT_WRITE,
                                   OperationKind::PART_NAME_WRITE, OperationKind::AUTO_ADJUST_START};
    const Err errors[] = {Err::PEC_MISMATCH, Err::NACK, Err::NACK, Err::BUSY};
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(errors[scenario]), static_cast<uint8_t>(st.code));
    TEST_ASSERT_LESS_OR_EQUAL_UINT64(requestedBound(cfg, kinds[scenario]), bus.requestedUs);
    if (scenario == 3) TEST_ASSERT_EQUAL_UINT32(0, bus.fake.controlCount(0x10));
  }
}

void test_requested_delay_lifecycle_bounds_include_reset_identity_and_capabilities() {
  for (uint8_t operation = 0; operation < 4; ++operation) {
    RequestedDelayBus bus;
    Config cfg = bus.config();
    cfg.readNackRetries = 3;
    EE871::EE871 dev;
    if (operation != 0) TEST_ASSERT_TRUE(dev.begin(cfg).ok());
    const uint32_t pointersBefore = bus.fake.controlCount(0x50);
    const uint32_t readsBefore = bus.fake.controlCount(0x51);
    bus.record();
    if (operation != 1) {
      // Nine reset releases and its STOP all reach the flash allowance.
      for (uint32_t release = 1; release <= 10; ++release) {
        bus.stretches[bus.stretchCount++] = {release, 350000};
      }
      bus.scheduledReleases = 10;
    }
    if (operation != 3) {
      for (uint8_t frame = 0; frame < 4; ++frame) bus.appendDefaultFrame(3);
      if (operation != 1) {
        for (uint8_t pass = 0; pass < 2; ++pass) {
          bus.appendDefaultFrame(4);
          for (uint8_t frame = 0; frame < 3; ++frame) bus.appendDefaultFrame(3);
        }
      }
    }
    if (operation == 0) bus.fake.releaseSdaAfterClockRises(9);
    Status st;
    if (operation == 0) st = dev.begin(cfg);
    if (operation == 1) st = dev.probe();
    if (operation == 2) st = dev.recover();
    if (operation == 3) st = dev.busReset();
    TEST_ASSERT_TRUE(st.ok());
    const OperationKind kinds[] = {OperationKind::BEGIN, OperationKind::PROBE,
                                   OperationKind::RECOVER, OperationKind::BUS_RESET};
    const uint64_t expected[] = {5439430, 622440, 5439430, 3502110};
    TEST_ASSERT_EQUAL_UINT64(expected[operation], bus.requestedUs);
    TEST_ASSERT_EQUAL_UINT64(expected[operation], requestedBound(cfg, kinds[operation]));
    TEST_ASSERT_EQUAL_UINT32(operation == 0 || operation == 2 ? 2 : 0,
        bus.fake.controlCount(0x50) - pointersBefore);
    TEST_ASSERT_EQUAL_UINT32(operation == 0 || operation == 2 ? 6 : 0,
        bus.fake.controlCount(0x51) - readsBefore);
  }
  for (uint8_t fault = 0; fault < 3; ++fault) {
    RequestedDelayBus bus;
    const Config cfg = bus.config();
    if (fault == 0) bus.fake.setDevicePresent(false);
    if (fault == 1) bus.fake.setHoldSclLow(true);
    if (fault == 2) bus.fake.setMemory(cmd::CUSTOM_SPECIAL_FEATURES, 0x80);
    EE871::EE871 dev;
    TEST_ASSERT_FALSE(dev.begin(cfg).ok());
    TEST_ASSERT_FALSE(dev.isInitialized());
    TEST_ASSERT_LESS_OR_EQUAL_UINT64(requestedBound(cfg, OperationKind::BEGIN), bus.requestedUs);
  }
}

void test_requested_delay_checked_sample_bound_covers_optional_error_detail_and_failures() {
  for (bool fast : {false, true}) {
    for (uint8_t outcome = 0; outcome < 4; ++outcome) {
      RequestedDelayBus bus;
      Config cfg = bus.config();
      cfg.readNackRetries = 3;
      if (outcome == 3) {
        bus.fake.setMemory(cmd::CUSTOM_OPERATING_FUNCTIONS,
            bus.fake.memory(cmd::CUSTOM_OPERATING_FUNCTIONS) & ~cmd::FEATURE_ERROR_CODE);
      }
      EE871::EE871 dev;
      TEST_ASSERT_TRUE(dev.begin(cfg).ok());
      if (outcome != 0) bus.fake.setStatus(cmd::STATUS_CO2_ERROR_MASK);
      bus.fake.setMemory(cmd::CUSTOM_ERROR_CODE, 201);
      if (outcome == 2) bus.fake.corruptNextCustomReadPec(cmd::CUSTOM_ERROR_CODE);
      const uint32_t pointersBefore = bus.fake.controlCount(0x50);
      bus.record();
      Co2ReadResult result;
      const Status st = fast ? dev.readCo2FastSample(result) : dev.readCo2AverageSample(result);
      TEST_ASSERT_EQUAL(outcome == 0, st.ok());
      TEST_ASSERT_TRUE(result.valueValid);
      TEST_ASSERT_TRUE(result.statusValid);
      TEST_ASSERT_EQUAL(outcome == 1 || outcome == 2, result.errorCodeReadAttempted);
      TEST_ASSERT_EQUAL_UINT32(outcome == 1 ? 2 : outcome == 2 ? 1 : 0,
          bus.fake.controlCount(0x50) - pointersBefore);
      TEST_ASSERT_LESS_OR_EQUAL_UINT64(requestedBound(cfg, OperationKind::CO2_CHECKED_SAMPLE), bus.requestedUs);
      TEST_ASSERT_EQUAL_UINT64(1938760, requestedBound(cfg, OperationKind::CO2_CHECKED_SAMPLE));
    }
  }
}

void test_requested_delay_resync_bound_covers_no_targets_and_all_256_targets() {
  RequestedDelayBus bus;
  Config cfg = bus.config();
  cfg.writeDelayMs = 0;
  cfg.intervalWriteDelayMs = 0;
  EE871::EE871 dev;
  TEST_ASSERT_TRUE(dev.begin(cfg).ok());
  uint32_t pointersBefore = bus.fake.controlCount(0x50);
  uint32_t readsBefore = bus.fake.controlCount(0x51);
  bus.record();
  TEST_ASSERT_TRUE(dev.resyncPersistentConfig().ok());
  TEST_ASSERT_EQUAL_UINT32(8, bus.fake.controlCount(0x50) - pointersBefore);
  TEST_ASSERT_EQUAL_UINT32(46, bus.fake.controlCount(0x51) - readsBefore);
  TEST_ASSERT_EQUAL_UINT64(354240, bus.requestedUs);
  TEST_ASSERT_LESS_OR_EQUAL_UINT64(requestedBound(cfg, OperationKind::PERSISTENT_RESYNC), bus.requestedUs);

  // Fail verification after each same-value write through the public API.
  // This retains every target while preserving valid support/baseline fields.
  bus.fake.setMemory(5, 1);
  bus.fake.setMemory(6, 8);
  for (uint16_t address = 0; address < 256; ++address) {
    const uint8_t target = static_cast<uint8_t>(address);
    bus.fake.corruptReadPecAfterNextWrite(target);
    const Status st = dev.customWrite(target, bus.fake.memory(target));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::PEC_MISMATCH), static_cast<uint8_t>(st.code));
    TEST_ASSERT_TRUE(dev.persistentConfigDirty());
  }
  const Status original = dev.persistentConfigDirtyError();
  const auto evidence = dev.getLastPersistentOperation();
  for (bool failLast : {true, false}) {
    if (failLast) bus.fake.corruptNextCustomReadPec(255, 1);
    pointersBefore = bus.fake.controlCount(0x50);
    readsBefore = bus.fake.controlCount(0x51);
    bus.record();
    const Status st = dev.resyncPersistentConfig();
    TEST_ASSERT_EQUAL(!failLast, st.ok());
    TEST_ASSERT_EQUAL_UINT32(534, bus.fake.controlCount(0x50) - pointersBefore);
    TEST_ASSERT_EQUAL_UINT32(572, bus.fake.controlCount(0x51) - readsBefore);
    TEST_ASSERT_EQUAL_UINT64(7954940, bus.requestedUs);
    TEST_ASSERT_EQUAL_UINT64(190794660, requestedBound(cfg, OperationKind::PERSISTENT_RESYNC));
    TEST_ASSERT_LESS_OR_EQUAL_UINT64(requestedBound(cfg, OperationKind::PERSISTENT_RESYNC), bus.requestedUs);
    TEST_ASSERT_EQUAL(failLast, dev.persistentConfigDirty());
    if (failLast) assertSameStatus(original, dev.persistentConfigDirtyError());
    assertSamePersistentOperation(evidence, dev.getLastPersistentOperation());
  }
}

void test_requested_delay_queries_preserve_state_config_health_and_persistent_evidence() {
  for (uint8_t state = 0; state < 4; ++state) {
    RequestedDelayBus bus;
    Config cfg = bus.config(true);
    cfg.readNackRetries = 1;
    cfg.offlineThreshold = state == 3 ? 1 : 5;
    EE871::EE871 dev;
    if (state != 0) {
      TEST_ASSERT_TRUE(dev.begin(cfg).ok());
      dev.tick(1234);
      bus.fake.nackNextReadMainCommand(cmd::MAIN_STATUS);
      uint8_t status = 0;
      TEST_ASSERT_TRUE(dev.readStatus(status).ok());
      bus.fake.corruptReadPecAfterNextWrite(cmd::CUSTOM_FILTER_CO2);
      TEST_ASSERT_FALSE(dev.writeCo2Filter(42).ok());
      if (state == 1) TEST_ASSERT_TRUE(dev.readStatus(status).ok());
    }
    const DriverState expected[] = {DriverState::UNINIT, DriverState::READY,
                                    DriverState::DEGRADED, DriverState::OFFLINE};
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(expected[state]), static_cast<uint8_t>(dev.state()));
    const SettingsSnapshot before = dev.getSettings();
    const auto evidence = dev.getLastPersistentOperation();
    bus.record();
    for (uint8_t repeat = 0; repeat < 3; ++repeat) {
      for (uint8_t operation = 0; operation <= static_cast<uint8_t>(OperationKind::CO2_CHECKED_SAMPLE);
           ++operation) {
        const auto kind = static_cast<OperationKind>(operation);
        const uint16_t target = kind == OperationKind::CONTROL_READ ? cmd::MAIN_STATUS : 0;
        (void)requestedBound(cfg, kind, target);
      }
    }
    TEST_ASSERT_EQUAL_UINT32(0, bus.callbackCalls);
    TEST_ASSERT_EQUAL_UINT64(0, bus.requestedUs);
    const SettingsSnapshot after = dev.getSettings();
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(before.state), static_cast<uint8_t>(after.state));
    TEST_ASSERT_EQUAL(before.initialized, after.initialized);
    TEST_ASSERT_EQUAL_UINT32(before.nowMs, after.nowMs);
    TEST_ASSERT_EQUAL_UINT32(before.lastOkMs, after.lastOkMs);
    TEST_ASSERT_EQUAL_UINT32(before.lastErrorMs, after.lastErrorMs);
    TEST_ASSERT_EQUAL_UINT8(before.consecutiveFailures, after.consecutiveFailures);
    TEST_ASSERT_EQUAL_UINT32(before.totalSuccess, after.totalSuccess);
    TEST_ASSERT_EQUAL_UINT32(before.totalFailures, after.totalFailures);
    TEST_ASSERT_EQUAL_HEX8(before.operatingFunctions, after.operatingFunctions);
    TEST_ASSERT_EQUAL_HEX8(before.operatingModeSupport, after.operatingModeSupport);
    TEST_ASSERT_EQUAL_HEX8(before.specialFeatures, after.specialFeatures);
    assertSameStatus(before.lastError, after.lastError);
    TEST_ASSERT_EQUAL(before.persistentConfigDirty, after.persistentConfigDirty);
    assertSameStatus(before.persistentConfigDirtyError, after.persistentConfigDirtyError);
    TEST_ASSERT_EQUAL_UINT32(before.readRetry.controlNacks, after.readRetry.controlNacks);
    TEST_ASSERT_EQUAL_UINT32(before.readRetry.retries, after.readRetry.retries);
    TEST_ASSERT_EQUAL_UINT32(before.readRetry.recovered, after.readRetry.recovered);
    TEST_ASSERT_EQUAL_UINT32(before.readRetry.exhausted, after.readRetry.exhausted);
    TEST_ASSERT_EQUAL_UINT8(before.readRetry.lastControlByte, after.readRetry.lastControlByte);
    TEST_ASSERT_EQUAL_UINT8(before.readRetry.lastRetriesUsed, after.readRetry.lastRetriesUsed);
    TEST_ASSERT_EQUAL(before.readRetry.cleanupBlocked, after.readRetry.cleanupBlocked);
    TEST_ASSERT_EQUAL(before.readRetry.retryVetoed, after.readRetry.retryVetoed);
    TEST_ASSERT_EQUAL(before.readRetry.lastRecovered, after.readRetry.lastRecovered);
    assertSameStatus(before.readRetry.lastError, after.readRetry.lastError);
    assertSameStatus(before.readRetry.lastCleanupError, after.readRetry.lastCleanupError);
    // Compare fields rather than unspecified structure padding.
    const Config& a = before.config;
    const Config& b = after.config;
    TEST_ASSERT_TRUE(a.setScl == b.setScl && a.setSda == b.setSda);
    TEST_ASSERT_TRUE(a.readScl == b.readScl && a.readSda == b.readSda);
    TEST_ASSERT_TRUE(a.delayUs == b.delayUs && a.busUser == b.busUser);
    TEST_ASSERT_TRUE(a.delayMs == b.delayMs && a.yield == b.yield);
    TEST_ASSERT_TRUE(a.allowReadRetry == b.allowReadRetry);
    TEST_ASSERT_EQUAL_UINT8(a.deviceAddress, b.deviceAddress);
    TEST_ASSERT_EQUAL_UINT16(a.clockLowUs, b.clockLowUs);
    TEST_ASSERT_EQUAL_UINT16(a.clockHighUs, b.clockHighUs);
    TEST_ASSERT_EQUAL_UINT16(a.startHoldUs, b.startHoldUs);
    TEST_ASSERT_EQUAL_UINT16(a.stopHoldUs, b.stopHoldUs);
    TEST_ASSERT_EQUAL_UINT32(a.bitTimeoutUs, b.bitTimeoutUs);
    TEST_ASSERT_EQUAL_UINT32(a.byteTimeoutUs, b.byteTimeoutUs);
    TEST_ASSERT_EQUAL_UINT32(a.flashStretchTimeoutUs, b.flashStretchTimeoutUs);
    TEST_ASSERT_EQUAL_UINT32(a.writeDelayMs, b.writeDelayMs);
    TEST_ASSERT_EQUAL_UINT32(a.intervalWriteDelayMs, b.intervalWriteDelayMs);
    TEST_ASSERT_EQUAL_UINT8(a.offlineThreshold, b.offlineThreshold);
    TEST_ASSERT_EQUAL_UINT8(a.readNackRetries, b.readNackRetries);
    TEST_ASSERT_EQUAL_UINT8(a.longDelaySliceMs, b.longDelaySliceMs);
    assertSamePersistentOperation(evidence, dev.getLastPersistentOperation());
  }
}

static void legacySetScl(bool, void*) {}
static void legacySetSda(bool, void*) {}
static bool legacyReadScl(void*) { return true; }
static bool legacyReadSda(void*) { return true; }
static void legacyDelayUs(uint32_t, void*) {}
static bool legacyAllowRetry(void*) { return true; }

void test_legacy_config_aggregate_retains_original_member_bindings() {
  static int context = 0;
  constexpr Config legacy{
      legacySetScl, legacySetSda, legacyReadScl, legacyReadSda, legacyDelayUs,
      &context, 3, 110, 120, 5, 6, 24000, 34000, 123, 456, 7, 400000, 2, legacyAllowRetry};
  static_assert(std::is_aggregate_v<Config>);
  static_assert(legacy.setScl == legacySetScl && legacy.setSda == legacySetSda);
  static_assert(legacy.readScl == legacyReadScl && legacy.readSda == legacyReadSda);
  static_assert(legacy.delayUs == legacyDelayUs && legacy.busUser == &context);
  static_assert(legacy.deviceAddress == 3 && legacy.clockLowUs == 110 && legacy.clockHighUs == 120);
  static_assert(legacy.startHoldUs == 5 && legacy.stopHoldUs == 6);
  static_assert(legacy.bitTimeoutUs == 24000 && legacy.byteTimeoutUs == 34000);
  static_assert(legacy.writeDelayMs == 123 && legacy.intervalWriteDelayMs == 456);
  static_assert(legacy.offlineThreshold == 7 && legacy.flashStretchTimeoutUs == 400000);
  static_assert(legacy.readNackRetries == 2 && legacy.allowReadRetry == legacyAllowRetry);
  static_assert(legacy.delayMs == nullptr && legacy.yield == nullptr && legacy.longDelaySliceMs == 10);
}

static void assertPointerFrame(const FakeE2Transport::Frame& frame, uint8_t address, uint8_t pec) {
  TEST_ASSERT_EQUAL_HEX8(0x50, frame.control);
  TEST_ASSERT_EQUAL_HEX8(0, frame.address);
  TEST_ASSERT_EQUAL_HEX8(address, frame.data);
  TEST_ASSERT_EQUAL_HEX8(pec, frame.pec);
  TEST_ASSERT_EQUAL_UINT8(36, frame.clocks);
  TEST_ASSERT_TRUE(frame.stopUs > frame.stopRiseUs);
}

static void assertUnconfirmed(const Status& st, int32_t detail) {
  assertSameStatus(Status::Error(Err::E2_ERROR, "Custom read not confirmed", detail), st);
}

// D04-001. A valid response PEC alone cannot identify the register.
void test_dropped_pointer_cannot_authorize_offset_or_gain() {
  for (bool gain : {false, true}) {
    for (uint8_t skip = 0; skip < 2; ++skip) {
      FakeE2Transport fake;
      EE871::EE871 dev;
      fake.setMemory(3, 0);
      fake.setMemory(4, 8);
      TEST_ASSERT_TRUE(beginFakeDevice(dev, fake).ok());
      uint8_t value = 0;
      TEST_ASSERT_TRUE(dev.customRead(3, value).ok());
      TEST_ASSERT_EQUAL_UINT8(4, fake.pointer());
      fake.clearFrames();
      fake.dropPointerFrames(1, skip);
      const Status st = gain ? dev.writeCo2Gain(0x1234) : dev.writeCo2Offset(0x1234);
      assertUnconfirmed(st, skip ? 0x0308 : 0x0300);
      TEST_ASSERT_EQUAL_UINT32(4, fake.frameCount);
      assertPointerFrame(fake.frames[0], 3, 0x53);
      assertPointerFrame(fake.frames[2], 3, 0x53);
      TEST_ASSERT_EQUAL_UINT32(0, fake.controlCount(0x10));
      const auto evidence = dev.getLastPersistentOperation();
      TEST_ASSERT_EQUAL_HEX16(0, evidence.attemptedMask);
      TEST_ASSERT_EQUAL_HEX16(0, evidence.possibleEffectMask);
      TEST_ASSERT_FALSE(dev.persistentConfigDirty());
      for (uint8_t i = 0x58; i <= 0x5B; ++i) TEST_ASSERT_EQUAL_UINT8(0, fake.memory(i));
      TEST_ASSERT_EQUAL_UINT32(0, dev.totalFailures());
      TEST_ASSERT_TRUE((gain ? dev.writeCo2Gain(1) : dev.writeCo2Offset(1)).code == Err::NOT_SUPPORTED);
      TEST_ASSERT_EQUAL_UINT32(0, fake.controlCount(0x10));
      fake.setMemory(3, 8);
      TEST_ASSERT_TRUE((gain ? dev.writeCo2Gain(1) : dev.writeCo2Offset(1)).ok());
      TEST_ASSERT_EQUAL_UINT32(2, fake.controlCount(0x10));
    }
  }
}

void test_custom_block_and_interval_require_two_matching_passes() {
  for (uint8_t skip = 0; skip < 2; ++skip) {
    FakeE2Transport fake;
    EE871::EE871 dev;
    TEST_ASSERT_TRUE(beginFakeDevice(dev, fake).ok());
    fake.setMemory(0xC6, 0x23);
    fake.setMemory(0xC7, 1);
    fake.setMemory(0xC8, 0x23);
    fake.setMemory(0xC9, 2);
    uint8_t data[2] = {};
    fake.clearFrames();
    TEST_ASSERT_TRUE(dev.customRead(0xC6, data, 2).ok());
    TEST_ASSERT_EQUAL_UINT32(6, fake.frameCount);
    for (size_t start : {0U, 3U}) {
      assertPointerFrame(fake.frames[start], 0xC6, 0x16);
      TEST_ASSERT_EQUAL_HEX8(0x51, fake.frames[start + 1].control);
      TEST_ASSERT_EQUAL_HEX8(0x51, fake.frames[start + 2].control);
    }
    fake.dropPointerFrames(1, skip);
    assertUnconfirmed(dev.customRead(0xC6, data, 2), skip ? 0xC702 : 0xC701);
    TEST_ASSERT_TRUE(dev.setCustomPointer(0xC8).ok());
    fake.dropPointerFrames(1, skip);
    uint16_t interval = 0xFFFF;
    assertUnconfirmed(dev.readMeasurementInterval(interval), skip ? 0xC702 : 0xC701);
    TEST_ASSERT_EQUAL_HEX16(0xFFFF, interval);
    TEST_ASSERT_TRUE(dev.setCustomPointer(0xC8).ok());
    fake.dropPointerFrames(1, skip);
    assertUnconfirmed(dev.customRead(0xC7, data[0]), skip ? 0xC723 : 0xC701);
    TEST_ASSERT_TRUE(dev.setCustomPointer(0xC8).ok());
    fake.dropPointerFrames(1, skip);
    assertUnconfirmed(dev.customWrite(0xC6, 0x34), skip ? 0xC723 : 0xC701);
    TEST_ASSERT_EQUAL_UINT32(0, fake.controlCount(0x10));
    TEST_ASSERT_EQUAL_HEX16(1, dev.getLastPersistentOperation().requestedValidMask);
    TEST_ASSERT_EQUAL_UINT32(0, dev.totalFailures());
  }
}

void test_dropped_readback_pointer_never_verifies_an_unconfirmed_byte() {
  for (uint8_t skip = 0; skip < 2; ++skip) {
    FakeE2Transport fake;
    EE871::EE871 dev;
    TEST_ASSERT_TRUE(beginFakeDevice(dev, fake).ok());
    // The write itself moves the old pointer to D4h.
    fake.setMemory(0xD4, 42);
    TEST_ASSERT_TRUE(dev.setCustomPointer(0xD3).ok());
    fake.dropNextWriteCommitToAddress(0xD3);
    fake.dropPointerFrames(1, skip);
    const Status st = dev.writeCo2Filter(42);
    assertUnconfirmed(st, skip ? 0xD32A : 0xD300);
    const auto evidence = dev.getLastPersistentOperation();
    TEST_ASSERT_TRUE(evidence.effect() == PersistentEffect::ACKNOWLEDGED);
    TEST_ASSERT_EQUAL_HEX16(0, evidence.observedValidMask);
    TEST_ASSERT_EQUAL_HEX16(0, evidence.matchedMask);
    assertDirtyWithOriginalError(dev, st);
    TEST_ASSERT_EQUAL_UINT32(0, dev.totalFailures());
    fake.setMemory(0xC8, 0xBC);
    fake.setMemory(0xC9, 3);
    TEST_ASSERT_TRUE(dev.setCustomPointer(0xC6).ok());
    fake.dropPointerFrames(1, skip);
    assertUnconfirmed(dev.writeMeasurementInterval(700), skip ? 0xC703 : 0xC702);
    TEST_ASSERT_EQUAL_HEX16(1, dev.getLastPersistentOperation().observedValidMask);
    TEST_ASSERT_EQUAL_HEX16(1, dev.getLastPersistentOperation().matchedMask);
    assertDirtyWithOriginalError(dev, st);
    // Neither byte has confirmation if the first pass ends with a bad PEC.
    fake.corruptReadPecAfterNextWrite(0xC7);
    TEST_ASSERT_TRUE(dev.writeMeasurementInterval(700).code == Err::PEC_MISMATCH);
    TEST_ASSERT_EQUAL_HEX16(0, dev.getLastPersistentOperation().observedValidMask);
    TEST_ASSERT_EQUAL_HEX16(0, dev.getLastPersistentOperation().matchedMask);
    assertDirtyWithOriginalError(dev, st);
  }
}

void test_dropped_feature_pointer_fails_startup_and_recovery_closed() {
  for (uint8_t skip = 0; skip < 2; ++skip) {
    FakeE2Transport fake;
    EE871::EE871 dev;
    fake.dropPointerFrames(1, skip);
    assertUnconfirmed(beginFakeDevice(dev, fake), skip ? 0x0700 : 0x07F7);
    TEST_ASSERT_FALSE(dev.isInitialized());
    TEST_ASSERT_FALSE(dev.hasSerialNumber());
    TEST_ASSERT_TRUE(beginFakeDevice(dev, fake).ok());
    TEST_ASSERT_EQUAL_UINT32(0, dev.totalSuccess());
    fake.dropPointerFrames(1, skip);
    assertUnconfirmed(dev.recover(), skip ? 0x0700 : 0x07F7);
    TEST_ASSERT_TRUE(dev.state() == DriverState::OFFLINE);
    TEST_ASSERT_FALSE(dev.hasSerialNumber());
    TEST_ASSERT_FALSE(dev.hasAutoAdjust());
    TEST_ASSERT_EQUAL_UINT32(1, dev.totalFailures());
    TEST_ASSERT_EQUAL_UINT32(0, dev.totalSuccess());
  }
}

void test_checked_error_code_requires_matching_pointer_reads() {
  for (uint8_t skip = 0; skip < 2; ++skip) {
    FakeE2Transport fake;
    EE871::EE871 dev;
    TEST_ASSERT_TRUE(beginFakeDevice(dev, fake).ok());
    fake.setStatus(8);
    fake.setMemory(0xC1, 200);
    fake.dropPointerFrames(1, skip);
    Co2ReadResult out;
    // The code can also change by itself, so the error of the sensor stays the first one.
    const Status st = dev.readCo2FastSample(out);
    TEST_ASSERT_TRUE(st.code == Err::CO2_SENSOR_ERROR);
    TEST_ASSERT_EQUAL_INT32(8, st.detail);
    assertUnconfirmed(out.errorCodeReadStatus, skip ? 0xC100 : 0xC1C8);
    TEST_ASSERT_TRUE(out.valueValid && out.statusValid && out.co2Error);
    TEST_ASSERT_TRUE(out.errorCodeReadAttempted);
    TEST_ASSERT_FALSE(out.errorCodeValid || out.ppmValid);
    TEST_ASSERT_EQUAL_UINT32(7, dev.totalSuccess());
    TEST_ASSERT_EQUAL_UINT32(0, dev.totalFailures());
  }
}

// D04-002
void test_stop_requires_clock_high_on_both_sides_of_sda_rise() {
  using Fault = FakeE2Transport::StopFault;
  for (Fault when : {Fault::FIRST_HOLD, Fault::UNTIL_RISE, Fault::SDA_RISE}) {
    const uint8_t cases[] = {0x71, 0x50, 0x10};
    for (uint8_t control : cases) {
      FakeE2Transport fake;
      EE871::EE871 dev;
      TEST_ASSERT_TRUE(beginFakeDevice(dev, fake).ok());
      fake.holdClockAtStop(control, when);
      Co2ReadResult out;
      const Status st = control == 0x71 ? dev.readCo2FastSample(out)
                        : control == 0x50 ? dev.setCustomPointer(2) : dev.customWrite(0xD3, 42);
      assertSameStatus(Status::Error(Err::BUS_STUCK, "SCL fell during STOP"), st);
      TEST_ASSERT_TRUE(fake.masterSdaReleased() && fake.masterSclReleased());
      TEST_ASSERT_EQUAL_UINT32(1, dev.totalFailures());
      TEST_ASSERT_TRUE(dev.state() == DriverState::DEGRADED);
      if (control == 0x71) {
        TEST_ASSERT_TRUE(out.valueValid);
        TEST_ASSERT_EQUAL_UINT16(600, out.ppm);
        TEST_ASSERT_FALSE(out.ppmValid || out.statusValid);
      }
      if (control == 0x10) {
        assertDirtyWithOriginalError(dev, st);
        TEST_ASSERT_EQUAL_HEX16(1, dev.getLastPersistentOperation().acknowledgedMask);
      }
    }
  }
  FakeE2Transport fake;
  EE871::EE871 dev;
  TEST_ASSERT_TRUE(beginFakeDevice(dev, fake).ok());
  fake.setCorruptReadPec(true);
  fake.holdClockAtStop(0x71, Fault::FIRST_HOLD);
  uint8_t raw = 0;
  TEST_ASSERT_TRUE(dev.readStatus(raw).code == Err::PEC_MISMATCH);
  TEST_ASSERT_TRUE(fake.masterSdaReleased() && fake.masterSclReleased());
  fake.setCorruptReadPec(false);
  fake.setHoldSclLow(false);
  fake.holdClockAtStop(0x10, Fault::LAST_HOLD);
  TEST_ASSERT_TRUE(dev.customWrite(0xD3, 42).code == Err::TIMEOUT); // Next START.
  TEST_ASSERT_EQUAL_UINT32(1, dev.getLastPersistentOperation().acknowledgedMask);
  TEST_ASSERT_TRUE(dev.persistentConfigDirty());
}

// D04-003
void test_consecutive_value_and_pointer_frames_meet_clock_high_minimum() {
  struct Profile { uint16_t start, stop, high; };
  for (Profile p : {Profile{4, 4, 112}, {4, 45, 194}, {4, 46, 196}, {100, 100, 400}}) {
    FakeE2Transport fake;
    EE871::EE871 dev;
    Config cfg = fake.makeConfig();
    cfg.startHoldUs = p.start;
    cfg.stopHoldUs = p.stop;
    TEST_ASSERT_TRUE(dev.begin(cfg).ok());
    for (bool custom : {false, true}) {
      fake.clearFrames();
      fake.resetElapsed();
      uint16_t ppm = 0;
      uint8_t data = 0;
      TEST_ASSERT_TRUE((custom ? dev.customRead(2, data) : dev.readCo2Fast(ppm)).ok());
      TEST_ASSERT_EQUAL_UINT32(custom ? 4 : 2, fake.frameCount);
      for (size_t i = 1; i < fake.frameCount; ++i) {
        const auto& prev = fake.frames[i - 1];
        const auto& next = fake.frames[i];
        TEST_ASSERT_EQUAL_UINT32(p.stop, prev.stopUs - prev.stopRiseUs);
        TEST_ASSERT_EQUAL_UINT32(p.start, next.firstFallUs - next.startUs);
        TEST_ASSERT_EQUAL_UINT32(p.high, next.firstFallUs - prev.stopRiseUs);
        TEST_ASSERT_TRUE(next.firstFallUs - prev.stopRiseUs >= 100);
      }
      const uint64_t bound = custom ? requestedBound(cfg, OperationKind::CUSTOM_READ, 2)
                                    : requestedBound(cfg, OperationKind::CO2_PAIR_READ);
      TEST_ASSERT_LESS_OR_EQUAL_UINT64(bound, fake.elapsedUs());
    }
  }
}

// D04-004
void test_reserved_availability_rejected_across_identity_paths() {
  const uint8_t cases[] = {0xFF, 0x18, 0x28, 0x48, 0x88};
  for (uint8_t bits : cases) {
    FakeE2Transport fake;
    EE871::EE871 dev;
    fake.setAvailableMeasurements(bits);
    TEST_ASSERT_TRUE(beginFakeDevice(dev, fake).code == Err::NOT_SUPPORTED);
    TEST_ASSERT_EQUAL_UINT32(4, fake.frameCount);
    TEST_ASSERT_EQUAL_HEX8(0x31, fake.frames[3].control);
    TEST_ASSERT_EQUAL_HEX8(bits, fake.frames[3].data);
    if (bits == 0xFF) TEST_ASSERT_EQUAL_HEX8(0x30, fake.frames[3].pec);
    TEST_ASSERT_FALSE(dev.isInitialized() || dev.hasSerialNumber());
    fake.setAvailableMeasurements(0x0F);
    TEST_ASSERT_TRUE(beginFakeDevice(dev, fake).ok());
    TEST_ASSERT_TRUE(dev.probe().ok());
    TEST_ASSERT_TRUE(dev.recover().ok());
    fake.setAvailableMeasurements(bits);
    TEST_ASSERT_TRUE(dev.probe().code == Err::NOT_SUPPORTED);
    TEST_ASSERT_TRUE(dev.hasSerialNumber() && dev.hasAutoAdjust());
    TEST_ASSERT_TRUE(dev.state() == DriverState::READY);
    TEST_ASSERT_EQUAL_UINT32(0, dev.totalFailures());
    TEST_ASSERT_EQUAL_UINT32(1, dev.totalSuccess());
    TEST_ASSERT_TRUE(dev.recover().code == Err::NOT_SUPPORTED);
    TEST_ASSERT_TRUE(dev.state() == DriverState::OFFLINE);
    TEST_ASSERT_FALSE(dev.hasSerialNumber() || dev.hasAutoAdjust());
  }
}

// D04-005
void test_checked_samples_reject_reserved_status_before_decoding_error() {
  for (bool average : {false, true}) {
    FakeE2Transport fake;
    EE871::EE871 dev;
    TEST_ASSERT_TRUE(beginFakeDevice(dev, fake).ok());
    const uint8_t cases[] = {0x55, 0xFF, 0x10, 0x20, 0x40, 0x88};
    for (uint8_t bits : cases) {
      fake.setStatus(bits);
      uint8_t raw = 0;
      TEST_ASSERT_TRUE(dev.readStatus(raw).ok());
      TEST_ASSERT_EQUAL_HEX8(bits, raw);
      fake.clearFrames();
      Co2ReadResult out;
      assertSameStatus(Status::Error(Err::OUT_OF_RANGE, "Invalid status bits", bits),
                       readCheckedSample(dev, average, out));
      TEST_ASSERT_TRUE(out.valueValid && out.statusValid && out.statusReadStatus.ok());
      TEST_ASSERT_EQUAL_UINT16(average ? 650 : 600, out.ppm);
      TEST_ASSERT_EQUAL_HEX8(bits, out.statusByte);
      TEST_ASSERT_FALSE(out.ppmValid || out.co2Error || out.errorCodeReadAttempted || out.errorCodeValid);
      TEST_ASSERT_EQUAL_UINT32(3, fake.frameCount);
      TEST_ASSERT_EQUAL_HEX8(0x71, fake.frames[2].control);
      if (bits == 0x55) TEST_ASSERT_EQUAL_HEX8(0xC6, fake.frames[2].pec);
      TEST_ASSERT_EQUAL_UINT32(0, dev.totalFailures());
    }
    fake.setStatus(7);
    Co2ReadResult out;
    TEST_ASSERT_TRUE(readCheckedSample(dev, average, out).ok() && out.ppmValid);
  }
}

// D04-006
void test_specific_interval_read_requires_support_but_raw_diagnostics_remain() {
  FakeE2Transport fake;
  EE871::EE871 dev;
  int8_t factor = 12;
  TEST_ASSERT_TRUE(dev.readCo2IntervalFactor(factor).code == Err::NOT_INITIALIZED);
  fake.setMemory(7, 0x93);
  TEST_ASSERT_TRUE(beginFakeDevice(dev, fake).ok());
  const uint8_t cases[] = {0x55, 0xFF, 2};
  for (uint8_t value : cases) {
    fake.setMemory(0xCB, value);
    fake.resetElapsed();
    TEST_ASSERT_TRUE(dev.readCo2IntervalFactor(factor).code == Err::NOT_SUPPORTED);
    TEST_ASSERT_EQUAL_UINT32(0, fake.elapsedUs());
    TEST_ASSERT_EQUAL_INT8(12, factor);
    uint8_t raw = 0;
    TEST_ASSERT_TRUE(dev.customRead(0xCB, raw).ok());
    TEST_ASSERT_EQUAL_HEX8(value, raw);
  }
  fake.setMemory(7, 0xB3);
  TEST_ASSERT_TRUE(dev.recover().ok());
  for (int expected : {-128, -1, 0, 85, 127}) {
    fake.setMemory(0xCB, static_cast<uint8_t>(expected));
    TEST_ASSERT_TRUE(dev.readCo2IntervalFactor(factor).ok());
    TEST_ASSERT_EQUAL_INT8(expected, factor);
  }
}

// D04-007, D04-012. A second pending register must survive each failed pass.
static void checkPendingSupport(uint8_t target, uint8_t support, uint8_t enabled, uint8_t lost) {
  FakeE2Transport fake;
  EE871::EE871 dev;
  fake.setMemory(5, 1);
  fake.setMemory(6, 8);
  TEST_ASSERT_TRUE(beginFakeDevice(dev, fake).ok());
  fake.corruptReadPecAfterNextWrite(target);
  const Status first = target == 0xCB ? dev.writeCo2IntervalFactor(-2) : dev.customWrite(target, 6);
  TEST_ASSERT_TRUE(first.code == Err::PEC_MISMATCH);
  fake.corruptReadPecAfterNextWrite(0xD3);
  TEST_ASSERT_TRUE(dev.writeCo2Filter(42).code == Err::PEC_MISMATCH);
  fake.setMemory(support, lost);
  TEST_ASSERT_TRUE(dev.recover().ok());
  TEST_ASSERT_TRUE(dev.resyncPersistentConfig().code == Err::NOT_SUPPORTED);
  assertDirtyWithOriginalError(dev, first);
  fake.setMemory(support, enabled);
  TEST_ASSERT_TRUE(dev.recover().ok());
  for (uint8_t pending : {target, uint8_t{0xD3}}) {
    fake.corruptNextCustomReadPec(pending);
    TEST_ASSERT_TRUE(dev.resyncPersistentConfig().code == Err::PEC_MISMATCH);
    assertDirtyWithOriginalError(dev, first);
  }
  TEST_ASSERT_TRUE(dev.resyncPersistentConfig().ok());
  TEST_ASSERT_FALSE(dev.persistentConfigDirty());
  TEST_ASSERT_TRUE(dev.persistentConfigDirtyError().ok());
}

void test_resync_requires_current_factor_support() {
  checkPendingSupport(0xCB, 7, 0xF7, 0xD7);
}

void test_resync_requires_valid_support_for_each_pending_date_byte() {
  const uint8_t cases[] = {0x80, 0x81, 0x82, 0x8C, 0x8D, 0x8E};
  for (uint8_t address : cases) {
    const bool global = address < 0x8C;
    checkPendingSupport(address, global ? 5 : 6, global ? 1 : 8, global ? 0 : 7);
    checkPendingSupport(address, global ? 5 : 6, global ? 1 : 8, global ? 3 : 0x18);
  }
}

void test_resync_checks_each_pending_date_support_once_only_when_needed() {
  FakeE2Transport fake;
  fake.setMemory(3, 0);
  fake.setMemory(7, 0x10);
  fake.setMemory(5, 1);
  fake.setMemory(6, 8);
  EE871::EE871 dev;
  TEST_ASSERT_TRUE(beginFakeDevice(dev, fake).ok());
  for (uint8_t mask = 0; mask < 4; ++mask) {
    const uint8_t cases[] = {0x80, 0x82, 0x8C, 0x8E};
    for (uint8_t target : cases) {
      if ((mask & (target < 0x8C ? 1 : 2)) == 0) continue;
      fake.corruptReadPecAfterNextWrite(target);
      TEST_ASSERT_TRUE(dev.customWrite(target, 1).code == Err::PEC_MISMATCH);
    }
    fake.clearFrames();
    TEST_ASSERT_TRUE(dev.resyncPersistentConfig().ok());
    unsigned global = 0, co2 = 0;
    for (size_t i = 0; i < fake.frameCount; ++i) {
      if (fake.frames[i].control != 0x50) continue;
      if (fake.frames[i].data == 5) ++global;
      if (fake.frames[i].data == 6) ++co2;
    }
    TEST_ASSERT_EQUAL_UINT32((mask & 1) ? 2 : 0, global);
    TEST_ASSERT_EQUAL_UINT32((mask & 2) ? 2 : 0, co2);
  }
}

// D04-008
void test_recovery_failure_streak_is_independent_of_offline_latch() {
  const uint8_t cases[] = {1, 5, 255};
  for (uint8_t threshold : cases) {
    FakeE2Transport fake;
    EE871::EE871 dev;
    TEST_ASSERT_TRUE(beginFakeDevice(dev, fake, threshold).ok());
    fake.setDevicePresent(false);
    for (uint16_t attempt = 1; attempt <= 257; ++attempt) {
      TEST_ASSERT_TRUE(dev.recover().code == Err::NACK);
      const auto snap = dev.getSettings();
      TEST_ASSERT_TRUE(snap.state == DriverState::OFFLINE);
      TEST_ASSERT_EQUAL_UINT8(0, snap.operatingFunctions | snap.operatingModeSupport | snap.specialFeatures);
      TEST_ASSERT_EQUAL_UINT32(attempt, snap.totalFailures);
      TEST_ASSERT_EQUAL_UINT8(attempt > 255 ? 255 : attempt, snap.consecutiveFailures);
    }
    fake.setDevicePresent(true);
    TEST_ASSERT_TRUE(dev.recover().ok());
    TEST_ASSERT_EQUAL_UINT8(0, dev.consecutiveFailures());
    TEST_ASSERT_TRUE(dev.state() == DriverState::READY);
    TEST_ASSERT_EQUAL_UINT32(257, dev.totalFailures());
  }
}

// D04-013
void test_read_ack_levels_and_release_on_clocks_18_and_27() {
  FakeE2Transport fake;
  EE871::EE871 dev;
  TEST_ASSERT_TRUE(beginFakeDevice(dev, fake).ok());
  fake.clearFrames();
  fake.setStatus(8);
  uint8_t status = 0;
  TEST_ASSERT_TRUE(dev.readStatus(status).ok());
  TEST_ASSERT_EQUAL_UINT32(1, fake.frameCount);
  const auto& frame = fake.frames[0];
  TEST_ASSERT_EQUAL_HEX8(0x71, frame.control);
  TEST_ASSERT_EQUAL_HEX8(8, frame.data);
  TEST_ASSERT_EQUAL_HEX8(0x79, frame.pec);
  TEST_ASSERT_EQUAL_UINT8(18, frame.dataAckClock);
  TEST_ASSERT_EQUAL_UINT8(27, frame.pecAckClock);
  TEST_ASSERT_EQUAL_UINT32(5880, frame.stopRiseUs - frame.firstFallUs);
  TEST_ASSERT_FALSE(frame.dataAckHigh);
  TEST_ASSERT_TRUE(frame.pecAckHigh);
  TEST_ASSERT_TRUE(frame.releasedAfterData && frame.releasedAfterPec);
  TEST_ASSERT_EQUAL_UINT32(4, frame.stopUs - frame.stopRiseUs);
  TEST_ASSERT_TRUE(fake.masterSclReleased() && fake.masterSdaReleased());
}

// D04-014. Both nodes see the same physical clock edges, including reset.
// Each slave can keep the wired-AND clock low after the master releases it.
struct SharedE2Bus {
  FakeE2Transport nodes[2];
  Config hal[2] = {nodes[0].makeConfig(), nodes[1].makeConfig()};
  bool released = true;
  uint32_t holdUs[2] = {};
  void driveClock() {
    const bool high = released && holdUs[0] == 0 && holdUs[1] == 0;
    for (auto& h : hal) h.setScl(high, h.busUser);
  }
  Config config(uint8_t address) {
    Config cfg = hal[0];
    cfg.deviceAddress = address;
    cfg.busUser = this;
    cfg.setScl = [](bool level, void* user) {
      auto& bus = *static_cast<SharedE2Bus*>(user);
      bus.released = level;
      bus.driveClock();
    };
    cfg.setSda = [](bool level, void* user) {
      for (auto& h : static_cast<SharedE2Bus*>(user)->hal) h.setSda(level, h.busUser);
    };
    cfg.readScl = [](void* user) {
      auto* h = static_cast<SharedE2Bus*>(user)->hal;
      return h[0].readScl(h[0].busUser) && h[1].readScl(h[1].busUser);
    };
    cfg.readSda = [](void* user) {
      auto* h = static_cast<SharedE2Bus*>(user)->hal;
      return h[0].readSda(h[0].busUser) && h[1].readSda(h[1].busUser);
    };
    cfg.delayUs = [](uint32_t us, void* user) {
      auto& bus = *static_cast<SharedE2Bus*>(user);
      for (auto& h : bus.hal) h.delayUs(us, h.busUser);
      for (auto& hold : bus.holdUs) hold = hold > us ? hold - us : 0;
      bus.driveClock();
    };
    return cfg;
  }
};

void test_two_addressed_probes_share_lines_but_keep_independent_state() {
  SharedE2Bus bus;
  auto& a = bus.nodes[0];
  auto& b = bus.nodes[1];
  a.setDeviceAddress(0);
  b.setDeviceAddress(7);
  EE871::EE871 first, second;
  TEST_ASSERT_TRUE(first.begin(bus.config(0)).ok());
  TEST_ASSERT_TRUE(second.begin(bus.config(7)).ok());
  a.setMv3(0x1234);
  b.setMv3(0xABCD);
  uint8_t raw = 0;
  TEST_ASSERT_TRUE(first.readControlByte(0xC, raw).ok());
  TEST_ASSERT_EQUAL_HEX8(0x34, raw);
  a.setMv3(0x5678);
  uint16_t ppm = 0;
  TEST_ASSERT_TRUE(second.readCo2Fast(ppm).ok());
  TEST_ASSERT_EQUAL_HEX16(0xABCD, ppm);
  TEST_ASSERT_TRUE(first.readControlByte(0xD, raw).ok());
  TEST_ASSERT_EQUAL_HEX8(0x12, raw);
  TEST_ASSERT_EQUAL_UINT32(1, a.controlCount(0xCF));
  a.setMemory(2, 4);
  b.setMemory(2, 9);
  TEST_ASSERT_TRUE(first.setCustomPointer(2).ok());
  TEST_ASSERT_TRUE(second.customRead(2, raw).ok());
  TEST_ASSERT_EQUAL_UINT8(9, raw);
  TEST_ASSERT_EQUAL_UINT8(2, a.pointer());
  TEST_ASSERT_EQUAL_UINT8(3, b.pointer());
  TEST_ASSERT_TRUE(first.readControlByte(5, raw).ok());
  TEST_ASSERT_EQUAL_UINT8(4, raw);
  a.corruptReadPecAfterNextWrite(0xD3);
  const Status firstError = first.writeCo2Filter(21);
  TEST_ASSERT_TRUE(firstError.code == Err::PEC_MISMATCH);
  TEST_ASSERT_TRUE(second.writeCo2Filter(42).ok());
  TEST_ASSERT_EQUAL_UINT8(21, a.memory(0xD3));
  TEST_ASSERT_EQUAL_UINT8(42, b.memory(0xD3));
  TEST_ASSERT_EQUAL_UINT32(1, a.controlCount(0x1E));
  TEST_ASSERT_FALSE(second.persistentConfigDirty());
  TEST_ASSERT_EQUAL_UINT32(0, second.totalFailures());
  b.setDevicePresent(false);
  TEST_ASSERT_TRUE(second.readStatus(raw).code == Err::NACK);
  TEST_ASSERT_TRUE(first.readCo2Fast(ppm).ok());
  TEST_ASSERT_EQUAL_HEX16(0x5678, ppm);
  TEST_ASSERT_TRUE(second.state() == DriverState::DEGRADED);
  b.setDevicePresent(true);
  const uint32_t beforeStretch = a.elapsedUs();
  bus.holdUs[1] = 15;
  TEST_ASSERT_TRUE(first.readStatus(raw).ok());
  TEST_ASSERT_EQUAL_UINT32(6007, a.elapsedUs() - beforeStretch);
  TEST_ASSERT_EQUAL_UINT32(a.elapsedUs(), b.elapsedUs());
  bus.holdUs[0] = 150000; // Model pending flash on the other node.
  TEST_ASSERT_TRUE(second.readStatus(raw).code == Err::TIMEOUT);
  TEST_ASSERT_EQUAL_UINT32(2, second.totalFailures());
  TEST_ASSERT_TRUE(first.state() == DriverState::READY);
  const uint32_t risesA = a.clockRises;
  const uint32_t risesB = b.clockRises;
  TEST_ASSERT_TRUE(second.recover().ok());
  // Nine reset clocks and STOP, ten reads and two pointer frames with STOPs.
  TEST_ASSERT_EQUAL_UINT32(364, a.clockRises - risesA);
  TEST_ASSERT_EQUAL_UINT32(364, b.clockRises - risesB);
  TEST_ASSERT_TRUE(second.state() == DriverState::READY);
  TEST_ASSERT_EQUAL_UINT32(1, first.totalFailures());
  assertDirtyWithOriginalError(first, firstError);
  TEST_ASSERT_TRUE(first.resyncPersistentConfig().ok());
  TEST_ASSERT_FALSE(first.persistentConfigDirty());
  TEST_ASSERT_EQUAL_UINT8(42, b.memory(0xD3));
}

// D04-015
void test_e2_spec_version_address_frames_and_failures() {
  FakeE2Transport fake;
  EE871::EE871 dev;
  uint8_t version = 0;
  TEST_ASSERT_TRUE(dev.readE2SpecVersion(version).code == Err::NOT_INITIALIZED);
  fake.setMemory(1, 12);
  fake.setMemory(2, 4);
  TEST_ASSERT_TRUE(beginFakeDevice(dev, fake, 4).ok());
  fake.clearFrames();
  TEST_ASSERT_TRUE(dev.readE2SpecVersion(version).ok());
  TEST_ASSERT_EQUAL_UINT8(4, version);
  TEST_ASSERT_EQUAL_UINT32(4, fake.frameCount);
  for (size_t start : {0U, 2U}) {
    assertPointerFrame(fake.frames[start], 2, 0x52);
    TEST_ASSERT_EQUAL_HEX8(0x51, fake.frames[start + 1].control);
    TEST_ASSERT_EQUAL_HEX8(4, fake.frames[start + 1].data);
    TEST_ASSERT_EQUAL_HEX8(0x55, fake.frames[start + 1].pec);
  }
  fake.setDevicePresent(false);
  TEST_ASSERT_TRUE(dev.readE2SpecVersion(version).code == Err::NACK);
  fake.setDevicePresent(true);
  fake.nackNextPointer();
  TEST_ASSERT_TRUE(dev.readE2SpecVersion(version).code == Err::NACK);
  fake.setHoldSclLow(true);
  TEST_ASSERT_TRUE(dev.readE2SpecVersion(version).code == Err::TIMEOUT);
  fake.setHoldSclLow(false);
  fake.corruptNextCustomReadPec(2);
  TEST_ASSERT_TRUE(dev.readE2SpecVersion(version).code == Err::PEC_MISMATCH);
  TEST_ASSERT_TRUE(dev.state() == DriverState::DEGRADED);
  fake.setDevicePresent(false);
  for (unsigned i = 0; i < 3; ++i) TEST_ASSERT_TRUE(dev.readE2SpecVersion(version).code == Err::NACK);
  TEST_ASSERT_TRUE(dev.state() == DriverState::OFFLINE);
  TEST_ASSERT_EQUAL_UINT8(4, version);
  fake.setDevicePresent(true);
  fake.setMemory(2, 5);
  TEST_ASSERT_TRUE(dev.readE2SpecVersion(version).ok());
  TEST_ASSERT_EQUAL_UINT8(5, version);
}

// D04-016
void test_serial_number_exact_payload_guards_and_failures() {
  FakeE2Transport fake;
  EE871::EE871 dev;
  const uint8_t serial[] = {7, 0, 255, 18, 19, 20, 2, 8, 77, 45, 99, 100, 101, 109, 110, 211};
  for (uint8_t i = 0; i < 16; ++i) fake.setMemory(0xA0 + i, serial[i]);
  uint8_t buf[18] = {};
  buf[0] = 0x55;
  buf[17] = 0xAA;
  TEST_ASSERT_TRUE(beginFakeDevice(dev, fake).ok());
  fake.resetElapsed();
  TEST_ASSERT_TRUE(dev.readSerialNumber(nullptr).code == Err::INVALID_PARAM);
  TEST_ASSERT_EQUAL_UINT32(0, fake.elapsedUs());
  fake.clearFrames();
  TEST_ASSERT_TRUE(dev.readSerialNumber(buf + 1).ok());
  TEST_ASSERT_EQUAL_UINT8_ARRAY(serial, buf + 1, 16);
  TEST_ASSERT_EQUAL_HEX8(0x55, buf[0]);
  TEST_ASSERT_EQUAL_HEX8(0xAA, buf[17]);
  TEST_ASSERT_EQUAL_UINT32(34, fake.frameCount);
  for (size_t start : {0U, 17U}) {
    assertPointerFrame(fake.frames[start], 0xA0, 0xF0);
    for (uint8_t i = 1; i <= 16; ++i) TEST_ASSERT_EQUAL_HEX8(0x51, fake.frames[start + i].control);
  }
  fake.setDevicePresent(false);
  TEST_ASSERT_TRUE(dev.readSerialNumber(buf + 1).code == Err::NACK);
  fake.setDevicePresent(true);
  fake.nackNextPointer();
  TEST_ASSERT_TRUE(dev.readSerialNumber(buf + 1).code == Err::NACK);
  fake.corruptNextCustomReadPec(0xAF, 1);
  TEST_ASSERT_TRUE(dev.readSerialNumber(buf + 1).code == Err::PEC_MISMATCH);
  TEST_ASSERT_EQUAL_HEX8(0x55, buf[0]);
  TEST_ASSERT_EQUAL_HEX8(0xAA, buf[17]);
  fake.setMemory(7, 0xF6);
  TEST_ASSERT_TRUE(dev.recover().ok());
  fake.resetElapsed();
  TEST_ASSERT_TRUE(dev.readSerialNumber(buf + 1).code == Err::NOT_SUPPORTED);
  TEST_ASSERT_EQUAL_UINT32(0, fake.elapsedUs());
  TEST_ASSERT_EQUAL_UINT32(0, fake.controlCount(0x10));
}

// D04-009 to D04-011
static Status writeMaintenanceVector(EE871::EE871& dev, uint8_t address) {
  if (address == 0x5C) return dev.writeCo2CalPoints(0xABCD, 0x1234);
  const AdjustmentDate date{6, 12, 31};
  return address == 0x80 ? dev.writeGlobalAdjustmentDate(date) : dev.writeCo2AdjustmentDate(date);
}

static void checkMaintenanceInterruptions(uint8_t start, uint8_t length, PersistentOperation kind) {
  for (uint8_t index = 0; index < length; ++index) {
    for (uint8_t fault = 0; fault < 3; ++fault) {
      FakeE2Transport fake;
      EE871::EE871 dev;
      fake.setMemory(5, 1);
      fake.setMemory(6, 8);
      TEST_ASSERT_TRUE(beginFakeDevice(dev, fake).ok());
      const uint8_t target = start + index;
      if (fault == 0) fake.failNextWriteToAddress(target);
      if (fault == 1) fake.corruptReadPecAfterNextWrite(target);
      if (fault == 2) fake.dropNextWriteCommitToAddress(target);
      const Status st = writeMaintenanceVector(dev, start);
      TEST_ASSERT_TRUE(st.code == (fault == 0 ? Err::NACK : fault == 1 ? Err::PEC_MISMATCH : Err::E2_ERROR));
      assertPersistentOperation(dev, kind, start, length, st);
      const auto result = dev.getLastPersistentOperation();
      const unsigned prefix = (1U << index) - 1U;
      const unsigned attempted = (2U << index) - 1U;
      TEST_ASSERT_EQUAL_HEX16(attempted, result.attemptedMask);
      TEST_ASSERT_EQUAL_HEX16(fault == 0 ? prefix : attempted, result.possibleEffectMask);
      TEST_ASSERT_EQUAL_HEX16(fault == 2 ? attempted : prefix, result.observedValidMask);
      TEST_ASSERT_EQUAL_HEX16(prefix, result.matchedMask);
      TEST_ASSERT_EQUAL_UINT32(index + 1U, fake.controlCount(0x10));
      if (index == 0 && fault == 0) {
        TEST_ASSERT_FALSE(dev.persistentConfigDirty());
        continue;
      }
      // Even the untouched suffix must be pending. Block each byte in turn.
      for (uint8_t i = 0; i < length; ++i) {
        fake.corruptNextCustomReadPec(start + i);
        TEST_ASSERT_TRUE(dev.resyncPersistentConfig().code == Err::PEC_MISMATCH);
        assertDirtyWithOriginalError(dev, st);
        assertSamePersistentOperation(result, dev.getLastPersistentOperation());
      }
      TEST_ASSERT_TRUE(dev.resyncPersistentConfig().ok());
      TEST_ASSERT_FALSE(dev.persistentConfigDirty());
      TEST_ASSERT_EQUAL_UINT32(index + 1U, fake.controlCount(0x10));
    }
  }
}

static void checkVerifiedBytes(const FakeE2Transport& fake, uint8_t start, uint8_t length,
                               const uint8_t* bytes) {
  TEST_ASSERT_EQUAL_UINT32(4U + 5U * length, fake.frameCount);
  for (uint8_t i = 0; i < length; ++i) {
    const auto* frame = &fake.frames[4 + 5 * i];
    TEST_ASSERT_EQUAL_HEX8(0x10, frame->control);
    TEST_ASSERT_EQUAL_HEX8(start + i, frame->address);
    TEST_ASSERT_EQUAL_HEX8(bytes[i], frame->data);
    TEST_ASSERT_EQUAL_HEX8((0x10 + start + i + bytes[i]) & 255, frame->pec);
    TEST_ASSERT_EQUAL_HEX8(bytes[i], fake.memory(start + i));
    for (size_t pass : {1U, 3U}) {
      assertPointerFrame(frame[pass], start + i, static_cast<uint8_t>(0x50 + start + i));
      TEST_ASSERT_EQUAL_HEX8(0x51, frame[pass + 1].control);
      TEST_ASSERT_EQUAL_HEX8(bytes[i], frame[pass + 1].data);
    }
  }
}

void test_write_co2_cal_points_checks_support_and_verifies_each_ppm_byte() {
  FakeE2Transport fake;
  EE871::EE871 dev;
  TEST_ASSERT_TRUE(dev.writeCo2CalPoints(0, 0).code == Err::NOT_INITIALIZED);
  TEST_ASSERT_TRUE(beginFakeDevice(dev, fake).ok());
  fake.setDevicePresent(false);
  TEST_ASSERT_TRUE(dev.writeCo2CalPoints(1, 2).code == Err::NACK);
  TEST_ASSERT_FALSE(dev.persistentConfigDirty());
  fake.setDevicePresent(true);
  const uint8_t cases[] = {0, 7, 0x18, 0xFF};
  for (uint8_t flags : cases) {
    fake.setMemory(4, flags);
    TEST_ASSERT_TRUE(dev.writeCo2CalPoints(1, 2).code == Err::NOT_SUPPORTED);
    TEST_ASSERT_EQUAL_UINT32(0, fake.controlCount(0x10));
    TEST_ASSERT_EQUAL_HEX16(0, dev.getLastPersistentOperation().attemptedMask);
  }
  fake.setMemory(3, 0);
  fake.setMemory(4, 0x0F);
  fake.corruptNextCustomReadPec(4, 1);
  TEST_ASSERT_TRUE(dev.writeCo2CalPoints(1, 2).code == Err::PEC_MISMATCH);
  TEST_ASSERT_EQUAL_UINT32(0, fake.controlCount(0x10));
  struct Vector { uint16_t lower, upper; uint8_t bytes[4]; };
  const Vector vectors[] = {{0xABCD, 0x1234, {0xCD, 0xAB, 0x34, 0x12}},
                            {0, 65535, {0, 0, 255, 255}}, {65535, 0, {255, 255, 0, 0}},
                            {0, 0, {0, 0, 0, 0}}};
  for (const auto& v : vectors) {
    fake.clearFrames();
    TEST_ASSERT_TRUE(dev.writeCo2CalPoints(v.lower, v.upper).ok());
    assertPointerFrame(fake.frames[0], 4, 0x54);
    assertPointerFrame(fake.frames[2], 4, 0x54);
    checkVerifiedBytes(fake, 0x5C, 4, v.bytes);
    assertPersistentOperation(dev, PersistentOperation::CO2_CAL_POINTS, 0x5C, 4, Status::Ok());
    TEST_ASSERT_TRUE(dev.getLastPersistentOperation().effect() == PersistentEffect::VERIFIED);
  }
  checkMaintenanceInterruptions(0x5C, 4, PersistentOperation::CO2_CAL_POINTS);
}

void test_adjustment_support_raw_bytes_independent_queries_and_atomic_output() {
  FakeE2Transport fake;
  EE871::EE871 dev;
  AdjustmentSupport flags{};
  TEST_ASSERT_TRUE(dev.readAdjustmentSupport(flags).code == Err::NOT_INITIALIZED);
  TEST_ASSERT_TRUE(beginFakeDevice(dev, fake).ok());
  for (uint8_t mask = 0; mask < 16; ++mask) {
    fake.setMemory(3, (mask & 1) ? 0x0F : 0x18);
    fake.setMemory(4, (mask & 2) ? 8 : 0x88);
    fake.setMemory(5, (mask & 4) ? 1 : 3);
    fake.setMemory(6, (mask & 8) ? 0x0F : 0x18);
    fake.clearFrames();
    TEST_ASSERT_TRUE(dev.readAdjustmentSupport(flags).ok());
    TEST_ASSERT_EQUAL_UINT32(10, fake.frameCount);
    assertPointerFrame(fake.frames[0], 3, 0x53);
    assertPointerFrame(fake.frames[5], 3, 0x53);
    TEST_ASSERT_EQUAL_HEX8(fake.memory(3), flags.offsetGain);
    TEST_ASSERT_EQUAL_HEX8(fake.memory(4), flags.calPoints);
    TEST_ASSERT_EQUAL_HEX8(fake.memory(5), flags.globalDate);
    TEST_ASSERT_EQUAL_HEX8(fake.memory(6), flags.co2Date);
    TEST_ASSERT_EQUAL((mask & 1) != 0, flags.hasCo2OffsetGain());
    TEST_ASSERT_EQUAL((mask & 2) != 0, flags.hasCo2CalPoints());
    TEST_ASSERT_EQUAL((mask & 4) != 0, flags.hasGlobalAdjustmentDate());
    TEST_ASSERT_EQUAL((mask & 8) != 0, flags.hasCo2AdjustmentDate());
  }
  for (uint8_t i = 3; i <= 6; ++i) fake.setMemory(i, 0);
  fake.corruptNextCustomReadPec(6, 1);
  TEST_ASSERT_TRUE(dev.readAdjustmentSupport(flags).code == Err::PEC_MISMATCH);
  TEST_ASSERT_EQUAL_HEX8(15, flags.offsetGain);
  TEST_ASSERT_EQUAL_HEX8(8, flags.calPoints);
  TEST_ASSERT_EQUAL_HEX8(1, flags.globalDate);
  TEST_ASSERT_EQUAL_HEX8(15, flags.co2Date);
  fake.setDevicePresent(false);
  TEST_ASSERT_TRUE(dev.readAdjustmentSupport(flags).code == Err::NACK);
  TEST_ASSERT_EQUAL_HEX8(15, flags.offsetGain);
  fake.setDevicePresent(true);
  TEST_ASSERT_TRUE(dev.readAdjustmentSupport(flags).ok());
  TEST_ASSERT_FALSE(flags.hasCo2OffsetGain() || flags.hasCo2CalPoints() ||
                    flags.hasGlobalAdjustmentDate() || flags.hasCo2AdjustmentDate());
}

static void checkAdjustmentDate(bool global) {
  FakeE2Transport fake;
  EE871::EE871 dev;
  const uint8_t start = global ? 0x80 : 0x8C;
  const uint8_t other = global ? 0x8C : 0x80;
  const uint8_t support = global ? 5 : 6;
  const auto kind = global ? PersistentOperation::GLOBAL_ADJUSTMENT_DATE
                           : PersistentOperation::CO2_ADJUSTMENT_DATE;
  auto write = [&](const AdjustmentDate& date) {
    return global ? dev.writeGlobalAdjustmentDate(date) : dev.writeCo2AdjustmentDate(date);
  };
  AdjustmentDate out{99, 2, 3};
  auto read = [&]() {
    return global ? dev.readGlobalAdjustmentDate(out) : dev.readCo2AdjustmentDate(out);
  };
  TEST_ASSERT_TRUE(read().code == Err::NOT_INITIALIZED);
  TEST_ASSERT_TRUE(write({6, 1, 1}).code == Err::NOT_INITIALIZED);
  TEST_ASSERT_TRUE(beginFakeDevice(dev, fake).ok());
  const AdjustmentDate invalid[] = {{6, 0, 31}, {6, 13, 1}, {6, 1, 0}, {6, 12, 32}};
  for (const auto& date : invalid) {
    fake.resetElapsed();
    TEST_ASSERT_FALSE(date.isValid());
    TEST_ASSERT_TRUE(write(date).code == Err::OUT_OF_RANGE);
    TEST_ASSERT_EQUAL_UINT32(0, fake.elapsedUs());
    TEST_ASSERT_EQUAL_HEX16(0, dev.getLastPersistentOperation().attemptedMask);
  }
  for (uint8_t mask = 0; mask < 4; ++mask) {
    fake.setMemory(5, (mask & 1) ? 1 : 0);
    fake.setMemory(6, (mask & 2) ? 15 : 7);
    const bool supported = (mask & (global ? 1 : 2)) != 0;
    fake.clearFrames();
    const auto st = read();
    TEST_ASSERT_TRUE(st.code == (supported ? Err::OK : Err::NOT_SUPPORTED));
    TEST_ASSERT_EQUAL_UINT32(supported ? 12 : 4, fake.frameCount);
    assertPointerFrame(fake.frames[0], support, global ? 0x55 : 0x56);
    if (supported) {
      assertPointerFrame(fake.frames[4], start, global ? 0xD0 : 0xDC);
      assertPointerFrame(fake.frames[8], start, global ? 0xD0 : 0xDC);
      TEST_ASSERT_FALSE(out.isValid());
    } else {
      TEST_ASSERT_TRUE(write({6, 12, 31}).code == Err::NOT_SUPPORTED);
    }
  }
  fake.setMemory(support, global ? 3 : 0x18);
  TEST_ASSERT_TRUE(read().code == Err::NOT_SUPPORTED);
  TEST_ASSERT_TRUE(write({6, 12, 31}).code == Err::NOT_SUPPORTED);
  TEST_ASSERT_EQUAL_UINT32(0, fake.controlCount(0x10));
  fake.setMemory(support, global ? 1 : 8);
  fake.setMemory(other, 77);
  fake.setMemory(other + 1, 8);
  fake.setMemory(other + 2, 9);
  for (const auto& date : invalid) {
    fake.setMemory(start, date.year);
    fake.setMemory(start + 1, date.month);
    fake.setMemory(start + 2, date.day);
    TEST_ASSERT_TRUE(read().ok());
    TEST_ASSERT_FALSE(out.isValid());
    TEST_ASSERT_EQUAL_UINT8(date.year, out.year);
    TEST_ASSERT_EQUAL_UINT8(date.month, out.month);
    TEST_ASSERT_EQUAL_UINT8(date.day, out.day);
  }
  const AdjustmentDate valid[] = {{0, 1, 1}, {255, 2, 31}, {6, 12, 31}};
  for (const auto& date : valid) {
    fake.clearFrames();
    TEST_ASSERT_TRUE(date.isValid());
    TEST_ASSERT_TRUE(write(date).ok());
    const uint8_t bytes[] = {date.year, date.month, date.day};
    assertPointerFrame(fake.frames[0], support, global ? 0x55 : 0x56);
    checkVerifiedBytes(fake, start, 3, bytes);
    assertPersistentOperation(dev, kind, start, 3, Status::Ok());
    TEST_ASSERT_TRUE(dev.getLastPersistentOperation().effect() == PersistentEffect::VERIFIED);
    TEST_ASSERT_TRUE(read().ok() && out.isValid());
    TEST_ASSERT_EQUAL_UINT8(date.year, out.year);
    TEST_ASSERT_EQUAL_UINT8(date.month, out.month);
    TEST_ASSERT_EQUAL_UINT8(date.day, out.day);
    TEST_ASSERT_EQUAL_UINT8(77, fake.memory(other));
    TEST_ASSERT_EQUAL_UINT8(8, fake.memory(other + 1));
    TEST_ASSERT_EQUAL_UINT8(9, fake.memory(other + 2));
  }
  TEST_ASSERT_EQUAL_UINT16(2006, 2000 + out.year);
  fake.setMemory(start, 5);
  for (uint8_t i = 0; i < 3; ++i) {
    fake.corruptNextCustomReadPec(start + i, 1);
    TEST_ASSERT_TRUE(read().code == Err::PEC_MISMATCH);
    TEST_ASSERT_EQUAL_UINT8(6, out.year);
    TEST_ASSERT_EQUAL_UINT8(12, out.month);
    TEST_ASSERT_EQUAL_UINT8(31, out.day);
  }
  fake.setDevicePresent(false);
  TEST_ASSERT_TRUE(read().code == Err::NACK);
  TEST_ASSERT_TRUE(write({6, 1, 1}).code == Err::NACK);
  TEST_ASSERT_TRUE(dev.state() == DriverState::DEGRADED);
  TEST_ASSERT_FALSE(dev.persistentConfigDirty());
  checkMaintenanceInterruptions(start, 3, kind);
}

void test_global_adjustment_date_guards_storage_and_interruptions() {
  checkAdjustmentDate(true);
}

void test_co2_adjustment_date_guards_storage_and_interruptions() {
  checkAdjustmentDate(false);
}

void test_new_maintenance_timing_bounds() {
  const uint64_t expected[][3] = {
      {6124640, 1370398, 50492320}, {2007320, 79528, 5191160}, {4766590, 1034741, 38307670}};
  const OperationKind kinds[] = {OperationKind::CO2_CAL_POINTS_WRITE,
                                 OperationKind::ADJUSTMENT_DATE_READ, OperationKind::ADJUSTMENT_DATE_WRITE};
  for (uint8_t profile = 0; profile < 3; ++profile) {
    RequestedDelayBus bus;
    Config cfg = bus.config(true);
    setRequestedDelayProfile(cfg, profile);
    bus.fake.setMemory(5, 1);
    bus.fake.setMemory(6, 8);
    EE871::EE871 dev;
    TEST_ASSERT_TRUE(dev.begin(cfg).ok());
    for (uint8_t i = 0; i < 3; ++i) {
      const auto bound = requestedBound(cfg, kinds[i]);
      TEST_ASSERT_EQUAL_UINT64(expected[i][profile], bound);
      bus.record();
      AdjustmentDate date{};
      if (i == 0) TEST_ASSERT_TRUE(dev.writeCo2CalPoints(123, 456).ok());
      if (i == 1) TEST_ASSERT_TRUE(dev.readCo2AdjustmentDate(date).ok());
      if (i == 2) TEST_ASSERT_TRUE(dev.writeGlobalAdjustmentDate({6, 1, 2}).ok());
      TEST_ASSERT_LESS_OR_EQUAL_UINT64(bound, bus.requestedUs);
    }
  }
}

// Another probe could stand at the same address after invalidateDeviceState().
void test_invalidated_capabilities_refuse_typed_calls_until_recover() {
  FakeE2Transport fake;
  EE871::EE871 dev;
  TEST_ASSERT_TRUE(dev.invalidateDeviceState().code == Err::NOT_INITIALIZED);
  TEST_ASSERT_FALSE(dev.capabilitiesKnown());
  fake.setMv3(812);
  fake.setMemory(0xC6, 0x2C);
  fake.setMemory(0xC7, 0x01);
  TEST_ASSERT_TRUE(beginFakeDevice(dev, fake).ok());
  TEST_ASSERT_TRUE(dev.capabilitiesKnown());
  TEST_ASSERT_TRUE(dev.getSettings().capabilitiesKnown);

  const uint32_t rises = fake.clockRises;
  TEST_ASSERT_TRUE(dev.invalidateDeviceState().ok());
  TEST_ASSERT_FALSE(dev.capabilitiesKnown());
  TEST_ASSERT_FALSE(dev.getSettings().capabilitiesKnown);
  TEST_ASSERT_FALSE(dev.hasSerialNumber() || dev.hasLowPowerMode() || dev.hasAutoAdjust());
  TEST_ASSERT_TRUE(dev.isInitialized());

  uint8_t bytes[16] = {};
  uint8_t byte = 0;
  int8_t factor = 0;
  bool running = false;
  const Status refused[] = {
      dev.readSerialNumber(bytes), dev.readPartName(bytes), dev.writePartName(bytes),
      dev.readErrorCode(byte), dev.writeBusAddress(1), dev.writeMeasurementInterval(150),
      dev.readCo2IntervalFactor(factor), dev.writeCo2IntervalFactor(1), dev.writeCo2Filter(1),
      dev.readOperatingMode(byte), dev.writeOperatingMode(0), dev.readAutoAdjustStatus(running),
      dev.startAutoAdjust(), dev.resyncPersistentConfig()};
  for (const Status& st : refused) {
    assertSameStatus(Status::Error(Err::STATE_UNKNOWN, "Capabilities unknown; call recover()"), st);
  }
  TEST_ASSERT_EQUAL_UINT32(rises, fake.clockRises);
  TEST_ASSERT_EQUAL_UINT32(0, dev.totalFailures());
  TEST_ASSERT_FALSE(dev.persistentConfigDirty());

  // Calls that need no cached capability go on.
  uint16_t word = 0;
  TEST_ASSERT_TRUE(dev.readCo2Fast(word).ok());
  TEST_ASSERT_EQUAL_UINT16(812, word);
  TEST_ASSERT_TRUE(dev.readMeasurementInterval(word).ok());
  TEST_ASSERT_EQUAL_UINT16(300, word);
  TEST_ASSERT_TRUE(dev.customWrite(0xD3, 21).ok());
  Co2ReadResult sample;
  TEST_ASSERT_TRUE(dev.readCo2FastSample(sample).ok());
  TEST_ASSERT_TRUE(sample.ppmValid);

  TEST_ASSERT_TRUE(dev.recover().ok());
  TEST_ASSERT_TRUE(dev.capabilitiesKnown());
  TEST_ASSERT_TRUE(dev.writeCo2Filter(5).ok());
  dev.end();
  TEST_ASSERT_FALSE(dev.capabilitiesKnown());
}

void test_bus_address_write_looks_at_the_new_address_first() {
  for (uint8_t scenario = 0; scenario < 3; ++scenario) {
    SharedE2Bus bus;
    auto& a = bus.nodes[0];
    auto& b = bus.nodes[1];
    a.setDeviceAddress(2);
    a.setMemory(0xC0, 2);
    b.setDeviceAddress(5);
    EE871::EE871 dev;
    TEST_ASSERT_TRUE(dev.begin(bus.config(2)).ok());
    a.clearFrames();
    if (scenario == 1) b.setCorruptReadPec(true);
    const uint8_t target = scenario == 2 ? 6 : 5;
    const Status st = dev.writeBusAddress(target);
    // C0h in two passes, then one identity frame at the new address: 1 << 4 | 5 << 1 | 1 = 1Bh.
    TEST_ASSERT_EQUAL_HEX8(0x54, a.frames[0].control);
    TEST_ASSERT_EQUAL_HEX8(0xC0, a.frames[0].data);
    TEST_ASSERT_EQUAL_HEX8(0x55, a.frames[1].control);
    TEST_ASSERT_EQUAL_HEX8(scenario == 2 ? 0x1D : 0x1B, a.frames[4].control);
    TEST_ASSERT_EQUAL_UINT32(0, dev.totalFailures());
    TEST_ASSERT_EQUAL_UINT8(2, dev.getConfig().deviceAddress);
    if (scenario != 2) {
      assertSameStatus(Status::Error(Err::ADDRESS_IN_USE,
          "Another device answers at the new address", 5), st);
      TEST_ASSERT_EQUAL_UINT32(5, a.frameCount);
      TEST_ASSERT_EQUAL_UINT32(0, a.controlCount(0x14));
      TEST_ASSERT_EQUAL_UINT8(2, a.memory(0xC0));
      TEST_ASSERT_TRUE(dev.getLastPersistentOperation().effect() == PersistentEffect::NONE);
      TEST_ASSERT_FALSE(dev.persistentConfigDirty());
      // The raw call stays free, for a bench that knows what it does.
      TEST_ASSERT_TRUE(dev.customWrite(0xC0, 5).ok());
      TEST_ASSERT_EQUAL_UINT8(5, a.memory(0xC0));
      continue;
    }
    TEST_ASSERT_TRUE(st.ok());
    TEST_ASSERT_EQUAL_UINT8(6, a.memory(0xC0));
    TEST_ASSERT_EQUAL_UINT32(1, a.controlCount(0x14));
    TEST_ASSERT_EQUAL_UINT8(0, b.memory(0xC0));
  }
}

void test_bus_address_write_keeps_its_own_address_and_stops_on_a_bus_fault() {
  FakeE2Transport fake;
  fake.setDeviceAddress(2);
  fake.setMemory(0xC0, 2);
  EE871::EE871 dev;
  Config cfg = fake.makeConfig();
  cfg.deviceAddress = 2;
  TEST_ASSERT_TRUE(dev.begin(cfg).ok());
  // The probe itself answers at its present address. That is no other device.
  TEST_ASSERT_TRUE(dev.writeBusAddress(2).ok());
  TEST_ASSERT_EQUAL_UINT32(1, fake.controlCount(0x14));
  TEST_ASSERT_EQUAL_UINT32(1, fake.controlCount(0x15)); // Only the identity read of begin().

  // No answer from the probe itself: no look and no write.
  fake.nackNextPointer();
  TEST_ASSERT_TRUE(dev.writeBusAddress(3).code == Err::NACK);
  TEST_ASSERT_EQUAL_UINT32(0, fake.controlCount(0x17));

  // A line fault while it looks gives no answer about the address.
  fake.holdClockAtStop(0x17, FakeE2Transport::StopFault::SDA_RISE);
  TEST_ASSERT_TRUE(dev.writeBusAddress(3).code == Err::BUS_STUCK);
  TEST_ASSERT_EQUAL_UINT32(1, fake.controlCount(0x14));
  TEST_ASSERT_EQUAL_UINT8(2, fake.memory(0xC0));
  TEST_ASSERT_TRUE(dev.getLastPersistentOperation().effect() == PersistentEffect::NONE);
}

void test_cleanup_error_belongs_to_the_last_failed_transfer() {
  FakeE2Transport fake;
  EE871::EE871 dev;
  TEST_ASSERT_TRUE(dev.lastCleanupError().ok());
  TEST_ASSERT_TRUE(beginFakeDevice(dev, fake).ok());
  fake.setDevicePresent(false);
  // START release, 9 control bits, then the STOP release.
  fake.stretchClockReleaseAfter(11, dev.getConfig().bitTimeoutUs + 1U);
  uint8_t value = 0;
  assertSameStatus(Status::Error(Err::NACK, "Control byte NACK"), dev.readStatus(value));
  assertSameStatus(Status::Error(Err::TIMEOUT, "Clock stretch timeout", 25), dev.lastCleanupError());
  // A later NACK with a good STOP replaces it.
  TEST_ASSERT_TRUE(dev.setCustomPointer(1).code == Err::NACK);
  TEST_ASSERT_TRUE(dev.lastCleanupError().ok());
  fake.stretchClockReleaseAfter(11, dev.getConfig().bitTimeoutUs + 1U);
  TEST_ASSERT_TRUE(dev.setCustomPointer(1).code == Err::NACK);
  TEST_ASSERT_TRUE(dev.lastCleanupError().code == Err::TIMEOUT);
  dev.end();
  TEST_ASSERT_TRUE(dev.lastCleanupError().ok());
}

void test_failed_begin_keeps_its_cleanup_error() {
  FakeE2Transport fake;
  EE871::EE871 dev;
  fake.setDevicePresent(false);
  fake.stretchClockReleaseAfter(11, 26);
  assertSameStatus(Status::Error(Err::NACK, "Control byte NACK"), beginFakeDevice(dev, fake));
  TEST_ASSERT_TRUE(dev.state() == DriverState::UNINIT);
  TEST_ASSERT_FALSE(dev.isInitialized());
  assertSameStatus(Status::Error(Err::TIMEOUT, "Clock stretch timeout", 25), dev.lastCleanupError());
  fake.setDevicePresent(true);
  TEST_ASSERT_TRUE(beginFakeDevice(dev, fake).ok());
  TEST_ASSERT_TRUE(dev.lastCleanupError().ok());
}

// E2 v4.1 section 2.2.1: a level of SDA is a bit only while SCL is high.
void test_sda_counts_only_while_the_clock_is_high() {
  // Acknowledge of control byte, register and data. Then nothing is stored.
  for (const uint8_t clock : {9, 18, 27}) {
    FakeE2Transport fake;
    EE871::EE871 dev;
    TEST_ASSERT_TRUE(beginFakeDevice(dev, fake).ok());
    fake.dipClock(clock, 50, 70);
    assertSameStatus(Status::Error(Err::BUS_STUCK, "SCL fell during ACK"), dev.writeCo2Filter(42));
    TEST_ASSERT_TRUE(dev.getLastPersistentOperation().effect() == PersistentEffect::NONE);
    TEST_ASSERT_FALSE(dev.persistentConfigDirty());
    TEST_ASSERT_EQUAL_UINT8(0, fake.memory(0xD3));
  }
  {  // The probe has stored the byte and released SDA, which looks like a NACK.
    FakeE2Transport fake;
    EE871::EE871 dev;
    TEST_ASSERT_TRUE(beginFakeDevice(dev, fake).ok());
    fake.dipClock(36, 50, 70);
    const Status st = dev.writeCo2Filter(42);
    assertSameStatus(Status::Error(Err::BUS_STUCK, "SCL fell during ACK"), st);
    TEST_ASSERT_EQUAL_UINT8(42, fake.memory(0xD3));
    TEST_ASSERT_TRUE(dev.getLastPersistentOperation().effect() == PersistentEffect::POSSIBLE);
    assertDirtyWithOriginalError(dev, st);
  }
  for (const uint8_t clock : {10, 17, 19, 26}) {  // first and last bit of data and PEC
    FakeE2Transport fake;
    EE871::EE871 dev;
    TEST_ASSERT_TRUE(beginFakeDevice(dev, fake).ok());
    fake.dipClock(clock, 50, 70);
    uint8_t status = 0xA5;
    assertSameStatus(Status::Error(Err::BUS_STUCK, "SCL fell during a data bit"), dev.readStatus(status));
    TEST_ASSERT_EQUAL_HEX8(0xA5, status);
    TEST_ASSERT_TRUE(fake.masterSclReleased() && fake.masterSdaReleased());
  }
}

// Without a START nobody listens. The missing ACK must not look like a free address.
void test_start_needs_a_high_clock() {
  enum class Low { AROUND, BEFORE, BEHIND };
  for (const Low low : {Low::AROUND, Low::BEFORE, Low::BEHIND}) {
    SharedE2Bus bus;
    auto& a = bus.nodes[0];
    auto& b = bus.nodes[1];
    a.setDeviceAddress(2);
    a.setMemory(0xC0, 2);
    b.setDeviceAddress(5);
    EE871::EE871 dev;
    TEST_ASSERT_TRUE(dev.begin(bus.config(2)).ok());
    // C0h takes four frames. SDA falls 108 us after the clock of their last STOP: 2 * 4 us hold, 100 us idle.
    for (auto& node : bus.nodes) {
      if (low == Low::AROUND) node.dipClock(2 * (37 + 28), 103, 10);
      else node.hideStart(5, low == Low::BEHIND);
    }
    assertSameStatus(Status::Error(Err::BUS_STUCK, "SCL fell before START"), dev.writeBusAddress(5));
    TEST_ASSERT_EQUAL_UINT32(0, a.controlCount(0x14));
    TEST_ASSERT_EQUAL_UINT8(2, a.memory(0xC0));
    TEST_ASSERT_TRUE(dev.getLastPersistentOperation().effect() == PersistentEffect::NONE);
    TEST_ASSERT_TRUE(dev.writeBusAddress(5).code == Err::ADDRESS_IN_USE);
  }
}

// E2 v4.1 section 3.3.1. The stale pointer of a lost update then reads the next byte.
void test_direct_write_moves_the_pointer() {
  FakeE2Transport fake;
  EE871::EE871 dev;
  TEST_ASSERT_TRUE(beginFakeDevice(dev, fake).ok());
  fake.setMemory(0xD4, 0x77);
  TEST_ASSERT_TRUE(dev.setCustomPointer(0xD3).ok());
  fake.nackNextPointer();
  const Status st = dev.writeCo2Filter(42);
  TEST_ASSERT_TRUE(st.code == Err::NACK);
  TEST_ASSERT_EQUAL_UINT8(42, fake.memory(0xD3));
  TEST_ASSERT_TRUE(dev.getLastPersistentOperation().effect() == PersistentEffect::ACKNOWLEDGED);
  assertDirtyWithOriginalError(dev, st);
  uint8_t value = 0;
  TEST_ASSERT_TRUE(dev.readControlByte(cmd::MAIN_CUSTOM_PTR, value).ok());
  TEST_ASSERT_EQUAL_HEX8(0x77, value);
}

// Only a success ends OFFLINE, also below the threshold.
void test_offline_stays_until_a_transfer_works() {
  FakeE2Transport fake;
  EE871::EE871 dev;
  TEST_ASSERT_TRUE(beginFakeDevice(dev, fake, 5).ok());
  fake.setDevicePresent(false);
  TEST_ASSERT_TRUE(dev.recover().code == Err::NACK);
  uint8_t status = 0;
  for (uint8_t failures = 2; failures <= 7; ++failures) {
    TEST_ASSERT_TRUE(dev.readStatus(status).code == Err::NACK);
    TEST_ASSERT_EQUAL_UINT8(failures, dev.consecutiveFailures());
    TEST_ASSERT_TRUE(dev.state() == DriverState::OFFLINE);
    TEST_ASSERT_FALSE(dev.isOnline());
  }
  fake.setDevicePresent(true);
  TEST_ASSERT_TRUE(dev.readStatus(status).ok());
  TEST_ASSERT_TRUE(dev.state() == DriverState::READY);
  fake.setDevicePresent(false);
  TEST_ASSERT_TRUE(dev.readStatus(status).code == Err::NACK);
  TEST_ASSERT_TRUE(dev.state() == DriverState::DEGRADED);
}

// Section 3.6 of the protocol guide. By hand, with 100 us for every phase and hold: a read frame has 27 clocks of
// 210 us, a write frame 36. START takes 300 us, STOP 310 us.
void test_normal_times_are_those_of_the_protocol_guide() {
  constexpr uint32_t READ = 27 * 210 + 610, WRITE = 36 * 210 + 610;
  constexpr uint32_t CUSTOM = 2 * WRITE + 2 * READ, STORED = WRITE + 150000 + CUSTOM;
  TEST_ASSERT_EQUAL_UINT32(6280, READ);
  TEST_ASSERT_EQUAL_UINT32(8170, WRITE);
  static FakeE2Transport fake;
  fake.reset();
  fake.setMemory(5, 1);
  fake.setMemory(6, 8);
  fake.setDeviceAddress(0);
  const Config timing;
  Config cfg = fake.makeConfig();
  cfg.startHoldUs = timing.startHoldUs;
  cfg.stopHoldUs = timing.stopHoldUs;
  cfg.writeDelayMs = timing.writeDelayMs;
  cfg.intervalWriteDelayMs = timing.intervalWriteDelayMs;
  static EE871::EE871 dev;
  dev.end();
  TEST_ASSERT_TRUE(dev.begin(cfg).ok());
  TEST_ASSERT_EQUAL_UINT32(4 * READ + 2 * WRITE + 6 * READ, fake.elapsedUs());
  TEST_ASSERT_EQUAL_UINT32(79140, fake.elapsedUs());
  struct Row { const char* name; Status (*call)(); uint32_t us, shown; };
  const Row rows[] = {
      {"recover", [] { return dev.recover(); }, 79140 + 2110, 81},
      {"probe", [] { return dev.probe(); }, 4 * READ, 25},
      {"readStatus", [] { uint8_t v; return dev.readStatus(v); }, READ, 6},
      {"readCo2Fast", [] { uint16_t v; return dev.readCo2Fast(v); }, 2 * READ, 13},
      {"readCo2FastSample", [] { Co2ReadResult v; return dev.readCo2FastSample(v); }, 3 * READ, 19},
      {"customRead 1", [] { uint8_t v; return dev.customRead(0xD3, v); }, CUSTOM, 29},
      {"customRead 2", [] { uint8_t v[2]; return dev.customRead(0xC6, v, 2); }, CUSTOM + 2 * READ, 41},
      {"customRead 16", [] { uint8_t v[16]; return dev.customRead(0xA0, v, 16); }, CUSTOM + 30 * READ, 217},
      {"customRead 256", [] { uint8_t v[256]; return dev.customRead(0, v, 256); }, CUSTOM + 510 * READ, 3232},
      {"readCo2Offset", [] { int16_t v; return dev.readCo2Offset(v); }, 2 * CUSTOM + 2 * READ, 70},
      {"readCo2CalPoints", [] { uint16_t a, b; return dev.readCo2CalPoints(a, b); }, 2 * CUSTOM + 6 * READ, 95},
      {"readCo2AdjustmentDate", [] { AdjustmentDate v; return dev.readCo2AdjustmentDate(v); }, 2 * CUSTOM + 4 * READ, 83},
      {"writeCo2Filter", [] { return dev.writeCo2Filter(3); }, STORED, 187},
      {"writeBusAddress same", [] { return dev.writeBusAddress(0); }, CUSTOM + STORED, 216},
      {"writeBusAddress other", [] { return dev.writeBusAddress(3); }, CUSTOM + 2500 + STORED, 218},
      {"writeMeasurementInterval", [] { return dev.writeMeasurementInterval(200); }, 2 * WRITE + 300000 + CUSTOM + 2 * READ, 358},
      {"writeCo2Offset", [] { return dev.writeCo2Offset(3); }, CUSTOM + 2 * STORED, 403},
      {"writeCo2CalPoints", [] { return dev.writeCo2CalPoints(1, 2); }, CUSTOM + 4 * STORED, 777},
      {"writeCo2AdjustmentDate", [] { return dev.writeCo2AdjustmentDate({26, 12, 31}); }, CUSTOM + 3 * STORED, 590},
      {"writePartName", [] { const uint8_t v[16] = {}; return dev.writePartName(v); }, 16 * STORED, 2993},
  };
  for (const Row& row : rows) {
    fake.resetElapsed();
    TEST_ASSERT_TRUE_MESSAGE(row.call().ok(), row.name);
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(row.us, fake.elapsedUs(), row.name);
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(row.shown, (row.us + 500) / 1000, row.name);
  }
}

void test_failed_reads_leave_every_output_unchanged() {
  FakeE2Transport fake;
  EE871::EE871 dev;
  fake.setMemory(0xC1, 200);
  TEST_ASSERT_TRUE(beginFakeDevice(dev, fake, 255).ok());
  fake.setCorruptReadPec(true);
  uint8_t a = 0xA5, b = 0x5A;
  uint16_t word = 0xBEEF;
  int8_t factor = -7;
  AdjustmentSupport support;
  support.calPoints = 0x77;
  AdjustmentDate date;
  date.year = 99;
  uint8_t block[16];
  std::memset(block, 0x3C, sizeof(block));
  // The first pass is good here, so the unconfirmed bytes are already known.
  fake.setCorruptReadPec(false);
  fake.corruptNextCustomReadPec(0xA5, 1);
  TEST_ASSERT_TRUE(dev.readSerialNumber(block).code == Err::PEC_MISMATCH);
  fake.corruptNextCustomReadPec(0xB5);
  TEST_ASSERT_TRUE(dev.readPartName(block).code == Err::PEC_MISMATCH);
  fake.changeMemoryAfterRead(0x43, 1);
  TEST_ASSERT_TRUE(dev.customRead(0x40, block, 16).code == Err::E2_ERROR);
  for (uint8_t value : block) TEST_ASSERT_EQUAL_HEX8(0x3C, value);
  fake.setCorruptReadPec(true);
  const Status failed[] = {
      dev.readStatus(a), dev.readControlByte(0x7, a), dev.customRead(0xD3, a), dev.readErrorCode(a),
      dev.readSubgroup(a), dev.readAvailableMeasurements(a), dev.readE2SpecVersion(a),
      dev.readOperatingFunctions(a), dev.readOperatingModeSupport(a), dev.readSpecialFeatures(a),
      dev.readBusAddress(a), dev.readCo2Filter(a), dev.readOperatingMode(a),
      dev.readFirmwareVersion(a, b), dev.readGroup(word), dev.readU16(0xC, 0xD, word),
      dev.readCo2Fast(word), dev.readCo2Average(word), dev.readMeasurementInterval(word),
      dev.readCo2IntervalFactor(factor), dev.readAdjustmentSupport(support),
      dev.readGlobalAdjustmentDate(date), dev.readCo2AdjustmentDate(date)};
  for (const Status& st : failed) TEST_ASSERT_TRUE(st.code == Err::PEC_MISMATCH);
  TEST_ASSERT_EQUAL_HEX8(0xA5, a);
  TEST_ASSERT_EQUAL_HEX8(0x5A, b);
  TEST_ASSERT_EQUAL_HEX16(0xBEEF, word);
  TEST_ASSERT_EQUAL_INT8(-7, factor);
  TEST_ASSERT_EQUAL_HEX8(0x77, support.calPoints);
  TEST_ASSERT_EQUAL_UINT8(99, date.year);
}

// C1h and D9h change by themselves, so two good passes can differ.
void test_live_register_that_changes_between_the_passes_is_no_bus_fault() {
  FakeE2Transport fake;
  EE871::EE871 dev;
  TEST_ASSERT_TRUE(beginFakeDevice(dev, fake).ok());
  fake.setMemory(0xD9, 1);
  fake.changeMemoryAfterRead(0xD9, 0);
  bool running = true;
  assertUnconfirmed(dev.readAutoAdjustStatus(running), 0xD900);
  TEST_ASSERT_TRUE(running);
  TEST_ASSERT_TRUE(dev.state() == DriverState::READY);
  TEST_ASSERT_TRUE(dev.readAutoAdjustStatus(running).ok());
  TEST_ASSERT_FALSE(running);

  fake.setMv3(812);
  fake.setStatus(8);
  fake.setMemory(0xC1, 200);
  fake.changeMemoryAfterRead(0xC1, 201);
  Co2ReadResult out;
  const Status st = dev.readCo2FastSample(out);
  TEST_ASSERT_TRUE(st.code == Err::CO2_SENSOR_ERROR);
  TEST_ASSERT_EQUAL_INT32(8, st.detail);
  assertUnconfirmed(out.errorCodeReadStatus, 0xC1C9);
  TEST_ASSERT_FALSE(out.errorCodeValid || out.ppmValid);
  TEST_ASSERT_TRUE(dev.readCo2FastSample(out).code == Err::CO2_SENSOR_ERROR);
  TEST_ASSERT_TRUE(out.errorCodeValid);
  TEST_ASSERT_EQUAL_UINT8(201, out.errorCode);
  TEST_ASSERT_EQUAL_UINT32(0, dev.totalFailures());
}

void test_failure_streak_stops_at_255() {
  FakeE2Transport fake;
  EE871::EE871 dev;
  TEST_ASSERT_TRUE(beginFakeDevice(dev, fake, 255).ok());
  fake.setDevicePresent(false);
  uint8_t value = 0;
  for (uint16_t i = 1; i <= 300; ++i) {
    TEST_ASSERT_TRUE(dev.readStatus(value).code == Err::NACK);
    TEST_ASSERT_EQUAL_UINT8(i < 255 ? i : 255, dev.consecutiveFailures());
    TEST_ASSERT_TRUE(dev.state() == (i < 255 ? DriverState::DEGRADED : DriverState::OFFLINE));
  }
  TEST_ASSERT_EQUAL_UINT32(300, dev.totalFailures());
}

// Control bytes and addresses stand here as literals of E2 v4.1 and AN1611-1.
void test_identity_and_configuration_readers_use_their_own_register() {
  FakeE2Transport fake;
  fake.setAvailableMeasurements(0x0F);
  EE871::EE871 dev;
  uint8_t byte = 0;
  uint16_t word = 0;
  TEST_ASSERT_TRUE(dev.readBusAddress(byte).code == Err::NOT_INITIALIZED);
  TEST_ASSERT_TRUE(dev.readGroup(word).code == Err::NOT_INITIALIZED);
  TEST_ASSERT_TRUE(dev.readU16(0xC, 0xD, word).code == Err::NOT_INITIALIZED);
  TEST_ASSERT_TRUE(beginFakeDevice(dev, fake).ok());

  TEST_ASSERT_TRUE(dev.readGroup(word).ok());
  TEST_ASSERT_EQUAL_HEX16(0x0367, word);
  TEST_ASSERT_TRUE(dev.readSubgroup(byte).ok());
  TEST_ASSERT_EQUAL_HEX8(0x09, byte);
  TEST_ASSERT_TRUE(dev.readAvailableMeasurements(byte).ok());
  TEST_ASSERT_EQUAL_HEX8(0x0F, byte);
  TEST_ASSERT_EQUAL_UINT32(2, fake.controlCount(0x31));

  const struct {
    Status (EE871::EE871::*read)(uint8_t&);
    uint8_t address, value;
  } registers[] = {{&EE871::EE871::readOperatingFunctions, 0x07, 0x93},
                   {&EE871::EE871::readOperatingModeSupport, 0x08, 0x02},
                   {&EE871::EE871::readSpecialFeatures, 0x09, 0x01},
                   {&EE871::EE871::readBusAddress, 0xC0, 0x06},
                   {&EE871::EE871::readErrorCode, 0xC1, 0xCA},
                   {&EE871::EE871::readCo2Filter, 0xD3, 0x21}};
  for (const auto& r : registers) {
    fake.setMemory(r.address, r.value);
    fake.clearFrames();
    TEST_ASSERT_TRUE((dev.*r.read)(byte).ok());
    TEST_ASSERT_EQUAL_HEX8(r.value, byte);
    TEST_ASSERT_EQUAL_UINT32(4, fake.frameCount);
    assertPointerFrame(fake.frames[0], r.address, static_cast<uint8_t>(0x50 + r.address));
  }
  const uint8_t name[] = {'E', 'E', '8', '7', '1', '-', 'H', 'V', '1', 0, 0, 0, 0, 0, 0, 0x7E};
  for (uint8_t i = 0; i < 16; ++i) fake.setMemory(static_cast<uint8_t>(0xB0 + i), name[i]);
  uint8_t text[16] = {};
  TEST_ASSERT_TRUE(dev.readPartName(text).ok());
  TEST_ASSERT_EQUAL_UINT8_ARRAY(name, text, 16);

  fake.setMv4(0x1234);
  TEST_ASSERT_TRUE(dev.readU16(0xE, 0xF, word).ok());
  TEST_ASSERT_EQUAL_HEX16(0x1234, word);
  word = 7;
  TEST_ASSERT_TRUE(dev.readU16(0x10, 0xF, word).code == Err::INVALID_PARAM);
  TEST_ASSERT_TRUE(dev.readU16(0xE, 0x6, word).code == Err::NOT_SUPPORTED);
  TEST_ASSERT_TRUE(dev.readControlByte(0x8, byte).code == Err::NOT_SUPPORTED);
  TEST_ASSERT_EQUAL_UINT16(7, word);

  // A probe of another kind after begin(): only the detail of the error has its value.
  fake.setGroup(0x0366);
  fake.setSubgroup(8);
  byte = 9;
  assertSameStatus(Status::Error(Err::NOT_SUPPORTED, "Unexpected group id", 0x0366), dev.readGroup(word));
  TEST_ASSERT_EQUAL_UINT16(7, word);
  assertSameStatus(Status::Error(Err::NOT_SUPPORTED, "Unexpected subgroup id", 8), dev.readSubgroup(byte));
  TEST_ASSERT_EQUAL_UINT8(9, byte);

  TEST_ASSERT_TRUE(EE871::EE871::hasCo2Error(0x08));
  TEST_ASSERT_TRUE(EE871::EE871::hasCo2Error(0xFF));
  TEST_ASSERT_FALSE(EE871::EE871::hasCo2Error(0xF7));
}

// tools/check_driver_tables.py compares this table with CommandTable.h and fails on a constant
// that has no row here. E2 v4.1 is the E2 interface specification, AN1611-1 the note for EE871.
void test_command_table_matches_the_documents() {
  struct Row { const char* name; uint32_t value; uint32_t literal; const char* place; };
#define CONSTANT(name, literal, place) {#name, cmd::name, literal, place}
  const Row rows[] = {
      CONSTANT(DEVICE_ADDRESS_MIN, 0U, "E2 v4.1 2.2.3 Fig. 4"),
      CONSTANT(DEVICE_ADDRESS_MAX, 7U, "E2 v4.1 2.2.3 Fig. 4"),
      CONSTANT(DEFAULT_DEVICE_ADDRESS, 0U, "E2 v4.1 2.4.1 p. 14"),
      CONSTANT(RW_READ, 0x01U, "E2 v4.1 2.2.3 Fig. 4"),
      CONSTANT(RW_WRITE, 0x00U, "E2 v4.1 2.2.3 Fig. 4"),
      CONSTANT(ADDR_SHIFT, 1U, "E2 v4.1 2.2.3 Fig. 4"),
      CONSTANT(MAIN_SHIFT, 4U, "E2 v4.1 2.2.3 Fig. 4"),
      CONSTANT(MAIN_TYPE_LO, 0x1U, "E2 v4.1 2.3.1 p. 7"),
      CONSTANT(MAIN_CUSTOM_WRITE, 0x1U, "E2 v4.1 2.3.2 p. 10"),
      CONSTANT(MAIN_TYPE_SUB, 0x2U, "E2 v4.1 2.3.1 p. 7"),
      CONSTANT(MAIN_AVAIL_MEAS, 0x3U, "E2 v4.1 2.3.1 p. 7"),
      CONSTANT(MAIN_TYPE_HI, 0x4U, "E2 v4.1 2.3.1 p. 7"),
      CONSTANT(MAIN_CUSTOM_PTR, 0x5U, "E2 v4.1 2.3.1 p. 7 and 2.3.2 p. 10"),
      CONSTANT(MAIN_STATUS, 0x7U, "E2 v4.1 2.3.1 p. 7"),
      CONSTANT(MAIN_MV1_LO, 0x8U, "E2 v4.1 2.3.1 p. 7"),
      CONSTANT(MAIN_MV1_HI, 0x9U, "E2 v4.1 2.3.1 p. 7"),
      CONSTANT(MAIN_MV2_LO, 0xAU, "E2 v4.1 2.3.1 p. 7"),
      CONSTANT(MAIN_MV2_HI, 0xBU, "E2 v4.1 2.3.1 p. 7"),
      CONSTANT(MAIN_MV3_LO, 0xCU, "E2 v4.1 2.3.1 p. 7"),
      CONSTANT(MAIN_MV3_HI, 0xDU, "E2 v4.1 2.3.1 p. 7"),
      CONSTANT(MAIN_MV4_LO, 0xEU, "E2 v4.1 2.3.1 p. 7"),
      CONSTANT(MAIN_MV4_HI, 0xFU, "E2 v4.1 2.3.1 p. 7"),
      CONSTANT(SENSOR_GROUP_ID, 0x0367U, "E2 v4.1 2.3.1.2"),
      CONSTANT(SENSOR_SUBGROUP_ID, 0x09U, "AN1611-1 1"),
      CONSTANT(AVAILABLE_MEAS_MASK, 0x08U, "AN1611-1 1"),
      CONSTANT(AVAILABLE_MEAS_RESERVED_MASK, 0xF0U, "E2 v4.1 2.3.1.3 p. 8"),
      CONSTANT(STATUS_CO2_ERROR_BIT, 3U, "E2 v4.1 2.3.1.7"),
      CONSTANT(STATUS_CO2_ERROR_MASK, 0x08U, "E2 v4.1 2.3.1.7"),
      CONSTANT(STATUS_RESERVED_MASK, 0xF0U, "E2 v4.1 2.3.1.7"),
      CONSTANT(CUSTOM_FW_VERSION_MAIN, 0x00U, "E2 v4.1 2.4.1 p. 12"),
      CONSTANT(CUSTOM_FW_VERSION_SUB, 0x01U, "E2 v4.1 2.4.1 p. 12"),
      CONSTANT(CUSTOM_E2_SPEC_VERSION, 0x02U, "E2 v4.1 2.4.1 p. 12"),
      CONSTANT(CUSTOM_ADJUSTMENT_SUPPORT, 0x03U, "E2 v4.1 2.4.1 p. 12"),
      CONSTANT(CUSTOM_ADJUSTMENT_POINT_SUPPORT, 0x04U, "E2 v4.1 2.4.1 p. 12"),
      CONSTANT(CUSTOM_GLOBAL_DATE_SUPPORT, 0x05U, "E2 v4.1 2.4.1 p. 12"),
      CONSTANT(CUSTOM_CO2_DATE_SUPPORT, 0x06U, "E2 v4.1 2.4.1 p. 12"),
      CONSTANT(CUSTOM_OPERATING_FUNCTIONS, 0x07U, "E2 v4.1 2.4.1 p. 12"),
      CONSTANT(CUSTOM_OPERATING_MODE_SUPPORT, 0x08U, "E2 v4.1 2.4.1 p. 12"),
      CONSTANT(CUSTOM_SPECIAL_FEATURES, 0x09U, "E2 v4.1 2.4.1 p. 12"),
      CONSTANT(ADJUSTMENT_CO2_MASK, 0x08U, "E2 v4.1 2.4.1 p. 12"),
      CONSTANT(ADJUSTMENT_SUPPORT_RESERVED_MASK, 0xF0U, "E2 v4.1 2.4.1 p. 12"),
      CONSTANT(GLOBAL_DATE_MASK, 0x01U, "E2 v4.1 2.4.1 p. 12"),
      CONSTANT(OPERATING_FUNCTIONS_RESERVED_MASK, 0x08U, "E2 v4.1 2.4.1.3 p. 15"),
      CONSTANT(MODE_SUPPORT_RESERVED_MASK, 0xFCU, "E2 v4.1 2.4.1.4 p. 16"),
      CONSTANT(SPECIAL_FEATURES_RESERVED_MASK, 0xFEU, "E2 v4.1 2.4.1.5 p. 17"),
      CONSTANT(CUSTOM_CO2_OFFSET_L, 0x58U, "E2 v4.1 2.4.1 p. 13"),
      CONSTANT(CUSTOM_CO2_OFFSET_H, 0x59U, "E2 v4.1 2.4.1 p. 13"),
      CONSTANT(CUSTOM_CO2_GAIN_L, 0x5AU, "E2 v4.1 2.4.1 p. 13"),
      CONSTANT(CUSTOM_CO2_GAIN_H, 0x5BU, "E2 v4.1 2.4.1 p. 13"),
      CONSTANT(CUSTOM_CO2_POINT_L_L, 0x5CU, "E2 v4.1 2.4.1 p. 13"),
      CONSTANT(CUSTOM_CO2_POINT_L_H, 0x5DU, "E2 v4.1 2.4.1 p. 13"),
      CONSTANT(CUSTOM_CO2_POINT_U_L, 0x5EU, "E2 v4.1 2.4.1 p. 13"),
      CONSTANT(CUSTOM_CO2_POINT_U_H, 0x5FU, "E2 v4.1 2.4.1 p. 13"),
      CONSTANT(CUSTOM_GLOBAL_ADJUSTMENT_DATE, 0x80U, "E2 v4.1 2.4.1 p. 14"),
      CONSTANT(CUSTOM_CO2_ADJUSTMENT_DATE, 0x8CU, "E2 v4.1 2.4.1 p. 14"),
      CONSTANT(ADJUSTMENT_DATE_LEN, 3U, "E2 v4.1 2.4.1 p. 14"),
      CONSTANT(CUSTOM_SERIAL_START, 0xA0U, "E2 v4.1 2.4.1 p. 14"),
      CONSTANT(CUSTOM_SERIAL_LEN, 16U, "E2 v4.1 2.4.1 p. 14"),
      CONSTANT(CUSTOM_PART_NAME_START, 0xB0U, "E2 v4.1 2.4.1 p. 14"),
      CONSTANT(CUSTOM_PART_NAME_LEN, 16U, "E2 v4.1 2.4.1 p. 14"),
      CONSTANT(CUSTOM_BUS_ADDRESS, 0xC0U, "E2 v4.1 2.4.1 p. 14"),
      CONSTANT(CUSTOM_ERROR_CODE, 0xC1U, "E2 v4.1 2.4.1 p. 14"),
      CONSTANT(CUSTOM_INTERVAL_L, 0xC6U, "E2 v4.1 2.4.1 p. 14"),
      CONSTANT(CUSTOM_INTERVAL_H, 0xC7U, "E2 v4.1 2.4.1 p. 14"),
      CONSTANT(CUSTOM_CO2_INTERVAL_FACTOR, 0xCBU, "E2 v4.1 2.4.1 p. 14"),
      CONSTANT(CUSTOM_FILTER_CO2, 0xD3U, "E2 v4.1 2.4.1 p. 14"),
      CONSTANT(CUSTOM_OPERATING_MODE, 0xD8U, "E2 v4.1 2.4.1 p. 14"),
      CONSTANT(CUSTOM_AUTO_ADJUST, 0xD9U, "E2 v4.1 2.4.1 p. 14"),
      CONSTANT(CUSTOM_POINTER_LOW, 0xFEU, "E2 v4.1 2.4.1 p. 14"),
      CONSTANT(CUSTOM_POINTER_HIGH, 0xFFU, "E2 v4.1 2.4.1 p. 14"),
      CONSTANT(CUSTOM_MEMORY_SIZE, 256U, "E2 v4.1 2.3.1.5"),
      CONSTANT(INTERVAL_MIN_DECISEC, 150U, "AN1611-1 7.3"),
      CONSTANT(INTERVAL_MAX_DECISEC, 36000U, "AN1611-1 7.3"),
      CONSTANT(BUS_ADDRESS_MIN, 0U, "E2 v4.1 2.4.1 p. 14"),
      CONSTANT(BUS_ADDRESS_MAX, 7U, "E2 v4.1 2.4.1 p. 14"),
      CONSTANT(BUS_RESET_CLOCKS, 9U, "Choice of the driver"),
      CONSTANT(WRITE_DELAY_MAX_MS, 5000U, "Choice of the driver, AN1611-1 5 needs 150"),
      CONSTANT(READ_NACK_RETRIES_MAX, 3U, "Choice of the driver"),
      CONSTANT(READ_NACK_RETRY_DELAY_US, 1000U, "Choice of the driver"),
      CONSTANT(INTERVAL_WRITE_DELAY_MAX_MS, 5000U, "Choice of the driver, AN1611-1 5 needs 300"),
      CONSTANT(CO2_ERROR_SUPPLY_VOLTAGE_LOW, 1U, "AN1611-1 3"),
      CONSTANT(CO2_ERROR_SENSOR_COUNTS_LOW, 200U, "AN1611-1 3"),
      CONSTANT(CO2_ERROR_SENSOR_COUNTS_HIGH, 201U, "AN1611-1 3"),
      CONSTANT(CO2_ERROR_SUPPLY_VOLTAGE_BREAKDOWN, 202U, "AN1611-1 3"),
      CONSTANT(FEATURE_SERIAL_NUMBER, 0x01U, "E2 v4.1 2.4.1.3 p. 15"),
      CONSTANT(FEATURE_PART_NAME, 0x02U, "E2 v4.1 2.4.1.3 p. 15"),
      CONSTANT(FEATURE_ADDRESS_CONFIG, 0x04U, "E2 v4.1 2.4.1.3 p. 15"),
      CONSTANT(FEATURE_GLOBAL_INTERVAL, 0x10U, "E2 v4.1 2.4.1.3 p. 15"),
      CONSTANT(FEATURE_SPECIFIC_INTERVAL, 0x20U, "E2 v4.1 2.4.1.3 p. 15"),
      CONSTANT(FEATURE_FILTER_CONFIG, 0x40U, "E2 v4.1 2.4.1.3 p. 15"),
      CONSTANT(FEATURE_ERROR_CODE, 0x80U, "E2 v4.1 2.4.1.3 p. 15"),
      CONSTANT(MODE_SUPPORT_LOW_POWER, 0x01U, "E2 v4.1 2.4.1.4 p. 16"),
      CONSTANT(MODE_SUPPORT_E2_PRIORITY, 0x02U, "E2 v4.1 2.4.1.4 p. 16"),
      CONSTANT(SPECIAL_FEATURE_AUTO_ADJUST, 0x01U, "E2 v4.1 2.4.1.5 p. 17"),
      CONSTANT(OPERATING_MODE_MEASUREMODE_MASK, 0x01U, "E2 v4.1 2.4.1.4 p. 16"),
      CONSTANT(OPERATING_MODE_E2_PRIORITY_MASK, 0x02U, "E2 v4.1 2.4.1.4 p. 16"),
      CONSTANT(AUTO_ADJUST_RUNNING_MASK, 0x01U, "E2 v4.1 2.4.1.5 p. 17"),
      CONSTANT(AUTO_ADJUST_RESERVED_MASK, 0xFEU, "E2 v4.1 2.4.1.5 p. 17"),
  };
#undef CONSTANT
  char text[96];
  for (const Row& row : rows) {
    std::snprintf(text, sizeof(text), "%s (%s)", row.name, row.place);
    TEST_ASSERT_EQUAL_HEX32_MESSAGE(row.literal, row.value, text);
  }
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_command_table_matches_the_documents);
  RUN_TEST(test_invalidated_capabilities_refuse_typed_calls_until_recover);
  RUN_TEST(test_bus_address_write_looks_at_the_new_address_first);
  RUN_TEST(test_bus_address_write_keeps_its_own_address_and_stops_on_a_bus_fault);
  RUN_TEST(test_cleanup_error_belongs_to_the_last_failed_transfer);
  RUN_TEST(test_failed_begin_keeps_its_cleanup_error);
  RUN_TEST(test_sda_counts_only_while_the_clock_is_high);
  RUN_TEST(test_start_needs_a_high_clock);
  RUN_TEST(test_direct_write_moves_the_pointer);
  RUN_TEST(test_offline_stays_until_a_transfer_works);
  RUN_TEST(test_normal_times_are_those_of_the_protocol_guide);
  RUN_TEST(test_failed_reads_leave_every_output_unchanged);
  RUN_TEST(test_live_register_that_changes_between_the_passes_is_no_bus_fault);
  RUN_TEST(test_failure_streak_stops_at_255);
  RUN_TEST(test_identity_and_configuration_readers_use_their_own_register);
  RUN_TEST(test_write_co2_cal_points_checks_support_and_verifies_each_ppm_byte);
  RUN_TEST(test_adjustment_support_raw_bytes_independent_queries_and_atomic_output);
  RUN_TEST(test_global_adjustment_date_guards_storage_and_interruptions);
  RUN_TEST(test_co2_adjustment_date_guards_storage_and_interruptions);
  RUN_TEST(test_new_maintenance_timing_bounds);
  RUN_TEST(test_dropped_pointer_cannot_authorize_offset_or_gain);
  RUN_TEST(test_custom_block_and_interval_require_two_matching_passes);
  RUN_TEST(test_dropped_readback_pointer_never_verifies_an_unconfirmed_byte);
  RUN_TEST(test_dropped_feature_pointer_fails_startup_and_recovery_closed);
  RUN_TEST(test_checked_error_code_requires_matching_pointer_reads);
  RUN_TEST(test_stop_requires_clock_high_on_both_sides_of_sda_rise);
  RUN_TEST(test_consecutive_value_and_pointer_frames_meet_clock_high_minimum);
  RUN_TEST(test_reserved_availability_rejected_across_identity_paths);
  RUN_TEST(test_checked_samples_reject_reserved_status_before_decoding_error);
  RUN_TEST(test_specific_interval_read_requires_support_but_raw_diagnostics_remain);
  RUN_TEST(test_resync_requires_current_factor_support);
  RUN_TEST(test_resync_requires_valid_support_for_each_pending_date_byte);
  RUN_TEST(test_resync_checks_each_pending_date_support_once_only_when_needed);
  RUN_TEST(test_recovery_failure_streak_is_independent_of_offline_latch);
  RUN_TEST(test_read_ack_levels_and_release_on_clocks_18_and_27);
  RUN_TEST(test_two_addressed_probes_share_lines_but_keep_independent_state);
  RUN_TEST(test_e2_spec_version_address_frames_and_failures);
  RUN_TEST(test_serial_number_exact_payload_guards_and_failures);
  RUN_TEST(test_requested_delay_bounds_match_independent_operation_examples);
  RUN_TEST(test_requested_delay_bounds_reject_selectors_counts_and_ranges_without_output);
  RUN_TEST(test_requested_delay_validation_agrees_with_begin_and_preserves_zero_waits);
  RUN_TEST(test_requested_delay_primitives_reach_their_hand_derived_bounds);
  RUN_TEST(test_requested_delay_retry_bounds_cover_last_success_exhaustion_and_high_latch);
  RUN_TEST(test_requested_delay_bounds_cover_failed_cleanup_veto_and_later_timeout);
  RUN_TEST(test_requested_delay_verified_write_reaches_bound_including_flash_stop_and_quiet_wait);
  RUN_TEST(test_requested_delay_compound_bounds_cover_executed_operations_and_failures);
  RUN_TEST(test_requested_delay_lifecycle_bounds_include_reset_identity_and_capabilities);
  RUN_TEST(test_requested_delay_checked_sample_bound_covers_optional_error_detail_and_failures);
  RUN_TEST(test_requested_delay_resync_bound_covers_no_targets_and_all_256_targets);
  RUN_TEST(test_requested_delay_queries_preserve_state_config_health_and_persistent_evidence);
  RUN_TEST(test_maintenance_wait_fallback_preserves_one_micro_delay_per_millisecond);
  RUN_TEST(test_maintenance_wait_callbacks_cover_slice_boundaries_and_order);
  RUN_TEST(test_maintenance_wait_config_rejects_invalid_without_io_and_preserves_active_session);
  RUN_TEST(test_maintenance_wait_callbacks_never_run_during_reads_pointer_retry_or_stretch);
  RUN_TEST(test_maintenance_wait_transfer_failure_skips_quiet_wait_and_verify);
  RUN_TEST(test_maintenance_wait_readback_failures_retain_dirty_and_exact_status);
  RUN_TEST(test_legacy_config_aggregate_retains_original_member_bindings);
  RUN_TEST(test_read_retry_config_rejects_invalid_without_io);
  RUN_TEST(test_measurement_status_retries_recover_on_each_allowed_attempt);
  RUN_TEST(test_retry_exhaustion_counts_one_health_failure_and_preserves_session);
  RUN_TEST(test_disabled_retry_still_counts_nack_and_metadata_keeps_event);
  RUN_TEST(test_retry_respects_smaller_configured_limit);
  RUN_TEST(test_retry_stops_on_later_transfer_timeout);
  RUN_TEST(test_retry_never_replays_identity_custom_reads_or_writes);
  RUN_TEST(test_retry_does_not_replay_pec_timeout_or_failed_cleanup);
  RUN_TEST(test_retry_guard_vetoes_before_and_after_pause);
  RUN_TEST(test_retry_rechecks_idle_after_pause);
  RUN_TEST(test_high_byte_retry_preserves_latch_and_sticky_low_event);
  RUN_TEST(test_transfer_failure_survives_cleanup_stop_timeout);
  RUN_TEST(test_failed_recover_clears_capabilities_and_sets_offline_from_ready_or_degraded);
  RUN_TEST(test_offline_session_keeps_the_last_error_and_goes_on);
  RUN_TEST(test_flash_stretch_config_boundaries);
  RUN_TEST(test_flash_write_stop_stretches_commit_and_verify);
  RUN_TEST(test_accepted_interval_low_byte_stop_failure_marks_dirty);
  RUN_TEST(test_read_and_pointer_stop_use_ordinary_timeout);
  RUN_TEST(test_bus_reset_flash_stretch_is_bounded_and_health_neutral);
  RUN_TEST(test_flash_budget_does_not_relax_bit_transfer_deadline);
  RUN_TEST(test_calibration_guards_reject_missing_or_malformed_support_without_writes);
  RUN_TEST(test_calibration_support_is_read_on_demand_and_independent);
  RUN_TEST(test_supported_calibration_helpers_preserve_full_value_ranges);
  RUN_TEST(test_calibration_support_transfer_failures_preserve_outputs_and_count_each_call);
  RUN_TEST(test_calibration_payload_failures_do_not_publish_partial_values);
  RUN_TEST(test_malformed_feature_flags_fail_begin_and_recovery_closed);
  RUN_TEST(test_operating_mode_rejects_active_unadvertised_mode_bits);
  RUN_TEST(test_auto_adjust_status_requires_supported_valid_register);
  RUN_TEST(test_auto_adjust_status_transport_failures_preserve_output);
  RUN_TEST(test_calibration_and_auto_adjust_guards_require_initialized_session);
  RUN_TEST(test_status_ok);
  RUN_TEST(test_status_error);
  RUN_TEST(test_status_in_progress);
  RUN_TEST(test_config_defaults);
  RUN_TEST(test_command_table_control_bytes_and_support);
  RUN_TEST(test_co2_error_code_names);
  RUN_TEST(test_begin_rejects_missing_callbacks);
  RUN_TEST(test_begin_rejects_invalid_device_address);
  RUN_TEST(test_begin_rejects_clock_timing_below_spec);
  RUN_TEST(test_begin_validates_generated_clock_period);
  RUN_TEST(test_begin_validates_nominal_byte_deadline);
  RUN_TEST(test_begin_rejects_timeouts_above_e2_limits);
  RUN_TEST(test_begin_bus_reset_reports_stuck_lines_precisely);
  RUN_TEST(test_begin_validates_full_ee871_identity_and_co2_capability);
  RUN_TEST(test_begin_recovers_sda_released_by_reset_clocks);
  RUN_TEST(test_begin_normalizes_zero_offline_threshold);
  RUN_TEST(test_default_health_aliases);
  RUN_TEST(test_probe_requires_begin);
  RUN_TEST(test_recover_requires_begin);
  RUN_TEST(test_high_level_helpers_check_initialization_first);
  RUN_TEST(test_fake_transport_begin_succeeds);
  RUN_TEST(test_feature_cache_failure_fails_begin_closed);
  RUN_TEST(test_persistent_write_ranges_precede_capability_checks);
  RUN_TEST(test_operating_mode_access_fails_closed);
  RUN_TEST(test_clock_stretch_timeout_is_bounded_and_tracked);
  RUN_TEST(test_byte_deadline_includes_nominal_phases_after_stretch);
  RUN_TEST(test_start_allows_configured_high_settle_before_sampling_sda);
  RUN_TEST(test_stop_timeout_releases_both_master_lines);
  RUN_TEST(test_bus_safety_checks_cover_sda_and_do_not_track_reset);
  RUN_TEST(test_start_requires_sda_high_to_low_edge);
  RUN_TEST(test_measurement_reads_cover_values_boundaries_and_high_byte_failure);
  RUN_TEST(test_checked_samples_reject_sensor_error_while_raw_reads_still_succeed);
  RUN_TEST(test_checked_samples_accept_full_word_range_in_value_then_status_order);
  RUN_TEST(test_checked_samples_short_circuit_low_or_high_failure_without_partial_value);
  RUN_TEST(test_checked_samples_preserve_value_and_exact_status_transfer_failure);
  RUN_TEST(test_checked_samples_preserve_known_and_unknown_sensor_codes_without_health_failure);
  RUN_TEST(test_checked_samples_skip_unadvertised_error_detail);
  RUN_TEST(test_checked_samples_keep_sensor_evidence_when_error_detail_transfer_fails);
  RUN_TEST(test_checked_samples_require_initialized_session_and_go_on_while_offline);
  RUN_TEST(test_checked_samples_clear_reused_result_after_success_and_failure);
  RUN_TEST(test_checked_samples_reuse_frame_retry_limits_and_sticky_diagnostics);
  RUN_TEST(test_checked_samples_preserve_latched_word_when_high_byte_is_retried);
  RUN_TEST(test_checked_samples_do_not_replay_after_retry_veto_or_failed_cleanup);
  RUN_TEST(test_pec_mismatch_probe_is_raw_but_tracked_read_updates_health);
  RUN_TEST(test_probe_validates_full_identity_without_health_side_effects);
  RUN_TEST(test_device_absent_probe_has_no_health_side_effect_tracked_read_fails);
  RUN_TEST(test_absent_sampling_burst_short_circuits_to_three_failures);
  RUN_TEST(test_custom_write_verify_mismatch_returns_precise_error);
  RUN_TEST(test_offline_is_a_label_that_a_good_transfer_clears);
  RUN_TEST(test_failed_recovery_is_atomic_and_sets_offline);
  RUN_TEST(test_recovery_refreshes_feature_cache_atomically);
  RUN_TEST(test_adjacent_register_pairs_assemble_in_low_high_order);
  RUN_TEST(test_interval_low_byte_write_failure_does_not_dirty);
  RUN_TEST(test_interval_high_byte_write_failure_sets_dirty);
  RUN_TEST(test_interval_partial_write_resync_proves_coherence_not_requested_value);
  RUN_TEST(test_interval_verify_failure_sets_dirty_and_unrelated_read_does_not_clear);
  RUN_TEST(test_co2_offset_high_byte_failure_sets_dirty);
  RUN_TEST(test_co2_offset_low_byte_verify_failure_sets_dirty);
  RUN_TEST(test_co2_gain_high_byte_failure_sets_dirty);
  RUN_TEST(test_co2_gain_low_byte_verify_failure_sets_dirty);
  RUN_TEST(test_part_name_first_byte_verify_failure_sets_dirty);
  RUN_TEST(test_dirty_error_preserves_first_failure);
  RUN_TEST(test_resync_persistent_config_clears_only_when_coherent);
  RUN_TEST(test_dirty_state_survives_offline);
  RUN_TEST(test_single_persistent_write_failures_retain_uncertainty);
  RUN_TEST(test_single_persistent_write_success_and_definite_rejection_stay_clean);
  RUN_TEST(test_persistent_operation_success_preserves_outer_api_and_all_requested_bytes);
  RUN_TEST(test_persistent_operation_guards_record_no_effect_and_replace_stale_evidence);
  RUN_TEST(test_persistent_operation_capability_guards_never_attempt_mutation);
  RUN_TEST(test_persistent_operation_partial_pairs_and_names_keep_outer_progress);
  RUN_TEST(test_persistent_operation_interval_readback_keeps_validated_byte_evidence);
  RUN_TEST(test_persistent_operation_raw_interval_retains_outer_request_and_complement_validity);
  RUN_TEST(test_persistent_operation_diagnostic_is_bus_silent_and_health_neutral_in_every_state);
  RUN_TEST(test_persistent_operation_rejection_keeps_earlier_pending_target_and_cause);
  RUN_TEST(test_uncertain_interval_pec_ack_requires_resync);
  RUN_TEST(test_final_pec_sample_controls_uncertainty_when_clock_low_fails);
  RUN_TEST(test_resync_preserves_all_pending_targets_until_entire_pass_succeeds);
  RUN_TEST(test_pending_single_write_survives_offline_recovery_and_reinitialization);
  RUN_TEST(test_resync_validates_pending_address_and_mode_values);
  RUN_TEST(test_resync_skips_unsupported_calibration_for_unrelated_dirty_write);
  RUN_TEST(test_auto_adjust_preflight_prevents_invalid_or_duplicate_requests);
  RUN_TEST(test_auto_adjust_preflight_transfer_failure_does_not_write_or_dirty);
  RUN_TEST(test_uncertain_auto_adjust_resync_waits_for_idle_before_reading_calibration);
  RUN_TEST(test_resync_retains_pending_fields_when_their_support_disappears);
  RUN_TEST(test_pending_auto_adjust_resync_needs_known_capabilities);
  return UNITY_END();
}

