#include "Ee871Console.h"

#include <algorithm>
#include <iterator>

using namespace testkit;
namespace e2 = ::EE871;  // the driver class has the name of its namespace
namespace cmd = ::EE871::cmd;
using e2::Err;
using e2::Status;

namespace {

constexpr uint32_t CALL_MS = 30000;  // limit of a command that becomes a job by itself. The longest one writes the part name
constexpr uint32_t RESYNC_MS = 300000;

Ee871Console* app = nullptr;
uint32_t now() { return app->board.port.now(); }
/// For rows that only show what the driver knows.
const e2::EE871& known() { return app->driver; }
/// For all others. The time goes first, so that the driver stamps the health of each call with its own time.
e2::EE871& chip() {
  app->driver.tick(now());
  return app->driver;
}
template <class T>
T argument(Call& c, size_t place) {
  return static_cast<T>(c.integer(place));
}

// ---------------------------------------------------------------- names
// BUSY without DRIVER_ is a word of the console and means its job.
constexpr const char* ERRORS[] = {"OK", "NOT_INITIALIZED", "INVALID_CONFIG", "E2_ERROR", "TIMEOUT", "INVALID_PARAM", "DEVICE_NOT_FOUND",
                                  "PEC_MISMATCH", "NACK", "DRIVER_BUSY", "IN_PROGRESS", "BUS_STUCK", "ALREADY_INITIALIZED", "OUT_OF_RANGE",
                                  "NOT_SUPPORTED", "CO2_SENSOR_ERROR", "STATE_UNKNOWN", "ADDRESS_IN_USE"};
static_assert(std::size(ERRORS) == static_cast<size_t>(Err::ADDRESS_IN_USE) + 1);
constexpr const char* STATES[] = {"UNINIT", "READY", "DEGRADED", "OFFLINE"};
constexpr const char* WRITES[] = {"none", "byte", "interval", "part_name", "address", "factor", "filter", "mode", "autoadjust", "offset", "gain",
                                  "calpoints", "global_date", "co2_date"};
static_assert(std::size(WRITES) == static_cast<size_t>(e2::PersistentOperation::CO2_ADJUSTMENT_DATE) + 1);
constexpr const char* EVIDENCE[] = {"none", "possible", "acknowledged", "verified"};
constexpr const char* KINDS[] = {"control_read_us", "co2_read_us", "pointer_us", "byte_read_us", "byte_write_us", "interval_write_us", "offset_read_us",
                                 "calpoints_read_us", "offset_write_us", "part_name_write_us", "autoadjust_us", "begin_us", "probe_us", "recover_us",
                                 "bus_reset_us", "resync_us", "sample_us", "calpoints_write_us", "date_read_us", "date_write_us"};
static_assert(std::size(KINDS) == static_cast<size_t>(e2::OperationKind::ADJUSTMENT_DATE_WRITE) + 1);

template <size_t N, class E>
const char* nameOf(const char* const (&names)[N], E e) {
  return static_cast<size_t>(e) < N ? names[static_cast<size_t>(e)] : "unknown";
}
const char* yesNo(bool yes) { return yes ? "yes" : "no"; }

/// Every driver call ends here.
Result answer(const Status& s) {
  app->bus.endFrame();
  if (s.ok()) return {};
  return {nameOf(ERRORS, s.code), static_cast<int32_t>(s.code), s.detail, s.msg};
}

// ---------------------------------------------------------------- state
Result showState(Call& c) {
  c.value("state", nameOf(STATES, known().state()));
  c.value("addr", known().isInitialized() ? known().getConfig().deviceAddress : app->next.deviceAddress);
  c.value("dirty", yesNo(known().persistentConfigDirty()), named("unclear flash write"));
  return {};
}
Result health(Call& c) {
  const e2::EE871& d = known();
  const e2::ReadRetryDiagnostics r = d.readRetryDiagnostics();
  c.value("state", nameOf(STATES, d.state()));
  c.value("failures", d.consecutiveFailures(), named("failures in a row"));
  c.value("total_failed", d.totalFailures());
  c.value("total_ok", d.totalSuccess());
  c.value("last_ok_ms", d.lastOkMs(), named("last good transfer at", 0, "ms"));
  c.value("last_error_ms", d.lastErrorMs(), named("last failed transfer at", 0, "ms"));
  c.value("last_error", nameOf(ERRORS, d.lastError().code));
  c.value("last_detail", d.lastError().detail);
  c.value("cleanup_error", nameOf(ERRORS, d.lastCleanupError().code));
  c.value("dirty", yesNo(d.persistentConfigDirty()), named("unclear flash write"));
  c.value("dirty_error", nameOf(ERRORS, d.persistentConfigDirtyError().code));
  c.value("dirty_detail", d.persistentConfigDirtyError().detail);
  c.row();
  c.value("nacks", r.controlNacks, named("refused reads"));
  c.value("retries", r.retries);
  c.value("recovered", r.recovered);
  c.value("exhausted", r.exhausted);
  c.hexValue("retry_control", r.lastControlByte, 2);
  c.value("retry_used", r.lastRetriesUsed);
  c.value("retry_error", nameOf(ERRORS, r.lastError.code));
  c.value("retry_cleanup", nameOf(ERRORS, r.lastCleanupError.code));
  c.value("retry_blocked", yesNo(r.cleanupBlocked));
  return {};
}
Result settings(Call& c) {
  const e2::Config& k = known().isInitialized() ? known().getConfig() : app->next;
  c.value("low_us", k.clockLowUs, named("clock low", 0, "us"));
  c.value("high_us", k.clockHighUs, named("clock high", 0, "us"));
  c.value("start_us", k.startHoldUs, named("START hold", 0, "us"));
  c.value("stop_us", k.stopHoldUs, named("STOP hold", 0, "us"));
  c.value("bit_us", k.bitTimeoutUs, named("limit of a bit", 0, "us"));
  c.value("byte_us", k.byteTimeoutUs, named("limit of a byte", 0, "us"));
  c.value("flash_us", k.flashStretchTimeoutUs, named("limit of a flash STOP", 0, "us"));
  c.value("write_ms", k.writeDelayMs, named("wait after a flash byte", 0, "ms"));
  c.value("pair_ms", k.intervalWriteDelayMs, named("wait after the interval", 0, "ms"));
  c.value("retries", k.readNackRetries, named("more tries after NACK"));
  c.value("threshold", k.offlineThreshold, named("failures until OFFLINE"));
  c.row();
  c.value("next_addr", app->next.deviceAddress, named("address for the next init"));
  c.value("next_clock_us", app->next.clockLowUs, named("clock phase for the next init", 0, "us"));
  c.value("next_retries", app->next.readNackRetries, named("retries for the next init"));
  return {};
}
/// What the last write to the flash has reached. "driver_effect" is what the driver knows, "effect" of an end is that of the command.
Result operation(Call& c) {
  const e2::PersistentOperationResult w = known().getLastPersistentOperation();
  c.value("operation", nameOf(WRITES, w.operation));
  c.value("driver_effect", nameOf(EVIDENCE, w.effect()));
  c.value("result", nameOf(ERRORS, w.result.code));
  c.value("result_detail", w.result.detail);
  c.hexValue("start", w.startAddress, 2);
  c.value("length", w.length);
  if (w.length) {
    c.bytes("requested", w.requested, w.length);
    c.bytes("observed", w.observed, w.length);
  }
  c.hexValue("requested_valid", w.requestedValidMask, 4);
  c.hexValue("observed_valid", w.observedValidMask, 4);
  c.hexValue("attempted", w.attemptedMask, 4);
  c.hexValue("possible", w.possibleEffectMask, 4);
  c.hexValue("acknowledged", w.acknowledgedMask, 4);
  c.hexValue("matched", w.matchedMask, 4);
  return {};
}
/// The longest time that the driver asks for, one line for each kind of call.
Result bounds(Call& c) {
  const e2::Config& k = known().isInitialized() ? known().getConfig() : app->next;
  Result first;
  for (size_t i = 0; i < std::size(KINDS); ++i) {
    e2::OperationTimingBound b;
    const auto kind = static_cast<e2::OperationKind>(i);
    const Result r = answer(e2::EE871::operationTimingBound(k, kind, b, kind == e2::OperationKind::CONTROL_READ ? cmd::MAIN_STATUS : 0));
    c.value(KINDS[i], r, static_cast<int64_t>(b.requestedDelayUs));
    c.row();
    if (first.ok()) first = r;
  }
  return first;
}

// ---------------------------------------------------------------- start
void onWait(uint32_t ms, void*) { app->console.wait(ms, CALL_MS); }

Result begin() {
  if (known().isInitialized()) chip().end();
  return answer(chip().begin(app->next));
}
Result init(Call&) { return begin(); }
Result end(Call&) {
  chip().end();
  return {};
}
Result recover(Call&) { return answer(chip().recover()); }
Result invalidate(Call&) { return answer(chip().invalidateDeviceState()); }
Result resync(Call& c) {
  c.startJob(RESYNC_MS);
  return answer(chip().resyncPersistentConfig());
}
Result showAddress(Call& c) {
  c.value("addr", app->next.deviceAddress, named("selected"));
  if (known().isInitialized()) c.value("used", known().getConfig().deviceAddress);
  else c.value("used", "none");
  return {};
}
Result selectAddress(Call& c) {
  app->next.deviceAddress = argument<uint8_t>(c, 0);
  return showAddress(c);
}
Result selectClock(Call& c) {
  app->next.clockLowUs = app->next.clockHighUs = argument<uint16_t>(c, 0);
  return {};
}
Result selectRetries(Call& c) {
  app->next.readNackRetries = argument<uint8_t>(c, 0);
  return {};
}

// ---------------------------------------------------------------- who is there
/// A second driver looks at the address. Ours keeps its state.
Status lookAt(uint8_t address, uint16_t clockUs) {
  e2::Config config = app->next;
  config.deviceAddress = address;
  config.clockLowUs = config.clockHighUs = clockUs;
  e2::EE871 other;
  return other.begin(config);
}
Result probeAddress(Call& c) {
  const uint8_t address = argument<uint8_t>(c, 0);
  const Result r = answer(lookAt(address, app->next.clockLowUs));
  c.value("addr", r, address, named("answers at"));
  return r;
}
Result scan(Call& c) {
  c.startJob(CALL_MS);
  Result first;
  uint32_t found = 0;
  for (uint8_t address = 0; address <= cmd::BUS_ADDRESS_MAX && c.keepGoing(); ++address) {
    const Status s = lookAt(address, app->next.clockLowUs);
    const Result r = answer(s);
    if (s.code == Err::NACK) continue;  // nobody
    c.value("addr", address, plain());
    if (s.ok() || s.code == Err::NOT_SUPPORTED) ++found;
    c.value("identity", s.ok() ? "ee871" : s.code == Err::NOT_SUPPORTED ? "other" : "unclear");
    c.value("look", r.name);
    c.row();
    if (!s.ok() && s.code != Err::NOT_SUPPORTED && first.ok()) first = r;
  }
  c.atEnd("found", found);
  return first;
}
Result speeds(Call& c) {
  c.startJob(CALL_MS);
  uint32_t good = 0;
  for (const uint16_t us : {100, 150, 200, 250, 500, 995}) {  // from 5 kHz down to 500 Hz, which E2 allows
    if (!c.keepGoing()) break;
    const Status s = lookAt(app->next.deviceAddress, us);
    c.value("phase_us", us, named("clock phase", 0, "us"));
    c.value("look", answer(s).name);
    c.row();
    good += s.ok();
  }
  c.atEnd("good", good);
  return good ? Result{} : answer(Status::Error(Err::DEVICE_NOT_FOUND, "No clock works. Check power, pins, pull-ups and address"));
}
/// A value that this probe does not have is "none", so that a program finds the same keys on every probe.
template <class Value>
Status show(Call& c, const char* key, const Status& s, Value showValue) {
  if (s.ok()) showValue();
  else if (s.code == Err::NOT_SUPPORTED) c.value(key, "none");
  else c.notRead(key, answer(s));
  return s;
}
/// NOT_SUPPORTED means here that this is no EE871, so it is an error. The detail has the number of the other probe.
Status showIdentity(Call& c, const char* key, const Status& s, uint16_t value, unsigned digits) {
  if (s.ok()) c.hexValue(key, value, digits);
  else c.notRead(key, answer(s));
  return s;
}
Status showGroup(Call& c) {
  uint16_t group = 0;
  const Status s = chip().readGroup(group);
  return showIdentity(c, "group", s, group, 4);
}
Status showSubgroup(Call& c) {
  uint8_t subgroup = 0;
  const Status s = chip().readSubgroup(subgroup);
  return showIdentity(c, "subgroup", s, subgroup, 2);
}
Status showMeasures(Call& c) {
  uint8_t bits = 0;
  return show(c, "measures", chip().readAvailableMeasurements(bits), [&] { c.hexValue("measures", bits, 2, named("measured values")); });
}
Status showFirmware(Call& c) {
  uint8_t main = 0, sub = 0;
  return show(c, "firmware", chip().readFirmwareVersion(main, sub), [&] {
    c.value("firmware", main);
    c.value("firmware_sub", sub);
  });
}
Status showSpec(Call& c) {
  uint8_t version = 0;
  return show(c, "e2_spec", chip().readE2SpecVersion(version), [&] { c.value("e2_spec", version, named("E2 specification")); });
}
Status showSerial(Call& c) {
  uint8_t serial[cmd::CUSTOM_SERIAL_LEN] = {};
  return show(c, "serial", chip().readSerialNumber(serial), [&] { c.bytes("serial", serial, sizeof serial); });
}
template <bool WITH_TEXT>
Status showPartName(Call& c) {
  uint8_t name[cmd::CUSTOM_PART_NAME_LEN] = {};
  return show(c, "part_hex", chip().readPartName(name), [&] {
    if (WITH_TEXT) c.value("part_name", std::string_view(reinterpret_cast<const char*>(name), std::find(name, std::end(name), 0) - name));
    c.bytes("part_hex", name, sizeof name);
  });
}

/// The bits of the bytes 07h to 09h. "caps" asks the driver for what it knows, "features" looks at the bytes that were just read.
struct Feature {
  const char* key;
  bool (e2::EE871::*isKnown)() const;
  uint8_t byte, mask;
};
constexpr Feature FEATURES[] = {
    {"serial_number", &e2::EE871::hasSerialNumber, 0, cmd::FEATURE_SERIAL_NUMBER},
    {"part_name", &e2::EE871::hasPartName, 0, cmd::FEATURE_PART_NAME},
    {"set_address", &e2::EE871::hasAddressConfig, 0, cmd::FEATURE_ADDRESS_CONFIG},
    {"set_interval", &e2::EE871::hasGlobalInterval, 0, cmd::FEATURE_GLOBAL_INTERVAL},
    {"set_factor", &e2::EE871::hasSpecificInterval, 0, cmd::FEATURE_SPECIFIC_INTERVAL},
    {"set_filter", &e2::EE871::hasFilterConfig, 0, cmd::FEATURE_FILTER_CONFIG},
    {"error_code", &e2::EE871::hasErrorCode, 0, cmd::FEATURE_ERROR_CODE},
    {"low_power", &e2::EE871::hasLowPowerMode, 1, cmd::MODE_SUPPORT_LOW_POWER},
    {"e2_priority", &e2::EE871::hasE2Priority, 1, cmd::MODE_SUPPORT_E2_PRIORITY},
    {"auto_adjust", &e2::EE871::hasAutoAdjust, 2, cmd::SPECIAL_FEATURE_AUTO_ADJUST},
};
void showBytes(Call& c, const uint8_t (&bytes)[3]) {
  c.hexValue("functions", bytes[0], 2);
  c.hexValue("modes", bytes[1], 2);
  c.hexValue("special", bytes[2], 2);
}
Result capabilities(Call& c) {
  e2::SettingsSnapshot s;
  const Status got = known().getSettings(s);
  if (!s.initialized) return answer(Status::Error(Err::NOT_INITIALIZED, "Type init"));
  if (!known().capabilitiesKnown()) return answer(Status::Error(Err::STATE_UNKNOWN, "Type recover"));
  showBytes(c, {s.operatingFunctions, s.operatingModeSupport, s.specialFeatures});
  for (const Feature& f : FEATURES) c.value(f.key, yesNo((known().*f.isKnown)()));
  return answer(got);
}
Status showAdjustable(Call& c) {
  e2::AdjustmentSupport a;
  return show(c, "adjust", chip().readAdjustmentSupport(a), [&] {
    c.hexValue("adjust", a.offsetGain, 2, named("offset and gain"));
    c.hexValue("points", a.calPoints, 2, named("adjustment points"));
    c.hexValue("global_date", a.globalDate, 2, named("global date"));
    c.hexValue("co2_date", a.co2Date, 2, named("date per value"));
  });
}
/// The bytes that say which settings this probe has belong to its identity. The address does not, because setaddr changes it.
/// A second driver asks, so this also works after end or a failed init.
Result probe(Call& c) {
  uint16_t group = 0;
  uint8_t subgroup = 0, functions = 0, modes = 0, special = 0;
  e2::AdjustmentSupport a;
  const e2::Config& at = known().isInitialized() ? known().getConfig() : app->next;
  e2::EE871 other;
  Status s = other.begin(at);
  if (s.ok()) s = other.readGroup(group);
  if (s.ok()) s = other.readSubgroup(subgroup);
  if (s.ok()) s = other.readOperatingFunctions(functions);
  if (s.ok()) s = other.readOperatingModeSupport(modes);
  if (s.ok()) s = other.readSpecialFeatures(special);
  if (s.ok()) s = other.readAdjustmentSupport(a);
  if (!s.ok()) return answer(s);
  c.value("addr", at.deviceAddress, named("answers at"));
  c.value("start_addr", app->board.address, named("this firmware starts at"));
  c.hexValue("group", group, 4);
  c.hexValue("subgroup", subgroup, 2);
  c.hexValue("functions", functions, 2);
  c.hexValue("modes", modes, 2);
  c.hexValue("special", special, 2);
  c.hexValue("adjust", a.offsetGain, 2);
  c.hexValue("points", a.calPoints, 2);
  c.hexValue("global_date", a.globalDate, 2);
  c.hexValue("co2_date", a.co2Date, 2);
  return answer(s);
}
Result features(Call& c) {
  uint8_t bytes[3] = {};
  Status s = chip().readOperatingFunctions(bytes[0]);
  if (s.ok()) s = chip().readOperatingModeSupport(bytes[1]);
  if (s.ok()) s = chip().readSpecialFeatures(bytes[2]);
  if (!s.ok()) return answer(s);
  showBytes(c, bytes);
  for (const Feature& f : FEATURES) c.value(f.key, yesNo(bytes[f.byte] & f.mask));
  c.row();
  return answer(showAdjustable(c));
}

// ---------------------------------------------------------------- measure
template <Status (e2::EE871::*READ)(e2::Co2ReadResult&)>
Result sample(Call& c) {
  e2::Co2ReadResult s;
  const Result r = answer((chip().*READ)(s));
  c.value("co2_ppm", r, s.ppm, named("CO2", 0, "ppm"));
  if (s.statusValid) {
    c.hexValue("status", s.statusByte, 2);
    c.value("co2_error", yesNo(s.co2Error));
  }
  if (s.errorCodeValid) {
    c.value("error_code", s.errorCode);
    c.value("error_text", cmd::co2ErrorCodeName(s.errorCode));
  } else if (s.errorCodeReadAttempted) {
    c.value("error_code_read", nameOf(ERRORS, s.errorCodeReadStatus.code));
  }
  return r;
}
/// Without the status byte, so nobody knows whether the probe had an error.
Result unchecked(Call& c) {
  uint16_t fast = 0, average = 0;
  const Status f = chip().readCo2Fast(fast), a = f.ok() ? chip().readCo2Average(average) : f;
  c.value("fast_ppm", answer(f), fast, named("fast", 0, "ppm"));
  c.value("average_ppm", answer(a), average, named("average", 0, "ppm"));
  return answer(a);
}
Result flags(Call& c) {
  uint8_t status = 0;
  const Result r = answer(chip().readStatus(status));
  if (!r.ok()) return r;
  c.hexValue("status", status, 2);
  c.value("co2_error", yesNo(e2::EE871::hasCo2Error(status)));
  return r;
}
Result errorCode(Call& c) {
  uint8_t code = 0;
  const Result r = answer(chip().readErrorCode(code));
  c.value("error_code", r, code);
  c.value("error_text", r, cmd::co2ErrorCodeName(code));
  if (r.ok()) c.line("An old code stays here. It counts only while flags says co2_error: yes.");
  return r;
}

// ---------------------------------------------------------------- settings in the flash of the probe
Status showInterval(Call& c) {
  uint16_t ds = 0;
  return show(c, "interval_ds", chip().readMeasurementInterval(ds), [&] { c.value("interval_ds", ds, named("interval", 1, "s")); });
}
Status showFactor(Call& c) {
  int8_t factor = 0;
  return show(c, "factor", chip().readCo2IntervalFactor(factor), [&] { c.value("factor", factor); });
}
Status showFilter(Call& c) {
  uint8_t filter = 0;
  return show(c, "filter", chip().readCo2Filter(filter), [&] { c.value("filter", filter); });
}
/// A probe without any mode has no such setting. But a mode that its support byte does not allow is an error.
Status readMode(uint8_t& mode) {
  const Status s = chip().readOperatingMode(mode);
  if (s.code != Err::NOT_SUPPORTED || !(known().hasLowPowerMode() || known().hasE2Priority())) return s;
  return Status::Error(Err::OUT_OF_RANGE, "The probe has a mode that it does not support", s.detail);
}
Status showMode(Call& c) {
  uint8_t mode = 0;
  return show(c, "mode", readMode(mode), [&] { c.value("mode", mode); });
}
Status showOffset(Call& c) {
  int16_t offset = 0;
  return show(c, "offset_ppm", chip().readCo2Offset(offset), [&] { c.value("offset_ppm", offset, named("offset", 0, "ppm")); });
}
Status showGain(Call& c) {
  uint16_t gain = 0;
  return show(c, "gain", chip().readCo2Gain(gain), [&] { c.value("gain", gain, named("gain * 32768")); });
}
Status showPoints(Call& c) {
  uint16_t lower = 0, upper = 0;
  const Status s = chip().readCo2CalPoints(lower, upper);
  show(c, "lower_ppm", s, [&] { c.value("lower_ppm", lower, named("lower point", 0, "ppm")); });
  return show(c, "upper_ppm", s, [&] { c.value("upper_ppm", upper, named("upper point", 0, "ppm")); });
}
/// The bytes as they stand there. A probe that was never adjusted can have some that are no date.
Status showDate(Call& c, const char* const (&keys)[3], const Status& s, const e2::AdjustmentDate& d) {
  show(c, keys[0], s, [&] { c.value(keys[0], d.year); });
  show(c, keys[1], s, [&] { c.value(keys[1], d.month); });
  return show(c, keys[2], s, [&] { c.value(keys[2], d.day); });
}
Status showCo2Date(Call& c) {
  e2::AdjustmentDate d;
  const Status s = chip().readCo2AdjustmentDate(d);
  return showDate(c, {"co2_year", "co2_month", "co2_day"}, s, d);
}
Status showGlobalDate(Call& c) {
  e2::AdjustmentDate d;
  const Status s = chip().readGlobalAdjustmentDate(d);
  return showDate(c, {"global_year", "global_month", "global_day"}, s, d);
}
Status showStoredAddress(Call& c) {
  uint8_t address = 0;
  return show(c, "stored_addr", chip().readBusAddress(address), [&] { c.value("stored_addr", address, named("address in the flash")); });
}
Status showAutoAdjust(Call& c) {
  bool isRunning = false;
  return show(c, "adjusting", chip().readAutoAdjustStatus(isRunning), [&] { c.value("adjusting", yesNo(isRunning), named("auto adjustment runs")); });
}

using Show = Status (*)(Call&);
template <Show SHOW>
Result one(Call& c) {
  return answer(SHOW(c));
}
/// Goes on after a value that the probe does not have, but not after a lost transfer.
Result showAll(Call& c, const Show* shows, size_t count) {
  for (size_t i = 0; i < count && app->console.wait(0, CALL_MS); ++i) {
    const Status s = shows[i](c);
    c.row();
    if (!s.ok() && s.code != Err::NOT_SUPPORTED) return answer(s);
  }
  return {};
}
constexpr Show INFO[] = {showGroup, showSubgroup, showMeasures, showFirmware, showSpec, showSerial, showPartName<true>};
constexpr Show CONFIG[] = {showInterval, showFactor, showFilter, showMode, showOffset, showGain, showPoints, showGlobalDate, showCo2Date, showPartName<false>, showStoredAddress};
Result info(Call& c) { return showAll(c, INFO, std::size(INFO)); }
Result config(Call& c) { return showAll(c, CONFIG, std::size(CONFIG)); }

/// The end of every command that stores. The driver has read each byte back, and knows which ones went out.
Result stored(Call& c, const Status& s) {
  const e2::PersistentOperationResult done = known().getLastPersistentOperation();
  const bool isProven = done.effect() == e2::PersistentEffect::VERIFIED;
  uint32_t writes = 0;
  for (uint32_t mask = done.attemptedMask; mask; mask >>= 1) writes += mask & 1;
  if (isProven) c.effect(Effect::Changed);
  c.verified(isProven);
  c.atEnd("writes", writes);
  return answer(s);
}
Result setInterval(Call& c) { return stored(c, chip().writeMeasurementInterval(argument<uint16_t>(c, 0))); }
Result setFactor(Call& c) { return stored(c, chip().writeCo2IntervalFactor(argument<int8_t>(c, 0))); }
Result setFilter(Call& c) { return stored(c, chip().writeCo2Filter(argument<uint8_t>(c, 0))); }
Result setMode(Call& c) { return stored(c, chip().writeOperatingMode(argument<uint8_t>(c, 0))); }
Result setOffset(Call& c) { return stored(c, chip().writeCo2Offset(argument<int16_t>(c, 0))); }
Result setGain(Call& c) { return stored(c, chip().writeCo2Gain(argument<uint16_t>(c, 0))); }
Result setPoints(Call& c) { return stored(c, chip().writeCo2CalPoints(argument<uint16_t>(c, 0), argument<uint16_t>(c, 1))); }
Result setPartName(Call& c) {
  uint8_t name[cmd::CUSTOM_PART_NAME_LEN] = {};
  const std::string_view text = c.word(0);
  std::copy(text.begin(), text.end(), name);
  return stored(c, chip().writePartName(name));
}
Result setPartBytes(Call& c) {
  uint8_t name[cmd::CUSTOM_PART_NAME_LEN] = {};
  c.hex(0, name, sizeof name);
  return stored(c, chip().writePartName(name));
}
e2::AdjustmentDate dateOf(Call& c) { return {argument<uint8_t>(c, 0), argument<uint8_t>(c, 1), argument<uint8_t>(c, 2)}; }
Result setCo2Date(Call& c) { return stored(c, chip().writeCo2AdjustmentDate(dateOf(c))); }
Result setGlobalDate(Call& c) { return stored(c, chip().writeGlobalAdjustmentDate(dateOf(c))); }
Result startAutoAdjust(Call& c) { return stored(c, chip().startAutoAdjust()); }

/// The driver writes only if the probe answers here and nobody at the new address. Nobody knows when the probe takes the new address,
/// so both are asked after each write, also if its answer was lost.
Result setAddress(Call& c) {
  const uint8_t from = known().getConfig().deviceAddress, to = argument<uint8_t>(c, 0);
  const Result r = stored(c, chip().writeBusAddress(to));
  if (to == from || known().getLastPersistentOperation().effect() == e2::PersistentEffect::NONE) return r;
  const bool isOld = lookAt(from, app->next.clockLowUs).ok(), isNew = lookAt(to, app->next.clockLowUs).ok();
  c.value("old_addr", from);
  c.value("old_answers", yesNo(isOld));
  c.value("new_addr", to);
  c.value("new_answers", yesNo(isNew));
  c.row();
  if (isNew && !isOld) {  // it has moved at once, so the driver could not read the byte back at the old address
    uint8_t address = 0;
    app->next.deviceAddress = to;
    Result moved = begin();
    if (moved.ok()) moved = answer(chip().readBusAddress(address));
    if (!moved.ok()) return moved;
    if (address != to) return answer(Status::Error(Err::E2_ERROR, "The probe answers there, but its flash has another address", address));
    c.effect(Effect::Changed);
    c.verified(true);
    return answer(chip().resyncPersistentConfig());  // for the driver the write is unclear until then
  }
  if (isOld && r.ok()) return c.line("The probe takes the new address when it is switched off and on. Then type addr, the new address and init."), r;
  c.line("Not clear which address the flash has. Switch the probe off and on and type scan. Then type addr, the address that");
  c.line("answers, init and resync.");
  return r.ok() ? answer(Status::Error(Err::DEVICE_NOT_FOUND, "Nobody answers at the old and the new address")) : r;
}

// ---------------------------------------------------------------- bytes
Result showByte(Call& c) {
  uint8_t value = 0;
  const Result r = answer(chip().customRead(argument<uint8_t>(c, 0), value));
  if (r.ok()) c.hexValue("value", value, 2);
  return r;
}
Result dump(Call& c) {
  constexpr uint32_t ROW_BYTES = 16;
  const uint32_t start = argument<uint32_t>(c, 0), end = start + argument<uint32_t>(c, 1);
  if (end > cmd::CUSTOM_MEMORY_SIZE) return {"BAD_ARGUMENT", -1, 2, "the range ends behind 0xff"};
  for (uint32_t at = start; at < end && app->console.wait(0, CALL_MS); at += ROW_BYTES) {
    uint8_t data[ROW_BYTES] = {};
    const size_t size = std::min(ROW_BYTES, end - at);
    const Result r = answer(chip().customRead(static_cast<uint8_t>(at), data, size));
    if (!r.ok()) return r;
    c.hexValue("start", at, 2, plain());
    c.bytes("data", data, size);
    c.row();
  }
  return {};
}
Result setByte(Call& c) {
  const uint8_t address = argument<uint8_t>(c, 0);
  if (address == cmd::CUSTOM_BUS_ADDRESS) return {"BAD_ARGUMENT", -1, 1, "this is the bus address, use setaddr"};
  if (address == cmd::CUSTOM_AUTO_ADJUST) return {"BAD_ARGUMENT", -1, 1, "this starts the auto adjustment, use autoadjust start"};
  return stored(c, chip().customWrite(address, argument<uint8_t>(c, 1)));
}
Result setPointer(Call& c) { return answer(chip().setCustomPointer(argument<uint16_t>(c, 0))); }
Result control(Call& c) {
  uint8_t value = 0;
  const Result r = answer(chip().readControlByte(argument<uint8_t>(c, 0), value));
  if (r.ok()) c.hexValue("value", value, 2);
  return r;
}
Result word(Call& c) {
  uint16_t value = 0;
  const Result r = answer(chip().readU16(argument<uint8_t>(c, 0), argument<uint8_t>(c, 1), value));
  if (r.ok()) c.hexValue("value", value, 4);
  return r;
}

// ---------------------------------------------------------------- wires
struct FrameText {
  explicit FrameText(const E2Frame& f) {
    const bool isRead = f.bytes[0] & 1;
    uint8_t sum = 0;
    for (uint8_t i = 0; i < f.size; ++i) {
      acks[i] = f.isAcked(i) ? 'a' : 'n';
      if (i + 1 < f.size) sum = static_cast<uint8_t>(sum + f.bytes[i]);
    }
    pec = f.size != (isRead ? 3 : 4) ? "none" : sum == f.bytes[f.size - 1] ? "ok" : "wrong";
  }
  char acks[E2Frame::CAPACITY] = {};
  const char* pec;
};
/// Two hex digits behind 0x and nothing else, because every other byte than the wanted one can mean something to the probe.
Result sendControl(Call& c) {
  const std::string_view typed = c.word(0);
  uint8_t byte = 0;
  if (typed.size() != 4 || typed.substr(0, 2) != "0x" || !readHex(typed.substr(2), &byte, 1)) return {"BAD_ARGUMENT", -1, 1, "two hex digits behind 0x"};
  const uint32_t before = app->bus.frames;
  const bool isGood = app->bus.send(byte);
  if (app->bus.frames != before) {
    const E2Frame& f = app->bus.frame(0);
    const FrameText text(f);
    c.bytes("bytes", f.bytes, f.size);
    c.value("acks", std::string_view(text.acks, f.size));
    c.value("pec", text.pec);
  }
  if (!isGood) return answer(Status::Error(Err::BUS_STUCK, "A wire is low or the clock was held"));
  return {};
}
/// One line for each frame, the oldest first: its bytes, a for acknowledged and n for not, then the checksum.
Result trace(Call& c) {
  for (uint32_t i = std::min(app->bus.frames, E2Bus::HISTORY); i--;) {
    const E2Frame& f = app->bus.frame(i);
    const FrameText text(f);
    char line[40];
    size_t size = 0;
    const auto put = [&](std::string_view part) { size += part.copy(line + size, sizeof line - size); };
    for (uint8_t at = 0; at < f.size; ++at) put({"0123456789abcdef" + (f.bytes[at] >> 4), 1}), put({"0123456789abcdef" + (f.bytes[at] & 15), 1});
    put(" ");
    put({text.acks, f.size});
    put(" ");
    put(text.pec);
    if (!f.hasStop) put(" no stop");
    c.value("frame", std::string_view(line, size), plain());
    c.row();
  }
  c.atEnd("frames", app->bus.frames);
  return {};
}
Result levels(Call& c) {
  const bool clock = app->board.lines.clock(), data = app->board.lines.data();
  c.value("clock", clock ? "high" : "low");
  c.value("data", data ? "high" : "low");
  if (!clock || !data) return answer(Status::Error(Err::BUS_STUCK, "Somebody holds a wire low, or a pull-up is missing", clock | data << 1));
  return {};
}
/// Pulls one wire low while the other one is high. For the probe that is START and STOP, or one clock without START.
Result pins(Call& c) {
  E2Lines& l = app->board.lines;
  if (!l.clock() || !l.data()) return levels(c);
  l.setClock(false);
  l.delayUs(100);
  const bool clock = l.clock();
  l.setClock(true);
  l.delayUs(100);
  l.setData(false);
  l.delayUs(100);
  const bool data = l.data();
  l.setData(true);
  l.delayUs(100);
  c.value("clock_pulled", clock ? "high" : "low");
  c.value("data_pulled", data ? "high" : "low");
  if (clock || data) return answer(Status::Error(Err::BUS_STUCK, "A pin cannot pull its wire low", clock | data << 1));
  return levels(c);
}
/// Only looks. Between two slices the console works, so this is no logic analyzer.
Result listen(Call& c) {
  const uint32_t ms = argument<uint32_t>(c, 0), begin = now();
  c.startJob(ms + 2000);
  E2Lines& l = app->board.lines;
  bool clock = l.clock(), data = l.data();
  uint32_t clocks = 0, datas = 0;
  while (now() - begin < ms && c.keepGoing()) {
    for (int i = 0; i < 2000; ++i) {
      l.delayUs(10);
      const bool newClock = l.clock(), newData = l.data();
      clocks += newClock != clock;
      datas += newData != data;
      clock = newClock, data = newData;
    }
  }
  c.value("clock_edges", clocks);
  c.value("data_edges", datas);
  return {};
}
Result busReset(Call&) { return answer(chip().busReset()); }

// ---------------------------------------------------------------- tests
Result stress(Call& c) {
  const uint32_t count = argument<uint32_t>(c, 0);
  c.startSamples(CALL_MS + count * 800);
  Samples samples("co2_ppm", 0, "ppm");
  for (uint32_t i = 0; i < count && c.keepGoing(); ++i) {
    e2::Co2ReadResult s;
    const Result r = answer(chip().readCo2AverageSample(s));
    c.sample(samples, r, s.ppm);
    if (samples.count() == 100) c.row(samples);
  }
  c.row(samples);
  return {};
}

struct Check {
  const char* name;
  Status (*run)();
};
/// Every read that the driver has. None of them changes the probe.
constexpr Check CHECKS[] = {
    {"idle", [] { return chip().checkBusIdle(); }},
    {"probe", [] { return chip().probe(); }},
    {"firmware", [] { uint8_t a = 0, b = 0; return chip().readFirmwareVersion(a, b); }},
    {"e2_spec", [] { uint8_t a = 0; return chip().readE2SpecVersion(a); }},
    {"functions", [] { uint8_t a = 0; return chip().readOperatingFunctions(a); }},
    {"modes", [] { uint8_t a = 0; return chip().readOperatingModeSupport(a); }},
    {"special", [] { uint8_t a = 0; return chip().readSpecialFeatures(a); }},
    {"adjust", [] { e2::AdjustmentSupport a; return chip().readAdjustmentSupport(a); }},
    {"serial", [] { uint8_t a[cmd::CUSTOM_SERIAL_LEN]; return chip().readSerialNumber(a); }},
    {"part_name", [] { uint8_t a[cmd::CUSTOM_PART_NAME_LEN]; return chip().readPartName(a); }},
    {"stored_addr", [] { uint8_t a = 0; return chip().readBusAddress(a); }},
    {"interval", [] { uint16_t a = 0; return chip().readMeasurementInterval(a); }},
    {"factor", [] { int8_t a = 0; return chip().readCo2IntervalFactor(a); }},
    {"filter", [] { uint8_t a = 0; return chip().readCo2Filter(a); }},
    {"mode", [] { uint8_t a = 0; return readMode(a); }},
    {"adjusting", [] { bool a = false; return chip().readAutoAdjustStatus(a); }},
    {"offset", [] { int16_t a = 0; return chip().readCo2Offset(a); }},
    {"gain", [] { uint16_t a = 0; return chip().readCo2Gain(a); }},
    {"calpoints", [] { uint16_t a = 0, b = 0; return chip().readCo2CalPoints(a, b); }},
    {"global_date", [] { e2::AdjustmentDate a; return chip().readGlobalAdjustmentDate(a); }},
    {"co2_date", [] { e2::AdjustmentDate a; return chip().readCo2AdjustmentDate(a); }},
    {"fast", [] { e2::Co2ReadResult a; return chip().readCo2FastSample(a); }},
    {"average", [] { e2::Co2ReadResult a; return chip().readCo2AverageSample(a); }},
    {"error", [] { uint8_t a = 0; return chip().readErrorCode(a); }},
};
/// Each check stands for itself: a failed one does not fail or hide another one.
Result selftest(Call& c) {
  c.startJob(CALL_MS);
  Result first;
  uint32_t good = 0, missing = 0;
  for (const Check& check : CHECKS) {
    if (!c.keepGoing()) break;
    const Status s = check.run();
    const bool isMissing = s.code == Err::NOT_SUPPORTED;
    good += s.ok();
    missing += isMissing;
    c.value(check.name, isMissing ? "none" : nameOf(ERRORS, s.code));
    c.row();
    if (!s.ok() && !isMissing && first.ok()) first = answer(s);
  }
  c.atEnd("good", good);
  c.atEnd("missing", missing);
  return first;
}
Result stressMix(Call& c) {
  const uint32_t count = argument<uint32_t>(c, 0);
  c.startSamples(CALL_MS + count * 4000);
  for (uint32_t i = 0; i < count && c.keepGoing(); ++i) {
    const Check& check = CHECKS[i % std::size(CHECKS)];
    const Status s = check.run();
    const Result r = s.code == Err::NOT_SUPPORTED ? Result{} : answer(s);
    c.sample(r);
    if (r.ok()) continue;
    c.value(check.name, r.name);
    c.row();
  }
  return {};
}

// ---------------------------------------------------------------- table
constexpr const char* FLASH = "one setting in the flash of the probe is written";
constexpr const char* ADJUSTMENT = "the adjustment in the flash of the probe is written, its values change";
constexpr const char* NAME = "16 bytes in the flash of the probe are written";
constexpr const char* DATE = "3 bytes in the flash of the probe are written";

constexpr Row TABLE[] = {
    HELP, VERSION, STATUS(showState), RESULT, CANCEL, COLOR,

    Row("init", "", Class::Setting, "driver", "Start the driver. It reads the identity and writes nothing", init).alias("begin"),
    Row("end", "", Class::Setting, "driver", "Stop the driver", end),
    Row("recover", "", Class::Setting, "driver", "Free the bus and read the identity again", recover),
    Row("invalidate", "", Class::Setting, "driver", "Forget what the driver knows about the probe", invalidate),
    Row("resync", "", Class::Setting, "driver", "Read all settings again after an unclear write", resync),
    Row("addr", "", Class::Cached, "driver", "Selected and used address", showAddress),
    Row("addr", "<0..7>", Class::Cached, "driver", "Address for the next init", selectAddress).example("addr 0"),
    Row("clock", "<100..995>", Class::Cached, "driver", "Length of a clock phase in us for the next init", selectClock).example("clock 100"),
    Row("retries", "<0..3>", Class::Cached, "driver", "More tries after a refused CO2 or status read, for the next init", selectRetries).example("retries 0"),
    Row("health", "", Class::Cached, "driver", "Counters and last errors", health),
    Row("settings", "", Class::Cached, "driver", "Times and limits of the driver", settings),
    Row("caps", "", Class::Cached, "driver", "Features that init or recover has read", capabilities),
    Row("operation", "", Class::Cached, "driver", "What the last flash write has reached", operation),
    Row("bounds", "", Class::Cached, "driver", "Longest time of each kind of call", bounds),

    Row("read", "", Class::Read, "co2", "Averaged value, then the status", sample<&e2::EE871::readCo2AverageSample>),
    Row("read fast", "", Class::Read, "co2", "Fast value, then the status", sample<&e2::EE871::readCo2FastSample>),
    Row("unchecked", "", Class::Read, "co2", "Both values without the status", unchecked),
    Row("flags", "", Class::Read, "co2", "Status byte. This can start a measurement", flags),
    Row("error", "", Class::Read, "co2", "Register with the last error code", errorCode),

    Row("probe", "", Class::Read, "chip", "Is an EE871 there, and what can it do?", probe),
    Row("probe", "<0..7>", Class::Read, "chip", "Is an EE871 at this address? The driver keeps its own one", probeAddress).example("probe 0"),
    Row("scan", "", Class::Read, "chip", "Look for an EE871 at the 8 addresses", scan),
    Row("info", "", Class::Read, "chip", "Identity, versions, serial number, part name", info),
    Row("features", "", Class::Read, "chip", "Support bytes 03h to 09h, read now", features),

    Row("config", "", Class::Read, "flash", "All settings of the probe", config),
    Row("interval", "", Class::Read, "flash", "Measuring interval", one<showInterval>),
    Row("interval", "<15.0..3600.0>", Class::Stored, "flash", "Set the measuring interval in s", setInterval).change(FLASH).example("interval 15.0 confirm"),
    Row("factor", "", Class::Read, "flash", "Interval factor of CO2", one<showFactor>),
    Row("factor", "<-128..127>", Class::Stored, "flash", "Set the factor: above 0 multiplies, below 0 divides", setFactor).change(FLASH).example("factor 1 confirm"),
    Row("filter", "", Class::Read, "flash", "Filter of CO2", one<showFilter>),
    Row("filter", "<0..255>", Class::Stored, "flash", "Set the filter of CO2", setFilter).change(FLASH).example("filter 1 confirm"),
    Row("mode", "", Class::Read, "flash", "Operating mode", one<showMode>),
    Row("mode", "<0..3>", Class::Stored, "flash", "Set the mode: 1 low power, 2 E2 first, 3 both", setMode).change(FLASH).example("mode 0 confirm"),
    Row("partname", "", Class::Read, "flash", "Part name as text and as bytes", one<showPartName<true>>),
    Row("partname", "<name:text 16>", Class::Stored, "flash", "Write the part name, zeros behind it", setPartName).change(NAME).example("partname probe 1 confirm"),
    Row("partname hex", "<data:hex 16..16>", Class::Stored, "flash", "Write the 16 bytes of the part name", setPartBytes).change(NAME).example("partname hex 70726f62652031000000000000000000 confirm"),
    Row("setaddr", "", Class::Read, "flash", "Address in the flash", one<showStoredAddress>),
    Row("setaddr", "<0..7>", Class::Address, "flash", "Give the probe a new address, with no other probe on the wires", setAddress).change("the probe answers only at the new address").example("setaddr 1 confirm"),

    Row("offset", "", Class::Read, "adjust", "Offset of CO2", one<showOffset>),
    Row("offset", "<-32768..32767>", Class::Stored, "adjust", "Set the offset of CO2 in ppm", setOffset).change(ADJUSTMENT).example("offset 0 confirm"),
    Row("gain", "", Class::Read, "adjust", "Gain of CO2, 32768 is 1", one<showGain>),
    Row("gain", "<0..65535>", Class::Stored, "adjust", "Set the gain of CO2, 32768 is 1", setGain).change(ADJUSTMENT).example("gain 32768 confirm"),
    Row("calpoints", "", Class::Read, "adjust", "Points of the last adjustment", one<showPoints>),
    Row("calpoints", "<lower:0..65535> <upper:0..65535>", Class::Stored, "adjust", "Note the points in ppm", setPoints)
        .change("4 bytes in the flash of the probe are written")
        .example("calpoints 0 50000 confirm"),
    Row("date co2", "", Class::Read, "adjust", "Date of the last CO2 adjustment, years since 2000", one<showCo2Date>),
    Row("date co2", "<year:0..99> <month:1..12> <day:1..31>", Class::Stored, "adjust", "Note the date of the CO2 adjustment", setCo2Date)
        .change(DATE)
        .example("date co2 26 12 31 confirm"),
    Row("date global", "", Class::Read, "adjust", "Date of the last adjustment, years since 2000", one<showGlobalDate>),
    Row("date global", "<year:0..99> <month:1..12> <day:1..31>", Class::Stored, "adjust", "Note the date of the adjustment", setGlobalDate)
        .change(DATE)
        .example("date global 26 12 31 confirm"),
    Row("autoadjust", "", Class::Read, "adjust", "Does the auto adjustment run?", one<showAutoAdjust>),
    Row("autoadjust start", "", Class::Stored, "adjust", "Start the auto adjustment. Nothing can stop it", startAutoAdjust)
        .change("the probe adjusts itself for some minutes. Nothing can stop or undo it"),

    Row("reg", "<0..255>", Class::Read, "bytes", "One byte of the custom memory", showByte).example("reg 0xc6"),
    Row("reg dump", "<start:0..255> <count:1..256>", Class::Read, "bytes", "Bytes of the custom memory", dump).example("reg dump 0 16"),
    Row("reg write", "<addr:0..255> <value:0..255>", Class::Stored, "bytes", "Write one byte of the custom memory", setByte)
        .change("one byte in the flash of the probe is written, without a check of its meaning")
        .example("reg write 0xd3 1 confirm"),
    Row("pointer", "<0..255>", Class::Read, "bytes", "Move the pointer of the custom memory", setPointer).example("pointer 0"),
    Row("control", "<0..15>", Class::Read, "bytes", "Read by main command, 7 is the status", control).example("control 7"),
    Row("word", "<low:0..15> <high:0..15>", Class::Read, "bytes", "Read two bytes by main command", word).example("word 0xe 0xf"),
    Row("tx", "<control:text 4>", Class::Read, "bytes", "Send a control byte, also to another address", sendControl).example("tx 0x71"),

    Row("levels", "", Class::Cached, "wires", "Levels of clock and data", levels),
    Row("pins", "", Class::Read, "wires", "Pull each wire low for a moment", pins),
    Row("listen", "<10..10000>", Class::Read, "wires", "Count edges for some ms, send nothing", listen).example("listen 1000"),
    Row("speeds", "", Class::Read, "wires", "Look for the probe with 6 clock speeds", speeds),
    Row("trace", "", Class::Cached, "wires", "The last 32 frames on the bus", trace),
    Row("busreset", "", Class::Bus, "wires", "Nine clocks and a STOP", busReset).change("every device on these wires drops its frame"),

    Row("selftest", "", Class::Read, "tests", "Every read of the driver once", selftest),
    Row("stress", "<1..100000>", Class::Read, "tests", "Repeat read, 100 values in a row", stress).example("stress 10"),
    Row("stress mix", "<1..20000>", Class::Read, "tests", "Repeat the reads of selftest, shows only errors", stressMix).example("stress mix 50"),
};
static_assert(firstBadRow(TABLE) == -1);

const char* cleanOf(std::string_view gitStatus) { return gitStatus == "clean" ? "yes" : gitStatus == "dirty" ? "no" : "unknown"; }

}  // namespace

// ---------------------------------------------------------------- the one object
void Ee871Console::ReportedBus::onIdle() { (void)console_.wait(0, CALL_MS); }
/// A byte that could be stored is "unknown" until the driver has read it back: the probe acknowledges the PEC before it checks it.
void Ee871Console::ReportedBus::onFrame(const E2Frame& frame) { console_.effect(frame.mayStore() ? Effect::Unknown : Effect::None); }

Ee871Console::Ee871Console(const Ee871Board& mainBoard)
    : board(mainBoard),
      identity{"EE871-E2", e2::VERSION, mainBoard.commit, cleanOf(mainBoard.gitStatus), "EE871", "none"},
      console(mainBoard.port, identity, TABLE),
      bus(mainBoard.lines, console) {
  app = this;
  bus.connect(next);
  next.delayMs = onWait;
  next.deviceAddress = board.address;
}
void Ee871Console::start() {
  console.start([](Call&) { return begin(); });
}
const Row* Ee871Console::table(size_t& rows) {
  rows = std::size(TABLE);
  return TABLE;
}
