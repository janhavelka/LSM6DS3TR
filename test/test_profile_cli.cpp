/// @file test_profile_cli.cpp
/// @brief Exhaustive native tests for the shared example profile CLI helper.

#include <unity.h>

#include <cstddef>
#include <cstdint>
#include <initializer_list>

#include "../examples/common/ProfileCli.h"
#include "support/FakeBus.h"

using namespace LSM6DS3TR;

namespace {

template <typename Enum>
void assertEnumEqual(Enum expected, Enum actual) {
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(expected),
                          static_cast<uint8_t>(actual));
}

void assertStatusCode(Err expected, const Status& actual) {
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(expected),
                          static_cast<uint8_t>(actual.code));
}

Status setOne(DeviceProfile& profile, const char* field, const char* value) {
  const char* values[] = {value};
  return profile_cli::setField(profile, field, values, 1U);
}

void assertAtomicError(DeviceProfile& profile, const char* field,
                       const char* const* values, size_t valueCount,
                       Err expected) {
  const DeviceProfile before = profile;
  const Status status = profile_cli::setField(profile, field, values, valueCount);
  assertStatusCode(expected, status);
  TEST_ASSERT_TRUE(profile_cli::equal(before, profile));
}

void assertValid(const DeviceProfile& profile) {
  TEST_ASSERT_TRUE(validateProfile(profile).ok());
}

void assertDifferent(const DeviceProfile& lhs, const DeviceProfile& rhs) {
  TEST_ASSERT_FALSE(profile_cli::equal(lhs, rhs));
  TEST_ASSERT_FALSE(profile_cli::equal(rhs, lhs));
}

OperationResult finishOperation(LSM6DS3TR::LSM6DS3TR& driver,
                                LSM6DS3TRTest::FakeBus& bus,
                                OperationToken token) {
  for (uint32_t polls = 0; polls < 300000U && driver.operationActive(); ++polls) {
    const uint32_t before = bus.transferCalls;
    const PollResult poll = driver.poll(bus.nowMs, 1);
    TEST_ASSERT_EQUAL_UINT32(bus.transferCalls - before, poll.transactionsUsed);
    TEST_ASSERT_LESS_OR_EQUAL_UINT8(1, poll.transactionsUsed);
    ++bus.nowMs;
  }
  TEST_ASSERT_FALSE_MESSAGE(driver.operationActive(),
                            "profile CLI operation exceeded its test bound");
  OperationResult result{};
  TEST_ASSERT_TRUE(driver.takeResult(token, result).ok());
  return result;
}

void test_profile_cli_names_cover_every_enum_value() {
  TEST_ASSERT_EQUAL_STRING("off", profile_cli::boolName(false));
  TEST_ASSERT_EQUAL_STRING("on", profile_cli::boolName(true));

  struct OdrCase {
    Odr value;
    const char* name;
  };
  static constexpr OdrCase ODR_CASES[] = {
      {Odr::POWER_DOWN, "pd"}, {Odr::HZ_1_6, "1.6"},
      {Odr::HZ_12_5, "12.5"}, {Odr::HZ_26, "26"},
      {Odr::HZ_52, "52"},     {Odr::HZ_104, "104"},
      {Odr::HZ_208, "208"},   {Odr::HZ_416, "416"},
      {Odr::HZ_833, "833"},   {Odr::HZ_1660, "1660"},
      {Odr::HZ_3330, "3330"}, {Odr::HZ_6660, "6660"},
  };
  for (const OdrCase& entry : ODR_CASES) {
    TEST_ASSERT_EQUAL_STRING(entry.name, profile_cli::odrName(entry.value));
  }
  TEST_ASSERT_EQUAL_STRING("invalid",
                           profile_cli::odrName(static_cast<Odr>(0xFE)));

  struct AccelFsCase {
    AccelFs value;
    const char* name;
  };
  static constexpr AccelFsCase ACCEL_FS_CASES[] = {
      {AccelFs::G_2, "2"}, {AccelFs::G_4, "4"},
      {AccelFs::G_8, "8"}, {AccelFs::G_16, "16"},
  };
  for (const AccelFsCase& entry : ACCEL_FS_CASES) {
    TEST_ASSERT_EQUAL_STRING(entry.name, profile_cli::accelFsName(entry.value));
  }
  TEST_ASSERT_EQUAL_STRING(
      "invalid", profile_cli::accelFsName(static_cast<AccelFs>(0xFE)));

  struct GyroFsCase {
    GyroFs value;
    const char* name;
  };
  static constexpr GyroFsCase GYRO_FS_CASES[] = {
      {GyroFs::DPS_125, "125"},   {GyroFs::DPS_250, "250"},
      {GyroFs::DPS_500, "500"},   {GyroFs::DPS_1000, "1000"},
      {GyroFs::DPS_2000, "2000"},
  };
  for (const GyroFsCase& entry : GYRO_FS_CASES) {
    TEST_ASSERT_EQUAL_STRING(entry.name, profile_cli::gyroFsName(entry.value));
  }
  TEST_ASSERT_EQUAL_STRING(
      "invalid", profile_cli::gyroFsName(static_cast<GyroFs>(0xFE)));

  TEST_ASSERT_EQUAL_STRING(
      "hp", profile_cli::accelPowerName(AccelPowerMode::HIGH_PERFORMANCE));
  TEST_ASSERT_EQUAL_STRING(
      "lp", profile_cli::accelPowerName(AccelPowerMode::LOW_POWER_NORMAL));
  TEST_ASSERT_EQUAL_STRING(
      "invalid",
      profile_cli::accelPowerName(static_cast<AccelPowerMode>(0xFE)));
  TEST_ASSERT_EQUAL_STRING(
      "hp", profile_cli::gyroPowerName(GyroPowerMode::HIGH_PERFORMANCE));
  TEST_ASSERT_EQUAL_STRING(
      "lp", profile_cli::gyroPowerName(GyroPowerMode::LOW_POWER_NORMAL));
  TEST_ASSERT_EQUAL_STRING(
      "invalid",
      profile_cli::gyroPowerName(static_cast<GyroPowerMode>(0xFE)));

  struct HpfCase {
    GyroHpfMode value;
    const char* name;
  };
  static constexpr HpfCase HPF_CASES[] = {
      {GyroHpfMode::HZ_0_016, "0.016"},
      {GyroHpfMode::HZ_0_065, "0.065"},
      {GyroHpfMode::HZ_0_260, "0.260"},
      {GyroHpfMode::HZ_1_040, "1.040"},
  };
  for (const HpfCase& entry : HPF_CASES) {
    TEST_ASSERT_EQUAL_STRING(entry.name,
                             profile_cli::gyroHpfModeName(entry.value));
  }
  TEST_ASSERT_EQUAL_STRING(
      "invalid",
      profile_cli::gyroHpfModeName(static_cast<GyroHpfMode>(0xFE)));

  TEST_ASSERT_EQUAL_STRING(
      "1", profile_cli::offsetWeightName(AccelOffsetWeight::MG_1));
  TEST_ASSERT_EQUAL_STRING(
      "16", profile_cli::offsetWeightName(AccelOffsetWeight::MG_16));
  TEST_ASSERT_EQUAL_STRING(
      "invalid",
      profile_cli::offsetWeightName(static_cast<AccelOffsetWeight>(0xFE)));
}

void test_profile_cli_equal_compares_every_profile_field() {
  const DeviceProfile baseline;
  DeviceProfile candidate = baseline;
  TEST_ASSERT_TRUE(profile_cli::equal(baseline, candidate));

  candidate.accelOdr = Odr::HZ_208;
  assertDifferent(baseline, candidate);
  candidate = baseline;
  candidate.accelFullScale = AccelFs::G_4;
  assertDifferent(baseline, candidate);
  candidate = baseline;
  candidate.accelPowerMode = AccelPowerMode::LOW_POWER_NORMAL;
  assertDifferent(baseline, candidate);
  candidate = baseline;
  candidate.gyroOdr = Odr::HZ_208;
  assertDifferent(baseline, candidate);
  candidate = baseline;
  candidate.gyroFullScale = GyroFs::DPS_500;
  assertDifferent(baseline, candidate);
  candidate = baseline;
  candidate.gyroPowerMode = GyroPowerMode::LOW_POWER_NORMAL;
  assertDifferent(baseline, candidate);
  candidate = baseline;
  candidate.accelFilter.lpf2Enabled = true;
  assertDifferent(baseline, candidate);
  candidate = baseline;
  candidate.accelFilter.highPassSlopeEnabled = true;
  assertDifferent(baseline, candidate);
  candidate = baseline;
  candidate.accelFilter.lowPassOn6d = true;
  assertDifferent(baseline, candidate);
  candidate = baseline;
  candidate.gyroFilter.lpf1Enabled = true;
  assertDifferent(baseline, candidate);
  candidate = baseline;
  candidate.gyroFilter.highPassEnabled = true;
  assertDifferent(baseline, candidate);
  candidate = baseline;
  candidate.gyroFilter.highPassMode = GyroHpfMode::HZ_0_065;
  assertDifferent(baseline, candidate);
  candidate = baseline;
  candidate.gyroSleepEnabled = true;
  assertDifferent(baseline, candidate);
  candidate = baseline;
  candidate.blockDataUpdate = false;
  assertDifferent(baseline, candidate);
  candidate = baseline;
  candidate.accelOffsetWeight = AccelOffsetWeight::MG_16;
  assertDifferent(baseline, candidate);
  candidate = baseline;
  candidate.accelUserOffset.x = 1;
  assertDifferent(baseline, candidate);
  candidate = baseline;
  candidate.accelUserOffset.y = -1;
  assertDifferent(baseline, candidate);
  candidate = baseline;
  candidate.accelUserOffset.z = 127;
  assertDifferent(baseline, candidate);
  candidate = baseline;
  candidate.fifo.enabled = true;
  assertDifferent(baseline, candidate);
  candidate = baseline;
  candidate.fifo.mode = FifoMode::FIFO;
  assertDifferent(baseline, candidate);
  candidate = baseline;
  candidate.fifo.odr = Odr::HZ_104;
  assertDifferent(baseline, candidate);
  candidate = baseline;
  candidate.fifo.gyroDecimation = FifoDecimation::EVERY_1;
  assertDifferent(baseline, candidate);
  candidate = baseline;
  candidate.fifo.accelDecimation = FifoDecimation::EVERY_1;
  assertDifferent(baseline, candidate);
  candidate = baseline;
  candidate.fifo.watermarkWords = 1;
  assertDifferent(baseline, candidate);
  candidate = baseline;
  candidate.fifo.fourthDataset = FifoFourthDataset::TEMPERATURE;
  assertDifferent(baseline, candidate);
  candidate = baseline;
  candidate.fifo.fourthDecimation = FifoDecimation::EVERY_1;
  assertDifferent(baseline, candidate);
  candidate = baseline;
  candidate.fifo.trigger = FifoTrigger::STEP_EVENT;
  assertDifferent(baseline, candidate);
  candidate = baseline;
  candidate.fifo.timestampResolution = TimestampResolution::US_25;
  assertDifferent(baseline, candidate);
  candidate = baseline;
  candidate.interrupts.enabled = true;
  assertDifferent(baseline, candidate);

  candidate = baseline;
  TEST_ASSERT_TRUE(profile_cli::equal(candidate, baseline));

  DeviceProfile nonDefault;
  nonDefault.accelOdr = Odr::HZ_208;
  nonDefault.accelFullScale = AccelFs::G_8;
  nonDefault.accelPowerMode = AccelPowerMode::LOW_POWER_NORMAL;
  nonDefault.accelFilter.lpf2Enabled = true;
  nonDefault.gyroOdr = Odr::HZ_416;
  nonDefault.gyroFullScale = GyroFs::DPS_1000;
  nonDefault.gyroFilter.lpf1Enabled = true;
  nonDefault.gyroFilter.highPassMode = GyroHpfMode::HZ_1_040;
  nonDefault.gyroSleepEnabled = true;
  nonDefault.accelOffsetWeight = AccelOffsetWeight::MG_16;
  nonDefault.accelUserOffset = {-127, 42, 127};
  const DeviceProfile identical = nonDefault;
  TEST_ASSERT_TRUE(profile_cli::equal(nonDefault, identical));
}

void test_profile_cli_bool_and_signed_parsers_are_total_and_atomic() {
  struct BoolCase {
    const char* text;
    bool expected;
  };
  static constexpr BoolCase BOOL_CASES[] = {
      {"1", true},   {"on", true},   {"true", true},
      {"0", false}, {"off", false}, {"false", false},
  };
  for (const BoolCase& entry : BOOL_CASES) {
    bool value = !entry.expected;
    TEST_ASSERT_TRUE(profile_cli::parseBool(entry.text, value));
    TEST_ASSERT_EQUAL(entry.expected, value);
  }
  const char* invalidBools[] = {nullptr, "", "2", "ON", " true", "false ",
                                "yes"};
  for (const char* text : invalidBools) {
    bool value = true;
    TEST_ASSERT_FALSE(profile_cli::parseBool(text, value));
    TEST_ASSERT_TRUE(value);
  }

  struct SignedCase {
    const char* text;
    int32_t expected;
  };
  static constexpr SignedCase SIGNED_CASES[] = {
      {"-127", -127}, {"127", 127}, {"0", 0}, {"+42", 42},
      {"017", 15},    {"0x7f", 127}, {"-0x7f", -127}, {" 12", 12},
  };
  for (const SignedCase& entry : SIGNED_CASES) {
    int32_t value = 99;
    TEST_ASSERT_TRUE(profile_cli::parseSigned(entry.text, -127, 127, value));
    TEST_ASSERT_EQUAL_INT32(entry.expected, value);
  }
  const char* invalidSigned[] = {nullptr,
                                 "",
                                 "-128",
                                 "128",
                                 "12x",
                                 "12 ",
                                 "999999999999999999999999999999999"};
  for (const char* text : invalidSigned) {
    int32_t value = 37;
    TEST_ASSERT_FALSE(profile_cli::parseSigned(text, -127, 127, value));
    TEST_ASSERT_EQUAL_INT32(37, value);
  }
  int32_t reversedRangeValue = 17;
  TEST_ASSERT_FALSE(
      profile_cli::parseSigned("0", 1, -1, reversedRangeValue));
  TEST_ASSERT_EQUAL_INT32(17, reversedRangeValue);

  const Status invalid = profile_cli::invalidValue("bad value");
  assertStatusCode(Err::INVALID_PARAM, invalid);
  TEST_ASSERT_EQUAL_STRING("bad value", invalid.msg);
}

void test_profile_cli_odr_parser_covers_all_tokens_and_is_atomic() {
  struct Case {
    const char* text;
    Odr expected;
  };
  static constexpr Case CASES[] = {
      {"pd", Odr::POWER_DOWN}, {"powerdown", Odr::POWER_DOWN},
      {"1.6", Odr::HZ_1_6},   {"12.5", Odr::HZ_12_5},
      {"26", Odr::HZ_26},     {"52", Odr::HZ_52},
      {"104", Odr::HZ_104},   {"208", Odr::HZ_208},
      {"416", Odr::HZ_416},   {"833", Odr::HZ_833},
      {"1660", Odr::HZ_1660}, {"3330", Odr::HZ_3330},
      {"6660", Odr::HZ_6660},
  };
  for (const Case& entry : CASES) {
    Odr value = Odr::HZ_104;
    TEST_ASSERT_TRUE(profile_cli::parseOdr(entry.text, value));
    assertEnumEqual(entry.expected, value);
  }
  const char* invalid[] = {nullptr, "", "PD", "0", "1", "12", "104Hz",
                           "6660 "};
  for (const char* text : invalid) {
    Odr value = Odr::HZ_104;
    TEST_ASSERT_FALSE(profile_cli::parseOdr(text, value));
    assertEnumEqual(Odr::HZ_104, value);
  }
}

void test_profile_cli_range_power_and_hpf_parsers_cover_all_tokens() {
  struct AccelFsCase {
    const char* text;
    AccelFs expected;
  };
  static constexpr AccelFsCase ACCEL_CASES[] = {
      {"2", AccelFs::G_2}, {"4", AccelFs::G_4},
      {"8", AccelFs::G_8}, {"16", AccelFs::G_16},
  };
  for (const AccelFsCase& entry : ACCEL_CASES) {
    AccelFs value = AccelFs::G_2;
    TEST_ASSERT_TRUE(profile_cli::parseAccelFs(entry.text, value));
    assertEnumEqual(entry.expected, value);
  }
  AccelFs accelFs = AccelFs::G_8;
  TEST_ASSERT_FALSE(profile_cli::parseAccelFs(nullptr, accelFs));
  assertEnumEqual(AccelFs::G_8, accelFs);
  TEST_ASSERT_FALSE(profile_cli::parseAccelFs("3", accelFs));
  assertEnumEqual(AccelFs::G_8, accelFs);

  struct GyroFsCase {
    const char* text;
    GyroFs expected;
  };
  static constexpr GyroFsCase GYRO_CASES[] = {
      {"125", GyroFs::DPS_125},   {"250", GyroFs::DPS_250},
      {"500", GyroFs::DPS_500},   {"1000", GyroFs::DPS_1000},
      {"2000", GyroFs::DPS_2000},
  };
  for (const GyroFsCase& entry : GYRO_CASES) {
    GyroFs value = GyroFs::DPS_250;
    TEST_ASSERT_TRUE(profile_cli::parseGyroFs(entry.text, value));
    assertEnumEqual(entry.expected, value);
  }
  GyroFs gyroFs = GyroFs::DPS_500;
  TEST_ASSERT_FALSE(profile_cli::parseGyroFs(nullptr, gyroFs));
  assertEnumEqual(GyroFs::DPS_500, gyroFs);
  TEST_ASSERT_FALSE(profile_cli::parseGyroFs("124", gyroFs));
  assertEnumEqual(GyroFs::DPS_500, gyroFs);

  struct AccelPowerCase {
    const char* text;
    AccelPowerMode expected;
  };
  static constexpr AccelPowerCase ACCEL_POWER_CASES[] = {
      {"hp", AccelPowerMode::HIGH_PERFORMANCE},
      {"high", AccelPowerMode::HIGH_PERFORMANCE},
      {"lp", AccelPowerMode::LOW_POWER_NORMAL},
      {"low", AccelPowerMode::LOW_POWER_NORMAL},
  };
  for (const AccelPowerCase& entry : ACCEL_POWER_CASES) {
    AccelPowerMode value = AccelPowerMode::HIGH_PERFORMANCE;
    TEST_ASSERT_TRUE(profile_cli::parseAccelPower(entry.text, value));
    assertEnumEqual(entry.expected, value);
  }
  AccelPowerMode accelPower = AccelPowerMode::LOW_POWER_NORMAL;
  TEST_ASSERT_FALSE(profile_cli::parseAccelPower(nullptr, accelPower));
  assertEnumEqual(AccelPowerMode::LOW_POWER_NORMAL, accelPower);
  TEST_ASSERT_FALSE(profile_cli::parseAccelPower("normal", accelPower));
  assertEnumEqual(AccelPowerMode::LOW_POWER_NORMAL, accelPower);

  struct GyroPowerCase {
    const char* text;
    GyroPowerMode expected;
  };
  static constexpr GyroPowerCase GYRO_POWER_CASES[] = {
      {"hp", GyroPowerMode::HIGH_PERFORMANCE},
      {"high", GyroPowerMode::HIGH_PERFORMANCE},
      {"lp", GyroPowerMode::LOW_POWER_NORMAL},
      {"low", GyroPowerMode::LOW_POWER_NORMAL},
  };
  for (const GyroPowerCase& entry : GYRO_POWER_CASES) {
    GyroPowerMode value = GyroPowerMode::HIGH_PERFORMANCE;
    TEST_ASSERT_TRUE(profile_cli::parseGyroPower(entry.text, value));
    assertEnumEqual(entry.expected, value);
  }
  GyroPowerMode gyroPower = GyroPowerMode::LOW_POWER_NORMAL;
  TEST_ASSERT_FALSE(profile_cli::parseGyroPower(nullptr, gyroPower));
  assertEnumEqual(GyroPowerMode::LOW_POWER_NORMAL, gyroPower);
  TEST_ASSERT_FALSE(profile_cli::parseGyroPower("normal", gyroPower));
  assertEnumEqual(GyroPowerMode::LOW_POWER_NORMAL, gyroPower);

  struct HpfCase {
    const char* text;
    GyroHpfMode expected;
  };
  static constexpr HpfCase HPF_CASES[] = {
      {"0.016", GyroHpfMode::HZ_0_016},
      {"0.065", GyroHpfMode::HZ_0_065},
      {"0.260", GyroHpfMode::HZ_0_260},
      {"1.040", GyroHpfMode::HZ_1_040},
  };
  for (const HpfCase& entry : HPF_CASES) {
    GyroHpfMode value = GyroHpfMode::HZ_0_016;
    TEST_ASSERT_TRUE(profile_cli::parseGyroHpfMode(entry.text, value));
    assertEnumEqual(entry.expected, value);
  }
  GyroHpfMode hpf = GyroHpfMode::HZ_0_260;
  TEST_ASSERT_FALSE(profile_cli::parseGyroHpfMode(nullptr, hpf));
  assertEnumEqual(GyroHpfMode::HZ_0_260, hpf);
  TEST_ASSERT_FALSE(profile_cli::parseGyroHpfMode("0.26", hpf));
  assertEnumEqual(GyroHpfMode::HZ_0_260, hpf);
}

void test_profile_cli_set_field_accepts_every_odr_range_and_power_value() {
  struct OdrCase {
    const char* text;
    Odr expected;
  };
  static constexpr OdrCase ACCEL_ODR_CASES[] = {
      {"pd", Odr::POWER_DOWN}, {"powerdown", Odr::POWER_DOWN},
      {"1.6", Odr::HZ_1_6},   {"12.5", Odr::HZ_12_5},
      {"26", Odr::HZ_26},     {"52", Odr::HZ_52},
      {"104", Odr::HZ_104},   {"208", Odr::HZ_208},
      {"416", Odr::HZ_416},   {"833", Odr::HZ_833},
      {"1660", Odr::HZ_1660}, {"3330", Odr::HZ_3330},
      {"6660", Odr::HZ_6660},
  };
  for (const OdrCase& entry : ACCEL_ODR_CASES) {
    DeviceProfile profile;
    if (entry.expected == Odr::HZ_1_6) {
      profile.accelPowerMode = AccelPowerMode::LOW_POWER_NORMAL;
    }
    TEST_ASSERT_TRUE(setOne(profile, "xl_odr", entry.text).ok());
    assertEnumEqual(entry.expected, profile.accelOdr);
    assertValid(profile);
  }

  static constexpr OdrCase GYRO_ODR_CASES[] = {
      {"pd", Odr::POWER_DOWN}, {"powerdown", Odr::POWER_DOWN},
      {"12.5", Odr::HZ_12_5}, {"26", Odr::HZ_26},
      {"52", Odr::HZ_52},     {"104", Odr::HZ_104},
      {"208", Odr::HZ_208},   {"416", Odr::HZ_416},
      {"833", Odr::HZ_833},   {"1660", Odr::HZ_1660},
      {"3330", Odr::HZ_3330}, {"6660", Odr::HZ_6660},
  };
  for (const OdrCase& entry : GYRO_ODR_CASES) {
    DeviceProfile profile;
    TEST_ASSERT_TRUE(setOne(profile, "g_odr", entry.text).ok());
    assertEnumEqual(entry.expected, profile.gyroOdr);
    assertValid(profile);
  }

  struct AccelFsCase {
    const char* text;
    AccelFs expected;
  };
  static constexpr AccelFsCase ACCEL_FS_CASES[] = {
      {"2", AccelFs::G_2}, {"4", AccelFs::G_4},
      {"8", AccelFs::G_8}, {"16", AccelFs::G_16},
  };
  for (const AccelFsCase& entry : ACCEL_FS_CASES) {
    DeviceProfile profile;
    TEST_ASSERT_TRUE(setOne(profile, "xl_fs", entry.text).ok());
    assertEnumEqual(entry.expected, profile.accelFullScale);
    assertValid(profile);
  }

  struct GyroFsCase {
    const char* text;
    GyroFs expected;
  };
  static constexpr GyroFsCase GYRO_FS_CASES[] = {
      {"125", GyroFs::DPS_125},   {"250", GyroFs::DPS_250},
      {"500", GyroFs::DPS_500},   {"1000", GyroFs::DPS_1000},
      {"2000", GyroFs::DPS_2000},
  };
  for (const GyroFsCase& entry : GYRO_FS_CASES) {
    DeviceProfile profile;
    TEST_ASSERT_TRUE(setOne(profile, "g_fs", entry.text).ok());
    assertEnumEqual(entry.expected, profile.gyroFullScale);
    assertValid(profile);
  }

  struct AccelPowerCase {
    const char* text;
    AccelPowerMode expected;
  };
  static constexpr AccelPowerCase ACCEL_POWER_CASES[] = {
      {"hp", AccelPowerMode::HIGH_PERFORMANCE},
      {"high", AccelPowerMode::HIGH_PERFORMANCE},
      {"lp", AccelPowerMode::LOW_POWER_NORMAL},
      {"low", AccelPowerMode::LOW_POWER_NORMAL},
  };
  for (const AccelPowerCase& entry : ACCEL_POWER_CASES) {
    DeviceProfile profile;
    TEST_ASSERT_TRUE(setOne(profile, "xl_power", entry.text).ok());
    assertEnumEqual(entry.expected, profile.accelPowerMode);
    assertValid(profile);
  }

  struct GyroPowerCase {
    const char* text;
    GyroPowerMode expected;
  };
  static constexpr GyroPowerCase GYRO_POWER_CASES[] = {
      {"hp", GyroPowerMode::HIGH_PERFORMANCE},
      {"high", GyroPowerMode::HIGH_PERFORMANCE},
      {"lp", GyroPowerMode::LOW_POWER_NORMAL},
      {"low", GyroPowerMode::LOW_POWER_NORMAL},
  };
  for (const GyroPowerCase& entry : GYRO_POWER_CASES) {
    DeviceProfile profile;
    TEST_ASSERT_TRUE(setOne(profile, "g_power", entry.text).ok());
    assertEnumEqual(entry.expected, profile.gyroPowerMode);
    assertValid(profile);
  }
}

void test_profile_cli_set_field_accepts_every_filter_offset_and_policy_value() {
  static constexpr const char* FALSE_TOKENS[] = {"0", "off", "false"};
  static constexpr const char* TRUE_TOKENS[] = {"1", "on", "true"};

  for (size_t enabled = 0; enabled < 2U; ++enabled) {
    const char* const* tokens = enabled == 0U ? FALSE_TOKENS : TRUE_TOKENS;
    for (size_t index = 0; index < 3U; ++index) {
      DeviceProfile profile;
      TEST_ASSERT_TRUE(setOne(profile, "xl_lpf2", tokens[index]).ok());
      TEST_ASSERT_EQUAL(enabled != 0U, profile.accelFilter.lpf2Enabled);
      assertValid(profile);

      profile = {};
      TEST_ASSERT_TRUE(setOne(profile, "g_lpf1", tokens[index]).ok());
      TEST_ASSERT_EQUAL(enabled != 0U, profile.gyroFilter.lpf1Enabled);
      assertValid(profile);

      profile = {};
      TEST_ASSERT_TRUE(setOne(profile, "g_sleep", tokens[index]).ok());
      TEST_ASSERT_EQUAL(enabled != 0U, profile.gyroSleepEnabled);
      assertValid(profile);
    }
  }

  const char* falseInvariantFields[] = {"xl_slope_hp", "xl_6d_lpf", "g_hpf",
                                        "fifo", "interrupts"};
  for (const char* field : falseInvariantFields) {
    for (const char* token : FALSE_TOKENS) {
      DeviceProfile profile;
      TEST_ASSERT_TRUE(setOne(profile, field, token).ok());
      assertValid(profile);
    }
  }
  for (const char* token : TRUE_TOKENS) {
    DeviceProfile profile;
    TEST_ASSERT_TRUE(setOne(profile, "bdu", token).ok());
    TEST_ASSERT_TRUE(profile.blockDataUpdate);
    assertValid(profile);
  }

  struct HpfCase {
    const char* text;
    GyroHpfMode expected;
  };
  static constexpr HpfCase HPF_CASES[] = {
      {"0.016", GyroHpfMode::HZ_0_016},
      {"0.065", GyroHpfMode::HZ_0_065},
      {"0.260", GyroHpfMode::HZ_0_260},
      {"1.040", GyroHpfMode::HZ_1_040},
  };
  for (const HpfCase& entry : HPF_CASES) {
    DeviceProfile profile;
    TEST_ASSERT_TRUE(setOne(profile, "g_hpf", "on").ok());
    TEST_ASSERT_TRUE(setOne(profile, "g_hpf_mode", entry.text).ok());
    assertEnumEqual(entry.expected, profile.gyroFilter.highPassMode);
    TEST_ASSERT_TRUE(profile.gyroFilter.highPassEnabled);
    assertValid(profile);
  }

  DeviceProfile profile;
  TEST_ASSERT_TRUE(setOne(profile, "offset_weight", "1").ok());
  assertEnumEqual(AccelOffsetWeight::MG_1, profile.accelOffsetWeight);
  TEST_ASSERT_TRUE(setOne(profile, "offset_weight", "16").ok());
  assertEnumEqual(AccelOffsetWeight::MG_16, profile.accelOffsetWeight);

  const char* minimumOffset[] = {"-127", "-0x7f", "-127"};
  TEST_ASSERT_TRUE(
      profile_cli::setField(profile, "offset", minimumOffset, 3U).ok());
  TEST_ASSERT_EQUAL_INT8(-127, profile.accelUserOffset.x);
  TEST_ASSERT_EQUAL_INT8(-127, profile.accelUserOffset.y);
  TEST_ASSERT_EQUAL_INT8(-127, profile.accelUserOffset.z);
  const char* maximumOffset[] = {"127", "0x7f", "+127"};
  TEST_ASSERT_TRUE(
      profile_cli::setField(profile, "offset", maximumOffset, 3U).ok());
  TEST_ASSERT_EQUAL_INT8(127, profile.accelUserOffset.x);
  TEST_ASSERT_EQUAL_INT8(127, profile.accelUserOffset.y);
  TEST_ASSERT_EQUAL_INT8(127, profile.accelUserOffset.z);
  const char* mixedOffset[] = {"-1", "0", "1"};
  TEST_ASSERT_TRUE(
      profile_cli::setField(profile, "offset", mixedOffset, 3U).ok());
  TEST_ASSERT_EQUAL_INT8(-1, profile.accelUserOffset.x);
  TEST_ASSERT_EQUAL_INT8(0, profile.accelUserOffset.y);
  TEST_ASSERT_EQUAL_INT8(1, profile.accelUserOffset.z);
  assertValid(profile);
}

void test_profile_cli_set_field_rejects_every_bad_arity_atomically() {
  struct OneValueField {
    const char* field;
    const char* valid;
  };
  static constexpr OneValueField FIELDS[] = {
      {"xl_odr", "104"},       {"xl_fs", "2"},
      {"xl_power", "hp"},      {"xl_lpf2", "0"},
      {"xl_slope_hp", "0"},    {"xl_6d_lpf", "0"},
      {"g_odr", "104"},        {"g_fs", "250"},
      {"g_power", "hp"},       {"g_lpf1", "0"},
      {"g_hpf", "0"},          {"g_hpf_mode", "0.016"},
      {"g_sleep", "0"},        {"bdu", "1"},
      {"offset_weight", "1"},  {"fifo", "0"},
      {"interrupts", "0"}, {"fifo_mode", "bypass"}, {"fifo_odr", "104"},
      {"fifo_g_dec", "1"}, {"fifo_xl_dec", "1"}, {"fifo_watermark", "12"},
  };
  for (const OneValueField& entry : FIELDS) {
    DeviceProfile profile;
    const char* values[] = {entry.valid, entry.valid, entry.valid};
    assertAtomicError(profile, entry.field, values, 0U, Err::INVALID_PARAM);
    assertAtomicError(profile, entry.field, values, 2U, Err::INVALID_PARAM);
    assertAtomicError(profile, entry.field, values, 3U, Err::INVALID_PARAM);
  }

  DeviceProfile profile;
  const char* offsetValues[] = {"0", "0", "0", "0"};
  assertAtomicError(profile, "offset", offsetValues, 0U, Err::INVALID_PARAM);
  assertAtomicError(profile, "offset", offsetValues, 1U, Err::INVALID_PARAM);
  assertAtomicError(profile, "offset", offsetValues, 2U, Err::INVALID_PARAM);
  assertAtomicError(profile, "offset", offsetValues, 4U, Err::INVALID_PARAM);

  const char* oneValue[] = {"104"};
  assertAtomicError(profile, nullptr, oneValue, 1U, Err::INVALID_PARAM);
  assertAtomicError(profile, "xl_odr", nullptr, 1U, Err::INVALID_PARAM);
  assertAtomicError(profile, "", oneValue, 1U, Err::INVALID_PARAM);
  assertAtomicError(profile, "unknown", oneValue, 1U, Err::INVALID_PARAM);
}

void test_profile_cli_set_field_rejects_every_bad_token_atomically() {
  struct InvalidCase {
    const char* field;
    const char* invalid;
  };
  static constexpr InvalidCase CASES[] = {
      {"xl_odr", "0"},          {"xl_fs", "3"},
      {"xl_power", "normal"},   {"xl_lpf2", "2"},
      {"xl_slope_hp", "2"},     {"xl_6d_lpf", "2"},
      {"g_odr", "0"},           {"g_fs", "124"},
      {"g_power", "normal"},    {"g_lpf1", "2"},
      {"g_hpf", "2"},           {"g_hpf_mode", "0.26"},
      {"g_sleep", "2"},         {"bdu", "2"},
      {"offset_weight", "2"},   {"fifo", "2"},
      {"interrupts", "2"}, {"fifo_mode", "triggered"}, {"fifo_odr", "invalid"},
      {"fifo_g_dec", "5"}, {"fifo_xl_dec", "64"}, {"fifo_watermark", "2048"},
  };
  for (const InvalidCase& entry : CASES) {
    DeviceProfile profile;
    const char* value[] = {entry.invalid};
    assertAtomicError(profile, entry.field, value, 1U, Err::INVALID_PARAM);
  }

  const char* invalidOffset[][3] = {
      {"-128", "0", "0"}, {"0", "128", "0"}, {"0", "0", "bad"}};
  for (const auto& values : invalidOffset) {
    DeviceProfile profile;
    assertAtomicError(profile, "offset", values, 3U, Err::INVALID_PARAM);
  }

  const char* fields[] = {
      "xl_odr",      "xl_fs",     "xl_power",  "xl_lpf2",
      "xl_slope_hp", "xl_6d_lpf", "g_odr",     "g_fs",
      "g_power",     "g_lpf1",    "g_hpf",     "g_hpf_mode",
      "g_sleep",     "bdu",       "offset_weight", "fifo",
      "interrupts", "fifo_mode", "fifo_odr", "fifo_g_dec", "fifo_xl_dec",
      "fifo_watermark",
  };
  const char* nullValue[] = {nullptr};
  for (const char* field : fields) {
    DeviceProfile profile;
    assertAtomicError(profile, field, nullValue, 1U, Err::INVALID_PARAM);
  }
  const char* nullOffsets[][3] = {
      {nullptr, "0", "0"}, {"0", nullptr, "0"}, {"0", "0", nullptr}};
  for (const auto& values : nullOffsets) {
    DeviceProfile profile;
    assertAtomicError(profile, "offset", values, 3U, Err::INVALID_PARAM);
  }
}

void test_profile_cli_set_field_rejects_all_production_invariants_atomically() {
  const char* falseTokens[] = {"0", "off", "false"};
  for (const char* token : falseTokens) {
    DeviceProfile profile;
    const char* values[] = {token};
    assertAtomicError(profile, "bdu", values, 1U,
                      Err::UNSUPPORTED_PROFILE);
  }
}

void test_profile_cli_set_field_enforces_all_cross_field_rules_atomically() {
  {
    DeviceProfile profile;
    TEST_ASSERT_TRUE(setOne(profile, "xl_power", "lp").ok());
    TEST_ASSERT_TRUE(setOne(profile, "xl_odr", "208").ok());
    assertValid(profile);
  }
  {
    DeviceProfile profile;
    TEST_ASSERT_TRUE(setOne(profile, "xl_odr", "208").ok());
    TEST_ASSERT_TRUE(setOne(profile, "xl_power", "lp").ok());
    assertValid(profile);
  }
  {
    DeviceProfile profile;
    const char* value[] = {"1.6"};
    assertAtomicError(profile, "xl_odr", value, 1U, Err::INVALID_CONFIG);
  }
  {
    DeviceProfile profile;
    TEST_ASSERT_TRUE(setOne(profile, "xl_power", "lp").ok());
    TEST_ASSERT_TRUE(setOne(profile, "xl_odr", "1.6").ok());
    const char* value[] = {"hp"};
    assertAtomicError(profile, "xl_power", value, 1U, Err::INVALID_CONFIG);
  }
  const char* highOdrs[] = {"416", "833", "1660", "3330", "6660"};
  for (const char* highOdr : highOdrs) {
    DeviceProfile lowPower;
    TEST_ASSERT_TRUE(setOne(lowPower, "xl_power", "lp").ok());
    const char* value[] = {highOdr};
    assertAtomicError(lowPower, "xl_odr", value, 1U, Err::INVALID_CONFIG);

    DeviceProfile highRate;
    TEST_ASSERT_TRUE(setOne(highRate, "xl_odr", highOdr).ok());
    const char* lp[] = {"lp"};
    assertAtomicError(highRate, "xl_power", lp, 1U, Err::INVALID_CONFIG);
  }
  {
    DeviceProfile profile;
    const char* value[] = {"1.6"};
    assertAtomicError(profile, "g_odr", value, 1U, Err::INVALID_PARAM);
  }
  {
    DeviceProfile profile;
    TEST_ASSERT_TRUE(setOne(profile, "g_power", "lp").ok());
    TEST_ASSERT_TRUE(setOne(profile, "g_odr", "208").ok());
    assertValid(profile);
  }
  {
    DeviceProfile profile;
    TEST_ASSERT_TRUE(setOne(profile, "g_odr", "208").ok());
    TEST_ASSERT_TRUE(setOne(profile, "g_power", "lp").ok());
    assertValid(profile);
  }
  for (const char* highOdr : highOdrs) {
    DeviceProfile lowPower;
    TEST_ASSERT_TRUE(setOne(lowPower, "g_power", "lp").ok());
    const char* value[] = {highOdr};
    assertAtomicError(lowPower, "g_odr", value, 1U, Err::INVALID_CONFIG);

    DeviceProfile highRate;
    TEST_ASSERT_TRUE(setOne(highRate, "g_odr", highOdr).ok());
    const char* lp[] = {"lp"};
    assertAtomicError(highRate, "g_power", lp, 1U, Err::INVALID_CONFIG);
  }
  {
    DeviceProfile profile;
    TEST_ASSERT_TRUE(setOne(profile, "g_lpf1", "1").ok());
    const char* value[] = {"lp"};
    assertAtomicError(profile, "g_power", value, 1U,
                      Err::UNSUPPORTED_PROFILE);
  }
  {
    DeviceProfile profile;
    TEST_ASSERT_TRUE(setOne(profile, "g_power", "lp").ok());
    const char* value[] = {"1"};
    assertAtomicError(profile, "g_lpf1", value, 1U,
                      Err::UNSUPPORTED_PROFILE);
  }
}

void test_profile_cli_settle_budget_rounds_adds_and_saturates() {
  DeviceProfile profile{};
  TEST_ASSERT_EQUAL_UINT32(5146, profile_cli::settleBudgetMs(profile, 5000));

  profile.accelPowerMode = AccelPowerMode::LOW_POWER_NORMAL;
  profile.accelOdr = Odr::HZ_1_6;
  assertValid(profile);
  TEST_ASSERT_EQUAL_UINT32(14376, profile_cli::settleBudgetMs(profile, 5000));
  profile.accelFilter.lpf2Enabled = true;
  assertValid(profile);
  TEST_ASSERT_EQUAL_UINT32(30626, profile_cli::settleBudgetMs(profile, 5000));
  TEST_ASSERT_EQUAL_UINT32(
      UINT32_MAX, profile_cli::settleBudgetMs(profile, UINT32_MAX - 25626U));
  TEST_ASSERT_EQUAL_UINT32(
      UINT32_MAX, profile_cli::settleBudgetMs(profile, UINT32_MAX - 25625U));
  TEST_ASSERT_EQUAL_UINT32(UINT32_MAX,
                          profile_cli::settleBudgetMs(profile, UINT32_MAX));

  profile.accelOdr = Odr::HZ_12_5;
  assertValid(profile);
  TEST_ASSERT_EQUAL_UINT32(6281, profile_cli::settleBudgetMs(profile, 3000));
  profile.accelOdr = Odr::POWER_DOWN;
  profile.gyroOdr = Odr::POWER_DOWN;
  assertValid(profile);
  TEST_ASSERT_EQUAL_UINT32(3000, profile_cli::settleBudgetMs(profile, 3000));
  profile.accelFilter.hpcf = static_cast<AccelHpcf>(255);
  TEST_ASSERT_EQUAL_UINT32(UINT32_MAX, profile_cli::settleBudgetMs(profile, 5000));
}

void test_profile_cli_derived_deadline_configures_slow_profiles() {
  for (uint8_t lpf2 = 0; lpf2 < 2U; ++lpf2) {
    for (uint8_t derived = 0; derived < 2U; ++derived) {
      LSM6DS3TRTest::FakeBus bus;
      LSM6DS3TR::LSM6DS3TR driver;
      TEST_ASSERT_TRUE(driver.bind(LSM6DS3TRTest::makeDriverConfig(bus)).ok());
      DeviceProfile profile{};
      TEST_ASSERT_TRUE(setOne(profile, "xl_power", "lp").ok());
      TEST_ASSERT_TRUE(setOne(profile, "xl_odr", "1.6").ok());
      TEST_ASSERT_TRUE(setOne(profile, "xl_lpf2", lpf2 != 0U ? "on" : "off").ok());
      const uint32_t durationMs =
          derived != 0U ? profile_cli::settleBudgetMs(profile, 5000) : 5000U;
      OperationToken token{};
      TEST_ASSERT_TRUE(driver.startConfigure(
          profile, OperationTiming{bus.nowMs, bus.nowMs + durationMs}, token)
                           .inProgress());
      const OperationResult result = finishOperation(driver, bus, token);
      assertEnumEqual(derived != 0U ? OperationState::SUCCEEDED
                                   : OperationState::TIMED_OUT,
                      result.state);
      assertStatusCode(derived != 0U ? Err::OK : Err::DEADLINE_EXPIRED,
                       result.status);
      if (derived != 0U) {
        DeviceProfile verified{};
        TEST_ASSERT_TRUE(driver.getVerifiedProfile(verified, bus.nowMs).ok());
        TEST_ASSERT_TRUE(profile_cli::equal(profile, verified));
      }
    }
  }
}

void test_profile_cli_selftest_deadline_covers_verified_profile_restoration() {
  for (uint8_t derived = 0; derived < 2U; ++derived) {
    LSM6DS3TRTest::FakeBus bus;
    LSM6DS3TR::LSM6DS3TR driver;
    TEST_ASSERT_TRUE(driver.bind(LSM6DS3TRTest::makeDriverConfig(bus)).ok());
    DeviceProfile slow{};
    slow.accelPowerMode = AccelPowerMode::LOW_POWER_NORMAL;
    slow.accelOdr = Odr::HZ_1_6;
    slow.accelFilter.lpf2Enabled = true;
    OperationToken token{};
    const uint32_t configureMs = profile_cli::settleBudgetMs(slow, 5000);
    TEST_ASSERT_TRUE(driver.startConfigure(
        slow, OperationTiming{bus.nowMs, bus.nowMs + configureMs}, token)
                         .inProgress());
    TEST_ASSERT_TRUE(finishOperation(driver, bus, token).status.ok());

    // A cancelled, bus-silent configure changes desired but retains verified.
    const DeviceProfile fast{};
    TEST_ASSERT_TRUE(driver.startConfigure(
        fast, OperationTiming{bus.nowMs, bus.nowMs + 5000U}, token)
                         .inProgress());
    TEST_ASSERT_TRUE(driver.cancelActiveJob(bus.nowMs).ok());
    OperationResult cancelled{};
    TEST_ASSERT_TRUE(driver.takeResult(token, cancelled).ok());
    DeviceProfile desired{};
    DeviceProfile verified{};
    TEST_ASSERT_TRUE(driver.getDesiredProfile(desired).ok());
    TEST_ASSERT_TRUE(driver.getVerifiedProfile(verified, bus.nowMs).ok());
    TEST_ASSERT_TRUE(profile_cli::equal(fast, desired));
    TEST_ASSERT_TRUE(profile_cli::equal(slow, verified));

    const uint32_t selfTestMs =
        derived != 0U ? profile_cli::settleBudgetMs(verified, 20000) : 20000U;
    TEST_ASSERT_TRUE(driver.startSelfTest(
        SelfTestRequest{5}, OperationTiming{bus.nowMs, bus.nowMs + selfTestMs},
        token).inProgress());
    const OperationResult result = finishOperation(driver, bus, token);
    TEST_ASSERT_TRUE(result.selfTest.accelPass);
    TEST_ASSERT_TRUE(result.selfTest.gyroPass);
    assertStatusCode(derived != 0U ? Err::OK : Err::DEADLINE_EXPIRED,
                     result.selfTest.primaryStatus);
    assertStatusCode(derived != 0U ? Err::OK : Err::SETTLING,
                     result.selfTest.restorationStatus);
    assertEnumEqual(derived != 0U ? OperationState::SUCCEEDED
                                 : OperationState::TIMED_OUT,
                    result.state);
    assertStatusCode(derived != 0U ? Err::OK : Err::DEADLINE_EXPIRED,
                     result.status);
    if (derived != 0U) {
      TEST_ASSERT_TRUE(result.selfTest.restorationStatus.ok());
      TEST_ASSERT_TRUE(driver.getVerifiedProfile(verified, bus.nowMs).ok());
      TEST_ASSERT_TRUE(profile_cli::equal(slow, verified));
    }
  }
}

void test_profile_cli_fifo_profile_is_atomic_and_complete() {
  DeviceProfile profile;
  const char* modes[] = {"bypass", "fifo", "continuous"};
  for (const char* mode : modes) {
    const char* values[] = {mode, "104", "1", "2", "2047"};
    TEST_ASSERT_TRUE(profile_cli::setField(profile, "fifo", values, 5U).ok());
    TEST_ASSERT_TRUE(profile.fifo.enabled);
    TEST_ASSERT_EQUAL_STRING(mode, profile_cli::fifoModeName(profile.fifo.mode));
    assertEnumEqual(Odr::HZ_104, profile.fifo.odr);
    assertEnumEqual(FifoDecimation::EVERY_1, profile.fifo.gyroDecimation);
    assertEnumEqual(FifoDecimation::EVERY_2, profile.fifo.accelDecimation);
    TEST_ASSERT_EQUAL_UINT16(2047, profile.fifo.watermarkWords);
  }
  const char* decimations[] = {"off", "1", "2", "3", "4", "8", "16", "32"};
  for (const char* value : decimations) {
    TEST_ASSERT_TRUE(setOne(profile, "fifo_g_dec", value).ok());
    TEST_ASSERT_EQUAL_STRING(value, profile_cli::fifoDecimationName(profile.fifo.gyroDecimation));
  }
  TEST_ASSERT_TRUE(setOne(profile, "fifo_g_dec", "1").ok());
  for (const char* value : decimations) {
    TEST_ASSERT_TRUE(setOne(profile, "fifo_xl_dec", value).ok());
    TEST_ASSERT_EQUAL_STRING(value, profile_cli::fifoDecimationName(profile.fifo.accelDecimation));
  }
  TEST_ASSERT_TRUE(setOne(profile, "fifo_watermark", "0").ok());
  TEST_ASSERT_TRUE(setOne(profile, "fifo_odr", "52").ok());
  TEST_ASSERT_TRUE(setOne(profile, "fifo_mode", "bypass").ok());
  const char* badProfiles[][5] = {
      {"triggered", "104", "1", "1", "12"},
      {"continuous", "invalid", "1", "1", "12"},
      {"continuous", "104", "5", "1", "12"},
      {"continuous", "104", "1", "64", "12"},
      {"continuous", "104", "1", "1", "2048"},
  };
  for (const auto& values : badProfiles)
    assertAtomicError(profile, "fifo", values, 5U, Err::INVALID_PARAM);
  const char* values[] = {"continuous", "104", "1", "1", "12", "extra"};
  assertAtomicError(profile, "fifo", values, 4U, Err::INVALID_PARAM);
  assertAtomicError(profile, "fifo", values, 6U, Err::INVALID_PARAM);
  const char* unsupported[] = {"continuous", "104", "off", "off", "12"};
  const DeviceProfile before = profile;
  TEST_ASSERT_FALSE(profile_cli::setField(profile, "fifo", unsupported, 5U).ok());
  TEST_ASSERT_TRUE(profile_cli::equal(before, profile));
  TEST_ASSERT_TRUE(setOne(profile, "fifo", "off").ok());
  TEST_ASSERT_TRUE(profile_cli::equal(profile, DeviceProfile{}));
  TEST_ASSERT_FALSE(setOne(profile, "fifo", "on").ok());
  TEST_ASSERT_TRUE(profile_cli::equal(profile, DeviceProfile{}));
  FifoMode mode = FifoMode::FIFO;
  FifoDecimation decimation = FifoDecimation::EVERY_3;
  TEST_ASSERT_FALSE(profile_cli::parseFifoMode(nullptr, mode));
  TEST_ASSERT_FALSE(profile_cli::parseFifoMode("triggered", mode));
  assertEnumEqual(FifoMode::FIFO, mode);
  TEST_ASSERT_FALSE(profile_cli::parseFifoDecimation(nullptr, decimation));
  TEST_ASSERT_FALSE(profile_cli::parseFifoDecimation("5", decimation));
  assertEnumEqual(FifoDecimation::EVERY_3, decimation);
  TEST_ASSERT_EQUAL_STRING("invalid", profile_cli::fifoModeName(static_cast<FifoMode>(255)));
  TEST_ASSERT_EQUAL_STRING("invalid", profile_cli::fifoDecimationName(static_cast<FifoDecimation>(255)));
}


void test_profile_cli_fourth_dataset_parsers_preserve_invalid_output() {
  FifoFourthDataset fourth = FifoFourthDataset::OFF;
  const char* sources[] = {"off", "temperature", "timestamp_step"};
  const FifoFourthDataset sourceValues[] = {
      FifoFourthDataset::OFF, FifoFourthDataset::TEMPERATURE,
      FifoFourthDataset::TIMESTAMP_STEP};
  for (size_t i = 0; i < 3U; ++i) {
    TEST_ASSERT_TRUE(profile_cli::parseFifoFourthDataset(sources[i], fourth));
    assertEnumEqual(sourceValues[i], fourth);
    TEST_ASSERT_EQUAL_STRING(sources[i], profile_cli::fifoFourthDatasetName(fourth));
  }
  const char* invalidSources[] = {nullptr, "both", "sensor_hub", "temp+steps"};
  for (const char* invalid : invalidSources) {
    TEST_ASSERT_FALSE(profile_cli::parseFifoFourthDataset(invalid, fourth));
    assertEnumEqual(FifoFourthDataset::TIMESTAMP_STEP, fourth);
  }
  FifoTrigger trigger = FifoTrigger::INTERNAL;
  TEST_ASSERT_TRUE(profile_cli::parseFifoTrigger("step", trigger));
  assertEnumEqual(FifoTrigger::STEP_EVENT, trigger);
  TEST_ASSERT_EQUAL_STRING("step", profile_cli::fifoTriggerName(trigger));
  TEST_ASSERT_FALSE(profile_cli::parseFifoTrigger(nullptr, trigger));
  TEST_ASSERT_FALSE(profile_cli::parseFifoTrigger("external", trigger));
  assertEnumEqual(FifoTrigger::STEP_EVENT, trigger);
  TEST_ASSERT_TRUE(profile_cli::parseFifoTrigger("internal", trigger));
  TEST_ASSERT_EQUAL_STRING("internal", profile_cli::fifoTriggerName(trigger));
  TimestampResolution resolution = TimestampResolution::MS_6_4;
  TEST_ASSERT_TRUE(profile_cli::parseTimestampResolution("25us", resolution));
  assertEnumEqual(TimestampResolution::US_25, resolution);
  TEST_ASSERT_EQUAL_STRING("25us", profile_cli::timestampResolutionName(resolution));
  TEST_ASSERT_FALSE(profile_cli::parseTimestampResolution(nullptr, resolution));
  TEST_ASSERT_FALSE(profile_cli::parseTimestampResolution("1ms", resolution));
  assertEnumEqual(TimestampResolution::US_25, resolution);
  TEST_ASSERT_TRUE(profile_cli::parseTimestampResolution("6.4ms", resolution));
  TEST_ASSERT_EQUAL_STRING("6.4ms", profile_cli::timestampResolutionName(resolution));
  TEST_ASSERT_EQUAL_STRING("invalid", profile_cli::fifoFourthDatasetName(static_cast<FifoFourthDataset>(255)));
  TEST_ASSERT_EQUAL_STRING("invalid", profile_cli::fifoTriggerName(static_cast<FifoTrigger>(255)));
  TEST_ASSERT_EQUAL_STRING("invalid", profile_cli::timestampResolutionName(static_cast<TimestampResolution>(255)));
  TEST_ASSERT_EQUAL_STRING("gyro", profile_cli::fifoRecordKindName(FifoRecordKind::ANGULAR_RATE));
  TEST_ASSERT_EQUAL_STRING("accel", profile_cli::fifoRecordKindName(FifoRecordKind::ACCELERATION));
  TEST_ASSERT_EQUAL_STRING("temperature", profile_cli::fifoRecordKindName(FifoRecordKind::TEMPERATURE));
  TEST_ASSERT_EQUAL_STRING("timestamp_step", profile_cli::fifoRecordKindName(FifoRecordKind::TIMESTAMP_STEP));
  TEST_ASSERT_EQUAL_STRING("invalid", profile_cli::fifoRecordKindName(static_cast<FifoRecordKind>(255)));
}

void test_profile_cli_fourth_dataset_edits_are_atomic_and_bus_silent() {
  LSM6DS3TRTest::FakeBus bus;
  LSM6DS3TR::LSM6DS3TR driver;
  TEST_ASSERT_TRUE(driver.bind(LSM6DS3TRTest::makeDriverConfig(bus)).ok());
  DeviceProfile profile;
  const char* fifo[] = {"bypass", "104", "1", "1", "24"};
  TEST_ASSERT_TRUE(profile_cli::setField(profile, "fifo", fifo, 5U).ok());
  const char* temperature[] = {"temperature", "3", "internal", "6.4ms"};
  TEST_ASSERT_TRUE(profile_cli::setField(profile, "fifo_fourth", temperature, 4U).ok());
  assertEnumEqual(FifoFourthDataset::TEMPERATURE, profile.fifo.fourthDataset);
  assertEnumEqual(FifoDecimation::EVERY_3, profile.fifo.fourthDecimation);
  TEST_ASSERT_TRUE(setOne(profile, "fifo_g_dec", "off").ok());
  TEST_ASSERT_TRUE(setOne(profile, "fifo_xl_dec", "off").ok());
  TEST_ASSERT_TRUE(validateProfile(profile).ok());
  const DeviceProfile temperatureOnly = profile;
  TEST_ASSERT_FALSE(setOne(profile, "fifo_fourth", "off").ok());
  TEST_ASSERT_TRUE(profile_cli::equal(temperatureOnly, profile));
  TEST_ASSERT_FALSE(setOne(profile, "fifo_trigger", "step").ok());
  TEST_ASSERT_TRUE(profile_cli::equal(temperatureOnly, profile));
  TEST_ASSERT_FALSE(setOne(profile, "fifo_fourth_dec", "off").ok());
  TEST_ASSERT_TRUE(profile_cli::equal(temperatureOnly, profile));
  const char* timestamp[] = {"timestamp_step", "1", "step", "25us"};
  TEST_ASSERT_TRUE(profile_cli::setField(profile, "fifo_fourth", timestamp, 4U).ok());
  assertEnumEqual(FifoFourthDataset::TIMESTAMP_STEP, profile.fifo.fourthDataset);
  assertEnumEqual(FifoTrigger::STEP_EVENT, profile.fifo.trigger);
  assertEnumEqual(TimestampResolution::US_25, profile.fifo.timestampResolution);
  TEST_ASSERT_TRUE(setOne(profile, "fifo_odr", "pd").ok());
  const DeviceProfile eventOnly = profile;
  TEST_ASSERT_FALSE(setOne(profile, "fifo_trigger", "internal").ok());
  TEST_ASSERT_TRUE(profile_cli::equal(eventOnly, profile));
  TEST_ASSERT_TRUE(setOne(profile, "timestamp_resolution", "6.4ms").ok());
  const char* decimations[] = {"1", "2", "3", "4", "8", "16", "32"};
  for (const char* value : decimations)
    TEST_ASSERT_TRUE(setOne(profile, "fifo_fourth_dec", value).ok());
  const DeviceProfile beforeSlow = profile;
  TEST_ASSERT_FALSE(setOne(profile, "xl_odr", "12.5").ok());
  TEST_ASSERT_TRUE(profile_cli::equal(beforeSlow, profile));
  TEST_ASSERT_TRUE(setOne(profile, "fifo_g_dec", "1").ok());
  TEST_ASSERT_TRUE(setOne(profile, "fifo_odr", "104").ok());
  TEST_ASSERT_TRUE(setOne(profile, "fifo_fourth", "off").ok());
  assertEnumEqual(FifoFourthDataset::OFF, profile.fifo.fourthDataset);
  assertEnumEqual(FifoDecimation::OFF, profile.fifo.fourthDecimation);
  assertEnumEqual(FifoTrigger::INTERNAL, profile.fifo.trigger);
  assertEnumEqual(TimestampResolution::MS_6_4, profile.fifo.timestampResolution);
  const DeviceProfile motionOnly = profile;
  TEST_ASSERT_FALSE(setOne(profile, "fifo_fourth_dec", "1").ok());
  TEST_ASSERT_TRUE(profile_cli::equal(motionOnly, profile));
  TEST_ASSERT_EQUAL_UINT32(0, bus.transferCalls);
}

void test_profile_cli_fourth_dataset_rejects_bad_arity_and_tokens() {
  DeviceProfile profile;
  const char* fifo[] = {"bypass", "104", "1", "1", "24"};
  TEST_ASSERT_TRUE(profile_cli::setField(profile, "fifo", fifo, 5U).ok());
  const char* values[] = {"timestamp_step", "1", "step", "25us", "extra"};
  const size_t invalidCounts[] = {0U, 1U, 2U, 3U, 5U};
  for (size_t count : invalidCounts)
    assertAtomicError(profile, "fifo_fourth", values, count, Err::INVALID_PARAM);
  const char* badValues[][4] = {
      {"both", "1", "internal", "6.4ms"},
      {"sensor_hub", "1", "internal", "6.4ms"},
      {"temperature", "5", "internal", "6.4ms"},
      {"temperature", "1", "external", "6.4ms"},
      {"timestamp_step", "1", "step", "1ms"},
  };
  for (const auto& bad : badValues)
    assertAtomicError(profile, "fifo_fourth", bad, 4U, Err::INVALID_PARAM);
  const char* invalidFields[] = {"fifo_fourth_dec", "fifo_trigger", "timestamp_resolution"};
  for (const char* field : invalidFields) {
    assertAtomicError(profile, field, values, 0U, Err::INVALID_PARAM);
    assertAtomicError(profile, field, values, 2U, Err::INVALID_PARAM);
    const char* invalid[] = {"invalid"};
    assertAtomicError(profile, field, invalid, 1U, Err::INVALID_PARAM);
  }
  const char* conflicting[] = {"temperature", "1", "step", "25us"};
  const DeviceProfile before = profile;
  TEST_ASSERT_FALSE(profile_cli::setField(profile, "fifo_fourth", conflicting, 4U).ok());
  TEST_ASSERT_TRUE(profile_cli::equal(before, profile));
}


void test_profile_cli_interrupt_enum_parsers_are_total_and_atomic() {
  for (uint8_t index = 0; index < 2; ++index) {
    InterruptPolarity polarity = InterruptPolarity::ACTIVE_HIGH;
    const char* polarityText = index == 0 ? "high" : "low";
    TEST_ASSERT_TRUE(profile_cli::parseInterruptPolarity(polarityText, polarity));
    TEST_ASSERT_EQUAL_UINT8(index, static_cast<uint8_t>(polarity));
    TEST_ASSERT_EQUAL_STRING(polarityText, profile_cli::interruptPolarityName(polarity));
    TEST_ASSERT_FALSE(profile_cli::parseInterruptPolarity("invalid", polarity));
    TEST_ASSERT_EQUAL_UINT8(index, static_cast<uint8_t>(polarity));
    TEST_ASSERT_FALSE(profile_cli::parseInterruptPolarity(nullptr, polarity));

    InterruptDrive drive = InterruptDrive::PUSH_PULL;
    const char* driveText = index == 0 ? "push_pull" : "open_drain";
    TEST_ASSERT_TRUE(profile_cli::parseInterruptDrive(driveText, drive));
    TEST_ASSERT_EQUAL_STRING(driveText, profile_cli::interruptDriveName(drive));
    TEST_ASSERT_FALSE(profile_cli::parseInterruptDrive("invalid", drive));
    TEST_ASSERT_EQUAL_UINT8(index, static_cast<uint8_t>(drive));

    DataReadyMode drdy = DataReadyMode::LATCHED;
    const char* drdyText = index == 0 ? "latched" : "pulsed";
    TEST_ASSERT_TRUE(profile_cli::parseDataReadyMode(drdyText, drdy));
    TEST_ASSERT_EQUAL_STRING(drdyText, profile_cli::dataReadyModeName(drdy));
    TEST_ASSERT_FALSE(profile_cli::parseDataReadyMode("invalid", drdy));
    TEST_ASSERT_EQUAL_UINT8(index, static_cast<uint8_t>(drdy));
  }
  const char* modes[] = {"off", "6d", "4d"};
  for (uint8_t index = 0; index < 3; ++index) {
    OrientationMode mode = OrientationMode::OFF;
    TEST_ASSERT_TRUE(profile_cli::parseOrientationMode(modes[index], mode));
    TEST_ASSERT_EQUAL_UINT8(index, static_cast<uint8_t>(mode));
    TEST_ASSERT_EQUAL_STRING(modes[index], profile_cli::orientationModeName(mode));
    TEST_ASSERT_FALSE(profile_cli::parseOrientationMode("invalid", mode));
    TEST_ASSERT_EQUAL_UINT8(index, static_cast<uint8_t>(mode));
  }
  const char* thresholds[] = {"80", "70", "60", "50"};
  for (uint8_t index = 0; index < 4; ++index) {
    OrientationThreshold threshold = OrientationThreshold::DEG_80;
    TEST_ASSERT_TRUE(profile_cli::parseOrientationThreshold(thresholds[index], threshold));
    TEST_ASSERT_EQUAL_UINT8(index, static_cast<uint8_t>(threshold));
    TEST_ASSERT_EQUAL_STRING(thresholds[index], profile_cli::orientationThresholdName(threshold));
    TEST_ASSERT_FALSE(profile_cli::parseOrientationThreshold("55", threshold));
    TEST_ASSERT_EQUAL_UINT8(index, static_cast<uint8_t>(threshold));
  }
  TEST_ASSERT_EQUAL_STRING("invalid", profile_cli::interruptPolarityName(static_cast<InterruptPolarity>(9)));
  TEST_ASSERT_EQUAL_STRING("invalid", profile_cli::interruptDriveName(static_cast<InterruptDrive>(9)));
  TEST_ASSERT_EQUAL_STRING("invalid", profile_cli::dataReadyModeName(static_cast<DataReadyMode>(9)));
  TEST_ASSERT_EQUAL_STRING("invalid", profile_cli::orientationModeName(static_cast<OrientationMode>(9)));
  TEST_ASSERT_EQUAL_STRING("invalid", profile_cli::orientationThresholdName(static_cast<OrientationThreshold>(9)));
}

void test_profile_cli_interrupt_equality_covers_all_owned_fields() {
  DeviceProfile baseline;
  DeviceProfile value = baseline;
  value.interrupts.polarity = InterruptPolarity::ACTIVE_LOW; assertDifferent(baseline, value);
  value = baseline; value.interrupts.drive = InterruptDrive::OPEN_DRAIN_PAD; assertDifferent(baseline, value);
  value = baseline; value.interrupts.dataReadyMode = DataReadyMode::PULSED; assertDifferent(baseline, value);
  value = baseline; value.interrupts.latchEvents = true; assertDifferent(baseline, value);
  value = baseline; value.interrupts.int2OnInt1 = true; assertDifferent(baseline, value);
  value = baseline; value.interrupts.orientation.mode = OrientationMode::SIX_D; assertDifferent(baseline, value);
  value = baseline; value.interrupts.orientation.threshold = OrientationThreshold::DEG_50; assertDifferent(baseline, value);
  bool InterruptRoutes::* const fields[] = {
      &InterruptRoutes::accelReady, &InterruptRoutes::gyroReady, &InterruptRoutes::temperatureReady,
      &InterruptRoutes::fifoWatermark, &InterruptRoutes::fifoFull, &InterruptRoutes::fifoOverrun,
      &InterruptRoutes::stepDetected, &InterruptRoutes::stepOverflow,
      &InterruptRoutes::timestampEndCounter, &InterruptRoutes::orientation};
  for (const auto field : fields) {
    value = baseline; value.interrupts.int1.*field = true; assertDifferent(baseline, value);
    value = baseline; value.interrupts.int2.*field = true; assertDifferent(baseline, value);
  }
}

void test_profile_cli_interrupt_routes_and_orientation_are_atomic_and_bus_silent() {
  LSM6DS3TRTest::FakeBus bus;
  LSM6DS3TR::LSM6DS3TR driver;
  TEST_ASSERT_TRUE(driver.bind(LSM6DS3TRTest::makeDriverConfig(bus)).ok());
  DeviceProfile profile;
  profile.fifo.enabled = true;
  profile.fifo.mode = FifoMode::CONTINUOUS;
  profile.fifo.odr = Odr::HZ_104;
  profile.fifo.gyroDecimation = FifoDecimation::EVERY_1;
  profile.fifo.accelDecimation = FifoDecimation::EVERY_1;
  profile.fifo.fourthDataset = FifoFourthDataset::TIMESTAMP_STEP;
  profile.fifo.fourthDecimation = FifoDecimation::EVERY_1;
  assertValid(profile);
  const char* irq[] = {"low", "open_drain", "pulsed", "on", "on"};
  TEST_ASSERT_TRUE(profile_cli::setField(profile, "irq", irq, 5U).ok());
  TEST_ASSERT_TRUE(profile.interrupts.enabled);
  const char* orientation[] = {"4d", "50", "both"};
  TEST_ASSERT_TRUE(profile_cli::setField(profile, "orientation", orientation, 3U).ok());
  assertEnumEqual(OrientationMode::FOUR_D, profile.interrupts.orientation.mode);
  assertEnumEqual(OrientationThreshold::DEG_50, profile.interrupts.orientation.threshold);
  TEST_ASSERT_TRUE(profile.interrupts.int1.orientation);
  TEST_ASSERT_TRUE(profile.interrupts.int2.orientation);
  const char* sources[] = {"accel", "gyro", "temp", "watermark", "full", "overrun", "step", "step_overflow", "timestamp", "orientation"};
  const bool int1Valid[] = {true, true, false, true, true, true, true, false, true, true};
  const bool int2Valid[] = {true, true, true, true, true, true, false, true, false, true};
  for (uint8_t pin = 0; pin < 2U; ++pin) {
    for (uint8_t source = 0; source < 10U; ++source) {
      DeviceProfile candidate = profile;
      const DeviceProfile before = candidate;
      const char* values[] = {sources[source], "true"};
      const Status status = profile_cli::setField(candidate, pin == 0 ? "int1" : "int2", values, 2U);
      if ((pin == 0 ? int1Valid : int2Valid)[source]) TEST_ASSERT_TRUE(status.ok());
      else {
        TEST_ASSERT_FALSE(status.ok());
        TEST_ASSERT_TRUE(profile_cli::equal(before, candidate));
      }
    }
  }
  const char* noOrientation[] = {"off"};
  TEST_ASSERT_TRUE(profile_cli::setField(profile, "orientation", noOrientation, 1U).ok());
  TEST_ASSERT_FALSE(profile.interrupts.int1.orientation);
  TEST_ASSERT_FALSE(profile.interrupts.int2.orientation);
  assertEnumEqual(OrientationMode::OFF, profile.interrupts.orientation.mode);
  assertEnumEqual(OrientationThreshold::DEG_80, profile.interrupts.orientation.threshold);
  TEST_ASSERT_TRUE(setOne(profile, "interrupts", "off").ok());
  const DeviceProfile reference;
  TEST_ASSERT_TRUE(profile_cli::equalRoutes(reference.interrupts.int1, profile.interrupts.int1));
  TEST_ASSERT_TRUE(profile_cli::equalRoutes(reference.interrupts.int2, profile.interrupts.int2));
  TEST_ASSERT_FALSE(profile.interrupts.enabled);
  TEST_ASSERT_EQUAL_UINT32(0, bus.transferCalls);
}

void test_profile_cli_interrupt_invalid_edits_preserve_the_draft() {
  DeviceProfile profile;
  const char* irq[] = {"high", "push_pull", "latched", "off", "off", "extra"};
  const size_t counts[] = {0, 1, 2, 3, 4, 6};
  for (size_t count : counts) assertAtomicError(profile, "irq", irq, count, Err::INVALID_PARAM);
  const char* orientation[] = {"6d", "70", "int1", "extra"};
  for (size_t count : {0U, 2U, 4U})
    assertAtomicError(profile, "orientation", orientation, count, Err::INVALID_PARAM);
  const char* badOrientation[][3] = {{"6d", "70", "int3"}, {"6d", "55", "int1"}, {"tilt", "70", "both"}};
  for (const auto& values : badOrientation)
    assertAtomicError(profile, "orientation", values, 3U, Err::INVALID_PARAM);
  const char* fields[] = {"irq_polarity", "irq_drive", "irq_drdy", "irq_latch", "irq_combine"};
  for (const char* field : fields) {
    assertAtomicError(profile, field, irq, 0U, Err::INVALID_PARAM);
    assertAtomicError(profile, field, irq, 2U, Err::INVALID_PARAM);
    const char* invalid[] = {"invalid"};
    assertAtomicError(profile, field, invalid, 1U, Err::INVALID_PARAM);
  }
  const char* unknown[] = {"boot", "true"};
  assertAtomicError(profile, "int1", unknown, 2U, Err::INVALID_PARAM);
  TEST_ASSERT_TRUE(setOne(profile, "interrupts", "on").ok());
  const DeviceProfile before = profile;
  const char* unsupported[] = {"temp", "true"};
  TEST_ASSERT_FALSE(profile_cli::setField(profile, "int1", unsupported, 2U).ok());
  TEST_ASSERT_TRUE(profile_cli::equal(before, profile));
  TEST_ASSERT_TRUE(setOne(profile, "irq_polarity", "low").ok());
  TEST_ASSERT_TRUE(setOne(profile, "irq_drive", "open_drain").ok());
  TEST_ASSERT_TRUE(setOne(profile, "irq_drdy", "pulsed").ok());
  TEST_ASSERT_TRUE(setOne(profile, "irq_latch", "on").ok());
  TEST_ASSERT_TRUE(setOne(profile, "irq_combine", "on").ok());
}

void test_profile_cli_event_selection_uses_only_configured_engines() {
  DeviceProfile profile;
  EventReadRequest request{};
  TEST_ASSERT_TRUE(profile_cli::eventRequest("all", profile, request));
  TEST_ASSERT_TRUE(request.dataReady);
  TEST_ASSERT_FALSE(request.fifo);
  TEST_ASSERT_FALSE(request.embedded);
  TEST_ASSERT_FALSE(request.orientation);
  profile.fifo.enabled = true;
  profile.fifo.fourthDataset = FifoFourthDataset::TIMESTAMP_STEP;
  profile.interrupts.enabled = true;
  profile.interrupts.orientation.mode = OrientationMode::SIX_D;
  TEST_ASSERT_TRUE(profile_cli::eventRequest("all", profile, request));
  TEST_ASSERT_TRUE(request.dataReady && request.fifo && request.embedded && request.orientation);
  const char* selections[] = {"ready", "fifo", "embedded", "orientation"};
  for (uint8_t index = 0; index < 4U; ++index) {
    TEST_ASSERT_TRUE(profile_cli::eventRequest(selections[index], profile, request));
    TEST_ASSERT_EQUAL(index == 0, request.dataReady);
    TEST_ASSERT_EQUAL(index == 1, request.fifo);
    TEST_ASSERT_EQUAL(index == 2, request.embedded);
    TEST_ASSERT_EQUAL(index == 3, request.orientation);
  }
  TEST_ASSERT_FALSE(profile_cli::eventRequest("timestamp", profile, request));
  TEST_ASSERT_TRUE(request.orientation);
  TEST_ASSERT_FALSE(profile_cli::eventRequest(nullptr, profile, request));
  TEST_ASSERT_TRUE(request.orientation);
}

void test_profile_cli_callback_and_sample_budgets_bound_and_saturate() {
  TEST_ASSERT_EQUAL_UINT32(10550,
      profile_cli::callbackBudgetMs(MAX_CONFIGURE_TRANSACTIONS, 50, 5000));
  TEST_ASSERT_EQUAL_UINT32(11600,
      profile_cli::callbackBudgetMs(MAX_RESET_TRANSACTIONS, 50, 5000));
  TEST_ASSERT_EQUAL_UINT32(0, profile_cli::callbackBudgetMs(0, 50, 0));
  TEST_ASSERT_EQUAL_UINT32(UINT32_MAX, profile_cli::callbackBudgetMs(UINT32_MAX, UINT32_MAX, UINT32_MAX));
  TEST_ASSERT_EQUAL_UINT32(UINT32_MAX, profile_cli::callbackBudgetMs(1, UINT32_MAX, 1));
  DeviceProfile profile;
  SampleRequest sample;
  // All quantities: conservative 80 ms temperature period plus one clock tick.
  TEST_ASSERT_EQUAL_UINT32(9484, profile_cli::sampleBudgetMs(profile, sample, 50));
  sample.quantityMask = SAMPLE_ACCELERATION;
  // Default 104 Hz rounds up to 10 ms, then adds a quantization tick.
  TEST_ASSERT_EQUAL_UINT32(5004, profile_cli::sampleBudgetMs(profile, sample, 50));
  profile.accelPowerMode = AccelPowerMode::LOW_POWER_NORMAL;
  profile.accelOdr = Odr::HZ_1_6;
  TEST_ASSERT_EQUAL_UINT32(44364, profile_cli::sampleBudgetMs(profile, sample, 50));
  sample.checkDataReady = false;
  TEST_ASSERT_EQUAL_UINT32(1050, profile_cli::sampleBudgetMs(profile, sample, 50));
  sample.allowUnqualifiedFilter = true;
  TEST_ASSERT_EQUAL_UINT32(1050, profile_cli::sampleBudgetMs(profile, sample, 50));
  TEST_ASSERT_EQUAL_UINT32(UINT32_MAX, profile_cli::sampleBudgetMs(profile, sample, UINT32_MAX));
  profile.accelFilter.hpcf = static_cast<AccelHpcf>(255);
  TEST_ASSERT_EQUAL_UINT32(UINT32_MAX, profile_cli::sampleBudgetMs(profile, sample, 50));
}

void test_profile_cli_filter_names_and_parsers_are_atomic() {
  const char* hpcfNames[] = {"50", "100", "9", "400"};
  const char* ftypeNames[] = {"0", "1", "2", "3"};
  for (uint8_t index = 0; index < 4; ++index) {
    AccelHpcf hpcf = AccelHpcf::DIV_50;
    TEST_ASSERT_TRUE(profile_cli::parseAccelHpcf(hpcfNames[index], hpcf));
    TEST_ASSERT_EQUAL_UINT8(index, static_cast<uint8_t>(hpcf));
    TEST_ASSERT_EQUAL_STRING(hpcfNames[index], profile_cli::accelHpcfName(hpcf));
    TEST_ASSERT_FALSE(profile_cli::parseAccelHpcf("4", hpcf));
    TEST_ASSERT_FALSE(profile_cli::parseAccelHpcf(nullptr, hpcf));
    TEST_ASSERT_EQUAL_UINT8(index, static_cast<uint8_t>(hpcf));
    GyroLpf1Bandwidth ftype = GyroLpf1Bandwidth::FTYPE_00;
    TEST_ASSERT_TRUE(profile_cli::parseGyroLpf1Bandwidth(ftypeNames[index], ftype));
    TEST_ASSERT_EQUAL_UINT8(index, static_cast<uint8_t>(ftype));
    TEST_ASSERT_EQUAL_STRING(ftypeNames[index], profile_cli::gyroLpf1BandwidthName(ftype));
    TEST_ASSERT_FALSE(profile_cli::parseGyroLpf1Bandwidth("4", ftype));
    TEST_ASSERT_FALSE(profile_cli::parseGyroLpf1Bandwidth(nullptr, ftype));
    TEST_ASSERT_EQUAL_UINT8(index, static_cast<uint8_t>(ftype));
  }
  for (uint8_t index = 0; index < 2; ++index) {
    AccelCompositeInput input = AccelCompositeInput::LOW_LATENCY;
    const char* inputName = index == 0 ? "latency" : "noise";
    TEST_ASSERT_TRUE(profile_cli::parseAccelCompositeInput(inputName, input));
    TEST_ASSERT_EQUAL_UINT8(index, static_cast<uint8_t>(input));
    TEST_ASSERT_EQUAL_STRING(inputName, profile_cli::accelCompositeInputName(input));
    TEST_ASSERT_FALSE(profile_cli::parseAccelCompositeInput("bad", input));
    TEST_ASSERT_FALSE(profile_cli::parseAccelCompositeInput(nullptr, input));
    TEST_ASSERT_EQUAL_UINT8(index, static_cast<uint8_t>(input));
    AccelAnalogBandwidth analog = AccelAnalogBandwidth::AUTOMATIC;
    const char* analogName = index == 0 ? "auto" : "400";
    TEST_ASSERT_TRUE(profile_cli::parseAccelAnalogBandwidth(analogName, analog));
    TEST_ASSERT_EQUAL_UINT8(index, static_cast<uint8_t>(analog));
    TEST_ASSERT_EQUAL_STRING(analogName, profile_cli::accelAnalogBandwidthName(analog));
    TEST_ASSERT_FALSE(profile_cli::parseAccelAnalogBandwidth("bad", analog));
    TEST_ASSERT_FALSE(profile_cli::parseAccelAnalogBandwidth(nullptr, analog));
    TEST_ASSERT_EQUAL_UINT8(index, static_cast<uint8_t>(analog));
  }
  TEST_ASSERT_EQUAL_STRING("2", profile_cli::accelLpf1BandwidthName(AccelLpf1Bandwidth::ODR_DIV_2));
  TEST_ASSERT_EQUAL_STRING("4", profile_cli::accelLpf1BandwidthName(AccelLpf1Bandwidth::ODR_DIV_4));
  TEST_ASSERT_EQUAL_STRING("invalid", profile_cli::accelHpcfName(static_cast<AccelHpcf>(9)));
  TEST_ASSERT_EQUAL_STRING("invalid", profile_cli::accelLpf1BandwidthName(static_cast<AccelLpf1Bandwidth>(9)));
  TEST_ASSERT_EQUAL_STRING("invalid", profile_cli::accelCompositeInputName(static_cast<AccelCompositeInput>(9)));
  TEST_ASSERT_EQUAL_STRING("invalid", profile_cli::accelAnalogBandwidthName(static_cast<AccelAnalogBandwidth>(9)));
  TEST_ASSERT_EQUAL_STRING("invalid", profile_cli::gyroLpf1BandwidthName(static_cast<GyroLpf1Bandwidth>(9)));
}

void test_profile_cli_filter_equality_covers_new_fields() {
  DeviceProfile baseline;
  DeviceProfile value = baseline;
  value.accelFilter.hpcf = AccelHpcf::DIV_100; assertDifferent(baseline, value);
  value = baseline; value.accelFilter.lpf1Bandwidth = AccelLpf1Bandwidth::ODR_DIV_4; assertDifferent(baseline, value);
  value = baseline; value.accelFilter.compositeInput = AccelCompositeInput::LOW_NOISE; assertDifferent(baseline, value);
  value = baseline; value.accelFilter.analogBandwidth = AccelAnalogBandwidth::HZ_400; assertDifferent(baseline, value);
  value = baseline; value.accelFilter.referenceEnabled = true; assertDifferent(baseline, value);
  value = baseline; value.gyroFilter.lpf1Bandwidth = GyroLpf1Bandwidth::FTYPE_10; assertDifferent(baseline, value);
}

void test_profile_cli_filter_edits_cover_every_path_and_reject_atomically() {
  LSM6DS3TRTest::FakeBus bus;
  LSM6DS3TR::LSM6DS3TR driver;
  TEST_ASSERT_TRUE(driver.bind(LSM6DS3TRTest::makeDriverConfig(bus)).ok());
  const char* paths[][2] = {{"lpf1", "2"}, {"lpf1", "4"}, {"lpf2", "50"},
      {"lpf2", "100"}, {"lpf2", "9"}, {"lpf2", "400"}, {"slope", "4"},
      {"highpass", "100"}, {"highpass", "9"}, {"highpass", "400"}, {"reference", "100"}};
  DeviceProfile profile;
  for (const auto& path : paths) {
    TEST_ASSERT_TRUE(profile_cli::setField(profile, "xl_filter", path, 2).ok());
    assertValid(profile);
    TEST_ASSERT_EQUAL_STRING(path[0], profile_cli::accelOutputName(profile.accelFilter));
  }
  const DeviceProfile before = profile;
  const char* invalidPaths[][2] = {{"lpf1", "50"}, {"lpf2", "4"}, {"slope", "50"},
      {"highpass", "50"}, {"reference", "400"}, {"bogus", "2"}, {"lpf1", "bad"}};
  for (const auto& path : invalidPaths)
    assertAtomicError(profile, "xl_filter", path, 2, Err::INVALID_PARAM);
  const char* values[] = {"lpf2", "100", "extra"};
  for (size_t count : {0U, 1U, 3U})
    assertAtomicError(profile, "xl_filter", values, count, Err::INVALID_PARAM);
  TEST_ASSERT_TRUE(profile_cli::equal(before, profile));
  const char* lowpass[] = {"lpf2", "100"};
  TEST_ASSERT_TRUE(profile_cli::setField(profile, "xl_filter", lowpass, 2).ok());
  TEST_ASSERT_TRUE(setOne(profile, "xl_input", "noise").ok());
  TEST_ASSERT_TRUE(setOne(profile, "xl_input", "latency").ok());
  for (const char* divisor : {"50", "100", "9", "400"})
    TEST_ASSERT_TRUE(setOne(profile, "xl_hpcf", divisor).ok());
  TEST_ASSERT_TRUE(setOne(profile, "xl_odr", "1660").ok());
  TEST_ASSERT_TRUE(setOne(profile, "xl_analog", "400").ok());
  TEST_ASSERT_TRUE(setOne(profile, "xl_analog", "auto").ok());
  TEST_ASSERT_TRUE(setOne(profile, "g_lpf1", "on").ok());
  for (const char* code : {"0", "1", "2", "3"})
    TEST_ASSERT_TRUE(setOne(profile, "g_ftype", code).ok());
  TEST_ASSERT_TRUE(setOne(profile, "g_lpf1", "off").ok());
  assertEnumEqual(GyroLpf1Bandwidth::FTYPE_00, profile.gyroFilter.lpf1Bandwidth);
  TEST_ASSERT_TRUE(setOne(profile, "g_hpf", "on").ok());
  for (const char* cutoff : {"0.016", "0.065", "0.260", "1.040"})
    TEST_ASSERT_TRUE(setOne(profile, "g_hpf_mode", cutoff).ok());
  TEST_ASSERT_TRUE(setOne(profile, "g_hpf", "off").ok());
  assertEnumEqual(GyroHpfMode::HZ_0_016, profile.gyroFilter.highPassMode);
  for (const char* field : {"xl_hpcf", "xl_input", "xl_analog", "g_ftype"}) {
    const char* bad[] = {"bad"};
    assertAtomicError(profile, field, bad, 1, Err::INVALID_PARAM);
    assertAtomicError(profile, field, values, 0, Err::INVALID_PARAM);
    assertAtomicError(profile, field, values, 2, Err::INVALID_PARAM);
  }
  const char* orientation[] = {"6d", "70", "int1"};
  TEST_ASSERT_TRUE(profile_cli::setField(profile, "orientation", orientation, 3).ok());
  TEST_ASSERT_TRUE(setOne(profile, "xl_6d_lpf", "on").ok());
  const char* ref[] = {"reference", "100"};
  const DeviceProfile oriented = profile;
  TEST_ASSERT_FALSE(profile_cli::setField(profile, "xl_filter", ref, 2).ok());
  TEST_ASSERT_TRUE(profile_cli::equal(oriented, profile));
  TEST_ASSERT_EQUAL_UINT32(0, bus.transferCalls);
}

void test_profile_cli_filter_dependencies_reject_without_changing_draft() {
  DeviceProfile profile;
  const char* on[] = {"on"};
  const char* ftype[] = {"2"};
  const char* hpfMode[] = {"0.065"};
  const char* noise[] = {"noise"};
  const char* analog[] = {"400"};
  assertAtomicError(profile, "xl_6d_lpf", on, 1, Err::INVALID_CONFIG);
  assertAtomicError(profile, "g_ftype", ftype, 1, Err::INVALID_CONFIG);
  assertAtomicError(profile, "g_hpf_mode", hpfMode, 1, Err::INVALID_CONFIG);
  assertAtomicError(profile, "xl_input", noise, 1, Err::INVALID_CONFIG);
  assertAtomicError(profile, "xl_analog", analog, 1, Err::INVALID_CONFIG);
  TEST_ASSERT_TRUE(setOne(profile, "xl_lpf2", "on").ok());
  assertAtomicError(profile, "xl_slope_hp", on, 1, Err::INVALID_CONFIG);
  TEST_ASSERT_TRUE(setOne(profile, "g_power", "lp").ok());
  assertAtomicError(profile, "g_hpf", on, 1, Err::UNSUPPORTED_PROFILE);
  profile = {};
  TEST_ASSERT_TRUE(setOne(profile, "g_sleep", "on").ok());
  assertAtomicError(profile, "g_hpf", on, 1, Err::UNSUPPORTED_PROFILE);
  profile = {};
  const char* fifo[] = {"continuous", "104", "1", "1", "24"};
  TEST_ASSERT_TRUE(profile_cli::setField(profile, "fifo", fifo, 5).ok());
  assertAtomicError(profile, "g_hpf", on, 1, Err::UNSUPPORTED_PROFILE);
}

void test_profile_cli_stress_effects_match_driver_results() {
  LSM6DS3TRTest::FakeBus bus;
  LSM6DS3TR::LSM6DS3TR driver;
  TEST_ASSERT_TRUE(driver.bind(LSM6DS3TRTest::makeDriverConfig(bus)).ok());
  const auto timing = [&bus]() { return OperationTiming{bus.nowMs, bus.nowMs + 5000U}; };
  OperationToken token;
  TEST_ASSERT_TRUE(driver.startConfigure({}, timing(), token).inProgress());
  TEST_ASSERT_TRUE(finishOperation(driver, bus, token).status.ok());

  for (JobKind job : {JobKind::PROBE, JobKind::RECONCILE}) {
    const Status start = job == JobKind::PROBE ? driver.startProbe(timing(), token)
                                               : driver.startReconcile(timing(), token);
    TEST_ASSERT_TRUE(start.inProgress());
    OperationResult result = finishOperation(driver, bus, token);
    TEST_ASSERT_TRUE(result.status.ok());
    TEST_ASSERT_TRUE(profile_cli::sessionEffectsMatch(result));
    result.hardwareStateMayHaveChanged = true;
    TEST_ASSERT_FALSE(profile_cli::sessionEffectsMatch(result));
  }
  for (bool ready : {true, false}) {
    TEST_ASSERT_TRUE(driver.startSample({SAMPLE_ALL, ready}, timing(), token).inProgress());
    OperationResult result = finishOperation(driver, bus, token);
    TEST_ASSERT_TRUE(result.status.ok());
    TEST_ASSERT_TRUE(profile_cli::sessionEffectsMatch(result));
    result.hardwareStateMayHaveChanged = false;
    TEST_ASSERT_FALSE(profile_cli::sessionEffectsMatch(result));
    result.hardwareStateMayHaveChanged = true;
    result.events.acknowledgedMask = 0;
    TEST_ASSERT_FALSE(profile_cli::sessionEffectsMatch(result));
    result.events.acknowledgedMask = EVENT_DATA_READY;
    result.events.mayHaveAcknowledgedMask |= EVENT_ORIENTATION;
    TEST_ASSERT_FALSE(profile_cli::sessionEffectsMatch(result));
  }
}

void test_profile_cli_unqualified_sample_requires_explicit_mode() {
  const char* quantities[] = {"all", "accel", "gyro", "temp"};
  const uint8_t masks[] = {SAMPLE_ALL, SAMPLE_ACCELERATION, SAMPLE_ANGULAR_RATE, SAMPLE_TEMPERATURE};
  for (uint8_t index = 0; index < 4; ++index) {
    SampleRequest request{};
    TEST_ASSERT_TRUE(profile_cli::sampleRequest(quantities[index], "unqualified", request));
    TEST_ASSERT_EQUAL_UINT8(masks[index], request.quantityMask);
    TEST_ASSERT_FALSE(request.checkDataReady);
    TEST_ASSERT_TRUE(request.allowUnqualifiedFilter);
    TEST_ASSERT_EQUAL_STRING("unqualified", profile_cli::sampleModeName(request));
    TEST_ASSERT_FALSE(profile_cli::sampleRequest("unknown", "ready", request));
    TEST_ASSERT_FALSE(profile_cli::sampleRequest(quantities[index], "unknown", request));
    TEST_ASSERT_FALSE(profile_cli::sampleRequest(nullptr, "ready", request));
    TEST_ASSERT_FALSE(profile_cli::sampleRequest(quantities[index], nullptr, request));
    TEST_ASSERT_EQUAL_UINT8(masks[index], request.quantityMask);
    TEST_ASSERT_TRUE(request.allowUnqualifiedFilter);
    TEST_ASSERT_TRUE(profile_cli::sampleRequest(quantities[index], "ready", request));
    TEST_ASSERT_TRUE(request.checkDataReady);
    TEST_ASSERT_FALSE(request.allowUnqualifiedFilter);
    TEST_ASSERT_EQUAL_STRING("ready", profile_cli::sampleModeName(request));
    TEST_ASSERT_TRUE(profile_cli::sampleRequest(quantities[index], "direct", request));
    TEST_ASSERT_FALSE(request.checkDataReady);
    TEST_ASSERT_FALSE(request.allowUnqualifiedFilter);
    TEST_ASSERT_EQUAL_STRING("direct", profile_cli::sampleModeName(request));
  }
}

void test_profile_cli_narrow_filter_deadlines_cover_low_odr_and_reference_discard() {
  const char* paths[][2] = {{"lpf2", "400"}, {"highpass", "400"}, {"reference", "100"}};
  for (const auto& path : paths) {
    LSM6DS3TRTest::FakeBus bus;
    LSM6DS3TR::LSM6DS3TR driver;
    TEST_ASSERT_TRUE(driver.bind(LSM6DS3TRTest::makeDriverConfig(bus)).ok());
    DeviceProfile profile;
    profile.accelPowerMode = AccelPowerMode::LOW_POWER_NORMAL;
    profile.accelOdr = Odr::HZ_1_6;
    profile.gyroOdr = Odr::POWER_DOWN;
    TEST_ASSERT_TRUE(profile_cli::setField(profile, "xl_filter", path, 2).ok());
    OperationToken token{};
    const uint32_t budget = profile_cli::settleBudgetMs(profile, 5000);
    TEST_ASSERT_GREATER_THAN_UINT32(5000, budget);
    TEST_ASSERT_TRUE(driver.startConfigure(profile, {bus.nowMs, bus.nowMs + budget}, token).inProgress());
    TEST_ASSERT_TRUE(finishOperation(driver, bus, token).status.ok());
    DeviceProfile verified;
    TEST_ASSERT_TRUE(driver.getVerifiedProfile(verified, bus.nowMs).ok());
    TEST_ASSERT_TRUE(profile_cli::equal(profile, verified));
  }
}

}  // namespace

void runProfileCliTests() {
  RUN_TEST(test_profile_cli_callback_and_sample_budgets_bound_and_saturate);
  RUN_TEST(test_profile_cli_filter_names_and_parsers_are_atomic);
  RUN_TEST(test_profile_cli_filter_equality_covers_new_fields);
  RUN_TEST(test_profile_cli_filter_edits_cover_every_path_and_reject_atomically);
  RUN_TEST(test_profile_cli_filter_dependencies_reject_without_changing_draft);
  RUN_TEST(test_profile_cli_stress_effects_match_driver_results);
  RUN_TEST(test_profile_cli_unqualified_sample_requires_explicit_mode);
  RUN_TEST(test_profile_cli_narrow_filter_deadlines_cover_low_odr_and_reference_discard);
  RUN_TEST(test_profile_cli_interrupt_enum_parsers_are_total_and_atomic);
  RUN_TEST(test_profile_cli_interrupt_equality_covers_all_owned_fields);
  RUN_TEST(test_profile_cli_interrupt_routes_and_orientation_are_atomic_and_bus_silent);
  RUN_TEST(test_profile_cli_interrupt_invalid_edits_preserve_the_draft);
  RUN_TEST(test_profile_cli_event_selection_uses_only_configured_engines);
  RUN_TEST(test_profile_cli_fourth_dataset_parsers_preserve_invalid_output);
  RUN_TEST(test_profile_cli_fourth_dataset_edits_are_atomic_and_bus_silent);
  RUN_TEST(test_profile_cli_fourth_dataset_rejects_bad_arity_and_tokens);
  RUN_TEST(test_profile_cli_fifo_profile_is_atomic_and_complete);
  RUN_TEST(test_profile_cli_names_cover_every_enum_value);
  RUN_TEST(test_profile_cli_equal_compares_every_profile_field);
  RUN_TEST(test_profile_cli_bool_and_signed_parsers_are_total_and_atomic);
  RUN_TEST(test_profile_cli_odr_parser_covers_all_tokens_and_is_atomic);
  RUN_TEST(test_profile_cli_range_power_and_hpf_parsers_cover_all_tokens);
  RUN_TEST(test_profile_cli_set_field_accepts_every_odr_range_and_power_value);
  RUN_TEST(test_profile_cli_set_field_accepts_every_filter_offset_and_policy_value);
  RUN_TEST(test_profile_cli_set_field_rejects_every_bad_arity_atomically);
  RUN_TEST(test_profile_cli_set_field_rejects_every_bad_token_atomically);
  RUN_TEST(test_profile_cli_set_field_rejects_all_production_invariants_atomically);
  RUN_TEST(test_profile_cli_set_field_enforces_all_cross_field_rules_atomically);
  RUN_TEST(test_profile_cli_settle_budget_rounds_adds_and_saturates);
  RUN_TEST(test_profile_cli_derived_deadline_configures_slow_profiles);
  RUN_TEST(test_profile_cli_selftest_deadline_covers_verified_profile_restoration);
}
