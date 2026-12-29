#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <limits>
#include <unistd.h>

#include "driver/i2c_master.h"
#include "esp_attr.h"
#include "esp_err.h"
#include "esp_flash.h"
#include "esp_heap_caps.h"
#include "esp_idf_version.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "LSM6DS3TR/LSM6DS3TR.h"
#include "ProfileCli.h"

namespace {

using namespace LSM6DS3TR;

static constexpr gpio_num_t I2C_SDA = GPIO_NUM_8;
static constexpr gpio_num_t I2C_SCL = GPIO_NUM_9;
static constexpr uint32_t DEFAULT_I2C_FREQUENCY_HZ = 400000;
static constexpr uint32_t I2C_TIMEOUT_MS = 20;
static constexpr size_t INPUT_CAPACITY = 128;
static constexpr uint8_t POLL_TRANSACTION_BUDGET = 1;
static constexpr uint8_t INPUT_CHARS_PER_LOOP = 16;
static constexpr size_t MAX_COMMAND_TOKENS = 8;
static constexpr uint32_t MAX_STRESS_COUNT = 10000;
static constexpr uint8_t SCAN_FIRST_ADDRESS = 0x6A;
static constexpr uint8_t SCAN_LAST_ADDRESS = 0x6B;

struct I2cContext {
  i2c_master_bus_handle_t bus = nullptr;
  i2c_master_dev_handle_t device = nullptr;
  i2c_master_dev_handle_t orphanDevice = nullptr;
  uint8_t address = SCAN_FIRST_ADDRESS;
  uint32_t frequencyHz = DEFAULT_I2C_FREQUENCY_HZ;
};

struct HandleReplacement {
  esp_err_t status = ESP_OK;
  esp_err_t cleanupStatus = ESP_OK;
  bool originalPreserved = false;
};

I2cContext i2c{};
Status busInitializationStatus =
    Status::Error(Err::INVALID_CONFIG, "I2C initialization not attempted");
LSM6DS3TR::LSM6DS3TR device;
DeviceProfile stagedProfile{};
static constexpr uint16_t FIFO_RECORD_CAPACITY = 32;
FifoMotionRecord fifoRecords[FIFO_RECORD_CAPACITY]{};
OperationToken fifoBufferToken{};
SensorAddress selectedAddress = SensorAddress::SA0_GND;
uint32_t selectedFrequencyHz = DEFAULT_I2C_FREQUENCY_HZ;
OperationToken pendingToken{};
bool configureAfterProbe = false;
PollResult lastPoll{};
OperationResult lastResult{};
bool lastResultAvailable = false;
// Application-owned notification only: no GPIO is attached by this diagnostic
// example. After choosing and configuring a fixture pin, register this ISR hook
// with that framework's GPIO API. This example reserves bit 0 of notification
// index 0 on its existing owner task; do not share that slot with another user.
// Multiple edges intentionally coalesce; no task, queue or driver ISR is added.
TaskHandle_t interruptOwnerTask = nullptr;
bool interruptNotificationPending = false;  // Accessed only by the owner task.
[[maybe_unused]] void IRAM_ATTR onImuInterrupt(void*) {
  if (interruptOwnerTask == nullptr) return;
  BaseType_t higherPriorityTaskWoken = pdFALSE;
  (void)xTaskNotifyFromISR(interruptOwnerTask, 1U, eSetBits, &higherPriorityTaskWoken);
  if (higherPriorityTaskWoken == pdTRUE) portYIELD_FROM_ISR();
}
char input[INPUT_CAPACITY]{};
size_t inputLength = 0;
bool inputOverflow = false;

enum class SessionKind : uint8_t {
  NONE,
  SCAN,
  STRESS,
  STRESS_MIX,
};

struct SessionState {
  SessionKind kind = SessionKind::NONE;
  uint32_t requested = 0;
  uint32_t completed = 0;
  uint32_t successes = 0;
  uint32_t failures = 0;
  uint32_t probeCount = 0;
  uint32_t reconcileCount = 0;
  uint32_t sampleCount = 0;
  uint32_t transportSuccessesBefore = 0;
  uint32_t transportFailuresBefore = 0;
  uint64_t startedMs = 0;
  uint64_t lastSequence = 0;
  uint32_t configGeneration = 0;
  uint8_t nextScanAddress = SCAN_FIRST_ADDRESS;
  uint8_t found = 0;
  uint8_t availableMask = 0;
  SampleRequest sampleRequest{};
  SampleRequest pendingSampleRequest{};
  JobKind pendingJob = JobKind::NONE;
  bool cancelRequested = false;
  Status firstFailure = Status::Ok();
  Status lastFailure = Status::Ok();
};

SessionState session{};

uint64_t nowMs() {
  return static_cast<uint64_t>(esp_timer_get_time()) / 1000ULL;
}

OperationTiming timing(uint64_t now, uint32_t durationMs) {
  const uint64_t duration = durationMs;
  const uint64_t deadline =
      now > std::numeric_limits<uint64_t>::max() - duration
          ? std::numeric_limits<uint64_t>::max()
          : now + duration;
  return OperationTiming{now, deadline};
}

Status mapEspError(esp_err_t error, const char* message) {
  if (error == ESP_OK) return Status::Ok();
  if (error == ESP_ERR_TIMEOUT) {
    return Status::Error(Err::I2C_TIMEOUT, message,
                         static_cast<int32_t>(error));
  }
  if (error == ESP_ERR_INVALID_ARG) {
    return Status::Error(Err::INVALID_PARAM, message,
                         static_cast<int32_t>(error));
  }
  // Other values are context-dependent resource, state, or transfer errors.
  // Retain the native detail without inventing a NACK or busy classification.
  return Status::Error(Err::I2C_ERROR, message,
                       static_cast<int32_t>(error));
}

Status mapEspProbeError(esp_err_t error, const char* message) {
  if (error == ESP_ERR_NOT_FOUND) {
    return Status::Error(Err::I2C_NACK_ADDR, message,
                         static_cast<int32_t>(error));
  }
  return mapEspError(error, message);
}

Status i2cWrite(uint8_t address, const uint8_t* data, size_t length,
                uint32_t timeoutMs, void* user) {
  I2cContext* context = static_cast<I2cContext*>(user);
  if (context == nullptr || context->device == nullptr ||
      address != context->address) {
    return Status::Error(Err::INVALID_CONFIG, "I2C context/address invalid");
  }
  if (data == nullptr || length == 0U) {
    return Status::Error(Err::INVALID_PARAM, "I2C write buffer invalid");
  }
  return mapEspError(
      i2c_master_transmit(context->device, data, length,
                          static_cast<int>(timeoutMs)),
      "I2C write failed");
}

Status i2cWriteRead(uint8_t address, const uint8_t* txData, size_t txLength,
                    uint8_t* rxData, size_t rxLength, uint32_t timeoutMs,
                    void* user) {
  I2cContext* context = static_cast<I2cContext*>(user);
  if (context == nullptr || context->device == nullptr ||
      address != context->address) {
    return Status::Error(Err::INVALID_CONFIG, "I2C context/address invalid");
  }
  if (txData == nullptr || txLength == 0U || rxData == nullptr ||
      rxLength == 0U) {
    return Status::Error(Err::INVALID_PARAM, "I2C read buffers invalid");
  }
  return mapEspError(
      i2c_master_transmit_receive(context->device, txData, txLength, rxData,
                                  rxLength, static_cast<int>(timeoutMs)),
      "I2C write-read failed");
}

esp_err_t addDevice(uint8_t address, uint32_t frequencyHz,
                    i2c_master_dev_handle_t* output) {
  if (i2c.bus == nullptr || output == nullptr) return ESP_ERR_INVALID_STATE;
  i2c_device_config_t config{};
  config.dev_addr_length = I2C_ADDR_BIT_LEN_7;
  config.device_address = address;
  config.scl_speed_hz = frequencyHz;
  return i2c_master_bus_add_device(i2c.bus, &config, output);
}

HandleReplacement replaceDeviceHandle(uint8_t address, uint32_t frequencyHz) {
  HandleReplacement replacement{};
  if (i2c.bus == nullptr) {
    replacement.status = ESP_ERR_INVALID_STATE;
    return replacement;
  }

  if (i2c.orphanDevice != nullptr) {
    replacement.cleanupStatus =
        i2c_master_bus_rm_device(i2c.orphanDevice);
    if (replacement.cleanupStatus != ESP_OK) {
      replacement.status = replacement.cleanupStatus;
      replacement.originalPreserved = i2c.device != nullptr;
      return replacement;
    }
    i2c.orphanDevice = nullptr;
  }

  if (i2c.device == nullptr) {
    i2c_master_dev_handle_t candidate = nullptr;
    replacement.status = addDevice(address, frequencyHz, &candidate);
    if (replacement.status == ESP_OK) {
      i2c.device = candidate;
      i2c.address = address;
      i2c.frequencyHz = frequencyHz;
    }
    return replacement;
  }

  i2c_master_dev_handle_t previousDevice = i2c.device;
  i2c_master_dev_handle_t candidate = nullptr;
  replacement.status = addDevice(address, frequencyHz, &candidate);
  if (replacement.status != ESP_OK) {
    replacement.originalPreserved = true;
    return replacement;
  }

  replacement.status = i2c_master_bus_rm_device(previousDevice);
  if (replacement.status != ESP_OK) {
    replacement.originalPreserved = true;
    replacement.cleanupStatus = i2c_master_bus_rm_device(candidate);
    if (replacement.cleanupStatus != ESP_OK) {
      i2c.orphanDevice = candidate;
    }
    return replacement;
  }

  i2c.device = candidate;
  i2c.address = address;
  i2c.frequencyHz = frequencyHz;
  return replacement;
}

Status probeAddress(uint8_t address) {
  if (i2c.bus == nullptr) {
    return Status::Error(Err::INVALID_CONFIG, "I2C bus is not initialized");
  }
  return mapEspProbeError(
      i2c_master_probe(i2c.bus, address, static_cast<int>(I2C_TIMEOUT_MS)),
      "I2C address probe failed");
}

Status bindDriver() {
  if (i2c.bus == nullptr || i2c.device == nullptr) {
    return Status::Error(Err::INVALID_CONFIG,
                         "I2C bus/device handle is not initialized");
  }
  DriverConfig config{};
  config.i2cWrite = i2cWrite;
  config.i2cWriteRead = i2cWriteRead;
  config.i2cUser = &i2c;
  config.address = selectedAddress;
  config.i2cTimeoutMs = I2C_TIMEOUT_MS;
  return device.bind(config);
}

const char* jobName(JobKind kind) {
  switch (kind) {
    case JobKind::PROBE: return "probe";
    case JobKind::CONFIGURE: return "configure";
    case JobKind::SAMPLE: return "sample";
    case JobKind::RESET: return "reset";
    case JobKind::BOOT: return "boot";
    case JobKind::RECOVER: return "recover";
    case JobKind::RECONCILE: return "reconcile";
    case JobKind::POWER_DOWN: return "powerdown";
    case JobKind::SELF_TEST: return "selftest";
    case JobKind::CALIBRATION: return "calibration";
    case JobKind::FIFO_PURGE: return "purge";
    case JobKind::FIFO_READ: return "fifo";
    case JobKind::COUNTER_RESET: return "counterreset";
    case JobKind::EVENT_READ: return "events";
    default: return "none";
  }
}

const char* sessionName(SessionKind kind) {
  switch (kind) {
    case SessionKind::SCAN: return "scan";
    case SessionKind::STRESS: return "stress";
    case SessionKind::STRESS_MIX: return "stress_mix";
    default: return "none";
  }
}

const char* operationStateName(OperationState state) {
  switch (state) {
    case OperationState::IDLE: return "idle";
    case OperationState::ACTIVE: return "active";
    case OperationState::SUCCEEDED: return "succeeded";
    case OperationState::FAILED: return "failed";
    case OperationState::CANCELLED: return "cancelled";
    case OperationState::TIMED_OUT: return "timed_out";
    case OperationState::INDETERMINATE: return "indeterminate";
    default: return "unknown";
  }
}

const char* configurationStateName(ConfigurationState state) {
  switch (state) {
    case ConfigurationState::UNCONFIGURED: return "unconfigured";
    case ConfigurationState::APPLYING: return "applying";
    case ConfigurationState::KNOWN: return "known";
    case ConfigurationState::UNKNOWN: return "unknown";
    case ConfigurationState::SETTLING: return "settling";
    case ConfigurationState::FILTER_UNQUALIFIED: return "filter_unqualified";
    default: return "invalid";
  }
}

const char* sampleQualityName(SampleQuality quality) {
  switch (quality) {
    case SampleQuality::READY_CHECKED: return "ready_checked";
    case SampleQuality::DIRECT_UNVERIFIED: return "direct_unverified";
    case SampleQuality::CONFIG_UNKNOWN: return "config_unknown";
    case SampleQuality::SETTLING: return "settling";
    case SampleQuality::FILTER_UNVERIFIED: return "filter_unverified";
    default: return "invalid";
  }
}

void printStatus(const Status& status) {
  printf("status=%u detail=%" PRId32 " message=%s\n",
         static_cast<unsigned>(status.code), status.detail, status.msg);
}

void printInterruptRoutes(const char* label, const char* pin,
                           const InterruptRoutes& routes) {
  printf("profile %s %s accel=%s gyro=%s temp=%s watermark=%s full=%s overrun=%s step=%s step_overflow=%s timestamp=%s orientation=%s\n",
      label, pin, profile_cli::boolName(routes.accelReady),
      profile_cli::boolName(routes.gyroReady), profile_cli::boolName(routes.temperatureReady),
      profile_cli::boolName(routes.fifoWatermark), profile_cli::boolName(routes.fifoFull),
      profile_cli::boolName(routes.fifoOverrun), profile_cli::boolName(routes.stepDetected),
      profile_cli::boolName(routes.stepOverflow), profile_cli::boolName(routes.timestampEndCounter),
      profile_cli::boolName(routes.orientation));
}

void printFilters(const char* label, const FilterProvenance& filters) {
  const AccelFilterConfig& accel = filters.accel;
  const GyroFilterConfig& gyro = filters.gyro;
  printf("filter_context %s xl_odr=%s xl_power=%s g_odr=%s g_power=%s\n",
      label, profile_cli::odrName(filters.accelOdr),
      profile_cli::accelPowerName(filters.accelPowerMode),
      profile_cli::odrName(filters.gyroOdr), profile_cli::gyroPowerName(filters.gyroPowerMode));
  printf("filters %s xl_filter=%s xl_lpf1_div=%s xl_hpcf=%s xl_input=%s xl_analog=%s xl_reference=%s xl_6d_lpf=%s g_lpf1=%s g_ftype=%s g_hpf=%s g_hpf_mode=%s gyro_qualification=%s\n",
      label, profile_cli::accelOutputName(accel),
      profile_cli::accelLpf1BandwidthName(accel.lpf1Bandwidth),
      profile_cli::accelHpcfName(accel.hpcf),
      profile_cli::accelCompositeInputName(accel.compositeInput),
      profile_cli::accelAnalogBandwidthName(accel.analogBandwidth),
      profile_cli::boolName(accel.referenceEnabled), profile_cli::boolName(accel.lowPassOn6d),
      profile_cli::boolName(gyro.lpf1Enabled),
      profile_cli::gyroLpf1BandwidthName(gyro.lpf1Bandwidth),
      profile_cli::boolName(gyro.highPassEnabled), profile_cli::gyroHpfModeName(gyro.highPassMode),
      gyro.highPassEnabled ? "unverified_filter" : "documented_gate");
}

void printProfileRecord(const char* label, const DeviceProfile& value) {
  printFilters(label, filterProvenance(value));
  printf("profile %s settle_us=%" PRIu64 " configure_budget_ms=%lu\n", label,
      requiredSettleUs(value), static_cast<unsigned long>(profile_cli::settleBudgetMs(value,
          profile_cli::callbackBudgetMs(MAX_CONFIGURE_TRANSACTIONS, I2C_TIMEOUT_MS, 5000))));
  printf(
      "profile %s xl_odr=%s xl_fs_g=%s xl_power=%s xl_lpf2=%s "
      "xl_slope_hp=%s xl_6d_lpf=%s\n",
      label, profile_cli::odrName(value.accelOdr),
      profile_cli::accelFsName(value.accelFullScale),
      profile_cli::accelPowerName(value.accelPowerMode),
      profile_cli::boolName(value.accelFilter.lpf2Enabled),
      profile_cli::boolName(value.accelFilter.highPassSlopeEnabled),
      profile_cli::boolName(value.accelFilter.lowPassOn6d));
  printf(
      "profile %s g_odr=%s g_fs_dps=%s g_power=%s g_lpf1=%s g_hpf=%s "
      "g_hpf_mode=%s g_sleep=%s\n",
      label, profile_cli::odrName(value.gyroOdr),
      profile_cli::gyroFsName(value.gyroFullScale),
      profile_cli::gyroPowerName(value.gyroPowerMode),
      profile_cli::boolName(value.gyroFilter.lpf1Enabled),
      profile_cli::boolName(value.gyroFilter.highPassEnabled),
      profile_cli::gyroHpfModeName(value.gyroFilter.highPassMode),
      profile_cli::boolName(value.gyroSleepEnabled));
  printf(
      "profile %s bdu=%s offset_weight_mg=%s offset_x=%d offset_y=%d "
      "offset_z=%d fifo=%s interrupts=%s\n",
      label, profile_cli::boolName(value.blockDataUpdate),
      profile_cli::offsetWeightName(value.accelOffsetWeight),
      static_cast<int>(value.accelUserOffset.x),
      static_cast<int>(value.accelUserOffset.y),
      static_cast<int>(value.accelUserOffset.z),
      profile_cli::boolName(value.fifo.enabled),
      profile_cli::boolName(value.interrupts.enabled));
  printf("profile %s fifo_mode=%s fifo_odr=%s fifo_g_dec=%s fifo_xl_dec=%s fifo_watermark=%u\n",
      label, profile_cli::fifoModeName(value.fifo.mode),
      profile_cli::odrName(value.fifo.odr),
      profile_cli::fifoDecimationName(value.fifo.gyroDecimation),
      profile_cli::fifoDecimationName(value.fifo.accelDecimation),
      static_cast<unsigned>(value.fifo.watermarkWords));
  printf("profile %s fifo_fourth=%s fifo_fourth_dec=%s fifo_trigger=%s timestamp_resolution=%s\n",
      label, profile_cli::fifoFourthDatasetName(value.fifo.fourthDataset),
      profile_cli::fifoDecimationName(value.fifo.fourthDecimation),
      profile_cli::fifoTriggerName(value.fifo.trigger),
      profile_cli::timestampResolutionName(value.fifo.timestampResolution));
  printf("profile %s irq_polarity=%s irq_drive=%s irq_drdy=%s irq_latch=%s irq_combine=%s orientation=%s orientation_threshold_deg=%s\n",
      label, profile_cli::interruptPolarityName(value.interrupts.polarity),
      profile_cli::interruptDriveName(value.interrupts.drive),
      profile_cli::dataReadyModeName(value.interrupts.dataReadyMode),
      profile_cli::boolName(value.interrupts.latchEvents),
      profile_cli::boolName(value.interrupts.int2OnInt1),
      profile_cli::orientationModeName(value.interrupts.orientation.mode),
      profile_cli::orientationThresholdName(value.interrupts.orientation.threshold));
  printInterruptRoutes(label, "int1", value.interrupts.int1);
  printInterruptRoutes(label, "int2", value.interrupts.int2);
}

void printProfiles(uint64_t now) {
  const Status stagedStatus = validateProfile(stagedProfile);
  printf("profile staged valid=%s code=%u detail=%" PRId32
         " message=%s\n",
         stagedStatus.ok() ? "yes" : "no",
         static_cast<unsigned>(stagedStatus.code), stagedStatus.detail,
         stagedStatus.msg);
  printProfileRecord("staged", stagedProfile);

  DeviceProfile desired{};
  const Status desiredStatus = device.getDesiredProfile(desired);
  printf("profile desired available=%s matches_staged=%s code=%u message=%s\n",
         desiredStatus.ok() ? "yes" : "no",
         desiredStatus.ok() && profile_cli::equal(desired, stagedProfile)
             ? "yes"
             : "no",
         static_cast<unsigned>(desiredStatus.code), desiredStatus.msg);
  if (desiredStatus.ok()) printProfileRecord("desired", desired);

  DeviceProfile verified{};
  const Status verifiedStatus = device.getVerifiedProfile(verified, now);
  printf("profile verified available=%s matches_staged=%s code=%u message=%s\n",
         verifiedStatus.ok() ? "yes" : "no",
         verifiedStatus.ok() && profile_cli::equal(verified, stagedProfile)
             ? "yes"
             : "no",
         static_cast<unsigned>(verifiedStatus.code), verifiedStatus.msg);
  if (verifiedStatus.ok()) printProfileRecord("verified", verified);
  puts("profile locked if_inc=on bdu=on byte_order=little fifo_sources=motion_or_typed_fourth interrupts=typed");
}

bool ownerMutationBlocked() {
  return session.kind != SessionKind::NONE || device.operationActive() ||
         device.resultPending();
}

bool requireOwnerIdle(const char* operation) {
  if (!ownerMutationBlocked()) return true;
  printf("status=%u detail=0 message=%s requires owner idle\n",
         static_cast<unsigned>(Err::BUSY), operation);
  return false;
}

uint8_t availableSampleMask(const DeviceProfile& value) {
  uint8_t mask = 0;
  if (value.accelOdr != Odr::POWER_DOWN) mask |= SAMPLE_ACCELERATION;
  if (value.gyroOdr != Odr::POWER_DOWN && !value.gyroSleepEnabled)
    mask |= SAMPLE_ANGULAR_RATE;
  if (value.accelOdr != Odr::POWER_DOWN ||
      value.gyroOdr != Odr::POWER_DOWN)
    mask |= SAMPLE_TEMPERATURE;
  return mask;
}

bool acceptedStart(const Status& status, OperationToken token) {
  if ((!status.ok() && !status.inProgress()) || !token.valid()) {
    printStatus(status);
    return false;
  }
  pendingToken = token;
  lastPoll = {};
  lastPoll.status = status;
  lastPoll.token = token;
  lastPoll.kind = device.activeJob();
  lastPoll.state = OperationState::ACTIVE;
  printf("accepted token=%" PRIu64 "\n", token.value);
  return true;
}

void printSample(const RawSampleResult& raw) {
  printFilters("sample", raw.filters);
  printf("  qualified_mask=0x%02X qualification_is_not_freshness=yes\n", static_cast<unsigned>(raw.qualifiedMask));
  ConvertedSample converted{};
  const Status convertedStatus = convertSample(raw, converted);
  if (!convertedStatus.ok()) {
    printStatus(convertedStatus);
    return;
  }

  printf("sample sequence=%" PRIu64 " generation=%" PRIu32
         " valid=0x%02X fresh=0x%02X read_ms=%" PRIu64
         " quality=%s xl_fs_g=%s g_fs_dps=%s\n",
         converted.sequence, converted.configGeneration, converted.validMask,
         converted.freshMask, converted.readUptimeMs,
         sampleQualityName(converted.quality),
         profile_cli::accelFsName(raw.accelFullScale),
         profile_cli::gyroFsName(raw.gyroFullScale));
  printf("  raw accel=%d,%d,%d gyro=%d,%d,%d temp=%d\n",
         static_cast<int>(raw.accel.x), static_cast<int>(raw.accel.y),
         static_cast<int>(raw.accel.z), static_cast<int>(raw.gyro.x),
         static_cast<int>(raw.gyro.y), static_cast<int>(raw.gyro.z),
         static_cast<int>(raw.temperatureRaw));
  if ((converted.validMask & SAMPLE_ACCELERATION) != 0U) {
    printf("  accel_ug x=%" PRId64 " y=%" PRId64 " z=%" PRId64 "\n",
           converted.accelMicroG.x, converted.accelMicroG.y,
           converted.accelMicroG.z);
  }
  if ((converted.validMask & SAMPLE_ANGULAR_RATE) != 0U) {
    printf("  gyro_udps x=%" PRId64 " y=%" PRId64 " z=%" PRId64 "\n",
           converted.gyroMicroDps.x, converted.gyroMicroDps.y,
           converted.gyroMicroDps.z);
  }
  if ((converted.validMask & SAMPLE_TEMPERATURE) != 0U) {
    printf("  temperature_mC=%" PRId32 "\n",
           converted.temperatureMilliC);
  }
}

bool startDefaultConfigure(uint64_t now) {
  OperationToken token{};
  return acceptedStart(
      device.startConfigure(
          stagedProfile,
          timing(now, profile_cli::settleBudgetMs(stagedProfile,
          profile_cli::callbackBudgetMs(MAX_CONFIGURE_TRANSACTIONS, I2C_TIMEOUT_MS, 5000))), token),
      token);
}

Status startSampleWithBudget(const SampleRequest& request, uint64_t now,
                             OperationToken& token) {
  token = {};
  DeviceProfile verified{};
  const Status status = device.getVerifiedProfile(verified, now);
  if (!status.ok()) return status;
  return device.startSample(request,
      timing(now, profile_cli::sampleBudgetMs(verified, request, I2C_TIMEOUT_MS)), token);
}

void printAxes(const char* label, const Axes& axes) {
  printf("  %s x=%.6f y=%.6f z=%.6f\n", label, axes.x, axes.y, axes.z);
}

void printEventObservation(const char* name, const EventObservation& observation) {
  printf("  event_source %s valid=%s raw=0x%02X read_ms=%" PRIu64 "\n",
      name, observation.valid ? "yes" : "no", static_cast<unsigned>(observation.raw),
      observation.readUptimeMs);
}

void printTerminalResult(const OperationResult& result) {
  printf("result token=%" PRIu64
         " kind=%s state=%s transactions=%" PRIu32 "/%" PRIu32
         " changed=%s started_ms=%" PRIu64 " completed_ms=%" PRIu64 "\n",
         result.token.value, jobName(result.kind),
         operationStateName(result.state), result.transactions,
         result.transactionLimit,
         result.hardwareStateMayHaveChanged ? "yes" : "no",
         result.startedUptimeMs, result.completedUptimeMs);
  printStatus(result.status);
  printf("  config_qualified_mask=0x%02X reference_discard_possible=%s reference_discard_confirmed=%s\n",
      static_cast<unsigned>(result.configuration.qualifiedMask),
      result.configuration.referenceDiscardMayHaveOccurred ? "yes" : "no",
      result.configuration.referenceDiscardConfirmed ? "yes" : "no");
  printf("  counter_epoch=%" PRIu64 " counter_continuity_lost=%s timestamp_reset_possible=%s timestamp_reset_confirmed=%s step_reset_possible=%s step_reset_confirmed=%s bank_unknown=%s\n",
      result.counters.epoch, result.counters.continuityLost ? "yes" : "no",
      result.counters.timestampResetMayHaveOccurred ? "yes" : "no",
      result.counters.timestampResetConfirmed ? "yes" : "no",
      result.counters.stepResetMayHaveOccurred ? "yes" : "no",
      result.counters.stepResetConfirmed ? "yes" : "no",
      result.registerBankMayBeUnknown ? "yes" : "no");

  printf("  event_effects requested=0x%02X read=0x%02X ack_possible=0x%02X ack_confirmed=0x%02X history_may_be_lost=%s\n",
      static_cast<unsigned>(result.events.requestedMask), static_cast<unsigned>(result.events.readMask),
      static_cast<unsigned>(result.events.mayHaveAcknowledgedMask),
      static_cast<unsigned>(result.events.acknowledgedMask),
      result.events.historyMayBeLost ? "yes" : "no");

  if (result.kind == JobKind::PROBE) {
    printf("  address=0x%02X who_am_i=0x%02X\n", result.probe.address,
           result.probe.whoAmI);
  } else if (result.kind == JobKind::CONFIGURE ||
             result.kind == JobKind::RECONCILE ||
             result.kind == JobKind::RECOVER || result.kind == JobKind::RESET ||
             result.kind == JobKind::BOOT ||
             result.kind == JobKind::POWER_DOWN) {
    printf("  config=%s generation=%" PRIu32 " valid_after_ms=%" PRIu64
           " mismatch_reg=0x%02X expected=0x%02X observed=0x%02X\n",
           configurationStateName(result.configuration.state),
           result.configuration.generation,
           result.configuration.validAfterUptimeMs,
           result.configuration.mismatchRegister,
           result.configuration.expectedValue,
           result.configuration.observedValue);
  } else if (result.kind == JobKind::SAMPLE && result.status.ok()) {
    printSample(result.sample);
  } else if (result.kind == JobKind::SELF_TEST) {
    printAxes("accel_baseline_g", result.selfTest.accelBaselineG);
    printAxes("accel_stimulus_g", result.selfTest.accelStimulusG);
    printAxes("accel_delta_g", result.selfTest.accelDeltaG);
    printAxes("gyro_baseline_dps", result.selfTest.gyroBaselineDps);
    printAxes("gyro_stimulus_dps", result.selfTest.gyroStimulusDps);
    printAxes("gyro_delta_dps", result.selfTest.gyroDeltaDps);
    printf("  accel_pass=%s gyro_pass=%s primary_code=%u primary_detail=%" PRId32
           " primary_message=%s restore_code=%u restore_detail=%" PRId32
           " restore_message=%s\n",
           result.selfTest.accelPass ? "yes" : "no",
           result.selfTest.gyroPass ? "yes" : "no",
           static_cast<unsigned>(result.selfTest.primaryStatus.code),
           result.selfTest.primaryStatus.detail,
           result.selfTest.primaryStatus.msg,
           static_cast<unsigned>(result.selfTest.restorationStatus.code),
           result.selfTest.restorationStatus.detail,
           result.selfTest.restorationStatus.msg);
  } else if (result.kind == JobKind::CALIBRATION) {
    printFilters("calibration", result.calibration.filters);
    printf("  calibration_kind=%s bias x=%.6f y=%.6f z=%.6f "
           "peak_to_peak x=%.6f y=%.6f z=%.6f samples=%u\n",
           result.calibration.kind == CalibrationKind::ACCELEROMETER_BIAS
               ? "accel"
               : "gyro",
           result.calibration.bias.x, result.calibration.bias.y,
           result.calibration.bias.z, result.calibration.peakToPeak.x,
           result.calibration.peakToPeak.y, result.calibration.peakToPeak.z,
           result.calibration.samples);
  } else if (result.kind == JobKind::EVENT_READ) {
    const EventReadResult& events = result.events;
    printFilters("events", events.filters);
    printf("  qualified_mask=0x%02X orientation_path=%s\n", static_cast<unsigned>(events.qualifiedMask),
        events.filters.accel.lowPassOn6d ? "lpf2" : "lpf1_odr_div2");
    printf("  events token=%" PRIu64 " generation=%lu ready_mask=0x%02X fifo_watermark=%s fifo_full=%s fifo_overrun=%s step=%s step_overflow=%s\n",
        events.token.value, static_cast<unsigned long>(events.configGeneration),
        static_cast<unsigned>(events.dataReadyMask), events.fifoWatermark ? "yes" : "no",
        events.fifoFull ? "yes" : "no", events.fifoOverrun ? "yes" : "no",
        events.stepDetected ? "yes" : "no", events.stepOverflow ? "yes" : "no");
    printEventObservation("ready", events.ready);
    printEventObservation("fifo", events.fifo);
    printEventObservation("embedded", events.embedded);
    printEventObservation("orientation", events.orientation);
    printf("  orientation detected=%s xl=%s xh=%s yl=%s yh=%s zl=%s zh=%s timestamp_routed=%s timestamp_end_status=unavailable pad_level=unobserved observations=sequential\n",
        events.orientationDetected ? "yes" : "no", events.xLow ? "yes" : "no",
        events.xHigh ? "yes" : "no", events.yLow ? "yes" : "no", events.yHigh ? "yes" : "no",
        events.zLow ? "yes" : "no", events.zHigh ? "yes" : "no", events.timestampRouted ? "yes" : "no");
  } else if (result.kind == JobKind::FIFO_READ) {
    const FifoReadResult& batch = result.fifoRead;
    printf("  fifo records=%u consumed=%u possible=%u discarded=%u truncated=%s overrun=%s pattern_discontinuity=%s continuity_lost=%s\n",
        batch.records, batch.wordsConsumed, batch.wordsPossiblyConsumed,
        batch.wordsDiscarded, batch.truncated ? "yes" : "no",
        batch.overrunObserved ? "yes" : "no", batch.patternDiscontinuity ? "yes" : "no",
        batch.continuityLost ? "yes" : "no");
    printf("  fifo before_valid=%s before_words=%u before_pattern=%u before_empty=%s before_full=%s before_watermark=%s before_ms=%" PRIu64
        " after_valid=%s after_words=%u after_pattern=%u after_empty=%s after_full=%s after_watermark=%s after_ms=%" PRIu64 "\n",
        batch.before.valid ? "yes" : "no", batch.before.unreadWords, batch.before.pattern,
        batch.before.empty ? "yes" : "no", batch.before.full ? "yes" : "no",
        batch.before.watermark ? "yes" : "no", batch.before.readUptimeMs,
        batch.after.valid ? "yes" : "no", batch.after.unreadWords, batch.after.pattern,
        batch.after.empty ? "yes" : "no", batch.after.full ? "yes" : "no",
        batch.after.watermark ? "yes" : "no", batch.after.readUptimeMs);
    if (result.status.ok() && result.state == OperationState::SUCCEEDED &&
        result.token == fifoBufferToken) {
      for (uint16_t index = 0; index < batch.records && index < FIFO_RECORD_CAPACITY; ++index) {
        const FifoMotionRecord& record = fifoRecords[index];
        if (record.token != result.token) break;
        printFilters("fifo", record.filters);
        printf("  qualified_mask=0x%02X\n", static_cast<unsigned>(record.qualifiedMask));
        if (record.kind == FifoRecordKind::TEMPERATURE) {
          printf("  fifo_record index=%u quantity=temperature raw=%d generation=%lu read_ms=%" PRIu64 " freshness=unverified sample_time=unknown\n",
              index, static_cast<int>(record.temperatureRaw),
              static_cast<unsigned long>(record.configGeneration), record.readUptimeMs);
        } else if (record.kind == FifoRecordKind::TIMESTAMP_STEP) {
          printf("  fifo_record index=%u quantity=timestamp_step ticks=%lu width=24 resolution=%s steps=%u step_width=16 counter_epoch=%" PRIu64 " counter_continuity_lost=%s generation=%lu read_ms=%" PRIu64 " sample_time=unknown wraps=unexpanded\n",
              index, static_cast<unsigned long>(record.timestampTicks),
              profile_cli::timestampResolutionName(record.timestampResolution),
              static_cast<unsigned>(record.stepCount), record.counterEpoch,
              record.counterContinuityLost ? "yes" : "no",
              static_cast<unsigned long>(record.configGeneration), record.readUptimeMs);
        } else {
          printf("  fifo_record index=%u quantity=%s raw=%d,%d,%d generation=%lu xl_fs_g=%s g_fs_dps=%s read_ms=%" PRIu64 " sample_time=unknown\n",
              index, profile_cli::fifoRecordKindName(record.kind),
              static_cast<int>(record.raw.x), static_cast<int>(record.raw.y),
              static_cast<int>(record.raw.z), static_cast<unsigned long>(record.configGeneration),
              profile_cli::accelFsName(record.accelFullScale),
              profile_cli::gyroFsName(record.gyroFullScale), record.readUptimeMs);
        }
      }
    } else if (result.status.ok() && batch.records != 0U) {
      puts("  fifo record storage reused; cached metadata only");
    }
  } else if (result.kind == JobKind::FIFO_PURGE) {
    printf("  discarded=%u initial=%u final=%u overrun=%s truncated=%s\n",
           result.fifoPurge.wordsDiscarded,
           result.fifoPurge.initialUnreadWords,
           result.fifoPurge.finalUnreadWords,
           result.fifoPurge.overrunObserved ? "yes" : "no",
           result.fifoPurge.truncated ? "yes" : "no");
    printf("  possibly_discarded=%u collection_stopped=%s residual_loss_possible=%s\n",
        result.fifoPurge.wordsPossiblyDiscarded,
        result.fifoPurge.collectionStopped ? "yes" : "no",
        result.fifoPurge.residualLossPossible ? "yes" : "no");
  }
  fflush(stdout);
}

void recordSessionFailure(const Status& status) {
  if (session.failures == 0U) session.firstFailure = status;
  session.lastFailure = status;
  session.failures++;
}

void finishSession(uint64_t now, bool cancelled, bool aborted) {
  const SessionState finished = session;
  session = {};
  const DriverDiagnostics diag = device.diagnostics(now);
  const uint32_t okDelta =
      diag.transportSuccesses >= finished.transportSuccessesBefore
          ? diag.transportSuccesses - finished.transportSuccessesBefore
          : 0U;
  const uint32_t failDelta =
      diag.transportFailures >= finished.transportFailuresBefore
          ? diag.transportFailures - finished.transportFailuresBefore
          : 0U;
  if (finished.kind == SessionKind::SCAN) {
    printf("scan summary attempted=%" PRIu32
           " found=%u failures=%" PRIu32
           " cancelled=%s elapsed_ms=%" PRIu64 "\n",
           finished.completed, finished.found, finished.failures,
           cancelled ? "yes" : "no", now - finished.startedMs);
  } else {
    printf("%s summary requested=%" PRIu32 " completed=%" PRIu32
           " ok=%" PRIu32 " fail=%" PRIu32
           " cancelled=%s aborted=%s elapsed_ms=%" PRIu64
           " transport_ok_delta=%" PRIu32
           " transport_fail_delta=%" PRIu32 " probes=%" PRIu32
           " reconciles=%" PRIu32 " samples=%" PRIu32 "\n",
           sessionName(finished.kind), finished.requested, finished.completed,
           finished.successes, finished.failures, cancelled ? "yes" : "no",
           aborted ? "yes" : "no", now - finished.startedMs, okDelta,
           failDelta, finished.probeCount, finished.reconcileCount,
           finished.sampleCount);
  }
  if (finished.failures != 0U) {
    printf("session first_error code=%u detail=%" PRId32 " message=%s\n",
           static_cast<unsigned>(finished.firstFailure.code),
           finished.firstFailure.detail, finished.firstFailure.msg);
    printf("session last_error code=%u detail=%" PRId32 " message=%s\n",
           static_cast<unsigned>(finished.lastFailure.code),
           finished.lastFailure.detail, finished.lastFailure.msg);
  }
  fflush(stdout);
}

bool acceptSessionStart(const Status& status, OperationToken token,
                        JobKind expectedJob, const SampleRequest& request) {
  if ((!status.ok() && !status.inProgress()) || !token.valid()) {
    recordSessionFailure(status);
    return false;
  }
  pendingToken = token;
  lastPoll = {};
  lastPoll.status = status;
  lastPoll.token = token;
  lastPoll.kind = expectedJob;
  lastPoll.state = OperationState::ACTIVE;
  session.pendingJob = expectedJob;
  session.pendingSampleRequest = request;
  return true;
}

void startNextSessionOperation(uint64_t now) {
  if (session.kind != SessionKind::STRESS &&
      session.kind != SessionKind::STRESS_MIX)
    return;
  if (session.completed >= session.requested) {
    finishSession(now, false, false);
    return;
  }

  OperationToken token{};
  Status status =
      Status::Error(Err::INVALID_PARAM, "Invalid session operation");
  JobKind expected = JobKind::NONE;
  SampleRequest request{};
  if (session.kind == SessionKind::STRESS) {
    expected = JobKind::SAMPLE;
    request = session.sampleRequest;
    status = startSampleWithBudget(request, now, token);
  } else {
    switch (session.completed % 4U) {
      case 0:
        expected = JobKind::PROBE;
        status = device.startProbe(timing(now, 500), token);
        break;
      case 1: {
        DeviceProfile desired{};
        if (!device.getDesiredProfile(desired).ok()) desired = stagedProfile;
        expected = JobKind::RECONCILE;
        status = device.startReconcile(
            timing(now, profile_cli::settleBudgetMs(desired,
                profile_cli::callbackBudgetMs(MAX_RECONCILE_TRANSACTIONS, I2C_TIMEOUT_MS, 3000))), token);
        break;
      }
      case 2:
      case 3:
        expected = JobKind::SAMPLE;
        request.quantityMask = session.availableMask;
        request.checkDataReady = (session.completed % 4U) == 2U;
        status = startSampleWithBudget(request, now, token);
        break;
      default:
        break;
    }
  }
  if (!acceptSessionStart(status, token, expected, request)) {
    session.completed++;
    finishSession(now, false, true);
  }
}

Status validateSessionResult(const OperationResult& result) {
  if (result.kind != session.pendingJob)
    return Status::Error(Err::STALE_RESULT, "Session job kind mismatch");
  if (result.state != OperationState::SUCCEEDED)
    return result.status.ok()
               ? Status::Error(Err::OPERATION_INDETERMINATE,
                               "Session job did not succeed")
               : result.status;
  if (!profile_cli::sessionEffectsMatch(result))
    return Status::Error(Err::OPERATION_INDETERMINATE,
                         "Unexpected session hardware effects");
  if (result.transactions == 0U)
    return Status::Error(Err::OPERATION_INDETERMINATE,
                         "Session job reported zero transactions");
  if (result.transactions > result.transactionLimit)
    return Status::Error(Err::TRANSACTION_LIMIT_EXCEEDED,
                         "Session transaction ceiling exceeded");
  if (!result.status.ok()) return result.status;
  if (result.kind != JobKind::SAMPLE) return Status::Ok();
  if (result.sample.validMask != session.pendingSampleRequest.quantityMask)
    return Status::Error(Err::INVALID_PARAM,
                         "Session sample validity mismatch");
  const uint8_t expectedFresh =
      session.pendingSampleRequest.checkDataReady
          ? session.pendingSampleRequest.quantityMask
          : 0U;
  if (result.sample.freshMask != expectedFresh)
    return Status::Error(Err::INVALID_PARAM,
                         "Session sample freshness mismatch");
  if (result.sample.configGeneration != session.configGeneration)
    return Status::Error(Err::CONFIGURATION_MISMATCH,
                         "Session configuration generation changed");
  if (session.lastSequence != 0U &&
      result.sample.sequence <= session.lastSequence)
    return Status::Error(Err::INVALID_PARAM,
                         "Session sample sequence did not advance");
  ConvertedSample converted{};
  const Status convertedStatus = convertSample(result.sample, converted);
  if (!convertedStatus.ok()) return convertedStatus;
  session.lastSequence = result.sample.sequence;
  return Status::Ok();
}

void consumeSessionResult(const OperationResult& result, uint64_t now) {
  if (session.cancelRequested) {
    finishSession(now, true, false);
    return;
  }
  const Status status = validateSessionResult(result);
  session.completed++;
  if (result.kind == JobKind::PROBE) session.probeCount++;
  if (result.kind == JobKind::RECONCILE) session.reconcileCount++;
  if (result.kind == JobKind::SAMPLE) session.sampleCount++;
  if (status.ok()) {
    session.successes++;
  } else {
    recordSessionFailure(status);
  }
  session.pendingJob = JobKind::NONE;
  const uint32_t progressStep =
      session.requested < 10U ? 1U : session.requested / 10U;
  if (session.completed == session.requested ||
      (session.completed % progressStep) == 0U) {
    printf("%s progress completed=%" PRIu32 "/%" PRIu32
           " ok=%" PRIu32 " fail=%" PRIu32 "\n",
           sessionName(session.kind), session.completed, session.requested,
           session.successes, session.failures);
  }
  if (session.completed >= session.requested)
    finishSession(now, false, false);
}

void serviceScan(uint64_t now) {
  if (session.kind != SessionKind::SCAN) return;
  const uint8_t address = session.nextScanAddress;
  const Status status = probeAddress(address);
  const bool ack = status.ok();
  if (ack) {
    session.found++;
  } else if (!status.is(Err::I2C_NACK_ADDR)) {
    recordSessionFailure(status);
  }
  printf("scan address=0x%02X ack=%s code=%u detail=%" PRId32
         " message=%s\n",
         address, ack ? "yes" : "no", static_cast<unsigned>(status.code),
         status.detail, status.msg);
  session.completed++;
  if (address >= SCAN_LAST_ADDRESS) {
    finishSession(now, false, false);
  } else {
    session.nextScanAddress++;
  }
}

void serviceOperation(uint64_t now) {
  if (session.kind == SessionKind::SCAN) {
    serviceScan(now);
    return;
  }
  if (device.operationActive()) {
    lastPoll = device.poll(now, POLL_TRANSACTION_BUDGET);
  }
  if (device.resultPending() && pendingToken.valid()) {
    OperationResult result{};
    const Status takeStatus = device.takeResult(pendingToken, result);
    if (!takeStatus.ok()) {
      printStatus(takeStatus);
      pendingToken = {};
      configureAfterProbe = false;
      if (session.kind != SessionKind::NONE) {
        recordSessionFailure(takeStatus);
        finishSession(now, false, true);
      }
      return;
    }
    pendingToken = {};
    lastResult = result;
    lastResultAvailable = true;
    if (session.kind == SessionKind::STRESS ||
        session.kind == SessionKind::STRESS_MIX) {
      consumeSessionResult(result, now);
    } else {
      printTerminalResult(result);
      if (configureAfterProbe && result.kind == JobKind::PROBE) {
        configureAfterProbe = false;
        if (result.status.ok()) (void)startDefaultConfigure(now);
      }
    }
  }
  if (!device.operationActive() && !device.resultPending() &&
      !pendingToken.valid() &&
      (session.kind == SessionKind::STRESS ||
       session.kind == SessionKind::STRESS_MIX)) {
    startNextSessionOperation(now);
  }
}

// The ISR never calls any driver API. The existing serialized owner starts
// and polls the typed event job; latched source reads may acknowledge events.
void serviceInterruptNotification(uint64_t now) {
  uint32_t notificationBits = 0;
  if (xTaskNotifyWait(0U, 1U, &notificationBits, 0) == pdTRUE &&
      (notificationBits & 1U) != 0U) interruptNotificationPending = true;
  if (!interruptNotificationPending || device.operationActive() ||
      device.resultPending() || pendingToken.valid() || session.kind != SessionKind::NONE) return;
  interruptNotificationPending = false;
  DeviceProfile verified{};
  const Status status = device.getVerifiedProfile(verified, now);
  if (!status.ok()) { printStatus(status); return; }
  EventReadRequest request{};
  (void)profile_cli::eventRequest("all", verified, request);
  puts("irq notification coalesced; source reads may acknowledge latches; no pin level or cause inferred");
  OperationToken token{};
  (void)acceptedStart(device.startEventRead(request, timing(now, 5000), token), token);
}

bool parseUnsigned(const char* text, uint32_t maximum, uint32_t& out) {
  if (text == nullptr || *text == '\0') return false;
  char* end = nullptr;
  const unsigned long value = strtoul(text, &end, 0);
  if (*end != '\0' || value > maximum) return false;
  out = static_cast<uint32_t>(value);
  return true;
}

bool parseFloat(const char* text, float minimum, float maximum, float& out) {
  if (text == nullptr || *text == '\0') return false;
  char* end = nullptr;
  const float value = std::strtof(text, &end);
  if (*end != '\0' || !std::isfinite(value) || value < minimum ||
      value > maximum)
    return false;
  out = value;
  return true;
}

void printHelp() {
  puts("Lifecycle: help/? version/ver bind unbind cancel status diag job [current|last] result");
  puts("Bus owner: scan addr [0x6a|0x6b] freq [100000|400000]");
  puts("Owner-safe: probe configure sample [all|accel|gyro|temp] [ready|direct|unqualified]");
  puts("Owner-safe: reset boot recover reconcile powerdown selftest [5..100]");
  puts("Profile: profile [show|validate|defaults|apply] | cfg | settings");
  puts("Profile: profile set <field> <value...>");
  puts("Fields: xl_odr xl_fs xl_power xl_lpf2 g_odr g_fs g_power g_lpf1 g_sleep");
  puts("Fields: offset_weight offset <x -127..127> <y> <z>");
  puts("Fields: g_hpf on|off; g_hpf_mode 0.016|0.065|0.260|1.040 requires g_hpf on; g_ftype 0|1|2|3 requires g_lpf1 on");
  puts("Values: xl_odr=pd|1.6|12.5|26|52|104|208|416|833|1660|3330|6660");
  puts("Values: g_odr=pd|12.5|26|52|104|208|416|833|1660|3330|6660");
  puts("Values: xl_fs=2|4|8|16 g_fs=125|250|500|1000|2000 xl_power/g_power=hp|lp");
  puts("Values: offset_weight=1|16; offset components=-127..127");
  puts("Filter fields: xl_slope_hp xl_6d_lpf; xl_6d_lpf requires orientation; bdu remains on");
  puts("Accel output: profile set xl_filter <lpf1 2|4, lpf2 50|100|9|400, slope 4, highpass 100|9|400, reference 100>");
  puts("Accel source fields: xl_input latency|noise, xl_hpcf 50|100|9|400, xl_analog auto|400; complete profile validates dependencies.");
  puts("Reference 100 is a canonical register selection, not an HPF cutoff; configure consumes its first sample.");
  puts("Gyro HPF: sample gyro unqualified opts into filter_unverified data without ready or settling evidence. Ordinary ready/direct reads reject HPF gyro.");
  puts("Profile output includes the derived settle interval and configure deadline budget; HPF qualification has no documented time bound.");
  puts("FIFO profile: profile set fifo <bypass|fifo|continuous> <odr> <g_dec> <xl_dec> <0..2047>");
  puts("FIFO fields: fifo_mode fifo_odr fifo_g_dec fifo_xl_dec fifo_watermark; decimation=off|1|2|3|4|8|16|32");
  puts("FIFO off: profile set fifo off; watermark 0 is always reached, not disabled.");
  puts("Fourth dataset: profile set fifo_fourth <temperature|timestamp_step> <dec> <internal|step> <6.4ms|25us> | fifo_fourth off");
  puts("Fourth fields: fifo_fourth_dec fifo_trigger timestamp_resolution; step triggers all enabled datasets, not regular ODR.");
  puts("Temperature FIFO records may repeat; buffered data has no TDA freshness proof. Counter ticks/steps are raw and wraps are unexpanded.");
  puts("Counter reset: counterreset <timestamp|steps|both>; requires verified timestamp_step profile in bypass. This changes counter epochs.");
  puts("Interrupt electrical: profile set irq <high|low> <push_pull|open_drain> <latched|pulsed> <latch_events> <combine>");
  puts("Interrupt fields: irq_polarity irq_drive irq_drdy irq_latch irq_combine; interrupts off resets all routes/electrical choices.");
  puts("Routes: profile set int1|int2 <accel|gyro|temp|watermark|full|overrun|step|step_overflow|timestamp|orientation> <0|1>; physical pin/source pairs are validated.");
  puts("Orientation: profile set orientation <6d|4d> <80|70|60|50> <int1|int2|both> | orientation off");
  puts("Events: events [ready|fifo|embedded|orientation|all]; all selects configured engines. Latched source reads may acknowledge events; status reads do not.");
  puts("Timestamp end has no readable status bit; external GPIO evidence is separate. Acknowledge explicitly with counterreset timestamp (also resets the timer).");
  puts("Booleans: 0/1, off/on, or false/true; unsupported production values are rejected.");
  puts("Stress: stress [1..10000] [all|accel|gyro|temp] [ready|direct|unqualified]");
  puts("Stress: stress_mix [1..10000] (probe/reconcile/ready/direct, samples acknowledge DRDY)");
  puts("Maintenance: calxl [samples [x y z [max_p2p_g]]] calg [samples [max_p2p_dps]]");
  puts("FIFO: fifo <1..2048 words> [1..32 records]; acquisition read time is not sample time.");
  puts("Maintenance: purge <1..2048> [stop] rreg <reg> wreg <reg> <value> dump <reg> <1..32>");
  puts("All jobs use absolute deadlines and one transport callback per loop poll.");
  puts("scan checks ACK only at 0x6A/0x6B; probe validates WHO_AM_I. Profile edits are staged until apply.");
}

uint32_t calibrationTimeoutMs(const CalibrationRequest& request,
                              const DeviceProfile& verified) {
  const Odr odr = request.kind == CalibrationKind::ACCELEROMETER_BIAS
                      ? verified.accelOdr
                      : verified.gyroOdr;
  const uint64_t periodMs = (odrPeriodUs(odr) + 999U) / 1000U;
  const uint64_t worstCaseMs =
      (periodMs + 1U) * static_cast<uint64_t>(request.samples) * 3U + 5000U;
  return profile_cli::callbackBudgetMs(maximumCalibrationTransactions(request.samples),
      I2C_TIMEOUT_MS, worstCaseMs > UINT32_MAX ? UINT32_MAX : static_cast<uint32_t>(worstCaseMs));
}

void printJob(uint64_t now, bool includeLast) {
  printf("job session=%s requested=%" PRIu32 " completed=%" PRIu32
         " ok=%" PRIu32 " fail=%" PRIu32 " cancel_requested=%s\n",
         sessionName(session.kind), session.requested, session.completed,
         session.successes, session.failures,
         session.cancelRequested ? "yes" : "no");
  printf("job driver bound=%s active=%s result_pending=%s token=%" PRIu64
         " kind=%s\n",
         device.isBound() ? "yes" : "no",
         device.operationActive() ? "yes" : "no",
         device.resultPending() ? "yes" : "no", device.activeToken().value,
         jobName(device.activeJob()));
  printf("job poll token=%" PRIu64
         " kind=%s state=%s transactions=%u/%u used=%u waiting=%s "
         "code=%u detail=%" PRId32 " message=%s now_ms=%" PRIu64 "\n",
         lastPoll.token.value, jobName(lastPoll.kind),
         operationStateName(lastPoll.state), lastPoll.transactions,
         lastPoll.transactionLimit, lastPoll.transactionsUsed,
         lastPoll.waiting ? "yes" : "no",
         static_cast<unsigned>(lastPoll.status.code), lastPoll.status.detail,
         lastPoll.status.msg, now);
  if (includeLast) {
    printf("job last available=%s\n", lastResultAvailable ? "yes" : "no");
    if (lastResultAvailable) printTerminalResult(lastResult);
  }
}

void printDiagnostics(uint64_t now) {
  const DriverDiagnostics diag = device.diagnostics(now);
  const uint64_t settleRemaining =
      diag.configurationState == ConfigurationState::SETTLING &&
              diag.validAfterUptimeMs > now
          ? diag.validAfterUptimeMs - now
          : 0U;
  const bool haveTransportError = diag.transportFailures != 0U;
  const uint64_t errorAge =
      haveTransportError && now >= diag.lastTransportErrorUptimeMs
          ? now - diag.lastTransportErrorUptimeMs
          : 0U;
  printf("bus ready=%s selected_address=0x%02X bound_address=%s frequency_hz=%" PRIu32
         " timeout_ms=%" PRIu32 "\n",
         i2c.bus != nullptr ? "yes" : "no",
         static_cast<unsigned>(selectedAddress),
         device.isBound()
             ? (selectedAddress == SensorAddress::SA0_GND ? "0x6A" : "0x6B")
             : "none",
         selectedFrequencyHz, I2C_TIMEOUT_MS);
  printf("bus_init code=%u detail=%" PRId32 " message=%s\n",
         static_cast<unsigned>(busInitializationStatus.code),
         busInitializationStatus.detail, busInitializationStatus.msg);
  printf("bound=%s active=%s result_pending=%s config=%s generation=%" PRIu32
         " valid_after=%" PRIu64 " settle_remaining_ms=%" PRIu64 "\n",
         device.isBound() ? "yes" : "no",
         device.operationActive() ? "yes" : "no",
         device.resultPending() ? "yes" : "no",
         configurationStateName(diag.configurationState),
         diag.configGeneration, diag.validAfterUptimeMs, settleRemaining);
  printf("transport ok=%" PRIu32 " fail=%" PRIu32 " last_error=%u\n",
         diag.transportSuccesses, diag.transportFailures,
         static_cast<unsigned>(diag.lastTransportError.code));
  printf("last_error present=%s code=%u detail=%" PRId32
         " message=%s time_ms=%" PRIu64 " age_ms=%" PRIu64 "\n",
         haveTransportError ? "yes" : "no",
         static_cast<unsigned>(diag.lastTransportError.code),
         diag.lastTransportError.detail, diag.lastTransportError.msg,
         diag.lastTransportErrorUptimeMs, errorAge);
  printf("mismatch present=%s register=0x%02X expected=0x%02X observed=0x%02X\n",
         diag.mismatchRegister != 0U ? "yes" : "no",
         diag.mismatchRegister, diag.mismatchExpected, diag.mismatchObserved);
  printJob(now, false);
  printProfiles(now);
}

bool tokenize(char* line, char** tokens, size_t& count) {
  count = 0;
  char* save = nullptr;
  for (char* token = strtok_r(line, " \t", &save); token != nullptr;
       token = strtok_r(nullptr, " \t", &save)) {
    if (count >= MAX_COMMAND_TOKENS) return false;
    tokens[count++] = token;
  }
  return true;
}

bool parseSampleArguments(char* const* tokens, size_t count, size_t first,
                          SampleRequest& request) {
  if (count > first + 2U) return false;
  return profile_cli::sampleRequest(count > first ? tokens[first] : "all",
      count > first + 1U ? tokens[first + 1U] : "ready", request);
}

void startSession(SessionKind kind, uint32_t count, const SampleRequest& request,
                  const DeviceProfile& verified, uint64_t now) {
  const DriverDiagnostics diag = device.diagnostics(now);
  session = {};
  session.kind = kind;
  session.requested = count;
  session.sampleRequest = request;
  session.availableMask = availableSampleMask(verified);
  session.configGeneration = diag.configGeneration;
  session.transportSuccessesBefore = diag.transportSuccesses;
  session.transportFailuresBefore = diag.transportFailures;
  session.startedMs = now;
  printf("%s started requested=%" PRIu32
         " mask=0x%02X mode=%s generation=%" PRIu32 "\n",
         sessionName(kind), count,
         kind == SessionKind::STRESS ? request.quantityMask
                                     : session.availableMask,
         kind == SessionKind::STRESS_MIX
             ? "mixed"
             : profile_cli::sampleModeName(request),
         session.configGeneration);
}

void printHandleRollback(const HandleReplacement& replacement) {
  printf("i2c handle original_preserved=%s cleanup_code=%ld cleanup_message=%s\n",
         replacement.originalPreserved ? "yes" : "no",
         static_cast<long>(replacement.cleanupStatus),
         esp_err_to_name(replacement.cleanupStatus));
}

void handleCommand(char* line) {
  char* tokens[MAX_COMMAND_TOKENS]{};
  size_t count = 0;
  if (!tokenize(line, tokens, count)) {
    puts("too many command tokens");
    return;
  }
  if (count == 0U) return;
  const char* command = tokens[0];
  const uint64_t now = nowMs();

  if (strcmp(command, "help") == 0 || strcmp(command, "?") == 0) {
    if (count != 1U) {
      puts("expected help");
      return;
    }
    printHelp();
  } else if (strcmp(command, "version") == 0 ||
             strcmp(command, "ver") == 0) {
    if (count != 1U) {
      puts("expected version");
      return;
    }
    uint32_t flashSize = 0;
    const esp_err_t flashStatus = esp_flash_get_size(nullptr, &flashSize);
    if (flashStatus != ESP_OK) flashSize = 0;
    printf("LSM6DS3TR %s\n", VERSION_FULL);
    printf("platform native-idf=%s flash_bytes=%" PRIu32
           " psram_bytes=%u\n",
           esp_get_idf_version(), flashSize,
           static_cast<unsigned>(
               heap_caps_get_total_size(MALLOC_CAP_SPIRAM)));
  } else if (strcmp(command, "status") == 0 ||
             strcmp(command, "diag") == 0) {
    if (count != 1U) {
      printf("expected %s\n", command);
      return;
    }
    printDiagnostics(now);
  } else if (strcmp(command, "job") == 0) {
    if (count > 2U ||
        (count == 2U && strcmp(tokens[1], "current") != 0 &&
         strcmp(tokens[1], "last") != 0)) {
      puts("expected job [current|last]");
      return;
    }
    printJob(now, count == 2U && strcmp(tokens[1], "last") == 0);
  } else if (strcmp(command, "result") == 0) {
    if (count != 1U) {
      puts("expected result");
      return;
    }
    printJob(now, true);
  } else if (strcmp(command, "bind") == 0) {
    if (count != 1U) {
      puts("expected bind");
      return;
    }
    if (device.isBound()) {
      printStatus(Status::Ok());
      puts("bound unchanged (zero I2C; configuration preserved)");
    } else if (requireOwnerIdle("bind")) {
      const Status status = bindDriver();
      printStatus(status);
      if (status.ok()) {
        lastResult = {};
        lastResultAvailable = false;
      }
    }
  } else if (strcmp(command, "unbind") == 0) {
    if (count != 1U) {
      puts("expected unbind");
      return;
    }
    if (session.kind != SessionKind::NONE)
      printf("hard teardown session=%s (zero I2C; no terminal result)\n",
             sessionName(session.kind));
    session = {};
    device.unbind();
    pendingToken = {};
    configureAfterProbe = false;
    lastPoll = {};
    lastResult = {};
    lastResultAvailable = false;
    puts("unbound (zero I2C)");
    puts("hard teardown active/pending state discarded");
  } else if (strcmp(command, "cancel") == 0) {
    if (count != 1U) {
      puts("expected cancel");
      return;
    }
    if (session.kind == SessionKind::SCAN) {
      finishSession(now, true, false);
    } else if (session.kind != SessionKind::NONE) {
      session.cancelRequested = true;
      if (device.operationActive())
        printStatus(device.cancelActiveJob(now));
      else if (!device.resultPending())
        finishSession(now, true, false);
    } else {
      printStatus(device.cancelActiveJob(now));
    }
  } else if (strcmp(command, "scan") == 0) {
    if (count != 1U) {
      puts("expected scan");
      return;
    }
    if (!requireOwnerIdle("scan")) return;
    session = {};
    session.kind = SessionKind::SCAN;
    session.requested = SCAN_LAST_ADDRESS - SCAN_FIRST_ADDRESS + 1U;
    session.nextScanAddress = SCAN_FIRST_ADDRESS;
    session.startedMs = now;
    puts("scan started range=0x6A..0x6B ack_only=yes");
  } else if (strcmp(command, "addr") == 0) {
    if (count == 1U) {
      printf("address selected=0x%02X bound=%s\n",
             static_cast<unsigned>(selectedAddress),
             device.isBound() ? "yes" : "no");
      return;
    }
    uint32_t address = 0;
    if (count != 2U || !parseUnsigned(tokens[1], 0x7F, address) ||
        (address != 0x6AU && address != 0x6BU)) {
      puts("expected addr [0x6a|0x6b]");
      return;
    }
    const SensorAddress candidate = static_cast<SensorAddress>(address);
    if (candidate == selectedAddress && i2c.device != nullptr &&
        i2c.address == static_cast<uint8_t>(candidate)) {
      puts("address unchanged (zero I2C; configuration preserved)");
      return;
    }
    if (!requireOwnerIdle("addr")) return;
    const SensorAddress previous = selectedAddress;
    const bool wasBound = device.isBound();
    const HandleReplacement replacement =
        replaceDeviceHandle(static_cast<uint8_t>(candidate),
                            selectedFrequencyHz);
    if (replacement.status != ESP_OK) {
      printHandleRollback(replacement);
      if (!replacement.originalPreserved) device.unbind();
      printStatus(mapEspError(replacement.status,
                              "I2C address handle change failed"));
      return;
    }

    if (wasBound) {
      device.unbind();
      lastResult = {};
      lastResultAvailable = false;
    }
    selectedAddress = candidate;
    Status status = wasBound ? bindDriver() : Status::Ok();
    if (!status.ok()) {
      const HandleReplacement rollback =
          replaceDeviceHandle(static_cast<uint8_t>(previous),
                              selectedFrequencyHz);
      Status bindRollback = Status::Ok();
      if (rollback.status == ESP_OK) {
        selectedAddress = previous;
      } else {
        selectedAddress = static_cast<SensorAddress>(i2c.address);
      }
      if (wasBound && rollback.status == ESP_OK) {
        bindRollback = bindDriver();
      }
      if (rollback.status != ESP_OK || !bindRollback.ok()) device.unbind();
      printf("address change rollback_code=%u rollback_message=%s "
             "handle_code=%ld handle_message=%s\n",
             static_cast<unsigned>(bindRollback.code), bindRollback.msg,
             static_cast<long>(rollback.status),
             esp_err_to_name(rollback.status));
    }
    printStatus(status);
    if (status.ok()) {
      lastPoll = {};
      lastResult = {};
      lastResultAvailable = false;
      printf("address selected=0x%02" PRIX32
             " rebound=%s profile_apply_required=%s\n",
             address, wasBound ? "yes" : "no", wasBound ? "yes" : "no");
    }
  } else if (strcmp(command, "freq") == 0) {
    if (count == 1U) {
      printf("frequency_hz=%" PRIu32 " bus_ready=%s\n",
             selectedFrequencyHz, i2c.bus != nullptr ? "yes" : "no");
      return;
    }
    uint32_t frequency = 0;
    if (count != 2U || !parseUnsigned(tokens[1], 400000U, frequency) ||
        (frequency != 100000U && frequency != 400000U)) {
      puts("expected freq [100000|400000]");
      return;
    }
    if (frequency == selectedFrequencyHz && i2c.device != nullptr &&
        i2c.address == static_cast<uint8_t>(selectedAddress) &&
        i2c.frequencyHz == frequency) {
      puts("frequency unchanged (configuration preserved)");
      return;
    }
    if (!requireOwnerIdle("freq")) return;
    const HandleReplacement replacement = replaceDeviceHandle(
        static_cast<uint8_t>(selectedAddress), frequency);
    const Status status =
        mapEspError(replacement.status, "I2C frequency handle change failed");
    if (!status.ok()) {
      printHandleRollback(replacement);
      if (!replacement.originalPreserved) device.unbind();
    }
    printStatus(status);
    if (status.ok()) {
      selectedFrequencyHz = frequency;
      printf("frequency_hz=%" PRIu32 " configuration_preserved=yes\n",
             selectedFrequencyHz);
    }
  } else if (strcmp(command, "profile") == 0 ||
             strcmp(command, "cfg") == 0 ||
             strcmp(command, "settings") == 0) {
    if (strcmp(command, "profile") != 0) {
      if (count != 1U) {
        printf("expected %s\n", command);
        return;
      }
      printProfiles(now);
      return;
    }
    if (count == 1U ||
        (count == 2U && strcmp(tokens[1], "show") == 0)) {
      printProfiles(now);
    } else if (count == 2U && strcmp(tokens[1], "validate") == 0) {
      printStatus(validateProfile(stagedProfile));
    } else if (count == 2U && strcmp(tokens[1], "defaults") == 0) {
      if (!requireOwnerIdle("profile defaults")) return;
      stagedProfile = DeviceProfile{};
      puts("profile defaults staged configure_required=yes");
    } else if (count == 2U && strcmp(tokens[1], "apply") == 0) {
      if (!requireOwnerIdle("profile apply")) return;
      (void)startDefaultConfigure(now);
    } else if (count >= 4U && strcmp(tokens[1], "set") == 0) {
      if (!requireOwnerIdle("profile set")) return;
      const char* values[MAX_COMMAND_TOKENS]{};
      for (size_t index = 3U; index < count; ++index)
        values[index - 3U] = tokens[index];
      const Status status = profile_cli::setField(
          stagedProfile, tokens[2], values, count - 3U);
      printStatus(status);
      if (status.ok())
        printf("profile updated field=%s configure_required=yes\n", tokens[2]);
    } else {
      puts("expected profile [show|validate|defaults|apply|set <field> <value...>]");
    }
  } else if (strcmp(command, "probe") == 0) {
    if (count != 1U) {
      puts("expected probe");
      return;
    }
    if (!requireOwnerIdle("probe")) return;
    OperationToken token{};
    (void)acceptedStart(device.startProbe(timing(now, 500), token), token);
  } else if (strcmp(command, "configure") == 0) {
    if (count != 1U) {
      puts("expected configure");
      return;
    }
    if (!requireOwnerIdle("configure")) return;
    (void)startDefaultConfigure(now);
  } else if (strcmp(command, "sample") == 0) {
    SampleRequest request{};
    if (!parseSampleArguments(tokens, count, 1U, request)) {
      puts("expected sample [all|accel|gyro|temp] [ready|direct|unqualified]");
      return;
    }
    if (!requireOwnerIdle("sample")) return;
    OperationToken token{};
    (void)acceptedStart(startSampleWithBudget(request, now, token),
                        token);
  } else if (strcmp(command, "reset") == 0 ||
             strcmp(command, "boot") == 0 ||
             strcmp(command, "recover") == 0 ||
             strcmp(command, "reconcile") == 0 ||
             strcmp(command, "powerdown") == 0) {
    if (count != 1U) {
      printf("expected %s\n", command);
      return;
    }
    if (!requireOwnerIdle(command)) return;
    OperationToken token{};
    DeviceProfile desired{};
    if (!device.getDesiredProfile(desired).ok()) desired = stagedProfile;
    Status status = Status::Error(Err::INVALID_PARAM, "unknown operation");
    if (strcmp(command, "reset") == 0)
      status = device.startReset(
          timing(now, profile_cli::settleBudgetMs(desired,
              profile_cli::callbackBudgetMs(MAX_RESET_TRANSACTIONS, I2C_TIMEOUT_MS, 5000))), token);
    if (strcmp(command, "boot") == 0)
      status = device.startBoot(
          timing(now, profile_cli::settleBudgetMs(desired,
              profile_cli::callbackBudgetMs(MAX_RESET_TRANSACTIONS, I2C_TIMEOUT_MS, 5000))), token);
    if (strcmp(command, "recover") == 0)
      status = device.startRecover(
          timing(now, profile_cli::settleBudgetMs(desired,
              profile_cli::callbackBudgetMs(MAX_RECOVER_TRANSACTIONS, I2C_TIMEOUT_MS, 5000))), token);
    if (strcmp(command, "reconcile") == 0)
      status = device.startReconcile(
          timing(now, profile_cli::settleBudgetMs(desired,
                profile_cli::callbackBudgetMs(MAX_RECONCILE_TRANSACTIONS, I2C_TIMEOUT_MS, 3000))), token);
    if (strcmp(command, "powerdown") == 0)
      status = device.startPowerDown(timing(now, 1000), token);
    (void)acceptedStart(status, token);
  } else if (strcmp(command, "selftest") == 0) {
    uint32_t samples = 5;
    if (count > 2U ||
        (count == 2U &&
         (!parseUnsigned(tokens[1], 100, samples) || samples < 5U))) {
      puts("expected selftest [5..100]");
      return;
    }
    if (!requireOwnerIdle("selftest")) return;
    DeviceProfile verified{};
    const Status verifiedStatus = device.getVerifiedProfile(verified, now);
    if (!verifiedStatus.ok()) {
      printStatus(verifiedStatus);
      return;
    }
    puts("selftest requires a stationary fixture; both sensor BIST paths will run");
    SelfTestRequest request{static_cast<uint16_t>(samples)};
    OperationToken token{};
    (void)acceptedStart(
        device.startSelfTest(
            request, timing(now, profile_cli::settleBudgetMs(verified,
                profile_cli::callbackBudgetMs(maximumSelfTestTransactions(request.samples),
                                              I2C_TIMEOUT_MS, 20000))),
            token),
        token);
  } else if (strcmp(command, "calxl") == 0 ||
             strcmp(command, "calg") == 0) {
    uint32_t samples = 32;
    CalibrationRequest request{};
    request.kind = strcmp(command, "calxl") == 0
                       ? CalibrationKind::ACCELEROMETER_BIAS
                       : CalibrationKind::GYROSCOPE_BIAS;
    if (request.kind == CalibrationKind::ACCELEROMETER_BIAS) {
      request.expectedAccelerationG.z = 1.0f;
      const bool validCount =
          count == 1U || count == 2U || count == 5U || count == 6U;
      if (!validCount ||
          (count >= 2U &&
           (!parseUnsigned(tokens[1], 1000, samples) || samples == 0U)) ||
          (count >= 5U &&
           (!parseFloat(tokens[2], -16.0f, 16.0f,
                        request.expectedAccelerationG.x) ||
            !parseFloat(tokens[3], -16.0f, 16.0f,
                        request.expectedAccelerationG.y) ||
            !parseFloat(tokens[4], -16.0f, 16.0f,
                        request.expectedAccelerationG.z))) ||
          (count == 6U &&
           !parseFloat(tokens[5], 0.000001f, 4.0f,
                       request.limits.accelMaxPeakToPeakG))) {
        puts("expected calxl [samples [x y z [max_p2p_g]]]");
        return;
      }
    } else {
      if (count > 3U ||
          (count >= 2U &&
           (!parseUnsigned(tokens[1], 1000, samples) || samples == 0U)) ||
          (count == 3U &&
           !parseFloat(tokens[2], 0.000001f, 2000.0f,
                       request.limits.gyroMaxPeakToPeakDps))) {
        puts("expected calg [samples [max_p2p_dps]]");
        return;
      }
    }
    request.samples = static_cast<uint16_t>(samples);
    if (!requireOwnerIdle(command)) return;
    DeviceProfile verified{};
    const Status verifiedStatus = device.getVerifiedProfile(verified, now);
    if (!verifiedStatus.ok()) {
      printStatus(verifiedStatus);
      return;
    }
    OperationToken token{};
    (void)acceptedStart(device.startCalibration(
                            request,
                            timing(now, calibrationTimeoutMs(request, verified)),
                            token),
                        token);
  } else if (strcmp(command, "events") == 0) {
    if (count > 2U) {
      puts("expected events [ready|fifo|embedded|orientation|all]");
      return;
    }
    if (!requireOwnerIdle("events")) return;
    DeviceProfile verified{};
    const Status status = device.getVerifiedProfile(verified, now);
    if (!status.ok()) { printStatus(status); return; }
    EventReadRequest request{};
    if (!profile_cli::eventRequest(count == 2U ? tokens[1] : "all", verified, request)) {
      puts("expected events [ready|fifo|embedded|orientation|all]");
      return;
    }
    puts("event read requested; routed latched sources may be acknowledged; observations are sequential");
    OperationToken token{};
    (void)acceptedStart(device.startEventRead(request, timing(now, 5000), token), token);
  } else if (strcmp(command, "counterreset") == 0) {
    if (count != 2U || (strcmp(tokens[1], "timestamp") != 0 &&
        strcmp(tokens[1], "steps") != 0 && strcmp(tokens[1], "both") != 0)) {
      puts("expected counterreset <timestamp|steps|both>");
      return;
    }
    if (!requireOwnerIdle("counterreset")) return;
    CounterResetRequest request{};
    request.timestamp = strcmp(tokens[1], "steps") != 0;
    request.steps = strcmp(tokens[1], "timestamp") != 0;
    OperationToken token{};
    (void)acceptedStart(device.startCounterReset(request, timing(now, 5000), token), token);
  } else if (strcmp(command, "fifo") == 0) {
    uint32_t words = 0;
    uint32_t capacity = FIFO_RECORD_CAPACITY;
    if ((count != 2U && count != 3U) ||
        !parseUnsigned(tokens[1], 2048, words) || words == 0U ||
        (count == 3U && (!parseUnsigned(tokens[2], FIFO_RECORD_CAPACITY, capacity) || capacity == 0U))) {
      puts("expected fifo <1..2048 words> [1..32 records]");
      return;
    }
    if (!requireOwnerIdle("fifo")) return;
    FifoReadRequest request{};
    request.records = fifoRecords;
    request.capacity = static_cast<uint16_t>(capacity);
    request.maxWords = static_cast<uint16_t>(words);
    OperationToken token{};
    const Status status = device.startFifoRead(request, timing(now, 5000), token);
    if (acceptedStart(status, token)) fifoBufferToken = token;
  } else if (strcmp(command, "purge") == 0) {
    uint32_t words = 0;
    if (count != 2U || !parseUnsigned(tokens[1], 2048, words) ||
        words == 0U) {
      puts("expected purge <1..2048> [stop]");
      return;
    }
    if (!requireOwnerIdle("purge")) return;
    FifoPurgeRequest request{static_cast<uint16_t>(words)};
    request.stopCollection = count == 3U;
    OperationToken token{};
    (void)acceptedStart(
        device.startFifoPurge(request, timing(now, 5000), token), token);
  } else if (strcmp(command, "rreg") == 0) {
    uint32_t reg = 0;
    if (count != 2U || !parseUnsigned(tokens[1], 0xFF, reg)) {
      puts("expected rreg <0..255>");
      return;
    }
    if (!requireOwnerIdle("rreg")) return;
    uint8_t value = 0;
    const Status status =
        device.diagnosticReadRegister(static_cast<uint8_t>(reg), value, now);
    printStatus(status);
    if (status.ok()) printf("0x%02" PRIX32 " = 0x%02X\n", reg, value);
  } else if (strcmp(command, "wreg") == 0) {
    uint32_t reg = 0;
    uint32_t value = 0;
    if (count != 3U || !parseUnsigned(tokens[1], 0xFF, reg) ||
        !parseUnsigned(tokens[2], 0xFF, value)) {
      puts("expected wreg <0..255> <0..255>");
      return;
    }
    if (!requireOwnerIdle("wreg")) return;
    printStatus(device.diagnosticWriteRegister(static_cast<uint8_t>(reg),
                                               static_cast<uint8_t>(value),
                                               now));
  } else if (strcmp(command, "dump") == 0) {
    uint32_t reg = 0;
    uint32_t length = 0;
    if (count != 3U || !parseUnsigned(tokens[1], 0xFF, reg) ||
        !parseUnsigned(tokens[2], 32, length) || length == 0U) {
      puts("expected dump <0..255> <1..32>");
      return;
    }
    if (!requireOwnerIdle("dump")) return;
    uint8_t bytes[32]{};
    const Status status = device.diagnosticReadBlock(
        static_cast<uint8_t>(reg), bytes, length, now);
    printStatus(status);
    if (status.ok()) {
      for (uint32_t index = 0; index < length; ++index)
        printf("%02X%c", bytes[index],
               index + 1U == length ? '\n' : ' ');
    }
  } else if (strcmp(command, "stress") == 0 ||
             strcmp(command, "stress_mix") == 0) {
    const bool mixed = strcmp(command, "stress_mix") == 0;
    uint32_t requested = 100;
    size_t sampleStart = 1U;
    if (count >= 2U) {
      uint32_t parsedCount = 0;
      if (parseUnsigned(tokens[1], MAX_STRESS_COUNT, parsedCount)) {
        if (parsedCount == 0U) {
          printf("expected %s [1..10000]%s\n", command,
                 mixed ? "" : " [all|accel|gyro|temp] [ready|direct|unqualified]");
          return;
        }
        requested = parsedCount;
        sampleStart = 2U;
      } else if (mixed) {
        printf("expected %s [1..10000]%s\n", command,
               mixed ? "" : " [all|accel|gyro|temp] [ready|direct|unqualified]");
        return;
      }
    }
    SampleRequest request{};
    if ((mixed && count > 2U) ||
        (!mixed &&
         !parseSampleArguments(tokens, count, sampleStart, request))) {
      printf("expected %s [1..10000]%s\n", command,
             mixed ? "" : " [all|accel|gyro|temp] [ready|direct|unqualified]");
      return;
    }
    if (!requireOwnerIdle(command)) return;
    DeviceProfile verified{};
    const Status verifiedStatus = device.getVerifiedProfile(verified, now);
    if (!verifiedStatus.ok()) {
      printStatus(verifiedStatus);
      return;
    }
    const uint8_t available = availableSampleMask(verified);
    if ((mixed && available == 0U) ||
        (!mixed &&
         (request.quantityMask & available) != request.quantityMask)) {
      printStatus(Status::Error(
          Err::INVALID_PARAM,
          "Stress quantity is powered down or sleeping"));
      return;
    }
    startSession(mixed ? SessionKind::STRESS_MIX : SessionKind::STRESS,
                 requested, request, verified, now);
  } else {
    puts("unknown command; type help");
  }
}

void serviceInput() {
  for (uint8_t serviced = 0; serviced < INPUT_CHARS_PER_LOOP; ++serviced) {
    const int next = getchar();
    if (next == EOF) {
      clearerr(stdin);
      return;
    }
    const char c = static_cast<char>(next);
    if (c == '\b' || c == 0x7F) {
      if (!inputOverflow && inputLength > 0U) --inputLength;
      continue;
    }
    if (c == '\r') continue;
    if (c == '\n') {
      if (inputOverflow) {
        puts("input line too long; discarded");
      } else {
        input[inputLength] = '\0';
        handleCommand(input);
      }
      inputLength = 0;
      inputOverflow = false;
      return;
    }
    if (inputOverflow) continue;
    if (inputLength + 1U < INPUT_CAPACITY) {
      input[inputLength++] = c;
    } else {
      inputOverflow = true;
    }
  }
}

Status configureI2c() {
  i2c_master_bus_config_t busConfig{};
  busConfig.clk_source = I2C_CLK_SRC_DEFAULT;
  busConfig.i2c_port = I2C_NUM_0;
  busConfig.sda_io_num = I2C_SDA;
  busConfig.scl_io_num = I2C_SCL;
  busConfig.glitch_ignore_cnt = 7;
  busConfig.flags.enable_internal_pullup = true;
  esp_err_t error = i2c_new_master_bus(&busConfig, &i2c.bus);
  if (error != ESP_OK) {
    return mapEspError(error, "I2C bus initialization failed");
  }

  i2c.address = static_cast<uint8_t>(selectedAddress);
  i2c.frequencyHz = selectedFrequencyHz;
  return mapEspError(addDevice(i2c.address, i2c.frequencyHz, &i2c.device),
                     "I2C device registration failed");
}

void cliLoop() {
  puts("type help for commands");
  while (true) {
    serviceInput();
    serviceOperation(nowMs());
    serviceInterruptNotification(nowMs());
    vTaskDelay(pdMS_TO_TICKS(1));
  }
}

}  // namespace

extern "C" void app_main(void) {
  interruptOwnerTask = xTaskGetCurrentTaskHandle();
  setvbuf(stdin, nullptr, _IONBF, 0);
  setvbuf(stdout, nullptr, _IONBF, 0);
  const int stdinFlags = fcntl(STDIN_FILENO, F_GETFL, 0);
  if (stdinFlags < 0 ||
      fcntl(STDIN_FILENO, F_SETFL, stdinFlags | O_NONBLOCK) < 0) {
    puts("failed to configure non-blocking console input");
    return;
  }
  printf("LSM6DS3TR native ESP-IDF owner-safe example %s\n", VERSION_FULL);
  printHelp();

  busInitializationStatus = configureI2c();
  printStatus(busInitializationStatus);
  if (busInitializationStatus.ok()) {
    const Status bound = bindDriver();
    printStatus(bound);
    if (bound.ok()) {
      OperationToken token{};
      configureAfterProbe = true;
      if (!acceptedStart(device.startProbe(timing(nowMs(), 500), token), token)) {
        configureAfterProbe = false;
      }
    }
  }
  cliLoop();
}
