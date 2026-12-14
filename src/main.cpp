#include <Arduino.h>
#include <Wire.h>
#include <bluefruit.h>
#include <hal/nrf_pwm.h>

#include "DropDetector.h"
#include "MotionDetector.h"
#include "VoiceClip.h"

namespace {
constexpr uint8_t imuAddress = 0x6A;
constexpr uint32_t samplePeriodUs = 1000000 / sampleRateHz;
constexpr uint32_t fallWatchDurationMs = 10000;
constexpr uint32_t warningDurationMs = 20000;
constexpr uint32_t readyDurationMs = 3000;
constexpr uint32_t seizureCollectionMs = 15000;
constexpr uint32_t normalCollectionMs = 60000;
constexpr uint32_t notificationRetryMs = 250;
constexpr uint8_t buzzerPin = D2;
constexpr unsigned int buzzerFrequencyHz = 4000;
constexpr unsigned long buzzerDurationMs = 400;
constexpr uint32_t voicePwmOwner = 0x566f6963;
alignas(4) uint16_t voiceDuty[sizeof(voiceClip)];
bool voicePlaying = false;
constexpr size_t noDump = windowSamples + 1;

BLEUart bleUart;
MotionDetector detector;
DropDetector dropDetector;
uint32_t dropCount = 0;
uint32_t lastDropMs = 0;
bool dropPending = false;
MotionSample eventWindow[windowSamples];
size_t eventSampleCount = 0;
uint32_t nextSampleUs;
uint32_t eventTimeMs;
uint32_t alertTriggerMs;
uint32_t eventNumber = 0;
uint32_t lastSerialEvent = 0;
size_t dumpRow = noDump;
bool buzzerActive = false;
uint32_t buzzerStartedMs = 0;
bool imuReady = false;
bool bleReady = false;
unsigned invalidSamples = 0;
uint32_t validSamples = 0;
uint32_t failedReads = 0;
uint32_t clippedReads = 0;
bool streamImu = false;
bool watchCollectionUsb = false;
bool usbStageAnnounced = false;
const char* usbCollectionEnd = nullptr;
uint32_t sampleIndex = 0;
enum class ReadResult { valid, failed, clipped };

enum class Stage : uint8_t {
  normal = 0,
  fall = 1,
  warning = 2,
  alert = 3,
  readyForCollect = 4,
  collectSeizure = 5,
  collectNormal = 6,
};
Stage stage = Stage::normal;
Stage requestedCollection = Stage::collectNormal;
uint32_t stageStartedMs = 0;
uint32_t lastNotifyAttemptMs = 0;
bool stageAnnounced = false;
constexpr char normalStageMessage[] = "STAGE 0 0";
const char* normalMessage = normalStageMessage;

bool collecting() {
  return stage == Stage::readyForCollect ||
         stage == Stage::collectSeizure || stage == Stage::collectNormal;
}

bool writeRegister(uint8_t reg, uint8_t value) {
  Wire1.beginTransmission(imuAddress);
  Wire1.write(reg);
  Wire1.write(value);
  return Wire1.endTransmission() == 0;
}

bool readRegisters(uint8_t reg, uint8_t* data, size_t length) {
  Wire1.beginTransmission(imuAddress);
  Wire1.write(reg);
  if (Wire1.endTransmission() != 0 ||
      Wire1.requestFrom(imuAddress, length) != length) {
    return false;
  }
  for (size_t i = 0; i < length; ++i) data[i] = Wire1.read();
  return true;
}

bool startImu() {
  pinMode(PIN_LSM6DS3TR_C_POWER, OUTPUT);
  // The Sense powers its IMU from a GPIO. Use the drive setting in Seeed's driver.
  nrf_gpio_cfg(g_ADigitalPinMap[PIN_LSM6DS3TR_C_POWER], NRF_GPIO_PIN_DIR_OUTPUT,
               NRF_GPIO_PIN_INPUT_DISCONNECT, NRF_GPIO_PIN_NOPULL,
               NRF_GPIO_PIN_H0H1, NRF_GPIO_PIN_NOSENSE);
  digitalWrite(PIN_LSM6DS3TR_C_POWER, HIGH);
  delay(20);
  Wire1.begin();
  uint8_t id;
  return readRegisters(0x0F, &id, 1) && id == 0x6A &&
         writeRegister(0x12, 0x44) &&  // Block data updates, auto-increment.
         writeRegister(0x10, 0x44) &&  // Accel: 104 Hz, ±16 g.
         writeRegister(0x11, 0x4C);    // Gyro: 104 Hz, ±2000 degrees/s.
}

int16_t readLe16(const uint8_t* bytes) {
  return static_cast<int16_t>(bytes[0] | (bytes[1] << 8));
}

ReadResult readMotion(MotionSample& sample) {
  uint8_t data[12];
  if (!readRegisters(0x22, data, sizeof(data))) return ReadResult::failed;
  bool clipped = false;
  for (size_t axis = 0; axis < 3; ++axis) {
    sample.gyro[axis] = readLe16(data + axis * 2);
    sample.accel[axis] = readLe16(data + 6 + axis * 2);
    if (abs(sample.accel[axis]) >= 32760 || abs(sample.gyro[axis]) >= 32760) {
      clipped = true;
    }
  }
  return clipped ? ReadResult::clipped : ReadResult::valid;
}

bool startBle() {
  Bluefruit.configPrphBandwidth(BANDWIDTH_HIGH);
  if (!Bluefruit.begin()) return false;
  Bluefruit.setName("SynapSense");
  Bluefruit.autoConnLed(false);
  Bluefruit.Periph.setConnIntervalMS(15, 30);
  if (bleUart.begin() != ERROR_NONE) return false;
  Bluefruit.Advertising.addFlags(BLE_GAP_ADV_FLAGS_LE_ONLY_GENERAL_DISC_MODE);
  Bluefruit.Advertising.addService(bleUart);
  Bluefruit.ScanResponse.addName();
  Bluefruit.Advertising.restartOnDisconnect(true);
  return Bluefruit.Advertising.start(0);
}

void stopVoice() {
  if (!voicePlaying) return;
  nrf_pwm_task_trigger(NRF_PWM2, NRF_PWM_TASK_STOP);
  nrf_pwm_disable(NRF_PWM2);
  NRF_PWM2->PSEL.OUT[0] = NRF_PWM_PIN_NOT_CONNECTED;
  HwPWM2.releaseOwnership(voicePwmOwner);
  digitalWrite(buzzerPin, LOW);
  voicePlaying = false;
}

bool startVoice() {
  if (buzzerActive) return false;
  stopVoice();
  noTone(buzzerPin);
  if (!HwPWM2.takeOwnership(voicePwmOwner)) return false;
  for (size_t i = 0; i < sizeof(voiceClip); ++i) voiceDuty[i] = 0x8000u | voiceClip[i];

  uint32_t pins[] = {g_ADigitalPinMap[buzzerPin], NRF_PWM_PIN_NOT_CONNECTED,
                    NRF_PWM_PIN_NOT_CONNECTED, NRF_PWM_PIN_NOT_CONNECTED};
  nrf_pwm_pins_set(NRF_PWM2, pins);
  // 16 MHz / 256 gives the carrier. Hold each sample for four carrier periods.
  nrf_pwm_configure(NRF_PWM2, NRF_PWM_CLK_16MHz, NRF_PWM_MODE_UP, 256);
  nrf_pwm_decoder_set(NRF_PWM2, NRF_PWM_LOAD_COMMON, NRF_PWM_STEP_AUTO);
  nrf_pwm_values_t values{};
  values.p_common = voiceDuty;
  const nrf_pwm_sequence_t sequence{values, sizeof(voiceClip), 3, 0};
  nrf_pwm_sequence_set(NRF_PWM2, 0, &sequence);
  nrf_pwm_loop_set(NRF_PWM2, 0);
  nrf_pwm_event_clear(NRF_PWM2, NRF_PWM_EVENT_STOPPED);
  nrf_pwm_shorts_set(NRF_PWM2, NRF_PWM_SHORT_SEQEND0_STOP_MASK);
  nrf_pwm_enable(NRF_PWM2);
  nrf_pwm_task_trigger(NRF_PWM2, NRF_PWM_TASK_SEQSTART0);
  voicePlaying = true;
  return true;
}

void startBeep(unsigned long durationMs) {
  stopVoice();
  buzzerStartedMs = millis();
  buzzerActive = true;
  tone(buzzerPin, buzzerFrequencyHz, durationMs);
}

void stopBeep() {
  if (!buzzerActive) return;
  noTone(buzzerPin);
  digitalWrite(buzzerPin, LOW);
  buzzerActive = false;
}

void enterStage(Stage next, uint32_t nowMs) {
  if (collecting() && (next == Stage::normal || next == Stage::warning || next == Stage::alert)) {
    usbCollectionEnd = "C,stopped";
  }
  if (stage == Stage::alert) stopBeep();
  if (next == Stage::normal) detector.resetWindow();
  if (next == Stage::fall) detector.startAnalysis();
  if (next == Stage::normal) dropPending = false;
  dropDetector.reset();
  stage = next;
  stageStartedMs = nowMs;
  stageAnnounced = false;
  usbStageAnnounced = false;
  lastNotifyAttemptMs = nowMs - notificationRetryMs;
  normalMessage = normalStageMessage;
  if (next == Stage::alert) startBeep(0);
}

void recordEvent(uint32_t nowMs) {
  eventSampleCount = detector.sampleCount();
  for (size_t i = 0; i < eventSampleCount; ++i) eventWindow[i] = detector.at(i);
  dumpRow = noDump;
  eventTimeMs = nowMs;
  alertTriggerMs = nowMs;
  ++eventNumber;
  enterStage(Stage::warning, nowMs);
}

bool sendBleText(const char* message) {
  const size_t length = strlen(message);
  return bleUart.write(reinterpret_cast<const uint8_t*>(message), length) == length;
}

void serviceBleCommand(uint32_t nowMs) {
  if (!bleReady) return;
  if (!Bluefruit.connected()) {
    if (collecting()) enterStage(Stage::normal, nowMs);
    stageAnnounced = false;
    normalMessage = normalStageMessage;
    bleUart.flush();
    return;
  }
  const int command = bleUart.read();
  switch (command) {
    case '?':
      sendBleText("PONG");
      break;
    case '2':
      if (stage == Stage::fall && nowMs - stageStartedMs < fallWatchDurationMs) {
        alertTriggerMs = nowMs;
        enterStage(Stage::warning, nowMs);
      } else {
        sendBleText("NEED STAGE 1");
      }
      break;
    case '3':
      alertTriggerMs = nowMs;
      enterStage(Stage::alert, nowMs);
      break;
    case 'x':
      if (stage == Stage::warning && nowMs - stageStartedMs < warningDurationMs) {
        enterStage(Stage::normal, nowMs);
      }
      break;
    case 'r': {
      const bool stoppedCollection = collecting();
      enterStage(Stage::normal, nowMs);
      if (stoppedCollection) normalMessage = "STOPPED";
      break;
    }
    case 's':
    case 'n':
      if (!imuReady) {
        sendBleText("IMU ERROR");
      } else {
        requestedCollection = command == 's' ? Stage::collectSeizure : Stage::collectNormal;
        enterStage(Stage::readyForCollect, nowMs);
      }
      break;
  }
}

void advanceStage(uint32_t nowMs) {
  const uint32_t elapsed = nowMs - stageStartedMs;
  if (stage == Stage::fall && elapsed >= fallWatchDurationMs) {
    enterStage(Stage::normal, nowMs);
  } else if (stage == Stage::warning && elapsed >= warningDurationMs) {
    enterStage(Stage::alert, nowMs);
  } else if (stage == Stage::readyForCollect && elapsed >= readyDurationMs) {
    enterStage(requestedCollection, nowMs);
  } else if ((stage == Stage::collectSeizure && elapsed >= seizureCollectionMs) ||
             (stage == Stage::collectNormal && elapsed >= normalCollectionMs)) {
    enterStage(Stage::normal, nowMs);
    normalMessage = "DONE";
    usbCollectionEnd = "C,done";
  }
}

void setStatusLeds(bool red, bool blue, bool green) {
  digitalWrite(LED_RED, red ? LOW : HIGH);
  digitalWrite(LED_BLUE, blue ? LOW : HIGH);
  digitalWrite(LED_GREEN, green ? LOW : HIGH);
}

void updateLeds(uint32_t nowMs) {
  const bool blink = (nowMs / 250) % 2;
  const bool sensorFault = !imuReady || invalidSamples >= sampleRateHz;
  if (collecting()) {
    setStatusLeds(stage == Stage::collectSeizure, stage == Stage::readyForCollect,
                  stage == Stage::collectNormal);
  } else {
    setStatusLeds(stage == Stage::alert || (stage == Stage::warning && blink),
                  sensorFault && blink, stage == Stage::normal && buzzerActive);
  }
}

void serviceNotification(uint32_t nowMs) {
  if (!bleReady || !Bluefruit.connected() || !bleUart.notifyEnabled()) {
    stageAnnounced = false;
    dropPending = false;
    return;
  }
  if ((stageAnnounced && !dropPending) || nowMs - lastNotifyAttemptMs < notificationRetryMs) return;
  lastNotifyAttemptMs = nowMs;
  char message[21];
  if (stageAnnounced || stage == Stage::fall) {
    snprintf(message, sizeof(message), "DROP t=%lums", static_cast<unsigned long>(lastDropMs));
    if (sendBleText(message)) {
      stageAnnounced = true;
      dropPending = false;
    }
    return;
  }
  switch (stage) {
    case Stage::warning:
      snprintf(message, sizeof(message), "WARNING %lu",
               static_cast<unsigned long>(warningDurationMs - (nowMs - stageStartedMs)));
      stageAnnounced = sendBleText(message);
      break;
    case Stage::alert:
      snprintf(message, sizeof(message), "ALERT t=%lums", static_cast<unsigned long>(alertTriggerMs));
      stageAnnounced = sendBleText(message);
      break;
    case Stage::normal:
      stageAnnounced = sendBleText(normalMessage);
      if (stageAnnounced) normalMessage = normalStageMessage;
      break;
    default: {
      const uint32_t duration = stage == Stage::readyForCollect ? readyDurationMs :
          stage == Stage::collectSeizure ? seizureCollectionMs : normalCollectionMs;
      snprintf(message, sizeof(message), "STAGE %u %lu", static_cast<unsigned>(stage),
               static_cast<unsigned long>(duration / 1000));
      stageAnnounced = sendBleText(message);
      break;
    }
  }
}

void streamBleSample(uint32_t nowMs, const MotionSample& sample, ReadResult result) {
  if (!stageAnnounced || (stage != Stage::collectSeizure && stage != Stage::collectNormal)) return;
  // One 20-byte notification. Bits 2–4 store the stage number minus one.
  const uint8_t quality = result == ReadResult::valid ? 0 : result == ReadResult::failed ? 1 : 2;
  uint8_t packet[20] = {
      static_cast<uint8_t>(0x80 | ((static_cast<uint8_t>(stage) - 1) << 2) | quality),
      0,  // Detector events are paused during collection.
      static_cast<uint8_t>(sampleIndex), static_cast<uint8_t>(sampleIndex >> 8),
  };
  for (size_t i = 0; i < 4; ++i) packet[4 + i] = static_cast<uint8_t>(nowMs >> (8 * i));
  if (result != ReadResult::failed) {
    for (size_t axis = 0; axis < 3; ++axis) {
      const auto accel = static_cast<uint16_t>(sample.accel[axis]);
      const auto gyro = static_cast<uint16_t>(sample.gyro[axis]);
      packet[8 + 2 * axis] = static_cast<uint8_t>(accel);
      packet[9 + 2 * axis] = static_cast<uint8_t>(accel >> 8);
      packet[14 + 2 * axis] = static_cast<uint8_t>(gyro);
      packet[15 + 2 * axis] = static_cast<uint8_t>(gyro >> 8);
    }
  }
  bleUart.write(packet, sizeof(packet));
}

void serviceSerial() {
  if (!Serial) {
    dumpRow = noDump;
    streamImu = false;
    watchCollectionUsb = false;
    usbCollectionEnd = nullptr;
    return;
  }
  if (Serial.availableForWrite() < 128) return;
  if (watchCollectionUsb) {
    if (Serial.read() == 'q') {
      watchCollectionUsb = false;
      usbCollectionEnd = nullptr;
      return;
    }
    if (usbCollectionEnd) {
      Serial.println(usbCollectionEnd);
      usbCollectionEnd = nullptr;
      return;
    }
    if (collecting() && !usbStageAnnounced) {
      if (stage == Stage::readyForCollect) {
        Serial.println(requestedCollection == Stage::collectSeizure ? "C,ready,seizure" : "C,ready,normal");
      } else {
        Serial.println(stage == Stage::collectSeizure ? "C,start,seizure" : "C,start,normal");
      }
      usbStageAnnounced = true;
    }
    return;
  }
  if (streamImu) {
    if (Serial.read() == 'q') streamImu = false;
    return;
  }
  if (dumpRow == noDump && lastSerialEvent != eventNumber) {
    char message[64];
    snprintf(message, sizeof(message), "ALERT event=%lu,trigger_ms=%lu\n",
             static_cast<unsigned long>(eventNumber),
             static_cast<unsigned long>(eventTimeMs));
    Serial.print(message);
    lastSerialEvent = eventNumber;
    return;
  }
  const int command = dumpRow == noDump ? Serial.read() : -1;
  if (command == 'w') {
    Serial.println(imuReady ? "IMU COLLECTION 1" : "IMU init failed");
    watchCollectionUsb = imuReady;
    usbStageAnnounced = false;
    usbCollectionEnd = nullptr;
    return;
  }
  if (command == 'l') {
    Serial.println(imuReady ? "IMU STREAM 1" : "IMU init failed");
    streamImu = imuReady;
    return;
  }
  if (command == 's') {
    Serial.print(imuReady ? "IMU OK" : "IMU init failed");
    Serial.print(bleReady ? ", BLE started" : ", BLE start failed");
    Serial.print(Bluefruit.connected() ? ", connected" : ", disconnected");
    Serial.print(Bluefruit.connected() && bleUart.notifyEnabled() ? ", subscribed" : ", no subscription");
    Serial.print(", I2C errors=");
    Serial.print(failedReads);
    Serial.print(", clipped=");
    Serial.println(clippedReads);
  }
  if (command == 'm') {
    const MotionFeatures& motion = detector.features();
    Serial.print("samples=");
    Serial.print(validSamples);
    Serial.print(", accel_g=");
    Serial.print(motion.accelRms, 2);
    Serial.print(", gyro_dps=");
    Serial.print(motion.gyroRms, 1);
    Serial.print(", jerk_g_per_s=");
    Serial.print(motion.jerkRms, 1);
    Serial.print(", correlation=");
    Serial.print(motion.correlation, 2);
    Serial.print(", drops=");
    Serial.print(dropCount);
    if (dropCount > 0) {
      Serial.print(", last_drop_ms=");
      Serial.print(lastDropMs);
    }
    Serial.println();
  }
  if (command == 't') {
    const char message[] = "TEST ALERT";
    if (Bluefruit.connected() && bleUart.notifyEnabled() &&
        bleUart.write(reinterpret_cast<const uint8_t*>(message), sizeof(message) - 1)) {
      Serial.println("BLE test sent");
    } else {
      Serial.println("BLE test pending: connect and enable TX notifications");
    }
  }
  if (command == 'd') dumpRow = 0;
  if (command == 'b' && stage == Stage::normal) startBeep(buzzerDurationMs);
  if (command == 'v') Serial.println(startVoice() ? "Voice test started" : "Voice PWM busy");
  if (dumpRow == noDump) return;
  if (eventNumber == 0) {
    Serial.println("No recorded event");
    dumpRow = noDump;
    return;
  }
  if (dumpRow == 0) {
    char header[64];
    snprintf(header, sizeof(header), "event=%lu,trigger_ms=%lu\n",
             static_cast<unsigned long>(eventNumber),
             static_cast<unsigned long>(eventTimeMs));
    Serial.print(header);
    Serial.println("offset_ms,ax,ay,az,gx,gy,gz");
  } else {
    const MotionSample& sample = eventWindow[dumpRow - 1];
    const int offsetMs = (static_cast<int>(dumpRow) - static_cast<int>(eventSampleCount)) *
                         static_cast<int>(samplePeriodUs / 1000);
    char line[64];
    snprintf(line, sizeof(line), "%d,%d,%d,%d,%d,%d,%d\n", offsetMs,
             sample.accel[0], sample.accel[1], sample.accel[2],
             sample.gyro[0], sample.gyro[1], sample.gyro[2]);
    Serial.print(line);
  }
  if (++dumpRow > eventSampleCount) dumpRow = noDump;
}

void streamSample(uint32_t nowMs, const MotionSample& sample, ReadResult result) {
  if (Serial.availableForWrite() < 96) return;
  const char* quality = result == ReadResult::valid ? "ok" : "clipped";
  char line[96];
  if (result == ReadResult::failed) {
    snprintf(line, sizeof(line), "I,%lu,%lu,i2c_error,,,,,,,%lu\n",
             static_cast<unsigned long>(sampleIndex), static_cast<unsigned long>(nowMs),
             static_cast<unsigned long>(eventNumber));
  } else {
    snprintf(line, sizeof(line), "I,%lu,%lu,%s,%d,%d,%d,%d,%d,%d,%lu\n",
             static_cast<unsigned long>(sampleIndex), static_cast<unsigned long>(nowMs), quality,
             sample.accel[0], sample.accel[1], sample.accel[2],
             sample.gyro[0], sample.gyro[1], sample.gyro[2],
             static_cast<unsigned long>(eventNumber));
  }
  Serial.print(line);
}
}  // namespace

void setup() {
  Serial.begin(115200);
  pinMode(LED_RED, OUTPUT);
  pinMode(LED_BLUE, OUTPUT);
  pinMode(LED_GREEN, OUTPUT);
  setStatusLeds(false, false, false);
  pinMode(buzzerPin, OUTPUT);
  digitalWrite(buzzerPin, LOW);
  bleReady = startBle();
  imuReady = startImu();
  nextSampleUs = micros();
}

void loop() {
  if (voicePlaying && nrf_pwm_event_check(NRF_PWM2, NRF_PWM_EVENT_STOPPED)) stopVoice();
  const uint32_t nowMs = millis();
  serviceBleCommand(nowMs);
  advanceStage(nowMs);
  if (collecting()) updateLeds(nowMs);
  serviceSerial();
  if (collecting()) serviceNotification(nowMs);
  const uint32_t nowUs = micros();
  if (imuReady && static_cast<int32_t>(nowUs - nextSampleUs) >= 0) {
    if (nowUs - nextSampleUs >= samplePeriodUs) {
      detector.resetWindow();
      dropDetector.reset();
      sampleIndex += (nowUs - nextSampleUs) / samplePeriodUs;
      nextSampleUs = nowUs;
    }
    nextSampleUs += samplePeriodUs;

    ++sampleIndex;
    MotionSample sample;
    const ReadResult result = readMotion(sample);
    const bool checkingForDrop = stage == Stage::normal || stage == Stage::fall;
    if (result == ReadResult::failed) {
      dropDetector.reset();
    } else if (checkingForDrop && dropDetector.add(sample.accel, nowMs)) {
      ++dropCount;
      lastDropMs = nowMs;
      dropPending = true;
      if (stage == Stage::normal) enterStage(Stage::fall, nowMs);
    }
    if (result == ReadResult::valid) {
      invalidSamples = 0;
      ++validSamples;
      if (checkingForDrop && detector.add(sample, stage == Stage::fall)) recordEvent(nowMs);
    } else {
      if (result == ReadResult::failed) {
        ++failedReads;
        if (invalidSamples < sampleRateHz) ++invalidSamples;
      } else {
        ++clippedReads;
        invalidSamples = 0;
      }
      detector.resetWindow();
    }
    const bool usbRecording = watchCollectionUsb && usbStageAnnounced &&
        (stage == Stage::collectSeizure || stage == Stage::collectNormal);
    if ((streamImu || usbRecording) && Serial) streamSample(nowMs, sample, result);
    if (!watchCollectionUsb) streamBleSample(nowMs, sample, result);
  }

  if (buzzerActive && stage != Stage::alert && millis() - buzzerStartedMs >= buzzerDurationMs) {
    stopBeep();
  }
  updateLeds(nowMs);
  serviceNotification(nowMs);
  delay(1);
}
