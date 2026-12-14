#include "VoicePlayback.h"

#include <Arduino.h>
#include <hal/nrf_pwm.h>

#include "VoiceClip.h"

namespace {
constexpr uint32_t voicePwmOwner = 0x566f6963;
alignas(4) uint16_t voiceDuty[sizeof(voiceClip)];
bool voicePlaying = false;
}  // namespace

void stopVoice(uint8_t buzzerPin) {
  if (!voicePlaying) return;
  nrf_pwm_task_trigger(NRF_PWM2, NRF_PWM_TASK_STOP);
  nrf_pwm_disable(NRF_PWM2);
  NRF_PWM2->PSEL.OUT[0] = NRF_PWM_PIN_NOT_CONNECTED;
  HwPWM2.releaseOwnership(voicePwmOwner);
  digitalWrite(buzzerPin, LOW);
  voicePlaying = false;
}

bool startVoice(uint8_t buzzerPin) {
  stopVoice(buzzerPin);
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

void serviceVoice(uint8_t buzzerPin) {
  if (voicePlaying && nrf_pwm_event_check(NRF_PWM2, NRF_PWM_EVENT_STOPPED)) {
    stopVoice(buzzerPin);
  }
}
