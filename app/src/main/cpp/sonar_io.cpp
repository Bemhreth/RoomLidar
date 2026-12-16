// SPDX-License-Identifier: Apache-2.0
#include "sonar_io.h"
#include "log.h"

aaudio_data_callback_result_t SonarIo::onPlay(AAudioStream*, void* self, void* data, int32_t n) {
  auto* s = static_cast<SonarIo*>(self);
  auto* out = static_cast<float*>(data);
  const auto& c = s->dsp_.chirp();
  for (int i = 0; i < n; i++) {
    out[i] = s->playPos_ < int(c.size()) ? c[s->playPos_] : 0.f;
    if (++s->playPos_ >= SonarDsp::kPeriod) s->playPos_ = 0;
  }
  return AAUDIO_CALLBACK_RESULT_CONTINUE;
}
aaudio_data_callback_result_t SonarIo::onRecord(AAudioStream*, void* self, void* data, int32_t n) {
  auto* s = static_cast<SonarIo*>(self);
  auto* in = static_cast<const float*>(data);
  uint32_t w = s->written_.load(std::memory_order_relaxed);
  for (int i = 0; i < n; i++) s->ring_[(w + i) & (kRing - 1)] = in[i];
  s->written_.store(w + n, std::memory_order_release);
  return AAUDIO_CALLBACK_RESULT_CONTINUE;
}
void SonarIo::onError(AAudioStream*, void* self, aaudio_result_t) {
  static_cast<SonarIo*>(self)->failed_ = true;  // e.g. headphones were plugged in
}

bool SonarIo::start() {
  stop();
  failed_ = false;
  written_ = 0;
  read_ = 0;
  playPos_ = 0;
  auto open = [&](bool input, AAudioStream** stream) {
    AAudioStreamBuilder* b = nullptr;
    if (AAudio_createStreamBuilder(&b) != AAUDIO_OK) return false;
    AAudioStreamBuilder_setDirection(b, input ? AAUDIO_DIRECTION_INPUT : AAUDIO_DIRECTION_OUTPUT);
    AAudioStreamBuilder_setSampleRate(b, SonarDsp::kRate);
    AAudioStreamBuilder_setChannelCount(b, 1);
    AAudioStreamBuilder_setFormat(b, AAUDIO_FORMAT_PCM_FLOAT);
    AAudioStreamBuilder_setPerformanceMode(b, AAUDIO_PERFORMANCE_MODE_LOW_LATENCY);
    // Ask for raw sound: noise and echo cancelling would remove what we listen for.
    if (input) AAudioStreamBuilder_setInputPreset(b, AAUDIO_INPUT_PRESET_UNPROCESSED);
    AAudioStreamBuilder_setDataCallback(b, input ? onRecord : onPlay, this);
    AAudioStreamBuilder_setErrorCallback(b, onError, this);
    aaudio_result_t r = AAudioStreamBuilder_openStream(b, stream);
    AAudioStreamBuilder_delete(b);
    if (r != AAUDIO_OK) { LOGE("audio open: %s", AAudio_convertResultToText(r)); *stream = nullptr; return false; }
    return AAudioStream_requestStart(*stream) == AAUDIO_OK;
  };
  if (open(true, &in_) && open(false, &out_)) return true;
  stop();
  return false;
}

void SonarIo::stop() {
  for (AAudioStream** s : {&out_, &in_})
    if (*s) {
      AAudioStream_requestStop(*s);
      AAudioStream_close(*s);
      *s = nullptr;
    }
}

bool SonarIo::poll(float* metres, float* loudness) {
  constexpr uint32_t need = SonarDsp::kPeriod + SonarDsp::kTail;
  uint32_t w = written_.load(std::memory_order_acquire);
  if (w - read_ < need) return false;
  if (w - read_ > 2 * need) read_ = w - need;  // fell behind: use the newest sound
  std::vector<float> x(need);
  for (uint32_t i = 0; i < need; i++) x[i] = ring_[(read_ + i) & (kRing - 1)];
  read_ += SonarDsp::kPeriod;
  *metres = dsp_.analyse(x.data(), loudness);
  return true;
}
