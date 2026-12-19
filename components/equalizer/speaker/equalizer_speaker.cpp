#include "equalizer_speaker.h"

#ifdef USE_ESP32

#include "esphome/core/log.h"

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstring>

namespace esphome::equalizer {

static const char *const TAG = "equalizer";

// Largest chunk processed per play() call; also the most audio that can sit in the pending buffer.
static constexpr uint32_t CHUNK_FRAMES = 512;
// Points on a log axis (20 Hz - 20 kHz) used to find the peak of the combined response.
static constexpr int RESPONSE_POINTS = 96;
// Peak/shelf bands closer to 0 dB than this are skipped entirely.
static constexpr float FLAT_GAIN_DB = 0.05f;

static const char *filter_type_name(FilterType type) {
  switch (type) {
    case FilterType::PEAK:
      return "peak";
    case FilterType::LOW_SHELF:
      return "low_shelf";
    case FilterType::HIGH_SHELF:
      return "high_shelf";
    case FilterType::HIGH_PASS:
      return "high_pass";
    case FilterType::LOW_PASS:
      return "low_pass";
  }
  return "unknown";
}

static bool uses_gain(FilterType type) {
  return type == FilterType::PEAK || type == FilterType::LOW_SHELF || type == FilterType::HIGH_SHELF;
}

void EqualizerSpeaker::setup() {
  RAMAllocator<uint8_t> allocator;  // PSRAM first, internal fallback
  this->work_capacity_ = CHUNK_FRAMES * MAX_CHANNELS * sizeof(int32_t);
  this->work_buffer_ = allocator.allocate(this->work_capacity_);
  if (this->work_buffer_ == nullptr) {
    ESP_LOGE(TAG, "Could not allocate %u byte work buffer", (unsigned) this->work_capacity_);
    this->mark_failed();
    return;
  }

  // Frames are neither added nor dropped here, so the output speaker's timing is ours.
  this->output_speaker_->add_audio_output_callback(
      [this](uint32_t new_frames, int64_t write_timestamp) { this->audio_output_callback_(new_frames, write_timestamp); });

  LockGuard lock(this->filters_lock_);
  this->rebuild_filters_();
}

void EqualizerSpeaker::dump_config() {
  ESP_LOGCONFIG(TAG,
                "Equalizer speaker:\n"
                "  Enabled: %s\n"
                "  Pre-gain: %.1f dB",
                YESNO(this->enabled_), this->pre_gain_db_);
  for (uint8_t i = 0; i < this->num_bands_; i++) {
    const BandConfig &b = this->bands_[i];
    ESP_LOGCONFIG(TAG, "  Band %u: %s %.0f Hz, Q %.2f, %.1f dB", i, filter_type_name(b.type), b.frequency, b.q,
                  b.gain_db);
  }
}

void EqualizerSpeaker::add_band(FilterType type, float frequency, float q, float gain_db) {
  if (this->num_bands_ >= MAX_BANDS)
    return;
  BandConfig &b = this->bands_[this->num_bands_++];
  b.type = type;
  b.frequency = frequency;
  b.q = q;
  b.gain_db = gain_db;
}

void EqualizerSpeaker::set_band_gain(uint8_t band, float gain_db) {
  if (band >= this->num_bands_ || std::isnan(gain_db))
    return;
  LockGuard lock(this->filters_lock_);
  this->bands_[band].gain_db = std::clamp(gain_db, -24.0f, 24.0f);
  this->rebuild_filters_();
}

void EqualizerSpeaker::set_band_frequency(uint8_t band, float frequency) {
  if (band >= this->num_bands_ || std::isnan(frequency))
    return;
  LockGuard lock(this->filters_lock_);
  this->bands_[band].frequency = std::clamp(frequency, 0.0f, 20000.0f);
  this->rebuild_filters_();
}

void EqualizerSpeaker::set_band_q(uint8_t band, float q) {
  if (band >= this->num_bands_ || std::isnan(q))
    return;
  LockGuard lock(this->filters_lock_);
  this->bands_[band].q = std::clamp(q, 0.1f, 20.0f);
  this->rebuild_filters_();
}

void EqualizerSpeaker::set_enabled(bool enabled) {
  LockGuard lock(this->filters_lock_);
  this->enabled_ = enabled;
  this->rebuild_filters_();
}

// RBJ Audio EQ Cookbook, normalised so a0 == 1.
Biquad EqualizerSpeaker::design_(const BandConfig &band, float sample_rate) {
  const float w0 = 2.0f * static_cast<float>(M_PI) * band.frequency / sample_rate;
  const float cosw = cosf(w0);
  const float alpha = sinf(w0) / (2.0f * band.q);
  const float a = powf(10.0f, band.gain_db / 40.0f);
  const float sqrt_a2_alpha = 2.0f * sqrtf(a) * alpha;

  float b0, b1, b2, a0, a1, a2;
  switch (band.type) {
    case FilterType::PEAK:
      b0 = 1.0f + alpha * a;
      b1 = -2.0f * cosw;
      b2 = 1.0f - alpha * a;
      a0 = 1.0f + alpha / a;
      a1 = -2.0f * cosw;
      a2 = 1.0f - alpha / a;
      break;
    case FilterType::LOW_SHELF:
      b0 = a * ((a + 1.0f) - (a - 1.0f) * cosw + sqrt_a2_alpha);
      b1 = 2.0f * a * ((a - 1.0f) - (a + 1.0f) * cosw);
      b2 = a * ((a + 1.0f) - (a - 1.0f) * cosw - sqrt_a2_alpha);
      a0 = (a + 1.0f) + (a - 1.0f) * cosw + sqrt_a2_alpha;
      a1 = -2.0f * ((a - 1.0f) + (a + 1.0f) * cosw);
      a2 = (a + 1.0f) + (a - 1.0f) * cosw - sqrt_a2_alpha;
      break;
    case FilterType::HIGH_SHELF:
      b0 = a * ((a + 1.0f) + (a - 1.0f) * cosw + sqrt_a2_alpha);
      b1 = -2.0f * a * ((a - 1.0f) + (a + 1.0f) * cosw);
      b2 = a * ((a + 1.0f) + (a - 1.0f) * cosw - sqrt_a2_alpha);
      a0 = (a + 1.0f) - (a - 1.0f) * cosw + sqrt_a2_alpha;
      a1 = 2.0f * ((a - 1.0f) - (a + 1.0f) * cosw);
      a2 = (a + 1.0f) - (a - 1.0f) * cosw - sqrt_a2_alpha;
      break;
    case FilterType::HIGH_PASS:
      b0 = (1.0f + cosw) / 2.0f;
      b1 = -(1.0f + cosw);
      b2 = (1.0f + cosw) / 2.0f;
      a0 = 1.0f + alpha;
      a1 = -2.0f * cosw;
      a2 = 1.0f - alpha;
      break;
    case FilterType::LOW_PASS:
    default:
      b0 = (1.0f - cosw) / 2.0f;
      b1 = 1.0f - cosw;
      b2 = (1.0f - cosw) / 2.0f;
      a0 = 1.0f + alpha;
      a1 = -2.0f * cosw;
      a2 = 1.0f - alpha;
      break;
  }
  Biquad q;
  q.b0 = b0 / a0;
  q.b1 = b1 / a0;
  q.b2 = b2 / a0;
  q.a1 = a1 / a0;
  q.a2 = a2 / a0;
  return q;
}

// Caller holds filters_lock_.
void EqualizerSpeaker::rebuild_filters_() {
  FilterSet set;
  set.enabled = this->enabled_;
  set.num_bands = this->num_bands_;
  const float nyquist = this->sample_rate_ / 2.0f;
  for (uint8_t i = 0; i < this->num_bands_; i++) {
    const BandConfig &b = this->bands_[i];
    bool on = b.frequency > 0.0f && b.frequency < nyquist * 0.95f;
    if (uses_gain(b.type) && fabsf(b.gain_db) < FLAT_GAIN_DB)
      on = false;
    set.band_on[i] = on;
    if (on)
      set.stages[i] = design_(b, this->sample_rate_);
  }

  // Peak of the combined magnitude response, so boosts are paid for with pre-gain instead of clipping.
  float peak = 1.0f;
  if (set.enabled) {
    const float f_lo = 20.0f;
    const float f_hi = std::min(20000.0f, nyquist * 0.98f);
    for (int p = 0; p < RESPONSE_POINTS; p++) {
      const float f = f_lo * powf(f_hi / f_lo, static_cast<float>(p) / (RESPONSE_POINTS - 1));
      const float w = 2.0f * static_cast<float>(M_PI) * f / this->sample_rate_;
      const std::complex<float> z1 = std::polar(1.0f, -w);
      const std::complex<float> z2 = z1 * z1;
      float mag = 1.0f;
      for (uint8_t i = 0; i < set.num_bands; i++) {
        if (!set.band_on[i])
          continue;
        const Biquad &q = set.stages[i];
        const std::complex<float> num = q.b0 + q.b1 * z1 + q.b2 * z2;
        const std::complex<float> den = 1.0f + q.a1 * z1 + q.a2 * z2;
        mag *= std::abs(num) / std::abs(den);
      }
      peak = std::max(peak, mag);
    }
  }
  set.pre_gain = 1.0f / peak;
  this->pre_gain_db_ = -20.0f * log10f(peak);

  this->staged_ = set;
  this->filters_dirty_.store(true, std::memory_order_release);
}

// Audio thread, caller holds pending_lock_.
void EqualizerSpeaker::apply_pending_filters_() {
  if (!this->filters_dirty_.load(std::memory_order_acquire))
    return;
  if (!this->filters_lock_.try_lock())
    return;  // main loop is mid-update; pick it up on the next chunk
  const FilterSet next = this->staged_;
  this->filters_dirty_.store(false, std::memory_order_relaxed);
  this->filters_lock_.unlock();

  // A band that switches on starts from silence; bands that only change coefficients keep their state.
  for (uint8_t i = 0; i < MAX_BANDS; i++) {
    if (next.band_on[i] && !this->active_.band_on[i]) {
      for (uint8_t c = 0; c < MAX_CHANNELS; c++) {
        this->z1_[i][c] = 0.0f;
        this->z2_[i][c] = 0.0f;
      }
    }
  }
  if (next.enabled && !this->active_.enabled)
    this->reset_state_();
  this->active_ = next;
}

void EqualizerSpeaker::reset_state_() {
  memset(this->z1_, 0, sizeof(this->z1_));
  memset(this->z2_, 0, sizeof(this->z2_));
}

void EqualizerSpeaker::process_(const uint8_t *in, uint8_t *out, uint32_t frames) {
  const uint8_t bits = this->audio_stream_info_.get_bits_per_sample();
  const uint8_t channels = std::min<uint8_t>(this->audio_stream_info_.get_channels(), MAX_CHANNELS);
  const size_t bytes = this->audio_stream_info_.frames_to_bytes(frames);

  if (!this->active_.enabled || (bits != 16 && bits != 32) ||
      this->audio_stream_info_.get_channels() > MAX_CHANNELS) {
    memcpy(out, in, bytes);
    return;
  }

  const FilterSet &set = this->active_;
  const uint32_t samples = frames * channels;
  for (uint32_t s = 0; s < samples; s++) {
    const uint8_t c = s % channels;
    float x;
    if (bits == 16) {
      int16_t v;
      memcpy(&v, in + s * 2, 2);
      x = static_cast<float>(v) * (1.0f / 32768.0f);
    } else {
      int32_t v;
      memcpy(&v, in + s * 4, 4);
      x = static_cast<float>(v) * (1.0f / 2147483648.0f);
    }
    x *= set.pre_gain;

    for (uint8_t i = 0; i < set.num_bands; i++) {
      if (!set.band_on[i])
        continue;
      const Biquad &q = set.stages[i];
      float &z1 = this->z1_[i][c];
      float &z2 = this->z2_[i][c];
      const float y = q.b0 * x + z1;  // transposed direct form II
      z1 = q.b1 * x - q.a1 * y + z2;
      z2 = q.b2 * x - q.a2 * y;
      x = y;
    }

    if (bits == 16) {
      const float scaled = x * 32768.0f;
      const int16_t v = scaled >= 32767.0f    ? INT16_MAX
                        : scaled <= -32768.0f ? INT16_MIN
                                              : static_cast<int16_t>(lrintf(scaled));
      memcpy(out + s * 2, &v, 2);
    } else {
      const float scaled = x * 2147483648.0f;
      const int32_t v = scaled >= 2147483648.0f  ? INT32_MAX
                        : scaled <= -2147483648.0f ? INT32_MIN
                                                   : static_cast<int32_t>(scaled);
      memcpy(out + s * 4, &v, 4);
    }
  }
}

void EqualizerSpeaker::configure_stream_() {
  this->output_speaker_->set_audio_stream_info(this->audio_stream_info_);
  const float rate = static_cast<float>(this->audio_stream_info_.get_sample_rate());
  if (rate > 0.0f && rate != this->sample_rate_) {
    LockGuard lock(this->filters_lock_);
    this->sample_rate_ = rate;
    this->rebuild_filters_();
  }
  this->configured_info_ = this->audio_stream_info_;
  this->stream_configured_ = true;
}

// Caller holds pending_lock_.
size_t EqualizerSpeaker::flush_pending_(TickType_t ticks_to_wait) {
  if (this->pending_len_ == 0)
    return 0;
  const size_t written =
      this->output_speaker_->play(this->work_buffer_ + this->pending_start_, this->pending_len_, ticks_to_wait);
  this->pending_start_ += written;
  this->pending_len_ -= written;
  return written;
}

void EqualizerSpeaker::mirror_output_state_() {
  // The mixer only looks at is_running() / is_stopped(); an unfinished tail keeps us out of STOPPED.
  if (this->output_speaker_->is_running()) {
    this->state_ = speaker::STATE_RUNNING;
  } else if (this->output_speaker_->is_stopped()) {
    this->state_ = this->finish_requested_.load(std::memory_order_relaxed) ? speaker::STATE_STOPPING
                                                                          : speaker::STATE_STOPPED;
  } else {
    this->state_ = speaker::STATE_STARTING;
  }
}

size_t EqualizerSpeaker::play(const uint8_t *data, size_t length, TickType_t ticks_to_wait) {
  if (this->is_failed())
    return 0;

  LockGuard lock(this->pending_lock_);
  if (!this->stream_configured_ || !(this->configured_info_ == this->audio_stream_info_))
    this->configure_stream_();
  this->apply_pending_filters_();

  if (this->pending_len_ > 0) {
    this->flush_pending_(ticks_to_wait);
    if (this->pending_len_ > 0) {
      this->mirror_output_state_();
      return 0;
    }
    ticks_to_wait = 0;
  }

  const size_t frame_bytes = this->audio_stream_info_.frames_to_bytes(1);
  if (frame_bytes == 0)
    return 0;
  const uint32_t frames = std::min<size_t>(length, this->work_capacity_) / frame_bytes;
  if (frames == 0)
    return 0;

  this->process_(data, this->work_buffer_, frames);
  const size_t bytes = frames * frame_bytes;
  const size_t written = this->output_speaker_->play(this->work_buffer_, bytes, ticks_to_wait);
  this->pending_start_ = written;
  this->pending_len_ = bytes - written;

  this->mirror_output_state_();
  return bytes;
}

void EqualizerSpeaker::start() {
  if (this->is_failed())
    return;
  {
    LockGuard lock(this->pending_lock_);
    this->pending_len_ = 0;
    this->finish_requested_.store(false, std::memory_order_relaxed);
    this->configure_stream_();
    this->apply_pending_filters_();
    this->reset_state_();
  }
  this->output_speaker_->start();
  this->state_ = speaker::STATE_STARTING;
}

void EqualizerSpeaker::stop() {
  {
    LockGuard lock(this->pending_lock_);
    this->pending_len_ = 0;
    this->finish_requested_.store(false, std::memory_order_relaxed);
  }
  this->output_speaker_->stop();
  this->mirror_output_state_();
}

void EqualizerSpeaker::finish() {
  LockGuard lock(this->pending_lock_);
  if (this->pending_len_ == 0) {
    this->output_speaker_->finish();
  } else {
    // loop() hands the tail to the output speaker first, then finishes it.
    this->finish_requested_.store(true, std::memory_order_relaxed);
    this->state_ = speaker::STATE_STOPPING;
  }
}

bool EqualizerSpeaker::has_buffered_data() const {
  return this->pending_len_ > 0 || this->output_speaker_->has_buffered_data();
}

void EqualizerSpeaker::loop() {
  // The tail has to go out even if no further play() or finish() arrives: the mixer only finishes its output once
  // every frame it handed over has been reported as played, so a withheld tail would stall the whole chain.
  if (this->pending_lock_.try_lock()) {
    const bool finishing = this->finish_requested_.load(std::memory_order_relaxed);
    // play() restarts a stopped output, so outside of a finish only feed one that is already active.
    if (this->pending_len_ > 0 && (finishing || !this->output_speaker_->is_stopped()))
      this->flush_pending_(0);
    if (finishing && this->pending_len_ == 0) {
      this->finish_requested_.store(false, std::memory_order_relaxed);
      this->output_speaker_->finish();
    }
    this->pending_lock_.unlock();
  }
  this->mirror_output_state_();
}

}  // namespace esphome::equalizer

#endif
