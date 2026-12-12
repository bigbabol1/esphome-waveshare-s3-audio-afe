#include "esp_afe_microphone.h"

#ifdef USE_ESP32

#include "esphome/core/helpers.h"
#include "esphome/core/log.h"

#include <cmath>
#include <cstdlib>
#include <cstring>
#include <span>

#include <esp_heap_caps.h>
#ifdef USE_ESP_AFE_DEBUG_TAP
#include <lwip/sockets.h>
#endif

#include "esp_afe_sr_models.h"

namespace esphome::esp_afe {

static const char *const TAG = "esp_afe";

static constexpr uint32_t SAMPLE_RATE = 16000;
static constexpr size_t SOURCE_FRAME_BYTES = SOURCE_SLOTS * sizeof(int16_t);  // one 32-bit stereo frame
static constexpr uint32_t INPUT_RING_MS = 320;  // ~10 AFE chunks of headroom between I2S and feed()
static constexpr uint32_t FEED_STACK = 8192;
static constexpr uint32_t FETCH_STACK = 8192;
static constexpr uint32_t LEVEL_WINDOW_SAMPLES = SAMPLE_RATE;  // per-channel level window: 1 s
static constexpr float LEVEL_FLOOR_DBFS = -96.0f;

static float to_dbfs(double sum_sq, uint32_t samples) {
  if (samples == 0)
    return LEVEL_FLOOR_DBFS;
  const double mean = sum_sq / samples / (32768.0 * 32768.0);
  if (mean <= 0.0)
    return LEVEL_FLOOR_DBFS;
  return std::max(LEVEL_FLOOR_DBFS, static_cast<float>(10.0 * std::log10(mean)));
}

void ESPAFEMicrophone::setup() {
  this->audio_stream_info_ = audio::AudioStreamInfo(16, 1, SAMPLE_RATE);

  afe_config_t *config = afe_config_init(this->input_format_.c_str(), nullptr, AFE_TYPE_SR,
                                         static_cast<afe_mode_t>(this->afe_mode_));
  if (config == nullptr) {
    ESP_LOGE(TAG, "afe_config_init(\"%s\") failed", this->input_format_.c_str());
    this->mark_failed();
    return;
  }

  config->aec_init = this->want_aec_;
  config->se_init = this->want_se_;
  config->ns_init = this->want_ns_;
  config->afe_ns_mode = AFE_NS_MODE_WEBRTC;
  config->vad_init = false;      // micro_wake_word has its own VAD; Assist does end-of-speech on HA
  config->wakenet_init = false;  // wake word stays with micro_wake_word
  config->agc_init = this->want_agc_;
  config->agc_mode = AFE_AGC_MODE_WEBRTC;
  config->agc_target_level_dbfs = this->agc_target_level_;
  config->agc_compression_gain_db = this->agc_compression_gain_;
  config->afe_linear_gain = this->linear_gain_;
  config->memory_alloc_mode = AFE_MEMORY_ALLOC_MORE_PSRAM;
  config->afe_perferred_core = this->task_core_;
  config->afe_perferred_priority = this->task_priority_;

  // Resolves conflicts, e.g. NS is dropped when two mics run through BSS.
  config = afe_config_check(config);

  this->have_aec_ = config->aec_init;
  this->have_se_ = config->se_init;
  this->have_ns_ = config->ns_init;
  this->have_agc_ = config->agc_init;
  // After the check, the requested state follows what was actually created.
  this->want_aec_ = config->aec_init;
  this->want_se_ = config->se_init;
  this->want_ns_ = config->ns_init;
  this->want_agc_ = config->agc_init;

  this->afe_handle_ = esp_afe_handle_from_config(config);
  if (this->afe_handle_ == nullptr) {
    ESP_LOGE(TAG, "No AFE implementation for this configuration");
    afe_config_free(config);
    this->mark_failed();
    return;
  }
  this->afe_data_ = this->afe_handle_->create_from_config(config);
  afe_config_free(config);
  if (this->afe_data_ == nullptr) {
    ESP_LOGE(TAG, "AFE create failed (out of memory?)");
    this->mark_failed();
    return;
  }

  const int feed_channels = this->afe_handle_->get_feed_channel_num(this->afe_data_);
  if (feed_channels != static_cast<int>(SOURCE_SLOTS)) {
    ESP_LOGE(TAG, "AFE expects %d channels per frame, the source delivers %u", feed_channels,
             (unsigned) SOURCE_SLOTS);
    this->mark_failed();
    return;
  }
  this->feed_chunk_frames_ = this->afe_handle_->get_feed_chunksize(this->afe_data_);
  this->fetch_chunk_samples_ = this->afe_handle_->get_fetch_chunksize(this->afe_data_);
  this->publish_buffer_.resize(this->fetch_chunk_samples_);

  const size_t ring_bytes = (SAMPLE_RATE * INPUT_RING_MS / 1000) * SOURCE_FRAME_BYTES;
  this->input_ring_ = ring_buffer::RingBuffer::create(ring_bytes);
  if (!this->input_ring_) {
    ESP_LOGE(TAG, "Could not allocate the %u byte input ring buffer", (unsigned) ring_bytes);
    this->mark_failed();
    return;
  }

  this->source_->add_data_callback([this](const microphone::AudioCapture &capture) {
    const auto &info = capture.stream_info;
    if (info.get_bits_per_sample() != 32 || info.get_channels() != 2 || info.get_sample_rate() != SAMPLE_RATE) {
      this->bad_format_callbacks_.fetch_add(1, std::memory_order_relaxed);
      return;
    }
    const size_t written = this->input_ring_->write_without_replacement(capture.data.data(), capture.data.size(), 0);
    if (written < capture.data.size()) {
      this->ring_overflow_bytes_.fetch_add(capture.data.size() - written, std::memory_order_relaxed);
    }
  });

  // Feed and fetch run next to the AFE's own task; keep them off the Wi-Fi core's way at a priority
  // just below the AFE task so processing is never starved by its own consumers.
  const int helper_priority = std::max(1, this->task_priority_ - 1);
  // Stacks may live in PSRAM (internal RAM is what runs out first on a voice satellite); the TCBs stay
  // internal either way.
  if (!this->feed_task_.create(ESPAFEMicrophone::feed_task, "afe_feed", FEED_STACK, this, helper_priority,
                               this->task_stack_in_psram_, this->task_core_) ||
      !this->fetch_task_.create(ESPAFEMicrophone::fetch_task, "afe_fetch", FETCH_STACK, this, helper_priority,
                                this->task_stack_in_psram_, this->task_core_)) {
    ESP_LOGE(TAG, "Could not start the AFE tasks");
    this->mark_failed();
    return;
  }

  // Run the source from boot: the AEC needs to see playback to converge, and on boards where the
  // speaker is clocked by the microphone bus the clock has to run anyway.
  this->source_->start();
}

void ESPAFEMicrophone::start() {
  if (this->is_failed())
    return;
  this->listeners_++;
  if (this->state_ == microphone::STATE_STOPPED || this->state_ == microphone::STATE_STOPPING)
    this->state_ = microphone::STATE_STARTING;
}

void ESPAFEMicrophone::stop() {
  // Several microphone sources share this microphone (micro_wake_word keeps listening while a
  // voice_assistant run starts and stops). Each MicrophoneSource calls start()/stop() once per
  // capture, so only the last one to leave may stop delivery; stopping on the first stop() cut
  // micro_wake_word off after every Assist run. The AFE (and the source) keep running either way so
  // the echo canceller stays converged.
  int n = this->listeners_.load();
  while (n > 0 && !this->listeners_.compare_exchange_weak(n, n - 1)) {
  }
  if (n <= 1)
    this->state_ = microphone::STATE_STOPPED;
}

void ESPAFEMicrophone::loop() {
  if (this->state_ == microphone::STATE_STARTING) {
    if (this->source_->is_running()) {
      this->state_ = microphone::STATE_RUNNING;
    } else {
      this->source_->start();
    }
  }
}

void ESPAFEMicrophone::apply_runtime_switches_() {
  auto apply = [this](std::atomic<bool> &want, std::atomic<bool> &have, int (*enable)(esp_afe_sr_data_t *),
                      int (*disable)(esp_afe_sr_data_t *), const char *name) {
    const bool w = want.load();
    if (w == have.load() || enable == nullptr || disable == nullptr)
      return;
    const int ret = w ? enable(this->afe_data_) : disable(this->afe_data_);
    if (ret < 0) {
      ESP_LOGW(TAG, "Could not switch %s %s (it was not created at boot)", name, w ? "on" : "off");
      want = have.load();
      return;
    }
    have = (ret == 1);
    ESP_LOGI(TAG, "%s %s", name, have.load() ? "on" : "off");
  };
  apply(this->want_aec_, this->have_aec_, this->afe_handle_->enable_aec, this->afe_handle_->disable_aec, "AEC");
  apply(this->want_se_, this->have_se_, this->afe_handle_->enable_se, this->afe_handle_->disable_se, "SE (BSS)");
  apply(this->want_ns_, this->have_ns_, this->afe_handle_->enable_ns, this->afe_handle_->disable_ns, "NS");
  apply(this->want_agc_, this->have_agc_, this->afe_handle_->enable_agc, this->afe_handle_->disable_agc, "AGC");
}

void ESPAFEMicrophone::account_input_levels_(const int16_t *frames, size_t frame_count) {
  for (size_t i = 0; i < frame_count; ++i) {
    for (size_t slot = 0; slot < SOURCE_SLOTS; ++slot) {
      const int32_t s = frames[i * SOURCE_SLOTS + slot];
      this->in_sum_sq_[slot] += static_cast<double>(s * s);
      const int32_t a = std::abs(s);
      if (a > this->in_peak_[slot])
        this->in_peak_[slot] = a;
    }
  }
  this->in_samples_ += frame_count;
  if (this->in_samples_ < LEVEL_WINDOW_SAMPLES)
    return;

  std::array<float, SOURCE_SLOTS> levels;
  for (size_t slot = 0; slot < SOURCE_SLOTS; ++slot)
    levels[slot] = to_dbfs(this->in_sum_sq_[slot], this->in_samples_);
  portENTER_CRITICAL(&this->level_lock_);
  this->in_level_dbfs_ = levels;
  this->in_peak_report_ = this->in_peak_;
  this->in_level_ready_ = true;
  portEXIT_CRITICAL(&this->level_lock_);
  this->in_sum_sq_.fill(0);
  this->in_peak_.fill(0);
  this->in_samples_ = 0;
}

#ifdef USE_ESP_AFE_DEBUG_TAP
// Tap packet: 1 byte kind ('R' raw 4-slot frames, 'O' processed mono), 3 bytes zero, 4 bytes
// little-endian sequence number per kind, then up to TAP_PAYLOAD bytes of int16 audio.
static constexpr size_t TAP_PAYLOAD = 1024;

void ESPAFEMicrophone::tap_send_(uint8_t kind, const uint8_t *data, size_t bytes) {
  int sock = this->tap_sock_.load();
  if (sock < 0) {
    int fresh = lwip_socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (fresh < 0)
      return;
    int expected = -1;
    if (this->tap_sock_.compare_exchange_strong(expected, fresh)) {
      sock = fresh;
    } else {
      lwip_close(fresh);
      sock = expected;
    }
  }
  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_port = htons(this->tap_port_);
  if (inet_aton(this->tap_host_.c_str(), &addr.sin_addr) == 0)
    return;
  std::atomic<uint32_t> &seq = kind == 'R' ? this->tap_seq_raw_ : this->tap_seq_out_;
  uint8_t packet[8 + TAP_PAYLOAD];
  for (size_t off = 0; off < bytes; off += TAP_PAYLOAD) {
    const size_t n = std::min(TAP_PAYLOAD, bytes - off);
    const uint32_t s = seq.fetch_add(1, std::memory_order_relaxed);
    packet[0] = kind;
    packet[1] = packet[2] = packet[3] = 0;
    packet[4] = s & 0xFF;
    packet[5] = (s >> 8) & 0xFF;
    packet[6] = (s >> 16) & 0xFF;
    packet[7] = (s >> 24) & 0xFF;
    std::memcpy(packet + 8, data + off, n);
    if (lwip_sendto(sock, packet, 8 + n, MSG_DONTWAIT, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) < 0)
      this->tap_dropped_.fetch_add(1, std::memory_order_relaxed);
  }
}
#endif

void ESPAFEMicrophone::feed_task(void *params) {
  auto *self = static_cast<ESPAFEMicrophone *>(params);
  const size_t chunk_bytes = self->feed_chunk_frames_ * SOURCE_FRAME_BYTES;
  // 8 KB staging buffer: feed() copies it into the AFE's own buffers, so PSRAM is fast enough and
  // spares internal RAM. Fall back to internal RAM on boards without PSRAM.
  auto *chunk = static_cast<int16_t *>(heap_caps_malloc(chunk_bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
  if (chunk == nullptr)
    chunk = static_cast<int16_t *>(heap_caps_malloc(chunk_bytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
  if (chunk == nullptr) {
    ESP_LOGE(TAG, "feed: out of memory");
    vTaskDelete(nullptr);
    return;
  }
  size_t filled = 0;
  while (true) {
    self->apply_runtime_switches_();
    filled += self->input_ring_->read(reinterpret_cast<uint8_t *>(chunk) + filled, chunk_bytes - filled,
                                      pdMS_TO_TICKS(100));
    if (filled < chunk_bytes)
      continue;
    filled = 0;
    self->account_input_levels_(chunk, self->feed_chunk_frames_);
#ifdef USE_ESP_AFE_DEBUG_TAP
    if (self->tap_enabled_)
      self->tap_send_('R', reinterpret_cast<const uint8_t *>(chunk), chunk_bytes);
#endif
    self->afe_handle_->feed(self->afe_data_, chunk);
  }
}

void ESPAFEMicrophone::fetch_task(void *params) {
  auto *self = static_cast<ESPAFEMicrophone *>(params);
  while (true) {
    afe_fetch_result_t *res = self->afe_handle_->fetch_with_delay(self->afe_data_, pdMS_TO_TICKS(200));
    if (res == nullptr || res->ret_value == ESP_FAIL || res->data == nullptr || res->data_size <= 0) {
      // Timeout (source stopped) or no output yet.
      continue;
    }
    const size_t samples = std::min<size_t>(res->data_size / sizeof(int16_t), self->publish_buffer_.size());

    for (size_t i = 0; i < samples; ++i) {
      const int32_t s = res->data[i];
      self->out_sum_sq_ += static_cast<double>(s * s);
    }
    self->out_samples_ += samples;
    if (self->out_samples_ >= LEVEL_WINDOW_SAMPLES) {
      const float level = to_dbfs(self->out_sum_sq_, self->out_samples_);
      portENTER_CRITICAL(&self->level_lock_);
      self->out_level_dbfs_ = level;
      self->out_level_ready_ = true;
      portEXIT_CRITICAL(&self->level_lock_);
      self->out_sum_sq_ = 0;
      self->out_samples_ = 0;
    }

#ifdef USE_ESP_AFE_DEBUG_TAP
    if (self->tap_enabled_)
      self->tap_send_('O', reinterpret_cast<const uint8_t *>(res->data), samples * sizeof(int16_t));
#endif

    if (self->state_ != microphone::STATE_RUNNING || !self->has_data_callbacks_())
      continue;
    // publish_audio_ zeroes the buffer in place while muted, so hand it our own copy.
    std::memcpy(self->publish_buffer_.data(), res->data, samples * sizeof(int16_t));
    self->publish_audio_(std::span<uint8_t>(reinterpret_cast<uint8_t *>(self->publish_buffer_.data()),
                                            samples * sizeof(int16_t)),
                         self->audio_stream_info_);
    self->published_chunks_.fetch_add(1, std::memory_order_relaxed);
  }
}

void ESPAFEMicrophone::update() {
  if (this->is_failed())
    return;

  std::array<float, SOURCE_SLOTS> in_levels;
  std::array<int32_t, SOURCE_SLOTS> in_peaks;
  bool in_ready, out_ready;
  float out_level;
  portENTER_CRITICAL(&this->level_lock_);
  in_levels = this->in_level_dbfs_;
  in_peaks = this->in_peak_report_;
  in_ready = this->in_level_ready_;
  out_level = this->out_level_dbfs_;
  out_ready = this->out_level_ready_;
  this->in_level_ready_ = false;
  this->out_level_ready_ = false;
  portEXIT_CRITICAL(&this->level_lock_);

  if (in_ready) {
    for (size_t slot = 0; slot < SOURCE_SLOTS; ++slot) {
      if (this->channel_level_sensors_[slot] != nullptr)
        this->channel_level_sensors_[slot]->publish_state(in_levels[slot]);
    }
    ESP_LOGD(TAG, "In [%s] rms %.1f/%.1f/%.1f/%.1f dBFS, peak %d/%d/%d/%d", this->input_format_.c_str(), in_levels[0],
             in_levels[1], in_levels[2], in_levels[3], (int) in_peaks[0], (int) in_peaks[1], (int) in_peaks[2],
             (int) in_peaks[3]);
    for (size_t slot = 0; slot < SOURCE_SLOTS; ++slot) {
      if (in_peaks[slot] >= 32767)
        ESP_LOGW(TAG, "Slot %u (%c) clipped: lower the ES7210 gain or the speaker volume", (unsigned) slot,
                 this->input_format_[slot]);
    }
  }
  if (out_ready) {
    if (this->output_level_sensor_ != nullptr)
      this->output_level_sensor_->publish_state(out_level);
    ESP_LOGD(TAG, "Out rms %.1f dBFS", out_level);
  }

  const uint32_t overflow = this->ring_overflow_bytes_.exchange(0);
  if (overflow > 0)
    ESP_LOGW(TAG, "Input ring overflowed: dropped %u bytes (AFE falling behind - CPU?)", (unsigned) overflow);
#ifdef USE_ESP_AFE_DEBUG_TAP
  const uint32_t tap_dropped = this->tap_dropped_.exchange(0);
  if (tap_dropped > 0)
    ESP_LOGW(TAG, "Debug tap: %u packets not sent", (unsigned) tap_dropped);
#endif
  const uint32_t bad = this->bad_format_callbacks_.exchange(0);
  if (bad > 0)
    ESP_LOGE(TAG, "Source delivered %u chunks not in 32-bit stereo 16 kHz; set bits_per_sample: 32bit, "
                  "channel: stereo on it", (unsigned) bad);
}

void ESPAFEMicrophone::dump_config() {
  ESP_LOGCONFIG(TAG,
                "ESP-SR AFE microphone:\n"
                "  Input format: %s\n"
                "  Mode: %s\n"
                "  AEC: %s, SE (BSS/MISO): %s, NS: %s, AGC: %s (target -%d dBFS, compression %d dB)\n"
                "  Linear gain: %.2f\n"
                "  Feed chunk: %u frames, fetch chunk: %u samples\n"
                "  Task core: %d, priority: %d, stacks in PSRAM: %s",
                this->input_format_.c_str(), this->afe_mode_ == 1 ? "high_perf" : "low_cost",
                ONOFF(this->have_aec_.load()), ONOFF(this->have_se_.load()), ONOFF(this->have_ns_.load()),
                ONOFF(this->have_agc_.load()), this->agc_target_level_, this->agc_compression_gain_,
                this->linear_gain_, (unsigned) this->feed_chunk_frames_, (unsigned) this->fetch_chunk_samples_,
                this->task_core_, this->task_priority_, YESNO(this->task_stack_in_psram_));
  if (this->is_failed())
    ESP_LOGE(TAG, "  Setup failed, see the log above");
#ifdef USE_ESP_AFE_DEBUG_TAP
  if (this->has_tap_target())
    ESP_LOGCONFIG(TAG, "  Debug tap target: %s:%u (%s)", this->tap_host_.c_str(), (unsigned) this->tap_port_,
                  this->tap_enabled_ ? "on" : "off");
#endif
  LOG_UPDATE_INTERVAL(this);
  for (size_t slot = 0; slot < SOURCE_SLOTS; ++slot) {
    if (this->channel_level_sensors_[slot] != nullptr)
      LOG_SENSOR("  ", "Slot level", this->channel_level_sensors_[slot]);
  }
  LOG_SENSOR("  ", "Output level", this->output_level_sensor_);
}

}  // namespace esphome::esp_afe

#endif  // USE_ESP32
