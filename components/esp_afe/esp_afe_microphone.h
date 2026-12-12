#pragma once

#ifdef USE_ESP32

#include "esphome/components/microphone/microphone.h"
#include "esphome/components/ring_buffer/ring_buffer.h"
#include "esphome/components/sensor/sensor.h"
#include "esphome/core/component.h"
#include "esphome/core/defines.h"
#include "esphome/core/static_task.h"

#include <array>
#include <atomic>
#include <memory>
#include <string>
#include <vector>

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "esp_afe_config.h"
#include "esp_afe_sr_iface.h"

namespace esphome::esp_afe {

/// Number of interleaved 16-bit slots the source delivers per frame (32-bit stereo read).
static constexpr size_t SOURCE_SLOTS = 4;

/// Runs Espressif's ESP-SR audio front end (AEC, BSS/MISO, NS, AGC) on a raw multi-channel
/// source microphone and publishes the single processed channel as a 16 kHz/16-bit/mono microphone.
///
/// Threads:
///  - the source microphone's task calls our data callback, which only copies into a ring buffer;
///  - the feed task reads whole AFE feed chunks from that ring buffer and calls feed();
///  - the AFE's own internal task (created by esp-sr) runs AEC + BSS;
///  - the fetch task calls fetch() and publishes the result to our listeners.
/// The AFE keeps running while no listener is attached, so the echo canceller stays converged.
class ESPAFEMicrophone : public microphone::Microphone, public PollingComponent {
 public:
  void setup() override;
  void loop() override;
  void update() override;
  void dump_config() override;
  float get_setup_priority() const override { return setup_priority::DATA; }

  void start() override;
  void stop() override;

  void set_source(microphone::Microphone *source) { this->source_ = source; }
  void set_input_format(const std::string &format) { this->input_format_ = format; }
  void set_afe_mode(int mode) { this->afe_mode_ = mode; }
  void set_agc_target_level(int dbfs) { this->agc_target_level_ = dbfs; }
  void set_agc_compression_gain(int db) { this->agc_compression_gain_ = db; }
  void set_linear_gain(float gain) { this->linear_gain_ = gain; }
  void set_task_core(int core) { this->task_core_ = core; }
  void set_task_priority(int priority) { this->task_priority_ = priority; }
  void set_task_stack_in_psram(bool psram) { this->task_stack_in_psram_ = psram; }
  void set_channel_level_sensor(size_t slot, sensor::Sensor *sens) {
    if (slot < SOURCE_SLOTS)
      this->channel_level_sensors_[slot] = sens;
  }
  void set_output_level_sensor(sensor::Sensor *sens) { this->output_level_sensor_ = sens; }

  /// Before setup() these choose which algorithms are created at all. After setup() they switch a
  /// created algorithm on or off at runtime (safe from any task; applied by the feed task). An
  /// algorithm that was not created at boot cannot be switched on later.
  void set_aec_enabled(bool enabled) { this->want_aec_ = enabled; }
  void set_se_enabled(bool enabled) { this->want_se_ = enabled; }
  void set_ns_enabled(bool enabled) { this->want_ns_ = enabled; }
  void set_agc_enabled(bool enabled) { this->want_agc_ = enabled; }

  bool is_aec_enabled() const { return this->have_aec_; }
  bool is_se_enabled() const { return this->have_se_; }
  bool is_ns_enabled() const { return this->have_ns_; }
  bool is_agc_enabled() const { return this->have_agc_; }

#ifdef USE_ESP_AFE_DEBUG_TAP
  /// Debug audio tap: when enabled, streams the raw 4-slot input and the processed output as UDP
  /// packets to the configured host, for offline analysis. Off unless switched on at runtime.
  void set_tap_target(const std::string &host, uint16_t port) {
    this->tap_host_ = host;
    this->tap_port_ = port;
  }
  bool has_tap_target() const { return !this->tap_host_.empty(); }
  void set_tap_enabled(bool enabled) { this->tap_enabled_ = enabled && this->has_tap_target(); }
  bool is_tap_enabled() const { return this->tap_enabled_; }
#endif

 protected:
  static void feed_task(void *params);
  static void fetch_task(void *params);

  void apply_runtime_switches_();
  void account_input_levels_(const int16_t *frames, size_t frame_count);
#ifdef USE_ESP_AFE_DEBUG_TAP
  void tap_send_(uint8_t kind, const uint8_t *data, size_t bytes);
#endif

  microphone::Microphone *source_{nullptr};

  std::string input_format_{"RMNM"};
  int afe_mode_{1};
  int agc_target_level_{3};
  int agc_compression_gain_{9};
  float linear_gain_{1.0f};
  int task_core_{1};
  int task_priority_{5};
  bool task_stack_in_psram_{false};

  // Requested state (any task) and applied state (feed task only writes these).
  std::atomic<bool> want_aec_{true}, want_se_{true}, want_ns_{true}, want_agc_{true};
  std::atomic<bool> have_aec_{false}, have_se_{false}, have_ns_{false}, have_agc_{false};

  const esp_afe_sr_iface_t *afe_handle_{nullptr};
  esp_afe_sr_data_t *afe_data_{nullptr};
  size_t feed_chunk_frames_{0};
  size_t fetch_chunk_samples_{0};

  std::unique_ptr<ring_buffer::RingBuffer> input_ring_;
  StaticTask feed_task_;
  StaticTask fetch_task_;

  std::atomic<uint32_t> ring_overflow_bytes_{0};
  std::atomic<uint32_t> bad_format_callbacks_{0};
  std::atomic<uint32_t> published_chunks_{0};

  // Level metering. The feed/fetch tasks accumulate locally and hand a finished window over under
  // the lock; update() reads it on the main loop.
  portMUX_TYPE level_lock_ = portMUX_INITIALIZER_UNLOCKED;
  std::array<double, SOURCE_SLOTS> in_sum_sq_{};
  std::array<int32_t, SOURCE_SLOTS> in_peak_{};
  uint32_t in_samples_{0};
  std::array<float, SOURCE_SLOTS> in_level_dbfs_{};
  std::array<int32_t, SOURCE_SLOTS> in_peak_report_{};
  bool in_level_ready_{false};
  double out_sum_sq_{0};
  uint32_t out_samples_{0};
  float out_level_dbfs_{-96.0f};
  bool out_level_ready_{false};

  std::array<sensor::Sensor *, SOURCE_SLOTS> channel_level_sensors_{};
  sensor::Sensor *output_level_sensor_{nullptr};

  std::vector<int16_t> publish_buffer_;

#ifdef USE_ESP_AFE_DEBUG_TAP
  // Debug tap (see set_tap_target). The socket is opened lazily by whichever task sends first.
  std::string tap_host_;
  uint16_t tap_port_{0};
  std::atomic<bool> tap_enabled_{false};
  std::atomic<int> tap_sock_{-1};
  std::atomic<uint32_t> tap_seq_raw_{0}, tap_seq_out_{0};
  std::atomic<uint32_t> tap_dropped_{0};
#endif
  // Microphone sources (micro_wake_word, voice_assistant) that have called start() and not stop().
  std::atomic<int> listeners_{0};
};

}  // namespace esphome::esp_afe

#endif  // USE_ESP32
