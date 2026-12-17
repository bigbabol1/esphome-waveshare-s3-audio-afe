#pragma once

#ifdef USE_ESP32

#include "esphome/components/audio/audio.h"
#include "esphome/components/speaker/speaker.h"
#include "esphome/core/component.h"
#include "esphome/core/helpers.h"

#include <atomic>
#include <cstdint>

namespace esphome::equalizer {

enum class FilterType : uint8_t {
  PEAK = 0,
  LOW_SHELF,
  HIGH_SHELF,
  HIGH_PASS,
  LOW_PASS,
};

static constexpr uint8_t MAX_BANDS = 8;
static constexpr uint8_t MAX_CHANNELS = 2;

struct BandConfig {
  FilterType type{FilterType::PEAK};
  float frequency{1000.0f};  // 0 disables the band
  float q{0.707f};
  float gain_db{0.0f};
};

/// Normalised biquad coefficients (a0 == 1).
struct Biquad {
  float b0{1.0f}, b1{0.0f}, b2{0.0f}, a1{0.0f}, a2{0.0f};
};

/// Everything the audio thread needs, swapped in as one block.
struct FilterSet {
  Biquad stages[MAX_BANDS];  // indexed by band, so filter state survives coefficient changes
  bool band_on[MAX_BANDS]{};
  uint8_t num_bands{0};
  float pre_gain{1.0f};
  bool enabled{true};
};

/// A speaker that runs a cascade of biquad filters (RBJ cookbook) over the PCM stream and forwards it to
/// another speaker. Designed to sit between the mixer and the I2S speaker: it accepts whole frames only,
/// keeps whatever the output speaker refuses in a small pending buffer, and mirrors the output speaker's
/// state so the mixer's stop / finish / restart handshake still works.
///
/// Boosting bands lowers a pre-gain by the peak of the combined response, so the filters never clip.
class EqualizerSpeaker final : public Component, public speaker::Speaker {
 public:
  float get_setup_priority() const override { return setup_priority::DATA; }
  void setup() override;
  void loop() override;
  void dump_config() override;

  size_t play(const uint8_t *data, size_t length, TickType_t ticks_to_wait) override;
  size_t play(const uint8_t *data, size_t length) override { return this->play(data, length, 0); }

  void start() override;
  void stop() override;
  void finish() override;

  void set_pause_state(bool pause_state) override { this->output_speaker_->set_pause_state(pause_state); }
  bool get_pause_state() const override { return this->output_speaker_->get_pause_state(); }

  bool has_buffered_data() const override;

  void set_mute_state(bool mute_state) override { this->output_speaker_->set_mute_state(mute_state); }
  bool get_mute_state() override { return this->output_speaker_->get_mute_state(); }
  void set_volume(float volume) override { this->output_speaker_->set_volume(volume); }
  float get_volume() override { return this->output_speaker_->get_volume(); }

  void set_output_speaker(speaker::Speaker *speaker) { this->output_speaker_ = speaker; }
  void add_band(FilterType type, float frequency, float q, float gain_db);

  // Runtime controls, safe to call from the main loop at any time (e.g. from a template number).
  void set_band_gain(uint8_t band, float gain_db);
  void set_band_frequency(uint8_t band, float frequency);
  void set_band_q(uint8_t band, float q);
  void set_enabled(bool enabled);

  float get_band_gain(uint8_t band) const { return band < this->num_bands_ ? this->bands_[band].gain_db : 0.0f; }
  bool is_enabled() const { return this->enabled_; }
  /// Pre-gain in dB applied to avoid clipping (0 or negative).
  float get_pre_gain_db() const { return this->pre_gain_db_; }

 protected:
  void rebuild_filters_();
  static Biquad design_(const BandConfig &band, float sample_rate);
  void apply_pending_filters_();
  void reset_state_();
  size_t flush_pending_(TickType_t ticks_to_wait);
  void process_(const uint8_t *in, uint8_t *out, uint32_t frames);
  void configure_stream_();
  void mirror_output_state_();

  speaker::Speaker *output_speaker_{nullptr};

  // Main-loop side configuration.
  BandConfig bands_[MAX_BANDS];
  uint8_t num_bands_{0};
  bool enabled_{true};
  float pre_gain_db_{0.0f};
  float sample_rate_{48000.0f};

  // Hand-over from the main loop to the audio thread.
  Mutex filters_lock_;
  FilterSet staged_;
  std::atomic<bool> filters_dirty_{false};

  // Audio thread side.
  FilterSet active_;
  float z1_[MAX_BANDS][MAX_CHANNELS]{};
  float z2_[MAX_BANDS][MAX_CHANNELS]{};
  audio::AudioStreamInfo configured_info_;
  bool stream_configured_{false};

  // Processed audio the output speaker has not accepted yet. Guarded by pending_lock_, because loop() flushes
  // the tail after the mixer has stopped calling play().
  Mutex pending_lock_;
  uint8_t *work_buffer_{nullptr};
  size_t work_capacity_{0};
  size_t pending_start_{0};
  size_t pending_len_{0};
  std::atomic<bool> finish_requested_{false};
};

}  // namespace esphome::equalizer

#endif
