# Waveshare ESP32-S3-AUDIO-Board: echo cancellation, two-mic processing, Sendspin and an equalizer for ESPHome

An ESPHome configuration and external component that turn the
[Waveshare ESP32-S3-AUDIO-Board](https://www.waveshare.com/wiki/ESP32-S3-AUDIO-Board) into a Home
Assistant voice satellite that can hear its wake word while it plays music.

The stock firmware reads one microphone and hears its own speaker at full level, so the wake word
rarely works while the satellite plays music. This project adds:

- **Echo cancellation against the board's hardware speaker loopback.** The ES7210 ADC has a third
  channel wired to the speaker output; it is used as the AEC reference.
- **Two-microphone processing.** Blind source separation and selection of the better microphone,
  plus automatic gain control.
- **Sendspin**, so Music Assistant finds the satellite and streams to it.
- **Audio task stacks in PSRAM**, so internal RAM does not run low when music, the wake word and a
  spoken reply all run at once.
- **A 5-band equalizer with a low cut** (`equalizer` speaker platform), adjustable live from Home
  Assistant. It is a separate component and also works on other ESPHome speakers, for example the
  FutureProofHomes Satellite1 (see [Equalizer](#equalizer)).

The processing is Espressif's [ESP-SR](https://github.com/espressif/esp-sr) audio front end (AFE),
wrapped as an ESPHome microphone platform (`esp_afe`). Wake word detection stays with ESPHome's
`micro_wake_word`.

It builds on [MichalZaniewicz/esphome-waveshare-esp32-s3-audio-va](https://github.com/MichalZaniewicz/esphome-waveshare-esp32-s3-audio-va)
(pinned to v1.2.1), which provides the base satellite: wake word, Assist, timers, the LED ring and
the buttons. This repository only adds overrides on top of it.

## Measured results

Measured on one board in one room, at media volume 74 %, Home Assistant with a local LLM
conversation agent. The numbers are small samples, not a benchmark.

| What | Without this | With this |
|---|---|---|
| Satellite's own announcement, as heard by the wake word | -37 to -39 dBFS | -64 to -66 dBFS (about 27 dB less) |
| "Hey Jarvis" over music from the satellite, scored offline on recorded audio | 0 / 8 (raw mics) | 8 / 8 (AFE output) |
| The satellite's own announcements containing "Hey Jarvis" | scored up to 0.95 on the raw mics | below 0.3: no self-triggering |
| Live wake word in a quiet room | | 5 / 5 consecutive |
| Live wake word over radio (HTTP stream) | | 5 wakes for 6 tries |
| Live wake word over Music Assistant via Sendspin | | 7 / 7 |
| Lowest internal free heap (music + wake word + reply) | 17 KB | 47 to 58 KB |

The offline scores were made with the same `hey_jarvis` model the device runs, on audio recorded
from the device with the debug tap described below.

## Requirements

- Waveshare ESP32-S3-AUDIO-Board (ESP32-S3 with 8 MB octal PSRAM, ES7210 ADC, ES8311 DAC)
- ESPHome **2026.11.3 or newer** (needs `tdm:` on `es7210`, the `speaker_source` media player and
  `sendspin`)
- Home Assistant with the ESPHome integration; Music Assistant for Sendspin playback

## Installation

1. Copy `waveshare-voice.yaml` and `secrets.example.yaml` to your ESPHome config folder.
2. Rename `secrets.example.yaml` to `secrets.yaml` and fill it in: Wi-Fi, an API encryption key and
   an OTA password.
3. Adjust the substitutions at the top (`name`, `friendly_name`, `posix_timezone`).
4. Flash the first time over USB: `esphome run waveshare-voice.yaml`. Later updates work over the
   air.

The YAML pulls the `esp_afe` component from this repository
(`github://bigbabol1/esphome-waveshare-s3-audio-afe@main`) and the base configuration from the
upstream repository at a pinned commit. ESP-SR 2.6.2 is fetched from the Espressif component
registry during the build.

## What you get in Home Assistant

In addition to everything the upstream configuration provides:

| Entity | Purpose |
|---|---|
| AFE echo cancellation (switch) | turn AEC on or off at runtime; off = output of the first mic |
| AFE two-mic processing (switch) | blind source separation and mic selection |
| AFE auto gain (switch) | WebRTC AGC on the output |
| AFE slot 0 to 3 level, AFE output level (sensors) | per-channel levels, for checking the slot map |
| Heap free, Heap max block, Heap min free, PSRAM free (sensors) | memory diagnostics |
| Equalizer (switch) | equalizer on or off |
| EQ bass, EQ low mids, EQ mids, EQ presence, EQ treble (numbers) | -12 to +12 dB per band |
| EQ low cut (number) | high-pass from 10 to 200 Hz, 0 = off |

The media player keeps the upstream entity id. Music Assistant adds its own player for the
satellite once it connects over Sendspin.

## How it works

The ES7210 runs in TDM mode, so the I2S microphone reads all four 16-bit channels as 32-bit
stereo, the same way Waveshare's own ESP-SR demo does. The slot order is `RMNM`:

| Slot | ES7210 input | Use |
|---|---|---|
| 0 | MIC3 | speaker loopback: the AEC reference |
| 1 | MIC1 | microphone |
| 2 | MIC4 | not connected |
| 3 | MIC2 | microphone |

`esp_afe` feeds these frames to the AFE in `high_perf` mode (AEC, then BSS and MISO over both mics,
then AGC) and publishes one clean 16 kHz mono channel. `micro_wake_word` and `voice_assistant`
listen to that channel. ESP-SR turns noise suppression off while two-mic processing is on, because
the two do not run together.

The loopback channel keeps a fixed gain of 24 dB. Upstream's "Mic gain" slider sets all four ES7210
channels, so the configuration puts the reference gain back after every slider move and at boot.

Because the speaker shares the microphone's I2S clock, the speaker also uses 32-bit slots.

To check the slot map on your board, watch the four "AFE slot" sensors. While the room is quiet,
slot 0 sits near the floor and jumps when the speaker plays. Slots 1 and 3 always carry room noise.
Slot 2 stays at the floor.

## Sendspin

Upstream uses ESPHome's older `speaker` media player, which plays only URLs and built-in files.
This configuration removes it and defines a `speaker_source` media player with the same id and name,
with these sources:

- **announcements:** built-in sound files and HTTP
- **media:** HTTP and Sendspin

Upstream's hooks (amplifier enable, ducking, the volume LEDs) are carried over unchanged. The sound
files move to `audio_file:` with the same ids, and the scripts that used the old player's API are
redefined.

There is no Sendspin group media player. Upstream calls `media_player.is_announcing` and
`media_player.stop` without an id, which only compiles while the device has exactly one media
player. Playback over Sendspin does not need the group player; it would only add Music Assistant's
group controls.

The Sendspin task stacks live in PSRAM. Its decode buffer stays in internal RAM: with
`decode_memory: psram`, `micro_wake_word` fell behind while music streamed and dropped audio about
once a second.

## Equalizer

`components/equalizer` is a speaker platform that sits between the mixer and the real output
speaker and runs a cascade of biquad filters (RBJ Audio EQ Cookbook: peak, low shelf, high shelf,
high pass, low pass; up to 8 bands) over the PCM stream, 16 or 32 bit, mono or stereo.

```yaml
speaker:
  - id: !extend mixing_speaker
    output_speaker: eq_speaker
  - platform: equalizer
    id: eq_speaker
    output_speaker: i2s_audio_speaker
    bits_per_sample: 32        # same format as the output speaker
    num_channels: 1
    sample_rate: 16000
    bands:
      - type: low_shelf
        frequency: 150Hz
      - type: peak
        frequency: 1200Hz
        q: 1.0
        gain: -2
```

- Bands are changed at runtime from lambdas: `set_band_gain(i, dB)`, `set_band_frequency(i, Hz)`
  (0 Hz turns a band off), `set_band_q(i, q)`, `set_enabled(bool)`. The YAML here drives them from
  template numbers and a template switch with `restore_value`, as `entity_category: config` so Home
  Assistant does not offer them to Assist.
- Boosts never clip: a pre-gain is lowered by the peak of the combined response, recomputed on every
  change. The price of a boost is a little less maximum loudness.
- It sits before the DAC, so on this board the ES7210 loopback (the AEC reference) hears the
  equalised signal and echo cancellation follows it.
- Cost: a 4 KB PSRAM work buffer, about 1.3 KB of internal RAM, and a few percent of one core at
  48 kHz stereo with every band active. Bands at 0 dB are skipped.
- State the output format (`bits_per_sample`, `num_channels`, `sample_rate`) in the YAML: the mixer
  validates against the equalizer before it could inherit them from the output speaker.

[`examples/satellite1-equalizer.yaml`](examples/satellite1-equalizer.yaml) adds the same equalizer to
the FutureProofHomes Satellite1 on top of FPH's own firmware (pinned to v0.3.0-beta.0). There it runs
at 48 kHz stereo before the XMOS, and FPH's XMOS speaker-correction profile still applies after it.
That build drops FPH's over-the-air update entity, since an FPH update would replace it.

Testing so far: a host test of the filter code (flat response unchanged, boosts and cuts within
0.5 dB of the target, no samples lost when the output speaker pushes back) and playback on this board
and on a Satellite1, flat and with every band active. The wake word over music has not been re-tested
with a boosted curve yet.

## Debug recording and offline scoring

For tuning, the component can stream its raw 4-slot input and its processed output over UDP to a
PC. The code is only compiled in when `debug_tap:` is set; see the comment in the YAML.

- `tools/afe_tap_recv.py OUT_PREFIX [SECONDS] [PORT]` writes `OUT_PREFIX_raw.wav` (4 channels) and
  `OUT_PREFIX_out.wav` (mono), filling lost packets with silence so both stay time-aligned.
- `tools/afe_score_mww.py OUT_PREFIX` scores the AFE output and both raw mics with the
  `hey_jarvis` microWakeWord model (needs `pip install pymicro-wakeword numpy`). It prints the
  probability peaks, so a recording shows whether the wake word was audible to the model on each
  channel.

## Limitations

- The speaker runs at 16 kHz, because it shares the I2S clock with the microphones (the AFE needs
  16 kHz). Playback therefore stops at 8 kHz, whatever speaker is connected, and the equalizer bands
  are placed for that.
- Tested on one board. The slot map and the loopback gain may need checking on other board
  revisions.
- Pinned to upstream v1.2.1. Upstream v1.3.0 replaced the audio buses with its own SpeexDSP echo
  canceller, which these overrides do not target.
- The onboard amplifier (NS4150B) and small speaker distort near full volume. Distortion is echo
  that no canceller can remove, so a cleaner speaker also helps the wake word. The speaker
  connector is a GH1.25 2-pin; a 4 ohm, 3 to 5 W speaker in a closed box suits the amplifier.

## Credits and licenses

- This repository: MIT, see `LICENSE`.
- Base configuration: [MichalZaniewicz/esphome-waveshare-esp32-s3-audio-va](https://github.com/MichalZaniewicz/esphome-waveshare-esp32-s3-audio-va),
  MIT.
- [ESP-SR](https://github.com/espressif/esp-sr) by Espressif, under its own license, which permits
  use on Espressif chips. It is downloaded at build time, not included here.
- [ESPHome](https://esphome.io) and the sounds from the Home Assistant Voice PE firmware.
