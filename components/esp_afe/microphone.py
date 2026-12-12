"""ESP-SR audio front end as an ESPHome microphone platform.

Takes a raw multi-channel source microphone (e.g. an ES7210 in TDM mode read as
32-bit stereo, which is four 16-bit slots per frame), runs Espressif's AFE on it
and publishes one clean 16 kHz / 16-bit / mono channel. Anything that takes a
microphone (micro_wake_word, voice_assistant) can listen to it instead of the raw
I2S microphone.

Pipeline (AFE_TYPE_SR): AEC against the playback reference channel, then BSS +
MISO over two mics (picks the better-SNR stream without WakeNet), then NS when
only one mic is in use, then AGC.
"""

import esphome.codegen as cg
from esphome.components import audio, esp32, microphone, psram, sensor
import esphome.config_validation as cv
from esphome.const import (
    CONF_ID,
    CONF_MICROPHONE,
    CONF_MODE,
    DEVICE_CLASS_SOUND_PRESSURE,
    ENTITY_CATEGORY_DIAGNOSTIC,
    STATE_CLASS_MEASUREMENT,
)

DEPENDENCIES = ["esp32"]
AUTO_LOAD = ["audio", "ring_buffer", "sensor"]

CONF_INPUT_FORMAT = "input_format"
CONF_AEC = "aec"
CONF_SE = "se"
CONF_NS = "ns"
CONF_AGC = "agc"
CONF_AGC_TARGET_LEVEL = "agc_target_level_dbfs"
CONF_AGC_COMPRESSION_GAIN = "agc_compression_gain_db"
CONF_LINEAR_GAIN = "linear_gain"
CONF_TASK_CORE = "task_core"
CONF_TASK_PRIORITY = "task_priority"
CONF_TASK_STACK_IN_PSRAM = "task_stack_in_psram"
CONF_CHANNEL_LEVELS = "channel_levels"
CONF_OUTPUT_LEVEL = "output_level"
CONF_DEBUG_TAP = "debug_tap"
CONF_HOST = "host"
CONF_PORT = "port"

# esp-sr from the Espressif component registry. Pinned: the AFE config struct
# changes between minor versions, and esp_afe_microphone.cpp is written against
# this one.
ESP_SR_VERSION = "2.6.2"

esp_afe_ns = cg.esphome_ns.namespace("esp_afe")
ESPAFEMicrophone = esp_afe_ns.class_(
    "ESPAFEMicrophone", microphone.Microphone, cg.PollingComponent
)

AFE_MODES = {"low_cost": 0, "high_perf": 1}

# The source delivers 32-bit stereo = four interleaved 16-bit slots per frame.
SOURCE_SLOTS = 4


def _validate_input_format(value):
    value = cv.string_strict(value).upper()
    if len(value) != SOURCE_SLOTS:
        raise cv.Invalid(
            f"input_format needs exactly {SOURCE_SLOTS} characters, one per 16-bit slot"
        )
    if any(c not in "MRN" for c in value):
        raise cv.Invalid("input_format may only contain M (mic), R (reference), N (unused)")
    mics = value.count("M")
    if not 1 <= mics <= 2:
        raise cv.Invalid("input_format needs one or two M channels (AEC handles at most two)")
    if value.count("R") > 1:
        raise cv.Invalid("input_format may contain at most one R channel")
    return value


def _set_stream_limits(config):
    audio.set_stream_limits(
        min_bits_per_sample=16,
        max_bits_per_sample=16,
        min_channels=1,
        max_channels=1,
        min_sample_rate=16000,
        max_sample_rate=16000,
    )(config)
    return config


def _validate_aec_needs_reference(config):
    if config[CONF_AEC] and "R" not in config[CONF_INPUT_FORMAT]:
        raise cv.Invalid("aec: true needs an R (playback reference) channel in input_format")
    return config


_level_sensor_schema = sensor.sensor_schema(
    unit_of_measurement="dBFS",
    accuracy_decimals=1,
    device_class=DEVICE_CLASS_SOUND_PRESSURE,
    state_class=STATE_CLASS_MEASUREMENT,
    entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
    icon="mdi:waveform",
)

CONFIG_SCHEMA = cv.All(
    microphone.MICROPHONE_SCHEMA.extend(
        {
            cv.GenerateID(): cv.declare_id(ESPAFEMicrophone),
            cv.Required(CONF_MICROPHONE): cv.use_id(microphone.Microphone),
            cv.Optional(CONF_INPUT_FORMAT, default="RMNM"): _validate_input_format,
            cv.Optional(CONF_MODE, default="high_perf"): cv.enum(AFE_MODES, lower=True),
            cv.Optional(CONF_AEC, default=True): cv.boolean,
            cv.Optional(CONF_SE, default=True): cv.boolean,
            cv.Optional(CONF_NS, default=True): cv.boolean,
            cv.Optional(CONF_AGC, default=True): cv.boolean,
            cv.Optional(CONF_AGC_TARGET_LEVEL, default=3): cv.int_range(min=0, max=31),
            cv.Optional(CONF_AGC_COMPRESSION_GAIN, default=9): cv.int_range(min=0, max=90),
            cv.Optional(CONF_LINEAR_GAIN, default=1.0): cv.float_range(min=0.1, max=10.0),
            cv.Optional(CONF_TASK_CORE, default=1): cv.int_range(min=0, max=1),
            cv.Optional(CONF_TASK_PRIORITY, default=5): cv.int_range(min=1, max=20),
            cv.Optional(CONF_TASK_STACK_IN_PSRAM, default=True): cv.boolean,
            # One RMS level per raw 16-bit slot, in slot order. Use them to check
            # input_format: the reference slot is silent until the speaker plays,
            # the mic slots always carry room noise, an unused slot sits at the floor.
            cv.Optional(CONF_CHANNEL_LEVELS): cv.All(
                cv.ensure_list(_level_sensor_schema), cv.Length(min=1, max=SOURCE_SLOTS)
            ),
            cv.Optional(CONF_OUTPUT_LEVEL): _level_sensor_schema,
            # Debug only: UDP target for the raw input and processed output (off until switched on).
            # Without this key the tap code is not compiled in at all.
            cv.Optional(CONF_DEBUG_TAP): cv.Schema(
                {
                    cv.Required(CONF_HOST): cv.ipv4address,
                    cv.Optional(CONF_PORT, default=5005): cv.port,
                }
            ),
        }
    ).extend(cv.polling_component_schema("5s")),
    _validate_aec_needs_reference,
    _set_stream_limits,
)


def _final_validate(config):
    # The source must deliver four 16-bit slots per frame at 16 kHz, read as
    # 32-bit stereo.
    audio.final_validate_audio_schema(
        "esp_afe",
        audio_device=CONF_MICROPHONE,
        bits_per_sample=32,
        channels=2,
        sample_rate=16000,
        audio_device_issue=True,
    )(config)
    return config


FINAL_VALIDATE_SCHEMA = _final_validate


async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    await microphone.register_microphone(var, config)

    source = await cg.get_variable(config[CONF_MICROPHONE])
    cg.add(var.set_source(source))

    cg.add(var.set_input_format(config[CONF_INPUT_FORMAT]))
    cg.add(var.set_afe_mode(config[CONF_MODE]))
    cg.add(var.set_aec_enabled(config[CONF_AEC]))
    cg.add(var.set_se_enabled(config[CONF_SE]))
    cg.add(var.set_ns_enabled(config[CONF_NS]))
    cg.add(var.set_agc_enabled(config[CONF_AGC]))
    cg.add(var.set_agc_target_level(config[CONF_AGC_TARGET_LEVEL]))
    cg.add(var.set_agc_compression_gain(config[CONF_AGC_COMPRESSION_GAIN]))
    cg.add(var.set_linear_gain(config[CONF_LINEAR_GAIN]))
    cg.add(var.set_task_core(config[CONF_TASK_CORE]))
    cg.add(var.set_task_priority(config[CONF_TASK_PRIORITY]))
    if config[CONF_TASK_STACK_IN_PSRAM]:
        cg.add(var.set_task_stack_in_psram(True))
        psram.request_external_task_stack()

    for index, conf in enumerate(config.get(CONF_CHANNEL_LEVELS, [])):
        sens = await sensor.new_sensor(conf)
        cg.add(var.set_channel_level_sensor(index, sens))
    if tap := config.get(CONF_DEBUG_TAP):
        cg.add_define("USE_ESP_AFE_DEBUG_TAP")
        cg.add(var.set_tap_target(str(tap[CONF_HOST]), tap[CONF_PORT]))
    if conf := config.get(CONF_OUTPUT_LEVEL):
        sens = await sensor.new_sensor(conf)
        cg.add(var.set_output_level_sensor(sens))

    esp32.add_idf_component(name="espressif/esp-sr", ref=ESP_SR_VERSION)
