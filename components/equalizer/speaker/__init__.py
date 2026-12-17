"""Parametric equalizer speaker.

Sits between an audio producer (normally the mixer) and the real output speaker,
runs a cascade of biquad filters over the PCM stream and forwards it. Gains,
frequencies and the bypass can be changed at runtime from lambdas, for example
from template number / switch entities.
"""

import esphome.codegen as cg
from esphome.components import audio, speaker
import esphome.config_validation as cv
from esphome.const import (
    CONF_BITS_PER_SAMPLE,
    CONF_FREQUENCY,
    CONF_ID,
    CONF_NUM_CHANNELS,
    CONF_OUTPUT_SPEAKER,
    CONF_SAMPLE_RATE,
    CONF_TYPE,
    PLATFORM_ESP32,
)
from esphome.core.entity_helpers import inherit_property_from
from esphome.types import ConfigType

from .. import equalizer_ns

AUTO_LOAD = ["audio"]
CODEOWNERS = ["@bigbabol1"]

EqualizerSpeaker = equalizer_ns.class_(
    "EqualizerSpeaker", cg.Component, speaker.Speaker
)
FilterType = equalizer_ns.enum("FilterType", is_class=True)

FILTER_TYPES = {
    "peak": FilterType.PEAK,
    "low_shelf": FilterType.LOW_SHELF,
    "high_shelf": FilterType.HIGH_SHELF,
    "high_pass": FilterType.HIGH_PASS,
    "low_pass": FilterType.LOW_PASS,
}

CONF_BANDS = "bands"
CONF_GAIN = "gain"
CONF_Q = "q"
CONF_MAX_BANDS = 8


def _gain_db(value):
    value = cv.float_(value)
    if not -24.0 <= value <= 24.0:
        raise cv.Invalid("gain must be between -24 and 24 dB")
    return value


BAND_SCHEMA = cv.Schema(
    {
        cv.Required(CONF_TYPE): cv.enum(FILTER_TYPES, lower=True),
        # 0 Hz disables the band (handy for an optional high-pass).
        cv.Required(CONF_FREQUENCY): cv.All(cv.frequency, cv.Range(min=0, max=20000)),
        cv.Optional(CONF_Q, default=0.707): cv.All(cv.float_, cv.Range(min=0.1, max=20)),
        cv.Optional(CONF_GAIN, default=0.0): _gain_db,
    }
)


def _set_stream_limits(config: ConfigType) -> ConfigType:
    audio.set_stream_limits(min_bits_per_sample=16, max_bits_per_sample=32)(config)
    return config


def _validate_audio_compatibility(config: ConfigType) -> None:
    inherit_property_from(CONF_BITS_PER_SAMPLE, CONF_OUTPUT_SPEAKER)(config)
    inherit_property_from(CONF_NUM_CHANNELS, CONF_OUTPUT_SPEAKER)(config)
    inherit_property_from(CONF_SAMPLE_RATE, CONF_OUTPUT_SPEAKER)(config)
    audio.final_validate_audio_schema(
        "equalizer",
        audio_device=CONF_OUTPUT_SPEAKER,
        bits_per_sample=config.get(CONF_BITS_PER_SAMPLE, cv.UNDEFINED),
        channels=config.get(CONF_NUM_CHANNELS, cv.UNDEFINED),
        sample_rate=config.get(CONF_SAMPLE_RATE, cv.UNDEFINED),
    )(config)


CONFIG_SCHEMA = cv.All(
    speaker.SPEAKER_SCHEMA.extend(
        {
            cv.GenerateID(): cv.declare_id(EqualizerSpeaker),
            cv.Required(CONF_OUTPUT_SPEAKER): cv.use_id(speaker.Speaker),
            cv.Required(CONF_BANDS): cv.All(
                cv.ensure_list(BAND_SCHEMA), cv.Length(min=1, max=CONF_MAX_BANDS)
            ),
        }
    ).extend(cv.COMPONENT_SCHEMA),
    cv.only_on([PLATFORM_ESP32]),
    _set_stream_limits,
)

FINAL_VALIDATE_SCHEMA = _validate_audio_compatibility


async def to_code(config: ConfigType) -> None:
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    await speaker.register_speaker(var, config)
    output = await cg.get_variable(config[CONF_OUTPUT_SPEAKER])
    cg.add(var.set_output_speaker(output))
    for band in config[CONF_BANDS]:
        cg.add(
            var.add_band(
                band[CONF_TYPE], band[CONF_FREQUENCY], band[CONF_Q], band[CONF_GAIN]
            )
        )
