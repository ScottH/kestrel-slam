# SPDX-License-Identifier: Apache-2.0
"""Unit tests for the IR exposure options (kestrel_capture/exposure.py)."""

import pytest

from kestrel_capture.exposure import (EXPOSURE_ARGUMENTS, driver_exposure_arguments,
                                      exposure_summary)

DEFAULTS = {name: default for name, default, _ in EXPOSURE_ARGUMENTS}


def args(**overrides):
    values = {**DEFAULTS, **{k: str(v) for k, v in overrides.items()}}
    return lambda name: values[name]


def test_defaults_keep_the_camera_in_auto_exposure():
    a = driver_exposure_arguments(args())
    assert a == {'enable_ir_auto_exposure': 'true', 'mean_intensity_set_point': '-1',
                 'ir_ae_max_exposure': '-1', 'ir_exposure': '-1', 'ir_gain': '-1'}


def test_brightness_sets_the_auto_exposure_target():
    a = driver_exposure_arguments(args(ir_brightness=120, ir_ae_max_exposure=8000))
    assert a['enable_ir_auto_exposure'] == 'true'
    assert a['mean_intensity_set_point'] == '120'
    assert a['ir_ae_max_exposure'] == '8000'


def test_manual_exposure_switches_auto_exposure_off():
    a = driver_exposure_arguments(args(ir_exposure=5000, ir_gain=32))
    assert a['enable_ir_auto_exposure'] == 'false'
    assert (a['ir_exposure'], a['ir_gain']) == ('5000', '32')
    assert exposure_summary(args(ir_exposure=5000, ir_gain=32)) == 'manual (exposure 5000, gain 32)'


def test_auto_can_be_forced_off_without_a_manual_value():
    assert driver_exposure_arguments(args(ir_auto_exposure='false'))[
        'enable_ir_auto_exposure'] == 'false'


@pytest.mark.parametrize('bad', [
    {'ir_auto_exposure': 'true', 'ir_exposure': 5000},   # manual exposure under auto exposure
    {'ir_exposure': 5000, 'ir_brightness': 100},          # auto-only option with manual exposure
    {'ir_auto_exposure': 'maybe'},
    {'ir_gain': 'high'},
    {'ir_brightness': -5},
])
def test_bad_combinations_are_rejected_with_a_message(bad):
    with pytest.raises(ValueError):
        driver_exposure_arguments(args(**bad))
