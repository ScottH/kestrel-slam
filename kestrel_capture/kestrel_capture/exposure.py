# SPDX-License-Identifier: Apache-2.0
"""IR exposure options for the Orbbec Gemini 330 series (335L / 335Lg), shared by the capture
launch (``kestrel_capture``) and the live SLAM launch (``kestrel_ros``).

Both IR cameras share one exposure setting; the laser-off frames used for tracking follow it.

* ``ir_auto_exposure``: ``auto`` (default) keeps auto exposure on unless ``ir_exposure`` is set,
  in which case it is switched off (a manual exposure is ignored while auto exposure runs).
  ``true`` / ``false`` force it.
* ``ir_brightness``: the auto-exposure TARGET brightness (driver: ``mean_intensity_set_point``).
  The first thing to try when images are dark but auto exposure is on.
* ``ir_ae_max_exposure``: the longest exposure auto exposure may choose. Cap it to limit
  motion blur.
* ``ir_exposure`` / ``ir_gain``: manual values (auto exposure off).

Values are in the camera's own units; ``-1`` keeps the camera's current value. The driver
checks each value against the camera's valid range and logs that range if a value is outside
it ("... is out of range[min,max]"), so a first run with a guess shows the limits.
"""

EXPOSURE_ARGUMENTS = [
    ('ir_auto_exposure', 'auto',
     'IR auto exposure: auto (on unless ir_exposure is set) | true | false.'),
    ('ir_brightness', '-1',
     'Auto-exposure target brightness (camera units; -1 = camera default). Raise it if the IR '
     'images are dark.'),
    ('ir_ae_max_exposure', '-1',
     'Longest exposure auto exposure may use (camera units; -1 = camera default). Limits '
     'motion blur.'),
    ('ir_exposure', '-1', 'Manual IR exposure (camera units; -1 = auto). Turns auto exposure off.'),
    ('ir_gain', '-1', 'Manual IR gain (camera units; -1 = camera default).'),
]


def _int(name: str, value: str) -> int:
    try:
        v = int(str(value).strip())
    except ValueError:
        raise ValueError(f"{name} must be an integer (-1 = camera default), got '{value}'")
    if v < -1:
        raise ValueError(f'{name} must be -1 (camera default) or a positive value, got {v}')
    return v


def driver_exposure_arguments(get) -> dict:
    """Maps our exposure arguments onto the Orbbec driver's launch arguments.

    ``get(name)`` returns the value of one of EXPOSURE_ARGUMENTS as a string (e.g. a resolved
    LaunchConfiguration). Raises ValueError with a readable message on a bad combination.
    """
    exposure = _int('ir_exposure', get('ir_exposure'))
    gain = _int('ir_gain', get('ir_gain'))
    brightness = _int('ir_brightness', get('ir_brightness'))
    ae_max = _int('ir_ae_max_exposure', get('ir_ae_max_exposure'))
    mode = str(get('ir_auto_exposure')).strip().lower()
    if mode not in ('auto', 'true', 'false'):
        raise ValueError(f"ir_auto_exposure must be auto | true | false, got '{mode}'")
    auto = exposure == -1 if mode == 'auto' else mode == 'true'
    if auto and exposure != -1:
        raise ValueError('ir_exposure is a manual exposure: it needs ir_auto_exposure:=false '
                         '(or auto). With auto exposure on, use ir_brightness / '
                         'ir_ae_max_exposure instead.')
    if not auto and (brightness != -1 or ae_max != -1):
        raise ValueError('ir_brightness and ir_ae_max_exposure only act with auto exposure on; '
                         'with a manual exposure set ir_exposure / ir_gain.')
    return {
        'enable_ir_auto_exposure': 'true' if auto else 'false',
        'mean_intensity_set_point': str(brightness),
        'ir_ae_max_exposure': str(ae_max),
        'ir_exposure': str(exposure),
        'ir_gain': str(gain),
    }


def exposure_summary(get) -> str:
    """One line for logs and the capture summary, e.g. 'auto (brightness 120, max -1)'."""
    a = driver_exposure_arguments(get)
    if a['enable_ir_auto_exposure'] == 'true':
        return (f"auto (brightness {a['mean_intensity_set_point']}, "
                f"max exposure {a['ir_ae_max_exposure']}, gain {a['ir_gain']})")
    return f"manual (exposure {a['ir_exposure']}, gain {a['ir_gain']})"
