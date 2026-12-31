"""Functions to compute the illuminance provided by the street lamps.

Each lamp is considered a point source above a horizontal surface. The luminous intensity is derived from
the power of the lamp:

    lumens = power (W) * luminous efficacy (lm/W)
    I = lumens * DLOR / normalisation

DLOR, the downward light output ratio (EN 13032-1), is the share of the lumens of the lamp that the
luminaire emits downwards. It differs from the utilisation factor, namely the share of light that reaches
the carriageway: that depends on height and distance, already included in the formula of the illuminance.

The illuminance at a horizontal distance d from a lamp of height h, with D**2 = h**2 + d**2, depends on
the falloff law, which defines the normalisation too:

- "isotropic" (default): the intensity is the same in every direction; I = F / (2 pi), E = I * h / D**3;
- "lambertian": the intensity decreases with the cosine of the angle; I = F / pi, E = I * h**2 / D**4;
- "mixed": Lambertian normalisation and isotropic propagation; I = F / pi, E = I * h / D**3. It
  overestimates the illuminance and it is only kept for comparison.

The three laws are compared on the network of Turin in pipeline/README.md. They are all approximations: the
actual distribution of the light would require the photometric file (IES/LDT) of each luminaire.

Two thresholds are used:
- MIN_LUX: illuminance below which a point is considered unlit;
- NEGLIGIBLE_LUX: contribution below which a lamp is ignored. It is much lower than MIN_LUX because the
  contributions of the lamps are summed.
"""

from __future__ import annotations

import numpy as np


# maintained average horizontal illuminance for the pedestrian class P4 (EN 13201-2; UNI 11248 in Italy)
MIN_LUX = 5.0

# contribution below which a lamp is ignored, two orders of magnitude lower than MIN_LUX
NEGLIGIBLE_LUX = 0.05


# default falloff law
FALLOFF_LAW = "isotropic"

# normalisation of the luminous flux and exponent of D
_LAWS = {
    "mixed": (np.pi, 3),
    "lambertian": (np.pi, 4),
    "isotropic": (2.0 * np.pi, 3),
}


LAW_CHOICES = sorted(_LAWS)


def set_law(name: str) -> None:
    """The function sets the falloff law used in the current run. Since the law defines the normalisation too,
    steps 2 and 3 should be executed with the same one.

    Parameters
    ----------
    name: str {"isotropic", "lambertian", "mixed"}
        The falloff law.
    """
    global FALLOFF_LAW
    if name not in _LAWS:
        raise ValueError(f"Unknown falloff law {name!r}; expected one of {LAW_CHOICES}.")
    FALLOFF_LAW = name


def _law():
    """The function returns the normalisation and the exponent of the current falloff law."""
    try:
        return _LAWS[FALLOFF_LAW]
    except KeyError:
        raise ValueError(
            f"Unknown FALLOFF_LAW {FALLOFF_LAW!r}; expected one of {sorted(_LAWS)}."
        ) from None


def describe_law() -> str:
    """The function returns a description of the current falloff law, to be printed along with the results."""
    normalisation, exponent = _law()
    divisor = "pi" if abs(normalisation - np.pi) < 1e-12 else "2*pi"
    if exponent == 4:
        formula = "E = I0 * h**2 / D**4"
    else:
        formula = "E = I * h / D**3"
    return f"falloff law: {FALLOFF_LAW} (I = F/{divisor}, {formula})"


def downward_intensity_cd(power_w, efficacy_lm_per_w, dlor):
    """The function computes the downward luminous intensity of a lamp.

    Parameters
    ----------
    power_w: float
        Power of the lamp (W).
    efficacy_lm_per_w: float
        Luminous efficacy (lm/W).
    dlor: float
        Downward light output ratio.

    Returns
    -------
    float
        The luminous intensity (cd).
    """
    normalisation, _ = _law()
    return (power_w * efficacy_lm_per_w * dlor) / normalisation


def illuminance_lux(intensity_cd, height_m, horizontal_distance_m):
    """The function computes the illuminance on a horizontal surface from one lamp.

    Parameters
    ----------
    intensity_cd: float
        Luminous intensity of the lamp (cd).
    height_m: float
        Mounting height of the lamp (m).
    horizontal_distance_m: float
        Horizontal distance between the lamp and the point (m), not the slant one.

    Returns
    -------
    float
        The illuminance (lux).
    """
    _, exponent = _law()
    slant_squared = height_m**2 + horizontal_distance_m**2
    if exponent == 4:
        return (intensity_cd * height_m**2) / slant_squared**2
    return (intensity_cd * height_m) / slant_squared**1.5


def distance_at_lux(intensity_cd, height_m, target_lux):
    """The function computes the horizontal distance at which the illuminance of a lamp decreases to a given
    value. It returns 0 when the lamp never reaches that value.

    Parameters
    ----------
    intensity_cd: float
        Luminous intensity of the lamp (cd).
    height_m: float
        Mounting height of the lamp (m).
    target_lux: float
        The illuminance (lux).

    Returns
    -------
    float
        The distance (m).
    """
    _, exponent = _law()
    if exponent == 4:
        slant_squared = np.sqrt((intensity_cd * np.power(height_m, 2.0)) / target_lux)
    else:
        slant_squared = np.power((intensity_cd * height_m) / target_lux, 2.0 / 3.0)
    return np.sqrt(np.clip(slant_squared - np.power(height_m, 2.0), a_min=0.0, a_max=None))


def summation_radius_m(intensity_cd, height_m):
    """The function computes the radius within which the lamps around a point are considered: the distance at which
    the contribution of the strongest lamp falls below NEGLIGIBLE_LUX. The radius is the same for all the lamps.

    Parameters
    ----------
    intensity_cd: array
        Luminous intensity of the lamps (cd).
    height_m: array
        Mounting height of the lamps (m).

    Returns
    -------
    float
        The radius (m).
    """
    reach = distance_at_lux(intensity_cd, height_m, NEGLIGIBLE_LUX)
    return float(np.nanmax(reach)) if np.size(reach) else 0.0
