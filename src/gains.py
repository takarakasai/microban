# SPDX-License-Identifier: GPL-3.0-or-later
"""Position-gain conversions between XL330 units (used across the code) and HD-1910 registers."""

from constants import (
    KP_DEFAULT,
    KP_RL,
    HD1910_PD_DEFAULT,
    HD1910_PD_RL,
    HD1910_KP_PER_XL330_KP,
    HD1910_KD_FALLBACK,
)


def xl330_kp_to_hd1910_pd(kp: int) -> tuple[int, int]:
    """Map the XL330-unit gains used across the code base to HD-1910 (Kp, Kd) registers."""
    if kp == KP_DEFAULT:
        return HD1910_PD_DEFAULT
    if kp == KP_RL:
        return HD1910_PD_RL
    return max(0, min(254, round(kp * HD1910_KP_PER_XL330_KP))), HD1910_KD_FALLBACK


def hd1910_kp_to_xl330(kp: int) -> int:
    if kp == HD1910_PD_DEFAULT[0]:
        return KP_DEFAULT
    if kp == HD1910_PD_RL[0]:
        return KP_RL
    return round(kp / HD1910_KP_PER_XL330_KP)
