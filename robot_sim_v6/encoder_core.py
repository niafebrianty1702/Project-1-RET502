"""Hitungan encoder murni (tanpa ROS) supaya bisa dites di PC biasa."""
import math

TWO_PI = 2 * math.pi


def rad_to_ticks(rad, ticks_per_rev):
    """Sudut roda (rad, relatif terhadap posisi awal) -> tick encoder (bulat)."""
    return int(round(rad / TWO_PI * ticks_per_rev))


def rad_s_to_rpm(rad_per_s):
    return rad_per_s * 60.0 / TWO_PI


def rad_s_to_ticks_s(rad_per_s, ticks_per_rev):
    return rad_per_s / TWO_PI * ticks_per_rev
