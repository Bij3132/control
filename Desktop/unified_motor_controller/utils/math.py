# utils/math.py
import math

def normalize_angle_deg(deg: float) -> float:
    """Normalize angle to [0, 360) range"""
    return math.fmod(deg, 360.0) % 360.0

def closest_target(current_deg: float, targets: list[float]) -> float:
    """Find closest target angle considering wrap-around"""
    current = normalize_angle_deg(current_deg)
    return min(targets, key=lambda t: min(
        abs(normalize_angle_deg(current - t)),
        360 - abs(normalize_angle_deg(current - t))
    ))

def deg_to_rad(deg: float) -> float:
    return math.radians(deg)