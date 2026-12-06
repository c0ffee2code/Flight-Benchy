"""Attitude from a quaternion, for readouts that show raw facts. Hardware-free."""
import math

UNIT_LIMIT = 1.0


def quaternion_to_euler_deg(qr, qi, qj, qk):
    """Roll, pitch, yaw in degrees from a unit quaternion (qr scalar part, qi/qj/qk the x/y/z parts).

    Aerospace ZYX convention: the rotation is yaw about z, then pitch about the new y, then roll about the
    new x. Roll is in -180..180, pitch in -90..90, yaw in -180..180. The angles are those of the sensor
    frame relative to the quaternion's reference frame, with no sign or offset applied.

    Near pitch +/-90 deg the asin argument can leave -1..1 by rounding; it is clamped, so pitch saturates at
    +/-90. At that gimbal lock roll and yaw are no longer separable: only their sum or difference is
    meaningful, and each swings wildly with tiny motion.
    """
    roll = math.atan2(2.0 * (qr * qi + qj * qk), 1.0 - 2.0 * (qi * qi + qj * qj))
    sin_pitch = 2.0 * (qr * qj - qk * qi)
    sin_pitch = max(-UNIT_LIMIT, min(UNIT_LIMIT, sin_pitch))
    pitch = math.asin(sin_pitch)
    yaw = math.atan2(2.0 * (qr * qk + qi * qj), 1.0 - 2.0 * (qj * qj + qk * qk))
    return math.degrees(roll), math.degrees(pitch), math.degrees(yaw)
