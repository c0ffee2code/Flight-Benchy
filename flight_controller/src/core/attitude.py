"""Attitude from a quaternion, and the IMU's mounting on the body. Hardware-free."""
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


AXIS_COUNT = 3


def read_body_from_imu(vehicle):
    """The IMU's mounting from vehicle.json sensor_orientation.body_from_imu, as ((imu_axis, sign), ...) per body axis.

    body_from_imu is a 3x3 matrix of -1, 0 and 1 whose rows are the body's x (forward), y (right) and z (down) axes
    written in the IMU's axes: a signed permutation. It must be a proper rotation (determinant +1), because the
    quaternion is remapped with it, and a reflection has no quaternion. Raises KeyError when missing, ValueError when
    it is not a signed permutation with determinant +1.
    """
    rows = vehicle["sensor_orientation"]["body_from_imu"]
    if len(rows) != AXIS_COUNT or any(len(row) != AXIS_COUNT for row in rows):
        raise ValueError("Config: sensor_orientation.body_from_imu must be 3x3")
    mapping = []
    for row in rows:
        nonzero = [(axis, value) for axis, value in enumerate(row) if value != 0]
        if len(nonzero) != 1 or nonzero[0][1] not in (-1, 1) or any(v not in (-1, 0, 1) for v in row):
            raise ValueError("Config: sensor_orientation.body_from_imu row {} must hold one +1 or -1".format(row))
        mapping.append(nonzero[0])
    if sorted(axis for axis, _ in mapping) != [0, 1, 2]:
        raise ValueError("Config: sensor_orientation.body_from_imu must use each IMU axis once")
    if determinant(rows) != 1:
        raise ValueError("Config: sensor_orientation.body_from_imu is a reflection (determinant -1), not a rotation")
    return tuple(mapping)


def determinant(m):
    return (m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
            - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
            + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]))


def to_body(mapping, x, y, z):
    """A vector in the IMU's axes, (x, y, z), in the body's axes (forward, right, down)."""
    v = (x, y, z)
    (ax, sx), (ay, sy), (az, sz) = mapping
    return sx * v[ax], sy * v[ay], sz * v[az]
