"""The telemetry record of log.bin: the one definition, used by the recorder on the Pico and the decoder on the PC.

Hardware-free. FIELD_NAMES is in packing order, one name per value of RECORD_FMT.

Frames and units:
- IMU_Q*: the game rotation vector as the IMU reports it, in the IMU's axes. The body's attitude follows from it and
  sensor_orientation.body_from_imu in the run's vehicle.json.
- *_RATE: body rates (roll, pitch, yaw) in deg/s, after the mounting is applied: what the rate loops act on.
- *_ERR: roll and pitch angle errors in degrees, setpoint minus the angle extrapolated by the feedforward lead.
- *_ANG_P/I/D, *_RATE_SP: the angle loops' terms and outputs (deg/s). *_RATE_P/I/D, *_OUT: the rate loops' terms
  and their clamped sums. The rate error is not recorded: it is the rate setpoint minus the rate (yaw's setpoint is 0).
- M1-M4: throttle commands. DT_US: the recorded cycle's time; MAX_DT_US: the longest cycle since the previous record,
  both in microseconds.
- CAPTURE_M*: each motor's latest raw bidirectional DShot capture (frame | token << 21, 0 when none), not decoded.
"""
import struct

RECORD_FMT = "<I33fHHHHIIIIII"
RECORD_SIZE = struct.calcsize(RECORD_FMT)

FIELD_NAMES = (
    "T_MS",
    "IMU_QR", "IMU_QI", "IMU_QJ", "IMU_QK",
    "IMU_GRV_ACC", "GRV_LAG_MS",
    "ROLL_RATE", "PITCH_RATE", "YAW_RATE",
    "IMU_GYRO_ACC", "GYRO_LAG_MS",
    "ROLL_ERR", "PITCH_ERR",
    "ROLL_ANG_P", "ROLL_ANG_I", "ROLL_ANG_D",
    "PITCH_ANG_P", "PITCH_ANG_I", "PITCH_ANG_D",
    "ROLL_RATE_SP", "PITCH_RATE_SP",
    "ROLL_RATE_P", "ROLL_RATE_I", "ROLL_RATE_D",
    "PITCH_RATE_P", "PITCH_RATE_I", "PITCH_RATE_D",
    "YAW_RATE_P", "YAW_RATE_I", "YAW_RATE_D",
    "ROLL_OUT", "PITCH_OUT", "YAW_OUT",
    "M1", "M2", "M3", "M4",
    "DT_US", "MAX_DT_US",
    "CAPTURE_M1", "CAPTURE_M2", "CAPTURE_M3", "CAPTURE_M4",
)
