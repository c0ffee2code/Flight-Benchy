"""The telemetry record of log.bin: the one definition, used by the recorder on the Pico and the decoder on the PC.

Hardware-free. FIELD_NAMES is in packing order, one name per value of RECORD_FMT. The CAPTURE fields hold each
motor's latest raw bidirectional DShot capture (frame | token << 21, 0 when none), not yet decoded.
"""
import struct

RECORD_FMT = "<I19fHHHHHHIIII"
RECORD_SIZE = struct.calcsize(RECORD_FMT)

FIELD_NAMES = (
    "T_MS",
    "IMU_QR",
    "IMU_QI",
    "IMU_QJ",
    "IMU_QK",
    "IMU_GRV_ACC",
    "GRV_LAG_MS",
    "GYRO_X",
    "IMU_GYRO_ACC",
    "GYRO_LAG_MS",
    "ANG_ERR",
    "ANG_P",
    "ANG_I",
    "ANG_D",
    "RATE_SP",
    "RATE_ERR",
    "RATE_P",
    "RATE_I",
    "RATE_D",
    "PID_OUT",
    "M1",
    "M2",
    "M3",
    "M4",
    "DT_MS",
    "MAX_DT_MS",
    "CAPTURE_M1",
    "CAPTURE_M2",
    "CAPTURE_M3",
    "CAPTURE_M4",
)
