"""Three-axis IMU readout for checking how the IMU is mounted. Never arms the motors, never touches the SD card.

Run from the PC (the files must be deployed first):
  python pipelines/flight-runner/scripts/pico_run.py flight_controller/src/imu_axes_check.py

Prints roll, pitch, yaw (deg) from the game rotation vector and the calibrated gyro x, y, z (deg/s), raw: no
configuration sign and no lever formula applied. Tilt the frame one way at a time and note which column moves
and in which direction.
"""
import math
import sys
import utime

from imu import bring_up_imu
from core.attitude import quaternion_to_euler_deg

GRV_HZ         = 100
GYRO_HZ        = 100
RUN_S          = 90
SETTLE_S       = 5       # the IMU's fusion needs a few seconds to settle after start
PRINT_PERIOD_MS = 200    # about 5 lines per second
IMU_POLL_US    = 500     # yield when update_sensors() returns 0 (no new IMU data)
MS_PER_S       = 1000

HEADER = (
    "Columns: tick_ms | roll pitch yaw (deg, game rotation vector) | gyro_x gyro_y gyro_z (deg/s). "
    "Raw sensor frame, no signs applied. Convention: aerospace ZYX (roll about x, pitch about y, yaw about z), "
    "angles relative to the IMU's own start orientation (yaw drifts)."
)
LINE_FORMAT = "{:8d} | {:8.2f} {:8.2f} {:8.2f} | {:9.2f} {:9.2f} {:9.2f}"


def has_data(reading):
    return len(reading.data) > 0


def run():
    print("=== IMU axes check ===")
    print("Bringing up the IMU, reports at {} Hz".format(GRV_HZ))
    imu = bring_up_imu(GRV_HZ, GYRO_HZ)
    print("Settling for {} s: hold the frame still.".format(SETTLE_S))
    settle_start_ms = utime.ticks_ms()
    while utime.ticks_diff(utime.ticks_ms(), settle_start_ms) < SETTLE_S * MS_PER_S:
        imu.update_sensors()
        utime.sleep_us(IMU_POLL_US)
    print(HEADER)

    run_start_ms = utime.ticks_ms()
    last_print_ms = run_start_ms
    last_grv_ts = 0.0
    last_gyro_ts = 0.0
    while utime.ticks_diff(utime.ticks_ms(), run_start_ms) < RUN_S * MS_PER_S:
        imu.update_sensors()
        now_ms = utime.ticks_ms()
        if utime.ticks_diff(now_ms, last_print_ms) < PRINT_PERIOD_MS:
            utime.sleep_us(IMU_POLL_US)
            continue
        grv = imu.game_quaternion.get()
        gyro = imu.gyro.get()
        if not (has_data(grv) and has_data(gyro)):
            continue
        if grv.sensor_ts_ms == last_grv_ts and gyro.sensor_ts_ms == last_gyro_ts:
            continue
        last_grv_ts = grv.sensor_ts_ms
        last_gyro_ts = gyro.sensor_ts_ms
        last_print_ms = now_ms
        roll, pitch, yaw = quaternion_to_euler_deg(*grv.data)
        gx, gy, gz = gyro.data
        print(LINE_FORMAT.format(now_ms, roll, pitch, yaw,
                                 math.degrees(gx), math.degrees(gy), math.degrees(gz)))


try:
    run()
except KeyboardInterrupt:
    print("Interrupted.")
except Exception as e:
    sys.print_exception(e)
print("Done.")
