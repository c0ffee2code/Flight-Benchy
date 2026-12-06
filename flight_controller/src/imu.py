"""Bring-up of the BNO085 IMU on the flight Pico. Nothing happens at import; the bus is made by bring_up_imu()."""
from machine import I2C, Pin
import utime

import board
from i2c import BNO08X_I2C

BEGIN_CALIBRATION_ATTEMPTS = 3
BEGIN_CALIBRATION_RETRY_MS = 500


def enable_imu_reports(imu, grv_hz, gyro_hz):
    """Enable GRV and calibrated gyro reports and activate the Motion Engine.

    Enables GRV (outer angle loop) and calibrated gyro (inner rate loop) at their
    respective rates, then calls begin_calibration() to activate ME for all three
    sensors (accel, gyro, mag) and load saved DCD from flash.

    Without begin_calibration(), ME stays inactive after every power-on regardless
    of previously saved DCD, and accuracy=0 on all readings for the entire session.

    TODO: add an accuracy gate after this call -- poll imu.game_quaternion until
    accuracy >= 2 before proceeding to arming. ME converges within a few
    seconds when DCD is fresh and the sensor is held still, but there is currently
    no explicit wait. The 5s motor settle in settle_motors() provides incidental time
    but does not check accuracy.
    """
    imu.game_quaternion.enable(hertz=grv_hz)
    imu.gyro.enable(hertz=gyro_hz)
    for attempt in range(BEGIN_CALIBRATION_ATTEMPTS):
        try:
            imu.begin_calibration()
            return
        except RuntimeError:
            if attempt == BEGIN_CALIBRATION_ATTEMPTS - 1:
                raise
            utime.sleep_ms(BEGIN_CALIBRATION_RETRY_MS)


def bring_up_imu(grv_hz, gyro_hz):
    """The BNO085 with GRV at grv_hz and calibrated gyro at gyro_hz running."""
    i2c = I2C(board.I2C_BUS, scl=Pin(board.PIN_I2C_SCL), sda=Pin(board.PIN_I2C_SDA), freq=board.I2C_FREQ_HZ)
    imu = BNO08X_I2C(
        i2c,
        address=board.IMU_I2C_ADDR,
        reset_pin=Pin(board.PIN_IMU_RST, Pin.OUT),
        int_pin=Pin(board.PIN_IMU_INT, Pin.IN, Pin.PULL_UP),
    )
    enable_imu_reports(imu, grv_hz, gyro_hz)
    return imu
