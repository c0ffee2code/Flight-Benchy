"""Where the flight Pico's IMU is wired: the one place these numbers live."""
from micropython import const

# I2C bus 0: BNO085 IMU
I2C_BUS      = const(0)
PIN_I2C_SDA  = const(4)
PIN_I2C_SCL  = const(5)
I2C_FREQ_HZ  = const(400_000)

# BNO085 IMU control
PIN_IMU_RST  = const(2)
PIN_IMU_INT  = const(3)
IMU_I2C_ADDR = const(0x4A)
