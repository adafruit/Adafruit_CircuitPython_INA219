# SPDX-FileCopyrightText: 2026 Mohammad Rouful Azim
# SPDX-License-Identifier: MIT

"""Accumulate energy and charge consumed by a load with an INA219.

The INA219 reports instantaneous voltage, current and power, but it does
not keep a running total. This example samples the sensor once a second
and integrates power and current over the actual elapsed time (using the
trapezoidal rule between consecutive samples) to estimate the energy in
watt-hours and the charge in milliamp-hours used since the program
started, which is handy for battery-powered projects.

Use a shorter SAMPLE_INTERVAL if the load current changes quickly, as
changes between samples are not captured.
"""

import time

import board

from adafruit_ina219 import INA219

SAMPLE_INTERVAL = 1.0  # seconds between samples

i2c_bus = board.I2C()  # uses board.SCL and board.SDA
# i2c_bus = board.STEMMA_I2C()  # For using the built-in STEMMA QT connector
ina219 = INA219(i2c_bus)

energy_wh = 0.0
charge_mah = 0.0
previous_current = ina219.current  # current in mA
previous_power = ina219.power  # power in watts
start_time = time.monotonic()
previous_time = start_time

print("INA219 energy monitor")
while True:
    time.sleep(SAMPLE_INTERVAL)
    now = time.monotonic()
    elapsed = now - previous_time
    previous_time = now

    # INA219 measures bus voltage on the load side, so the supply voltage
    # is bus_voltage + shunt_voltage.
    supply_voltage = ina219.bus_voltage + ina219.shunt_voltage
    current = ina219.current  # current in mA
    power = ina219.power  # power in watts

    # Trapezoidal integration over the time since the previous sample.
    energy_wh += (previous_power + power) / 2 * elapsed / 3600
    charge_mah += (previous_current + current) / 2 * elapsed / 3600
    previous_current = current
    previous_power = power

    print(
        f"{now - start_time:8.1f} s  {supply_voltage:6.3f} V  "
        f"{current:8.2f} mA  {power:7.3f} W  "
        f"{energy_wh:.6f} Wh  {charge_mah:.3f} mAh"
    )
    # Check internal calculations haven't overflowed (doesn't detect ADC overflows)
    if ina219.overflow:
        print("Internal Math Overflow Detected!")
