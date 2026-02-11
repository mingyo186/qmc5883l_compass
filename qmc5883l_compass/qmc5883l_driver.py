# Copyright 2025 The qmc5883l_compass Authors
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.
"""QMC5883L I2C Driver - 3-axis digital compass / magnetometer."""

import random
import struct
import time


class FakeQMC5883LDriver:
    """Fake driver that generates random magnetic field data without I2C hardware."""

    def __init__(self, **kwargs):
        pass

    def read_all(self):
        """Return (mx, my, mz) in Tesla."""
        mx = random.gauss(25.0e-6, 1.0e-6)
        my = random.gauss(0.0, 1.0e-6)
        mz = random.gauss(-45.0e-6, 1.0e-6)
        return mx, my, mz

    def close(self):
        """Release resources."""
        pass


class QMC5883LDriver:
    """Low-level I2C driver for QST QMC5883L 3-axis magnetometer."""

    # ── Register Map ──────────────────────────────────────────────
    REG_DATA_X_L = 0x00   # 6 bytes: XL, XH, YL, YH, ZL, ZH
    REG_STATUS = 0x06
    REG_CONTROL_1 = 0x09
    REG_CONTROL_2 = 0x0A
    REG_SET_RESET = 0x0B
    REG_CHIP_ID = 0x0D     # Should return 0xFF

    # ── Output Data Rate ──────────────────────────────────────────
    ODR_MAP = {
        '10Hz':  0x00,
        '50Hz':  0x04,
        '100Hz': 0x08,
        '200Hz': 0x0C,
    }

    # ── Full Scale Range ──────────────────────────────────────────
    #  range_setting -> (register bits, LSB/Gauss)
    RANGE_MAP = {
        '2G': (0x00, 12000.0),   # ±2 Gauss, sensitivity 12000 LSB/G
        '8G': (0x10, 3000.0),    # ±8 Gauss, sensitivity 3000 LSB/G
    }

    # ── Over-Sampling Ratio ───────────────────────────────────────
    OSR_MAP = {
        '512': 0x00,
        '256': 0x40,
        '128': 0x80,
        '64':  0xC0,
    }

    GAUSS_TO_TESLA = 1.0e-4   # 1 Gauss = 0.0001 Tesla

    def __init__(self, bus: int = 1, address: int = 0x0D,
                 output_data_rate: str = '100Hz',
                 full_scale_range: str = '2G',
                 over_sampling_ratio: str = '512'):
        from smbus2 import SMBus

        self.address = address
        self.bus = SMBus(bus)

        if full_scale_range not in self.RANGE_MAP:
            raise ValueError(
                f'Invalid range: {full_scale_range}. '
                f'Choose from {list(self.RANGE_MAP.keys())}')
        self._scale = self.RANGE_MAP[full_scale_range][1]

        self._odr = output_data_rate
        self._range = full_scale_range
        self._osr = over_sampling_ratio

        self._init_device()

    # ── Initialisation ───────────────────────────────────────────
    def _init_device(self):
        # Soft reset
        self.bus.write_byte_data(self.address, self.REG_CONTROL_2, 0x80)
        time.sleep(0.01)

        # Set/Reset period — recommended value from datasheet
        self.bus.write_byte_data(self.address, self.REG_SET_RESET, 0x01)

        # Control Register 1: OSR | Range | ODR | Mode(continuous=0x01)
        osr_bits = self.OSR_MAP.get(self._osr, 0x00)
        range_bits = self.RANGE_MAP[self._range][0]
        odr_bits = self.ODR_MAP.get(self._odr, 0x08)
        ctrl1 = osr_bits | range_bits | odr_bits | 0x01
        self.bus.write_byte_data(self.address, self.REG_CONTROL_1, ctrl1)
        time.sleep(0.01)

    # ── Burst read ───────────────────────────────────────────────
    def read_all(self):
        """Read magnetic field in one burst and return (mx, my, mz) in Tesla."""
        buf = bytes(self.bus.read_i2c_block_data(
            self.address, self.REG_DATA_X_L, 6))

        # QMC5883L data order: X, Y, Z (little-endian signed 16-bit)
        raw_x = struct.unpack_from('<h', buf, 0)[0]
        raw_y = struct.unpack_from('<h', buf, 2)[0]
        raw_z = struct.unpack_from('<h', buf, 4)[0]

        mx = raw_x / self._scale * self.GAUSS_TO_TESLA
        my = raw_y / self._scale * self.GAUSS_TO_TESLA
        mz = raw_z / self._scale * self.GAUSS_TO_TESLA

        return mx, my, mz

    def read_chip_id(self) -> int:
        """Read chip ID register (should return 0xFF)."""
        return self.bus.read_byte_data(self.address, self.REG_CHIP_ID)

    def close(self):
        """Set standby mode and release I2C bus."""
        try:
            self.bus.write_byte_data(self.address, self.REG_CONTROL_1, 0x00)
        except Exception:
            pass
        self.bus.close()
