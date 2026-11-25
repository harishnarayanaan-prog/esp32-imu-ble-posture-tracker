"""Unit tests for sensor data conversion and validation.

Covers:
- Raw accelerometer register conversion across all sensitivities
- Raw gyroscope register conversion across all sensitivities
- Temperature conversion according to MPU6050 datasheet
- Handling and propagation of invalid sensor samples
- Range boundary and 16-bit signed saturation behavior
"""

import pytest
import sys
from pathlib import Path

# Add simulation package to sys.path
sys.path.insert(0, str(Path(__file__).parent.parent / "simulation"))

from imu_pipeline import (
    ImuConverter,
    ImuRawSample,
    AccelRange,
    GyroRange,
    GRAVITY_STANDARD_MPS2,
    MPU6050_TEMP_SENSITIVITY,
    MPU6050_TEMP_OFFSET_DEG_C
)


def test_accelerometer_range_conversions():
    """Test 1: Validate conversion from 16-bit raw integer to m/s^2 across all full-scale ranges."""
    # +/-2g (16384 LSB/g)
    conv_2g = ImuConverter(accel_range=AccelRange.RANGE_2G)
    assert pytest.approx(GRAVITY_STANDARD_MPS2, rel=1e-4) == conv_2g.raw_to_accel_mps2(16384)
    assert pytest.approx(-GRAVITY_STANDARD_MPS2, rel=1e-4) == conv_2g.raw_to_accel_mps2(-16384)
    assert pytest.approx(0.0, abs=1e-5) == conv_2g.raw_to_accel_mps2(0)

    # +/-4g (8192 LSB/g)
    conv_4g = ImuConverter(accel_range=AccelRange.RANGE_4G)
    assert pytest.approx(GRAVITY_STANDARD_MPS2, rel=1e-4) == conv_4g.raw_to_accel_mps2(8192)
    assert pytest.approx(2 * GRAVITY_STANDARD_MPS2, rel=1e-4) == conv_4g.raw_to_accel_mps2(16384)

    # +/-8g (4096 LSB/g)
    conv_8g = ImuConverter(accel_range=AccelRange.RANGE_8G)
    assert pytest.approx(GRAVITY_STANDARD_MPS2, rel=1e-4) == conv_8g.raw_to_accel_mps2(4096)

    # +/-16g (2048 LSB/g)
    conv_16g = ImuConverter(accel_range=AccelRange.RANGE_16G)
    assert pytest.approx(GRAVITY_STANDARD_MPS2, rel=1e-4) == conv_16g.raw_to_accel_mps2(2048)


def test_gyroscope_range_conversions():
    """Test 2: Validate conversion from 16-bit raw integer to deg/s across all full-scale ranges."""
    # +/-250 dps (131.0 LSB/dps)
    conv_250 = ImuConverter(gyro_range=GyroRange.RANGE_250_DPS)
    assert pytest.approx(100.0, rel=1e-3) == conv_250.raw_to_gyro_deg_s(13100)
    assert pytest.approx(-100.0, rel=1e-3) == conv_250.raw_to_gyro_deg_s(-13100)
    assert pytest.approx(0.0, abs=1e-5) == conv_250.raw_to_gyro_deg_s(0)

    # +/-500 dps (65.5 LSB/dps)
    conv_500 = ImuConverter(gyro_range=GyroRange.RANGE_500_DPS)
    assert pytest.approx(100.0, rel=1e-3) == conv_500.raw_to_gyro_deg_s(6550)

    # +/-1000 dps (32.8 LSB/dps)
    conv_1000 = ImuConverter(gyro_range=GyroRange.RANGE_1000_DPS)
    assert pytest.approx(100.0, rel=1e-3) == conv_1000.raw_to_gyro_deg_s(3280)

    # +/-2000 dps (16.4 LSB/dps)
    conv_2000 = ImuConverter(gyro_range=GyroRange.RANGE_2000_DPS)
    assert pytest.approx(100.0, rel=1e-3) == conv_2000.raw_to_gyro_deg_s(1640)


def test_temperature_conversion():
    """Validate temperature conversion formula (TEMP_OUT / 340.0) + 36.53."""
    # At raw = 0, Temp = 36.53 deg C
    assert pytest.approx(36.53, rel=1e-4) == ImuConverter.raw_to_temperature_c(0)

    # Test room temperature (approx 25 deg C)
    # 25 = (raw / 340) + 36.53 -> raw = (25 - 36.53) * 340 = -3920.2
    temp_room = ImuConverter.raw_to_temperature_c(-3920)
    assert pytest.approx(25.0, abs=0.01) == temp_room

    # Test roundtrip conversion
    test_temp = 30.5
    raw_val = ImuConverter.temperature_c_to_raw(test_temp)
    roundtrip = ImuConverter.raw_to_temperature_c(raw_val)
    assert pytest.approx(test_temp, abs=0.01) == roundtrip


def test_invalid_sensor_data_rejection():
    """Test 7: Conversion must propagate validity flag and not silently inject zero as true data."""
    conv = ImuConverter()
    invalid_raw = ImuRawSample(
        timestamp_ms=1000,
        accel_x=8192,
        accel_y=0,
        accel_z=8192,
        temp_raw=0,
        gyro_x=100,
        gyro_y=0,
        gyro_z=0,
        valid=False
    )
    scaled = conv.convert_sample(invalid_raw)

    assert scaled.valid is False
    assert scaled.temp_c == -999.0  # Explicit invalid sentinel


def test_range_saturation_boundaries():
    """Ensure 16-bit integer maximum boundaries don't cause arithmetic overflow."""
    conv = ImuConverter(accel_range=AccelRange.RANGE_4G, gyro_range=GyroRange.RANGE_500_DPS)
    
    # Positive max (32767)
    max_accel = conv.raw_to_accel_mps2(32767)
    assert max_accel > 0
    assert pytest.approx((32767 / 8192.0) * GRAVITY_STANDARD_MPS2, rel=1e-4) == max_accel

    # Negative min (-32768)
    min_accel = conv.raw_to_accel_mps2(-32768)
    assert min_accel < 0
    assert pytest.approx((-32768 / 8192.0) * GRAVITY_STANDARD_MPS2, rel=1e-4) == min_accel
