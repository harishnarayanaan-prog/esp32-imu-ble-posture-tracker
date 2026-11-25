#include "imu_driver.h"
#include <Arduino.h>

ImuDriver::ImuDriver()
    : _i2c_addr(MPU6050_I2C_ADDR_PRIMARY),
      _accel_range(AccelRange::RANGE_4G),
      _gyro_range(GyroRange::RANGE_500_DPS),
      _accel_scale_lsb_per_g(8192.0f),
      _gyro_scale_lsb_per_dps(65.5f),
      _consecutive_errors(0),
      _initialized(false) {}

ImuStatus ImuDriver::init(int sda_pin,
                         int scl_pin,
                         uint32_t i2c_freq,
                         AccelRange accel_range,
                         GyroRange gyro_range,
                         DlpfFilter dlpf,
                         uint8_t smplrt_div) {
    _accel_range = accel_range;
    _gyro_range = gyro_range;
    _consecutive_errors = 0;
    _initialized = false;
    updateScaleFactors();

    // 1. Initialize Wire bus with configured pins and clock speed
    Wire.begin(sda_pin, scl_pin, i2c_freq);
    Wire.setTimeOut(CONFIG_I2C_TIMEOUT_MS);

    // 2. Probe device at primary address (0x68) or alternate address (0x69)
    ImuStatus probe_status = probeAddress();
    if (probe_status != ImuStatus::OK) {
        return probe_status;
    }

    // 3. Verify Device Identity Register (WHO_AM_I at 0x75)
    uint8_t who_am_i = 0;
    if (readRegisters(MPU6050_REG_WHO_AM_I, &who_am_i, 1) != ImuStatus::OK) {
        return ImuStatus::ERR_COMMUNICATION_TIMEOUT;
    }
    if (who_am_i != MPU6050_WHO_AM_I_VAL) {
        return ImuStatus::ERR_INVALID_WHO_AM_I;
    }

    // 4. Reset device registers to default state (Bit 7 of PWR_MGMT_1)
    writeRegister(MPU6050_REG_PWR_MGMT_1, 0x80);
    delay(100); // Allow internal power-on reset sequence to settle

    // 5. Wake device from sleep and select best clock source (PLL with X-axis gyroscope reference)
    // Register 0x6B: Bit 6 (SLEEP) = 0, Bits 2:0 (CLKSEL) = 001 (PLL X Gyro)
    if (writeRegister(MPU6050_REG_PWR_MGMT_1, 0x01) != ImuStatus::OK) {
        return ImuStatus::ERR_COMMUNICATION_TIMEOUT;
    }
    delay(15);

    // 6. Configure Accelerometer Full Scale Range
    if (writeRegister(MPU6050_REG_ACCEL_CONFIG, static_cast<uint8_t>(_accel_range)) != ImuStatus::OK) {
        return ImuStatus::ERR_INVALID_CONFIGURATION;
    }

    // 7. Configure Gyroscope Full Scale Range
    if (writeRegister(MPU6050_REG_GYRO_CONFIG, static_cast<uint8_t>(_gyro_range)) != ImuStatus::OK) {
        return ImuStatus::ERR_INVALID_CONFIGURATION;
    }

    // 8. Configure Digital Low Pass Filter (DLPF)
    if (setDLPF(dlpf) != ImuStatus::OK) {
        return ImuStatus::ERR_INVALID_CONFIGURATION;
    }

    // 9. Configure Sample Rate Divider (Register 0x19: 1000 / (1 + SMPLRT_DIV) = 50 Hz with SMPLRT_DIV=19)
    if (setSampleRateDivider(smplrt_div) != ImuStatus::OK) {
        return ImuStatus::ERR_INVALID_CONFIGURATION;
    }

    // 10. Explicit Register Readback Verification
    uint8_t rb_smplrt = 0xFF;
    uint8_t rb_dlpf = 0xFF;
    if (readbackConfiguration(rb_smplrt, rb_dlpf) != ImuStatus::OK) {
        return ImuStatus::ERR_INVALID_CONFIGURATION;
    }
    if (rb_smplrt != smplrt_div || rb_dlpf != static_cast<uint8_t>(dlpf)) {
        return ImuStatus::ERR_INVALID_CONFIGURATION;
    }

    _initialized = true;
    _consecutive_errors = 0;
    return ImuStatus::OK;
}

ImuStatus ImuDriver::probeAddress() {
    // Test primary address 0x68 (AD0 pulled LOW)
    Wire.beginTransmission(MPU6050_I2C_ADDR_PRIMARY);
    if (Wire.endTransmission() == 0) {
        _i2c_addr = MPU6050_I2C_ADDR_PRIMARY;
        return ImuStatus::OK;
    }

    // Test secondary address 0x69 (AD0 pulled HIGH)
    Wire.beginTransmission(MPU6050_I2C_ADDR_SECONDARY);
    if (Wire.endTransmission() == 0) {
        _i2c_addr = MPU6050_I2C_ADDR_SECONDARY;
        return ImuStatus::OK;
    }

    return ImuStatus::ERR_DEVICE_NOT_FOUND;
}

ImuStatus ImuDriver::readRaw(ImuRawData& raw) {
    raw.timestamp_ms = millis();
    raw.valid = false;

    if (!_initialized) {
        return ImuStatus::ERR_DISCONNECTED;
    }

    uint8_t buffer[MPU6050_BURST_READ_LEN];
    ImuStatus status = readRegisters(MPU6050_REG_ACCEL_XOUT_H, buffer, MPU6050_BURST_READ_LEN);

    if (status != ImuStatus::OK) {
        _consecutive_errors++;
        if (_consecutive_errors >= SENSOR_DISCONNECT_FAIL_LIMIT) {
            _initialized = false;
            return ImuStatus::ERR_DISCONNECTED;
        }
        return status;
    }

    // Successful read: reset consecutive error counter
    _consecutive_errors = 0;

    // Unpack big-endian register pairs into 16-bit signed integers
    raw.accel_x  = static_cast<int16_t>((buffer[0] << 8) | buffer[1]);
    raw.accel_y  = static_cast<int16_t>((buffer[2] << 8) | buffer[3]);
    raw.accel_z  = static_cast<int16_t>((buffer[4] << 8) | buffer[5]);
    raw.temp_raw = static_cast<int16_t>((buffer[6] << 8) | buffer[7]);
    raw.gyro_x   = static_cast<int16_t>((buffer[8] << 8) | buffer[9]);
    raw.gyro_y   = static_cast<int16_t>((buffer[10] << 8) | buffer[11]);
    raw.gyro_z   = static_cast<int16_t>((buffer[12] << 8) | buffer[13]);
    raw.valid    = true;

    return ImuStatus::OK;
}

ImuStatus ImuDriver::readScaled(ImuScaledData& scaled) {
    ImuRawData raw;
    ImuStatus status = readRaw(raw);

    scaled.timestamp_ms = raw.timestamp_ms;
    scaled.valid = raw.valid;

    if (status != ImuStatus::OK || !raw.valid) {
        // Do not fabricate zeros; preserve previous or flag invalid explicitly
        scaled.ax_mps2 = 0.0f;
        scaled.ay_mps2 = 0.0f;
        scaled.az_mps2 = 0.0f;
        scaled.gx_deg_s = 0.0f;
        scaled.gy_deg_s = 0.0f;
        scaled.gz_deg_s = 0.0f;
        scaled.temp_c = -999.0f; // Sentinel invalid temperature
        return status;
    }

    scaled.ax_mps2 = rawToAccelMps2(raw.accel_x);
    scaled.ay_mps2 = rawToAccelMps2(raw.accel_y);
    scaled.az_mps2 = rawToAccelMps2(raw.accel_z);
    scaled.gx_deg_s = rawToGyroDegS(raw.gyro_x);
    scaled.gy_deg_s = rawToGyroDegS(raw.gyro_y);
    scaled.gz_deg_s = rawToGyroDegS(raw.gyro_z);
    scaled.temp_c = rawToTemperatureC(raw.temp_raw);

    return ImuStatus::OK;
}

float ImuDriver::rawToAccelMps2(int16_t raw) const {
    // (raw / LSB_per_g) * 9.80665 m/s^2
    return (static_cast<float>(raw) / _accel_scale_lsb_per_g) * GRAVITY_STANDARD_MPS2;
}

float ImuDriver::rawToGyroDegS(int16_t raw) const {
    // (raw / LSB_per_deg_s)
    return static_cast<float>(raw) / _gyro_scale_lsb_per_dps;
}

float ImuDriver::rawToTemperatureC(int16_t raw) {
    // MPU6050 Datasheet formula: Temp = (TEMP_OUT / 340) + 36.53
    return (static_cast<float>(raw) / MPU6050_TEMP_SENSITIVITY) + MPU6050_TEMP_OFFSET_DEG_C;
}

bool ImuDriver::isConnected() const {
    return _initialized && (_consecutive_errors < SENSOR_DISCONNECT_FAIL_LIMIT);
}

uint8_t ImuDriver::getI2CAddress() const {
    return _i2c_addr;
}

ImuStatus ImuDriver::setDLPF(DlpfFilter dlpf) {
    return writeRegister(MPU6050_REG_CONFIG, static_cast<uint8_t>(dlpf));
}

ImuStatus ImuDriver::setSampleRateDivider(uint8_t divider) {
    return writeRegister(MPU6050_REG_SMPLRT_DIV, divider);
}

ImuStatus ImuDriver::readbackConfiguration(uint8_t& smplrt_div, uint8_t& dlpf_cfg) {
    ImuStatus status = readRegisters(MPU6050_REG_SMPLRT_DIV, &smplrt_div, 1);
    if (status != ImuStatus::OK) {
        return status;
    }
    status = readRegisters(MPU6050_REG_CONFIG, &dlpf_cfg, 1);
    if (status != ImuStatus::OK) {
        return status;
    }
    return ImuStatus::OK;
}

ImuStatus ImuDriver::writeRegister(uint8_t reg, uint8_t value) {
    Wire.beginTransmission(_i2c_addr);
    Wire.write(reg);
    Wire.write(value);
    uint8_t err = Wire.endTransmission();
    if (err != 0) {
        return ImuStatus::ERR_COMMUNICATION_TIMEOUT;
    }
    return ImuStatus::OK;
}

ImuStatus ImuDriver::readRegisters(uint8_t start_reg, uint8_t* buffer, size_t length) {
    Wire.beginTransmission(_i2c_addr);
    Wire.write(start_reg);
    if (Wire.endTransmission(false) != 0) { // Repeated start
        return ImuStatus::ERR_COMMUNICATION_TIMEOUT;
    }

    size_t received = Wire.requestFrom(_i2c_addr, static_cast<uint8_t>(length));
    if (received != length) {
        return ImuStatus::ERR_BURST_READ_FAILED;
    }

    for (size_t i = 0; i < length; ++i) {
        buffer[i] = Wire.read();
    }
    return ImuStatus::OK;
}

void ImuDriver::updateScaleFactors() {
    switch (_accel_range) {
        case AccelRange::RANGE_2G:  _accel_scale_lsb_per_g = 16384.0f; break;
        case AccelRange::RANGE_4G:  _accel_scale_lsb_per_g = 8192.0f;  break;
        case AccelRange::RANGE_8G:  _accel_scale_lsb_per_g = 4096.0f;  break;
        case AccelRange::RANGE_16G: _accel_scale_lsb_per_g = 2048.0f;  break;
    }

    switch (_gyro_range) {
        case GyroRange::RANGE_250_DPS:  _gyro_scale_lsb_per_dps = 131.0f; break;
        case GyroRange::RANGE_500_DPS:  _gyro_scale_lsb_per_dps = 65.5f;  break;
        case GyroRange::RANGE_1000_DPS: _gyro_scale_lsb_per_dps = 32.8f;  break;
        case GyroRange::RANGE_2000_DPS: _gyro_scale_lsb_per_dps = 16.4f;  break;
    }
}
