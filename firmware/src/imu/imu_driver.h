#pragma once

#include "config.h"
#include "types.h"
#include <Wire.h>

/**
 * @class ImuDriver
 * @brief High-reliability MPU6050 driver for ESP32 with burst I2C reads,
 * range configuration, physical unit conversion, and fault detection.
 */
class ImuDriver {
public:
    ImuDriver();
    ~ImuDriver() = default;

    /**
     * @brief Initialize I2C bus and MPU6050 sensor.
     * @param sda_pin GPIO pin for I2C data (default GPIO 21)
     * @param scl_pin GPIO pin for I2C clock (default GPIO 22)
     * @param i2c_freq Bus frequency in Hz (default 400kHz)
     * @param accel_range Full scale accelerometer range
     * @param gyro_range Full scale gyroscope range
     * @param dlpf Digital low pass filter selection
     * @param smplrt_div Sample rate divider (default 19 for 50 Hz with DLPF)
     * @return ImuStatus OK if successful, error code otherwise.
     */
    ImuStatus init(int sda_pin = CONFIG_I2C_SDA_PIN,
                   int scl_pin = CONFIG_I2C_SCL_PIN,
                   uint32_t i2c_freq = CONFIG_I2C_FREQ_HZ,
                   AccelRange accel_range = AccelRange::RANGE_4G,
                   GyroRange gyro_range = GyroRange::RANGE_500_DPS,
                   DlpfFilter dlpf = DlpfFilter::DLPF_44HZ,
                   uint8_t smplrt_div = MPU6050_DEFAULT_SMPLRT_DIV);

    /**
     * @brief Read back and verify configuration registers (SMPLRT_DIV, CONFIG/DLPF).
     * @param[out] smplrt_div Register 0x19 readback
     * @param[out] dlpf_cfg Register 0x1A readback
     * @return ImuStatus OK if read succeeded, error code otherwise.
     */
    ImuStatus readbackConfiguration(uint8_t& smplrt_div, uint8_t& dlpf_cfg);

    /**
     * @brief Perform synchronous burst read of 14 registers (Accel, Temp, Gyro).
     * @param[out] raw Structure to receive 16-bit raw sensor values.
     * @return ImuStatus OK if successful, error code otherwise.
     */
    ImuStatus readRaw(ImuRawData& raw);

    /**
     * @brief Read sensor and convert to physical SI units (m/s^2, deg/s, deg C).
     * @param[out] scaled Structure to receive physical unit measurements.
     * @return ImuStatus OK if successful, error code otherwise.
     */
    ImuStatus readScaled(ImuScaledData& scaled);

    /**
     * @brief Check whether sensor is currently responding and healthy.
     */
    bool isConnected() const;

    /**
     * @brief Get active detected I2C address (0x68 or 0x69).
     */
    uint8_t getI2CAddress() const;

    /**
     * @brief Convert raw accelerometer reading to m/s^2 based on active range.
     */
    float rawToAccelMps2(int16_t raw) const;

    /**
     * @brief Convert raw gyroscope reading to deg/s based on active range.
     */
    float rawToGyroDegS(int16_t raw) const;

    /**
     * @brief Convert raw temperature register to degrees Celsius.
     */
    static float rawToTemperatureC(int16_t raw);

    /**
     * @brief Set digital low pass filter.
     */
    ImuStatus setDLPF(DlpfFilter dlpf);

    /**
     * @brief Set sample rate divider (Sample Rate = Gyroscope Output Rate / (1 + divider)).
     */
    ImuStatus setSampleRateDivider(uint8_t divider);

private:
    uint8_t _i2c_addr;
    AccelRange _accel_range;
    GyroRange _gyro_range;
    float _accel_scale_lsb_per_g;
    float _gyro_scale_lsb_per_dps;

    uint32_t _consecutive_errors;
    bool _initialized;

    ImuStatus probeAddress();
    ImuStatus writeRegister(uint8_t reg, uint8_t value);
    ImuStatus readRegisters(uint8_t start_reg, uint8_t* buffer, size_t length);
    void updateScaleFactors();
};
