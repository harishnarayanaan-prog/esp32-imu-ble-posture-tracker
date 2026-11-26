#pragma once

#include "config.h"
#include "types.h"
#include <stdint.h>
#include <stdbool.h>

/**
 * @enum MountingOrientation
 * @brief Physical mounting orientation of the IMU sensor relative to the wearer.
 */
enum class MountingOrientation : uint8_t {
    UPRIGHT_BACK = 0, // Mounted vertically on upper thoracic spine (+Y up, +Z back, +X right)
    FLAT_BENCH   = 1  // Placed flat on bench/desk (+Z up against gravity, +X right, +Y forward)
};

/**
 * @class OrientationEstimator
 * @brief Fuses calibrated accelerometer and gyroscope streams via a complementary filter
 * to compute real-time pitch (flexion/extension) and roll (lateral tilt) angles.
 */
class OrientationEstimator {
public:
    /**
     * @brief Constructor
     * @param alpha Filter weighting coefficient (default: 0.96)
     * @param orientation Sensor mounting convention (default: UPRIGHT_BACK)
     */
    explicit OrientationEstimator(float alpha = COMPLEMENTARY_FILTER_ALPHA_DEFAULT,
                                  MountingOrientation orientation = MountingOrientation::UPRIGHT_BACK);

    /**
     * @brief Update orientation estimate with a new calibrated IMU sample.
     * @param sample Calibrated IMU data sample.
     * @return OrientationAngles Estimated pitch and roll in degrees.
     */
    OrientationAngles update(const ImuCalibratedData& sample);

    /**
     * @brief Reset filter state (clears integrated angles and timestamp history).
     */
    void reset();

    /**
     * @brief Reinitialize filter state immediately from current accelerometer orientation.
     * @param sample Calibrated IMU sample to seed the filter.
     */
    void reinitialize(const ImuCalibratedData& sample);

    /**
     * @brief Configure complementary filter alpha parameter.
     * @param alpha Weighting coefficient in range [0.80, 0.999]
     * @return true if valid and applied, false otherwise.
     */
    bool setAlpha(float alpha);

    /**
     * @brief Get active alpha value.
     */
    float getAlpha() const;

    /**
     * @brief Configure sensor mounting orientation convention.
     */
    void setMountingOrientation(MountingOrientation orientation);

    /**
     * @brief Get current mounting orientation.
     */
    MountingOrientation getMountingOrientation() const;

    /**
     * @brief Get last valid estimated angles.
     */
    OrientationAngles getAngles() const;

    /**
     * @brief Check whether estimator has received valid data and is initialized.
     */
    bool isInitialized() const;

    /**
     * @brief Compute accelerometer-derived pitch and roll angles directly.
     * @param ax Acceleration X in m/s^2
     * @param ay Acceleration Y in m/s^2
     * @param az Acceleration Z in m/s^2
     * @param[out] pitch_deg Computed pitch in degrees
     * @param[out] roll_deg Computed roll in degrees
     */
    void computeAccelAngles(float ax, float ay, float az, float& pitch_deg, float& roll_deg) const;

private:
    float _alpha;
    MountingOrientation _orientation;

    float _pitch_deg;
    float _roll_deg;
    uint32_t _last_timestamp_ms;
    bool _initialized;
    bool _last_valid;
};
