#pragma once

#include "config.h"
#include "types.h"
#include <stdint.h>
#include <stdbool.h>

/**
 * @struct PostureConfig
 * @brief Configurable angular thresholds and dwell timing for posture classification.
 * Note: These are engineering thresholds for a wearable research prototype,
 * not medically certified clinical posture diagnostics.
 */
struct PostureConfig {
    float slouch_enter_deg; // Pitch angle to trigger forward slouch (default: 15.0 deg)
    float slouch_exit_deg;  // Pitch angle to exit slouch into neutral (default: 10.0 deg)
    float lean_enter_deg;   // Roll angle magnitude to trigger lateral lean (default: 12.0 deg)
    float lean_exit_deg;    // Roll angle magnitude to exit lean into neutral (default: 8.0 deg)
    uint32_t dwell_time_ms; // Minimum sustained duration in candidate state before state change (default: 1500 ms)
};

/**
 * @class PostureClassifier
 * @brief Robust posture state machine with hysteresis thresholds and dwell-time filtering
 * to classify user posture into NEUTRAL, FORWARD_SLOUCH, LEFT_LEAN, RIGHT_LEAN, or UNKNOWN.
 */
class PostureClassifier {
public:
    /**
     * @brief Constructor
     * @param config Optional posture threshold configuration.
     */
    explicit PostureClassifier(const PostureConfig& config = {
        POSTURE_SLOUCH_ENTER_DEG,
        POSTURE_SLOUCH_EXIT_DEG,
        POSTURE_LEAN_ENTER_DEG,
        POSTURE_LEAN_EXIT_DEG,
        POSTURE_DWELL_TIME_MS
    });

    /**
     * @brief Process an orientation estimate and evaluate posture state transitions.
     * @param angles Latest pitch and roll angles with timestamp.
     * @return PostureReading Current classified state, dwell duration, and telemetry.
     */
    PostureReading update(const OrientationAngles& angles);

    /**
     * @brief Reset classifier to startup UNKNOWN state.
     */
    void reset();

    /**
     * @brief Get active posture state.
     */
    PostureState getState() const;

    /**
     * @brief Get candidate posture being evaluated during dwell window.
     */
    PostureState getCandidateState() const;

    /**
     * @brief Get current configuration parameters.
     */
    const PostureConfig& getConfig() const;

    /**
     * @brief Update configuration thresholds.
     */
    void setConfig(const PostureConfig& config);

    /**
     * @brief Convert PostureState enum to human-readable string.
     */
    static const char* stateToString(PostureState state);

private:
    PostureConfig _config;

    PostureState _active_state;
    PostureState _candidate_state;

    uint32_t _state_entry_time_ms;
    uint32_t _candidate_start_time_ms;
    uint32_t _last_timestamp_ms;
    bool _has_valid_orientation;

    PostureState evaluateInstantaneousCandidate(float pitch_deg, float roll_deg) const;
};
