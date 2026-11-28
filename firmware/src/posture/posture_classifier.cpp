#include "posture_classifier.h"

PostureClassifier::PostureClassifier(const PostureConfig& config)
    : _config(config),
      _active_state(PostureState::UNKNOWN),
      _candidate_state(PostureState::UNKNOWN),
      _state_entry_time_ms(0),
      _candidate_start_time_ms(0),
      _last_timestamp_ms(0),
      _has_valid_orientation(false) {}

void PostureClassifier::reset() {
    _active_state = PostureState::UNKNOWN;
    _candidate_state = PostureState::UNKNOWN;
    _state_entry_time_ms = 0;
    _candidate_start_time_ms = 0;
    _last_timestamp_ms = 0;
    _has_valid_orientation = false;
}

PostureState PostureClassifier::getState() const {
    return _active_state;
}

PostureState PostureClassifier::getCandidateState() const {
    return _candidate_state;
}

const PostureConfig& PostureClassifier::getConfig() const {
    return _config;
}

void PostureClassifier::setConfig(const PostureConfig& config) {
    _config = config;
}

const char* PostureClassifier::stateToString(PostureState state) {
    switch (state) {
        case PostureState::NEUTRAL:        return "NEUTRAL";
        case PostureState::FORWARD_SLOUCH: return "FORWARD_SLOUCH";
        case PostureState::LEFT_LEAN:      return "LEFT_LEAN";
        case PostureState::RIGHT_LEAN:     return "RIGHT_LEAN";
        case PostureState::UNKNOWN:
        default:                           return "UNKNOWN";
    }
}

PostureState PostureClassifier::evaluateInstantaneousCandidate(float pitch_deg, float roll_deg) const {
    // Apply hysteresis based on the current active state
    switch (_active_state) {
        case PostureState::FORWARD_SLOUCH:
            // Need pitch to drop below exit threshold to leave slouch
            if (pitch_deg < _config.slouch_exit_deg) {
                // Check if transitioning directly into a lateral lean
                if (roll_deg > _config.lean_enter_deg) return PostureState::RIGHT_LEAN;
                if (roll_deg < -_config.lean_enter_deg) return PostureState::LEFT_LEAN;
                return PostureState::NEUTRAL;
            }
            return PostureState::FORWARD_SLOUCH;

        case PostureState::RIGHT_LEAN:
            // Need roll to drop below exit threshold to leave right lean
            if (roll_deg < _config.lean_exit_deg) {
                if (pitch_deg > _config.slouch_enter_deg) return PostureState::FORWARD_SLOUCH;
                if (roll_deg < -_config.lean_enter_deg) return PostureState::LEFT_LEAN;
                return PostureState::NEUTRAL;
            }
            return PostureState::RIGHT_LEAN;

        case PostureState::LEFT_LEAN:
            // Need roll to rise above negative exit threshold to leave left lean
            if (roll_deg > -_config.lean_exit_deg) {
                if (pitch_deg > _config.slouch_enter_deg) return PostureState::FORWARD_SLOUCH;
                if (roll_deg > _config.lean_enter_deg) return PostureState::RIGHT_LEAN;
                return PostureState::NEUTRAL;
            }
            return PostureState::LEFT_LEAN;

        case PostureState::NEUTRAL:
        case PostureState::UNKNOWN:
        default:
            // Evaluate entry thresholds
            if (pitch_deg > _config.slouch_enter_deg) {
                return PostureState::FORWARD_SLOUCH;
            }
            if (roll_deg > _config.lean_enter_deg) {
                return PostureState::RIGHT_LEAN;
            }
            if (roll_deg < -_config.lean_enter_deg) {
                return PostureState::LEFT_LEAN;
            }
            return PostureState::NEUTRAL;
    }
}

PostureReading PostureClassifier::update(const OrientationAngles& angles) {
    _last_timestamp_ms = angles.timestamp_ms;

    // Handle invalid sensor or orientation data
    if (!angles.valid) {
        // Do not falsely report neutral; maintain state or flag invalid
        return {
            _active_state == PostureState::UNKNOWN ? PostureState::UNKNOWN : _active_state,
            angles.pitch_deg,
            angles.roll_deg,
            angles.timestamp_ms,
            0,
            false
        };
    }

    _has_valid_orientation = true;

    // Determine instantaneous candidate state using hysteresis rules
    PostureState instantaneous = evaluateInstantaneousCandidate(angles.pitch_deg, angles.roll_deg);

    // Initial transition out of UNKNOWN: seed active state immediately once orientation is available
    if (_active_state == PostureState::UNKNOWN) {
        _active_state = instantaneous;
        _candidate_state = instantaneous;
        _state_entry_time_ms = angles.timestamp_ms;
        _candidate_start_time_ms = angles.timestamp_ms;
        return {_active_state, angles.pitch_deg, angles.roll_deg, angles.timestamp_ms, 0, true};
    }

    // Dwell time filtering
    if (instantaneous != _active_state) {
        if (instantaneous != _candidate_state) {
            // New candidate entered: start dwell timer
            _candidate_state = instantaneous;
            _candidate_start_time_ms = angles.timestamp_ms;
        }

        uint32_t candidate_duration = (angles.timestamp_ms >= _candidate_start_time_ms)
                                      ? (angles.timestamp_ms - _candidate_start_time_ms)
                                      : 0;

        if (candidate_duration >= _config.dwell_time_ms) {
            // Candidate sustained long enough: official state transition
            _active_state = _candidate_state;
            _state_entry_time_ms = _candidate_start_time_ms;
        }
    } else {
        // Candidate matches active state: reset candidate
        _candidate_state = _active_state;
        _candidate_start_time_ms = angles.timestamp_ms;
    }

    uint32_t active_dwell_ms = (angles.timestamp_ms >= _state_entry_time_ms)
                               ? (angles.timestamp_ms - _state_entry_time_ms)
                               : 0;

    return {
        _active_state,
        angles.pitch_deg,
        angles.roll_deg,
        angles.timestamp_ms,
        active_dwell_ms,
        true
    };
}
