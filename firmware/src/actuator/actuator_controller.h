#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "../include/types.h"
#include "../include/config.h"

/**
 * @file actuator_controller.h
 * @brief Actuator interface and controller for buzzer and haptic feedback.
 */

class IActuatorHardware {
public:
    virtual ~IActuatorHardware() = default;
    virtual void setBuzzer(bool on, uint16_t freq_hz = 0) = 0;
    virtual void setHaptic(bool on) = 0;
};

class SimulatedActuatorHardware : public IActuatorHardware {
public:
    SimulatedActuatorHardware() : _buzzer(false), _haptic(false), _freq(0) {}
    void setBuzzer(bool on, uint16_t freq_hz = 0) override {
        _buzzer = on;
        _freq = on ? freq_hz : 0;
    }
    void setHaptic(bool on) override {
        _haptic = on;
    }

    bool isBuzzerOn() const { return _buzzer; }
    bool isHapticOn() const { return _haptic; }
    uint16_t getBuzzerFreq() const { return _freq; }

private:
    bool _buzzer;
    bool _haptic;
    uint16_t _freq;
};

class ActuatorController {
public:
    explicit ActuatorController(IActuatorHardware* hw = nullptr);

    void setHardware(IActuatorHardware* hw) { _hw = hw; }
    void trigger(AlertType type, uint32_t timestamp_ms);
    void updateTimers(uint32_t current_time_ms);

    const ActuatorState& getState() const { return _state; }
    bool isBuzzerActive() const { return _state.buzzer_active; }
    bool isHapticActive() const { return _state.haptic_active; }

private:
    IActuatorHardware* _hw;
    ActuatorState _state;
};
