"""Low-Power Profiling and Energy Estimation Framework for Wearable Posture Tracker.

Evaluates how operating modes affect simulated energy consumption on ESP32 + MPU6050.
NOTICE: This is an analytical software model based on manufacturer datasheets and
simulated state duration counters. It must NOT be confused with physical current measurements.
"""

from dataclasses import dataclass, field
from enum import Enum
from typing import Dict, List, Optional, Any
import time


class PowerState(str, Enum):
    """Firmware / hardware operating power states."""
    ACTIVE_SENSOR = "ACTIVE_SENSOR"                     # CPU active @ 160/240MHz, I2C sampling MPU6050 @ 50 Hz
    BLE_ADVERTISING = "BLE_ADVERTISING"                 # Radio pulsing advertisements @ 100ms interval, IMU sleeping/intermittent
    BLE_CONNECTED_IDLE = "BLE_CONNECTED_IDLE"           # BLE link active (connection interval ~50ms), IMU low power
    BLE_CONNECTED_STREAMING = "BLE_CONNECTED_STREAMING" # 50 Hz IMU + 10 Hz BLE notifications active
    LIGHT_SLEEP = "LIGHT_SLEEP"                         # ESP32 light sleep (CPU halted, RTC on, fast wake ~1ms)
    DEEP_SLEEP = "DEEP_SLEEP"                           # ESP32 deep sleep (ULP/RTC only, radio & main cores off)
    WAKEUP_TRANSITION = "WAKEUP_TRANSITION"             # Oscillator lock, sensor power-on settling (~20ms)


@dataclass
class PowerStateConfig:
    """Datasheet-derived baseline current consumption assumptions at 3.3V."""
    current_mA: float
    description: str
    voltage_V: float = 3.3


# Default current estimates based on Espressif ESP32-WROOM-32 & InvenSense MPU6050 datasheets
DEFAULT_POWER_CONFIG: Dict[PowerState, PowerStateConfig] = {
    PowerState.ACTIVE_SENSOR: PowerStateConfig(
        current_mA=55.0,  # ESP32 ~45-50mA (CPU active 160MHz) + MPU6050 ~3.8mA
        description="CPU 160MHz active, I2C active, MPU6050 50Hz DLPF sampling"
    ),
    PowerState.BLE_ADVERTISING: PowerStateConfig(
        current_mA=40.0,  # Periodic TX bursts (~130mA peak averaged over 100ms) + base
        description="ESP32 BLE advertising radio bursts every 100ms"
    ),
    PowerState.BLE_CONNECTED_IDLE: PowerStateConfig(
        current_mA=28.0,  # Connection maintenance without active IMU streaming
        description="BLE connection maintained, IMU in low-power cycle mode"
    ),
    PowerState.BLE_CONNECTED_STREAMING: PowerStateConfig(
        current_mA=68.0,  # 50 Hz IMU acquisition + fusion + 10 Hz BLE GATT notifications
        description="Full pipeline: 50Hz IMU + orientation/posture + 10Hz BLE notifications"
    ),
    PowerState.LIGHT_SLEEP: PowerStateConfig(
        current_mA=2.5,   # ESP32 light sleep ~0.8mA + MPU6050 standby/cycle ~0.05mA + LDO quiescent ~1.5mA
        description="ESP32 light sleep (clock gated, RAM preserved) + board LDO"
    ),
    PowerState.DEEP_SLEEP: PowerStateConfig(
        current_mA=0.15,  # ESP32 deep sleep ~10-15uA + board regulator/quiescent ~120-130uA
        description="ESP32 deep sleep (RTC/ULP only, RAM preserved in RTC fast/slow)"
    ),
    PowerState.WAKEUP_TRANSITION: PowerStateConfig(
        current_mA=45.0,  # Boot/wake transient spike (~15-20ms)
        description="Wakeup PLL lock, crystal stabilization, MPU6050 power-up"
    ),
}


@dataclass
class OperatingProfile:
    """Operating profile defining duty cycles across power states over a fixed cycle."""
    profile_id: str
    name: str
    description: str
    state_duty_cycles: Dict[PowerState, float]  # Fractions summing to 1.0


# 5 Standard Operating Profiles for comparison
STANDARD_PROFILES: Dict[str, OperatingProfile] = {
    "continuous_streaming": OperatingProfile(
        profile_id="continuous_streaming",
        name="Continuous Streaming",
        description="Full 50 Hz IMU + continuous 10 Hz BLE notifications (Default Day 5-7 mode)",
        state_duty_cycles={
            PowerState.BLE_CONNECTED_STREAMING: 0.95,
            PowerState.ACTIVE_SENSOR: 0.05,
        }
    ),
    "ble_connected_reduced": OperatingProfile(
        profile_id="ble_connected_reduced",
        name="Connected with Reduced Update Rate",
        description="50 Hz sensor pipeline with 2 Hz notifications and aggressive light sleep between bursts",
        state_duty_cycles={
            PowerState.BLE_CONNECTED_STREAMING: 0.25,
            PowerState.BLE_CONNECTED_IDLE: 0.25,
            PowerState.LIGHT_SLEEP: 0.50,
        }
    ),
    "intermittent_sensor_sampling": OperatingProfile(
        profile_id="intermittent_sensor_sampling",
        name="Intermittent Sensor Sampling",
        description="Wake 1 second every 5 seconds to assess posture, then sleep if neutral",
        state_duty_cycles={
            PowerState.ACTIVE_SENSOR: 0.20,
            PowerState.LIGHT_SLEEP: 0.75,
            PowerState.WAKEUP_TRANSITION: 0.05,
        }
    ),
    "advertising_periodic_wakeup": OperatingProfile(
        profile_id="advertising_periodic_wakeup",
        name="Advertising with Periodic Wakeup",
        description="Unconnected device broadcasting beacons with periodic motion-threshold checks",
        state_duty_cycles={
            PowerState.BLE_ADVERTISING: 0.15,
            PowerState.LIGHT_SLEEP: 0.80,
            PowerState.WAKEUP_TRANSITION: 0.05,
        }
    ),
    "deep_sleep_dominated": OperatingProfile(
        profile_id="deep_sleep_dominated",
        name="Deep-Sleep Dominated",
        description="Wearer sitting still; motion interrupt (MPU6050 WOM) wakes ESP32 from deep sleep",
        state_duty_cycles={
            PowerState.ACTIVE_SENSOR: 0.05,
            PowerState.DEEP_SLEEP: 0.93,
            PowerState.WAKEUP_TRANSITION: 0.02,
        }
    ),
}


@dataclass
class PowerReport:
    """Comprehensive analytical energy and battery life report."""
    profile_id: str
    profile_name: str
    simulation_duration_hours: float
    battery_capacity_mAh: float
    usable_capacity_factor: float
    usable_capacity_mAh: float
    supply_voltage_V: float
    average_current_mA: float
    total_energy_mAh: float
    total_energy_mWh: float
    estimated_battery_life_hours: float
    estimated_battery_life_days: float
    state_breakdown: List[Dict[str, Any]]
    is_simulated: bool = True
    notice: str = "SIMULATED POWER ESTIMATES — NOT PHYSICAL CURRENT MEASUREMENTS"


class PowerProfiler:
    """State machine tracker and energy calculation engine."""

    def __init__(
        self,
        config: Optional[Dict[PowerState, PowerStateConfig]] = None,
        battery_capacity_mAh: float = 350.0,     # Typical wearable 350mAh 3.7V LiPo
        usable_capacity_factor: float = 0.85,    # 85% usable (cutoff at 3.3V LDO dropout)
        voltage_V: float = 3.3
    ):
        self.config = config or DEFAULT_POWER_CONFIG
        self.battery_capacity_mAh = battery_capacity_mAh
        self.usable_capacity_factor = usable_capacity_factor
        self.voltage_V = voltage_V

        self.current_state = PowerState.BLE_CONNECTED_STREAMING
        self.state_durations_sec: Dict[PowerState, float] = {s: 0.0 for s in PowerState}
        self.state_transitions: Dict[PowerState, int] = {s: 0 for s in PowerState}
        self.last_transition_time_sec = time.time()
        self.active_profile_id = "continuous_streaming"

    def transition_to(self, new_state: PowerState, timestamp_sec: Optional[float] = None) -> None:
        """Transitions to a new power state, accumulating elapsed duration."""
        now = timestamp_sec if timestamp_sec is not None else time.time()
        elapsed = max(0.0, now - self.last_transition_time_sec)
        self.state_durations_sec[self.current_state] += elapsed
        self.state_transitions[new_state] += 1
        self.current_state = new_state
        self.last_transition_time_sec = now

    def calculate_profile_report(
        self,
        profile: OperatingProfile,
        duration_hours: float = 24.0
    ) -> PowerReport:
        """Calculates energy consumption and battery life for a defined profile over fixed hours."""
        if duration_hours <= 0:
            duration_hours = 24.0

        usable_capacity = self.battery_capacity_mAh * self.usable_capacity_factor

        # Calculate weighted average current
        avg_current_mA = 0.0
        state_breakdown = []

        for state, duty_cycle in profile.state_duty_cycles.items():
            cfg = self.config.get(state, DEFAULT_POWER_CONFIG[state])
            state_hours = duration_hours * duty_cycle
            state_energy_mAh = cfg.current_mA * state_hours
            state_energy_mWh = state_energy_mAh * self.voltage_V
            weighted_current = cfg.current_mA * duty_cycle
            avg_current_mA += weighted_current

            state_breakdown.append({
                "state": state.value,
                "duty_cycle_pct": round(duty_cycle * 100.0, 1),
                "duration_hours": round(state_hours, 2),
                "current_mA": cfg.current_mA,
                "energy_mAh": round(state_energy_mAh, 3),
                "energy_mWh": round(state_energy_mWh, 3),
                "description": cfg.description
            })

        total_energy_mAh = avg_current_mA * duration_hours
        total_energy_mWh = total_energy_mAh * self.voltage_V

        if avg_current_mA > 0:
            battery_life_hours = usable_capacity / avg_current_mA
            battery_life_days = battery_life_hours / 24.0
        else:
            battery_life_hours = float("inf")
            battery_life_days = float("inf")

        return PowerReport(
            profile_id=profile.profile_id,
            profile_name=profile.name,
            simulation_duration_hours=duration_hours,
            battery_capacity_mAh=self.battery_capacity_mAh,
            usable_capacity_factor=self.usable_capacity_factor,
            usable_capacity_mAh=round(usable_capacity, 2),
            supply_voltage_V=self.voltage_V,
            average_current_mA=round(avg_current_mA, 2),
            total_energy_mAh=round(total_energy_mAh, 2),
            total_energy_mWh=round(total_energy_mWh, 2),
            estimated_battery_life_hours=round(battery_life_hours, 1),
            estimated_battery_life_days=round(battery_life_days, 2),
            state_breakdown=state_breakdown
        )

    def compare_all_profiles(self, duration_hours: float = 24.0) -> List[PowerReport]:
        """Generates comparative reports for all 5 standard operating profiles."""
        return [self.calculate_profile_report(p, duration_hours) for p in STANDARD_PROFILES.values()]
