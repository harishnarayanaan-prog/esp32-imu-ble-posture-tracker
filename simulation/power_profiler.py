"""Low-Power Profiling and Energy Estimation Framework for Wearable Posture Tracker.

Evaluates how operating modes affect simulated energy consumption on ESP32 + MPU6050.
Measurement Boundary: REGULATED_3V3_RAIL (3.3 V system rail supplying ESP32 + MPU6050 on custom PCB).
NOTICE: This is an analytical software model based on manufacturer datasheets and
simulated state duration counters. It must NOT be confused with physical current measurements.
"""

from dataclasses import dataclass
from enum import Enum
import json
import math
from pathlib import Path
from typing import Dict, List, Optional, Any
import time


class PowerState(str, Enum):
    """Firmware / hardware operating power states."""
    ACTIVE_SENSOR = "ACTIVE_SENSOR"                     # CPU active @ 160MHz, I2C sampling MPU6050 @ 50 Hz
    BLE_ADVERTISING = "BLE_ADVERTISING"                 # Radio pulsing advertisements @ 100ms interval, IMU sleeping
    BLE_CONNECTED_IDLE = "BLE_CONNECTED_IDLE"           # BLE link active (connection interval ~50ms), IMU low power
    BLE_CONNECTED_STREAMING = "BLE_CONNECTED_STREAMING" # 50 Hz IMU + 10 Hz BLE notifications active
    LIGHT_SLEEP = "LIGHT_SLEEP"                         # ESP32 light sleep (CPU halted, RTC on, fast wake ~1ms)
    DEEP_SLEEP = "DEEP_SLEEP"                           # ESP32 deep sleep (ULP/RTC only, radio & main cores off)
    WAKEUP_TRANSITION = "WAKEUP_TRANSITION"             # Oscillator lock, sensor power-on settling (~20ms)


@dataclass
class PowerStateConfig:
    """Datasheet-derived baseline current consumption assumptions at regulated 3.3V rail."""
    current_mA: float
    description: str
    voltage_V: float = 3.3

    def __post_init__(self) -> None:
        if not math.isfinite(self.current_mA) or self.current_mA < 0.0:
            raise ValueError(f"Power state current_mA must be finite and >= 0, got {self.current_mA}")
        if not math.isfinite(self.voltage_V) or self.voltage_V <= 0.0:
            raise ValueError(f"Power state voltage_V must be finite and > 0, got {self.voltage_V}")


@dataclass
class OperatingProfile:
    """Operating profile defining duty cycles across power states summing to 1.0."""
    profile_id: str
    name: str
    description: str
    state_duty_cycles: Dict[PowerState, float]

    def __post_init__(self) -> None:
        if not self.state_duty_cycles:
            raise ValueError(f"OperatingProfile '{self.profile_id}' must define at least one power state")
        total = 0.0
        for state, duty in self.state_duty_cycles.items():
            if not math.isfinite(duty) or duty < 0.0 or duty > 1.0:
                raise ValueError(f"Invalid duty cycle {duty} for state {state} in profile '{self.profile_id}'")
            total += duty
        if abs(total - 1.0) > 1e-4:
            raise ValueError(
                f"Duty cycles for profile '{self.profile_id}' must sum to 1.0 (got {total:.6f})"
            )


CONFIG_FILE_PATH = Path(__file__).parent / "power_config.json"


def load_power_configuration(config_path: Path = CONFIG_FILE_PATH) -> Dict[str, Any]:
    """Loads documented hardware power assumptions and operating profiles from JSON config."""
    with open(config_path, "r", encoding="utf-8") as f:
        return json.load(f)


_RAW_CONFIG = load_power_configuration()
_BATTERY_CFG = _RAW_CONFIG["battery_and_regulator"]
_MODEL_META = _RAW_CONFIG["model_metadata"]

DEFAULT_MEASUREMENT_BOUNDARY: str = _MODEL_META["measurement_boundary"]
DEFAULT_RAIL_VOLTAGE_V: float = float(_BATTERY_CFG["regulated_rail_voltage_V"])
DEFAULT_BATTERY_CAPACITY_MAH: float = float(_BATTERY_CFG["battery_capacity_mAh"])
DEFAULT_USABLE_CAPACITY_FACTOR: float = float(_BATTERY_CFG["usable_capacity_factor"])
DEFAULT_LDO_EFFICIENCY: float = float(_BATTERY_CFG["nominal_ldo_voltage_efficiency"])

DEFAULT_POWER_CONFIG: Dict[PowerState, PowerStateConfig] = {
    PowerState(state_key): PowerStateConfig(
        current_mA=float(state_val["current_mA"]),
        description=str(state_val["description"]),
        voltage_V=DEFAULT_RAIL_VOLTAGE_V
    )
    for state_key, state_val in _RAW_CONFIG["power_states"].items()
}

STANDARD_PROFILES: Dict[str, OperatingProfile] = {
    pid: OperatingProfile(
        profile_id=pid,
        name=str(pdata["name"]),
        description=str(pdata["description"]),
        state_duty_cycles={
            PowerState(sk): float(sv)
            for sk, sv in pdata["state_duty_cycles"].items()
        }
    )
    for pid, pdata in _RAW_CONFIG["operating_profiles"].items()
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
    estimated_battery_life_hours: Optional[float]
    estimated_battery_life_days: Optional[float]
    state_breakdown: List[Dict[str, Any]]
    measurement_boundary: str = DEFAULT_MEASUREMENT_BOUNDARY
    regulator_efficiency: float = DEFAULT_LDO_EFFICIENCY
    is_simulated: bool = True
    notice: str = "SIMULATED POWER ESTIMATES — NOT PHYSICAL CURRENT MEASUREMENTS"


class PowerProfiler:
    """State machine tracker and analytical energy calculation engine."""

    def __init__(
        self,
        config: Optional[Dict[PowerState, PowerStateConfig]] = None,
        battery_capacity_mAh: float = DEFAULT_BATTERY_CAPACITY_MAH,
        usable_capacity_factor: float = DEFAULT_USABLE_CAPACITY_FACTOR,
        voltage_V: float = DEFAULT_RAIL_VOLTAGE_V,
        measurement_boundary: str = DEFAULT_MEASUREMENT_BOUNDARY,
        regulator_efficiency: float = DEFAULT_LDO_EFFICIENCY
    ):
        if not math.isfinite(battery_capacity_mAh) or battery_capacity_mAh <= 0.0:
            raise ValueError(f"battery_capacity_mAh must be > 0, got {battery_capacity_mAh}")
        if not math.isfinite(usable_capacity_factor) or usable_capacity_factor <= 0.0 or usable_capacity_factor > 1.0:
            raise ValueError(f"usable_capacity_factor must be in (0, 1.0], got {usable_capacity_factor}")
        if not math.isfinite(voltage_V) or voltage_V <= 0.0:
            raise ValueError(f"voltage_V must be > 0, got {voltage_V}")

        resolved_config = config if config is not None else DEFAULT_POWER_CONFIG
        for state, cfg in resolved_config.items():
            if not math.isfinite(cfg.current_mA) or cfg.current_mA < 0.0:
                raise ValueError(f"Invalid current {cfg.current_mA} mA for state {state}")
            if not math.isfinite(cfg.voltage_V) or cfg.voltage_V <= 0.0:
                raise ValueError(f"Invalid voltage {cfg.voltage_V} V for state {state}")

        self.config = resolved_config
        self.battery_capacity_mAh = battery_capacity_mAh
        self.usable_capacity_factor = usable_capacity_factor
        self.voltage_V = voltage_V
        self.measurement_boundary = measurement_boundary
        self.regulator_efficiency = regulator_efficiency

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
        """Calculates analytical energy consumption and battery life over a specified duration."""
        if not math.isfinite(duration_hours) or duration_hours <= 0.0:
            duration_hours = 24.0

        usable_capacity = self.battery_capacity_mAh * self.usable_capacity_factor

        avg_current_mA = 0.0
        state_breakdown = []

        for state, duty_cycle in profile.state_duty_cycles.items():
            cfg = self.config.get(state, DEFAULT_POWER_CONFIG[state])
            if not math.isfinite(cfg.current_mA) or cfg.current_mA < 0.0:
                raise ValueError(f"Negative or invalid current for state {state}: {cfg.current_mA}")

            state_hours = duration_hours * duty_cycle
            state_energy_mAh = cfg.current_mA * state_hours
            state_energy_mWh = state_energy_mAh * self.voltage_V
            avg_current_mA += cfg.current_mA * duty_cycle

            state_breakdown.append({
                "state": state.value,
                "duty_cycle_pct": round(duty_cycle * 100.0, 2),
                "duration_hours": round(state_hours, 4),
                "current_mA": cfg.current_mA,
                "energy_mAh": round(state_energy_mAh, 4),
                "energy_mWh": round(state_energy_mWh, 4),
                "description": cfg.description
            })

        total_energy_mAh = avg_current_mA * duration_hours
        total_energy_mWh = total_energy_mAh * self.voltage_V

        if avg_current_mA > 0.0:
            battery_life_hours: Optional[float] = round(usable_capacity / avg_current_mA, 1)
            battery_life_days: Optional[float] = round((usable_capacity / avg_current_mA) / 24.0, 2)
        else:
            # Zero load: avoid JSON-unsafe float("inf")
            battery_life_hours = None
            battery_life_days = None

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
            estimated_battery_life_hours=battery_life_hours,
            estimated_battery_life_days=battery_life_days,
            state_breakdown=state_breakdown,
            measurement_boundary=self.measurement_boundary,
            regulator_efficiency=self.regulator_efficiency,
        )

    def compare_all_profiles(self, duration_hours: float = 24.0) -> List[PowerReport]:
        """Generates comparative reports for all 5 standard operating profiles."""
        return [self.calculate_profile_report(p, duration_hours) for p in STANDARD_PROFILES.values()]


def format_power_report_csv(report: PowerReport) -> str:
    """Formats an analytical PowerReport into deterministic CSV with simulation notice header."""
    lines = [
        f"# {report.notice}",
        f"# profile_id={report.profile_id},boundary={report.measurement_boundary},voltage_V={report.supply_voltage_V},duration_h={report.simulation_duration_hours},avg_mA={report.average_current_mA},total_mAh={report.total_energy_mAh},total_mWh={report.total_energy_mWh},est_life_h={report.estimated_battery_life_hours}",
        "state,duty_cycle_pct,duration_hours,current_mA,energy_mAh,energy_mWh,description"
    ]
    for item in report.state_breakdown:
        desc = str(item["description"]).replace('"', '""')
        lines.append(
            f"{item['state']},{item['duty_cycle_pct']},{item['duration_hours']},"
            f"{item['current_mA']},{item['energy_mAh']},{item['energy_mWh']},\"{desc}\""
        )
    return "\n".join(lines) + "\n"

