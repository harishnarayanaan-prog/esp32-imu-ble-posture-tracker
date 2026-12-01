"""Unit and Integration Tests for Low-Power Profiling Framework & Battery Life Estimation."""

import pytest
from simulation.power_profiler import (
    PowerState,
    PowerStateConfig,
    PowerProfiler,
    DEFAULT_POWER_CONFIG,
    STANDARD_PROFILES,
    OperatingProfile,
    PowerReport,
    format_power_report_csv,
    load_power_configuration
)


def test_power_state_transition_accounting():
    profiler = PowerProfiler()
    t0 = 1000.0
    profiler.last_transition_time_sec = t0

    # Stay in BLE_CONNECTED_STREAMING for 10 seconds, then transition to LIGHT_SLEEP
    profiler.transition_to(PowerState.LIGHT_SLEEP, timestamp_sec=t0 + 10.0)
    assert profiler.current_state == PowerState.LIGHT_SLEEP
    assert profiler.state_durations_sec[PowerState.BLE_CONNECTED_STREAMING] == 10.0
    assert profiler.state_transitions[PowerState.LIGHT_SLEEP] == 1

    # Stay in LIGHT_SLEEP for 50 seconds, then transition to ACTIVE_SENSOR
    profiler.transition_to(PowerState.ACTIVE_SENSOR, timestamp_sec=t0 + 60.0)
    assert profiler.current_state == PowerState.ACTIVE_SENSOR
    assert profiler.state_durations_sec[PowerState.LIGHT_SLEEP] == 50.0
    assert profiler.state_transitions[PowerState.ACTIVE_SENSOR] == 1


def test_continuous_streaming_profile_energy_calculation():
    profiler = PowerProfiler(battery_capacity_mAh=350.0, usable_capacity_factor=0.85)
    profile = STANDARD_PROFILES["continuous_streaming"]

    # 24 hour simulation
    report = profiler.calculate_profile_report(profile, duration_hours=24.0)

    assert report.profile_id == "continuous_streaming"
    assert report.usable_capacity_mAh == pytest.approx(297.5, 0.1)

    # In continuous streaming: 95% at 68mA + 5% at 55mA = 64.6 + 2.75 = 67.35 mA
    expected_avg_current = 0.95 * 68.0 + 0.05 * 55.0
    assert report.average_current_mA == pytest.approx(expected_avg_current, 0.1)

    # 24h energy = 67.35mA * 24h = 1616.4 mAh
    assert report.total_energy_mAh == pytest.approx(expected_avg_current * 24.0, 1.0)

    # Battery life on 297.5 usable mAh: ~4.4 hours
    expected_life_hours = 297.5 / expected_avg_current
    assert report.estimated_battery_life_hours == pytest.approx(expected_life_hours, 0.2)


def test_deep_sleep_dominated_profile_longevity():
    profiler = PowerProfiler(battery_capacity_mAh=350.0, usable_capacity_factor=0.85)
    profile = STANDARD_PROFILES["deep_sleep_dominated"]

    report = profiler.calculate_profile_report(profile, duration_hours=24.0)

    # Deep sleep dominated average current is very low (< 5mA)
    assert report.average_current_mA < 5.0

    # Battery life should be multiple days
    assert report.estimated_battery_life_days > 2.0


def test_identical_duration_profile_comparisons():
    profiler = PowerProfiler()
    reports = profiler.compare_all_profiles(duration_hours=24.0)

    assert len(reports) == 5
    profile_ids = [r.profile_id for r in reports]
    assert "continuous_streaming" in profile_ids
    assert "ble_connected_reduced" in profile_ids
    assert "intermittent_sensor_sampling" in profile_ids
    assert "advertising_periodic_wakeup" in profile_ids
    assert "deep_sleep_dominated" in profile_ids

    # Verify monotonic ranking: continuous streaming consumes more than deep sleep dominated
    streaming_rep = next(r for r in reports if r.profile_id == "continuous_streaming")
    deep_sleep_rep = next(r for r in reports if r.profile_id == "deep_sleep_dominated")
    assert streaming_rep.average_current_mA > deep_sleep_rep.average_current_mA
    assert streaming_rep.estimated_battery_life_hours < deep_sleep_rep.estimated_battery_life_hours


def test_zero_or_negative_duration_handling():
    profiler = PowerProfiler()
    profile = STANDARD_PROFILES["continuous_streaming"]
    # Falls back to default 24h
    report = profiler.calculate_profile_report(profile, duration_hours=-5.0)
    assert report.simulation_duration_hours == 24.0


def test_state_duty_cycle_summation():
    """Verify state breakdown duty cycles sum to 100%."""
    profiler = PowerProfiler()
    for profile in STANDARD_PROFILES.values():
        report = profiler.calculate_profile_report(profile, duration_hours=24.0)
        total_pct = sum(item["duty_cycle_pct"] for item in report.state_breakdown)
        assert total_pct == pytest.approx(100.0, 0.5)


def test_invalid_duty_cycles_rejected():
    """Invalid duty cycle sums, negative values, >1.0 values, and empty maps must raise ValueError."""
    with pytest.raises(ValueError, match="sum to 1.0"):
        OperatingProfile("bad_sum", "Bad Sum", "Does not sum to 1", {
            PowerState.ACTIVE_SENSOR: 0.5,
            PowerState.LIGHT_SLEEP: 0.2,
        })

    with pytest.raises(ValueError, match="Invalid duty cycle"):
        OperatingProfile("neg_duty", "Neg Duty", "Negative fraction", {
            PowerState.ACTIVE_SENSOR: -0.1,
            PowerState.LIGHT_SLEEP: 1.1,
        })

    with pytest.raises(ValueError, match="at least one power state"):
        OperatingProfile("empty_duty", "Empty", "Empty", {})


def test_negative_current_rejected():
    """Negative current draw must raise ValueError."""
    with pytest.raises(ValueError, match="current_mA"):
        PowerStateConfig(current_mA=-1.5, description="Invalid negative current")

    bad_cfg = dict(DEFAULT_POWER_CONFIG)
    bad_cfg[PowerState.LIGHT_SLEEP] = PowerStateConfig.__new__(PowerStateConfig)
    object.__setattr__(bad_cfg[PowerState.LIGHT_SLEEP], "current_mA", -2.0)
    object.__setattr__(bad_cfg[PowerState.LIGHT_SLEEP], "description", "bad")
    object.__setattr__(bad_cfg[PowerState.LIGHT_SLEEP], "voltage_V", 3.3)
    with pytest.raises(ValueError, match="Invalid current"):
        PowerProfiler(config=bad_cfg)


def test_zero_current_handling():
    """Zero current profile yields 0 energy consumed and JSON-safe None battery life."""
    zero_cfg = {s: PowerStateConfig(current_mA=0.0, description="Zero load") for s in PowerState}
    profiler = PowerProfiler(config=zero_cfg)
    report = profiler.calculate_profile_report(STANDARD_PROFILES["continuous_streaming"], duration_hours=24.0)

    assert report.average_current_mA == 0.0
    assert report.total_energy_mAh == 0.0
    assert report.total_energy_mWh == 0.0
    assert report.estimated_battery_life_hours is None
    assert report.estimated_battery_life_days is None


def test_zero_duration_handling():
    """Zero duration falls back safely to 24.0h without division errors."""
    profiler = PowerProfiler()
    report = profiler.calculate_profile_report(STANDARD_PROFILES["deep_sleep_dominated"], duration_hours=0.0)
    assert report.simulation_duration_hours == 24.0
    assert report.total_energy_mAh > 0.0


def test_invalid_battery_capacity_and_usable_factor():
    """Zero/negative battery capacity or invalid usable factor must raise ValueError."""
    with pytest.raises(ValueError, match="battery_capacity_mAh"):
        PowerProfiler(battery_capacity_mAh=0.0)
    with pytest.raises(ValueError, match="battery_capacity_mAh"):
        PowerProfiler(battery_capacity_mAh=-350.0)
    with pytest.raises(ValueError, match="usable_capacity_factor"):
        PowerProfiler(usable_capacity_factor=0.0)
    with pytest.raises(ValueError, match="usable_capacity_factor"):
        PowerProfiler(usable_capacity_factor=1.25)


def test_incorrect_voltage_rejected():
    """Zero, negative, or non-finite supply voltage must raise ValueError."""
    with pytest.raises(ValueError, match="voltage_V"):
        PowerProfiler(voltage_V=0.0)
    with pytest.raises(ValueError, match="voltage_V"):
        PowerProfiler(voltage_V=-3.3)
    with pytest.raises(ValueError, match="voltage_V"):
        PowerProfiler(voltage_V=float("nan"))
    with pytest.raises(ValueError, match="voltage_V"):
        PowerStateConfig(current_mA=10.0, description="Bad V", voltage_V=-1.0)


def test_energy_conservation_and_battery_life_all_profiles():
    """Verify exact energy conservation and battery-life equations across all 5 standard profiles."""
    profiler = PowerProfiler(battery_capacity_mAh=350.0, usable_capacity_factor=0.85, voltage_V=3.3)
    duration_h = 24.0
    usable_mAh = 350.0 * 0.85

    for pid, profile in STANDARD_PROFILES.items():
        report = profiler.calculate_profile_report(profile, duration_hours=duration_h)

        # Sum of state durations == simulation duration
        sum_hours = sum(item["duration_hours"] for item in report.state_breakdown)
        assert sum_hours == pytest.approx(duration_h, abs=1e-2), pid

        # Sum of state energies == total energy
        sum_mah = sum(item["energy_mAh"] for item in report.state_breakdown)
        sum_mwh = sum(item["energy_mWh"] for item in report.state_breakdown)
        assert sum_mah == pytest.approx(report.total_energy_mAh, abs=0.05), pid
        assert sum_mwh == pytest.approx(report.total_energy_mWh, abs=0.2), pid
        assert report.total_energy_mWh == pytest.approx(report.total_energy_mAh * 3.3, abs=0.2), pid

        # Verify I_avg and battery life formula
        expected_i_avg = sum(DEFAULT_POWER_CONFIG[s].current_mA * d for s, d in profile.state_duty_cycles.items())
        assert report.average_current_mA == pytest.approx(expected_i_avg, abs=0.02), pid
        assert report.estimated_battery_life_hours == pytest.approx(usable_mAh / expected_i_avg, abs=0.1), pid
        assert report.measurement_boundary == "REGULATED_3V3_RAIL"
        assert report.is_simulated is True


def test_power_config_file_and_csv_export():
    """Verify power_config.json schema and CSV report generation."""
    raw = load_power_configuration()
    assert raw["model_metadata"]["measurement_boundary"] == "REGULATED_3V3_RAIL"
    assert raw["model_metadata"]["is_simulated"] is True
    assert len(raw["power_states"]) == 7
    assert len(raw["operating_profiles"]) == 5

    profiler = PowerProfiler()
    report = profiler.calculate_profile_report(STANDARD_PROFILES["deep_sleep_dominated"], duration_hours=24.0)
    csv_text = format_power_report_csv(report)
    assert "SIMULATED POWER ESTIMATES" in csv_text
    assert "DEEP_SLEEP" in csv_text
    assert "state,duty_cycle_pct,duration_hours,current_mA,energy_mAh,energy_mWh,description" in csv_text

