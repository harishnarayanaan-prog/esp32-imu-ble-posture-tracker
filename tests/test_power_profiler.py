"""Unit and Integration Tests for Low-Power Profiling Framework & Battery Life Estimation."""

import pytest
from simulation.power_profiler import (
    PowerState,
    PowerProfiler,
    DEFAULT_POWER_CONFIG,
    STANDARD_PROFILES,
    OperatingProfile,
    PowerReport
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
