import React, { useState, useEffect, useRef } from 'react';
import {
  Activity,
  AlertTriangle,
  Bell,
  CheckCircle2,
  Cpu,
  Footprints,
  Play,
  RotateCcw,
  Square,
  Volume2,
  Vibrate,
  Wifi,
  WifiOff,
  ShieldAlert,
  Battery,
  Download
} from 'lucide-react';
import {
  LineChart,
  Line,
  XAxis,
  YAxis,
  CartesianGrid,
  Tooltip,
  ResponsiveContainer
} from 'recharts';
import type {
  TelemetryDataPoint,
  AlertRecord,
  ScenariosMap,
  PostureState,
  MotionState,
  PowerReport,
  PowerProfileSummary
} from './types';

const API_BASE = 'http://localhost:8000';
const WS_URL = 'ws://localhost:8000/ws/telemetry';

export const App: React.FC = () => {
  const [telemetry, setTelemetry] = useState<TelemetryDataPoint | null>(null);
  const [history, setHistory] = useState<TelemetryDataPoint[]>([]);
  const [alerts, setAlerts] = useState<AlertRecord[]>([]);
  const [scenarios, setScenarios] = useState<ScenariosMap>({});
  const [activeScenario, setActiveScenario] = useState<string>('upright_stationary_sitting');
  const [wsConnected, setWsConnected] = useState<boolean>(false);
  const [isStreaming, setIsStreaming] = useState<boolean>(true);
  const [staleWarning, setStaleWarning] = useState<boolean>(false);

  // Day 8: Power profiling states
  const [powerReport, setPowerReport] = useState<PowerReport | null>(null);
  const [powerProfiles, setPowerProfiles] = useState<Record<string, PowerProfileSummary>>({});
  const [selectedProfileId, setSelectedProfileId] = useState<string>('continuous_streaming');

  const wsRef = useRef<WebSocket | null>(null);
  const lastPacketTimeRef = useRef<number>(Date.now());

  // Fetch initial configuration & scenario map
  useEffect(() => {
    fetch(`${API_BASE}/api/simulation/scenarios`)
      .then((res) => res.json())
      .then((data) => {
        setScenarios(data.scenarios || {});
        if (data.active_scenario) setActiveScenario(data.active_scenario);
      })
      .catch((err) => console.error('Failed to load scenarios:', err));

    fetch(`${API_BASE}/api/alerts`)
      .then((res) => res.json())
      .then((data) => setAlerts(data || []))
      .catch((err) => console.error('Failed to load alerts:', err));

    // Day 8: Fetch initial power profiles and report
    fetch(`${API_BASE}/api/power/profiles`)
      .then((res) => res.json())
      .then((data) => {
        setPowerProfiles(data.profiles || {});
        if (data.active_profile_id) setSelectedProfileId(data.active_profile_id);
      })
      .catch((err) => console.error('Failed to load power profiles:', err));

    fetch(`${API_BASE}/api/power/report`)
      .then((res) => res.json())
      .then((data) => setPowerReport(data))
      .catch((err) => console.error('Failed to load power report:', err));
  }, []);

  // WebSocket connection & lifecycle management
  useEffect(() => {
    let reconnectTimeout: any = null;

    const connectWebSocket = () => {
      const ws = new WebSocket(WS_URL);
      wsRef.current = ws;

      ws.onopen = () => {
        setWsConnected(true);
        setStaleWarning(false);
        lastPacketTimeRef.current = Date.now();
      };

      ws.onmessage = (event) => {
        lastPacketTimeRef.current = Date.now();
        setStaleWarning(false);

        try {
          const msg = JSON.parse(event.data);
          if (msg.type === 'telemetry' || msg.type === 'initial_state') {
            const point: TelemetryDataPoint = msg.data;
            setTelemetry(point);
            if (msg.active_scenario) setActiveScenario(msg.active_scenario);

            setHistory((prev) => {
              const updated = [...prev, point];
              return updated.length > 40 ? updated.slice(updated.length - 40) : updated;
            });

            // Update alerts feed if new active alert (deduplicate by timestamp/type and cap at 50)
            if (point.alert_type !== 'NONE') {
              setAlerts((prev) => {
                if (prev.length > 0 && prev[0].timestamp_ms === point.timestamp_ms && prev[0].alert_type === point.alert_type) {
                  return prev;
                }
                return [
                  {
                    timestamp_ms: point.timestamp_ms,
                    alert_type: point.alert_type,
                    posture_state: point.posture_state,
                    dwell_time_ms: point.dwell_time_ms,
                    suppressed: false,
                    reason: `Alert triggered (${point.alert_type})`
                  },
                  ...prev.slice(0, 49)
                ];
              });
            }
          }
        } catch (err) {
          console.error('Failed to parse WebSocket message:', err);
        }
      };

      ws.onclose = () => {
        setWsConnected(false);
        reconnectTimeout = setTimeout(connectWebSocket, 2000);
      };

      ws.onerror = () => {
        setWsConnected(false);
        ws.close();
      };
    };

    connectWebSocket();

    // Stale telemetry detector (if no packet in 3 seconds)
    const staleInterval = setInterval(() => {
      if (Date.now() - lastPacketTimeRef.current > 3000) {
        setStaleWarning(true);
      }
    }, 1000);

    return () => {
      clearInterval(staleInterval);
      if (reconnectTimeout) clearTimeout(reconnectTimeout);
      if (wsRef.current) wsRef.current.close();
    };
  }, []);

  const handleStartSim = async () => {
    try {
      const res = await fetch(`${API_BASE}/api/simulation/start`, { method: 'POST' });
      if (res.ok) setIsStreaming(true);
    } catch (e) {
      console.error(e);
    }
  };

  const handleStopSim = async () => {
    try {
      const res = await fetch(`${API_BASE}/api/simulation/stop`, { method: 'POST' });
      if (res.ok) setIsStreaming(false);
    } catch (e) {
      console.error(e);
    }
  };

  const handleScenarioChange = async (scenarioId: string) => {
    try {
      const res = await fetch(`${API_BASE}/api/simulation/scenario`, {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ scenario_id: scenarioId })
      });
      if (res.ok) {
        setActiveScenario(scenarioId);
        setHistory([]);
      }
    } catch (e) {
      console.error(e);
    }
  };

  const handlePowerProfileChange = async (profileId: string) => {
    try {
      const res = await fetch(`${API_BASE}/api/power/profile`, {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ profile_id: profileId, duration_hours: 24.0 })
      });
      if (res.ok) {
        setSelectedProfileId(profileId);
        const data = await res.json();
        if (data.report) setPowerReport(data.report);
      }
    } catch (e) {
      console.error('Failed to change power profile:', e);
    }
  };

  const exportPowerReportJson = () => {
    if (!powerReport) return;
    const blob = new Blob([JSON.stringify(powerReport, null, 2)], { type: 'application/json' });
    const url = URL.createObjectURL(blob);
    const a = document.createElement('a');
    a.href = url;
    a.download = `power_report_${powerReport.profile_id}_24h.json`;
    a.click();
    URL.revokeObjectURL(url);
  };

  const exportPowerReportCsv = () => {
    if (!powerReport) return;
    const rows = [
      `# ${powerReport.notice}`,
      `# profile_id=${powerReport.profile_id},boundary=${powerReport.measurement_boundary || 'REGULATED_3V3_RAIL'},voltage_V=${powerReport.supply_voltage_V},duration_h=${powerReport.simulation_duration_hours},avg_mA=${powerReport.average_current_mA},total_mAh=${powerReport.total_energy_mAh}`,
      'state,duty_cycle_pct,duration_hours,current_mA,energy_mAh,energy_mWh,description',
      ...powerReport.state_breakdown.map(
        (item) =>
          `${item.state},${item.duty_cycle_pct},${item.duration_hours},${item.current_mA},${item.energy_mAh},${item.energy_mWh},"${String(item.description).replace(/"/g, '""')}"`
      )
    ];
    const blob = new Blob([rows.join('\n') + '\n'], { type: 'text/csv;charset=utf-8;' });
    const url = URL.createObjectURL(blob);
    const a = document.createElement('a');
    a.href = url;
    a.download = `power_report_${powerReport.profile_id}_24h.csv`;
    a.click();
    URL.revokeObjectURL(url);
  };

  const formatFinite = (val: number | undefined | null, suffix = '', digits?: number): string => {
    if (val === undefined || val === null || !Number.isFinite(val)) return '--';
    const formatted = digits !== undefined ? val.toFixed(digits) : String(val);
    return `${formatted}${suffix}`;
  };

  // Visual helper colors and labels
  const getPostureBadge = (state?: PostureState) => {
    switch (state) {
      case 'NEUTRAL':
        return { label: 'Neutral (Aligned)', bg: 'bg-emerald-500/20 text-emerald-400 border-emerald-500/30' };
      case 'FORWARD_SLOUCH':
        return { label: 'Forward Slouch', bg: 'bg-rose-500/20 text-rose-400 border-rose-500/30' };
      case 'LEFT_LEAN':
        return { label: 'Left Lateral Lean', bg: 'bg-amber-500/20 text-amber-400 border-amber-500/30' };
      case 'RIGHT_LEAN':
        return { label: 'Right Lateral Lean', bg: 'bg-amber-500/20 text-amber-400 border-amber-500/30' };
      default:
        return { label: 'Unknown / Fault', bg: 'bg-slate-500/20 text-slate-400 border-slate-500/30' };
    }
  };

  const getMotionBadge = (state?: MotionState) => {
    switch (state) {
      case 'STATIONARY':
        return { label: 'Stationary', bg: 'bg-blue-500/20 text-blue-400 border-blue-500/30' };
      case 'WALKING':
        return { label: 'Walking', bg: 'bg-emerald-500/20 text-emerald-400 border-emerald-500/30' };
      case 'MOTION_UNCERTAIN':
        return { label: 'Motion Uncertain', bg: 'bg-purple-500/20 text-purple-400 border-purple-500/30' };
      default:
        return { label: 'Unknown', bg: 'bg-slate-500/20 text-slate-400 border-slate-500/30' };
    }
  };

  const postureInfo = getPostureBadge(telemetry?.posture_state);
  const motionInfo = getMotionBadge(telemetry?.motion_state);

  return (
    <div className="min-h-screen bg-slate-950 text-slate-100 p-4 md:p-6 font-sans">
      {/* 1. Header */}
      <header className="flex flex-col md:flex-row items-start md:items-center justify-between pb-6 border-b border-slate-800 gap-4">
        <div>
          <div className="flex items-center gap-3">
            <div className="p-2 rounded-xl bg-indigo-600/30 border border-indigo-500/40 text-indigo-400">
              <Activity className="w-6 h-6" />
            </div>
            <div>
              <h1 className="text-xl md:text-2xl font-bold tracking-tight text-white flex items-center gap-3">
                Wearable Posture Monitoring System
                <span className="text-xs px-2.5 py-0.5 rounded-full font-medium bg-indigo-500/20 text-indigo-300 border border-indigo-500/30">
                  Release v1.0
                </span>
              </h1>
              <p className="text-xs md:text-sm text-slate-400">
                ESP32 IMU BLE Telemetry Dashboard & Biofeedback Visualization
              </p>
            </div>
          </div>
        </div>

        <div className="flex items-center flex-wrap gap-3">
          {/* Mode Badge */}
          <div className="flex items-center gap-2 px-3 py-1.5 rounded-lg bg-slate-900 border border-slate-800 text-xs font-mono">
            <span className={`w-2 h-2 rounded-full ${telemetry?.telemetry_source === 'BLE_DEVICE' ? 'bg-emerald-400' : 'bg-purple-400 animate-pulse'}`} />
            <span>
              {telemetry?.telemetry_source === 'BLE_DEVICE'
                ? 'REAL BLE MODE'
                : 'SIMULATION MODE (NOT PHYSICAL HARDWARE)'}
            </span>
          </div>

          {/* Connection Status */}
          <div
            className={`flex items-center gap-2 px-3 py-1.5 rounded-lg text-xs font-medium border ${
              wsConnected
                ? 'bg-emerald-950/40 text-emerald-400 border-emerald-800/50'
                : 'bg-rose-950/40 text-rose-400 border-rose-800/50'
            }`}
          >
            {wsConnected ? <Wifi className="w-3.5 h-3.5" /> : <WifiOff className="w-3.5 h-3.5" />}
            <span>
              {wsConnected
                ? isStreaming
                  ? 'Connected (10 Hz)'
                  : 'Connected (Paused)'
                : 'Disconnected'}
            </span>
          </div>

          {/* Stream Controls */}
          {isStreaming ? (
            <button
              onClick={handleStopSim}
              className="flex items-center gap-1.5 px-3 py-1.5 rounded-lg bg-rose-600 hover:bg-rose-500 text-white text-xs font-semibold shadow-sm transition"
            >
              <Square className="w-3.5 h-3.5" /> Stop
            </button>
          ) : (
            <button
              onClick={handleStartSim}
              className="flex items-center gap-1.5 px-3 py-1.5 rounded-lg bg-emerald-600 hover:bg-emerald-500 text-white text-xs font-semibold shadow-sm transition"
            >
              <Play className="w-3.5 h-3.5" /> Start
            </button>
          )}
        </div>
      </header>

      {/* Stale Telemetry / Disconnected Alert Banner */}
      {(staleWarning || !wsConnected) && (
        <div className="mt-4 p-3 rounded-xl bg-amber-500/10 border border-amber-500/30 flex items-center gap-3 text-amber-300 text-sm">
          <AlertTriangle className="w-5 h-5 shrink-0" />
          <span>
            <strong>{!wsConnected ? 'Disconnected:' : 'Stale Telemetry:'}</strong>{' '}
            {!wsConnected
              ? 'Backend WebSocket disconnected. Displayed values are NOT live hardware or live simulation.'
              : 'No fresh telemetry packet received in > 3 seconds. Showing last known state.'}
          </span>
        </div>
      )}

      {/* 2. Top Metric Cards */}
      <div className="grid grid-cols-2 md:grid-cols-4 lg:grid-cols-6 gap-3 md:gap-4 mt-6">
        {/* Posture Card */}
        <div className="p-4 rounded-xl bg-slate-900/80 border border-slate-800 flex flex-col justify-between">
          <span className="text-xs font-semibold text-slate-400 uppercase tracking-wider">Posture</span>
          <div className="my-2">
            <span className={`inline-block px-2.5 py-1 rounded-md text-xs font-bold border ${postureInfo.bg}`}>
              {postureInfo.label}
            </span>
          </div>
          <span className="text-xs text-slate-500">Dwell: {telemetry?.dwell_time_ms || 0} ms</span>
        </div>

        {/* Motion State Card */}
        <div className="p-4 rounded-xl bg-slate-900/80 border border-slate-800 flex flex-col justify-between">
          <span className="text-xs font-semibold text-slate-400 uppercase tracking-wider">Motion</span>
          <div className="my-2">
            <span className={`inline-block px-2.5 py-1 rounded-md text-xs font-bold border ${motionInfo.bg}`}>
              {motionInfo.label}
            </span>
          </div>
          <span className="text-xs text-slate-500">Cadence: {formatFinite(telemetry?.step_cadence_hz, ' Hz', 1)}</span>
        </div>

        {/* Pitch Angle */}
        <div className="p-4 rounded-xl bg-slate-900/80 border border-slate-800 flex flex-col justify-between">
          <span className="text-xs font-semibold text-slate-400 uppercase tracking-wider">Pitch Angle</span>
          <div className="text-2xl font-bold my-1 text-cyan-400">
            {formatFinite(telemetry?.pitch_deg, '°')}
          </div>
          <span className="text-xs text-slate-500">Threshold: 15.0°</span>
        </div>

        {/* Roll Angle */}
        <div className="p-4 rounded-xl bg-slate-900/80 border border-slate-800 flex flex-col justify-between">
          <span className="text-xs font-semibold text-slate-400 uppercase tracking-wider">Roll Angle</span>
          <div className="text-2xl font-bold my-1 text-cyan-400">
            {formatFinite(telemetry?.roll_deg, '°')}
          </div>
          <span className="text-xs text-slate-500">Threshold: ±12.0°</span>
        </div>

        {/* Dynamic Accel */}
        <div className="p-4 rounded-xl bg-slate-900/80 border border-slate-800 flex flex-col justify-between">
          <span className="text-xs font-semibold text-slate-400 uppercase tracking-wider">Dynamic Accel</span>
          <div className="text-2xl font-bold my-1 text-indigo-400">
            {formatFinite(telemetry?.dyn_accel_mps2)}
            <span className="text-xs text-slate-400 font-normal ml-1">m/s²</span>
          </div>
          <span className="text-xs text-slate-500">Step Thresh: 1.8 m/s²</span>
        </div>

        {/* Calibration & Health */}
        <div className="p-4 rounded-xl bg-slate-900/80 border border-slate-800 flex flex-col justify-between">
          <span className="text-xs font-semibold text-slate-400 uppercase tracking-wider">IMU Health</span>
          <div className="flex items-center gap-2 my-2">
            {telemetry?.sensor_valid ? (
              <CheckCircle2 className="w-5 h-5 text-emerald-400" />
            ) : (
              <ShieldAlert className="w-5 h-5 text-rose-500" />
            )}
            <span className="text-xs font-medium text-slate-300">
              {telemetry?.sensor_valid ? 'Calibrated & OK' : 'Fault / Inactive'}
            </span>
          </div>
          <span className="text-xs text-slate-500">Seq #{telemetry?.sequence_id || 0}</span>
        </div>
      </div>

      {/* 3. Middle Section: Real-time Charts & Actuator Visualizer */}
      <div className="grid grid-cols-1 lg:grid-cols-3 gap-6 mt-6">
        {/* Charts Section (Span 2) */}
        <div className="lg:col-span-2 space-y-6">
          {/* Pitch & Roll Chart */}
          <div className="p-4 md:p-5 rounded-2xl bg-slate-900/70 border border-slate-800">
            <div className="flex items-center justify-between mb-4">
              <h2 className="text-sm font-semibold text-slate-300 flex items-center gap-2">
                <Activity className="w-4 h-4 text-cyan-400" />
                Spinal Inclination Angles (Pitch & Roll)
              </h2>
              <div className="flex items-center gap-4 text-xs font-mono">
                <span className="text-cyan-400 flex items-center gap-1">
                  <span className="w-2.5 h-0.5 bg-cyan-400 rounded-full" /> Pitch (°)
                </span>
                <span className="text-indigo-400 flex items-center gap-1">
                  <span className="w-2.5 h-0.5 bg-indigo-400 rounded-full" /> Roll (°)
                </span>
              </div>
            </div>

            <div className="h-56 w-full">
              <ResponsiveContainer width="100%" height="100%">
                <LineChart data={history} margin={{ top: 5, right: 10, left: -20, bottom: 0 }}>
                  <CartesianGrid strokeDasharray="3 3" stroke="#1e293b" />
                  <XAxis dataKey="timestamp_ms" tick={false} stroke="#475569" />
                  <YAxis domain={[-30, 30]} stroke="#475569" tick={{ fontSize: 11 }} />
                  <Tooltip
                    contentStyle={{ backgroundColor: '#0f172a', borderColor: '#334155', borderRadius: '8px', fontSize: '12px' }}
                  />
                  <Line type="monotone" dataKey="pitch_deg" stroke="#22d3ee" strokeWidth={2} dot={false} isAnimationActive={false} />
                  <Line type="monotone" dataKey="roll_deg" stroke="#818cf8" strokeWidth={2} dot={false} isAnimationActive={false} />
                </LineChart>
              </ResponsiveContainer>
            </div>
          </div>

          {/* Dynamic Acceleration & Cadence Chart */}
          <div className="p-4 md:p-5 rounded-2xl bg-slate-900/70 border border-slate-800">
            <div className="flex items-center justify-between mb-4">
              <h2 className="text-sm font-semibold text-slate-300 flex items-center gap-2">
                <Footprints className="w-4 h-4 text-emerald-400" />
                Dynamic Acceleration & Stepping Cadence
              </h2>
              <div className="flex items-center gap-4 text-xs font-mono">
                <span className="text-emerald-400 flex items-center gap-1">
                  <span className="w-2.5 h-0.5 bg-emerald-400 rounded-full" /> Dyn Accel (m/s²)
                </span>
                <span className="text-amber-400 flex items-center gap-1">
                  <span className="w-2.5 h-0.5 bg-amber-400 rounded-full" /> Cadence (Hz)
                </span>
              </div>
            </div>

            <div className="h-44 w-full">
              <ResponsiveContainer width="100%" height="100%">
                <LineChart data={history} margin={{ top: 5, right: 10, left: -20, bottom: 0 }}>
                  <CartesianGrid strokeDasharray="3 3" stroke="#1e293b" />
                  <XAxis dataKey="timestamp_ms" tick={false} stroke="#475569" />
                  <YAxis domain={[0, 8]} stroke="#475569" tick={{ fontSize: 11 }} />
                  <Tooltip
                    contentStyle={{ backgroundColor: '#0f172a', borderColor: '#334155', borderRadius: '8px', fontSize: '12px' }}
                  />
                  <Line type="monotone" dataKey="dyn_accel_mps2" stroke="#34d399" strokeWidth={2} dot={false} isAnimationActive={false} />
                  <Line type="monotone" dataKey="step_cadence_hz" stroke="#fbbf24" strokeWidth={2} dot={false} isAnimationActive={false} />
                </LineChart>
              </ResponsiveContainer>
            </div>
          </div>
        </div>

        {/* Right Column: Actuator Feedback & Scenario Selector */}
        <div className="space-y-6">
          {/* Actuator Feedback Visualization */}
          <div className="p-5 rounded-2xl bg-slate-900/70 border border-slate-800">
            <h2 className="text-sm font-semibold text-slate-300 flex items-center gap-2 mb-4">
              <Bell className="w-4 h-4 text-rose-400" />
              Simulated Biofeedback Actuators
            </h2>

            <div className="grid grid-cols-2 gap-3 mb-4">
              {/* Buzzer Box */}
              <div
                className={`p-4 rounded-xl border flex flex-col items-center justify-center text-center transition ${
                  telemetry?.actuator_state?.buzzer_active
                    ? 'bg-rose-500/20 border-rose-500/50 text-rose-300 animate-pulse'
                    : 'bg-slate-950/60 border-slate-800 text-slate-500'
                }`}
              >
                <Volume2 className="w-6 h-6 mb-2" />
                <span className="text-xs font-bold uppercase tracking-wider">Piezo Buzzer</span>
                <span className="text-xs font-mono mt-1">
                  {telemetry?.actuator_state?.buzzer_active ? '2700 Hz Active' : 'Off'}
                </span>
                <span className="text-[10px] text-slate-500 mt-2">
                  Total: {telemetry?.actuator_state?.total_buzzer_activations || 0}
                </span>
              </div>

              {/* Haptic Box */}
              <div
                className={`p-4 rounded-xl border flex flex-col items-center justify-center text-center transition ${
                  telemetry?.actuator_state?.haptic_active
                    ? 'bg-amber-500/20 border-amber-500/50 text-amber-300 animate-pulse'
                    : 'bg-slate-950/60 border-slate-800 text-slate-500'
                }`}
              >
                <Vibrate className="w-6 h-6 mb-2" />
                <span className="text-xs font-bold uppercase tracking-wider">Haptic Motor</span>
                <span className="text-xs font-mono mt-1">
                  {telemetry?.actuator_state?.haptic_active ? 'Pulse Active' : 'Off'}
                </span>
                <span className="text-[10px] text-slate-500 mt-2">
                  Total: {telemetry?.actuator_state?.total_haptic_activations || 0}
                </span>
              </div>
            </div>

            <div className="p-3 rounded-xl bg-slate-950/50 border border-slate-800/80 text-xs text-slate-400 space-y-1.5">
              <div className="flex justify-between">
                <span>Active Alert State:</span>
                <span className="font-semibold text-white">{telemetry?.alert_type || 'NONE'}</span>
              </div>
              <div className="flex justify-between">
                <span>Walking Suppression:</span>
                <span className="font-semibold text-emerald-400">
                  {telemetry?.motion_state === 'WALKING' ? 'Engaged (Alerts Suppressed)' : 'Standby'}
                </span>
              </div>
              <div className="flex justify-between">
                <span>Anti-Storm Cooldown:</span>
                <span className="font-semibold text-slate-300">3000 ms</span>
              </div>
              <div className="flex justify-between">
                <span>Escalation Rule:</span>
                <span className="font-semibold text-amber-300">&ge; 5000 ms Dwell &rarr; DUAL</span>
              </div>
            </div>
          </div>

          {/* Scenario Selector */}
          <div className="p-5 rounded-2xl bg-slate-900/70 border border-slate-800">
            <h2 className="text-sm font-semibold text-slate-300 flex items-center gap-2 mb-3">
              <Cpu className="w-4 h-4 text-indigo-400" />
              Deterministic Scenario Selector
            </h2>
            <p className="text-xs text-slate-400 mb-4">
              Select one of the 12 verified test scenarios to steer the 50 Hz physics engine:
            </p>

            <div className="space-y-1.5 max-h-56 overflow-y-auto pr-1">
              {Object.entries(scenarios).map(([id, desc]) => (
                <button
                  key={id}
                  onClick={() => handleScenarioChange(id)}
                  className={`w-full text-left px-3 py-2 rounded-lg text-xs transition border flex items-center justify-between ${
                    activeScenario === id
                      ? 'bg-indigo-600/30 text-indigo-200 border-indigo-500/50 font-semibold'
                      : 'bg-slate-950/40 text-slate-400 border-slate-800/60 hover:bg-slate-800/50 hover:text-slate-200'
                  }`}
                >
                  <span className="truncate pr-2">{desc}</span>
                  {activeScenario === id && <span className="w-1.5 h-1.5 rounded-full bg-indigo-400 shrink-0" />}
                </button>
              ))}
            </div>
          </div>
        </div>
      </div>

      {/* 4. Event History Feed */}
      <div className="mt-6 p-5 rounded-2xl bg-slate-900/70 border border-slate-800">
        <div className="flex items-center justify-between mb-4">
          <h2 className="text-sm font-semibold text-slate-300 flex items-center gap-2">
            <RotateCcw className="w-4 h-4 text-slate-400" />
            Recent Telemetry & Alert Events Feed
          </h2>
          <span className="text-xs text-slate-500 font-mono">Max 50 events in ring buffer</span>
        </div>

        <div className="overflow-x-auto">
          <table className="w-full text-left text-xs font-mono">
            <thead>
              <tr className="border-b border-slate-800 text-slate-400">
                <th className="pb-2">Timestamp (ms)</th>
                <th className="pb-2">Alert Type</th>
                <th className="pb-2">Triggered Posture</th>
                <th className="pb-2">Dwell (ms)</th>
                <th className="pb-2">Details</th>
              </tr>
            </thead>
            <tbody className="divide-y divide-slate-800/40">
              {alerts.length === 0 ? (
                <tr>
                  <td colSpan={5} className="py-4 text-center text-slate-600">
                    No posture alert events recorded in current session.
                  </td>
                </tr>
              ) : (
                alerts.slice(0, 10).map((a, idx) => (
                  <tr key={idx} className="text-slate-300">
                    <td className="py-2 text-slate-400">{a.timestamp_ms}</td>
                    <td className="py-2">
                      <span
                        className={`px-2 py-0.5 rounded font-bold ${
                          a.alert_type === 'DUAL'
                            ? 'bg-rose-500/20 text-rose-400'
                            : 'bg-amber-500/20 text-amber-400'
                        }`}
                      >
                        {a.alert_type}
                      </span>
                    </td>
                    <td className="py-2">{a.posture_state}</td>
                    <td className="py-2">{a.dwell_time_ms}</td>
                    <td className="py-2 text-slate-400 truncate max-w-xs">{a.reason}</td>
                  </tr>
                ))
              )}
            </tbody>
          </table>
        </div>
      </div>

      {/* 5. Day 8: Low-Power Profiling & Battery Life Estimation Section */}
      <div className="mt-6 p-5 rounded-2xl bg-slate-900/70 border border-slate-800">
        <div className="flex flex-col md:flex-row items-start md:items-center justify-between pb-4 border-b border-slate-800 gap-3">
          <div>
            <div className="flex items-center gap-2">
              <Battery className="w-5 h-5 text-amber-400" />
              <h2 className="text-base font-bold text-white">Low-Power Profiling & Battery Life Analysis</h2>
              <span className="text-xs px-2.5 py-0.5 rounded-full font-medium bg-amber-500/20 text-amber-300 border border-amber-500/30">
                Analytical Model
              </span>
            </div>
            <p className="text-xs text-amber-400/90 font-mono mt-1">
              SIMULATED POWER ESTIMATES — NOT PHYSICAL MEASUREMENTS ({powerReport?.measurement_boundary || 'REGULATED_3V3_RAIL'})
            </p>
          </div>

          <div className="flex items-center gap-2">
            <button
              onClick={exportPowerReportJson}
              className="flex items-center gap-1.5 px-3 py-1.5 rounded-lg bg-slate-800 hover:bg-slate-700 text-slate-200 text-xs font-semibold border border-slate-700 transition"
            >
              <Download className="w-3.5 h-3.5" /> Export JSON
            </button>
            <button
              onClick={exportPowerReportCsv}
              className="flex items-center gap-1.5 px-3 py-1.5 rounded-lg bg-slate-800 hover:bg-slate-700 text-slate-200 text-xs font-semibold border border-slate-700 transition"
            >
              <Download className="w-3.5 h-3.5" /> Export CSV
            </button>
          </div>
        </div>

        {/* Profile Selector Tabs */}
        <div className="grid grid-cols-2 md:grid-cols-5 gap-2 mt-4">
          {Object.entries(powerProfiles).map(([id, p]) => (
            <button
              key={id}
              onClick={() => handlePowerProfileChange(id)}
              className={`p-2.5 rounded-xl border text-left transition flex flex-col justify-between ${
                selectedProfileId === id
                  ? 'bg-amber-500/15 border-amber-500/40 text-amber-200 font-semibold'
                  : 'bg-slate-950/40 border-slate-800 text-slate-400 hover:bg-slate-800/40'
              }`}
            >
              <span className="text-xs font-bold truncate">{p.name}</span>
              <span className="text-[10px] text-slate-500 mt-1 truncate">{p.description}</span>
            </button>
          ))}
        </div>

        {/* Profile Metrics Summary Cards */}
        {powerReport && (
          <div className="grid grid-cols-2 md:grid-cols-4 gap-4 mt-4">
            <div className="p-3.5 rounded-xl bg-slate-950/60 border border-slate-800">
              <span className="text-[11px] text-slate-400 uppercase font-semibold">Average Current</span>
              <div className="text-2xl font-bold text-amber-400 my-1">
                {powerReport.average_current_mA} <span className="text-xs font-normal text-slate-400">mA</span>
              </div>
              <span className="text-[10px] text-slate-500">Supply: 3.3V</span>
            </div>

            <div className="p-3.5 rounded-xl bg-slate-950/60 border border-slate-800">
              <span className="text-[11px] text-slate-400 uppercase font-semibold">24h Energy Consumed</span>
              <div className="text-2xl font-bold text-cyan-400 my-1">
                {powerReport.total_energy_mAh} <span className="text-xs font-normal text-slate-400">mAh</span>
              </div>
              <span className="text-[10px] text-slate-500">{powerReport.total_energy_mWh} mWh</span>
            </div>

            <div className="p-3.5 rounded-xl bg-slate-950/60 border border-slate-800">
              <span className="text-[11px] text-slate-400 uppercase font-semibold">Simulated Est. Battery Life</span>
              <div className="text-2xl font-bold text-emerald-400 my-1">
                {powerReport.estimated_battery_life_hours !== null && Number.isFinite(powerReport.estimated_battery_life_hours)
                  ? <>{powerReport.estimated_battery_life_hours} <span className="text-xs font-normal text-slate-400">hrs</span></>
                  : <span className="text-sm">N/A (0 mA load)</span>}
              </div>
              <span className="text-[10px] text-slate-500">
                {powerReport.estimated_battery_life_days !== null && Number.isFinite(powerReport.estimated_battery_life_days)
                  ? `(~${powerReport.estimated_battery_life_days} days analytical, 350mAh LiPo)`
                  : 'Zero load estimate'}
              </span>
            </div>

            <div className="p-3.5 rounded-xl bg-slate-950/60 border border-slate-800">
              <span className="text-[11px] text-slate-400 uppercase font-semibold">Usable Capacity</span>
              <div className="text-2xl font-bold text-indigo-400 my-1">
                {powerReport.usable_capacity_mAh} <span className="text-xs font-normal text-slate-400">mAh</span>
              </div>
              <span className="text-[10px] text-slate-500">85% of 350mAh nominal</span>
            </div>
          </div>
        )}

        {/* State Breakdown Table */}
        {powerReport && powerReport.state_breakdown && (
          <div className="mt-4 overflow-x-auto">
            <table className="w-full text-left text-xs font-mono">
              <thead>
                <tr className="border-b border-slate-800 text-slate-400">
                  <th className="pb-2">Power State</th>
                  <th className="pb-2">Duty Cycle</th>
                  <th className="pb-2">Active Current (mA)</th>
                  <th className="pb-2">Energy (mAh / 24h)</th>
                  <th className="pb-2">State Description</th>
                </tr>
              </thead>
              <tbody className="divide-y divide-slate-800/40">
                {powerReport.state_breakdown.map((item, idx) => (
                  <tr key={idx} className="text-slate-300">
                    <td className="py-2 font-bold text-amber-300">{item.state}</td>
                    <td className="py-2">{item.duty_cycle_pct}%</td>
                    <td className="py-2">{item.current_mA} mA</td>
                    <td className="py-2">{item.energy_mAh} mAh</td>
                    <td className="py-2 text-slate-400">{item.description}</td>
                  </tr>
                ))}
              </tbody>
            </table>
          </div>
        )}
      </div>
    </div>
  );
};

export default App;
