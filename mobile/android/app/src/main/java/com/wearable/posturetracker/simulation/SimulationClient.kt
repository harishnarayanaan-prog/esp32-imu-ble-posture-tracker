package com.wearable.posturetracker.simulation

import android.util.Log
import com.wearable.posturetracker.ble.AlertType
import com.wearable.posturetracker.ble.CalibrationStatus
import com.wearable.posturetracker.ble.DecodedTelemetry
import com.wearable.posturetracker.ble.MotionState
import com.wearable.posturetracker.ble.PostureState
import kotlinx.coroutines.*
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import okhttp3.*
import org.json.JSONObject
import java.util.concurrent.TimeUnit

sealed class SimulationConnectionState {
    object Disconnected : SimulationConnectionState()
    object Connecting : SimulationConnectionState()
    data class Connected(val host: String) : SimulationConnectionState()
    data class Error(val message: String) : SimulationConnectionState()
}

class SimulationClient(
    private var host: String = "10.0.2.2", // Default for Android emulator to access host machine loopback
    private var port: Int = 8000
) {
    companion object {
        private const val TAG = "SimulationClient"
    }

    private val client = OkHttpClient.Builder()
        .readTimeout(0, TimeUnit.MILLISECONDS)
        .build()

    private var webSocket: WebSocket? = null
    private val scope = CoroutineScope(Dispatchers.IO + SupervisorJob())

    private val _connectionState = MutableStateFlow<SimulationConnectionState>(SimulationConnectionState.Disconnected)
    val connectionState: StateFlow<SimulationConnectionState> = _connectionState.asStateFlow()

    private val _telemetryFlow = MutableStateFlow<DecodedTelemetry?>(null)
    val telemetryFlow: StateFlow<DecodedTelemetry?> = _telemetryFlow.asStateFlow()

    private val _activeScenario = MutableStateFlow("upright_stationary_sitting")
    val activeScenario: StateFlow<String> = _activeScenario.asStateFlow()

    fun updateHost(newHost: String, newPort: Int = 8000) {
        host = newHost
        port = newPort
        if (_connectionState.value is SimulationConnectionState.Connected) {
            disconnect()
            connect()
        }
    }

    fun connect() {
        if (_connectionState.value is SimulationConnectionState.Connected) return

        _connectionState.value = SimulationConnectionState.Connecting
        val wsUrl = "ws://$host:$port/ws/telemetry"
        Log.i(TAG, "Connecting to Simulation WebSocket: $wsUrl")

        val request = Request.Builder().url(wsUrl).build()
        webSocket = client.newWebSocket(request, object : WebSocketListener() {
            override fun onOpen(webSocket: WebSocket, response: Response) {
                Log.i(TAG, "WebSocket Connected successfully to $host:$port")
                _connectionState.value = SimulationConnectionState.Connected(host)
            }

            override fun onMessage(webSocket: WebSocket, text: String) {
                try {
                    val root = JSONObject(text)
                    val type = root.optString("type")

                    if (type == "telemetry" || type == "initial_state") {
                        val data = root.getJSONObject("data")
                        val point = parseTelemetryJson(data)
                        _telemetryFlow.value = point

                        val scenario = root.optString("active_scenario")
                        if (scenario.isNotEmpty()) {
                            _activeScenario.value = scenario
                        }
                    }
                } catch (e: Exception) {
                    Log.w(TAG, "Failed to parse simulation frame: ${e.message}")
                }
            }

            override fun onFailure(webSocket: WebSocket, t: Throwable, response: Response?) {
                Log.e(TAG, "Simulation WebSocket failure: ${t.message}")
                _connectionState.value = SimulationConnectionState.Error("Connection error: ${t.message}")
            }

            override fun onClosed(webSocket: WebSocket, code: Int, reason: String) {
                Log.i(TAG, "Simulation WebSocket closed: code $code, reason $reason")
                _connectionState.value = SimulationConnectionState.Disconnected
            }
        })
    }

    fun disconnect() {
        webSocket?.close(1000, "Client disconnect requested")
        webSocket = null
        _connectionState.value = SimulationConnectionState.Disconnected
    }

    fun setScenario(scenarioId: String) {
        scope.launch {
            try {
                val url = "http://$host:$port/api/simulation/scenario"
                val json = JSONObject().apply { put("scenario_id", scenarioId) }
                val body = RequestBody.create(MediaType.parse("application/json"), json.toString())
                val request = Request.Builder().url(url).post(body).build()

                client.newCall(request).execute().use { response ->
                    if (response.isSuccessful) {
                        _activeScenario.value = scenarioId
                    }
                }
            } catch (e: Exception) {
                Log.e(TAG, "Failed to change simulation scenario: ${e.message}")
            }
        }
    }

    private fun parseTelemetryJson(json: JSONObject): DecodedTelemetry {
        val postureStr = json.optString("posture_state", "UNKNOWN")
        val motionStr = json.optString("motion_state", "STATIONARY")
        val alertStr = json.optString("alert_type", "NONE")
        val calibStr = json.optString("calibration_status", "SUCCESS")

        val posture = try { PostureState.valueOf(postureStr) } catch (e: Exception) { PostureState.UNKNOWN }
        val motion = try { MotionState.valueOf(motionStr) } catch (e: Exception) { MotionState.STATIONARY }
        val alert = try { AlertType.valueOf(alertStr) } catch (e: Exception) { AlertType.NONE }
        val calib = try { CalibrationStatus.valueOf(calibStr) } catch (e: Exception) { CalibrationStatus.SUCCESS }

        return DecodedTelemetry(
            version = 1,
            timestampMs = json.optLong("timestamp_ms", System.currentTimeMillis()),
            pitchDeg = json.optDouble("pitch_deg", 0.0).toFloat(),
            rollDeg = json.optDouble("roll_deg", 0.0).toFloat(),
            postureState = posture,
            sensorValid = json.optBoolean("sensor_valid", true),
            calibrationStatus = calib,
            sequenceId = json.optInt("sequence_id", 0),
            motionState = motion,
            stepCadenceHz = json.optDouble("step_cadence_hz", 0.0).toFloat(),
            alertType = alert,
            isSimulated = true
        )
    }
}
