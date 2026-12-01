package com.wearable.posturetracker.simulation

import android.util.Log
import com.wearable.posturetracker.ble.AlertType
import com.wearable.posturetracker.ble.CalibrationStatus
import com.wearable.posturetracker.ble.DecodedTelemetry
import com.wearable.posturetracker.ble.MotionState
import com.wearable.posturetracker.ble.PostureState
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.SupervisorJob
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlinx.coroutines.launch
import okhttp3.MediaType.Companion.toMediaType
import okhttp3.OkHttpClient
import okhttp3.Request
import okhttp3.RequestBody.Companion.toRequestBody
import okhttp3.Response
import okhttp3.WebSocket
import okhttp3.WebSocketListener
import org.json.JSONObject
import java.util.concurrent.TimeUnit

sealed class SimulationConnectionState {
    object Disconnected : SimulationConnectionState()
    object Connecting : SimulationConnectionState()
    data class Connected(val host: String, val port: Int) : SimulationConnectionState()
    data class Error(val message: String) : SimulationConnectionState()
}

class SimulationClient(
    initialHost: String = DEFAULT_EMULATOR_HOST,
    initialPort: Int = DEFAULT_PORT
) {
    companion object {
        private const val TAG = "SimulationClient"
        const val DEFAULT_EMULATOR_HOST = "10.0.2.2"
        const val DEFAULT_PORT = 8000
        const val STALE_THRESHOLD_MS = 3000L

        /**
         * Parses a backend telemetry JSON payload into a strongly typed DecodedTelemetry instance.
         * Explicitly tags isSimulated = true so simulated values are never confused with BLE hardware.
         */
        fun parseTelemetryJson(json: JSONObject, receivedLocalEpochMs: Long = System.currentTimeMillis()): DecodedTelemetry {
            val postureStr = json.optString("posture_state", "UNKNOWN")
            val motionStr = json.optString("motion_state", "STATIONARY")
            val alertStr = json.optString("alert_type", "NONE")
            val calibStr = json.optString("calibration_status", "SUCCESS")

            val posture = try { PostureState.valueOf(postureStr) } catch (_: Exception) { PostureState.UNKNOWN }
            val motion = try { MotionState.valueOf(motionStr) } catch (_: Exception) { MotionState.STATIONARY }
            val alert = try { AlertType.valueOf(alertStr) } catch (_: Exception) { AlertType.NONE }
            val calib = try { CalibrationStatus.valueOf(calibStr) } catch (_: Exception) { CalibrationStatus.SUCCESS }

            val rawPitch = json.optDouble("pitch_deg", 0.0).toFloat()
            val rawRoll = json.optDouble("roll_deg", 0.0).toFloat()
            val rawCadence = json.optDouble("step_cadence_hz", 0.0).toFloat()

            return DecodedTelemetry(
                version = 1,
                timestampMs = json.optLong("timestamp_ms", receivedLocalEpochMs),
                pitchDeg = if (rawPitch.isFinite()) rawPitch else 0.0f,
                rollDeg = if (rawRoll.isFinite()) rawRoll else 0.0f,
                postureState = posture,
                sensorValid = json.optBoolean("sensor_valid", true),
                calibrationStatus = calib,
                sequenceId = json.optInt("sequence_id", 0),
                motionState = motion,
                stepCadenceHz = if (rawCadence.isFinite()) rawCadence else 0.0f,
                alertType = alert,
                isSimulated = true,
                receivedLocalEpochMs = receivedLocalEpochMs
            )
        }

        fun isTelemetryStale(telemetry: DecodedTelemetry?, nowEpochMs: Long, thresholdMs: Long = STALE_THRESHOLD_MS): Boolean {
            if (telemetry == null) return false
            return (nowEpochMs - telemetry.receivedLocalEpochMs) > thresholdMs
        }
    }

    private val client = OkHttpClient.Builder()
        .readTimeout(0, TimeUnit.MILLISECONDS)
        .pingInterval(15, TimeUnit.SECONDS)
        .build()

    private var webSocket: WebSocket? = null
    private val scope = CoroutineScope(Dispatchers.IO + SupervisorJob())

    private val _serverHost = MutableStateFlow(initialHost)
    val serverHost: StateFlow<String> = _serverHost.asStateFlow()

    private val _serverPort = MutableStateFlow(initialPort)
    val serverPort: StateFlow<Int> = _serverPort.asStateFlow()

    private val _connectionState = MutableStateFlow<SimulationConnectionState>(SimulationConnectionState.Disconnected)
    val connectionState: StateFlow<SimulationConnectionState> = _connectionState.asStateFlow()

    private val _telemetryFlow = MutableStateFlow<DecodedTelemetry?>(null)
    val telemetryFlow: StateFlow<DecodedTelemetry?> = _telemetryFlow.asStateFlow()

    private val _activeScenario = MutableStateFlow("upright_stationary_sitting")
    val activeScenario: StateFlow<String> = _activeScenario.asStateFlow()

    fun currentWebSocketUrl(): String = "ws://${_serverHost.value}:${_serverPort.value}/ws/telemetry"

    fun updateHost(newHost: String, newPort: Int = DEFAULT_PORT, reconnectIfActive: Boolean = true) {
        val sanitizedHost = newHost.trim()
        require(sanitizedHost.isNotEmpty()) { "Backend host cannot be blank" }
        require(newPort in 1..65535) { "Backend port must be between 1 and 65535" }

        val wasActive = _connectionState.value is SimulationConnectionState.Connected ||
            _connectionState.value is SimulationConnectionState.Connecting

        _serverHost.value = sanitizedHost
        _serverPort.value = newPort

        if (wasActive && reconnectIfActive) {
            disconnect()
            connect()
        }
    }

    fun connect() {
        val state = _connectionState.value
        if (state is SimulationConnectionState.Connected || state is SimulationConnectionState.Connecting) {
            return
        }

        val targetHost = _serverHost.value
        val targetPort = _serverPort.value
        val wsUrl = "ws://$targetHost:$targetPort/ws/telemetry"

        _connectionState.value = SimulationConnectionState.Connecting
        Log.i(TAG, "Connecting to Simulation WebSocket: $wsUrl")

        val request = Request.Builder().url(wsUrl).build()
        webSocket = client.newWebSocket(request, object : WebSocketListener() {
            override fun onOpen(webSocket: WebSocket, response: Response) {
                Log.i(TAG, "WebSocket connected to $targetHost:$targetPort")
                _connectionState.value = SimulationConnectionState.Connected(targetHost, targetPort)
            }

            override fun onMessage(webSocket: WebSocket, text: String) {
                handleIncomingMessage(text)
            }

            override fun onFailure(webSocket: WebSocket, t: Throwable, response: Response?) {
                Log.e(TAG, "Simulation WebSocket failure: ${t.message}")
                this@SimulationClient.webSocket = null
                _connectionState.value = SimulationConnectionState.Error("Connection error: ${t.message ?: "Unknown error"}")
            }

            override fun onClosed(webSocket: WebSocket, code: Int, reason: String) {
                Log.i(TAG, "Simulation WebSocket closed: code $code, reason $reason")
                this@SimulationClient.webSocket = null
                _connectionState.value = SimulationConnectionState.Disconnected
            }
        })
    }

    internal fun handleIncomingMessage(text: String, receivedLocalEpochMs: Long = System.currentTimeMillis()) {
        try {
            val root = JSONObject(text)
            val type = root.optString("type")

            if (type == "telemetry" || type == "initial_state") {
                val data = root.getJSONObject("data")
                val point = parseTelemetryJson(data, receivedLocalEpochMs)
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

    fun disconnect() {
        webSocket?.close(1000, "Client disconnect requested")
        webSocket = null
        _connectionState.value = SimulationConnectionState.Disconnected
    }

    fun reconnect() {
        disconnect()
        connect()
    }

    fun setScenario(scenarioId: String) {
        scope.launch {
            try {
                val url = "http://${_serverHost.value}:${_serverPort.value}/api/simulation/scenario"
                val json = JSONObject().apply { put("scenario_id", scenarioId) }
                val mediaType = "application/json; charset=utf-8".toMediaType()
                val body = json.toString().toRequestBody(mediaType)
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
}
