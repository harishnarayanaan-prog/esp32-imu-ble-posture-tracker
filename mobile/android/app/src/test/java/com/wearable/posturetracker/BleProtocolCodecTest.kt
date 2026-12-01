package com.wearable.posturetracker

import com.wearable.posturetracker.ble.BleGattAttributes
import com.wearable.posturetracker.ble.BleProtocolCodec
import com.wearable.posturetracker.ble.CalibrationStatus
import com.wearable.posturetracker.ble.PostureState
import org.json.JSONObject
import org.junit.Assert.assertEquals
import org.junit.Assert.assertThrows
import org.junit.Test
import java.io.File

/**
 * Cross-language BLE protocol verification tests for Kotlin BleProtocolCodec.
 * Consumes the shared protocol test vectors at tests/fixtures/ble_protocol_vectors.json.
 */
class BleProtocolCodecTest {

    private fun loadVectors(): JSONObject {
        val candidatePaths = listOf(
            File("../../../tests/fixtures/ble_protocol_vectors.json"),
            File("../../../../tests/fixtures/ble_protocol_vectors.json"),
            File("tests/fixtures/ble_protocol_vectors.json")
        )
        val file = candidatePaths.firstOrNull { it.exists() }
            ?: error("Could not locate tests/fixtures/ble_protocol_vectors.json from working dir ${File(".").absolutePath}")
        return JSONObject(file.readText(Charsets.UTF_8))
    }

    private fun hexToBytes(hex: String): ByteArray {
        if (hex.isEmpty()) return ByteArray(0)
        return ByteArray(hex.length / 2) { i ->
            hex.substring(i * 2, i * 2 + 2).toInt(16).toByte()
        }
    }

    @Test
    fun verifyProtocolAttributesAndUuids() {
        val root = loadVectors()
        val spec = root.getJSONObject("protocol_spec")
        assertEquals(spec.getString("service_uuid").lowercase(), BleGattAttributes.POSTURE_SERVICE_UUID.toString().lowercase())
        assertEquals(spec.getString("telemetry_char_uuid").lowercase(), BleGattAttributes.TELEMETRY_CHAR_UUID.toString().lowercase())
        assertEquals(spec.getString("status_char_uuid").lowercase(), BleGattAttributes.STATUS_CHAR_UUID.toString().lowercase())
        assertEquals(spec.getInt("telemetry_size_bytes"), BleGattAttributes.TELEMETRY_PAYLOAD_SIZE)
        assertEquals(spec.getInt("status_size_bytes"), BleGattAttributes.STATUS_PAYLOAD_SIZE)
        assertEquals(spec.getInt("expected_version"), BleGattAttributes.EXPECTED_PROTOCOL_VERSION)
    }

    @Test
    fun verifyValidTelemetryVectors() {
        val root = loadVectors()
        val vectors = root.getJSONArray("telemetry_valid_vectors")

        for (i in 0 until vectors.length()) {
            val vec = vectors.getJSONObject(i)
            val name = vec.getString("name")
            val bytes = hexToBytes(vec.getString("hex"))
            val exp = vec.getJSONObject("expected")

            val decoded = BleProtocolCodec.decodeTelemetry(bytes, isSimulated = false)

            assertEquals("[$name] version", exp.getInt("version"), decoded.version)
            assertEquals("[$name] timestampMs", exp.getLong("timestamp_ms"), decoded.timestampMs)
            assertEquals("[$name] pitchDeg", exp.getDouble("pitch_deg").toFloat(), decoded.pitchDeg, 0.001f)
            assertEquals("[$name] rollDeg", exp.getDouble("roll_deg").toFloat(), decoded.rollDeg, 0.001f)
            assertEquals("[$name] postureState", PostureState.valueOf(exp.getString("posture_state")), decoded.postureState)
            assertEquals("[$name] sensorValid", exp.getBoolean("sensor_valid"), decoded.sensorValid)
            assertEquals("[$name] calibrationStatus", CalibrationStatus.valueOf(exp.getString("calibration_status")), decoded.calibrationStatus)
            assertEquals("[$name] sequenceId", exp.getInt("sequence_id"), decoded.sequenceId)
        }
    }

    @Test
    fun verifyValidStatusVectors() {
        val root = loadVectors()
        val vectors = root.getJSONArray("status_valid_vectors")

        for (i in 0 until vectors.length()) {
            val vec = vectors.getJSONObject(i)
            val name = vec.getString("name")
            val bytes = hexToBytes(vec.getString("hex"))
            val exp = vec.getJSONObject("expected")

            val decoded = BleProtocolCodec.decodeDeviceStatus(bytes)

            assertEquals("[$name] version", exp.getInt("version"), decoded.version)
            assertEquals("[$name] deviceReady", exp.getBoolean("device_ready"), decoded.deviceReady)
            assertEquals("[$name] calibrationStatus", CalibrationStatus.valueOf(exp.getString("calibration_status")), decoded.calibrationStatus)
            assertEquals("[$name] imuConnected", exp.getBoolean("imu_connected"), decoded.imuConnected)
            assertEquals("[$name] currentPostureState", PostureState.valueOf(exp.getString("current_posture_state")), decoded.currentPostureState)
            assertEquals("[$name] bleClientConnected", exp.getBoolean("ble_client_connected"), decoded.bleClientConnected)
        }
    }

    @Test
    fun verifyInvalidTelemetryAndStatusRejection() {
        val root = loadVectors()
        val badTelem = root.getJSONArray("telemetry_invalid_vectors")
        for (i in 0 until badTelem.length()) {
            val vec = badTelem.getJSONObject(i)
            val bytes = hexToBytes(vec.getString("hex"))
            assertThrows("Expected rejection for ${vec.getString("name")}", IllegalArgumentException::class.java) {
                BleProtocolCodec.decodeTelemetry(bytes)
            }
        }

        val badStatus = root.getJSONArray("status_invalid_vectors")
        for (i in 0 until badStatus.length()) {
            val vec = badStatus.getJSONObject(i)
            val bytes = hexToBytes(vec.getString("hex"))
            assertThrows("Expected rejection for ${vec.getString("name")}", IllegalArgumentException::class.java) {
                BleProtocolCodec.decodeDeviceStatus(bytes)
            }
        }
    }
}
