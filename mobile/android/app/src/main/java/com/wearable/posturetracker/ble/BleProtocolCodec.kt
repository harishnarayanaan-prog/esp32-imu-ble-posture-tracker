package com.wearable.posturetracker.ble

import java.nio.ByteBuffer
import java.nio.ByteOrder
import java.util.UUID

/**
 * Android BLE Protocol Parser and Characteristic Definitions.
 * Strictly adheres to 14-byte telemetry and 6-byte device status packet contracts.
 */
object BleGattAttributes {
    val POSTURE_SERVICE_UUID: UUID = UUID.fromString("19B10000-E8F2-537E-4F6C-D104768A1214")
    val TELEMETRY_CHAR_UUID: UUID = UUID.fromString("19B10001-E8F2-537E-4F6C-D104768A1214")
    val STATUS_CHAR_UUID: UUID = UUID.fromString("19B10002-E8F2-537E-4F6C-D104768A1214")
    val CCCD_DESCRIPTOR_UUID: UUID = UUID.fromString("00002902-0000-1000-8000-00805f9b34fb")

    const val TELEMETRY_PAYLOAD_SIZE = 14
    const val STATUS_PAYLOAD_SIZE = 6
    const val EXPECTED_PROTOCOL_VERSION = 1
}

enum class PostureState(val code: Int) {
    NEUTRAL(0),
    FORWARD_SLOUCH(1),
    LEFT_LEAN(2),
    RIGHT_LEAN(3),
    UNKNOWN(4);

    companion object {
        fun fromCode(code: Int): PostureState =
            entries.find { it.code == code } ?: UNKNOWN
    }
}

enum class CalibrationStatus(val code: Int) {
    UNCALIBRATED(0),
    IN_PROGRESS(1),
    SUCCESS(2),
    ERR_MOTION_DETECTED(3),
    ERR_SENSOR_TIMEOUT(4),
    ERR_HARDWARE_FAULT(5);

    companion object {
        fun fromCode(code: Int): CalibrationStatus =
            entries.find { it.code == code } ?: UNCALIBRATED
    }
}

enum class MotionState {
    STATIONARY,
    WALKING,
    MOTION_UNCERTAIN
}

enum class AlertType {
    NONE,
    BUZZER,
    HAPTIC,
    DUAL
}

data class DecodedTelemetry(
    val version: Int,
    val timestampMs: Long,
    val pitchDeg: Float,
    val rollDeg: Float,
    val postureState: PostureState,
    val sensorValid: Boolean,
    val calibrationStatus: CalibrationStatus,
    val sequenceId: Int,
    // Supplementary fields
    val motionState: MotionState = MotionState.STATIONARY,
    val stepCadenceHz: Float = 0.0f,
    val alertType: AlertType = AlertType.NONE,
    val isSimulated: Boolean = false,
    val receivedLocalEpochMs: Long = System.currentTimeMillis()
)

data class DecodedDeviceStatus(
    val version: Int,
    val deviceReady: Boolean,
    val calibrationStatus: CalibrationStatus,
    val imuConnected: Boolean,
    val currentPostureState: PostureState,
    val bleClientConnected: Boolean
)

object BleProtocolCodec {

    /**
     * Decodes the authentic 14-byte packed binary telemetry payload.
     * Byte Layout (Little-Endian):
     *   [0]      uint8   version
     *   [1..4]   uint32  timestamp_ms
     *   [5..6]   int16   pitch_centi_deg (pitch * 100)
     *   [7..8]   int16   roll_centi_deg  (roll * 100)
     *   [9]      uint8   posture_state
     *   [10]     uint8   sensor_valid
     *   [11]     uint8   calibration_status
     *   [12..13] uint16  sequence_id
     */
    fun decodeTelemetry(bytes: ByteArray, isSimulated: Boolean = false): DecodedTelemetry {
        require(bytes.size == BleGattAttributes.TELEMETRY_PAYLOAD_SIZE) {
            "Invalid telemetry packet size: ${bytes.size} bytes (expected ${BleGattAttributes.TELEMETRY_PAYLOAD_SIZE})"
        }

        val buffer = ByteBuffer.wrap(bytes).order(ByteOrder.LITTLE_ENDIAN)

        val version = buffer.get().toInt() and 0xFF
        require(version == BleGattAttributes.EXPECTED_PROTOCOL_VERSION) {
            "Unsupported telemetry protocol version: $version (expected ${BleGattAttributes.EXPECTED_PROTOCOL_VERSION})"
        }
        val timestampMs = buffer.int.toLong() and 0xFFFFFFFFL
        val pitchCentiDeg = buffer.short.toInt()
        val rollCentiDeg = buffer.short.toInt()
        val postureCode = buffer.get().toInt() and 0xFF
        val sensorValidByte = buffer.get().toInt() and 0xFF
        val calibCode = buffer.get().toInt() and 0xFF
        val sequenceId = buffer.short.toInt() and 0xFFFF

        return DecodedTelemetry(
            version = version,
            timestampMs = timestampMs,
            pitchDeg = pitchCentiDeg / 100.0f,
            rollDeg = rollCentiDeg / 100.0f,
            postureState = PostureState.fromCode(postureCode),
            sensorValid = sensorValidByte != 0,
            calibrationStatus = CalibrationStatus.fromCode(calibCode),
            sequenceId = sequenceId,
            isSimulated = isSimulated
        )
    }

    /**
     * Decodes the authentic 6-byte packed binary device status payload.
     */
    fun decodeDeviceStatus(bytes: ByteArray): DecodedDeviceStatus {
        require(bytes.size == BleGattAttributes.STATUS_PAYLOAD_SIZE) {
            "Invalid status packet size: ${bytes.size} bytes (expected ${BleGattAttributes.STATUS_PAYLOAD_SIZE})"
        }

        val buffer = ByteBuffer.wrap(bytes).order(ByteOrder.LITTLE_ENDIAN)

        val version = buffer.get().toInt() and 0xFF
        require(version == BleGattAttributes.EXPECTED_PROTOCOL_VERSION) {
            "Unsupported status protocol version: $version (expected ${BleGattAttributes.EXPECTED_PROTOCOL_VERSION})"
        }
        val deviceReady = (buffer.get().toInt() and 0xFF) != 0
        val calibCode = buffer.get().toInt() and 0xFF
        val imuConnected = (buffer.get().toInt() and 0xFF) != 0
        val postureCode = buffer.get().toInt() and 0xFF
        val bleClientConnected = (buffer.get().toInt() and 0xFF) != 0

        return DecodedDeviceStatus(
            version = version,
            deviceReady = deviceReady,
            calibrationStatus = CalibrationStatus.fromCode(calibCode),
            imuConnected = imuConnected,
            currentPostureState = PostureState.fromCode(postureCode),
            bleClientConnected = bleClientConnected
        )
    }
}
