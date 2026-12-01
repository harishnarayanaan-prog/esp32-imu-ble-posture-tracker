package com.wearable.posturetracker

import com.wearable.posturetracker.ble.BleConnectionState
import com.wearable.posturetracker.ble.BleGattAttributes
import com.wearable.posturetracker.ble.BleGattOperations
import com.wearable.posturetracker.ble.BleSessionController
import com.wearable.posturetracker.ble.PostureState
import com.wearable.posturetracker.simulation.SimulationClient
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertTrue
import org.junit.Test

/**
 * Unit tests for Android BLE session lifecycle (mocked GATT transport)
 * and SimulationClient WebSocket telemetry parsing / stale detection.
 */
class BleLifecycleAndSimulationTest {

    private class FakeBleGattOps(
        var hasService: Boolean = true,
        var notifyResult: Boolean = true
    ) : BleGattOperations {
        val calls = mutableListOf<String>()

        override fun discoverServices(): Boolean {
            calls.add("discoverServices")
            return true
        }

        override fun enableTelemetryNotifications(): Boolean {
            calls.add("enableTelemetryNotifications")
            return notifyResult
        }

        override fun readDeviceStatus(): Boolean {
            calls.add("readDeviceStatus")
            return true
        }

        override fun closeConnection() {
            calls.add("closeConnection")
        }
    }

    private fun hexToBytes(hex: String): ByteArray =
        ByteArray(hex.length / 2) { i -> hex.substring(i * 2, i * 2 + 2).toInt(16).toByte() }

    @Test
    fun mockedBleScanDeduplicatesAndUpdatesRssi() {
        val controller = BleSessionController()
        controller.beginScan()
        assertTrue(controller.connectionState.value is BleConnectionState.Scanning)

        controller.onDeviceDiscovered("ESP32-PostureTracker", "AA:BB:CC:DD:EE:01", -65)
        controller.onDeviceDiscovered("ESP32-PostureTracker", "AA:BB:CC:DD:EE:01", -52)
        controller.onDeviceDiscovered(null, "AA:BB:CC:DD:EE:02", -80)

        assertEquals(2, controller.discoveredDevices.value.size)
        assertEquals(-52, controller.discoveredDevices.value[0].rssi)
        assertEquals("Unknown ESP32", controller.discoveredDevices.value[1].name)

        controller.endScan()
        assertEquals(BleConnectionState.Disconnected, controller.connectionState.value)
    }

    @Test
    fun mockedBlePreventsDuplicateConnectionsAndSerializesGattDiscovery() {
        val controller = BleSessionController()
        val fakeOps = FakeBleGattOps()
        val addr = "AA:BB:CC:DD:EE:01"

        assertTrue(controller.canStartConnection(addr))
        controller.markConnecting(addr)
        assertFalse("Must prevent duplicate connection while connecting", controller.canStartConnection(addr))

        controller.onGattConnectionChanged(
            statusSuccess = true,
            statusCode = 0,
            isConnected = true,
            deviceName = "ESP32-PostureTracker",
            deviceAddress = addr,
            ops = fakeOps
        )
        assertTrue(controller.connectionState.value is BleConnectionState.Connected)
        assertFalse("Must prevent duplicate connection while connected", controller.canStartConnection(addr))
        assertTrue("Different address allowed", controller.canStartConnection("11:22:33:44:55:66"))

        // Service discovery triggers CCCD subscription first
        controller.onGattServicesDiscovered(statusSuccess = true, hasPostureService = true, ops = fakeOps)
        assertEquals(listOf("discoverServices", "enableTelemetryNotifications"), fakeOps.calls)

        // Descriptor write callback then triggers status read
        controller.onCccdDescriptorWritten(statusSuccess = true, ops = fakeOps)
        assertTrue(controller.notificationsSubscribed)
        assertEquals(listOf("discoverServices", "enableTelemetryNotifications", "readDeviceStatus"), fakeOps.calls)

        // Packet reception updates telemetry & status flows
        controller.onCharacteristicBytesReceived(
            BleGattAttributes.TELEMETRY_CHAR_UUID,
            hexToBytes("014e61bc00350724fd0101022a00")
        )
        assertEquals(PostureState.FORWARD_SLOUCH, controller.latestTelemetry.value?.postureState)
        assertEquals(false, controller.latestTelemetry.value?.isSimulated)

        controller.onCharacteristicBytesReceived(
            BleGattAttributes.STATUS_CHAR_UUID,
            hexToBytes("010102010001")
        )
        assertEquals(true, controller.latestStatus.value?.deviceReady)

        // Disconnect cleanup
        controller.onGattConnectionChanged(
            statusSuccess = true,
            statusCode = 0,
            isConnected = false,
            deviceName = null,
            deviceAddress = addr,
            ops = fakeOps
        )
        assertEquals(BleConnectionState.Disconnected, controller.connectionState.value)
        assertFalse(controller.notificationsSubscribed)
        assertEquals(addr, controller.lastConnectedAddress)
    }

    @Test
    fun simulationClientConfiguresHostAndDetectsStaleTelemetry() {
        val client = SimulationClient(initialHost = "10.0.2.2", initialPort = 8000)
        assertEquals("ws://10.0.2.2:8000/ws/telemetry", client.currentWebSocketUrl())

        client.updateHost("192.168.1.42", 8080, reconnectIfActive = false)
        assertEquals("192.168.1.42", client.serverHost.value)
        assertEquals(8080, client.serverPort.value)
        assertEquals("ws://192.168.1.42:8080/ws/telemetry", client.currentWebSocketUrl())

        val frameJson = """
            {
              "type": "telemetry",
              "active_scenario": "forward_slouch",
              "data": {
                "timestamp_ms": 2000,
                "sequence_id": 12,
                "pitch_deg": 21.5,
                "roll_deg": -2.25,
                "posture_state": "FORWARD_SLOUCH",
                "motion_state": "STATIONARY",
                "step_cadence_hz": 0.0,
                "alert_type": "BUZZER",
                "sensor_valid": true,
                "calibration_status": "SUCCESS"
              }
            }
        """.trimIndent()

        val t0 = 1_700_000_000_000L
        client.handleIncomingMessage(frameJson, receivedLocalEpochMs = t0)

        val telem = client.telemetryFlow.value
        assertNotNull(telem)
        assertEquals("forward_slouch", client.activeScenario.value)
        assertEquals(true, telem!!.isSimulated)
        assertEquals(21.5f, telem.pitchDeg, 0.01f)
        assertEquals(PostureState.FORWARD_SLOUCH, telem.postureState)

        // Fresh at t0 + 1000ms, stale at t0 + 3500ms
        assertFalse(SimulationClient.isTelemetryStale(telem, t0 + 1000L))
        assertTrue(SimulationClient.isTelemetryStale(telem, t0 + 3500L))
    }
}
