package com.wearable.posturetracker.ble

import android.annotation.SuppressLint
import android.bluetooth.BluetoothAdapter
import android.bluetooth.BluetoothDevice
import android.bluetooth.BluetoothGatt
import android.bluetooth.BluetoothGattCallback
import android.bluetooth.BluetoothGattCharacteristic
import android.bluetooth.BluetoothGattDescriptor
import android.bluetooth.BluetoothManager
import android.bluetooth.BluetoothProfile
import android.bluetooth.le.ScanCallback
import android.bluetooth.le.ScanFilter
import android.bluetooth.le.ScanResult
import android.bluetooth.le.ScanSettings
import android.content.Context
import android.os.Build
import android.os.Handler
import android.os.Looper
import android.os.ParcelUuid
import android.util.Log
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import java.util.UUID

sealed class BleConnectionState {
    object Disconnected : BleConnectionState()
    object Scanning : BleConnectionState()
    data class Connecting(val deviceAddress: String) : BleConnectionState()
    data class Connected(val deviceName: String, val deviceAddress: String) : BleConnectionState()
    data class Error(val message: String) : BleConnectionState()
}

data class DiscoveredDevice(
    val name: String,
    val address: String,
    val rssi: Int
)

/**
 * Transport-agnostic BLE session controller enabling deterministic unit testing
 * of scan deduplication, duplicate-connection prevention, serialized GATT discovery,
 * packet decoding, disconnect cleanup, and reconnection with mocked interfaces.
 */
interface BleGattOperations {
    fun discoverServices(): Boolean
    fun enableTelemetryNotifications(): Boolean
    fun readDeviceStatus(): Boolean
    fun closeConnection()
}

class BleSessionController {
    private val _connectionState = MutableStateFlow<BleConnectionState>(BleConnectionState.Disconnected)
    val connectionState: StateFlow<BleConnectionState> = _connectionState.asStateFlow()

    private val _discoveredDevices = MutableStateFlow<List<DiscoveredDevice>>(emptyList())
    val discoveredDevices: StateFlow<List<DiscoveredDevice>> = _discoveredDevices.asStateFlow()

    private val _latestTelemetry = MutableStateFlow<DecodedTelemetry?>(null)
    val latestTelemetry: StateFlow<DecodedTelemetry?> = _latestTelemetry.asStateFlow()

    private val _latestStatus = MutableStateFlow<DecodedDeviceStatus?>(null)
    val latestStatus: StateFlow<DecodedDeviceStatus?> = _latestStatus.asStateFlow()

    var lastConnectedAddress: String? = null
        private set

    var notificationsSubscribed: Boolean = false
        private set

    fun beginScan() {
        _discoveredDevices.value = emptyList()
        _connectionState.value = BleConnectionState.Scanning
    }

    fun endScan() {
        if (_connectionState.value is BleConnectionState.Scanning) {
            _connectionState.value = BleConnectionState.Disconnected
        }
    }

    fun onScanFailure(errorCode: Int) {
        _connectionState.value = BleConnectionState.Error("Scan failed: code $errorCode")
    }

    fun onDeviceDiscovered(name: String?, address: String, rssi: Int) {
        val resolvedName = name?.takeIf { it.isNotBlank() } ?: "Unknown ESP32"
        val currentList = _discoveredDevices.value.toMutableList()
        val existingIndex = currentList.indexOfFirst { it.address == address }
        if (existingIndex >= 0) {
            currentList[existingIndex] = DiscoveredDevice(resolvedName, address, rssi)
        } else {
            currentList.add(DiscoveredDevice(resolvedName, address, rssi))
        }
        _discoveredDevices.value = currentList
    }

    /**
     * Prevents duplicate GATT connections to an address already connecting or connected.
     */
    fun canStartConnection(address: String): Boolean {
        return when (val current = _connectionState.value) {
            is BleConnectionState.Connecting -> current.deviceAddress != address
            is BleConnectionState.Connected -> current.deviceAddress != address
            else -> true
        }
    }

    fun markConnecting(address: String) {
        lastConnectedAddress = address
        notificationsSubscribed = false
        _connectionState.value = BleConnectionState.Connecting(address)
    }

    fun markDisconnected(errorMessage: String? = null) {
        notificationsSubscribed = false
        _connectionState.value = if (errorMessage != null) {
            BleConnectionState.Error(errorMessage)
        } else {
            BleConnectionState.Disconnected
        }
    }

    fun onGattConnectionChanged(
        statusSuccess: Boolean,
        statusCode: Int,
        isConnected: Boolean,
        deviceName: String?,
        deviceAddress: String,
        ops: BleGattOperations
    ) {
        if (!statusSuccess) {
            ops.closeConnection()
            markDisconnected("GATT Error status $statusCode")
            return
        }

        if (isConnected) {
            lastConnectedAddress = deviceAddress
            _connectionState.value = BleConnectionState.Connected(
                deviceName?.takeIf { it.isNotBlank() } ?: "ESP32 Posture Tracker",
                deviceAddress
            )
            ops.discoverServices()
        } else {
            ops.closeConnection()
            markDisconnected(null)
        }
    }

    fun onGattServicesDiscovered(statusSuccess: Boolean, hasPostureService: Boolean, ops: BleGattOperations) {
        if (!statusSuccess || !hasPostureService) {
            markDisconnected("Required Posture BLE service not found")
            ops.closeConnection()
            return
        }
        // Serialize GATT operations: subscribe to CCCD first, then read status on descriptor write callback
        ops.enableTelemetryNotifications()
    }

    fun onCccdDescriptorWritten(statusSuccess: Boolean, ops: BleGattOperations) {
        if (statusSuccess) {
            notificationsSubscribed = true
            ops.readDeviceStatus()
        }
    }

    fun onCharacteristicBytesReceived(uuid: UUID, bytes: ByteArray) {
        when (uuid) {
            BleGattAttributes.TELEMETRY_CHAR_UUID -> {
                _latestTelemetry.value = BleProtocolCodec.decodeTelemetry(bytes, isSimulated = false)
            }
            BleGattAttributes.STATUS_CHAR_UUID -> {
                _latestStatus.value = BleProtocolCodec.decodeDeviceStatus(bytes)
            }
        }
    }
}

class BleManager(private val context: Context) {

    companion object {
        private const val TAG = "BleManager"
        private const val SCAN_TIMEOUT_MS = 10000L
    }

    private val bluetoothManager: BluetoothManager? =
        context.getSystemService(Context.BLUETOOTH_SERVICE) as? BluetoothManager
    private val bluetoothAdapter: BluetoothAdapter? = bluetoothManager?.adapter

    private var bluetoothGatt: BluetoothGatt? = null
    private val handler = Handler(Looper.getMainLooper())
    private val session = BleSessionController()

    val connectionState: StateFlow<BleConnectionState> = session.connectionState
    val discoveredDevices: StateFlow<List<DiscoveredDevice>> = session.discoveredDevices
    val latestTelemetry: StateFlow<DecodedTelemetry?> = session.latestTelemetry
    val latestStatus: StateFlow<DecodedDeviceStatus?> = session.latestStatus

    private val scanTimeoutRunnable = Runnable {
        stopScan()
    }

    private val scanCallback = object : ScanCallback() {
        @SuppressLint("MissingPermission")
        override fun onScanResult(callbackType: Int, result: ScanResult) {
            val device = result.device ?: return
            session.onDeviceDiscovered(device.name, device.address, result.rssi)
        }

        override fun onScanFailed(errorCode: Int) {
            Log.e(TAG, "BLE Scan failed with error code: $errorCode")
            session.onScanFailure(errorCode)
        }
    }

    @SuppressLint("MissingPermission")
    fun startScan() {
        val adapter = bluetoothAdapter
        if (adapter == null || !adapter.isEnabled) {
            session.markDisconnected("Bluetooth adapter is disabled or unavailable")
            return
        }
        val scanner = adapter.bluetoothLeScanner
        if (scanner == null) {
            session.markDisconnected("Bluetooth LE scanner unavailable")
            return
        }

        handler.removeCallbacks(scanTimeoutRunnable)
        session.beginScan()

        val filter = ScanFilter.Builder()
            .setServiceUuid(ParcelUuid(BleGattAttributes.POSTURE_SERVICE_UUID))
            .build()

        val settings = ScanSettings.Builder()
            .setScanMode(ScanSettings.SCAN_MODE_LOW_LATENCY)
            .build()

        scanner.startScan(listOf(filter), settings, scanCallback)
        handler.postDelayed(scanTimeoutRunnable, SCAN_TIMEOUT_MS)
    }

    @SuppressLint("MissingPermission")
    fun stopScan() {
        handler.removeCallbacks(scanTimeoutRunnable)
        try {
            bluetoothAdapter?.bluetoothLeScanner?.stopScan(scanCallback)
        } catch (e: Exception) {
            Log.e(TAG, "Error stopping BLE scan", e)
        } finally {
            session.endScan()
        }
    }

    @SuppressLint("MissingPermission")
    fun connectToDevice(deviceAddress: String) {
        if (!session.canStartConnection(deviceAddress)) {
            Log.i(TAG, "Ignoring duplicate connection request for $deviceAddress")
            return
        }

        stopScan()
        closeGattOnly()

        val device = bluetoothAdapter?.getRemoteDevice(deviceAddress)
        if (device == null) {
            session.markDisconnected("Unable to locate remote device: $deviceAddress")
            return
        }

        session.markConnecting(deviceAddress)
        bluetoothGatt = device.connectGatt(context, false, gattCallback, BluetoothDevice.TRANSPORT_LE)
    }

    fun reconnectLastDevice() {
        val address = session.lastConnectedAddress ?: return
        connectToDevice(address)
    }

    @SuppressLint("MissingPermission")
    fun disconnect() {
        closeGattOnly()
        session.markDisconnected(null)
    }

    @SuppressLint("MissingPermission")
    private fun closeGattOnly() {
        bluetoothGatt?.disconnect()
        bluetoothGatt?.close()
        bluetoothGatt = null
    }

    private fun createGattOps(gatt: BluetoothGatt): BleGattOperations = object : BleGattOperations {
        @SuppressLint("MissingPermission")
        override fun discoverServices(): Boolean = gatt.discoverServices()

        @SuppressLint("MissingPermission")
        override fun enableTelemetryNotifications(): Boolean {
            val service = gatt.getService(BleGattAttributes.POSTURE_SERVICE_UUID) ?: return false
            val telemChar = service.getCharacteristic(BleGattAttributes.TELEMETRY_CHAR_UUID) ?: return false
            gatt.setCharacteristicNotification(telemChar, true)
            val descriptor = telemChar.getDescriptor(BleGattAttributes.CCCD_DESCRIPTOR_UUID) ?: return false
            return if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.TIRAMISU) {
                gatt.writeDescriptor(descriptor, BluetoothGattDescriptor.ENABLE_NOTIFICATION_VALUE) == BluetoothStatusCodes.SUCCESS
            } else {
                @Suppress("DEPRECATION")
                descriptor.value = BluetoothGattDescriptor.ENABLE_NOTIFICATION_VALUE
                @Suppress("DEPRECATION")
                gatt.writeDescriptor(descriptor)
            }
        }

        @SuppressLint("MissingPermission")
        override fun readDeviceStatus(): Boolean {
            val service = gatt.getService(BleGattAttributes.POSTURE_SERVICE_UUID) ?: return false
            val statusChar = service.getCharacteristic(BleGattAttributes.STATUS_CHAR_UUID) ?: return false
            return gatt.readCharacteristic(statusChar)
        }

        override fun closeConnection() {
            closeGattOnly()
        }
    }

    private val gattCallback = object : BluetoothGattCallback() {
        @SuppressLint("MissingPermission")
        override fun onConnectionStateChange(gatt: BluetoothGatt, status: Int, newState: Int) {
            val isConnected = newState == BluetoothProfile.STATE_CONNECTED
            session.onGattConnectionChanged(
                statusSuccess = (status == BluetoothGatt.GATT_SUCCESS),
                statusCode = status,
                isConnected = isConnected,
                deviceName = gatt.device.name,
                deviceAddress = gatt.device.address,
                ops = createGattOps(gatt)
            )
        }

        @SuppressLint("MissingPermission")
        override fun onServicesDiscovered(gatt: BluetoothGatt, status: Int) {
            val hasService = gatt.getService(BleGattAttributes.POSTURE_SERVICE_UUID) != null
            session.onGattServicesDiscovered(
                statusSuccess = (status == BluetoothGatt.GATT_SUCCESS),
                hasPostureService = hasService,
                ops = createGattOps(gatt)
            )
        }

        override fun onDescriptorWrite(gatt: BluetoothGatt, descriptor: BluetoothGattDescriptor, status: Int) {
            session.onCccdDescriptorWritten(
                statusSuccess = (status == BluetoothGatt.GATT_SUCCESS),
                ops = createGattOps(gatt)
            )
        }

        @Deprecated("Deprecated for API 33, handled for backward compatibility")
        override fun onCharacteristicChanged(gatt: BluetoothGatt, characteristic: BluetoothGattCharacteristic) {
            @Suppress("DEPRECATION")
            val bytes = characteristic.value ?: return
            dispatchCharacteristicUpdate(characteristic.uuid, bytes)
        }

        override fun onCharacteristicChanged(
            gatt: BluetoothGatt,
            characteristic: BluetoothGattCharacteristic,
            value: ByteArray
        ) {
            dispatchCharacteristicUpdate(characteristic.uuid, value)
        }

        @Deprecated("Deprecated for API 33, handled for backward compatibility")
        override fun onCharacteristicRead(
            gatt: BluetoothGatt,
            characteristic: BluetoothGattCharacteristic,
            status: Int
        ) {
            if (status == BluetoothGatt.GATT_SUCCESS) {
                @Suppress("DEPRECATION")
                val bytes = characteristic.value ?: return
                dispatchCharacteristicUpdate(characteristic.uuid, bytes)
            }
        }

        override fun onCharacteristicRead(
            gatt: BluetoothGatt,
            characteristic: BluetoothGattCharacteristic,
            value: ByteArray,
            status: Int
        ) {
            if (status == BluetoothGatt.GATT_SUCCESS) {
                dispatchCharacteristicUpdate(characteristic.uuid, value)
            }
        }

        private fun dispatchCharacteristicUpdate(uuid: UUID, bytes: ByteArray) {
            try {
                session.onCharacteristicBytesReceived(uuid, bytes)
            } catch (e: Exception) {
                Log.w(TAG, "Failed to decode BLE characteristic $uuid: ${e.message}")
            }
        }
    }
}
