package com.wearable.posturetracker.ble

import android.annotation.SuppressLint
import android.bluetooth.*
import android.bluetooth.le.ScanCallback
import android.bluetooth.le.ScanFilter
import android.bluetooth.le.ScanResult
import android.bluetooth.le.ScanSettings
import android.content.Context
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

    private val _connectionState = MutableStateFlow<BleConnectionState>(BleConnectionState.Disconnected)
    val connectionState: StateFlow<BleConnectionState> = _connectionState.asStateFlow()

    private val _discoveredDevices = MutableStateFlow<List<DiscoveredDevice>>(emptyList())
    val discoveredDevices: StateFlow<List<DiscoveredDevice>> = _discoveredDevices.asStateFlow()

    private val _latestTelemetry = MutableStateFlow<DecodedTelemetry?>(null)
    val latestTelemetry: StateFlow<DecodedTelemetry?> = _latestTelemetry.asStateFlow()

    private val _latestStatus = MutableStateFlow<DecodedDeviceStatus?>(null)
    val latestStatus: StateFlow<DecodedDeviceStatus?> = _latestStatus.asStateFlow()

    private val scanCallback = object : ScanCallback() {
        @SuppressLint("MissingPermission")
        override fun onScanResult(callbackType: Int, result: ScanResult) {
            val device = result.device ?: return
            val name = device.name ?: "Unknown ESP32"
            val address = device.address
            val rssi = result.rssi

            val currentList = _discoveredDevices.value.toMutableList()
            val existingIndex = currentList.indexOfFirst { it.address == address }
            if (existingIndex >= 0) {
                currentList[existingIndex] = DiscoveredDevice(name, address, rssi)
            } else {
                currentList.add(DiscoveredDevice(name, address, rssi))
            }
            _discoveredDevices.value = currentList
        }

        override fun onScanFailed(errorCode: Int) {
            Log.e(TAG, "BLE Scan failed with error code: $errorCode")
            _connectionState.value = BleConnectionState.Error("Scan failed: code $errorCode")
        }
    }

    @SuppressLint("MissingPermission")
    fun startScan() {
        val scanner = bluetoothAdapter?.bluetoothLeScanner
        if (scanner == null) {
            _connectionState.value = BleConnectionState.Error("Bluetooth LE is not supported or disabled")
            return
        }

        _discoveredDevices.value = emptyList()
        _connectionState.value = BleConnectionState.Scanning

        val filter = ScanFilter.Builder()
            .setServiceUuid(ParcelUuid(BleGattAttributes.POSTURE_SERVICE_UUID))
            .build()

        val settings = ScanSettings.Builder()
            .setScanMode(ScanSettings.SCAN_MODE_LOW_LATENCY)
            .build()

        scanner.startScan(listOf(filter), settings, scanCallback)

        handler.postDelayed({
            stopScan()
        }, SCAN_TIMEOUT_MS)
    }

    @SuppressLint("MissingPermission")
    fun stopScan() {
        try {
            bluetoothAdapter?.bluetoothLeScanner?.stopScan(scanCallback)
            if (_connectionState.value is BleConnectionState.Scanning) {
                _connectionState.value = BleConnectionState.Disconnected
            }
        } catch (e: Exception) {
            Log.e(TAG, "Error stopping BLE scan", e)
        }
    }

    @SuppressLint("MissingPermission")
    fun connectToDevice(deviceAddress: String) {
        stopScan()
        disconnect()

        val device = bluetoothAdapter?.getRemoteDevice(deviceAddress)
        if (device == null) {
            _connectionState.value = BleConnectionState.Error("Unable to locate remote device: $deviceAddress")
            return
        }

        _connectionState.value = BleConnectionState.Connecting(deviceAddress)
        bluetoothGatt = device.connectGatt(context, false, gattCallback, BluetoothDevice.TRANSPORT_LE)
    }

    @SuppressLint("MissingPermission")
    fun disconnect() {
        bluetoothGatt?.disconnect()
        bluetoothGatt?.close()
        bluetoothGatt = null
        _connectionState.value = BleConnectionState.Disconnected
    }

    private val gattCallback = object : BluetoothGattCallback() {
        @SuppressLint("MissingPermission")
        override fun onConnectionStateChange(gatt: BluetoothGatt, status: Int, newState: Int) {
            if (status != BluetoothGatt.GATT_SUCCESS) {
                Log.e(TAG, "GATT connection error: status $status")
                disconnect()
                _connectionState.value = BleConnectionState.Error("GATT Error status $status")
                return
            }

            if (newState == BluetoothProfile.STATE_CONNECTED) {
                Log.i(TAG, "Connected to GATT server. Initiating service discovery...")
                val name = gatt.device.name ?: "ESP32 Posture Tracker"
                _connectionState.value = BleConnectionState.Connected(name, gatt.device.address)
                gatt.discoverServices()
            } else if (newState == BluetoothProfile.STATE_DISCONNECTED) {
                Log.i(TAG, "Disconnected from GATT server.")
                disconnect()
            }
        }

        @SuppressLint("MissingPermission")
        override fun onServicesDiscovered(gatt: BluetoothGatt, status: Int) {
            if (status != BluetoothGatt.GATT_SUCCESS) {
                Log.e(TAG, "Service discovery failed with status: $status")
                return
            }

            val service = gatt.getService(BleGattAttributes.POSTURE_SERVICE_UUID)
            if (service == null) {
                Log.e(TAG, "Posture service UUID not found on device!")
                return
            }

            val telemChar = service.getCharacteristic(BleGattAttributes.TELEMETRY_CHAR_UUID)
            if (telemChar != null) {
                // Enable local notifications
                gatt.setCharacteristicNotification(telemChar, true)
                // Write CCCD descriptor to subscribe to notifications on peripheral
                val descriptor = telemChar.getDescriptor(BleGattAttributes.CCCD_DESCRIPTOR_UUID)
                if (descriptor != null) {
                    descriptor.value = BluetoothGattDescriptor.ENABLE_NOTIFICATION_VALUE
                    gatt.writeDescriptor(descriptor)
                    Log.i(TAG, "Subscribed to Telemetry notifications via CCCD.")
                }
            }

            // Read initial device status
            val statusChar = service.getCharacteristic(BleGattAttributes.STATUS_CHAR_UUID)
            if (statusChar != null) {
                gatt.readCharacteristic(statusChar)
            }
        }

        @Deprecated("Deprecated for API 33, handled for backward compatibility")
        override fun onCharacteristicChanged(gatt: BluetoothGatt, characteristic: BluetoothGattCharacteristic) {
            handleCharacteristicUpdate(characteristic)
        }

        override fun onCharacteristicChanged(
            gatt: BluetoothGatt,
            characteristic: BluetoothGattCharacteristic,
            value: ByteArray
        ) {
            handleCharacteristicUpdate(characteristic, value)
        }

        private fun handleCharacteristicUpdate(
            characteristic: BluetoothGattCharacteristic,
            directValue: ByteArray? = null
        ) {
            val bytes = directValue ?: characteristic.value ?: return

            if (characteristic.uuid == BleGattAttributes.TELEMETRY_CHAR_UUID) {
                try {
                    val decoded = BleProtocolCodec.decodeTelemetry(bytes, isSimulated = false)
                    _latestTelemetry.value = decoded
                } catch (e: Exception) {
                    Log.w(TAG, "Failed to decode telemetry packet: ${e.message}")
                }
            } else if (characteristic.uuid == BleGattAttributes.STATUS_CHAR_UUID) {
                try {
                    val decoded = BleProtocolCodec.decodeDeviceStatus(bytes)
                    _latestStatus.value = decoded
                } catch (e: Exception) {
                    Log.w(TAG, "Failed to decode device status: ${e.message}")
                }
            }
        }
    }
}
