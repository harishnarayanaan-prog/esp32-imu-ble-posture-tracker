#include "ble_service.h"
#include <Arduino.h>

#ifdef TARGET_ESP32

class ServerCallbacks : public BLEServerCallbacks {
public:
    explicit ServerCallbacks(BleServiceManager* mgr) : _mgr(mgr) {}

    void onConnect(BLEServer* pServer) override {
        (void)pServer;
        if (_mgr) {
            _mgr->setClientConnected(true);
        }
    }

    void onDisconnect(BLEServer* pServer) override {
        (void)pServer;
        if (_mgr) {
            _mgr->setClientConnected(false);
        }
    }

private:
    BleServiceManager* _mgr;
};

#endif

BleServiceManager::BleServiceManager()
    : _initialized(false),
      _client_connected(false),
      _restart_advertising(false),
      _sequence_id(0)
#ifdef TARGET_ESP32
      , _pServer(nullptr),
      _pService(nullptr),
      _pTelemetryChar(nullptr),
      _pStatusChar(nullptr)
#endif
{}

bool BleServiceManager::init(const char* device_name) {
#ifdef TARGET_ESP32
    BLEDevice::init(device_name);

    // Create GATT Server
    _pServer = BLEDevice::createServer();
    if (!_pServer) return false;
    _pServer->setCallbacks(new ServerCallbacks(this));

    // Create Service
    _pService = _pServer->createService(BLE_SERVICE_UUID);
    if (!_pService) return false;

    // Create Telemetry Characteristic (Notify)
    _pTelemetryChar = _pService->createCharacteristic(
        BLE_CHAR_TELEMETRY_UUID,
        BLECharacteristic::PROPERTY_NOTIFY | BLECharacteristic::PROPERTY_READ
    );
    _pTelemetryChar->addDescriptor(new BLE2902());

    // Create Device Status Characteristic (Read + Notify)
    _pStatusChar = _pService->createCharacteristic(
        BLE_CHAR_STATUS_UUID,
        BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY
    );
    _pStatusChar->addDescriptor(new BLE2902());

    // Initial default status payload
    BleDeviceStatusPayload initial_status = {
        BLE_PROTOCOL_VERSION,
        0, // Not ready
        0, // Uncalibrated
        0, // IMU disconnected
        static_cast<uint8_t>(PostureState::UNKNOWN),
        0  // No client connected
    };
    _pStatusChar->setValue(reinterpret_cast<uint8_t*>(&initial_status), sizeof(initial_status));

    // Start Service
    _pService->start();

    // Configure and start advertising
    BLEAdvertising* pAdvertising = BLEDevice::getAdvertising();
    pAdvertising->addServiceUUID(BLE_SERVICE_UUID);
    pAdvertising->setScanResponse(true);
    pAdvertising->setMinPreferred(0x06); // Functions that help with iPhone connections issue
    pAdvertising->setMinPreferred(0x12);
    BLEDevice::startAdvertising();

    _initialized = true;
    return true;
#else
    // Host / simulation stub
    (void)device_name;
    _initialized = true;
    return true;
#endif
}

bool BleServiceManager::notifyTelemetry(const BleTelemetryPayload& payload) {
    if (!_initialized || !_client_connected) {
        return false;
    }

#ifdef TARGET_ESP32
    if (_pTelemetryChar) {
        _pTelemetryChar->setValue(reinterpret_cast<const uint8_t*>(&payload), sizeof(payload));
        _pTelemetryChar->notify();
        return true;
    }
#endif
    return false;
}

bool BleServiceManager::updateDeviceStatus(const BleDeviceStatusPayload& status, bool notify) {
    if (!_initialized) return false;

#ifdef TARGET_ESP32
    if (_pStatusChar) {
        _pStatusChar->setValue(reinterpret_cast<const uint8_t*>(&status), sizeof(status));
        if (notify && _client_connected) {
            _pStatusChar->notify();
        }
        return true;
    }
#else
    (void)status;
    (void)notify;
#endif
    return false;
}

bool BleServiceManager::isClientConnected() const {
    return _client_connected;
}

uint16_t BleServiceManager::getNextSequenceId() {
    return ++_sequence_id;
}

void BleServiceManager::setClientConnected(bool connected) {
    _client_connected = connected;
    if (!connected) {
        _restart_advertising = true;
    }
}

void BleServiceManager::poll() {
    if (_restart_advertising) {
        _restart_advertising = false;
        delay(50); // Small cooldown before restarting advertising
#ifdef TARGET_ESP32
        BLEDevice::startAdvertising();
#endif
    }
}
