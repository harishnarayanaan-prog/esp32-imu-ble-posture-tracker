#pragma once

#include "config.h"
#include "types.h"
#include <stdint.h>
#include <stdbool.h>

#ifdef TARGET_ESP32
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#endif

/**
 * @class BleServiceManager
 * @brief Manages the ESP32 BLE GATT Server, service advertising, connection callbacks,
 * and non-blocking transmission of structured binary telemetry and device status.
 */
class BleServiceManager {
public:
    BleServiceManager();
    ~BleServiceManager() = default;

    /**
     * @brief Initialize BLE stack, register GATT service and characteristics, and start advertising.
     * @param device_name Human-readable BLE advertised device name.
     * @return true if initialized successfully, false otherwise.
     */
    bool init(const char* device_name = BLE_DEVICE_NAME);

    /**
     * @brief Transmit 14-byte telemetry payload to subscribed BLE client.
     * Non-blocking: returns immediately if no client connected or notifications disabled.
     * @param payload 14-byte packed binary telemetry data.
     * @return true if notification queued to stack, false if dropped or client not connected.
     */
    bool notifyTelemetry(const BleTelemetryPayload& payload);

    /**
     * @brief Update and optionally notify the 6-byte device status characteristic.
     * @param status 6-byte packed device status data.
     * @param notify Whether to send a BLE notification in addition to updating read value.
     * @return true if updated successfully.
     */
    bool updateDeviceStatus(const BleDeviceStatusPayload& status, bool notify = false);

    /**
     * @brief Check whether a central client is currently connected.
     */
    bool isClientConnected() const;

    /**
     * @brief Get monotonic transmission sequence counter.
     */
    uint16_t getNextSequenceId();

    /**
     * @brief Service periodic tasks (e.g. restart advertising after disconnect).
     */
    void poll();

    // Internal callback interface for server state
    void setClientConnected(bool connected);

private:
    bool _initialized;
    bool _client_connected;
    bool _restart_advertising;
    uint16_t _sequence_id;

#ifdef TARGET_ESP32
    BLEServer* _pServer;
    BLEService* _pService;
    BLECharacteristic* _pTelemetryChar;
    BLECharacteristic* _pStatusChar;
#endif
};
