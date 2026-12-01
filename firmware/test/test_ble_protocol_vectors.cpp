#include <cassert>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#include "../include/config.h"
#include "../include/types.h"

/**
 * Host C++ cross-language BLE protocol verifier.
 * Validates firmware packed structs (BleTelemetryPayload, BleDeviceStatusPayload),
 * field offsets, sizes, UUIDs, endianness, and byte-level representation against
 * tests/fixtures/ble_protocol_vectors.json.
 */

static std::string toHex(const uint8_t* data, size_t len) {
    std::ostringstream oss;
    for (size_t i = 0; i < len; ++i) {
        oss << std::hex << std::setw(2) << std::setfill('0') << static_cast<int>(data[i]);
    }
    return oss.str();
}

static std::vector<uint8_t> fromHex(const std::string& hex) {
    std::vector<uint8_t> out;
    for (size_t i = 0; i + 1 < hex.size(); i += 2) {
        unsigned int byteVal = 0;
        std::istringstream iss(hex.substr(i, 2));
        iss >> std::hex >> byteVal;
        out.push_back(static_cast<uint8_t>(byteVal & 0xFF));
    }
    return out;
}

static std::string readFile(const std::string& path) {
    std::ifstream ifs(path);
    if (!ifs.is_open()) return "";
    std::ostringstream oss;
    oss << ifs.rdbuf();
    return oss.str();
}

// Minimal JSON field extractor for the deterministic fixture array items
static std::string extractStringField(const std::string& block, const std::string& key) {
    std::string pat = "\"" + key + "\":";
    size_t pos = block.find(pat);
    if (pos == std::string::npos) return "";
    size_t q1 = block.find('"', pos + pat.size());
    if (q1 == std::string::npos) return "";
    size_t q2 = block.find('"', q1 + 1);
    if (q2 == std::string::npos) return "";
    return block.substr(q1 + 1, q2 - q1 - 1);
}

static long long extractIntField(const std::string& block, const std::string& key) {
    std::string pat = "\"" + key + "\":";
    size_t pos = block.find(pat);
    assert(pos != std::string::npos);
    pos += pat.size();
    while (pos < block.size() && (block[pos] == ' ' || block[pos] == '\t')) ++pos;
    return std::stoll(block.substr(pos));
}

static bool extractBoolField(const std::string& block, const std::string& key) {
    std::string pat = "\"" + key + "\":";
    size_t pos = block.find(pat);
    assert(pos != std::string::npos);
    pos += pat.size();
    while (pos < block.size() && (block[pos] == ' ' || block[pos] == '\t')) ++pos;
    return block.compare(pos, 4, "true") == 0;
}

static std::vector<std::string> splitSectionObjects(const std::string& json, const std::string& sectionKey) {
    std::vector<std::string> items;
    size_t sec = json.find("\"" + sectionKey + "\"");
    assert(sec != std::string::npos);
    size_t arrStart = json.find('[', sec);
    assert(arrStart != std::string::npos);

    int depth = 0;
    size_t objStart = std::string::npos;
    for (size_t i = arrStart + 1; i < json.size(); ++i) {
        if (json[i] == ']' && depth == 0) break;
        if (json[i] == '{') {
            if (depth == 0) objStart = i;
            ++depth;
        } else if (json[i] == '}') {
            --depth;
            if (depth == 0 && objStart != std::string::npos) {
                items.push_back(json.substr(objStart, i - objStart + 1));
                objStart = std::string::npos;
            }
        }
    }
    return items;
}

int main(int argc, char** argv) {
    std::string fixturePath = (argc > 1) ? argv[1] : "tests/fixtures/ble_protocol_vectors.json";
    std::string json = readFile(fixturePath);
    if (json.empty()) {
        std::cerr << "ERROR: Could not open fixture file: " << fixturePath << std::endl;
        return 2;
    }

    // 1. Validate firmware struct layout and offsets strictly
    static_assert(sizeof(BleTelemetryPayload) == 14, "BleTelemetryPayload must be exactly 14 bytes");
    static_assert(sizeof(BleDeviceStatusPayload) == 6, "BleDeviceStatusPayload must be exactly 6 bytes");

    assert(offsetof(BleTelemetryPayload, version) == 0);
    assert(offsetof(BleTelemetryPayload, timestamp_ms) == 1);
    assert(offsetof(BleTelemetryPayload, pitch_centi_deg) == 5);
    assert(offsetof(BleTelemetryPayload, roll_centi_deg) == 7);
    assert(offsetof(BleTelemetryPayload, posture_state) == 9);
    assert(offsetof(BleTelemetryPayload, sensor_valid) == 10);
    assert(offsetof(BleTelemetryPayload, calibration_status) == 11);
    assert(offsetof(BleTelemetryPayload, sequence_id) == 12);

    assert(offsetof(BleDeviceStatusPayload, version) == 0);
    assert(offsetof(BleDeviceStatusPayload, device_ready) == 1);
    assert(offsetof(BleDeviceStatusPayload, calibration_status) == 2);
    assert(offsetof(BleDeviceStatusPayload, imu_connected) == 3);
    assert(offsetof(BleDeviceStatusPayload, current_posture_state) == 4);
    assert(offsetof(BleDeviceStatusPayload, ble_client_connected) == 5);

    // 2. Validate UUIDs & constants against fixture
    assert(std::string(BLE_SERVICE_UUID) == extractStringField(json, "service_uuid"));
    assert(std::string(BLE_CHAR_TELEMETRY_UUID) == extractStringField(json, "telemetry_char_uuid"));
    assert(std::string(BLE_CHAR_STATUS_UUID) == extractStringField(json, "status_char_uuid"));
    assert(BLE_PROTOCOL_VERSION == static_cast<uint8_t>(extractIntField(json, "expected_version")));

    // 3. Verify all valid telemetry vectors encode and decode identically
    auto telemVecs = splitSectionObjects(json, "telemetry_valid_vectors");
    assert(!telemVecs.empty());
    for (const auto& obj : telemVecs) {
        std::string name = extractStringField(obj, "name");
        std::string hexStr = extractStringField(obj, "hex");

        BleTelemetryPayload payload{};
        payload.version = static_cast<uint8_t>(extractIntField(obj, "version"));
        payload.timestamp_ms = static_cast<uint32_t>(extractIntField(obj, "timestamp_ms"));
        payload.pitch_centi_deg = static_cast<int16_t>(extractIntField(obj, "pitch_centi_deg"));
        payload.roll_centi_deg = static_cast<int16_t>(extractIntField(obj, "roll_centi_deg"));
        payload.posture_state = static_cast<uint8_t>(extractIntField(obj, "posture_state_code"));
        payload.sensor_valid = extractBoolField(obj, "sensor_valid") ? 1 : 0;
        payload.calibration_status = static_cast<uint8_t>(extractIntField(obj, "calibration_status_code"));
        payload.sequence_id = static_cast<uint16_t>(extractIntField(obj, "sequence_id"));

        std::string actualHex = toHex(reinterpret_cast<const uint8_t*>(&payload), sizeof(payload));
        if (actualHex != hexStr) {
            std::cerr << "FAIL telemetry encode [" << name << "]: expected " << hexStr << " got " << actualHex << std::endl;
            return 1;
        }

        // Also test byte-level copy into struct (decode)
        auto rawBytes = fromHex(hexStr);
        assert(rawBytes.size() == sizeof(BleTelemetryPayload));
        BleTelemetryPayload decoded{};
        std::memcpy(&decoded, rawBytes.data(), sizeof(decoded));
        assert(decoded.version == payload.version);
        assert(decoded.timestamp_ms == payload.timestamp_ms);
        assert(decoded.pitch_centi_deg == payload.pitch_centi_deg);
        assert(decoded.roll_centi_deg == payload.roll_centi_deg);
        assert(decoded.posture_state == payload.posture_state);
        assert(decoded.sensor_valid == payload.sensor_valid);
        assert(decoded.calibration_status == payload.calibration_status);
        assert(decoded.sequence_id == payload.sequence_id);
    }

    // 4. Verify all valid device status vectors encode and decode identically
    auto statusVecs = splitSectionObjects(json, "status_valid_vectors");
    assert(!statusVecs.empty());
    for (const auto& obj : statusVecs) {
        std::string name = extractStringField(obj, "name");
        std::string hexStr = extractStringField(obj, "hex");

        BleDeviceStatusPayload status{};
        status.version = static_cast<uint8_t>(extractIntField(obj, "version"));
        status.device_ready = extractBoolField(obj, "device_ready") ? 1 : 0;
        status.calibration_status = static_cast<uint8_t>(extractIntField(obj, "calibration_status_code"));
        status.imu_connected = extractBoolField(obj, "imu_connected") ? 1 : 0;
        status.current_posture_state = static_cast<uint8_t>(extractIntField(obj, "current_posture_state_code"));
        status.ble_client_connected = extractBoolField(obj, "ble_client_connected") ? 1 : 0;

        std::string actualHex = toHex(reinterpret_cast<const uint8_t*>(&status), sizeof(status));
        if (actualHex != hexStr) {
            std::cerr << "FAIL status encode [" << name << "]: expected " << hexStr << " got " << actualHex << std::endl;
            return 1;
        }
    }

    std::cout << "C++ BLE Protocol Verifier PASSED: "
              << telemVecs.size() << " telemetry vectors, "
              << statusVecs.size() << " status vectors verified." << std::endl;
    return 0;
}
