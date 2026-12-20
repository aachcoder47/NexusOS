/**
 * @file modbus_plc_adapter.cpp
 * @brief Modbus TCP MBAP framing & automated warehouse door/conveyor handshake state machine.
 */

#include "bridges/modbus_plc_adapter.hpp"
#include <cstring>

namespace nexus::bridges {

ModbusPlcAdapter::ModbusPlcAdapter() noexcept {
    for (size_t i = 0; i < MAX_PLCS; ++i) {
        devices_[i] = PlcDeviceSignals{};
        open_timers_[i] = 0.0;
    }
}

bool ModbusPlcAdapter::register_plc(uint16_t device_id, uint16_t zone_id) noexcept {
    if (count_ >= MAX_PLCS) return false;
    devices_[count_] = PlcDeviceSignals{};
    devices_[count_].device_id = device_id;
    devices_[count_].zone_id = zone_id;
    devices_[count_].conveyor_ready = true;
    open_timers_[count_] = 0.0;
    ++count_;
    return true;
}

size_t ModbusPlcAdapter::build_write_single_coil(
    uint16_t transaction_id,
    uint8_t unit_id,
    uint16_t coil_addr,
    bool value,
    uint8_t out_frame[12]
) noexcept {
    // Modbus TCP MBAP Header (7 bytes) + PDU (5 bytes) = 12 bytes
    out_frame[0] = static_cast<uint8_t>((transaction_id >> 8) & 0xFFu);
    out_frame[1] = static_cast<uint8_t>(transaction_id & 0xFFu);
    out_frame[2] = 0x00;  // Protocol ID hi (0 = Modbus)
    out_frame[3] = 0x00;  // Protocol ID lo
    out_frame[4] = 0x00;  // Length hi
    out_frame[5] = 0x06;  // Length lo (Unit ID + 5 PDU bytes)
    out_frame[6] = unit_id;
    out_frame[7] = 0x05;  // FC 0x05: Write Single Coil
    out_frame[8] = static_cast<uint8_t>((coil_addr >> 8) & 0xFFu);
    out_frame[9] = static_cast<uint8_t>(coil_addr & 0xFFu);
    out_frame[10] = value ? 0xFFu : 0x00u;
    out_frame[11] = 0x00u;
    return 12u;
}

size_t ModbusPlcAdapter::build_read_coils(
    uint16_t transaction_id,
    uint8_t unit_id,
    uint16_t start_addr,
    uint16_t quantity,
    uint8_t out_frame[12]
) noexcept {
    out_frame[0] = static_cast<uint8_t>((transaction_id >> 8) & 0xFFu);
    out_frame[1] = static_cast<uint8_t>(transaction_id & 0xFFu);
    out_frame[2] = 0x00;
    out_frame[3] = 0x00;
    out_frame[4] = 0x00;
    out_frame[5] = 0x06;
    out_frame[6] = unit_id;
    out_frame[7] = 0x01;  // FC 0x01: Read Coils
    out_frame[8] = static_cast<uint8_t>((start_addr >> 8) & 0xFFu);
    out_frame[9] = static_cast<uint8_t>(start_addr & 0xFFu);
    out_frame[10] = static_cast<uint8_t>((quantity >> 8) & 0xFFu);
    out_frame[11] = static_cast<uint8_t>(quantity & 0xFFu);
    return 12u;
}

bool ModbusPlcAdapter::parse_modbus_response(const uint8_t* frame, size_t len) noexcept {
    if (!frame || len < 10u) return false;
    // Verify Modbus Protocol Identifier == 0x0000
    if (frame[2] != 0x00 || frame[3] != 0x00) return false;
    const uint8_t unit_id = frame[6];
    const uint8_t fc = frame[7];

    for (size_t i = 0; i < count_; ++i) {
        if (devices_[i].device_id == unit_id) {
            if (fc == 0x01 && len >= 10u) {
                const uint8_t coils = frame[9];
                devices_[i].door_state = (coils & 0x01u) ? DoorState::OPEN : DoorState::CLOSED;
                devices_[i].conveyor_ready = (coils & 0x02u) != 0u;
                return true;
            }
            if (fc == 0x05 && len >= 12u) {
                const bool on = (frame[10] == 0xFFu);
                devices_[i].door_open_requested = on;
                if (on) devices_[i].door_state = DoorState::OPENING;
                return true;
            }
        }
    }
    return false;
}

bool ModbusPlcAdapter::request_zone_clearance(uint16_t zone_id, double dt_s) noexcept {
    for (size_t i = 0; i < count_; ++i) {
        if (devices_[i].zone_id == zone_id) {
            auto& d = devices_[i];
            d.door_open_requested = true;
            if (d.door_state == DoorState::CLOSED || d.door_state == DoorState::CLOSING) {
                d.door_state = DoorState::OPENING;
                open_timers_[i] = 0.0;
            } else if (d.door_state == DoorState::OPENING) {
                open_timers_[i] += dt_s;
                if (open_timers_[i] >= 0.35) {
                    d.door_state = DoorState::OPEN;
                }
            }
            return (d.door_state == DoorState::OPEN) && d.conveyor_ready;
        }
    }
    return true;  // No PLC door guarding this zone
}

const PlcDeviceSignals* ModbusPlcAdapter::get_plc_by_zone(uint16_t zone_id) const noexcept {
    for (size_t i = 0; i < count_; ++i) {
        if (devices_[i].zone_id == zone_id) return &devices_[i];
    }
    return nullptr;
}

}  // namespace nexus::bridges
