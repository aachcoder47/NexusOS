/**
 * @file modbus_plc_adapter.hpp
 * @brief Modbus TCP / OPC-UA Industrial PLC Adapter for Automated Doors & Conveyors.
 */

#ifndef NEXUS_BRIDGES_MODBUS_PLC_ADAPTER_HPP
#define NEXUS_BRIDGES_MODBUS_PLC_ADAPTER_HPP

#include <cstdint>
#include <cstddef>

namespace nexus::bridges {

enum class DoorState : uint8_t {
    CLOSED = 0,
    OPENING = 1,
    OPEN = 2,
    CLOSING = 3,
    FAULT = 4
};

struct PlcDeviceSignals {
    uint16_t device_id{1};
    uint16_t zone_id{0};
    DoorState door_state{DoorState::CLOSED};
    bool door_open_requested{false};
    bool conveyor_ready{true};
    bool pallet_transfer_active{false};
    uint16_t plc_register_status{0};
};

/**
 * @brief Builds/parses Modbus TCP MBAP ADUs and manages OPC-UA/Modbus PLC door & conveyor handshakes.
 */
class ModbusPlcAdapter {
public:
    static constexpr size_t MAX_PLCS = 32u;

    ModbusPlcAdapter() noexcept;

    /**
     * @brief Register an automated door or conveyor PLC guarding a warehouse zone.
     */
    bool register_plc(uint16_t device_id, uint16_t zone_id) noexcept;

    /**
     * @brief Build a valid Modbus TCP Write Single Coil (FC 0x05) frame (12 bytes).
     */
    static size_t build_write_single_coil(
        uint16_t transaction_id,
        uint8_t unit_id,
        uint16_t coil_addr,
        bool value,
        uint8_t out_frame[12]
    ) noexcept;

    /**
     * @brief Build a valid Modbus TCP Read Coils (FC 0x01) frame (12 bytes).
     */
    static size_t build_read_coils(
        uint16_t transaction_id,
        uint8_t unit_id,
        uint16_t start_addr,
        uint16_t quantity,
        uint8_t out_frame[12]
    ) noexcept;

    /**
     * @brief Parse a Modbus TCP response frame and update internal PLC coil/register state.
     */
    bool parse_modbus_response(const uint8_t* frame, size_t len) noexcept;

    /**
     * @brief Request automated door opening or conveyor handshake for a zone.
     * Returns true once door is OPEN and conveyor is ready for robot transit.
     */
    bool request_zone_clearance(uint16_t zone_id, double dt_s) noexcept;

    const PlcDeviceSignals* get_plc_by_zone(uint16_t zone_id) const noexcept;

private:
    PlcDeviceSignals devices_[MAX_PLCS]{};
    double open_timers_[MAX_PLCS]{};
    size_t count_{0};
};

}  // namespace nexus::bridges

#endif  // NEXUS_BRIDGES_MODBUS_PLC_ADAPTER_HPP
