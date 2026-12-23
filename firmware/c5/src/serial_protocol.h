#pragma once

#include <cstddef>
#include <cstdint>

namespace hexapod {
namespace protocol {

// ============================================================
// Binary Frame Protocol (coexists with $JSON\n frames on UART2)
// Frame: [0xAA] [0x55] [type:1] [len:2 LE] [payload:len] [crc16:2 LE]
// ============================================================

constexpr uint8_t  FRAME_MARKER_0   = 0xAA;
constexpr uint8_t  FRAME_MARKER_1   = 0x55;
constexpr uint16_t FRAME_HEADER_LEN = 5;   // markers(2) + type(1) + len(2)
constexpr uint16_t FRAME_MAX_PAYLOAD = 256;

// Packet types
enum class BinaryType : uint8_t {
    IMU_TELEMETRY  = 0x01,  // C6→ESP32, 28B, 50Hz
    STATUS_REPORT  = 0x02,  // ESP32→C6, 12B, 1Hz or on change
    HEARTBEAT      = 0x03,  // bidirectional, 4B, 1Hz
    IMU_RAW        = 0x04,  // C6→ESP32, 28B, 50Hz (reserved, unfiltered)
    PING           = 0xF0,  // bidirectional, 5B
    PONG           = 0xF1,  // bidirectional, 5B
};

// CRC-16/Modbus
uint16_t crc16(const uint8_t* data, size_t len);

// --- STATUS_REPORT payload (12 bytes) ---
struct StatusReport {
    uint32_t timestamp_ms;
    uint16_t battery_mv;
    uint8_t  movement_mode;
    uint8_t  speed_percent;   // 25..100
    uint8_t  flags;           // bit0=lowBattery, bit1=calibrating, bit2=cpgActive
    uint8_t  queue_depth;
    uint16_t loop_time_us;
};

// Encode STATUS_REPORT to binary frame, returns frame length.
// out must be at least FRAME_HEADER_LEN + 12 + 2 bytes (19).
size_t encodeStatusReport(const StatusReport& status, uint8_t* out, size_t outMax);

// --- Frame Parser ---

// Parser state machine that handles the interleaved JSON + Binary stream on UART2.
class FrameParser {
public:
    FrameParser();

    enum class Event {
        NONE,
        JSON_COMPLETE,     // a complete JSON frame ($...\n) is ready
        BINARY_COMPLETE,   // a complete binary frame is ready
    };

    // Feed one byte at a time. Returns the event type.
    Event feed(uint8_t byte);

    // Access parsed data
    const char*   jsonData()   const { return jsonBuf_; }
    size_t        jsonLen()    const { return jsonLen_; }
    BinaryType    binaryType() const { return binaryType_; }
    const uint8_t* binaryPayload() const { return binaryPayload_; }
    size_t        binaryPayloadLen() const { return binaryPayloadLen_; }

    void reset();
    bool isIdle() const { return state_ == State::IDLE; }

private:
    enum class State {
        IDLE,
        IN_JSON,
        IN_BINARY_MARKER,
        IN_BINARY_HEADER,
        IN_BINARY_PAYLOAD,
        IN_BINARY_CRC,
    };

    State state_;

    // JSON buffer
    static constexpr size_t kJsonMax = 512;
    char   jsonBuf_[kJsonMax + 1];
    size_t jsonLen_;

    // Binary buffer
    BinaryType binaryType_;
    uint8_t  binaryPayload_[FRAME_MAX_PAYLOAD];
    size_t   binaryPayloadLen_;
    uint16_t binaryLen_;      // payload length from header
    uint16_t binaryCrcRx_;    // received CRC
    size_t   binaryByteIdx_;  // bytes consumed within current binary parse phase
};

// --- C6 connection tracking ---
bool isC6Connected();
void heartbeatReceived(uint32_t timestampMs);
void updateC6Connection(unsigned long nowMs);

} // namespace protocol
} // namespace hexapod
