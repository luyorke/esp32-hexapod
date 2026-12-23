#include "serial_protocol.h"

namespace hexapod {
namespace protocol {

// ============================================================
// CRC-16/Modbus (poly=0x8005, init=0xFFFF)
// ============================================================
static const uint16_t kCrcTable[256] = {
    0x0000,0xC0C1,0xC181,0x0140,0xC301,0x03C0,0x0280,0xC241,
    0xC601,0x06C0,0x0780,0xC741,0x0500,0xC5C1,0xC481,0x0440,
    0xCC01,0x0CC0,0x0D80,0xCD41,0x0F00,0xCFC1,0xCE81,0x0E40,
    0x0A00,0xCAC1,0xCB81,0x0B40,0xC901,0x09C0,0x0880,0xC841,
    0xD801,0x18C0,0x1980,0xD941,0x1B00,0xDBC1,0xDA81,0x1A40,
    0x1E00,0xDEC1,0xDF81,0x1F40,0xDD01,0x1DC0,0x1C80,0xDC41,
    0x1400,0xD4C1,0xD581,0x1540,0xD701,0x17C0,0x1680,0xD641,
    0xD201,0x12C0,0x1380,0xD341,0x1100,0xD1C1,0xD081,0x1040,
    0xF001,0x30C0,0x3180,0xF141,0x3300,0xF3C1,0xF281,0x3240,
    0x3600,0xF6C1,0xF781,0x3740,0xF501,0x35C0,0x3480,0xF441,
    0x3C00,0xFCC1,0xFD81,0x3D40,0xFF01,0x3FC0,0x3E80,0xFE41,
    0xFA01,0x3AC0,0x3B80,0xFB41,0x3900,0xF9C1,0xF881,0x3840,
    0x2800,0xE8C1,0xE981,0x2940,0xEB01,0x2BC0,0x2A80,0xEA41,
    0xEE01,0x2EC0,0x2F80,0xEF41,0x2D00,0xEDC1,0xEC81,0x2C40,
    0xE401,0x24C0,0x2580,0xE541,0x2700,0xE7C1,0xE681,0x2640,
    0x2200,0xE2C1,0xE381,0x2340,0xE101,0x21C0,0x2080,0xE041,
    0xA001,0x60C0,0x6180,0xA141,0x6300,0xA3C1,0xA281,0x6240,
    0x6600,0xA6C1,0xA781,0x6740,0xA501,0x65C0,0x6480,0xA441,
    0x6C00,0xACC1,0xAD81,0x6D40,0xAF01,0x6FC0,0x6E80,0xAE41,
    0xAA01,0x6AC0,0x6B80,0xAB41,0x6900,0xA9C1,0xA881,0x6840,
    0x7800,0xB8C1,0xB981,0x7940,0xBB01,0x7BC0,0x7A80,0xBA41,
    0xBE01,0x7EC0,0x7F80,0xBF41,0x7D00,0xBDC1,0xBC81,0x7C40,
    0xB401,0x74C0,0x7580,0xB541,0x7700,0xB7C1,0xB681,0x7640,
    0x7200,0xB2C1,0xB381,0x7340,0xB101,0x71C0,0x7080,0xB041,
    0x5000,0x90C1,0x9181,0x5140,0x9301,0x53C0,0x5280,0x9241,
    0x9601,0x56C0,0x5780,0x9741,0x5500,0x95C1,0x9481,0x5440,
    0x9C01,0x5CC0,0x5D80,0x9D41,0x5F00,0x9FC1,0x9E81,0x5E40,
    0x5A00,0x9AC1,0x9B81,0x5B40,0x9901,0x59C0,0x5880,0x9841,
    0x8801,0x48C0,0x4980,0x8941,0x4B00,0x8BC1,0x8A81,0x4A40,
    0x4E00,0x8EC1,0x8F81,0x4F40,0x8D01,0x4DC0,0x4C80,0x8C41,
    0x4400,0x84C1,0x8581,0x4540,0x8701,0x47C0,0x4680,0x8641,
    0x8201,0x42C0,0x4380,0x8341,0x4100,0x81C1,0x8081,0x4040,
};

uint16_t crc16(const uint8_t* data, size_t len) {
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; ++i) {
        const uint8_t idx = (crc ^ data[i]) & 0xFF;
        crc = (crc >> 8) ^ kCrcTable[idx];
    }
    return crc;
}

// ============================================================
// STATUS_REPORT encoding
// ============================================================
size_t encodeStatusReport(const StatusReport& status, uint8_t* out, size_t outMax) {
    constexpr size_t payloadLen = 12;
    constexpr size_t frameLen = FRAME_HEADER_LEN + payloadLen + 2; // hdr(5)+payload+crc(2) = 19
    if (outMax < frameLen) return 0;

    out[0] = FRAME_MARKER_0;
    out[1] = FRAME_MARKER_1;
    out[2] = static_cast<uint8_t>(BinaryType::STATUS_REPORT);
    out[3] = payloadLen & 0xFF;
    out[4] = (payloadLen >> 8) & 0xFF;

    // Payload: 12 bytes little-endian
    size_t off = 5;
    auto w32 = [&](uint32_t v) { out[off++]=v&0xFF; out[off++]=v>>8&0xFF; out[off++]=v>>16&0xFF; out[off++]=v>>24; };
    auto w16 = [&](uint16_t v) { out[off++]=v&0xFF; out[off++]=v>>8&0xFF; };
    auto w8  = [&](uint8_t v)  { out[off++]=v; };

    w32(status.timestamp_ms);
    w16(status.battery_mv);
    w8(status.movement_mode);
    w8(status.speed_percent);
    w8(status.flags);
    w8(status.queue_depth);
    w16(status.loop_time_us);

    // CRC over [type + len_lo + len_hi + payload]
    uint16_t crc = crc16(out + 2, 3 + payloadLen);
    out[off++] = crc & 0xFF;
    out[off++] = (crc >> 8) & 0xFF;

    return off; // should equal frameLen
}

// ============================================================
// FrameParser implementation
// ============================================================
FrameParser::FrameParser()
    : state_(State::IDLE)
    , jsonLen_(0)
    , binaryType_(BinaryType::IMU_TELEMETRY)
    , binaryPayloadLen_(0)
    , binaryLen_(0)
    , binaryCrcRx_(0)
    , binaryByteIdx_(0)
{
    jsonBuf_[0] = '\0';
}

void FrameParser::reset() {
    state_ = State::IDLE;
    jsonLen_ = 0;
    jsonBuf_[0] = '\0';
    binaryPayloadLen_ = 0;
}

FrameParser::Event FrameParser::feed(uint8_t byte) {
    switch (state_) {
    // -------------------- IDLE --------------------
    case State::IDLE:
        if (byte == '$') {
            state_ = State::IN_JSON;
            jsonLen_ = 0;
            return Event::NONE;
        }
        if (byte == FRAME_MARKER_0) {
            state_ = State::IN_BINARY_MARKER;
            return Event::NONE;
        }
        return Event::NONE;

    // -------------------- JSON --------------------
    case State::IN_JSON:
        if (byte == '\n' || byte == '\r') {
            state_ = State::IDLE;
            jsonBuf_[jsonLen_] = '\0';
            if (jsonLen_ > 0) {
                return Event::JSON_COMPLETE;
            }
            return Event::NONE;
        }
        if (jsonLen_ < kJsonMax) {
            jsonBuf_[jsonLen_++] = static_cast<char>(byte);
        } else {
            // JSON frame too long — discard and return to IDLE (matches C6 behaviour)
            state_ = State::IDLE;
            jsonLen_ = 0;
        }
        return Event::NONE;

    // -------------------- BINARY: wait for 0x55 --------------------
    case State::IN_BINARY_MARKER:
        if (byte == FRAME_MARKER_1) {
            state_ = State::IN_BINARY_HEADER;
            binaryByteIdx_ = 0;
            return Event::NONE;
        }
        // false start: go back to IDLE
        state_ = State::IDLE;
        return Event::NONE;

    // -------------------- BINARY: read type + len(2) --------------------
    case State::IN_BINARY_HEADER: {
        if (binaryByteIdx_ == 0) {
            binaryType_ = static_cast<BinaryType>(byte);
        } else if (binaryByteIdx_ == 1) {
            binaryLen_ = byte;
        } else if (binaryByteIdx_ == 2) {
            binaryLen_ |= (static_cast<uint16_t>(byte) << 8);
        }
        binaryByteIdx_++;

        if (binaryByteIdx_ == 3) {
            if (binaryLen_ > FRAME_MAX_PAYLOAD) {
                // invalid length, discard
                state_ = State::IDLE;
                return Event::NONE;
            }
            if (binaryLen_ == 0) {
                // zero-length payload, jump to CRC
                state_ = State::IN_BINARY_CRC;
                binaryByteIdx_ = 0;
                binaryPayloadLen_ = 0;
            } else {
                state_ = State::IN_BINARY_PAYLOAD;
                binaryByteIdx_ = 0;
            }
        }
        return Event::NONE;
    }

    // -------------------- BINARY: read payload --------------------
    case State::IN_BINARY_PAYLOAD:
        binaryPayload_[binaryByteIdx_] = byte;
        binaryByteIdx_++;
        if (binaryByteIdx_ >= binaryLen_) {
            binaryPayloadLen_ = binaryLen_;
            state_ = State::IN_BINARY_CRC;
            binaryByteIdx_ = 0;
        }
        return Event::NONE;

    // -------------------- BINARY: read CRC16 (2 bytes) --------------------
    case State::IN_BINARY_CRC:
        if (binaryByteIdx_ == 0) {
            binaryCrcRx_ = byte;
            binaryByteIdx_ = 1;
            return Event::NONE;
        } else {
            binaryCrcRx_ |= (static_cast<uint16_t>(byte) << 8);
            state_ = State::IDLE;

            // Compute CRC over [type + len + payload]
            // We need to reconstruct the buffer for CRC computation
            uint8_t crcBuf[3 + FRAME_MAX_PAYLOAD];
            crcBuf[0] = static_cast<uint8_t>(binaryType_);
            crcBuf[1] = binaryLen_ & 0xFF;
            crcBuf[2] = (binaryLen_ >> 8) & 0xFF;
            if (binaryPayloadLen_ > 0) {
                for (size_t i = 0; i < binaryPayloadLen_; ++i) {
                    crcBuf[3 + i] = binaryPayload_[i];
                }
            }
            uint16_t computed = crc16(crcBuf, 3 + binaryPayloadLen_);

            if (computed == binaryCrcRx_) {
                return Event::BINARY_COMPLETE;
            }
            // CRC mismatch: silently drop
            return Event::NONE;
        }
    }
    return Event::NONE;
}

// ============================================================
// C6 connection tracking
// ============================================================
static uint32_t g_lastHeartbeatMs = 0;
static bool     g_c6Connected     = false;
static constexpr unsigned long kHeartbeatTimeoutMs = 2000;

bool isC6Connected() {
    return g_c6Connected;
}

void heartbeatReceived(uint32_t timestampMs) {
    g_lastHeartbeatMs = timestampMs;
    g_c6Connected = true;
}

void updateC6Connection(unsigned long nowMs) {
    if (!g_c6Connected) return;
    if (nowMs - static_cast<unsigned long>(g_lastHeartbeatMs) > kHeartbeatTimeoutMs) {
        g_c6Connected = false;
    }
}

} // namespace protocol
} // namespace hexapod
