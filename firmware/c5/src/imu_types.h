#pragma once

#include <cstdint>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

namespace hexapod {

// IMU telemetry frame from C6 (28 bytes payload)
// Aligned with protocol binary frame type 0x01
struct ImuData {
    uint32_t timestamp_ms = 0;
    float    roll_deg     = 0.0f;
    float    pitch_deg    = 0.0f;
    float    yaw_rate_dps = 0.0f;
    float    accel_x_mg   = 0.0f;
    float    accel_y_mg   = 0.0f;
    float    accel_z_mg   = 0.0f;
    bool     fresh        = false;
};

// Thread-safe IMU data exchange
class ImuDataBuffer {
public:
    ImuDataBuffer();
    ~ImuDataBuffer();

    void write(const ImuData& data);
    ImuData read();           // returns copy, clears fresh flag
    bool hasFresh() const;    // non-blocking check

private:
    ImuData data_;
    mutable SemaphoreHandle_t mutex_;
};

// Global shared IMU buffer
extern ImuDataBuffer g_imuBuffer;

} // namespace hexapod
