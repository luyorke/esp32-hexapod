#include "imu_types.h"

namespace hexapod {

ImuDataBuffer::ImuDataBuffer() {
    mutex_ = nullptr; // lazily created on first use
}

ImuDataBuffer::~ImuDataBuffer() {
    if (mutex_) {
        vSemaphoreDelete(mutex_);
        mutex_ = nullptr;
    }
}

static void ensureMutex(SemaphoreHandle_t& m) {
    if (!m) {
        m = xSemaphoreCreateMutex();
    }
}

void ImuDataBuffer::write(const ImuData& data) {
    ensureMutex(mutex_);
    if (!mutex_) return;
    if (xSemaphoreTake(mutex_, pdMS_TO_TICKS(1)) == pdTRUE) {
        data_ = data;
        data_.fresh = true;
        xSemaphoreGive(mutex_);
    }
}

ImuData ImuDataBuffer::read() {
    ImuData out;
    ensureMutex(mutex_);
    if (!mutex_) return out;
    if (xSemaphoreTake(mutex_, pdMS_TO_TICKS(2)) == pdTRUE) {
        out = data_;
        data_.fresh = false;
        xSemaphoreGive(mutex_);
    }
    return out;
}

bool ImuDataBuffer::hasFresh() const {
    ensureMutex(mutex_);
    if (!mutex_) return false;
    bool fresh = false;
    if (xSemaphoreTake(mutex_, pdMS_TO_TICKS(1)) == pdTRUE) {
        fresh = data_.fresh;
        xSemaphoreGive(mutex_);
    }
    return fresh;
}

ImuDataBuffer g_imuBuffer;

} // namespace hexapod
