#define LOG_TAG "QCamera3Vidhance"

#include "QCamera3Vidhance.h"

#include <dlfcn.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include <android/frameworks/sensorservice/1.0/IEventQueue.h>
#include <android/frameworks/sensorservice/1.0/IEventQueueCallback.h>
#include <android/frameworks/sensorservice/1.0/ISensorManager.h>
#include <android/hardware/sensors/1.0/types.h>
#include <log/log.h>

using android::sp;
using android::hardware::Return;
using android::hardware::Void;
using android::frameworks::sensorservice::V1_0::IEventQueue;
using android::frameworks::sensorservice::V1_0::IEventQueueCallback;
using android::frameworks::sensorservice::V1_0::ISensorManager;
using android::frameworks::sensorservice::V1_0::Result;
using android::hardware::sensors::V1_0::Event;
using android::hardware::sensors::V1_0::SensorInfo;
using android::hardware::sensors::V1_0::SensorType;

namespace qcamera {

static const int32_t kGyroPeriodUs = 5000;
static const int64_t kGyroHistoryNs = 2000000000LL;

namespace {

class GyroCallback : public IEventQueueCallback {
public:
    explicit GyroCallback(QCamera3Vidhance *owner) : mOwner(owner) {}
    Return<void> onEvent(const Event &e) override {
        if (e.sensorType == SensorType::GYROSCOPE) {
            mOwner->onGyro(e.timestamp, e.u.vec3.x, e.u.vec3.y, e.u.vec3.z);
        }
        return Void();
    }
private:
    QCamera3Vidhance *mOwner;
};

}

QCamera3Vidhance *QCamera3Vidhance::getInstance()
{
    static QCamera3Vidhance instance;
    return &instance;
}

QCamera3Vidhance::QCamera3Vidhance()
    : mLib(nullptr), mLoaded(false), mGyroHandle(-1)
{
}

bool QCamera3Vidhance::load()
{
    if (mLoaded) {
        return true;
    }
    mLib = dlopen("libvidhance.so", RTLD_NOW);
    if (mLib == nullptr) {
        ALOGE("dlopen libvidhance.so failed: %s", dlerror());
        return false;
    }
#define VDH_LOAD(name) \
    name = reinterpret_cast<decltype(name)>(dlsym(mLib, #name)); \
    if (name == nullptr) { ALOGE("missing symbol %s", #name); return false; }
    VDH_LOAD(vidhance_date_time_from_nanoseconds);
    VDH_LOAD(vidhance_date_time_to_nanoseconds);
    VDH_LOAD(vidhance_time_span_from_nanoseconds);
    VDH_LOAD(vidhance_time_span_to_nanoseconds);
    VDH_LOAD(vidhance_int_vector_2d_new);
    VDH_LOAD(vidhance_float_vector_3d_new);
    VDH_LOAD(vidhance_settings_new);
    VDH_LOAD(vidhance_settings_set_device_name);
    VDH_LOAD(vidhance_settings_set_sensor_logger_enabled);
    VDH_LOAD(vidhance_settings_set_render_mode);
    VDH_LOAD(vidhance_settings_set_stabilizer_mode);
    VDH_LOAD(vidhance_settings_set_stabilizer_latency);
    VDH_LOAD(vidhance_settings_set_stabilizer_reduction);
    VDH_LOAD(vidhance_settings_set_stabilizer_crop_factor);
    VDH_LOAD(vidhance_settings_register_motion_sensor);
    VDH_LOAD(vidhance_gyro_sensor_new);
    VDH_LOAD(vidhance_angular_velocity_measurements_new_v2);
    VDH_LOAD(vidhance_angular_velocity_measurement_new);
    VDH_LOAD(vidhance_angular_velocity_measurements_add);
    VDH_LOAD(vidhance_context_new);
    VDH_LOAD(vidhance_context_free);
    VDH_LOAD(vidhance_context_start);
    VDH_LOAD(vidhance_context_stop);
    VDH_LOAD(vidhance_context_send);
    VDH_LOAD(vidhance_context_flush);
    VDH_LOAD(vidhance_context_register_callback);
    VDH_LOAD(vidhance_input_set_render_target);
    VDH_LOAD(vidhance_input_set_user_data);
    VDH_LOAD(vidhance_result_get_user_data);
    VDH_LOAD(vidhance_result_get_status);
    VDH_LOAD(vidhance_graphic_buffer_register_callbacks);
    VDH_LOAD(vidhance_graphic_buffer_new_v2);
    VDH_LOAD(vidhance_graphic_buffer_yuv_420_semiplanar_new);
    VDH_LOAD(vidhance_input_from_image);
    VDH_LOAD(vidhance_input_set_timestamp);
    VDH_LOAD(vidhance_input_set_rolling_shutter_time);
    VDH_LOAD(vidhance_input_set_focal_length);
    VDH_LOAD(vidhance_input_set_zoom);
    VDH_LOAD(vidhance_input_set_master_resolution);
    VDH_LOAD(vidhance_input_set_applied_crop_region);
    VDH_LOAD(vidhance_result_free);
#undef VDH_LOAD
    mLoaded = true;
    return true;
}

bool QCamera3Vidhance::startGyro()
{
    sp<ISensorManager> manager = ISensorManager::getService();
    if (manager == nullptr) {
        ALOGE("ISensorManager unavailable");
        return false;
    }
    bool found = false;
    manager->getDefaultSensor(SensorType::GYROSCOPE,
            [&](const SensorInfo &info, Result r) {
                if (r == Result::OK) {
                    mGyroHandle = info.sensorHandle;
                    found = true;
                }
            });
    if (!found) {
        ALOGE("no gyroscope");
        return false;
    }
    mQueueCb = new GyroCallback(this);
    manager->createEventQueue(mQueueCb,
            [&](const sp<IEventQueue> &q, Result r) {
                if (r == Result::OK) {
                    mQueue = q;
                }
            });
    if (mQueue == nullptr) {
        ALOGE("createEventQueue failed");
        return false;
    }
    Return<Result> r = mQueue->enableSensor(mGyroHandle, kGyroPeriodUs, 0);
    if (!r.isOk() || r != Result::OK) {
        ALOGE("enableSensor failed");
        mQueue = nullptr;
        return false;
    }
    return true;
}

void QCamera3Vidhance::stopGyro()
{
    if (mQueue != nullptr) {
        mQueue->disableSensor(mGyroHandle);
        mQueue = nullptr;
    }
    mQueueCb = nullptr;
    std::lock_guard<std::mutex> lock(mGyroLock);
    mGyro.clear();
}

void QCamera3Vidhance::onGyro(int64_t timestampNs, float x, float y, float z)
{
    std::lock_guard<std::mutex> lock(mGyroLock);
    mGyro.push_back({timestampNs, x, y, z});
    while (!mGyro.empty() && timestampNs - mGyro.front().ts > kGyroHistoryNs) {
        mGyro.pop_front();
    }
}

vidhance_angular_velocity_measurements_t *QCamera3Vidhance::getMeasurements(
        vidhance_date_time_t from, vidhance_time_span_t span)
{
    int64_t fromNs = vidhance_date_time_to_nanoseconds(from);
    int64_t spanNs = vidhance_time_span_to_nanoseconds(span);
    vidhance_angular_velocity_measurements_t *list =
            vidhance_angular_velocity_measurements_new_v2();
    std::lock_guard<std::mutex> lock(mGyroLock);
    for (const GyroSample &s : mGyro) {
        int64_t ts = s.ts;
        if (ts < fromNs || ts > fromNs + spanNs) {
            continue;
        }
        vidhance_angular_velocity_measurement_t m = vidhance_angular_velocity_measurement_new(
                vidhance_date_time_from_nanoseconds(ts),
                vidhance_float_vector_3d_new(s.x, s.y, s.z));
        vidhance_angular_velocity_measurements_add(list, m);
    }
    return list;
}

}
