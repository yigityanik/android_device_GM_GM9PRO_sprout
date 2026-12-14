#ifndef __QCAMERA3_VIDHANCE_H__
#define __QCAMERA3_VIDHANCE_H__

#include <stdint.h>
#include <deque>
#include <atomic>
#include <mutex>
#include <thread>

#include <vector>

#include <cutils/native_handle.h>
#include <ui/GraphicBuffer.h>
#include <utils/StrongPointer.h>

#include "vidhance.h"

namespace android {
namespace frameworks {
namespace sensorservice {
namespace V1_0 {
struct IEventQueue;
struct IEventQueueCallback;
}
}
}
}

namespace qcamera {

typedef void (*vidhance_done_cb_t)(void *owner, void *cookie, bool ok);

struct VidhanceFrame {
    uint8_t *y;
    uint8_t *uv;
    int32_t width;
    int32_t height;
    int32_t stride;
    const native_handle_t *handle;
};

class QCamera3Vidhance {
public:
    static QCamera3Vidhance *getInstance();
    static int32_t latencyFor(int32_t width, int32_t height);
    static void copyCenter(const VidhanceFrame &src, const VidhanceFrame &dst);

    void preload();
    void prewarm(int32_t width, int32_t height, uint32_t frameLen);
    bool start(int32_t width, int32_t height, uint32_t frameLen);
    void stop();
    void flush();
    bool submit(const VidhanceFrame &src, const VidhanceFrame &dst, int64_t timestampNs,
            vidhance_done_cb_t done, void *owner, void *cookie);

    void setExposureTime(int64_t ns) { mExposureNs = ns; }
    void setSensitivity(int32_t iso) { mSensitivity = iso; }
    void setHighFrameRate(bool on) { mHighFrameRate = on; }
    void onGyro(int64_t timestampNs, float x, float y, float z);
    vidhance_angular_velocity_measurements_t *getMeasurements(vidhance_date_time_t from,
            vidhance_time_span_t span);
    void onResult(vidhance_result_t *result);

private:
    QCamera3Vidhance();
    ~QCamera3Vidhance();
    bool load();
    bool startInternal(int32_t width, int32_t height, uint32_t frameLen);
    void joinWarmup();
    bool startGyro();
    void stopGyro();
    void drain();

    struct GyroSample {
        int64_t ts;
        float x, y, z;
    };

    struct Job {
        vidhance_done_cb_t done;
        void *owner;
        void *cookie;
        int slot;
        VidhanceFrame dst;
        android::sp<android::GraphicBuffer> target;
    };

    struct Slot {
        android::sp<android::GraphicBuffer> buffer;
        int32_t stride;
        int32_t uvOffset;
    };

    vidhance_image_t *wrapImage(const android::sp<android::GraphicBuffer> &buffer,
            int32_t width, int32_t height, int32_t stride, int32_t uvOffset);
    void copySlot(int slot, const android::sp<android::GraphicBuffer> &target);

    void *mLib;
    bool mLoaded;
    vidhance_settings_t *mSettings;
    vidhance_context_t *mContext;
    vidhance_motion_sensor_t *mGyroSensor;
    int32_t mWidth;
    int32_t mHeight;
    uint32_t mFrameLen;

    std::recursive_mutex mCtxLock;
    std::mutex mLoadLock;
    std::mutex mWarmLock;
    std::thread mWarmThread;
    std::atomic<bool> mFlushing;
    std::atomic<int64_t> mExposureNs;
    std::atomic<int32_t> mSensitivity;
    std::atomic<bool> mHighFrameRate;
    std::mutex mJobLock;
    std::deque<Job *> mJobs;
    std::vector<Slot> mPool;
    std::deque<int> mFreeSlots;

    std::mutex mGyroLock;
    std::deque<GyroSample> mGyro;
    android::sp<android::frameworks::sensorservice::V1_0::IEventQueue> mQueue;
    android::sp<android::frameworks::sensorservice::V1_0::IEventQueueCallback> mQueueCb;
    int32_t mGyroHandle;

#define VDH_FN(name) decltype(&::name) name
    VDH_FN(vidhance_date_time_from_nanoseconds);
    VDH_FN(vidhance_date_time_to_nanoseconds);
    VDH_FN(vidhance_time_span_from_nanoseconds);
    VDH_FN(vidhance_time_span_to_nanoseconds);
    VDH_FN(vidhance_int_vector_2d_new);
    VDH_FN(vidhance_float_vector_3d_new);
    VDH_FN(vidhance_settings_new);
    VDH_FN(vidhance_settings_set_device_name);
    VDH_FN(vidhance_settings_set_sensor_logger_enabled);
    VDH_FN(vidhance_settings_set_render_mode);
    VDH_FN(vidhance_settings_set_stabilizer_mode);
    VDH_FN(vidhance_settings_set_stabilizer_latency);
    VDH_FN(vidhance_settings_set_stabilizer_reduction);
    VDH_FN(vidhance_settings_set_stabilizer_crop_factor);
    VDH_FN(vidhance_settings_register_motion_sensor);
    VDH_FN(vidhance_gyro_sensor_new);
    VDH_FN(vidhance_angular_velocity_measurements_new_v2);
    VDH_FN(vidhance_angular_velocity_measurement_new);
    VDH_FN(vidhance_angular_velocity_measurements_add);
    VDH_FN(vidhance_context_new);
    VDH_FN(vidhance_context_free);
    VDH_FN(vidhance_context_start);
    VDH_FN(vidhance_context_stop);
    VDH_FN(vidhance_context_send);
    VDH_FN(vidhance_context_flush);
    VDH_FN(vidhance_context_register_callback);
    VDH_FN(vidhance_input_set_render_target);
    VDH_FN(vidhance_input_set_user_data);
    VDH_FN(vidhance_result_get_user_data);
    VDH_FN(vidhance_result_get_status);
    VDH_FN(vidhance_graphic_buffer_register_callbacks);
    VDH_FN(vidhance_graphic_buffer_new_v2);
    VDH_FN(vidhance_graphic_buffer_yuv_420_semiplanar_new);
    VDH_FN(vidhance_input_from_image);
    VDH_FN(vidhance_input_set_timestamp);
    VDH_FN(vidhance_input_set_rolling_shutter_time);
    VDH_FN(vidhance_input_set_focal_length);
    VDH_FN(vidhance_input_set_exposure_time);
    VDH_FN(vidhance_input_set_sensitivity);
    VDH_FN(vidhance_input_set_zoom);
    VDH_FN(vidhance_input_set_master_resolution);
    VDH_FN(vidhance_input_set_applied_crop_region);
    VDH_FN(vidhance_result_free);
#undef VDH_FN
};

}

#endif
