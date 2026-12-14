#define LOG_TAG "QCamera3Vidhance"

#include "QCamera3Vidhance.h"

#include <dlfcn.h>
#include <stdlib.h>
#include <string.h>
#include <sys/resource.h>
#include <unistd.h>

#include <algorithm>
#include <thread>

#include <android/frameworks/sensorservice/1.0/IEventQueue.h>
#include <android/frameworks/sensorservice/1.0/IEventQueueCallback.h>
#include <android/frameworks/sensorservice/1.0/ISensorManager.h>
#include <android/hardware/sensors/1.0/types.h>
#include <hardware/gralloc.h>
#include <log/log.h>

#include "gralloc_priv.h"

using android::GraphicBuffer;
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

static const int64_t kTimestampOffsetNs = -5418152;
static const int64_t kRollingShutterNs = 42360192;
static const int64_t kRollingShutterHighFrameRateNs = 8490000;
static const float kFocalLength = 0.7823909f;
static const float kPipelineCropFactor = 0.9524f;
static const int32_t kSensorWidth = 4032;
static const int32_t kSensorHeight = 3024;
static const int32_t kGyroPeriodUs = 5000;
static const int64_t kGyroHistoryNs = 2000000000LL;
static const int32_t kPoolFormat = 0x7FA30C04;
static const uint64_t kPoolUsage = GRALLOC_USAGE_SW_WRITE_OFTEN | GRALLOC_USAGE_SW_READ_OFTEN |
        GRALLOC_USAGE_HW_TEXTURE;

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

vidhance_angular_velocity_measurements_t *gyroCallback(vidhance_date_time_t from,
        vidhance_time_span_t span, void *user)
{
    return static_cast<QCamera3Vidhance *>(user)->getMeasurements(from, span);
}

struct GraphicBufferRef {
    sp<GraphicBuffer> buffer;
};

uint32_t grallocUsage(int32_t usage)
{
    uint32_t read = 0;
    if (!(usage & 0x1)) {
        if (usage & 0x2) {
            read = GRALLOC_USAGE_SW_READ_RARELY;
        } else if (usage & 0x4) {
            read = GRALLOC_USAGE_SW_READ_OFTEN;
        }
    }
    uint32_t write = 0;
    if (!(usage & 0x10)) {
        if (usage & 0x20) {
            write = GRALLOC_USAGE_SW_WRITE_RARELY;
        } else if (usage & 0x40) {
            write = GRALLOC_USAGE_SW_WRITE_OFTEN;
        }
    }
    return read | write | (usage & 0x300);
}

void gbAllocate(int32_t width, int32_t height, int32_t format, int32_t usage, void **user,
        void **nativeBuffer, int32_t *stride)
{
    sp<GraphicBuffer> buffer = new GraphicBuffer(width, height, format, 1, grallocUsage(usage),
            "QCamera3Vidhance");
    *user = new GraphicBufferRef{buffer};
    *nativeBuffer = buffer->getNativeBuffer();
    *stride = (int32_t)buffer->getStride();
}

void gbCreate(int32_t width, int32_t height, int32_t format, int32_t usage, int32_t stride,
        void *handle, bool, void **user, void **nativeBuffer)
{
    sp<GraphicBuffer> buffer = new GraphicBuffer((const native_handle_t *)handle,
            GraphicBuffer::WRAP_HANDLE, width, height, format, 1, grallocUsage(usage), stride);
    *user = new GraphicBufferRef{buffer};
    *nativeBuffer = buffer->getNativeBuffer();
}

void gbFree(void *user, void *)
{
    delete static_cast<GraphicBufferRef *>(user);
}

int gbLock(void *user, int32_t usage, void **data)
{
    GraphicBuffer *buffer = static_cast<GraphicBufferRef *>(user)->buffer.get();
    return buffer->lock(grallocUsage(usage), data);
}

void gbUnlock(void *user)
{
    static_cast<GraphicBufferRef *>(user)->buffer->unlock();
}

void debugCallback(const char *message)
{
    ALOGD("VidhanceDebug: %s", message != nullptr ? message : "");
}

void resultCallback(vidhance_result_t *result)
{
    QCamera3Vidhance::getInstance()->onResult(result);
}

}

int32_t QCamera3Vidhance::latencyFor(int32_t width, int32_t height)
{
    return (width >= 3840 && height >= 2160) ? 7 : 30;
}

void QCamera3Vidhance::copyCenter(const VidhanceFrame &src, const VidhanceFrame &dst)
{
    if (src.y == dst.y) {
        return;
    }
    int32_t w = std::min(src.width, dst.width);
    int32_t h = std::min(src.height, dst.height) & ~1;
    int32_t x = ((src.width - w) / 2) & ~1;
    int32_t y = ((src.height - h) / 2) & ~1;
    for (int32_t r = 0; r < h; r++) {
        memcpy(dst.y + r * dst.stride, src.y + (y + r) * src.stride + x, w);
    }
    for (int32_t r = 0; r < h / 2; r++) {
        memcpy(dst.uv + r * dst.stride, src.uv + (y / 2 + r) * src.stride + x, w);
    }
}

QCamera3Vidhance *QCamera3Vidhance::getInstance()
{
    static QCamera3Vidhance instance;
    return &instance;
}

QCamera3Vidhance::QCamera3Vidhance()
    : mLib(nullptr), mLoaded(false), mSettings(nullptr), mContext(nullptr),
      mGyroSensor(nullptr), mWidth(0), mHeight(0), mFrameLen(0), mFlushing(false),
      mExposureNs(0), mSensitivity(0), mHighFrameRate(false), mGyroHandle(-1)
{
}

QCamera3Vidhance::~QCamera3Vidhance()
{
    joinWarmup();
}

bool QCamera3Vidhance::load()
{
    std::lock_guard<std::mutex> loadLock(mLoadLock);
    if (mLoaded) {
        return true;
    }
    struct rlimit limit;
    if (getrlimit(RLIMIT_NOFILE, &limit) == 0 && limit.rlim_cur < limit.rlim_max) {
        rlim_t wanted = limit.rlim_max;
        limit.rlim_cur = wanted;
        if (setrlimit(RLIMIT_NOFILE, &limit) != 0) {
            ALOGW("failed to raise fd limit to %lu", (unsigned long)wanted);
        }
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
    VDH_LOAD(vidhance_input_set_exposure_time);
    VDH_LOAD(vidhance_input_set_sensitivity);
    VDH_LOAD(vidhance_input_set_zoom);
    VDH_LOAD(vidhance_input_set_master_resolution);
    VDH_LOAD(vidhance_input_set_applied_crop_region);
    VDH_LOAD(vidhance_result_free);
#undef VDH_LOAD
    typedef void (*debug_register_fn_t)(void (*)(const char *));
    debug_register_fn_t registerDebug =
            (debug_register_fn_t)dlsym(mLib, "vidhance_debug_register_callback");
    if (registerDebug != nullptr) {
        registerDebug(debugCallback);
    }
    vidhance_graphic_buffer_register_callbacks(gbAllocate, gbCreate, gbFree, gbLock, gbUnlock);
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

void QCamera3Vidhance::preload()
{
    std::thread([this]() {
        load();
    }).detach();
}

void QCamera3Vidhance::joinWarmup()
{
    std::lock_guard<std::mutex> warmLock(mWarmLock);
    if (mWarmThread.joinable()) {
        mWarmThread.join();
    }
}

void QCamera3Vidhance::prewarm(int32_t width, int32_t height, uint32_t frameLen)
{
    if (width <= 0 || height <= 0) {
        return;
    }
    std::lock_guard<std::mutex> warmLock(mWarmLock);
    if (mWarmThread.joinable()) {
        mWarmThread.join();
    }
    mWarmThread = std::thread([this, width, height, frameLen]() {
        startInternal(width, height, frameLen);
    });
}

bool QCamera3Vidhance::start(int32_t width, int32_t height, uint32_t frameLen)
{
    joinWarmup();
    return startInternal(width, height, frameLen);
}

bool QCamera3Vidhance::startInternal(int32_t width, int32_t height, uint32_t frameLen)
{
    std::lock_guard<std::recursive_mutex> ctxLock(mCtxLock);
    if (mContext != nullptr) {
        if (width == mWidth && height == mHeight && frameLen == mFrameLen) {
            return true;
        }
        stop();
    }
    if (!load()) {
        return false;
    }
    if (!startGyro()) {
        stopGyro();
        return false;
    }
    int32_t latency = latencyFor(width, height);
    mSettings = vidhance_settings_new();
    vidhance_settings_set_device_name(mSettings, "Gm9pro");
    vidhance_settings_set_sensor_logger_enabled(mSettings, false);
    vidhance_settings_set_render_mode(mSettings, VIDHANCE_RENDER_MODE_ON);
    vidhance_settings_set_stabilizer_mode(mSettings, VIDHANCE_STABILIZER_MODE_ON);
    vidhance_settings_set_stabilizer_latency(mSettings, latency);
    vidhance_settings_set_stabilizer_reduction(mSettings, 0.0f);
    vidhance_settings_set_stabilizer_crop_factor(mSettings, 0.8f);
    typedef void (*sync_fn_t)(vidhance_settings_t *, bool);
    sync_fn_t setSync = (sync_fn_t)dlsym(mLib, "vidhance_settings_set_synchronize_result");
    if (setSync != nullptr) {
        setSync(mSettings, true);
    }
    mGyroSensor = vidhance_gyro_sensor_new(gyroCallback,
            vidhance_time_span_from_nanoseconds((int64_t)kGyroPeriodUs * 1000), this);
    vidhance_settings_register_motion_sensor(mSettings, mGyroSensor);
    mContext = vidhance_context_new(mSettings);
    if (mContext == nullptr) {
        ALOGE("vidhance_context_new failed");
        stopGyro();
        return false;
    }
    vidhance_context_register_callback(mContext, resultCallback);
    {
        std::lock_guard<std::mutex> lock(mJobLock);
        int slots = latency + 6;
        for (int i = 0; i < slots; i++) {
            sp<GraphicBuffer> buffer = new GraphicBuffer(width, height, kPoolFormat, 1,
                    kPoolUsage, "QCamera3Vidhance");
            if (buffer == nullptr || buffer->initCheck() != android::NO_ERROR) {
                break;
            }
            android_ycbcr ycbcr;
            memset(&ycbcr, 0, sizeof(ycbcr));
            if (buffer->lockYCbCr(GRALLOC_USAGE_SW_READ_OFTEN, &ycbcr) != android::NO_ERROR) {
                break;
            }
            uint8_t *uv = (uint8_t *)std::min(ycbcr.cb, ycbcr.cr);
            Slot slot = {buffer, (int32_t)ycbcr.ystride, (int32_t)(uv - (uint8_t *)ycbcr.y)};
            buffer->unlock();
            mPool.push_back(slot);
            mFreeSlots.push_back(i);
        }
    }
    vidhance_context_start(mContext);
    mWidth = width;
    mHeight = height;
    mFrameLen = frameLen;
    ALOGI("started %dx%d latency %d slots %zu", width, height, latency, mPool.size());
    return true;
}

vidhance_image_t *QCamera3Vidhance::wrapImage(const sp<GraphicBuffer> &buffer, int32_t width,
        int32_t height, int32_t stride, int32_t uvOffset)
{
    vidhance_graphic_buffer_t *gb = vidhance_graphic_buffer_new_v2(new GraphicBufferRef{buffer},
            buffer->getNativeBuffer(), buffer->handle, (int32_t)buffer->getWidth(),
            (int32_t)buffer->getHeight(), stride, (int32_t)buffer->getPixelFormat(), this,
            buffer->handle);
    return vidhance_graphic_buffer_yuv_420_semiplanar_new(gb, width, height, stride, uvOffset);
}

void QCamera3Vidhance::copySlot(int slot, const sp<GraphicBuffer> &target)
{
    if (target == nullptr) {
        return;
    }
    const Slot &s = mPool[slot];
    void *ptr = nullptr;
    if (s.buffer->lock(GRALLOC_USAGE_SW_READ_OFTEN, &ptr) != android::NO_ERROR) {
        return;
    }
    android_ycbcr ycbcr;
    memset(&ycbcr, 0, sizeof(ycbcr));
    if (target->lockYCbCr(GRALLOC_USAGE_SW_WRITE_OFTEN, &ycbcr) == android::NO_ERROR) {
        VidhanceFrame src = {(uint8_t *)ptr, (uint8_t *)ptr + s.uvOffset, mWidth, mHeight,
                s.stride, nullptr};
        VidhanceFrame dst = {(uint8_t *)ycbcr.y, (uint8_t *)std::min(ycbcr.cb, ycbcr.cr),
                (int32_t)target->getWidth(), (int32_t)target->getHeight(),
                (int32_t)ycbcr.ystride, nullptr};
        copyCenter(src, dst);
        target->unlock();
    }
    s.buffer->unlock();
}

void QCamera3Vidhance::drain()
{
    std::deque<Job *> left;
    {
        std::lock_guard<std::mutex> lock(mJobLock);
        left.swap(mJobs);
    }
    for (Job *job : left) {
        copySlot(job->slot, job->target);
        job->done(job->owner, job->cookie, false);
        delete job;
    }
}

void QCamera3Vidhance::flush()
{
    {
        std::lock_guard<std::mutex> lock(mJobLock);
        if (mJobs.empty()) {
            return;
        }
    }
    if (mFlushing.exchange(true)) {
        return;
    }
    std::thread([this]() {
        std::lock_guard<std::recursive_mutex> lock(mCtxLock);
        if (mContext != nullptr) {
            vidhance_context_flush(mContext);
        }
        mFlushing = false;
    }).detach();
}

void QCamera3Vidhance::stop()
{
    joinWarmup();
    std::lock_guard<std::recursive_mutex> ctxLock(mCtxLock);
    if (mContext != nullptr) {
        vidhance_context_flush(mContext);
        vidhance_context_stop(mContext);
        drain();
        vidhance_context_free(mContext);
        mContext = nullptr;
        ALOGI("stopped");
    }
    {
        std::lock_guard<std::mutex> lock(mJobLock);
        mPool.clear();
        mFreeSlots.clear();
    }
    mSettings = nullptr;
    mGyroSensor = nullptr;
    mWidth = mHeight = 0;
    mFrameLen = 0;
    stopGyro();
}

bool QCamera3Vidhance::submit(const VidhanceFrame &src, const VidhanceFrame &dst,
        int64_t timestampNs, vidhance_done_cb_t done, void *owner, void *cookie)
{
    std::lock_guard<std::recursive_mutex> ctxLock(mCtxLock);
    if (mContext == nullptr) {
        return false;
    }
    if (dst.handle == nullptr) {
        return false;
    }
    Job *job = new Job{done, owner, cookie, -1, dst, nullptr};
    {
        std::lock_guard<std::mutex> lock(mJobLock);
        if (mFreeSlots.empty()) {
            delete job;
            return false;
        }
        job->slot = mFreeSlots.front();
        mFreeSlots.pop_front();
    }
    const Slot &slot = mPool[job->slot];
    int32_t width = src.width;
    int32_t height = src.height;
    void *ptr = nullptr;
    if (slot.buffer->lock(GRALLOC_USAGE_SW_WRITE_OFTEN, &ptr) != android::NO_ERROR) {
        std::lock_guard<std::mutex> lock(mJobLock);
        mFreeSlots.push_back(job->slot);
        delete job;
        return false;
    }
    uint8_t *y = (uint8_t *)ptr;
    uint8_t *uv = y + slot.uvOffset;
    for (int32_t r = 0; r < height; r++) {
        memcpy(y + r * slot.stride, src.y + r * src.stride, width);
    }
    for (int32_t r = 0; r < height / 2; r++) {
        memcpy(uv + r * slot.stride, src.uv + r * src.stride, width);
    }
    slot.buffer->unlock();

    const private_handle_t *priv = (const private_handle_t *)dst.handle;
    int32_t dstStride = priv->width;
    job->target = new GraphicBuffer(dst.handle, GraphicBuffer::WRAP_HANDLE, dst.width,
            dst.height, priv->format, 1, GRALLOC_USAGE_SW_WRITE_OFTEN, dstStride);
    int32_t dstUvOffset = (dst.y != nullptr && dst.uv != nullptr) ?
            (int32_t)(dst.uv - dst.y) : dstStride * priv->height;
    vidhance_image_t *image = wrapImage(slot.buffer, width, height, slot.stride, slot.uvOffset);
    vidhance_image_t *target = wrapImage(job->target, dst.width, dst.height, dstStride,
            dstUvOffset);
    {
        std::lock_guard<std::mutex> lock(mJobLock);
        mJobs.push_back(job);
    }
    float crop = kPipelineCropFactor;
    int32_t regionW = (int32_t)((float)kSensorWidth * crop);
    int32_t cropX = (int32_t)((1.0f - crop) * 0.5f * (float)kSensorWidth);
    int32_t cropY = (int32_t)((1.0f - crop) * 0.5f * (float)kSensorHeight);
    int32_t cropW = regionW;
    int32_t cropH = (int32_t)((float)kSensorHeight * crop);
    float inAspect = (float)width / (float)height;
    float cropAspect = (float)cropW / (float)cropH;
    if (inAspect - cropAspect > 0.001f) {
        float s = cropAspect / inAspect;
        cropY = (int32_t)((float)cropY + (1.0f - s) * 0.5f * (float)cropH);
        cropH = (int32_t)(s * (float)cropH);
    } else if (cropAspect - inAspect > 0.001f) {
        float s = inAspect / cropAspect;
        cropX = (int32_t)((float)cropX + (1.0f - s) * 0.5f * (float)cropW);
        cropW = (int32_t)(s * (float)cropW);
    }
    double ratioW = (double)cropW / (double)(cropW + 2 * cropX);
    double ratioH = (double)cropH / (double)(cropH + 2 * cropY);
    int64_t sensorRollingNs = mHighFrameRate ? kRollingShutterHighFrameRateNs : kRollingShutterNs;
    float focal = (float)((double)(kFocalLength * (float)width) / ratioW);
    int64_t rollingNs = (int64_t)((double)sensorRollingNs * ratioH);
    int64_t frameNs = timestampNs + kTimestampOffsetNs +
            (int64_t)((1.0 - ratioH) * (double)sensorRollingNs * 0.5);
    float zoom = (float)regionW / (float)cropW;
    vidhance_input_t *input = vidhance_input_from_image(image);
    vidhance_input_set_timestamp(input, vidhance_date_time_from_nanoseconds(frameNs));
    vidhance_input_set_rolling_shutter_time(input,
            vidhance_time_span_from_nanoseconds(rollingNs));
    vidhance_input_set_focal_length(input, focal);
    int64_t exposureNs = mExposureNs;
    if (exposureNs > 0) {
        vidhance_input_set_exposure_time(input, vidhance_time_span_from_nanoseconds(exposureNs));
    }
    int32_t sensitivity = mSensitivity;
    if (sensitivity > 0) {
        vidhance_input_set_sensitivity(input, sensitivity);
    }
    vidhance_input_set_zoom(input, zoom);
    vidhance_input_set_master_resolution(input, vidhance_int_vector_2d_new(width, height));
    vidhance_input_set_applied_crop_region(input, vidhance_int_vector_2d_new(cropX, cropY),
            vidhance_int_vector_2d_new(cropW, cropH));
    vidhance_input_set_render_target(input, target);
    vidhance_input_set_user_data(input, job);
    vidhance_context_send(mContext, input);
    return true;
}

void QCamera3Vidhance::onResult(vidhance_result_t *result)
{
    Job *job = static_cast<Job *>(vidhance_result_get_user_data(result));
    if (job == nullptr) {
        return;
    }
    int status = vidhance_result_get_status(result);
    {
        std::lock_guard<std::mutex> lock(mJobLock);
        bool found = false;
        for (auto it = mJobs.begin(); it != mJobs.end(); ++it) {
            if (*it == job) {
                mJobs.erase(it);
                found = true;
                break;
            }
        }
        if (!found) {
            return;
        }
    }
    if (status != 0) {
        copySlot(job->slot, job->target);
    }
    {
        std::lock_guard<std::mutex> lock(mJobLock);
        mFreeSlots.push_back(job->slot);
    }
    job->done(job->owner, job->cookie, true);
    delete job;
}

}
