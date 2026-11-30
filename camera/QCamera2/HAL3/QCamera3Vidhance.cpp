#define LOG_TAG "QCamera3Vidhance"

#include "QCamera3Vidhance.h"

#include <dlfcn.h>
#include <stdlib.h>
#include <string.h>

#include <log/log.h>

namespace qcamera {

QCamera3Vidhance *QCamera3Vidhance::getInstance()
{
    static QCamera3Vidhance instance;
    return &instance;
}

QCamera3Vidhance::QCamera3Vidhance()
    : mLib(nullptr), mLoaded(false)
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

}
