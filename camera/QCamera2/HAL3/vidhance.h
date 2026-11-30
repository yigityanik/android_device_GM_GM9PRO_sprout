#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct _vidhance_settings_t vidhance_settings_t;
typedef struct _vidhance_context_t vidhance_context_t;
typedef struct _vidhance_input_t vidhance_input_t;
typedef struct _vidhance_result_t vidhance_result_t;
typedef struct _vidhance_image_t vidhance_image_t;
typedef struct _vidhance_graphic_buffer_t vidhance_graphic_buffer_t;
typedef struct _vidhance_motion_sensor_t vidhance_motion_sensor_t;
typedef struct _vidhance_angular_velocity_measurements_t vidhance_angular_velocity_measurements_t;

typedef struct { int64_t ns; } vidhance_date_time_t;
typedef struct { int64_t ns; } vidhance_time_span_t;
typedef struct { int32_t x, y; } vidhance_int_vector_2d_t;
typedef struct { float x, y, z; } vidhance_float_vector_3d_t;
typedef struct {
    vidhance_date_time_t timestamp;
    vidhance_float_vector_3d_t value;
    uint32_t reserved;
} vidhance_angular_velocity_measurement_t;

typedef enum {
    VIDHANCE_RENDER_MODE_OFF = 0,
    VIDHANCE_RENDER_MODE_ON = 3,
} vidhance_render_mode_t;

typedef enum {
    VIDHANCE_STABILIZER_MODE_OFF = 0,
    VIDHANCE_STABILIZER_MODE_ON = 1,
} vidhance_stabilizer_mode_t;

typedef void (*vidhance_result_callback_t)(vidhance_result_t *result);
typedef vidhance_angular_velocity_measurements_t *(*vidhance_gyro_callback_t)(
        vidhance_date_time_t from, vidhance_time_span_t span, void *user);

vidhance_date_time_t vidhance_date_time_from_nanoseconds(int64_t ns);
int64_t vidhance_date_time_to_nanoseconds(vidhance_date_time_t t);
vidhance_time_span_t vidhance_time_span_from_nanoseconds(int64_t ns);
int64_t vidhance_time_span_to_nanoseconds(vidhance_time_span_t t);
vidhance_int_vector_2d_t vidhance_int_vector_2d_new(int32_t x, int32_t y);
vidhance_float_vector_3d_t vidhance_float_vector_3d_new(float x, float y, float z);

vidhance_settings_t *vidhance_settings_new(void);
void vidhance_settings_free(vidhance_settings_t *s);
void vidhance_settings_set_device_name(vidhance_settings_t *s, const char *name);
void vidhance_settings_set_sensor_logger_enabled(vidhance_settings_t *s, bool enabled);
void vidhance_settings_set_render_mode(vidhance_settings_t *s, int mode);
int vidhance_settings_get_render_mode(vidhance_settings_t *s);
void vidhance_settings_set_stabilizer_mode(vidhance_settings_t *s, int mode);
void vidhance_settings_set_stabilizer_latency(vidhance_settings_t *s, int32_t frames);
int32_t vidhance_settings_get_stabilizer_latency(vidhance_settings_t *s);
void vidhance_settings_set_stabilizer_reduction(vidhance_settings_t *s, float reduction);
void vidhance_settings_set_stabilizer_crop_factor(vidhance_settings_t *s, float crop);
void vidhance_settings_register_motion_sensor(vidhance_settings_t *s, vidhance_motion_sensor_t *m);

vidhance_motion_sensor_t *vidhance_gyro_sensor_new(vidhance_gyro_callback_t cb,
        vidhance_time_span_t period, void *user);
vidhance_angular_velocity_measurements_t *vidhance_angular_velocity_measurements_new_v2(void);
vidhance_angular_velocity_measurement_t vidhance_angular_velocity_measurement_new(
        vidhance_date_time_t timestamp, vidhance_float_vector_3d_t value);
void vidhance_angular_velocity_measurements_add(vidhance_angular_velocity_measurements_t *list,
        vidhance_angular_velocity_measurement_t m);

vidhance_context_t *vidhance_context_new(vidhance_settings_t *s);
void vidhance_context_free(vidhance_context_t *c);
void vidhance_context_start(vidhance_context_t *c);
void vidhance_context_stop(vidhance_context_t *c);
void vidhance_context_flush(vidhance_context_t *c);
void vidhance_context_register_callback(vidhance_context_t *c, vidhance_result_callback_t cb);
vidhance_result_t *vidhance_context_process(vidhance_context_t *c, vidhance_input_t *in);
void vidhance_context_send(vidhance_context_t *c, vidhance_input_t *in);

vidhance_image_t *vidhance_raster_yuv_420_semiplanar_new(int32_t width, int32_t height,
        int32_t stride, uint8_t *y, uint8_t *uv);

typedef void (*vidhance_gb_allocate_t)(int32_t width, int32_t height, int32_t format,
        int32_t usage, void **user, void **native_buffer, int32_t *stride);
typedef void (*vidhance_gb_create_t)(int32_t width, int32_t height, int32_t format,
        int32_t usage, int32_t stride, void *handle, bool owned, void **user,
        void **native_buffer);
typedef void (*vidhance_gb_free_t)(void *user, void *native_buffer);
typedef int (*vidhance_gb_lock_t)(void *user, int32_t usage, void **data);
typedef void (*vidhance_gb_unlock_t)(void *user);
void vidhance_graphic_buffer_register_callbacks(vidhance_gb_allocate_t allocate,
        vidhance_gb_create_t create, vidhance_gb_free_t free_buffer, vidhance_gb_lock_t lock,
        vidhance_gb_unlock_t unlock);
vidhance_graphic_buffer_t *vidhance_graphic_buffer_new_v2(void *user, void *native_buffer,
        const void *handle, int32_t width, int32_t height, int32_t stride, int32_t format,
        void *owner, const void *data);
vidhance_image_t *vidhance_graphic_buffer_yuv_420_semiplanar_new(vidhance_graphic_buffer_t *buffer,
        int32_t width, int32_t height, int32_t stride, int32_t uv_offset);

vidhance_input_t *vidhance_input_from_image(vidhance_image_t *img);
void vidhance_input_set_timestamp(vidhance_input_t *in, vidhance_date_time_t t);
void vidhance_input_set_rolling_shutter_time(vidhance_input_t *in, vidhance_time_span_t t);
void vidhance_input_set_exposure_time(vidhance_input_t *in, vidhance_time_span_t t);
void vidhance_input_set_focal_length(vidhance_input_t *in, float focal);
void vidhance_input_set_zoom(vidhance_input_t *in, float zoom);
void vidhance_input_set_sensitivity(vidhance_input_t *in, int32_t iso);
void vidhance_input_set_master_resolution(vidhance_input_t *in, vidhance_int_vector_2d_t res);
void vidhance_input_set_applied_crop_region(vidhance_input_t *in,
        vidhance_int_vector_2d_t offset, vidhance_int_vector_2d_t size);
void vidhance_input_set_render_target(vidhance_input_t *in, vidhance_image_t *target);
void vidhance_input_set_user_data(vidhance_input_t *in, void *user);

void *vidhance_result_get_user_data(vidhance_result_t *r);
int vidhance_result_get_status(vidhance_result_t *r);
void vidhance_result_free(vidhance_result_t *r);

#ifdef __cplusplus
}
#endif
