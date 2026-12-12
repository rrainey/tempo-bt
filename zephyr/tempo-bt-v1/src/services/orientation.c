/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * Tempo-BT V1 - Orientation Tracking Service Implementation
 *
 * Polls IMU FIFO and feeds samples to Fusion AHRS + FusionBias for quaternion output.
 */

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <string.h>
#include <math.h>

#include "services/orientation.h"
#include "services/imu.h"
#include "Fusion.h"

#if CONFIG_USE_MAG_IN_ORIENTATION
#include "services/mag.h"
#endif

LOG_MODULE_REGISTER(orientation, LOG_LEVEL_INF);

/* Polling configuration */
#define FIFO_POLL_PERIOD_MS     20      /* Poll at 50Hz */
#define MAX_SAMPLES_PER_POLL    16      /* Max samples to read per poll */
#define IMU_ODR_HZ              200     /* Expected IMU sample rate */
#define MAG_POLL_DIVIDER        2       /* Read mag every 2nd poll (~25Hz) */

/* Thread configuration */
#define ORIENTATION_STACK_SIZE  2048
#define ORIENTATION_PRIORITY    5

/* Module state */
static struct {
    FusionAhrs ahrs;
    FusionBias bias;
    bool bias_tracking_enabled;     /* Adapt gyro bias on ground; freeze in flight */
    orientation_config_t config;
    bool initialized;
    bool running;
    uint64_t last_sample_us;
    uint32_t sample_count;
    uint32_t poll_count;
    imu_sample_t latest_imu;        /* Most recent raw IMU sample for $PIMU output */
#if CONFIG_USE_MAG_IN_ORIENTATION
    mag_sample_t latest_mag;        /* Cached calibrated mag reading for $PMAG output */
    FusionVector latest_mag_fusion; /* Latest mag rotated to IMU frame for AHRS */
    bool have_mag_sample;
#endif
    struct k_mutex lock;
} state;

/* Thread resources */
K_THREAD_STACK_DEFINE(orientation_stack, ORIENTATION_STACK_SIZE);
static struct k_thread orientation_thread;
static k_tid_t orientation_tid = NULL;

/* Sample buffer for FIFO reads */
static imu_sample_t sample_buf[MAX_SAMPLES_PER_POLL];

/* Default configuration for IMU-only operation */
static const orientation_config_t default_config = {
    .gain = 0.5f,                    /* Fusion gain */
    .sample_period = 1.0f / IMU_ODR_HZ,
    .use_magnetometer = false,
    .acceleration_rejection = 10.0f, /* degrees */
    .magnetic_rejection = 10.0f,     /* degrees */
    .recovery_trigger_period = 5.0f  /* seconds */
};

/*
 * Build FusionAhrsSettings from orientation_config_t + active IMU hardware config.
 * Converts recovery_trigger_period from seconds to sample count, and synchronizes
 * gyroscopeRange with the actual ICM-42688 full-scale setting.
 */
static FusionAhrsSettings build_ahrs_settings(const orientation_config_t *cfg)
{
    float sample_period = (cfg->sample_period > 0.0f)
        ? cfg->sample_period
        : (1.0f / (float)IMU_ODR_HZ);

    unsigned int recovery_samples = 0;
    if (cfg->recovery_trigger_period > 0.0f) {
        recovery_samples = (unsigned int)roundf(cfg->recovery_trigger_period / sample_period);
        if (recovery_samples == 0) {
            recovery_samples = 1;
        }
    }

    float gyro_range_dps = 2000.0f;
    imu_config_t imu_cfg;
    if (imu_get_config(&imu_cfg) == 0 && imu_cfg.gyro_range_dps > 0) {
        gyro_range_dps = (float)imu_cfg.gyro_range_dps;
    }

    FusionAhrsSettings settings = {
        .convention = FusionConventionNed,  /* North-East-Down (aviation standard) */
        .gain = cfg->gain,
        .gyroscopeRange = gyro_range_dps,
        .accelerationRejection = cfg->acceleration_rejection,
        .magneticRejection = cfg->magnetic_rejection,
        .recoveryTriggerPeriod = recovery_samples
    };

    return settings;
}

/*
 * Process a single IMU sample through FusionBias + Fusion AHRS
 */
static void process_sample(const imu_sample_t *sample)
{
    /* Calculate delta time */
    float delta_time;
    if (state.last_sample_us == 0) {
        delta_time = state.config.sample_period;
    } else {
        uint64_t delta_us = sample->timestamp_us - state.last_sample_us;
        delta_time = (float)delta_us / 1000000.0f;

        /* Clamp to reasonable range */
        if (delta_time < 0.0001f) {
            delta_time = 0.0001f;
        } else if (delta_time > 0.1f) {
            delta_time = 0.1f;
        }
    }
    state.last_sample_us = sample->timestamp_us;

    /* Convert units for Fusion:
     * - Gyroscope: rad/s to deg/s
     * - Accelerometer: m/s² to g
     */
    FusionVector gyroscope = {
        .axis = {
            .x = sample->gyro_x * (180.0f / (float)M_PI),
            .y = sample->gyro_y * (180.0f / (float)M_PI),
            .z = sample->gyro_z * (180.0f / (float)M_PI)
        }
    };

    /* Apply gyroscope zero-rate bias compensation.
     * On the ground (bias_tracking_enabled == true), FusionBias adapts whenever
     * the device is stationary (< 3 dps for 5 s). In flight, adaptation is
     * frozen so slow coordinated aircraft turns cannot corrupt the offset.
     */
    if (state.bias_tracking_enabled) {
        gyroscope = FusionBiasUpdate(&state.bias, gyroscope);
    } else {
        gyroscope = FusionVectorSubtract(gyroscope, state.bias.gyroscopeOffset);
    }

    FusionVector accelerometer = {
        .axis = {
            .x = sample->accel_x / 9.80665f,
            .y = sample->accel_y / 9.80665f,
            .z = sample->accel_z / 9.80665f
        }
    };

    /* Update AHRS algorithm using cached magnetometer sample (when enabled) */
#if CONFIG_USE_MAG_IN_ORIENTATION
    if (state.config.use_magnetometer && state.have_mag_sample) {
        FusionAhrsUpdate(&state.ahrs, gyroscope, accelerometer,
                         state.latest_mag_fusion, delta_time);
    } else {
        FusionAhrsUpdateNoMagnetometer(&state.ahrs, gyroscope,
                                       accelerometer, delta_time);
    }
#else
    FusionAhrsUpdateNoMagnetometer(&state.ahrs, gyroscope, accelerometer, delta_time);
#endif

    /* Preserve raw uncompensated IMU reading for $PIMU log output */
    state.latest_imu = *sample;
    state.sample_count++;
}

/*
 * Orientation thread function - polls FIFO and processes samples
 */
static void orientation_thread_fn(void *p1, void *p2, void *p3)
{
    ARG_UNUSED(p1);
    ARG_UNUSED(p2);
    ARG_UNUSED(p3);

    LOG_INF("Orientation thread started");

    /* Start IMU FIFO */
    int ret = imu_fifo_start();
    if (ret < 0) {
        LOG_ERR("Failed to start IMU FIFO: %d", ret);
        return;
    }

    /* Refresh AHRS settings once IMU is active so gyroscopeRange matches HW */
    k_mutex_lock(&state.lock, K_FOREVER);
    FusionAhrsSettings ahrs_settings = build_ahrs_settings(&state.config);
    FusionAhrsSetSettings(&state.ahrs, &ahrs_settings);
    k_mutex_unlock(&state.lock);

    LOG_INF("AHRS active: gain=%.2f, gyroRange=%.0f dps, accelRej=%.1f deg, recovery=%u samples",
            (double)ahrs_settings.gain,
            (double)ahrs_settings.gyroscopeRange,
            (double)ahrs_settings.accelerationRejection,
            ahrs_settings.recoveryTriggerPeriod);

    while (state.running) {
#if CONFIG_USE_MAG_IN_ORIENTATION
        /* Poll magnetometer at ~25Hz outside state.lock so I2C never blocks
         * aggregator workqueue reads or stalls the 200Hz per-sample loop. */
        if (state.config.use_magnetometer && mag_is_ready() &&
            (state.poll_count % MAG_POLL_DIVIDER == 0)) {
            mag_sample_t mag;
            if (mag_read(&mag) == 0) {
                /* Rotate MMC5983MA frame to ICM-42688-V frame:
                 *   IMU +X = MAG -Y, IMU +Y = MAG +X, IMU +Z = MAG -Z */
                FusionVector mag_fusion = {
                    .axis = {
                        .x = -mag.norm_y,
                        .y =  mag.norm_x,
                        .z = -mag.norm_z
                    }
                };
                k_mutex_lock(&state.lock, K_FOREVER);
                state.latest_mag = mag;
                state.latest_mag_fusion = mag_fusion;
                state.have_mag_sample = true;
                k_mutex_unlock(&state.lock);
            }
        }
#endif

        /* Read available samples from FIFO */
        int count = imu_fifo_read(sample_buf, MAX_SAMPLES_PER_POLL);

        if (count > 0) {
            k_mutex_lock(&state.lock, K_FOREVER);

            /* Process each sample */
            for (int i = 0; i < count; i++) {
                process_sample(&sample_buf[i]);
            }

            k_mutex_unlock(&state.lock);
        } else if (count < 0) {
            LOG_WRN("FIFO read error: %d", count);
        }

        state.poll_count++;

        /* Log status periodically (every ~2 seconds) */
        if (state.poll_count % 100 == 0) {
            orientation_quaternion_t quat;
            orientation_euler_t euler;

            orientation_get_quaternion(&quat);
            orientation_get_euler(&euler);

            if (FusionAhrsGetFlags(&state.ahrs).initialising) {
                LOG_INF("AHRS initializing... samples=%u", state.sample_count);
            } else {
                LOG_DBG("Orientation: RPY=[%.1f,%.1f,%.1f] samples=%u",
                        (double)euler.roll, (double)euler.pitch, (double)euler.yaw,
                        state.sample_count);
            }
        }

        k_sleep(K_MSEC(FIFO_POLL_PERIOD_MS));
    }

    /* Stop IMU FIFO */
    imu_fifo_stop();

    LOG_INF("Orientation thread stopped");
}

/*
 * Public API
 */

int orientation_init(const orientation_config_t *config)
{
    LOG_INF("Initializing orientation service");

    k_mutex_init(&state.lock);

    k_mutex_lock(&state.lock, K_FOREVER);

    /* Use provided config or defaults */
    if (config) {
        state.config = *config;
    } else {
        state.config = default_config;
    }

    /* Initialize Fusion AHRS and run-time gyro bias estimator */
    FusionAhrsInitialise(&state.ahrs);
    unsigned int sample_rate_hz = (state.config.sample_period > 0.0f)
        ? (unsigned int)roundf(1.0f / state.config.sample_period)
        : IMU_ODR_HZ;
    if (sample_rate_hz == 0) {
        sample_rate_hz = IMU_ODR_HZ;
    }
    FusionBiasInitialise(&state.bias, sample_rate_hz);
    state.bias_tracking_enabled = true;

    FusionAhrsSettings ahrs_settings = build_ahrs_settings(&state.config);
    FusionAhrsSetSettings(&state.ahrs, &ahrs_settings);

    state.initialized = true;
    state.running = false;
    state.last_sample_us = 0;
    state.sample_count = 0;
    state.poll_count = 0;
#if CONFIG_USE_MAG_IN_ORIENTATION
    state.have_mag_sample = false;
#endif

    k_mutex_unlock(&state.lock);

    LOG_INF("Orientation service initialized (gain=%.2f, recovery=%u samples, gyroRange=%.0f dps)",
            (double)state.config.gain,
            ahrs_settings.recoveryTriggerPeriod,
            (double)ahrs_settings.gyroscopeRange);

    return 0;
}

int orientation_start(void)
{
    if (!state.initialized) {
        return -ENODEV;
    }

    if (state.running) {
        return -EALREADY;
    }

    LOG_INF("Starting orientation service");

    state.running = true;

    /* Create orientation thread */
    orientation_tid = k_thread_create(&orientation_thread,
                                      orientation_stack,
                                      K_THREAD_STACK_SIZEOF(orientation_stack),
                                      orientation_thread_fn,
                                      NULL, NULL, NULL,
                                      ORIENTATION_PRIORITY, 0, K_NO_WAIT);
    k_thread_name_set(orientation_tid, "orientation");

    return 0;
}

int orientation_stop(void)
{
    if (!state.running) {
        return -EALREADY;
    }

    LOG_INF("Stopping orientation service");

    state.running = false;

    /* Wait for thread to exit */
    if (orientation_tid) {
        k_thread_join(orientation_tid, K_FOREVER);
        orientation_tid = NULL;
    }

    return 0;
}

int orientation_get_quaternion(orientation_quaternion_t *quat)
{
    if (!quat) {
        return -EINVAL;
    }

    if (!state.initialized) {
        return -ENODEV;
    }

    k_mutex_lock(&state.lock, K_FOREVER);

    FusionQuaternion fusion_quat = FusionAhrsGetQuaternion(&state.ahrs);

    quat->w = fusion_quat.element.w;
    quat->x = fusion_quat.element.x;
    quat->y = fusion_quat.element.y;
    quat->z = fusion_quat.element.z;

    k_mutex_unlock(&state.lock);

    return 0;
}

int orientation_get_euler(orientation_euler_t *euler)
{
    if (!euler) {
        return -EINVAL;
    }

    if (!state.initialized) {
        return -ENODEV;
    }

    k_mutex_lock(&state.lock, K_FOREVER);

    FusionQuaternion fusion_quat = FusionAhrsGetQuaternion(&state.ahrs);
    FusionEuler fusion_euler = FusionQuaternionToEuler(fusion_quat);

    euler->roll = fusion_euler.angle.roll;
    euler->pitch = fusion_euler.angle.pitch;
    euler->yaw = fusion_euler.angle.yaw;

    k_mutex_unlock(&state.lock);

    return 0;
}

int orientation_get_latest_imu(imu_sample_t *sample)
{
    if (!sample) {
        return -EINVAL;
    }

    if (!state.initialized) {
        return -ENODEV;
    }

    k_mutex_lock(&state.lock, K_FOREVER);
    *sample = state.latest_imu;
    k_mutex_unlock(&state.lock);

    return 0;
}

#if CONFIG_USE_MAG_IN_ORIENTATION
int orientation_get_latest_mag(mag_sample_t *sample)
{
    if (!sample) {
        return -EINVAL;
    }

    if (!state.initialized) {
        return -ENODEV;
    }

    k_mutex_lock(&state.lock, K_FOREVER);
    if (!state.have_mag_sample) {
        k_mutex_unlock(&state.lock);
        return -EAGAIN;
    }
    *sample = state.latest_mag;
    k_mutex_unlock(&state.lock);

    return 0;
}
#endif

int orientation_set_bias_tracking(bool enabled)
{
    if (!state.initialized) {
        return -ENODEV;
    }

    k_mutex_lock(&state.lock, K_FOREVER);
    state.bias_tracking_enabled = enabled;
    state.bias.timer = 0;
    FusionVector offset = state.bias.gyroscopeOffset;
    k_mutex_unlock(&state.lock);

    LOG_INF("Gyro bias tracking %s (offset=[%.3f, %.3f, %.3f] dps)",
            enabled ? "enabled" : "frozen",
            (double)offset.axis.x,
            (double)offset.axis.y,
            (double)offset.axis.z);

    return 0;
}

int orientation_get_gyro_bias(float *bx_dps, float *by_dps, float *bz_dps)
{
    if (!state.initialized) {
        return -ENODEV;
    }

    k_mutex_lock(&state.lock, K_FOREVER);
    if (bx_dps) *bx_dps = state.bias.gyroscopeOffset.axis.x;
    if (by_dps) *by_dps = state.bias.gyroscopeOffset.axis.y;
    if (bz_dps) *bz_dps = state.bias.gyroscopeOffset.axis.z;
    k_mutex_unlock(&state.lock);

    return 0;
}

int orientation_reset(void)
{
    if (!state.initialized) {
        return -ENODEV;
    }

    k_mutex_lock(&state.lock, K_FOREVER);

    /* Reset to identity quaternion */
    FusionAhrsSetQuaternion(&state.ahrs, FUSION_QUATERNION_IDENTITY);

    /* Reset timing */
    state.last_sample_us = 0;

    k_mutex_unlock(&state.lock);

    LOG_INF("Orientation reset to identity");

    return 0;
}

int orientation_set_heading(float heading_deg)
{
    if (!state.initialized) {
        return -ENODEV;
    }

    k_mutex_lock(&state.lock, K_FOREVER);

    /* Get current orientation */
    FusionQuaternion current_quat = FusionAhrsGetQuaternion(&state.ahrs);
    FusionEuler current_euler = FusionQuaternionToEuler(current_quat);

    /* Calculate heading offset */
    float heading_offset = heading_deg - current_euler.angle.yaw;

    /* Create rotation quaternion for heading adjustment */
    float half_angle = FusionDegreesToRadians(heading_offset) * 0.5f;
    FusionQuaternion heading_rotation = {
        .element = {
            .w = cosf(half_angle),
            .x = 0.0f,
            .y = 0.0f,
            .z = sinf(half_angle)
        }
    };

    /* Apply heading rotation */
    FusionQuaternion adjusted_quat = FusionQuaternionProduct(heading_rotation, current_quat);
    FusionAhrsSetQuaternion(&state.ahrs, adjusted_quat);

    k_mutex_unlock(&state.lock);

    LOG_INF("Heading set to %.1f degrees", (double)heading_deg);

    return 0;
}

int orientation_get_config(orientation_config_t *config)
{
    if (!config) {
        return -EINVAL;
    }

    k_mutex_lock(&state.lock, K_FOREVER);
    *config = state.config;
    k_mutex_unlock(&state.lock);

    return 0;
}

int orientation_set_config(const orientation_config_t *config)
{
    if (!config) {
        return -EINVAL;
    }

    if (!state.initialized) {
        return -ENODEV;
    }

    k_mutex_lock(&state.lock, K_FOREVER);

    state.config = *config;

    FusionAhrsSettings ahrs_settings = build_ahrs_settings(config);
    FusionAhrsSetSettings(&state.ahrs, &ahrs_settings);

    k_mutex_unlock(&state.lock);

    LOG_INF("Orientation config updated (gain=%.2f, recovery=%u samples, gyroRange=%.0f dps)",
            (double)config->gain,
            ahrs_settings.recoveryTriggerPeriod,
            (double)ahrs_settings.gyroscopeRange);

    return 0;
}

bool orientation_is_ready(void)
{
    if (!state.initialized || !state.running) {
        return false;
    }

    return !FusionAhrsGetFlags(&state.ahrs).initialising;
}

uint32_t orientation_get_sample_count(void)
{
    return state.sample_count;
}
