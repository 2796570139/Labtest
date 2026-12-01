/* Six-axis quaternion estimator using Mahony gravity feedback.
 * Mathematical reference: xioTechnologies/Open-Source-AHRS-With-x-IMU.
 * The input wrapper accepts the units used by this project's MPU6050 driver.
 * Quaternion increments integrate the corrected body rate over measured dt. */
#include "ahrs.h"
#include <math.h>

#define DEG_TO_RAD 0.01745329251994329577f

static float quat[4] = {1.0f, 0.0f, 0.0f, 0.0f};
static float integral[3];
static bool aligned;

static float limit(float value)
{
    if (value > AHRS_I_LIMIT) return AHRS_I_LIMIT;
    if (value < -AHRS_I_LIMIT) return -AHRS_I_LIMIT;
    return value;
}

void ahrs_init(void)
{
    quat[0] = 1.0f;
    for (unsigned int i = 0; i < 3; ++i) {
        quat[i + 1] = 0.0f;
        integral[i] = 0.0f;
    }
    aligned = false;
}

bool ahrs_update(float ax, float ay, float az,
                 float gx, float gy, float gz, float dt)
{
    if (!isfinite(ax) || !isfinite(ay) || !isfinite(az) ||
        !isfinite(gx) || !isfinite(gy) || !isfinite(gz) ||
        !isfinite(dt) || dt <= 0.0f || dt > AHRS_MAX_DT) return false;

    float acc_norm = sqrtf(ax * ax + ay * ay + az * az);
    if (!isfinite(acc_norm)) return false;
    bool use_acc = acc_norm >= AHRS_ACC_MIN_G && acc_norm <= AHRS_ACC_MAX_G;

    if (!aligned) {
        if (!use_acc) return false;
        /* ZYX tilt with yaw=0. This also handles tilted/inverted startup. */
        float transverse = sqrtf(ay * ay + az * az);
        /* When gravity is parallel to body X, roll/yaw are ambiguous.
         * Choose roll=0 deterministically instead of amplifying roundoff. */
        float half_roll = transverse > 1.0e-6f * acc_norm ? 0.5f * atan2f(ay, az) : 0.0f;
        float half_pitch = 0.5f * atan2f(-ax, transverse);
        float cr = cosf(half_roll), sr = sinf(half_roll);
        float cp = cosf(half_pitch), sp = sinf(half_pitch);
        quat[0] = cr * cp;
        quat[1] = sr * cp;
        quat[2] = cr * sp;
        quat[3] = -sr * sp;
        aligned = true;
        /* The acceleration describes this first sample's orientation;
         * there is no previous orientation interval to integrate yet. */
        return true;
    }

    float w = quat[0], x = quat[1], y = quat[2], z = quat[3];
    float error[3] = {0.0f, 0.0f, 0.0f};
    if (use_acc) {
        ax /= acc_norm;
        ay /= acc_norm;
        az /= acc_norm;
        /* Reference +Z expressed in the current body frame. */
        float vx = 2.0f * (x * z - w * y);
        float vy = 2.0f * (w * x + y * z);
        float vz = 1.0f - 2.0f * (x * x + y * y);
        error[0] = ay * vz - az * vy;
        error[1] = az * vx - ax * vz;
        error[2] = ax * vy - ay * vx;
    }

    float next_integral[3];
    float rate[3] = {gx * DEG_TO_RAD, gy * DEG_TO_RAD, gz * DEG_TO_RAD};
    for (unsigned int i = 0; i < 3; ++i) {
        next_integral[i] = AHRS_KI > 0.0f ? integral[i] : 0.0f;
        if (use_acc && AHRS_KI > 0.0f)
            next_integral[i] = limit(next_integral[i] + AHRS_KI * error[i] * dt);
        rate[i] += AHRS_KP * error[i] + next_integral[i];
    }

    float speed = sqrtf(rate[0] * rate[0] + rate[1] * rate[1] + rate[2] * rate[2]);
    if (!isfinite(speed)) return false;
    float half_angle = 0.5f * speed * dt;
    float scale = speed > 1.0e-6f ? sinf(half_angle) / speed : 0.5f * dt;
    float dw = cosf(half_angle);
    float dx = rate[0] * scale, dy = rate[1] * scale, dz = rate[2] * scale;
    float next[4] = {
        w * dw - x * dx - y * dy - z * dz,
        w * dx + x * dw + y * dz - z * dy,
        w * dy - x * dz + y * dw + z * dx,
        w * dz + x * dy - y * dx + z * dw
    };
    float norm = sqrtf(next[0] * next[0] + next[1] * next[1] +
                       next[2] * next[2] + next[3] * next[3]);
    if (!isfinite(norm) || norm < 1.0e-6f) return false;

    /* Commit together: rejected updates leave both orientation and feedback
     * unchanged, and every accepted quaternion is normalized. */
    for (unsigned int i = 0; i < 4; ++i) quat[i] = next[i] / norm;
    for (unsigned int i = 0; i < 3; ++i) integral[i] = next_integral[i];
    return true;
}

void ahrs_get(float q[4])
{
    if (q == 0) return;
    for (unsigned int i = 0; i < 4; ++i) q[i] = quat[i];
}
