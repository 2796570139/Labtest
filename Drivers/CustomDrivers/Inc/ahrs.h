#ifndef AHRS_H
#define AHRS_H

#include <stdbool.h>

/* Mahony gravity feedback. These gains belong to the attitude estimator,
 * not to the motor position controller. */
#define AHRS_KP             2.0f
#define AHRS_KI             0.05f
#define AHRS_I_LIMIT        0.1f
#define AHRS_ACC_MIN_G      0.8f
#define AHRS_ACC_MAX_G      1.2f
#define AHRS_MAX_DT         0.1f

/* One estimator instance. Call once before sampling, or to reset its state. */
void ahrs_init(void);

/* Input: acceleration in g, angular rate in degrees/second, dt in seconds.
 * Use the already remapped MPU6050 body axes; do not remap them again.
 * The first valid near-1g sample initializes tilt and defines yaw as zero.
 * After initialization, missing/out-of-range acceleration uses gyro only.
 * Returns false for invalid inputs, an invalid dt, or waiting for initial
 * gravity. The last quaternion is retained on failure. Do not call on an
 * I2C read failure or feed the same sample repeatedly with invented dt.
 * Six-axis data provides no absolute heading: yaw can drift. */
bool ahrs_update(float ax, float ay, float az,
                 float gx, float gy, float gz, float dt);

/* Copy normalized quaternion [w, x, y, z] to the caller's four-float array.
 * Hamilton convention, active rotation from body to reference coordinates:
 * v_reference = q * [0, v_body] * conjugate(q).
 * Reference +Z points along stationary accelerometer specific force.
 * A level body with acceleration [0, 0, +1] has q = [1, 0, 0, 0].
 * This module has no HAL, MPU6050, PID, or motor dependency. Call all three
 * functions from the same execution context (normally the main loop). */
void ahrs_get(float q[4]);

#endif
