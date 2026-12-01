Hardware bring-up tests
======================

Location: Tests/Inc and Tests/Src, separate from the hardware drivers.
All tests use USART3 (PC10/PC11), 115200 baud, 8 data bits, no parity, 1 stop bit.

Default main(): motor test only
------------------------------
After generated peripheral initialization:
    Test_Motor_Init();
    Test_Motor_StartAll();
In the main loop:
    Test_Motor_Update();
    HAL_Delay(1);

Sequence: wait 2 seconds, test Pitch/MOT0, Roll/MOT1, then Yaw/MOT2.
Only one motor receives a changing phase command at a time.
Each motor ramps up, holds its initial phase, sweeps forward, sweeps backward,
returns to its initial electrical phase, ramps down, and stops for 1 second.
The sequence runs ONCE and leaves every motor compare value at zero.
Normal duration is about 37 seconds, including serial output overhead.
Observe the hardware to decide whether each motor actually moves; completion
messages report that commands finished, not that motion was measured.

Settings are in test_motor.h. Default amplitude is 20 percent, with electrical
angle limited to +/- pi. These are electrical radians, NOT mechanical angles.
This is a bounded back-and-forth movement test, not continuous rotation or PID.
For a motor with 7 pole pairs, the commanded sweep is about +/-25.7 mechanical
degrees relative to its alignment position, if the rotor follows the command.
Leave room for initial alignment and the test movement before applying power.

To test only one motor, replace Test_Motor_StartAll() with:
    Test_Motor_StartSingle(MOTOR_PITCH);
or MOTOR_ROLL / MOTOR_YAW.
Test_Motor_Stop() cancels the sequence and zeros every motor compare value.
Test_Motor_IsRunning() reports whether a command sequence is active.
Debugger watch variables: motor_test_axis, motor_test_stage,
motor_test_angle_rad, motor_test_power_percent.

Optional MPU6050 test (not enabled by default)
--------------------------------------------
Use test_mpu6050.h instead of test_motor.h at the application entry point.
Call Test_MPU6050_Init() once after peripheral initialization, then call
Test_MPU6050_Update() from the main loop. Do not start the motor test there.
Test_MPU6050_Stop() stops polling. The data is available in mpu6050_test_data.
Output: acceleration in g, angular rate in degrees/second, temperature in C,
then quaternion qw,qx,qy,qz and a quat_valid flag (1 means the latest fusion
update succeeded). Quaternion data is also in mpu6050_test_data.quat[4].
The original sensor mounting transform is retained. Do not apply it twice.
Bias calibration is not included. A six-axis Mahony estimator is included;
yaw is relative to initial alignment and will drift without a heading reference.

Quaternion estimator API (Drivers/CustomDrivers/Inc/ahrs.h)
-------------------------------------------------------
    ahrs_init();
    if (ahrs_update(ax, ay, az, gx, gy, gz, dt)) {
        ahrs_get(q);
    }
ax,ay,az are in g; gx,gy,gz are in degrees/second; dt is elapsed seconds.
Call init once, update once per fresh valid sensor sample, and get to copy the
latest normalized [w,x,y,z]. A rejected sample holds the previous quaternion.
The first near-1g sample initializes tilt and sets yaw=0. Afterwards,
acceleration outside 0.8..1.2g is ignored and the estimator uses gyro only.
No absolute yaw is available. The first sample and acceleration-based tilt
correction assume the accelerometer is measuring gravity rather than sustained
linear acceleration.

Convention: Hamilton quaternion, active body-to-reference rotation:
    v_reference = q * [0,v_body] * conjugate(q)
Reference +Z follows stationary accelerometer specific force. Level body
acceleration [0,0,+1] corresponds to [1,0,0,0]. Input axes must be right-handed
and shared by the accelerometer and gyroscope. Update dt must be >0 and <=0.1s.
AHRS_KP and AHRS_KI tune estimator feedback, not motor PID.
Algorithm reference:
https://github.com/xioTechnologies/Open-Source-AHRS-With-x-IMU
