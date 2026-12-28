/*
 * IMU_Conductor.c
 *
 *  Created on: May 16, 2026
 *      Author: Evan McGinnis
 *      evanpmcg@umich.edu
 *      connector between hardware and model for BNO055 IMU sensor
 */

 #include <main.h>
 #include <BNO055_Hardware.h>
 #include <IMU_Model.h>
 #include <math.h>

 static float comp_gyro_pitch_const = 0.998;
 static float comp_gyro_roll_const = 0.998;

 static const float IMU_DT = 1.0f / IMU_ODR_HZ;
 //atan2f returns radians; gyro rates and setpoints are in degrees
 static const float RAD_TO_DEG = 57.29577951f;
//TODO: Implement calibration function

/*
Requires: imu_model rates (dps) and accel values are freshly updated
Modifies: imu_model->pitch_abs, imu_model->roll_abs
Effects: Blends integrated gyro rate with the accelerometer tilt angle to estimate pitch and roll in degrees
*/
static void IMU_update_complimentary(IMU_Model_t* imu_model);

static void IMU_update_complimentary(IMU_Model_t* imu_model) {
    float accel_pitch_const = 1 - comp_gyro_pitch_const;
    float accel_roll_const = 1 - comp_gyro_roll_const;

    float gyro_pitch_angle = imu_model->pitch_rate * IMU_DT;
    float gyro_roll_angle = imu_model->roll_rate * IMU_DT;

    float accel_y_squared = imu_model->accel_y * imu_model->accel_y;
    float accel_z_squared = imu_model->accel_z * imu_model->accel_z;

    //pitch_rate is rotation about sensor X and roll_rate about sensor Y (see IMU_get_gyro_rawdata), so pitch tilt
    //shows up in accel y/z and roll tilt in accel x. Signs account for the Y axis sign flip in IMU_init, which the
    //BNO055 applies to both accel and gyro: with one axis flipped, gyro rotation sense no longer follows the
    //right-hand rule, so both accel terms are negated relative to the textbook formulas to keep them in step with
    //the integrated gyro angle. Re-derive if IMU_change_axis_signs changes.
    float accel_pitch_angle = atan2f(-(imu_model->accel_y), imu_model->accel_z) * RAD_TO_DEG;
    float accel_roll_angle = atan2f(imu_model->accel_x, sqrtf(accel_y_squared + accel_z_squared)) * RAD_TO_DEG;

    imu_model->pitch_abs = comp_gyro_pitch_const * (imu_model->pitch_abs + gyro_pitch_angle) + accel_pitch_const * accel_pitch_angle;
    imu_model->roll_abs = comp_gyro_roll_const * (imu_model->roll_abs + gyro_roll_angle) + accel_roll_const * accel_roll_angle;
    //need magnetometer for yaw axis angle
}


void IMU_init(I2C_HandleTypeDef* hi2c) {
    // BNO055 requires 400ms startup time after power on
    HAL_Delay(500);
    IMU_configure_i2c(hi2c);
    //620ms total delay time
    IMU_enable_external_oscillator();
    //20ms delay time
    //IMU_remap_axes(IMU_AXIS_Y, IMU_AXIS_X, IMU_AXIS_Z);
    IMU_change_axis_signs(IMU_AXIS_SIGN_POSITIVE, IMU_AXIS_SIGN_NEGATIVE, IMU_AXIS_SIGN_POSITIVE);
    IMU_default_config();
}

void IMU_update_model(IMU_Model_t* imu_model) {
    IMU_get_gyro_rawdata(&(imu_model->pitch_rate), &(imu_model->roll_rate), &(imu_model->yaw_rate));
    IMU_get_accel_rawdata(&(imu_model->accel_x), &(imu_model->accel_y), &(imu_model->accel_z));
    IMU_update_complimentary(imu_model);
}


//for serial interface during testing
//does not validate constants; just applies them as is. need to verify before passing them
void IMU_update_complimentary_filter_constants(float pitch_const, float roll_const) {
    comp_gyro_pitch_const = pitch_const;
    comp_gyro_roll_const = roll_const;
}