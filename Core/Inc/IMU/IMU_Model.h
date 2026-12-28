/*
 * IMU_Model.h
 *
 *  Created on: May 16, 2026
 *      Author: Evan McGinnis
 *      High-level model for BNO055 IMU containing data only
 */

 #ifndef IMU_MODEL_H_
 #define IMU_MODEL_H_

//rates are in dps, angles (*_abs) in degrees from the complimentary filter. yaw is rate only (no magnetometer)
typedef struct {
    float pitch_rate;
    float yaw_rate;
    float roll_rate;

    float accel_x;
    float accel_y;
    float accel_z;

    float pitch_abs;
    float roll_abs;
    //float yaw_abs;  //unused for now
} IMU_Model_t;

 #endif /* IMU_MODEL_H_ */