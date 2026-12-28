/*
 * pid.c
 *
 * Created on: July 17, 2026
 * Author: Evan McGinnis
 * 
 * This code is NOT modular; it is based on gathering data from ibus 
 */

#include "pid.h"
#include "IMU_Model.h"
#include <stdint.h>
#include <stdbool.h>
#include <math.h>
#include <gpio.h>
#include <string.h>
#include <usbd_cdc_if.h>
#include <stddef.h>
#include "USB_Handler.h"
#include "SPIFlash_Conductor.h"
#include <ctype.h>
#include <stdio.h>
#include <inttypes.h>

//kp, ki, kd for each of pitch, roll, yaw, plus one angle kp shared by pitch and roll
#define NUM_PID_GAINS 10

static PID_t pid_roll_info;
static PID_t pid_pitch_info;
static PID_t pid_yaw_info;
static Pid_Output_t pid_axis_out_pct;
static uint16_t pid_output_idle;
static uint16_t pid_output_max;

//roll, pitch, yaw
static int8_t axis_synth_coeffs[NUM_MOTORS][3] = {{+1, -1, -1},
                                                  {-1, -1, +1},
                                                  {+1, +1, +1},
                                                  {-1, +1, -1}};

// Static Functions
/*
Requires: pid_info is the specific PID_t object for the chosen axis. actual_val is the quadcopters current state, 
          based on the imu. setpoint is a pointer to the member in the setpoints array representing the chosen axis. 
          output is the pid output for that axis
Modifies: updates prev_error term in given pid_info object with new error. updates output variable
Effects: calculates error, integrated error, and the rate of change of the error. Then, multiplies these with their 
         respective gain values and sums them. 
*/
static void pid_step_rate(PID_t* pid_info, const float* actual_val, const float* setpoint, int16_t* output);
/*
Requires: imu has been updated with data from the imu. setpoint is an array of values representing degrees for
          pitch and roll, and degrees per second for yaw.
Modifies: setpoint array
Effects: Calls pid_step for each axis. 
*/
static void pid_step_all(const IMU_Model_t* imu, const float* setpoint);
/*
 * Requires: IMU data is fresh, setpoint is a single angle value in degrees
 * Modifies: 
 * Effects: Returns a rate setpoint to pass to inner pid looop
 */
static float pid_step_angle(PID_t* pid_info, const float* actual_angle, const float* angle_setpoint);
/*
Requires: throttle_command is the pilot's throttle input, already mapped to a value between motor output idle and max. 
          esc_commands_pct is an array holding values to be passed to the esc
Modifies: updates esc_commands_pct array
Effects:  converts axis & throttle commands into individual motor commands. Calls check_integrator function
*/
static void synthesize_pid_commands(const float* throttle_command, uint16_t* esc_commands_pct);
/*
Requires: pilot_command is an array of four values between 0 and 1000
Modifies: setpoint array
Effects: converts pilot pitch, roll command into degrees and yaw command into dps, maps throttle onto motor output idle..max
*/
static void pilot_command_to_setpoint(const uint16_t* pilot_command, float* setpoint);

/*
Requires: esc_commands_pct is a signed value generated from synthesizing the pid commands into motor commands
Modifies: resets pid_info.accumulated_error variable if it is pushing the motor command value further past its limit. 
Effects:  Checks if esc command is greater than limit or less than minimum. If so, resets accumulated error terms that 
          are pushing further past limit in order to prevent integrator windup. 
*/
static void check_integrator(int16_t* esc_commands_pct);

static void check_idle(int16_t* signed_commands);
static void check_max(int16_t* signed_commands);

//USB update gain static functions
static bool check_new_gain_range(const float* new_gain);
static void print_gain_out_of_range_msg(void);
/*
Requires: Nothing
Modifies: Nothing
Effects: Returns true if metadata has the current packet version and all ten stored gains are within allowed range
*/
static bool metadata_gains_valid(const FlightLogger_Metadata_t* metadata);
/*
Requires: Nothing
Modifies: Nothing
Effects: Returns true if idle and max are both within their allowed ranges and idle is less than max
*/
static bool check_output_limits(uint16_t idle, uint16_t max);
/*
Requires: target_specifier is either "idle" or "max" (NOTE: DOES NOT VERIFY SPECIFIER - MUST BE CHECKED BEFORE CALLING)
Modifies: pid_output_idle or pid_output_max, Virtual COM TX buffer, uart_data_ready
Effects: Asks user to confirm, then updates the chosen motor output limit. Returns false and changes nothing if
         new_value is invalid or user cancels
*/
static bool update_output_limit(const char* target_specifier, const float* new_value);
/*
Requires: new_value has already passed check_new_gain_range
Modifies: pid_pitch_info.angle_kp, pid_roll_info.angle_kp, Virtual COM TX buffer, uart_data_ready
Effects: Asks user to confirm, then sets the angle kp for both pitch and roll. Returns false and changes nothing if
         user cancels
*/
static bool update_angle_kp(const float* new_value);
//pitch and roll angle kp must always match
static void set_angle_kp(float new_value);

//pid gains are stored in a struct; this function returns the number of bytes from start of struct that the given pid
//specifier is located (use for pointer traversal of struct)
static size_t get_pid_gain_offset(const char* target_pid_specifier);
static PID_t* get_pid_target(const char* target_axis_specifier);
static bool get_gain_ptr(const char* target_axis_specifier, float** gain_ptr);

static const char* get_axis_name(const char* target_axis_specifier);
static const char* get_gain_name(const char* target_pid_specifier);

static void print_pid_gains(const char* label);
static void print_output_limit_out_of_range_msg(void);
static void print_invalid_pid_command_msg(void);
//label is printed in front of "PID gains:", e.g. "Current" or "New"
static void print_invalid_pid_axis_specifier_msg(void);
static void print_invalid_gain_specifier_msg();



void pid_init(void) {
    pid_roll_info.accumulated_error = 0;
    pid_roll_info.prev_rate = 0;
    pid_roll_info.kp = PID_ROLL_KP;
    pid_roll_info.ki = PID_ROLL_KI;
    pid_roll_info.kd = PID_ROLL_KD;
    pid_roll_info.angle_kp = PID_ANGLE_KP;

    pid_pitch_info.accumulated_error = 0;
    pid_pitch_info.prev_rate = 0;
    pid_pitch_info.kp = PID_PITCH_KP;
    pid_pitch_info.ki = PID_PITCH_KI; 
    pid_pitch_info.kd = PID_PITCH_KD;
    pid_pitch_info.angle_kp = PID_ANGLE_KP;

    pid_yaw_info.accumulated_error = 0;
    pid_yaw_info.prev_rate = 0;
    pid_yaw_info.kp = PID_YAW_KP;
    pid_yaw_info.ki = PID_YAW_KI;
    pid_yaw_info.kd = PID_YAW_KD;

    pid_output_idle = PID_OUTPUT_IDLE;
    pid_output_max = PID_OUTPUT_MAX;

    //gains are stored in metadata of every log, so most recent log holds most recent gains.
    //if no logs exist or stored values are bad, keep defaults from above
    FlightLogger_Metadata_t metadata;
    if (!flash_get_newest_metadata(&metadata)) {
        return;
    }

    //checked separately from gains, so that bad idle/max values don't stop stored gains from being loaded
    if (metadata.packet_version == PACKET_VERSION &&
        check_output_limits(metadata.motor_output_idle, metadata.motor_output_max)) {
        pid_output_idle = metadata.motor_output_idle;
        pid_output_max = metadata.motor_output_max;
    }

    if (metadata_gains_valid(&metadata)) {
        pid_pitch_info.kp = metadata.pitch_proportional_gain;
        pid_pitch_info.ki = metadata.pitch_integrator_gain;
        pid_pitch_info.kd = metadata.pitch_derivative_gain;

        pid_roll_info.kp = metadata.roll_proportional_gain;
        pid_roll_info.ki = metadata.roll_integrator_gain;
        pid_roll_info.kd = metadata.roll_derivative_gain;

        pid_yaw_info.kp = metadata.yaw_proportional_gain;
        pid_yaw_info.ki = metadata.yaw_integrator_gain;
        pid_yaw_info.kd = metadata.yaw_derivative_gain;

        set_angle_kp(metadata.angle_proportional_gain);
    }
}

static bool metadata_gains_valid(const FlightLogger_Metadata_t* metadata) {
    //layout of gains could differ in another packet version
    if (metadata->packet_version != PACKET_VERSION) {
        return false;
    }
    const float gains[NUM_PID_GAINS] = {
        metadata->pitch_proportional_gain, metadata->pitch_integrator_gain, metadata->pitch_derivative_gain,
        metadata->roll_proportional_gain, metadata->roll_integrator_gain, metadata->roll_derivative_gain,
        metadata->yaw_proportional_gain, metadata->yaw_integrator_gain, metadata->yaw_derivative_gain,
        metadata->angle_proportional_gain};

    for (int i = 0; i < NUM_PID_GAINS; i++) {
        if (!check_new_gain_range(&gains[i])) {
            return false;
        }
    }
    return true;
}

void get_pid_info_pointers(const PID_t** pitch_axis, const  PID_t** roll_axis, const PID_t** yaw_axis) {
    *pitch_axis = &pid_pitch_info;
    *roll_axis = &pid_roll_info;
    *yaw_axis = &pid_yaw_info;
}

void get_pid_output_pointer(const Pid_Output_t** pid_output_data) {
    *pid_output_data = &pid_axis_out_pct;
}

void pid_get_output_limits(uint16_t* idle, uint16_t* max) {
    *idle = pid_output_idle;
    *max = pid_output_max;
}

/* article on quadcopter flight dynamics
https://timhanewich.medium.com/how-i-developed-the-scout-flight-controller-part-1-quadcopter-flight-dynamics-400af73d21db
*/

/**
 * @brief Updates runs pid loop one time based on pilot commands and imu data
 * 
 * @param imu IMU data
 * @param pilot_command Pilot control input.
 * @param esc_commands_pct Array to store output
 *
*/
void pid_update(const IMU_Model_t* imu, const uint16_t* pilot_command, uint16_t* esc_commands_pct, float* setpoint_output) {
    float setpoint[NUM_MOTORS];

    pilot_command_to_setpoint(pilot_command, setpoint);
    pid_step_all(imu, setpoint);
    synthesize_pid_commands(&setpoint[2], esc_commands_pct);
    memcpy(setpoint_output, setpoint, sizeof(float) * NUM_MOTORS);
}

//setpoint[0] = roll angle
//setpoint[1] = pitch angle
//setpoint[2] = throttle
//setpoint[3] = yaw rate
//setpoint[4] = ARM/DISARM
static void pid_step_all(const IMU_Model_t* imu, const float* setpoint) {
    //PID roll step
    float roll_rate_sp = pid_step_angle(&pid_roll_info, &imu->roll_abs, &setpoint[0]);
    pid_step_rate(&pid_roll_info, &imu->roll_rate, &roll_rate_sp, &pid_axis_out_pct.roll_pct);

    //PID pitch step
    float pitch_rate_sp = pid_step_angle(&pid_pitch_info, &imu->pitch_abs, &setpoint[1]);
    pid_step_rate(&pid_pitch_info, &imu->pitch_rate, &pitch_rate_sp, &pid_axis_out_pct.pitch_pct);
    
    //PID yaw step
    pid_step_rate(&pid_yaw_info, &imu->yaw_rate, &setpoint[3], &pid_axis_out_pct.yaw_pct);

    return;
}

//KP, KI, KD should be sized so that the output is an integer between -1000 and 1000
static void pid_step_rate(PID_t* pid_info, const float* actual_rate, const float* rate_setpoint, int16_t* output) {
    float error = *rate_setpoint - *actual_rate;
    //new_accum_error is part of static struct so that integral clamp can be applied in separate function
    pid_info->new_accum_error = error * (1.0f / PID_LOOP_RATE_HZ);

    float p = error * pid_info->kp;
    float i = (pid_info->accumulated_error + pid_info->new_accum_error) * pid_info->ki;
    // use rate derivative instead of error derivative to prevent derivative kick when setpoint changes
    float d = ((*actual_rate - pid_info->prev_rate) * PID_LOOP_RATE_HZ) * pid_info->kd;

    *output = lrintf(p + i + d);

    pid_info->prev_rate = *actual_rate;
    pid_info->accumulated_error += pid_info->new_accum_error;
}

static float pid_step_angle(PID_t* pid_info, const float* actual_angle, const float* angle_setpoint) {
    float error = *angle_setpoint - *actual_angle;
    float output = error * pid_info->angle_kp;

    if (output > 150) {
        return 150;
    } else if (output < -150) {
        return -150;
    }
    return output;
}

//map pilot pitch/roll input to an angle in degrees and yaw input to a rate in dps.
// Pilot command is a number between 1000 and 2000. 
//setpoint[0] = roll
//setpoint[1] = pitch
//setpoint[2] = throttle
//setpoint[3] = yaw

/*
Requires: pilot_command is an array of input values in percent form, each between 0 and 1000
Modifies: setpoint array
Effects: Converts pilot_command percentages into degrees (pitch, roll) and dps (yaw), and maps throttle linearly onto motor output idle..max
*/
static void pilot_command_to_setpoint(const uint16_t* pilot_command, float* setpoint) {
    //axis commands

    //roll - should map to value between -PID_MAX_ROLL_ANGLE_INPUT and +PID_MAX_ROLL_ANGLE_INPUT
    setpoint[0] = (((float)pilot_command[0] - 500.0f) / 500.0f) * (float)PID_MAX_ROLL_ANGLE_INPUT;
    //pitch - should map to value between -PID_MAX_PITCH_ANGLE_INPUT and +PID_MAX_PITCH_ANGLE_INPUT
    setpoint[1] = (((float)pilot_command[1] - 500.0f) / 500.0f) * (float)PID_MAX_PITCH_ANGLE_INPUT;
    //yaw - should map to a value between -PID_MAX_YAW_RATE_INPUT and +PID_MAX_YAW_RATE_INPUT. Flip sign because
    //gyro is based on ccw being positive but controller is based on normal controller convention
    setpoint[3] = (((float)pilot_command[3] - 500.0f) / 500.0f) * (float)PID_MAX_YAW_RATE_INPUT * -1;

    //throttle - stick fully down is idle, fully up is max
    uint16_t throttle_pct = pilot_command[2];
    if (throttle_pct > 1000) {
        throttle_pct = 1000;
    }
    setpoint[2] = (float)pid_output_idle +
                  ((float)throttle_pct / 1000.0f) * (float)(pid_output_max - pid_output_idle);
}


//TODO: figure out how to handle idle speed, prevent outputting a negative number, prevent esc signal on zero throttle
static void synthesize_pid_commands(const float* throttle_command_pct, uint16_t* esc_command_pct) {
    //synthesize commands
    //esc_command index corresponds to motor index on quadcopter
    int16_t signed_commands[NUM_MOTORS];
    //pitch imu angle is negative when front of quad goes up, so correction factor is positive
    //roll imu angle is positive when left of quad goes down, so 
    //
    //roll, pitch, yaw
    //front left
    signed_commands[0] = *throttle_command_pct - pid_axis_out_pct.pitch_pct + pid_axis_out_pct.roll_pct - pid_axis_out_pct.yaw_pct;
    //front right
    signed_commands[1] = *throttle_command_pct - pid_axis_out_pct.pitch_pct - pid_axis_out_pct.roll_pct + pid_axis_out_pct.yaw_pct;
    //back left
    signed_commands[2] = *throttle_command_pct + pid_axis_out_pct.pitch_pct + pid_axis_out_pct.roll_pct + pid_axis_out_pct.yaw_pct;
    //back right
    signed_commands[3] = *throttle_command_pct + pid_axis_out_pct.pitch_pct - pid_axis_out_pct.roll_pct - pid_axis_out_pct.yaw_pct;

    check_integrator(signed_commands);

    //try to shift all motors up or down by same amount. But, if this shift pushes a motor above or below max allowed throttle,
    //then cut off excess
    check_max(signed_commands);
    check_idle(signed_commands);

    for (int motor = 0; motor < NUM_MOTORS; motor++) {
        if (signed_commands[motor] < pid_output_idle) {
            signed_commands[motor] = pid_output_idle;
        } else if (signed_commands[motor] > pid_output_max) {
            signed_commands[motor] = pid_output_max;
        }
    }

    esc_command_pct[0] = (uint16_t) signed_commands[0];
    esc_command_pct[1] = (uint16_t) signed_commands[1];
    esc_command_pct[2] = (uint16_t) signed_commands[2];
    esc_command_pct[3] = (uint16_t) signed_commands[3];
}


//works by checking direction of overshoot, converting it to a signed value. Then, if accumulated error effective sign is the same as the 
//overshoot direction, removes newly accumulated error
static void check_integrator(int16_t* signed_commands) {
    PID_t* axis_info[3] = {&pid_roll_info, &pid_pitch_info, &pid_yaw_info};
    // array members represent roll, pitch, yaw. If true, then accumulated error is contributing to further overshoot
    bool stop_integrator[3] = {false};
    int8_t direction = 0;
    for (int motor = 0; motor < NUM_MOTORS; motor++) {
        direction = 0; 
        if (signed_commands[motor] > pid_output_max) {
            direction = 1;
        } else if (signed_commands[motor] < pid_output_idle) {
            direction = -1;
        }
    
        for (int axis = 0; axis < 3; axis++) {
            //means that accumulated error is contributing to further error
            if ((axis_info[axis]->accumulated_error * direction * axis_synth_coeffs[motor][axis]) > 0) {
                stop_integrator[axis] = true;
            }
        }
    }
    //prevent subtracting new_accum_error from accumulated error twice if two motors are overshooting in the same way
    for (int axis = 0; axis < 3; axis++) {
        if (stop_integrator[axis]) {
            axis_info[axis]->accumulated_error -= axis_info[axis]->new_accum_error;
        }
    }
}

static void check_idle(int16_t* signed_commands) {
    int16_t shift_distance = 0;
    bool shift_needed = false;
    for (int i = 0; i < NUM_MOTORS; i++) {
        if (signed_commands[i] < pid_output_idle) {
            shift_needed = true;
            int16_t temp_shift_distance = pid_output_idle - signed_commands[i];
            if (temp_shift_distance > shift_distance) {
                shift_distance = temp_shift_distance;
            }
        }
    }
    if (shift_needed) {
        for (int i = 0; i < NUM_MOTORS; i++) {
                signed_commands[i] += shift_distance;
        }
    }
}

static void check_max(int16_t* signed_commands) {
    int16_t shift_distance = 0;
    bool shift_needed = false;
    for (int i = 0; i < NUM_MOTORS; i++) {
        if (signed_commands[i] > pid_output_max) {
            shift_needed = true;
            int16_t temp_shift_distance = signed_commands[i] - pid_output_max;
            if (temp_shift_distance > shift_distance) {
                shift_distance = temp_shift_distance;
            }
        }
    }
    if (shift_needed) {
        for (int i = 0; i < NUM_MOTORS; i++) {
            signed_commands[i] -= shift_distance;
        }
    }
}

//resets pid error accumulation so that it doesn't carry over from past flight
void pid_reset_error(void) {
    pid_pitch_info.accumulated_error = 0;
    pid_pitch_info.prev_rate = 0;

    pid_roll_info.accumulated_error = 0;
    pid_roll_info.prev_rate = 0;

    pid_yaw_info.accumulated_error = 0;
    pid_yaw_info.prev_rate = 0;
}


/**********************************************************************************************
                        USB Serial Gain update functions
***********************************************************************************************/

/* Serial Command Options: (replace x with desired gain value )
p_p x (pitch proportional)
p_i x (pitch integrator gain)
p_d x (pitch derivative gain)

r_p x (roll)
r_i x
r_d x

y_p x (yaw)
y_i x
y_d x

a_p x (angle proportional gain, applied to both pitch and roll)

idle x (motor output idle)
max x (motor output max)
*/
bool pid_update_gains(void) {
    uint8_t read_success = 0;
    float new_gain = 0.0f;
    // string should only ever be 4 characters long at most, plus one null terminator character
    char target_specifier[5];

    pid_print_update_single_gain_prompt();
    
    //wait for user input
    wait_for_user_input(10);
    uart_data_ready = false;

    uint8_t uart_buffer[APP_RX_DATA_SIZE];
    uint32_t len = uart_receive_len;
    memcpy(uart_buffer, UserRxBufferFS, sizeof(UserRxBufferFS));
    //need null terminator to prevent sscanf from reading forever without stopping
    add_null_terminator(uart_buffer, &len);

    //limit to 15 characters in float to prevent buffer overflow, but don't ever expect a float that long
    read_success = sscanf((char*)uart_buffer, "%4s %15f", target_specifier, &new_gain);

    if (read_success != 2) {
        print_invalid_pid_command_msg();
        return false;
    }

    //motor output limits are not pid gains, so they have their own range checks
    if (strcmp(target_specifier, "idle") == 0 || strcmp(target_specifier, "max") == 0) {
        return update_output_limit(target_specifier, &new_gain);
    }

    //gain specifiers are always exactly 3 characters
    if (strlen(target_specifier) != 3) {
        print_invalid_pid_command_msg();
        return false;
    }

    //protect against accidental dangerous gain values. Ignore if user tries to input invalid gain
    if (!check_new_gain_range(&new_gain)) {
        print_gain_out_of_range_msg();
        return false;
    }

    //angle kp is shared by pitch and roll, so it doesn't fit the per-axis pointer lookup below
    if (strcmp(target_specifier, "a_p") == 0) {
        return update_angle_kp(&new_gain);
    }

    //write new gain value to pid_info object
    float* gain_ptr = NULL; 
    // if invalid target specifier, don't update anything
    if (!get_gain_ptr(target_specifier, &gain_ptr)) {
        return false;
    }

    const char* axis_target_name = get_axis_name(target_specifier);
    const char* pid_target_name = get_gain_name(target_specifier);

    char action_string[355];
    snprintf(action_string, sizeof(action_string), "update pid %s %s to %.3f", axis_target_name, pid_target_name, new_gain);
    if (confirm_user_action(action_string)) {
        printf("Updated %s %s to: %.3f\n", axis_target_name, pid_target_name, new_gain);
        *gain_ptr = new_gain;
        print_pid_gains("New");
        return true;
    } else {
        return false;
    }
}

static bool update_output_limit(const char* target_specifier, const float* new_value) {
    bool is_idle = (strcmp(target_specifier, "idle") == 0);

    //must be a whole number on the 0-1000 percent scale. range comparison is false for NaN, so NaN is rejected too
    if (!(*new_value >= 0 && *new_value <= PID_OUTPUT_MAX_LIMIT) || *new_value != (float)(uint16_t)*new_value) {
        print_output_limit_out_of_range_msg();
        return false;
    }

    //check new value together with the limit that is not being changed, so idle can never end up above max
    uint16_t new_idle = is_idle ? (uint16_t)*new_value : pid_output_idle;
    uint16_t new_max = is_idle ? pid_output_max : (uint16_t)*new_value;
    if (!check_output_limits(new_idle, new_max)) {
        print_output_limit_out_of_range_msg();
        return false;
    }

    const char* limit_name = is_idle ? "idle" : "max";
    uint16_t new_limit = is_idle ? new_idle : new_max;

    char action_string[64];
    snprintf(action_string, sizeof(action_string), "update motor output %s to %u", limit_name, new_limit);
    if (confirm_user_action(action_string)) {
        pid_output_idle = new_idle;
        pid_output_max = new_max;
        printf("Updated motor output %s to: %u\n", limit_name, new_limit);
        print_pid_gains("New");
        return true;
    } else {
        return false;
    }
}

static bool update_angle_kp(const float* new_value) {
    char action_string[64];
    snprintf(action_string, sizeof(action_string), "update pitch and roll angle kp to %.3f", *new_value);
    if (confirm_user_action(action_string)) {
        set_angle_kp(*new_value);
        printf("Updated pitch and roll angle kp to: %.3f\n", *new_value);
        print_pid_gains("New");
        return true;
    } else {
        return false;
    }
}

static void set_angle_kp(float new_value) {
    pid_pitch_info.angle_kp = new_value;
    pid_roll_info.angle_kp = new_value;
}

//TODO: n
void pid_user_update_all_gains(void) {
    //same order as gains are stored in flight log metadata. angle kp entry points at pitch; roll is copied from it
    //after the update so the two always match
    float* const gain_ptrs[NUM_PID_GAINS] = {&pid_pitch_info.kp, &pid_pitch_info.ki, &pid_pitch_info.kd,
                                             &pid_roll_info.kp, &pid_roll_info.ki, &pid_roll_info.kd,
                                             &pid_yaw_info.kp, &pid_yaw_info.ki, &pid_yaw_info.kd,
                                             &pid_pitch_info.angle_kp};

    while (1) {
        printf("\nStored PID gains were erased. Enter all ten gains on one line, separated by spaces:\n"
                "pitch_p pitch_i pitch_d roll_p roll_i roll_d yaw_p yaw_i yaw_d angle_p\n"
                "(angle_p is applied to both pitch and roll)\n"
                "Or type 'keep' to keep the current gains:\n"
                "%.3f %.3f %.3f %.3f %.3f %.3f %.3f %.3f %.3f %.3f\n",
                *gain_ptrs[0], *gain_ptrs[1], *gain_ptrs[2], *gain_ptrs[3], *gain_ptrs[4], *gain_ptrs[5],
                *gain_ptrs[6], *gain_ptrs[7], *gain_ptrs[8], *gain_ptrs[9]);

        wait_for_user_input(10);
        uart_data_ready = false;

        uint8_t uart_buffer[APP_RX_DATA_SIZE];
        uint32_t len = uart_receive_len;
        memcpy(uart_buffer, UserRxBufferFS, sizeof(UserRxBufferFS));
        //need null terminator to prevent sscanf from reading forever without stopping
        if (!add_null_terminator(uart_buffer, &len)) {
            print_invalid_pid_command_msg();
            continue;
        }

        char keyword[5] = {0};
        char extra_input[2];
        if (sscanf((char*)uart_buffer, "%4s %1s", keyword, extra_input) == 1) {
            for (int i = 0; keyword[i] != '\0'; i++) {
                keyword[i] = tolower((unsigned char)keyword[i]);
            }
        
            if (strcmp(keyword, "keep") == 0) {
                printf("Keeping current gains\n");
                return;
            }
        }

        float new_gains[NUM_PID_GAINS];
        //extra_input only gets filled if user typed more than ten values, which is invalid
        int num_read = sscanf((char*)uart_buffer, "%15f %15f %15f %15f %15f %15f %15f %15f %15f %15f %1s",
                                &new_gains[0], &new_gains[1], &new_gains[2], &new_gains[3], &new_gains[4],
                                &new_gains[5], &new_gains[6], &new_gains[7], &new_gains[8], &new_gains[9],
                                extra_input);
        if (num_read != NUM_PID_GAINS) {
            print_invalid_pid_command_msg();
            continue;
        }

        bool gains_in_range = true;
        for (int i = 0; i < NUM_PID_GAINS; i++) {
            if (!check_new_gain_range(&new_gains[i])) {
                gains_in_range = false;
            }
        }
        if (!gains_in_range) {
            print_gain_out_of_range_msg();
            continue;
        }

        char action_string[200];
        snprintf(action_string, sizeof(action_string),
                    "set gains to pitch: %.3f %.3f %.3f, roll: %.3f %.3f %.3f, yaw: %.3f %.3f %.3f, angle: %.3f",
                    new_gains[0], new_gains[1], new_gains[2], new_gains[3], new_gains[4], new_gains[5],
                    new_gains[6], new_gains[7], new_gains[8], new_gains[9]);
        if (confirm_user_action(action_string)) {
            for (int i = 0; i < NUM_PID_GAINS; i++) {
                *gain_ptrs[i] = new_gains[i];
            }
            set_angle_kp(pid_pitch_info.angle_kp);
            printf("Updated all PID gains\n");
            print_pid_gains("New");
            return;
        }
    }
}

void pid_user_update_output_limits(void) {
    while (1) {
        printf("\nStored motor output idle and max were erased. Previous values: idle = %u, max = %u\n"
                "Enter both on one line, separated by a space (idle 0 to %d, max up to %d, idle must be less than max):\n"
                "idle max\n"
                "Or type 'keep' to keep the previous values\n",
                pid_output_idle, pid_output_max, PID_OUTPUT_IDLE_LIMIT, PID_OUTPUT_MAX_LIMIT);

        wait_for_user_input(10);
        uart_data_ready = false;

        uint8_t uart_buffer[APP_RX_DATA_SIZE];
        uint32_t len = uart_receive_len;
        memcpy(uart_buffer, UserRxBufferFS, sizeof(UserRxBufferFS));
        //need null terminator to prevent sscanf from reading forever without stopping
        if (!add_null_terminator(uart_buffer, &len)) {
            print_output_limit_out_of_range_msg();
            continue;
        }

        char keyword[5] = {0};
        char extra_input[2];
        if (sscanf((char*)uart_buffer, "%4s %1s", keyword, extra_input) == 1) {
            for (int i = 0; keyword[i] != '\0'; i++) {
                keyword[i] = tolower((unsigned char)keyword[i]);
            }

            if (strcmp(keyword, "keep") == 0) {
                printf("Keeping motor output idle = %u, max = %u\n", pid_output_idle, pid_output_max);
                return;
            }
        }

        float new_limits[2];
        //extra_input only gets filled if user typed more than two values, which is invalid
        int num_read = sscanf((char*)uart_buffer, "%15f %15f %1s", &new_limits[0], &new_limits[1], extra_input);
        if (num_read != 2) {
            print_output_limit_out_of_range_msg();
            continue;
        }

        //must be whole numbers on the 0-1000 percent scale. range comparison is false for NaN, so NaN is rejected too
        bool limits_are_whole = true;
        for (int i = 0; i < 2; i++) {
            if (!(new_limits[i] >= 0 && new_limits[i] <= PID_OUTPUT_MAX_LIMIT) ||
                new_limits[i] != (float)(uint16_t)new_limits[i]) {
                limits_are_whole = false;
            }
        }
        if (!limits_are_whole || !check_output_limits((uint16_t)new_limits[0], (uint16_t)new_limits[1])) {
            print_output_limit_out_of_range_msg();
            continue;
        }

        uint16_t new_idle = (uint16_t)new_limits[0];
        uint16_t new_max = (uint16_t)new_limits[1];

        char action_string[64];
        snprintf(action_string, sizeof(action_string), "set motor output idle to %u and max to %u", new_idle, new_max);
        if (confirm_user_action(action_string)) {
            pid_output_idle = new_idle;
            pid_output_max = new_max;
            printf("Updated motor output idle and max\n");
            print_pid_gains("New");
            return;
        }
    }
}

//uses pointer to pointer to update gain_ptr
static bool get_gain_ptr(const char* target_specifier, float** gain_ptr) {
    PID_t* pid_axis_info_ptr = get_pid_target(target_specifier);
    size_t pid_gain_offset = get_pid_gain_offset(target_specifier);

    if (pid_axis_info_ptr == NULL) {
        print_invalid_pid_axis_specifier_msg();
        return false;
    }

    if (pid_gain_offset == (size_t)-1) {
        print_invalid_gain_specifier_msg();
        return false;
    }

    *gain_ptr =  (float*)((uint8_t*)pid_axis_info_ptr + pid_gain_offset);
    return true;
}

static void print_pid_gains(const char* label) {
    printf("\n%s PID gains:\n"
            "pitch: p = %.3f, i = %.3f, d = %.3f\n"
            "roll:  p = %.3f, i = %.3f, d = %.3f\n"
            "yaw:   p = %.3f, i = %.3f, d = %.3f\n"
            "angle (pitch & roll): p = %.3f\n"
            "motor output: idle = %u, max = %u\n\n",
            label,
            pid_pitch_info.kp, pid_pitch_info.ki, pid_pitch_info.kd,
            pid_roll_info.kp, pid_roll_info.ki, pid_roll_info.kd,
            pid_yaw_info.kp, pid_yaw_info.ki, pid_yaw_info.kd,
            pid_pitch_info.angle_kp,
            pid_output_idle, pid_output_max);
}

void pid_print_update_single_gain_prompt(void) {
    print_pid_gains("Current");
    printf("Serial PID gain update options: (replace x with desired gain value)\n"
            "p_p x (pitch proportional)\n"
            "p_i x (pitch integrator gain)\n"
            "p_d x (pitch derivative gain)\n"
            "\n"
            "r_p x (roll)\n"
            "r_i x\n"
            "r_d x\n"
            "\n"
            "y_p x (yaw)\n"
            "y_i x\n"
            "y_d x\n"
            "\n"
            "a_p x (angle proportional gain, applied to both pitch and roll)\n"
            "\n"
            "idle x (motor output idle, 0 to %d, must be less than max)\n"
            "max x (motor output max, up to %d)\n",
            PID_OUTPUT_IDLE_LIMIT, PID_OUTPUT_MAX_LIMIT);
}




//comparisons are false for NaN, so NaN is rejected too
static bool check_new_gain_range(const float* new_gain) {
    return *new_gain >= PID_GAIN_MIN && *new_gain <= PID_GAIN_MAX;
}

static bool check_output_limits(uint16_t idle, uint16_t max) {
    return idle <= PID_OUTPUT_IDLE_LIMIT && max <= PID_OUTPUT_MAX_LIMIT && idle < max;
}

static const char* get_axis_name(const char* target_axis_specifier) {
    if (target_axis_specifier[0] == 'p') {
        return "pitch";
    } else if (target_axis_specifier[0] == 'r') {
        return "roll";
    } else if (target_axis_specifier[0] == 'y') {
        return "yaw";
    } else {
        return "INVALID";
    }
}

static const char* get_gain_name(const char* target_pid_specifier) {
    if (target_pid_specifier[2] == 'p') {
        return "proportional gain";
    } else if (target_pid_specifier[2] == 'i') {
        return "integrator gain";
    } else if (target_pid_specifier[2] == 'd') {
        return "derivative gain";
    } else {
        return "INVALID";
    }
}

static size_t get_pid_gain_offset(const char* target_pid_specifier) {
    switch(target_pid_specifier[2]) {
        case 'p': return offsetof(PID_t, kp);
        case 'i': return offsetof(PID_t, ki);
        case 'd': return offsetof(PID_t, kd);
        default: return (size_t)-1;
    }
}

static PID_t* get_pid_target(const char* target_axis_specifier) {
    switch (target_axis_specifier[0]) {
        case 'p': return &pid_pitch_info;
        case 'r': return &pid_roll_info;
        case 'y': return &pid_yaw_info;
        default: return NULL;
    }
}

static void print_invalid_pid_command_msg(void) {
    printf("Failed to parse pid command input. Double check that your syntax is correct and try again. \n");
}

static void print_invalid_pid_axis_specifier_msg(void) {
    printf("Invalid axis specifier. Axis specifier must be p_, r_, y_");
}

static void print_invalid_gain_specifier_msg() {
    printf("Invalid gain target specifier. Gain specifier must be p, i, or d");
}

static void print_gain_out_of_range_msg(void) {
    printf("Gain must be between %d and %d. Please try again.\n", PID_GAIN_MIN, PID_GAIN_MAX);
}

static void print_output_limit_out_of_range_msg(void) {
    printf("Motor output idle must be a whole number between 0 and %d, max must be a whole number no greater than %d, "
            "and idle must be less than max (current idle = %u, max = %u). Please try again.\n",
            PID_OUTPUT_IDLE_LIMIT, PID_OUTPUT_MAX_LIMIT, pid_output_idle, pid_output_max);
}
