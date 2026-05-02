#include <stdio.h>
#include <stdlib.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <unistd.h>

#include "firmware.h"

int set_pwm(uint8_t channel, uint32_t duty){
    printf("PWM CH%d = %u%%\n", channel, duty);
    // Simulate PWM functionalities

    test_values.fan_pwm = duty;
    return RES_SUCCESS;
}

int set_pump_ignition(pump_t *pump, bool enable){
    if (!pump){
        return RES_ERR_GENERALFAIL;
    }
    pump->ignition_enabled = enable;
    printf("PUMP IGN = %s\n", enable ? "ON" : "OFF");
    return RES_SUCCESS;
}

/** @brief  Place msg into CAN transiever buffer
 * 
 */
int _can_send(can_driver_t *can, can_message_t msg){
    int next = (can->tail + 1) % BUFFER_SIZE;

    // Buffer full
    if (next == can->head) {
        return RES_ERR_CANWRITE;
    }

    can->buf[can->tail] = msg;
    can->tail = next;

    return RES_SUCCESS;
}

/** @brief  Helper function for _can_send
 * 
 */
int can_send(can_driver_t *can_int, uint32_t id, uint8_t *data, uint8_t len){
    
    if(len > 8){
        return RES_ERR_CANWRITE;
    }
    
    can_message_t msg = {0};
    int res;
    msg.id = id;
    msg.len = len;

    memcpy(msg.data, data, len);

    return _can_send(can_int, msg);
}

/** @brief  Peek message from CAN transiever
 * 
 */
int _can_receive(can_driver_t *can, can_message_t *msg){
    
    // buffer empty
    if (can->head == can->tail){
        return RES_ERR_CANREAD; 
    }

    *msg = can->buf[can->head];
    can->head = (can->head + 1) % BUFFER_SIZE;

    return RES_SUCCESS;
}

/** @brief  Helper function for _can_receive
 * 
 */
int can_receive(can_driver_t *can_int, uint32_t *id, uint8_t *data, uint8_t *len){
    int res;
    can_message_t msg;

    if((res = _can_receive(can_int, &msg)) != RES_SUCCESS){
        return res;
    }

    *id = msg.id;
    *len = msg.len;
    memcpy(data, msg.data, msg.len);

    return RES_SUCCESS;
}

/** @brief maintain state machine
 * 
 */
system_state_t state_machine(system_state_t state, float temperature, float setpoint){
    switch (state){
        case STATE_OFF:
            return STATE_IDLE;

        case STATE_IDLE:
            return (temperature > setpoint) ? STATE_COOLING : STATE_IDLE;

        case STATE_COOLING:
            return (temperature <= setpoint) ? STATE_IDLE : STATE_COOLING;

        default:
            return STATE_ERROR;
    }
}

float pid_update(pid__controller_t *pid, float setpoint, float measured){
    float error = measured - setpoint;
    pid->integral += error;
    
    if (pid->integral > 50) pid->integral = 50;
    if (pid->integral < -50) pid->integral = -50;

    float derivative = error - pid->last_error;
    pid->last_error = error;

    float output =
        pid->kp * error +
        pid->ki * pid->integral +
        pid->kd * derivative;
    
    if(output < 0) output = 0;
    if(output > 100) output = 100;

    return output;
}

int send_pump_command(pump_t *pump, uint32_t control){
    if (!pump){
        return RES_ERR_GENERALFAIL;
    } 
    
    if(!pump->ignition_enabled){
        return RES_ERR_IGNSTATUS;
    }

    if(!pump->can_int){
        return RES_ERR_GENERALFAIL;
    }

    uint16_t rpm = (uint16_t)((control / 100.0f) * 4600.0f);

    uint8_t msg[3];
    msg[0] = rpm & 0xFF;
    msg[1] = (rpm >> 8) & 0xFF;
    msg[2] = 1; // enable

    return can_send(pump->can_int, 0x200, msg, 3);
}

int read_sensor_temperature(float *temp){
    if(!temp){
        return RES_ERR_SENSORREAD;
    }

    float fan  = *temp / 100.0f;
    float pump = *temp / 100.0f;

    // Noise, made stronger to assist in variability of this test case
    float noise = (((float)rand() / (float)RAND_MAX) - 0.5f) * 1.5f;

    // base heat
    float heat_input = 14.0f;

    // nonlinear cooling (more aggressive curvature)
    float cooling =
        fan  * fan  * fan  * 10.0f +
        pump * pump * pump * 14.0f;

    // interaction term between fan and pump
    float interaction = (fan * pump) * 8.0f * ((float)rand() / RAND_MAX);
    cooling += interaction;

    // thermal inertia buffer (lag effect)
    static float internal_temp = 60.0f;

    internal_temp += (heat_input - cooling) * 0.35f + noise;

    // mild coupling back to measured temp (adds motion)
    *temp += (internal_temp - *temp) * 0.5f;
    printf("TEMP: %.2f\n", *temp);

    return RES_SUCCESS;
}