#ifndef FIRMWARE_H
#define FIRMWARE_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

#define BUFFER_SIZE 16
#define CANID_PUMP_CONTROL      0x200

#define RES_SUCCESS              0
#define RES_ERR_GENERALFAIL      (1 << 0)
#define RES_ERR_SENSORREAD       (1 << 1)
#define RES_ERR_CANREAD          (1 << 2)
#define RES_ERR_CANWRITE         (1 << 3)
#define RES_ERR_IGNSTATUS        (1 << 4)

typedef enum {
    STATE_OFF     = 0,
    STATE_IDLE    = 1,
    STATE_COOLING = 2,
    STATE_ERROR   = 3,
} system_state_t;

typedef struct {
    uint32_t id;
    uint8_t data[8];
    uint8_t len;
} can_message_t;

typedef struct {
    can_message_t buf[BUFFER_SIZE];
    int head;
    int tail;
} can_driver_t;

typedef struct {
    bool ignition_enabled;
    uint32_t can_id;
    system_state_t state;
    can_driver_t *can_int;
} pump_t;


typedef struct {
    float kp;
    float ki;
    float kd;

    float integral;
    float last_error;
} pid__controller_t;

int set_pwm(uint8_t channel, uint32_t duty);

int set_pump_ignition(pump_t *pump, bool enable);

int can_send(can_driver_t *can_int, uint32_t id, uint8_t *data, uint8_t len);

int can_receive(can_driver_t *can_int, uint32_t *id, uint8_t *data, uint8_t *len);

system_state_t state_machine(system_state_t state, float temperature, float setpoint);

float pid_update(pid__controller_t *pid, float setpoint, float measured);

int send_pump_command(pump_t *pump, uint32_t control);

int read_sensor_temperature(float *temp);

#ifdef __cplusplus
}
#endif

#endif