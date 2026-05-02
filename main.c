#include <stdio.h>
#include <stdlib.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <unistd.h>

#include "firmware.h"
#include "firmware.c"

int main(int argc, char *argv[])
{
    // Initialization
    int res;
    system_state_t state = STATE_OFF;
    can_driver_t can0 = {0};
    float setpoint = 0.0f;

    if (argc > 1){
        setpoint = atof(argv[1]);
    } else {
        setpoint = 50.0f;
    }

    // Pump initialization
    pump_t pump = {0};
    pump.can_int = &can0;
    set_pump_ignition(&pump, true);

    // Initial temperature
    float temperature = 60.0f;

    static pid__controller_t pid = {
        .kp = 3.0f,
        .ki = 0.02f,
        .kd = 1.2f,
        .integral = 0.0f,
        .last_error = 0.0f
    };

    for (int i = 0; i < 20; i++){

        if((res = read_sensor_temperature(&temperature)) != RES_SUCCESS){
            return RES_ERR_SENSORREAD;
        }

        state = state_machine(state, temperature, setpoint);
        pump.state = state;
        
        
        static pid__controller_t pid = {
            .kp = 2.0f,
            .ki = 0.05f,
            .kd = 1.0f
        };

        float control_f = pid_update(&pid, setpoint, temperature);

        if (control_f < 0) control_f = 0;
        if (control_f > 100) control_f = 100;

        // Fan controls
        set_pwm(1, control_f);

        if(state == STATE_COOLING){
            send_pump_command(&pump, control_f);
        }
        else if(state == STATE_IDLE){
            send_pump_command(&pump, 0);
        }

        uint32_t id;
        uint8_t data[8];
        uint8_t len;


        while ((res = can_receive(&can0, &id, data, &len)) == RES_SUCCESS){
            printf("CAN RX: id=0x%03X len=%d data=", id, len);
            for(int i = 0; i < len; i++){
                printf("%02X ", data[i]);
            }
            printf("\n--------------------\n");
        }
        
        // Just to make output more easily legible
        sleep(1);
    }

    set_pump_ignition(&pump, false);
    return 0;
}