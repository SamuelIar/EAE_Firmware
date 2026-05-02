#include <gtest/gtest.h>

extern "C" {
#include "firmware.h"
}

TEST(PWM, ReturnsSuccess)
{
    EXPECT_EQ(set_pwm(1, 50), RES_SUCCESS);
}

TEST(Pump, EnableAndDisable)
{
    pump_t pump = {};
    EXPECT_EQ(set_pump_ignition(&pump, true), RES_SUCCESS);
    EXPECT_TRUE(pump.ignition_enabled);

    EXPECT_EQ(set_pump_ignition(&pump, false), RES_SUCCESS);
    EXPECT_FALSE(pump.ignition_enabled);
}

TEST(CAN, SendReceive)
{
    can_driver_t can = {};
    uint8_t data[3] = {1,2,3};

    EXPECT_EQ(can_send(&can, 0x100, data, 3), RES_SUCCESS);

    uint32_t id;
    uint8_t out[8];
    uint8_t len;

    EXPECT_EQ(can_receive(&can, &id, out, &len), RES_SUCCESS);
    EXPECT_EQ(id, 0x100);
    EXPECT_EQ(len, 3);
    EXPECT_EQ(out[0], 1);
}

TEST(StateMachine, Transitions)
{
    EXPECT_EQ(state_machine(STATE_OFF, 0, 0), STATE_IDLE);
    EXPECT_EQ(state_machine(STATE_IDLE, 100, 50), STATE_COOLING);
    EXPECT_EQ(state_machine(STATE_COOLING, 10, 50), STATE_IDLE);
}

TEST(PID, BasicOutput)
{
    pid__controller_t pid = {2.0f, 0.1f, 0.1f, 0.0f, 0.0f};

    float out = pid_update(&pid, 50.0f, 60.0f);

    EXPECT_GE(out, 0);
    EXPECT_LE(out, 100);
}

TEST(PumpCommand, RejectsNullOrDisabled)
{
    pump_t pump = {};
    pump.can_int = nullptr;
    pump.ignition_enabled = true;

    EXPECT_EQ(send_pump_command(&pump, 50), RES_ERR_GENERALFAIL);
}

TEST(Sensor, BasicCall)
{
    float temp = 60.0f;
    EXPECT_EQ(read_sensor_temperature(&temp), RES_SUCCESS);
}