#include "motor_control.h"
#include "dji_motor.h"
#include "remote_control.h"
#include "tim.h"

#define CTRL_DT            0.001f
#define ROCKER_MAX         784.0f
#define SPEED_STEP         3000.0f
#define ANGLE_STEP         180.0f
#define RECT_PERIOD_MS     5000

#define SPEED_MAX_OUT      8000.0f
#define SPEED_I_LIMIT      3000.0f
#define ANGLE_MAX_OUT      3000.0f
#define ANGLE_I_LIMIT      0.0f

PIDInstance speed_PID;
PIDInstance angle_PID;
float   ctrl_angle_ref;
uint8_t ctrl_mode;
float   ctrl_ref_speed;
float   ctrl_out;

static int8_t   rect_sign = 1;
static uint16_t rect_tick = 0;

static void ControlDisable(void)
{
    PIDClear(&speed_PID);
    PIDClear(&angle_PID);
    rect_tick = 0;
    MotorCurrentSend(0);
    ctrl_mode      = 0;
    ctrl_ref_speed = 0.0f;
    ctrl_out       = 0.0f;
}

void MotorControlInit(void)
{

    PID_Init_Config_s speed_pid_config = {
        .Kp            = 1.4f,
        .Ki            = 1.0f,
        .Kd            = 0.0f,
        .MaxOut        = SPEED_MAX_OUT,
        .IntegralLimit = SPEED_I_LIMIT,
    };

    PID_Init_Config_s angle_pid_config = {
        .Kp            = 6.0f,
        .Ki            = 0.0f,
        .Kd            = 0.05f,
        .MaxOut        = ANGLE_MAX_OUT,
        .IntegralLimit = ANGLE_I_LIMIT,
    };

    PIDInit(&speed_PID, &speed_pid_config, CTRL_DT);
    PIDInit(&angle_PID, &angle_pid_config, CTRL_DT);

    ctrl_angle_ref = motor1_measure.total_angle;
    ctrl_mode      = 0;
    rect_sign      = 1;
    rect_tick      = 0;

    HAL_TIM_Base_Start_IT(&htim6);
}

void MotorControlTask(void)
{
    float ref_speed;
    float out;

    if (!RemoteControlOnline())
    {
        ControlDisable();
        return;
    }

    if (rect_tick < RECT_PERIOD_MS)
    {
        rect_tick++;
    }
    else
    {
        rect_tick = 0;
        rect_sign = -rect_sign;
    }

    if (rc_data.SWA <= 0)
    {
        ControlDisable();
        return;
    }

    if (rc_data.SWB > 0)
    {
        if (rc_data.SWC > 0)
        {
            ref_speed = (float)rc_data.rocker_r_1 / ROCKER_MAX * SPEED_STEP;
            ctrl_mode = 1;
        }
        else
        {
            ref_speed = (float)rect_sign * SPEED_STEP;
            ctrl_mode = 2;
        }

        ctrl_angle_ref = motor1_measure.total_angle;

        out = PIDCalculate(&speed_PID, motor1_measure.speed_aps, ref_speed);

    }
    else
    {
        if (rc_data.SWC > 0)
        {
            ctrl_angle_ref += (float)rc_data.rocker_r_1 / ROCKER_MAX
                              * ANGLE_MAX_OUT * CTRL_DT;

            ctrl_mode = 3;
        }
        else
        {
            ctrl_angle_ref = (float)rect_sign * ANGLE_STEP;
            ctrl_mode = 4;
        }

        ref_speed = PIDCalculate(&angle_PID, motor1_measure.total_angle, ctrl_angle_ref);

        out       = PIDCalculate(&speed_PID, motor1_measure.speed_aps, ref_speed);
    }

    ctrl_ref_speed = ref_speed;
    ctrl_out       = out;
    MotorCurrentSend((int16_t)out);
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM6)
    {
        MotorControlTask();
    }
}