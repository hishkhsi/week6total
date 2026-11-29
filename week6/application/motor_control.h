#ifndef MOTOR_CONTROL_H
#define MOTOR_CONTROL_H

#include "pid.h"

extern PIDInstance speed_PID;
extern PIDInstance angle_PID;
extern float   ctrl_angle_ref;
extern uint8_t ctrl_mode;
extern float   ctrl_ref_speed;
extern float   ctrl_out;

void MotorControlInit(void);
void MotorControlTask(void);

#endif