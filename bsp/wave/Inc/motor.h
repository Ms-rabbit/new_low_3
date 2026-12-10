#ifndef _MOTOR_H_
#define _MOTOR_H_

#include "main.h"
#include <stdint.h>
#include "PID.h"

typedef struct {
    uint16_t last_angle;
    int32_t speed;
} MotorSpeed_t;

extern volatile float motor_real_rpm;
extern volatile float motor_current_angle;
extern volatile float wave_test_target_angle;
extern PIDController pos_pid;
extern PIDController speed_pid;

extern volatile uint8_t  wave_test_mode;
extern volatile float    wave_test_target_angle;
extern volatile uint8_t  wave_test_dir;
extern volatile uint16_t wave_test_pwm;

void motor_enable(void);
void motor_disable(void);
void motor_set_pwm(uint16_t pwm);
void motor_set_dir(uint8_t dir);
float motor_calc_rel_angle_deg(uint16_t raw_angle, uint16_t zero_offset);
//测速函数
int32_t motor_calc_speed(MotorSpeed_t *m, uint16_t current_angle, float dt);
//停转检测函数
void motor_check_timeout(void);
void motor_cascade_pid_init(void);
void motor_can_ctrl_handler(void);
void motor_zero_calib_reset(void);

// ====================================================================
// Wave 电机单项测试函数 (参考 bend 的 TMC_Test_Direct_Position / Run)
// ====================================================================
void Wave_Test_Direct_Position(float target_angle_deg);
void Wave_Test_Direct_Run(uint8_t dir, uint16_t pwm);
void Wave_Test_Direct_Stop(void);
void Wave_Test_Hardware_Diagnose(uint8_t test_type);

#endif
