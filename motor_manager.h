#ifndef MOTOR_MANAGER_H
#define MOTOR_MANAGER_H

#include <stdint.h>
#include <stdbool.h>

typedef enum {
    kMotor1 = 0,
    kMotor2 = 1,
    kMotorCount = 2
} eMotorId;

typedef enum {
    kMotorDirectionForward = 0,
    kMotorDirectionReverse = 1
} eMotorDirection;

void motor_manager_init(void);
void motor_manager_process(void);
void start_motor(eMotorId motor, eMotorDirection direction, uint16_t speed);
bool pulse_motor(eMotorId motor, eMotorDirection direction, uint16_t pwm, uint32_t duration_us);
bool motor_pulse_active(eMotorId motor);
void stop_motor(eMotorId motor);

typedef struct {
    float cw_deg_per_pulse;
    float ccw_deg_per_pulse;
} motor_calibration_t;

void motor_calibration_start(void);
bool motor_calibration_active(void);
bool motor_calibration_succeeded(void);
motor_calibration_t motor_calibration_get(void);

#endif
