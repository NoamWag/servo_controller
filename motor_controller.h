#ifndef MOTOR_CONTROLLER_H
#define MOTOR_CONTROLLER_H

#include <stdbool.h>
#include <stdint.h>

#define MOTOR_CONTROLLER_PIN 22u
#define MOTOR_SENSOR_HIGHS_PER_WHEEL_A_REV 7u
#define MOTOR_SENSOR_DUTY_CYCLE_PARTS_PER_TRILLION 423080514580ULL
#define MOTOR_SETTLE_US 350000u

#define MOTOR_GEAR_STAGE_1_DRIVING_TEETH 16u
#define MOTOR_GEAR_STAGE_1_DRIVEN_TEETH 28u
#define MOTOR_GEAR_STAGE_2_DRIVING_TEETH 14u
#define MOTOR_GEAR_STAGE_2_DRIVEN_TEETH 28u
#define MOTOR_WHEEL_A_REVS_PER_WHEEL_B_REV \
    (((double)MOTOR_GEAR_STAGE_1_DRIVEN_TEETH / MOTOR_GEAR_STAGE_1_DRIVING_TEETH) * \
     ((double)MOTOR_GEAR_STAGE_2_DRIVEN_TEETH / MOTOR_GEAR_STAGE_2_DRIVING_TEETH))

void motor_controller_init(void);
void motor_controller_process(void);
void motor_controller_set_drive(bool enabled, bool reverse, uint64_t applied_us);
void motor_controller_zero_at_last_edge(void);
float motor_controller_position_deg(void);

typedef struct {
    uint32_t edges;
    uint32_t gaps;
    bool caught_up;
} motor_sensor_progress_t;

motor_sensor_progress_t motor_controller_progress(void);

#endif
