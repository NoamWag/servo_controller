#include "motor_manager.h"
#include "motor_controller.h"
#include "log_manager.h"
#include <math.h>

#include "pico/stdlib.h"
#include "hardware/pwm.h"
#include "hardware/sync.h"

#define MOTOR1_ENABLE_PIN 16
#define MOTOR1_DIR_A_PIN 17
#define MOTOR1_DIR_B_PIN 18

#define MOTOR2_PWM_PIN 19
#define MOTOR2_DIR_A_PIN 20
#define MOTOR2_DIR_B_PIN 21

#define MOTOR_PWM_WRAP 1000u
#define MOTOR_PWM_CLOCK_DIVIDER 32u

typedef enum {
    kMotorStateIdle = 0,
    kMotorStateInMove,
    kMotorStateInPulse
} eMotorState;

typedef struct {
    eMotorState state;
    eMotorDirection direction;
    uint16_t speed;
    uint64_t pulse_end_us;
} tMotorStateSlot;

static tMotorStateSlot s_motors[kMotorCount];

#define CAL_MEASURE_US 10000u
#define CAL_SEARCH_US 2000u
#define CAL_MIN_US 500u
#define CAL_TIMEOUT_US 120000000u
#define CAL_EDGES_PER_LEG 4u

typedef enum {
    kCalIdle, kAlignStart, kMeasureCw, kAlignTurn, kMeasureCcw, kAlignPark
} calibration_phase_t;

static motor_calibration_t s_factors = {NAN, NAN};
static struct {
    calibration_phase_t phase;
    eMotorDirection direction;
    uint32_t width_us;
    uint32_t gap_count;
    uint32_t observed_edges;
    uint32_t pulse_start_edges;
    unsigned crossings_left;
    unsigned misses;
    unsigned leg_edges;
    unsigned pulses[2];
    uint64_t deadline;
    uint64_t settle_until;
    bool evaluating_pulse;
    bool succeeded;
} s_cal;

static uint16_t clamp_speed(uint16_t speed)
{
    if (speed > MOTOR_PWM_WRAP) {
        return MOTOR_PWM_WRAP;
    }
    return speed;
}

static void motor1_apply_hw(uint16_t level, bool reverse)
{
    uint active_pin = reverse ? MOTOR1_DIR_B_PIN : MOTOR1_DIR_A_PIN;
    uint inactive_pin = reverse ? MOTOR1_DIR_A_PIN : MOTOR1_DIR_B_PIN;

    if (level == 0u) {
        gpio_put(MOTOR1_ENABLE_PIN, false);
    }

    // Force the outgoing input low before releasing the new PWM input.
    // Compare writes take effect at the slice's next wrap.
    gpio_set_outover(inactive_pin, GPIO_OVERRIDE_LOW);
    pwm_set_gpio_level(inactive_pin, 0u);
    pwm_set_gpio_level(active_pin, level);
    gpio_set_outover(active_pin, level == 0u ? GPIO_OVERRIDE_LOW : GPIO_OVERRIDE_NORMAL);

    if (level != 0u) {
        gpio_put(MOTOR1_ENABLE_PIN, true);
    }
}

static uint64_t motor_apply_hw(eMotorId motor)
{
    tMotorStateSlot *slot = &s_motors[motor];
    uint16_t level = slot->state == kMotorStateIdle ? 0u : slot->speed;
    bool reverse = level != 0u && slot->direction != kMotorDirectionForward;
    uint32_t irq_state = save_and_disable_interrupts();
    uint64_t applied_at_us = time_us_64();
    if (motor == kMotor1) {
        motor1_apply_hw(level, reverse);
    } else {
        gpio_put(MOTOR2_DIR_A_PIN, level != 0u && !reverse);
        gpio_put(MOTOR2_DIR_B_PIN, reverse);
        pwm_set_gpio_level(MOTOR2_PWM_PIN, level);
    }
    restore_interrupts(irq_state);
    if (motor == kMotor1) {
        motor_controller_set_drive(level != 0u, reverse, applied_at_us);
    }
    log_manager_append((log_entry_t){
        .time_us = applied_at_us,
        .event = kLogMotorSet,
        .motor = motor,
        .direction = reverse,
        .applied_speed = level,
    });
    return applied_at_us;
}

void motor_manager_init(void)
{
    gpio_init(MOTOR1_ENABLE_PIN);
    gpio_put(MOTOR1_ENABLE_PIN, false);
    gpio_set_dir(MOTOR1_ENABLE_PIN, GPIO_OUT);

    pwm_config config = pwm_get_default_config();
    pwm_config_set_clkdiv_int(&config, MOTOR_PWM_CLOCK_DIVIDER);
    pwm_config_set_wrap(&config, MOTOR_PWM_WRAP);

    // GP18 and GP19 share a slice on separate channels.
    pwm_init(pwm_gpio_to_slice_num(MOTOR1_DIR_A_PIN), &config, true);
    pwm_init(pwm_gpio_to_slice_num(MOTOR1_DIR_B_PIN), &config, true);

    gpio_set_function(MOTOR1_DIR_A_PIN, GPIO_FUNC_PWM);
    gpio_set_function(MOTOR1_DIR_B_PIN, GPIO_FUNC_PWM);
    gpio_set_outover(MOTOR1_DIR_A_PIN, GPIO_OVERRIDE_LOW);
    gpio_set_outover(MOTOR1_DIR_B_PIN, GPIO_OVERRIDE_LOW);
    gpio_set_function(MOTOR2_PWM_PIN, GPIO_FUNC_PWM);
    gpio_set_function(MOTOR2_DIR_A_PIN, GPIO_FUNC_SIO);
    gpio_set_function(MOTOR2_DIR_B_PIN, GPIO_FUNC_SIO);

    gpio_set_dir(MOTOR2_DIR_A_PIN, GPIO_OUT);
    gpio_set_dir(MOTOR2_DIR_B_PIN, GPIO_OUT);

    gpio_put(MOTOR2_DIR_A_PIN, 0);
    gpio_put(MOTOR2_DIR_B_PIN, 0);

    for (int index = 0; index < kMotorCount; index++) {
        s_motors[index].state = kMotorStateIdle;
        s_motors[index].direction = kMotorDirectionForward;
        s_motors[index].speed = 0U;
        s_motors[index].pulse_end_us = 0u;
    }
}

static void calibration_process(void);

void motor_manager_process(void)
{
    for (int index = 0; index < kMotorCount; index++) {
        if (s_motors[index].state == kMotorStateInPulse &&
            time_us_64() >= s_motors[index].pulse_end_us) {
            stop_motor((eMotorId)index);
        }
    }
    if (motor_calibration_active()) {
        calibration_process();
    }
}

void start_motor(eMotorId motor, eMotorDirection direction, uint16_t speed)
{
    if (motor >= kMotorCount) {
        return;
    }

    tMotorStateSlot *slot = &s_motors[motor];
    slot->direction = direction;
    slot->speed = clamp_speed(speed);

    slot->state = kMotorStateInMove;
    motor_apply_hw(motor);
}

bool motor_pulse_active(eMotorId motor)
{
    return (unsigned)motor < kMotorCount && s_motors[motor].state == kMotorStateInPulse;
}

bool pulse_motor(eMotorId motor, eMotorDirection direction, uint16_t pwm, uint32_t duration_us)
{
    if ((unsigned)motor >= kMotorCount || (unsigned)direction > kMotorDirectionReverse) {
        return false;
    }
    if (pwm == 0u || duration_us == 0u) {
        stop_motor(motor);
        return true;
    }

    tMotorStateSlot *slot = &s_motors[motor];
    if (slot->state != kMotorStateIdle) {
        stop_motor(motor);
    }
    slot->direction = direction;
    slot->speed = clamp_speed(pwm);

    // Preload the compare while the motor is stopped. Only the initial
    // synchronization waits here, for up to one ~214 us carrier period.
    uint pin = MOTOR2_PWM_PIN;
    if (motor == kMotor1) {
        pin = direction == kMotorDirectionForward ? MOTOR1_DIR_A_PIN : MOTOR1_DIR_B_PIN;
    }
    uint slice = pwm_gpio_to_slice_num(pin);
    pwm_set_gpio_level(pin, slot->speed);
    pwm_clear_irq(slice);
    while ((pwm_hw->intr & (1u << slice)) == 0u) {
        tight_loop_contents();
    }

    slot->state = kMotorStateInPulse;
    slot->pulse_end_us = motor_apply_hw(motor) + duration_us;
    return true;
}

void stop_motor(eMotorId motor)
{
    if (motor >= kMotorCount) {
        return;
    }

    tMotorStateSlot *slot = &s_motors[motor];
    slot->state = kMotorStateIdle;
    slot->speed = 0U;
    motor_apply_hw(motor);
}

static void begin_alignment(calibration_phase_t phase, eMotorDirection first, unsigned crossings)
{
    s_cal.phase = phase;
    s_cal.direction = first;
    s_cal.crossings_left = crossings;
    s_cal.width_us = CAL_SEARCH_US;
    s_cal.misses = 0;
}

void motor_calibration_start(void)
{
    stop_motor(kMotor1);
    motor_sensor_progress_t sensor = motor_controller_progress();
    uint64_t now = time_us_64();
    s_cal.gap_count = sensor.gaps;
    s_cal.observed_edges = sensor.edges;
    s_cal.deadline = now + CAL_TIMEOUT_US;
    s_cal.settle_until = now + MOTOR_SETTLE_US;
    s_cal.evaluating_pulse = false;
    s_cal.succeeded = false;
    s_cal.pulses[0] = s_cal.pulses[1] = 0;
    // First find A clockwise, then make two round trips, ending clockwise.
    begin_alignment(kAlignStart, kMotorDirectionForward, 5);
}

bool motor_calibration_active(void)
{
    return s_cal.phase != kCalIdle;
}

bool motor_calibration_succeeded(void)
{
    return s_cal.succeeded;
}

motor_calibration_t motor_calibration_get(void)
{
    return s_factors;
}

static bool measuring(void)
{
    return s_cal.phase == kMeasureCw || s_cal.phase == kMeasureCcw;
}

// Evaluate the entire pulse including coast. False means the reference was lost.
static bool evaluate_pulse(uint32_t edges)
{
    if (measuring()) {
        ++s_cal.pulses[s_cal.direction];
        s_cal.leg_edges += edges;
        if (s_cal.leg_edges > CAL_EDGES_PER_LEG) {
            return false;
        }
        if (s_cal.leg_edges == CAL_EDGES_PER_LEG) {
            if (s_cal.phase == kMeasureCw) {
                // Recross E in reverse, then rock once and finish in reverse.
                begin_alignment(kAlignTurn, kMotorDirectionReverse, 3);
            } else {
                begin_alignment(kAlignPark, kMotorDirectionForward, 2);
            }
        }
        return true;
    }

    if (edges > 1u) {
        return false;
    }
    if (edges == 0u) {
        if (++s_cal.misses == 4u) {
            if (s_cal.width_us == CAL_MEASURE_US) {
                return false;
            }
            s_cal.width_us *= 2u;
            if (s_cal.width_us > CAL_MEASURE_US) s_cal.width_us = CAL_MEASURE_US;
            s_cal.misses = 0;
        }
        return true;
    }
    if (--s_cal.crossings_left != 0u) {
        s_cal.direction = s_cal.direction == kMotorDirectionForward ?
                          kMotorDirectionReverse : kMotorDirectionForward;
        s_cal.width_us /= 2u;
        if (s_cal.width_us < CAL_MIN_US) s_cal.width_us = CAL_MIN_US;
        s_cal.misses = 0;
    } else if (s_cal.phase == kAlignPark) {
        const float degrees = 720.0 / (MOTOR_SENSOR_HIGHS_PER_WHEEL_A_REV *
                                        MOTOR_WHEEL_A_REVS_PER_WHEEL_B_REV);
        s_factors = (motor_calibration_t){degrees / s_cal.pulses[kMotorDirectionForward],
                                          degrees / s_cal.pulses[kMotorDirectionReverse]};
        s_cal.succeeded = true;
        motor_controller_zero_at_last_edge();
        s_cal.phase = kCalIdle;
    } else {
        s_cal.phase = s_cal.phase == kAlignStart ? kMeasureCw : kMeasureCcw;
        s_cal.leg_edges = 0;
        s_cal.width_us = CAL_MEASURE_US;
    }
    return true;
}

static void calibration_process(void)
{
    motor_sensor_progress_t sensor = motor_controller_progress();
    uint64_t now = time_us_64();
    if (now >= s_cal.deadline || sensor.gaps != s_cal.gap_count) {
        stop_motor(kMotor1);
        s_cal.phase = kCalIdle;
        return;
    }
    if (sensor.edges != s_cal.observed_edges) {
        s_cal.observed_edges = sensor.edges;
        if (s_cal.settle_until < now + MOTOR_SETTLE_US) {
            s_cal.settle_until = now + MOTOR_SETTLE_US;
        }
        if (!measuring() && motor_pulse_active(kMotor1)) {
            stop_motor(kMotor1);
        }
    }
    if (motor_pulse_active(kMotor1) || now < s_cal.settle_until || !sensor.caught_up) {
        return;
    }
    if (s_cal.evaluating_pulse && !evaluate_pulse(sensor.edges - s_cal.pulse_start_edges)) {
        // Drive is already off and settled. Keep the last successful pair.
        s_cal.phase = kCalIdle;
        return;
    }
    if (motor_calibration_active()) {
        s_cal.pulse_start_edges = sensor.edges;
        s_cal.evaluating_pulse = true;
        pulse_motor(kMotor1, s_cal.direction, MOTOR_PWM_WRAP, s_cal.width_us);
        s_cal.settle_until = s_motors[kMotor1].pulse_end_us + MOTOR_SETTLE_US;
    }
}
