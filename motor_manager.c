#include "motor_manager.h"
#include "log_manager.h"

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

void motor_manager_process(void)
{
    for (int index = 0; index < kMotorCount; index++) {
        if (s_motors[index].state == kMotorStateInPulse &&
            time_us_64() >= s_motors[index].pulse_end_us) {
            stop_motor((eMotorId)index);
        }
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
