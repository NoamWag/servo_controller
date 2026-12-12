#ifndef COMM_MANAGER_H
#define COMM_MANAGER_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#pragma pack(push, 1)

#define COMM_MSG_SIZE 50
#define COMM_TX_PREFIX_BYTES 2
#define COMM_PAYLOAD_MAX_BYTES (COMM_MSG_SIZE - sizeof(uint16_t))
#define COMM_TX_PAYLOAD_BYTES COMM_PAYLOAD_MAX_BYTES
#define COMM_MOTOR_SENSOR_EVENTS_PER_PAGE 5u

/* Operation codes for communication from PC to DSP */
typedef enum {
    kGetVer          = 0,
    kGetTime         = 1,
    kSetTime         = 257,
    kEcho            = 258,
    kStartMotor      = 259,
    kStopMotor       = 260,
    kGetMotorSensor  = 261,
    kGetMotorSensorConversion = 262,
    kPulseMotor      = 263,
    kCalibrateMotor  = 264,
    kGetMotorCalibration = 265,
    kGetMotorPosition = 266,
} ePcToDspCommOpCodes;

/* Message structure for messages from PC to DSP */
typedef struct {
    uint8_t stub;
} tPcToDspMessageGetVer;

typedef struct {
    uint8_t stub;
} tPcToDspMessageGetTime;

typedef struct {
    uint8_t hr;
    uint8_t min;
    uint8_t secs;
    uint16_t msecs;
} tPcToDspMessageSetTime;

typedef struct {
    char text[COMM_MSG_SIZE - sizeof(uint16_t)];
} tPcToDspMessageEcho;

typedef struct {
    uint8_t motor;
    uint8_t direction;
    uint16_t speed;
} tPcToDspMessageStartMotor;

typedef struct {
    uint8_t motor;
    uint8_t direction;
    uint16_t pwm;
    uint32_t duration_us;
} tPcToDspMessagePulseMotor;

typedef struct {
    uint8_t motor;
} tPcToDspMessageStopMotor;

typedef struct {
    uint8_t page;
} tPcToDspMessageGetMotorSensor;

typedef struct {
    uint16_t op;
    union {
        uint8_t raw[COMM_MSG_SIZE - sizeof(uint16_t)];
        tPcToDspMessageGetVer          msg_get_ver;
        tPcToDspMessageGetTime         msg_get_time;
        tPcToDspMessageSetTime         msg_set_time;
        tPcToDspMessageEcho            msg_echo;
        tPcToDspMessageStartMotor      msg_start_motor;
        tPcToDspMessagePulseMotor      msg_pulse_motor;
        tPcToDspMessageStopMotor       msg_stop_motor;
        tPcToDspMessageGetMotorSensor  msg_get_motor_sensor;
    } payload;
} tPcToDspMessage;

/* Operation codes for messages from DSP to PC */
typedef enum {
    kAck = 0,
    kString = 1,
    kMotorSensor = 2,
    kMotorSensorConversion = 3,
    kMotorCalibration = 4,
    kMotorPosition = 5,
} eDspToPcCommOpCodes;

typedef struct {
    char text[COMM_MSG_SIZE - sizeof(uint16_t)];
} tDspToPcMessageString;

typedef struct {
    uint32_t time_us;
    uint8_t event;
    uint8_t motor;
    uint8_t direction;
    uint16_t applied_speed;
} tCommMotorSensorEvent;

typedef struct {
    tCommMotorSensorEvent events[COMM_MOTOR_SENSOR_EVENTS_PER_PAGE];
} tDspToPcMessageMotorSensor;

typedef struct {
    uint32_t rise_to_rise_pi_numerator;
    uint32_t rise_to_rise_pi_denominator;
    uint64_t duty_cycle_parts_per_trillion;
} tDspToPcMessageMotorSensorConversion;

typedef struct {
    float cw_deg_per_pulse;
    float ccw_deg_per_pulse;
} tDspToPcMessageMotorCalibration;

typedef struct {
    uint16_t op;
    union {
        uint8_t raw[COMM_MSG_SIZE - sizeof(uint16_t)];
        tDspToPcMessageString      msg_string;
        tDspToPcMessageMotorSensor msg_motor_sensor;
        tDspToPcMessageMotorSensorConversion msg_motor_sensor_conversion;
        tDspToPcMessageMotorCalibration msg_motor_calibration;
        float motor_position_deg;
    } payload;
} tDspToPcMessage;

static_assert(COMM_PAYLOAD_MAX_BYTES > 0U, "COMM payload must be positive");
static_assert(sizeof(tPcToDspMessageGetVer) <= COMM_PAYLOAD_MAX_BYTES, "GetVer payload too large");
static_assert(sizeof(tPcToDspMessageGetTime) <= COMM_PAYLOAD_MAX_BYTES, "GetTime payload too large");
static_assert(sizeof(tPcToDspMessageSetTime) <= COMM_PAYLOAD_MAX_BYTES, "SetTime payload too large");
static_assert(sizeof(tPcToDspMessageEcho) <= COMM_PAYLOAD_MAX_BYTES, "Echo payload too large");
static_assert(sizeof(tPcToDspMessageStartMotor) <= COMM_PAYLOAD_MAX_BYTES, "StartMotor payload too large");
static_assert(sizeof(tPcToDspMessageStopMotor) <= COMM_PAYLOAD_MAX_BYTES, "StopMotor payload too large");
static_assert(sizeof(tPcToDspMessageGetMotorSensor) <= COMM_PAYLOAD_MAX_BYTES, "GetMotorSensor payload too large");
static_assert(sizeof(tDspToPcMessageString) <= COMM_PAYLOAD_MAX_BYTES, "String payload too large");
static_assert(sizeof(tDspToPcMessageMotorSensor) <= COMM_PAYLOAD_MAX_BYTES, "MotorSensor payload too large");
static_assert(sizeof(tPcToDspMessageGetMotorSensor) == 1u, "MotorSensor request layout changed");
static_assert(sizeof(tPcToDspMessagePulseMotor) == 8u, "PulseMotor request size changed");
static_assert(offsetof(tPcToDspMessagePulseMotor, pwm) == 2u, "PulseMotor PWM offset changed");
static_assert(offsetof(tPcToDspMessagePulseMotor, duration_us) == 4u, "PulseMotor duration offset changed");
static_assert(sizeof(tCommMotorSensorEvent) == 9u, "MotorSensor event size changed");
static_assert(sizeof(tDspToPcMessageMotorSensorConversion) == 16u, "MotorSensor conversion size changed");
static_assert(sizeof(tDspToPcMessageMotorCalibration) == 8u, "Calibration reply size changed");
static_assert(sizeof(((tDspToPcMessage *)0)->payload.motor_position_deg) == 4u,
              "Motor position must occupy four bytes");
static_assert(offsetof(tDspToPcMessageMotorCalibration, ccw_deg_per_pulse) == 4u,
              "Calibration CCW offset changed");
static_assert(offsetof(tDspToPcMessageMotorSensorConversion, rise_to_rise_pi_denominator) == 4u,
              "MotorSensor conversion denominator offset changed");
static_assert(offsetof(tDspToPcMessageMotorSensorConversion, duty_cycle_parts_per_trillion) == 8u,
              "MotorSensor duty cycle offset changed");
static_assert(offsetof(tCommMotorSensorEvent, applied_speed) == 7u, "MotorSensor PWM offset changed");
static_assert(sizeof(((tPcToDspMessage *)0)->payload) == 48u, "RX payload size changed");
static_assert(sizeof(((tDspToPcMessage *)0)->payload) == 48u, "TX payload size changed");
static_assert(offsetof(tPcToDspMessage, payload) == 2u, "RX payload offset changed");
static_assert(offsetof(tDspToPcMessage, payload) == 2u, "TX payload offset changed");
static_assert(sizeof(tPcToDspMessage) == 50u, "RX frame size changed");
static_assert(sizeof(tDspToPcMessage) == 50u, "TX frame size changed");

void comm_manager_init(void);
void comm_manager_process(void);
void comm_manager_on_rx(uint8_t ch);

#pragma pack(pop)

#endif
