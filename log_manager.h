#ifndef LOG_MANAGER_H
#define LOG_MANAGER_H

#include <stdint.h>

#define LOG_MANAGER_CAPACITY 400u

typedef enum {
    kLogEnd = 0,
    kLogEdgeUp = 1,
    kLogEdgeDown = 2,
    kLogMotorSet = 3,
} eLogEvent;

typedef struct {
    uint64_t time_us;
    uint8_t event;
    uint8_t motor;
    uint8_t direction;
    uint16_t applied_speed;
} log_entry_t;

void log_manager_append(log_entry_t entry);
void log_manager_take_snapshot(void);
uint16_t log_manager_read_snapshot(uint16_t offset, uint16_t capacity,
                                   const log_entry_t **entries);

#endif
