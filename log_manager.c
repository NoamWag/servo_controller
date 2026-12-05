#include "log_manager.h"

#include <string.h>

static log_entry_t s_log[LOG_MANAGER_CAPACITY];
static log_entry_t s_snapshot[LOG_MANAGER_CAPACITY];
static uint16_t s_next;
static uint16_t s_count;
static uint16_t s_snapshot_count;

void log_manager_append(log_entry_t entry)
{
    s_log[s_next] = entry;
    s_next = (s_next + 1u) % LOG_MANAGER_CAPACITY;
    if (s_count < LOG_MANAGER_CAPACITY) {
        ++s_count;
    }
}

void log_manager_take_snapshot(void)
{
    uint16_t oldest = (s_next + LOG_MANAGER_CAPACITY - s_count) % LOG_MANAGER_CAPACITY;
    uint16_t first_span = LOG_MANAGER_CAPACITY - oldest;
    if (first_span > s_count) {
        first_span = s_count;
    }
    memcpy(s_snapshot, &s_log[oldest], first_span * sizeof(s_log[0]));
    memcpy(&s_snapshot[first_span], s_log, (s_count - first_span) * sizeof(s_log[0]));
    s_snapshot_count = s_count;

    // DMA delivers complete sample words a little after the samples were taken.
    // Merge late edge records into timestamp order while preserving ties.
    for (uint16_t i = 1; i < s_snapshot_count; ++i) {
        log_entry_t entry = s_snapshot[i];
        uint16_t position = i;
        while (position > 0u && s_snapshot[position - 1u].time_us > entry.time_us) {
            s_snapshot[position] = s_snapshot[position - 1u];
            --position;
        }
        s_snapshot[position] = entry;
    }
}

uint16_t log_manager_read_snapshot(uint16_t offset, uint16_t capacity,
                                   const log_entry_t **entries)
{
    if (offset >= s_snapshot_count) {
        *entries = NULL;
        return 0;
    }

    *entries = &s_snapshot[offset];
    uint16_t available = s_snapshot_count - offset;
    return available < capacity ? available : capacity;
}
