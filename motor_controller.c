#include "motor_controller.h"

#include "log_manager.h"
#include "motor_sensor.pio.h"
#include "hardware/clocks.h"
#include "hardware/dma.h"
#include "hardware/gpio.h"
#include "hardware/pio.h"
#include "hardware/sync.h"
#include "pico/stdlib.h"

#define SAMPLE_HZ 5000000u
#define SAMPLES_PER_WORD 32u
#define DMA_RING_BITS 15u
#define DMA_RING_BYTES (1u << DMA_RING_BITS)
#define DMA_RING_WORDS (DMA_RING_BYTES / sizeof(uint32_t))
#define DMA_BLOCK_WORDS (1u << 27)
#define DECODE_BATCH_WORDS 256u

static volatile uint32_t s_samples[DMA_RING_WORDS] __attribute__((aligned(DMA_RING_BYTES)));
static uint s_dma;
static uint32_t s_remaining = DMA_BLOCK_WORDS;
static uint64_t s_written;
static uint64_t s_read;
static uint64_t s_start_us;
static uint32_t s_clock_hz;
static uint32_t s_divider256;
static bool s_previous_level;

static uint64_t sample_time_us(uint64_t sample)
{
    // Split the calculation to keep the multiplication in range during long runs.
    uint64_t clocks256 = (sample + 1u) * s_divider256;
    uint64_t clocks256_per_second = (uint64_t)s_clock_hz * 256u;
    return s_start_us + (clocks256 / clocks256_per_second) * 1000000u
        + (clocks256 % clocks256_per_second) * 1000000u / clocks256_per_second;
}

void motor_controller_init(void)
{
    gpio_init(MOTOR_CONTROLLER_PIN);
    gpio_set_dir(MOTOR_CONTROLLER_PIN, GPIO_IN);
    gpio_disable_pulls(MOTOR_CONTROLLER_PIN);

    PIO pio = pio0;
    uint sm = pio_claim_unused_sm(pio, true);
    uint offset = pio_add_program(pio, &motor_sensor_program);
    pio_sm_config config = motor_sensor_program_get_default_config(offset);
    sm_config_set_in_pins(&config, MOTOR_CONTROLLER_PIN);
    sm_config_set_in_shift(&config, true, true, SAMPLES_PER_WORD);
    sm_config_set_fifo_join(&config, PIO_FIFO_JOIN_RX);
    s_clock_hz = clock_get_hz(clk_sys);
    s_divider256 = ((uint64_t)s_clock_hz * 256u + SAMPLE_HZ / 2u) / SAMPLE_HZ;
    sm_config_set_clkdiv_int_frac8(&config, s_divider256 >> 8u, s_divider256 & 0xffu);
    pio_sm_init(pio, sm, offset, &config);

    s_dma = dma_claim_unused_channel(true);
    dma_channel_config dma_config = dma_channel_get_default_config(s_dma);
    channel_config_set_transfer_data_size(&dma_config, DMA_SIZE_32);
    channel_config_set_read_increment(&dma_config, false);
    channel_config_set_write_increment(&dma_config, true);
    channel_config_set_ring(&dma_config, true, DMA_RING_BITS);
    channel_config_set_dreq(&dma_config, pio_get_dreq(pio, sm, false));
    dma_channel_configure(s_dma, &dma_config, s_samples, &pio->rxf[sm],
                          dma_encode_transfer_count_with_self_trigger(DMA_BLOCK_WORDS), true);

    uint32_t irq_state = save_and_disable_interrupts();
    s_start_us = time_us_64();
    pio_sm_set_enabled(pio, sm, true);
    restore_interrupts(irq_state);
}

void motor_controller_process(void)
{
    uint32_t remaining = dma_channel_hw_addr(s_dma)->transfer_count & (DMA_BLOCK_WORDS - 1u);
    s_written += (s_remaining - remaining) & (DMA_BLOCK_WORDS - 1u);
    s_remaining = remaining;
    if (s_read == s_written) {
        return;
    }
    __dmb();

    // Keep DMA from wrapping into the words being decoded if servicing was delayed.
    bool resync = s_written - s_read > DMA_RING_WORDS / 2u;
    if (resync) {
        s_read = s_written - DMA_RING_WORDS / 2u;
    }

    if (s_read == 0u || resync) {
        // Seed from the first available sample, without inventing an edge.
        s_previous_level = s_samples[s_read & (DMA_RING_WORDS - 1u)] & 1u;
    }

    uint64_t end = s_read + DECODE_BATCH_WORDS;
    if (end > s_written) {
        end = s_written;
    }
    for (; s_read < end; ++s_read) {
        uint32_t samples = s_samples[s_read & (DMA_RING_WORDS - 1u)];
        uint32_t transitions = samples ^ ((samples << 1u) | s_previous_level);
        s_previous_level = samples >> (SAMPLES_PER_WORD - 1u);
        while (transitions != 0u) {
            uint bit = (uint)__builtin_ctz(transitions);
            log_manager_append((log_entry_t){
                .time_us = sample_time_us(s_read * SAMPLES_PER_WORD + bit),
                .event = (samples & (1u << bit)) ? kLogEdgeUp : kLogEdgeDown,
            });
            transitions &= transitions - 1u;
        }
    }
}
