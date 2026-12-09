/*==============================================================================
 * File:        fifo_test.c
 * Author:      Colin Quinn
 * Course:      EN.525.742 - System-on-a-Chip FPGA Design Laboratory
 * Institution: Johns Hopkins University - Whiting School of Engineering
 * Target:      Digilent Zybo Z7-20 (ARM Cortex-A9 / Embedded Linux)
 * Date:        December 1, 2026
 * Assignment:  Lab 11 - Milestone 2: Radio + Custom FIFO Peripheral
 *
 * Description:
 *   Maps the custom simple_fifo AXI-Lite peripheral into Linux userspace via
 *   /dev/mem, flushes stale pre-buffered words, and reads 480,000 32-bit
 *   complex radio samples by polling FIFO_COUNT_REG (offset 0x04) and draining
 *   FIFO_DATA_REG (offset 0x00). At the decimated radio sample rate of
 *   125 MHz / 2560 (48,828.125 Hz), reading 480,000 words takes ~9.83 seconds.
 *
 * Register Map (simple_fifo_v1.0 @ 0x43C10000):
 *   0x00 : FIFO_DATA_REG   (RO) - Pop next 32-bit sample word {Q[15:0], I[15:0]}
 *   0x04 : FIFO_COUNT_REG  (RO) - Current unread 32-bit word count (0..4096)
 *   0x08 : FIFO_CTRL_REG   (RW) - Bit 0: software FIFO flush/reset (1 = clear)
 *   0x0C : FIFO_STATUS_REG (RO) - Bit 0: empty, Bit 1: full
 *
 * Build:
 *   gcc -O2 -Wall -Wextra -o fifo_test fifo_test.c
 *
 * Usage:
 *   ./fifo_test [fifo_base_hex]
 *   Example: ./fifo_test
 *            ./fifo_test 0x43C10000
 *============================================================================*/

#define _DEFAULT_SOURCE

#include <fcntl.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>

#define DEFAULT_FIFO_BASE   0x43C00000UL
#define MAP_SIZE            4096UL
#define MAP_MASK            (MAP_SIZE - 1UL)

#define FIFO_DATA_IDX       0U  /* Offset 0x00 */
#define FIFO_COUNT_IDX      1U  /* Offset 0x04 */
#define FIFO_CTRL_IDX       2U  /* Offset 0x08 */
#define FIFO_STATUS_IDX     3U  /* Offset 0x0C */

#define TARGET_SAMPLES      480000UL

int main(int argc, char *argv[]) {
    unsigned long base_addr = DEFAULT_FIFO_BASE;
    if (argc >= 2) {
        base_addr = strtoul(argv[1], NULL, 0);
    }

    int fd = open("/dev/mem", O_RDWR | O_SYNC);
    if (fd < 0) {
        perror("open(/dev/mem)");
        return EXIT_FAILURE;
    }

    void *map_base = mmap(NULL, MAP_SIZE, PROT_READ | PROT_WRITE, MAP_SHARED,
                          fd, (off_t)(base_addr & ~MAP_MASK));
    if (map_base == MAP_FAILED) {
        perror("mmap");
        close(fd);
        return EXIT_FAILURE;
    }

    volatile uint32_t *fifo =
        (volatile uint32_t *)((uint8_t *)map_base + (base_addr & MAP_MASK));

    /* Flush stale words buffered before the timed read begins */
    fifo[FIFO_CTRL_IDX] = 1U;
    usleep(50);
    fifo[FIFO_CTRL_IDX] = 0U;
    usleep(50);

    printf("hello I am going to read 10 seconds worth of data now...\n");
    fflush(stdout);

    struct timespec t_start, t_end;
    clock_gettime(CLOCK_MONOTONIC, &t_start);

    unsigned long total_read = 0UL;
    volatile uint32_t discarded_word = 0U;

    while (total_read < TARGET_SAMPLES) {
        uint32_t avail = fifo[FIFO_COUNT_IDX];
        if (avail > 0U) {
            unsigned long remaining = TARGET_SAMPLES - total_read;
            uint32_t to_read = (avail > remaining) ? (uint32_t)remaining : avail;

            for (uint32_t i = 0U; i < to_read; i++) {
                discarded_word = fifo[FIFO_DATA_IDX];
            }
            total_read += to_read;
        } else {
            /* Brief yield (~5 samples at 48.8 kHz) to avoid 100% CPU spin */
            usleep(100);
        }
    }

    clock_gettime(CLOCK_MONOTONIC, &t_end);
    double elapsed = (double)(t_end.tv_sec - t_start.tv_sec) +
                     (double)(t_end.tv_nsec - t_start.tv_nsec) * 1e-9;

    printf("Finished!\n");
    printf("Read %lu samples in %.3f seconds (%.1f samples/sec, last=0x%08X)\n",
           total_read, elapsed, (double)total_read / elapsed,
           (unsigned int)discarded_word);

    munmap(map_base, MAP_SIZE);
    close(fd);
    return EXIT_SUCCESS;
}