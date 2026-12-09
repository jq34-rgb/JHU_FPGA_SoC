/*==============================================================================
 * File:        radio_ctrl.c
 * Author:      Colin Quinn
 * Course:      EN.525.742 - System-on-a-Chip FPGA Design Laboratory
 * Institution: Johns Hopkins University - Whiting School of Engineering
 * Target:      Digilent Zybo Z7-20 (ARM Cortex-A9 / Embedded Linux)
 * Assignment:  Lab 11 - Radio Peripheral & SSM2603 Codec Control Utility
 *
 * Peripheral Base Addresses (matching design_1_wrapper.bit.bin):
 *   simple_fifo_0 : 0x43C00000
 *   full_radio_0  : 0x43C10000
 *   SSM2603 Codec : /dev/i2c-0 @ 0x1A
 *
 * Build:
 *   gcc -O2 -Wall -Wextra -o radio_ctrl radio_ctrl.c -lm
 *
 * Usage:
 *   ./radio_ctrl init                  # Init SSM2603 + 1001 kHz ADC / 1000 kHz Tuner + stream ON
 *   ./radio_ctrl codec                 # Init SSM2603 audio codec only
 *   ./radio_ctrl adc <freq_hz>         # Set Fake ADC frequency (Hz)
 *   ./radio_ctrl tune <freq_hz>        # Set Tuner LO frequency (Hz)
 *   ./radio_ctrl stream <0|1>          # Disable (0) or Enable (1) m_axis_tvalid (Bit 1)
 *   ./radio_ctrl reset <0|1>           # Release (0) or Assert (1) DDS reset (Bit 0)
 *   ./radio_ctrl status                # Print all radio & FIFO registers
 *============================================================================*/

#define _DEFAULT_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <linux/i2c-dev.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>

#define SIMPLE_FIFO_BASE    0x43C00000UL
#define FULL_RADIO_BASE     0x43C10000UL
#define MAP_SIZE            4096UL

// full_radio_0 register indices
#define RADIO_ADC_PINC_IDX  0U              // 0x00
#define RADIO_TUNER_IDX     1U              // 0X04
#define RADIO_CTRL_IDX      2U              // 0X08 - DDS Reset = 0, Stream = 1
#define RADIO_TIMER_IDX     3U              // 0X0C

// simple_fifo_0 register indices
#define FIFO_COUNT_IDX      1U              // 0x04
#define FIFO_CTRL_IDX       2U              // 0x08 - Flush/Reset = 0
#define FIFO_STATUS_IDX     3U              // 0x0c - Empty = 0, Full = 1

// DDS Parameters - 125 MHz clock & 27-bit phase accumulator
#define DDS_CLK_HZ          125000000.0     // 125 MHz Clock
#define DDS_PHASE_SCALE     134217728.0     // 2^27

// SSM2603 I2C parameters
#define SSM2603_I2C_DEV     "/dev/i2c-0"
#define SSM2603_ADDR        0x1A

static uint32_t freq_to_pinc(double freq_hz) {
    if(freq_hz < 0.0) {
        freq_hz = 0.0;
    }
    else if (freq_hz > (DDS_CLK_HZ / 2.0)) {
        freq_hz = DDS_CLK_HZ / 2.0;
    }
    return (uint32_t)llround((freq_hz * DDS_PHASE_SCALE) / DDS_CLK_HZ);
}

static double pinc_to_freq (uint32_t pinc) {
    return ((double)pinc * DDS_CLK_HZ) / DDS_PHASE_SCALE;
}

static int ssm2603_write_reg(int i2c_fd, uint8_t reg, uint16_t val9) {
    uint8_t buf[2];
    buf[0] = (uint8_t)((reg << 1) | ((val9 >> 8) & 0x01U));
    buf[1] = (uint8_t)(val9 & 0xFFU);
    if(write(i2c_fd, buf, 2) != 2){
        perror("I2C write (SSM2603)");
        return -1;
    }
    return 0;
}

static int init_ssm2603(void) {
    int fd = open(SSM2603_I2C_DEV, O_RDWR);
    if(fd < 0) {
        perror("open(/dev/i2c-0)");
        return -1;
    }

    if(ioctl(fd, I2C_SLAVE, SSM2603_ADDR) < 0) {
        if(errno == EBUSY) {
            if(ioctl(fd, I2C_SLAVE_FORCE, SSM2603_ADDR) < 0) {
                perror("ioctl(I2C_SLAVE_FORCE)");
                close(fd);
                return -1;
            }   
        }
        else {
            perror("ioctl(I2C_SLAVE)");
            close(fd);
            return -1;
        }
    }
    // ADI safe power-up sequence: keep OUTPD=1 until R9 active & VMID settled
    int rc = 0;
    rc |= ssm2603_write_reg(fd, 0x0F, 0x000);   // R15: Software Reset
    usleep(10000);                              // Wait 10 ms for startup
    rc |= ssm2603_write_reg(fd, 0x06, 0x077);   // R06: Power up VMID+DAC; keep OUTPD=1, OSCPD=1
    rc |= ssm2603_write_reg(fd, 0x00, 0x017);   // R00: Left Line In default
    rc |= ssm2603_write_reg(fd, 0x01, 0x017);   // R01: Right Line In default
    rc |= ssm2603_write_reg(fd, 0x02, 0x06F);   // R02: Left Headphone Volume (-10 dB)
    rc |= ssm2603_write_reg(fd, 0x03, 0x06F);   // R03: Right Headphone Volume (-10 dB)
    rc |= ssm2603_write_reg(fd, 0x04, 0x010);   // R04: Analog Path (DACSEL=1)
    rc |= ssm2603_write_reg(fd, 0x05, 0x000);   // R05: Digital Path (unmute DAC)
    rc |= ssm2603_write_reg(fd, 0x07, 0x002);   // R07: Digital I/F (I2S, 16-bit, slave)
    rc |= ssm2603_write_reg(fd, 0x08, 0x000);   // R08: Sampling (Normal 256fs = 48 kHz)
    usleep(100000);                             // Wait 100 ms for VMID cap to settle
    rc |= ssm2603_write_reg(fd, 0x09, 0x001);   // R09: Activate Digital Core
    rc |= ssm2603_write_reg(fd, 0x06, 0x067);   // R06: Clear OUTPD -> Enable Headphone Out

    close(fd);
    if(rc == 0) {
        printf("SSM2603 codec initialized on %s (0x%02X)\n", SSM2603_I2C_DEV, SSM2603_ADDR);
    }
    return rc;
}

static volatile uint32_t *map_region(int mem_fd, unsigned long base_addr) {
    void *ptr = mmap(NULL, MAP_SIZE, PROT_READ | PROT_WRITE, MAP_SHARED, mem_fd, (off_t)base_addr);
    if(ptr == MAP_FAILED) {
        perror("mmap");
        return NULL;
    }
    return (volatile uint32_t *)ptr;
}

static void print_usage(const char *prog) {
    fprintf(stderr, "Usage:\n"
                    " %s init \n"
                    " %s codec \n"
                    " %s adc <freq_hz>\n"
                    " %s tune <freq_hz>\n"
                    " %s stream <0|1>\n"
                    " %s reset  <0|1>\n"
                    " %s status\n",
                    prog, prog, prog, prog, prog, prog, prog);
}

int main(int argc, char *argv[]) {
    if(argc < 2){
        print_usage(argv[0]);
        return EXIT_FAILURE;
    }
    
    const char *cmd = argv[1];

    if(strcmp(cmd, "codec") == 0) {
        return (init_ssm2603() == 0) ? EXIT_SUCCESS : EXIT_FAILURE;
    }

    int mem_fd = open("/dev/mem", O_RDWR | O_SYNC);
    if(mem_fd < 0) {
        perror("open(/dev/mem)");
        return EXIT_FAILURE;
    }

    volatile uint32_t *radio = map_region(mem_fd, FULL_RADIO_BASE);
    volatile uint32_t *fifo  = map_region(mem_fd, SIMPLE_FIFO_BASE);

    if(!radio || !fifo) {
        if(radio) munmap((void *)radio, MAP_SIZE);
        if(fifo) munmap((void *)fifo, MAP_SIZE);
        close(mem_fd);
        return EXIT_FAILURE;
    }

    int ret = EXIT_SUCCESS;

    if(strcmp(cmd, "init") == 0) {
        if(init_ssm2603() != 0) {
            ret = EXIT_FAILURE;
        }
        
        // DEFAULT TEST TONE: 1001 kHz ADC mixed with 1000 kHZ LO = +1 kHz tone
        radio[RADIO_ADC_PINC_IDX] = freq_to_pinc(1001000.0);
        radio[RADIO_TUNER_IDX]    = freq_to_pinc(1000000.0);

        // Flush FIFO, then release reset (bit 0 = 0) and enable stream (bit 1 = 1)
        fifo[FIFO_CTRL_IDX] = 1U;
        usleep(50);
        fifo[FIFO_CTRL_IDX] = 0U;
        radio[RADIO_CTRL_IDX] = 0x00000002U;

        printf("Radio initialized: ADC = 1001 kHz, Tuner = 1000 kHz, Stream = ON \n");
    } else if(strcmp(cmd, "adc") == 0 && argc >=3) {
        double f = strtod(argv[2], NULL);
        uint32_t pinc = freq_to_pinc(f);
        radio[RADIO_ADC_PINC_IDX] = pinc;
        printf("FAKE_ADC_PINC = 0x%08X (%.2f Hz)\n", pinc, pinc_to_freq(pinc));
    } else if (strcmp(cmd, "tune") == 0 && argc >= 3) {
        double f = strtod(argv[2], NULL);
        uint32_t pinc = freq_to_pinc(f);
        radio[RADIO_TUNER_IDX] = pinc;
        printf("TUNER_PINC    = 0x%08X (%.2f Hz)\n", pinc, pinc_to_freq(pinc));
    } else if (strcmp(cmd, "stream") == 0 && argc >= 3) {
        int en = atoi(argv[2]) ? 1 : 0;
        uint32_t ctrl = radio[RADIO_CTRL_IDX];
        if (en) {
            fifo[FIFO_CTRL_IDX] = 1U;
            usleep(50);
            fifo[FIFO_CTRL_IDX] = 0U;
            ctrl |= 0x2U;
        } else {
            ctrl &= ~0x2U;
        }
        radio[RADIO_CTRL_IDX] = ctrl;
        printf("Stream %s (RADIO_CTRL = 0x%08X)\n", en ? "ENABLED" : "DISABLED",
               radio[RADIO_CTRL_IDX]);
    } else if (strcmp(cmd, "reset") == 0 && argc >= 3) {
        int rst = atoi(argv[2]) ? 1 : 0;
        uint32_t ctrl = radio[RADIO_CTRL_IDX];
        if (rst) {
            ctrl |= 0x1U;
        } else {
            ctrl &= ~0x1U;
        }
        radio[RADIO_CTRL_IDX] = ctrl;
        printf("DDS Reset %s (RADIO_CTRL = 0x%08X)\n", rst ? "ASSERTED" : "RELEASED",
               radio[RADIO_CTRL_IDX]);
    } else if (strcmp(cmd, "status") == 0) {
        uint32_t adc_pinc   = radio[RADIO_ADC_PINC_IDX];
        uint32_t tuner_pinc = radio[RADIO_TUNER_IDX];
        uint32_t ctrl       = radio[RADIO_CTRL_IDX];
        uint32_t timer      = radio[RADIO_TIMER_IDX];
        uint32_t count      = fifo[FIFO_COUNT_IDX];
        uint32_t status     = fifo[FIFO_STATUS_IDX];

        printf("full_radio_0 @ 0x%08lX:\n", FULL_RADIO_BASE);
        printf("  FAKE_ADC_PINC = 0x%08X (%.2f Hz)\n", adc_pinc, pinc_to_freq(adc_pinc));
        printf("  TUNER_PINC    = 0x%08X (%.2f Hz)\n", tuner_pinc, pinc_to_freq(tuner_pinc));
        printf("  RADIO_CTRL    = 0x%08X (reset=%u, stream_en=%u)\n",
               ctrl, ctrl & 1U, (ctrl >> 1) & 1U);
        printf("  TIMER_COUNTER = 0x%08X\n", timer);
        printf("simple_fifo_0 @ 0x%08lX:\n", SIMPLE_FIFO_BASE);
        printf("  FIFO_COUNT    = %u (0x%08X)\n", count, count);
        printf("  FIFO_STATUS   = 0x%08X (empty=%u, full=%u)\n",
               status, status & 1U, (status >> 1) & 1U);
    } else {
        print_usage(argv[0]);
        ret = EXIT_FAILURE;
    }

    munmap((void *)radio, MAP_SIZE);
    munmap((void *)fifo, MAP_SIZE);
    close(mem_fd);
    return ret;
}