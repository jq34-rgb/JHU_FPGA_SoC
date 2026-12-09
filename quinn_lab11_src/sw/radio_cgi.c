/*==============================================================================
 * File:        radio_cgi.c
 * Author:      Colin Quinn
 * Course:      EN.525.742 - System-on-a-Chip FPGA Design Laboratory
 * Target:      Digilent Zybo Z7-20 (BusyBox httpd CGI binary)
 * Assignment:  Lab 11 - Web Control Interface (C CGI Backend)
 *
 * Build on Zybo:
 *   gcc -O2 -Wall -Wextra -o /home/student/web/cgi-bin/radio_cgi radio_cgi.c -lm
 *   chmod +x /home/student/web/cgi-bin/radio_cgi
 *============================================================================*/

#define _DEFAULT_SOURCE

#include <arpa/inet.h>
#include <ctype.h>
#include <errno.h>
#include <fcntl.h>
#include <linux/i2c-dev.h>
#include <math.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/types.h>
#include <unistd.h>

#define SIMPLE_FIFO_BASE    0x43C00000UL
#define FULL_RADIO_BASE     0x43C10000UL
#define MAP_SIZE            4096UL

// full_radio_0 register indices
#define RADIO_ADC_PINC_IDX  0U  // 0x00
#define RADIO_TUNER_IDX     1U  // 0x04
#define RADIO_CTRL_IDX      2U  // 0x08: Bit 0=DDS Reset, Bit 1=Stream Enable
#define RADIO_TIMER_IDX     3U  // 0x0C

// simple_fifo_0 register indices
#define FIFO_COUNT_IDX      1U  // 0x04
#define FIFO_CTRL_IDX       2U  // 0x08: Bit 0=Flush/Reset
#define FIFO_STATUS_IDX     3U  // 0x0C: Bit 0=Empty, Bit 1=Full

// DDS constants: 125 MHz clock, 27-bit phase width
#define DDS_CLK_HZ          125000000.0
#define DDS_PHASE_SCALE     134217728.0

// SSM2603 codec constants
#define SSM2603_I2C_DEV     "/dev/i2c-0"
#define SSM2603_ADDR        0x1A

// Runtime paths
#define BITSTREAM_PATH      "/home/student/web/cgi-bin/design_1_wrapper.bit.bin"
#define STREAMER_BIN        "/home/student/stream_udp_data"
#define PID_FILE            "/tmp/stream_udp_data.pid"
#define IP_FILE             "/tmp/stream_udp_ip.txt"

static uint32_t freq_to_pinc(double freq_hz) {
    if (freq_hz < 0.0) {
        freq_hz = 0.0;
    } else if (freq_hz > (DDS_CLK_HZ / 2.0)) {
        freq_hz = DDS_CLK_HZ / 2.0;
    }
    return (uint32_t)llround((freq_hz * DDS_PHASE_SCALE) / DDS_CLK_HZ);
}

static double pinc_to_freq(uint32_t pinc) {
    return ((double)pinc * DDS_CLK_HZ) / DDS_PHASE_SCALE;
}

static int hex_val(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

static void url_decode(const char *src, char *dst, size_t dst_sz) {
    size_t di = 0;
    for (size_t si = 0; src[si] != '\0' && di + 1 < dst_sz; si++) {
        if (src[si] == '+') {
            dst[di++] = ' ';
        } else if (src[si] == '%' && src[si + 1] && src[si + 2]) {
            int hi = hex_val(src[si + 1]);
            int lo = hex_val(src[si + 2]);
            if (hi >= 0 && lo >= 0) {
                dst[di++] = (char)((hi << 4) | lo);
                si += 2;
            }
        } else {
            dst[di++] = src[si];
        }
    }
    dst[di] = '\0';
}

static int get_param(const char *query, const char *key, char *out, size_t out_sz) {
    size_t key_len = strlen(key);
    const char *p = query;

    while (*p != '\0') {
        const char *amp = strchr(p, '&');
        size_t pair_len = amp ? (size_t)(amp - p) : strlen(p);

        if (pair_len > key_len && strncmp(p, key, key_len) == 0 && p[key_len] == '=') {
            size_t val_len = pair_len - key_len - 1;
            char raw[256];
            if (val_len >= sizeof(raw)) {
                val_len = sizeof(raw) - 1;
            }
            memcpy(raw, p + key_len + 1, val_len);
            raw[val_len] = '\0';
            url_decode(raw, out, out_sz);
            return 1;
        }

        if (!amp) break;
        p = amp + 1;
    }
    out[0] = '\0';
    return 0;
}

static int ssm2603_write_reg(int i2c_fd, uint8_t reg, uint16_t val9) {
    uint8_t buf[2];
    buf[0] = (uint8_t)((reg << 1) | ((val9 >> 8) & 0x01U));
    buf[1] = (uint8_t)(val9 & 0xFFU);
    return (write(i2c_fd, buf, 2) == 2) ? 0 : -1;
}

static int init_ssm2603(void) {
    int fd = open(SSM2603_I2C_DEV, O_RDWR | O_CLOEXEC);
    if (fd < 0) return -1;

    if (ioctl(fd, I2C_SLAVE, SSM2603_ADDR) < 0) {
        if (errno != EBUSY || ioctl(fd, I2C_SLAVE_FORCE, SSM2603_ADDR) < 0) {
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
    return rc;
}

static int is_streamer_running(pid_t *out_pid) {
    FILE *f = fopen(PID_FILE, "r");
    if (!f) return 0;

    long pid_val = 0;
    int ok = (fscanf(f, "%ld", &pid_val) == 1);
    fclose(f);

    if (!ok || pid_val <= 1) return 0;
    if (kill((pid_t)pid_val, 0) == 0) {
        if (out_pid) *out_pid = (pid_t)pid_val;
        return 1;
    }
    return 0;
}

static void stop_streamer(void) {
    pid_t pid = 0;
    if (is_streamer_running(&pid)) {
        kill(pid, SIGTERM);
        usleep(100000);
        if (kill(pid, 0) == 0) {
            kill(pid, SIGKILL);
        }
    }
    unlink(PID_FILE);
}

static int start_streamer(const char *dest_ip) {
    struct in_addr addr;
    if (inet_pton(AF_INET, dest_ip, &addr) != 1) {
        return -1;
    }

    stop_streamer();

    pid_t pid = fork();
    if (pid < 0) {
        return -2;
    }

    if (pid == 0) {
        // Detach from httpd - CGI stdout closes immediately
        setsid();
        int devnull = open("/dev/null", O_RDWR);
        if (devnull >= 0) {
            dup2(devnull, STDIN_FILENO);
            dup2(devnull, STDOUT_FILENO);
            dup2(devnull, STDERR_FILENO);
            if (devnull > STDERR_FILENO) close(devnull);
        }
        execl(STREAMER_BIN, "stream_udp_data", dest_ip, (char *)NULL);
        _exit(127);
    }

    FILE *fp = fopen(PID_FILE, "w");
    if (fp) {
        fprintf(fp, "%ld\n", (long)pid);
        fclose(fp);
    }

    FILE *fi = fopen(IP_FILE, "w");
    if (fi) {
        fprintf(fi, "%s\n", dest_ip);
        fclose(fi);
    }

    return 0;
}

static void read_saved_ip(char *buf, size_t sz) {
    buf[0] = '\0';
    FILE *f = fopen(IP_FILE, "r");
    if (f) {
        if (fgets(buf, (int)sz, f)) {
            buf[strcspn(buf, "\r\n")] = '\0';
        }
        fclose(f);
    }
}

int main(void) {
    char query[4096];
    query[0] = '\0';

    const char *method = getenv("REQUEST_METHOD");
    if (method && strcmp(method, "POST") == 0) {
        const char *cl_str = getenv("CONTENT_LENGTH");
        long cl = cl_str ? strtol(cl_str, NULL, 10) : 0;
        if (cl > 0) {
            if (cl >= (long)sizeof(query)) cl = (long)sizeof(query) - 1;
            size_t n = fread(query, 1, (size_t)cl, stdin);
            query[n] = '\0';
        }
    } else {
        const char *qs = getenv("QUERY_STRING");
        if (qs) {
            snprintf(query, sizeof(query), "%s", qs);
        }
    }

    char action[32], adc_str[64], tuner_str[64], ip_str[64], stream_str[16];
    get_param(query, "action", action, sizeof(action));
    get_param(query, "adc_freq", adc_str, sizeof(adc_str));
    get_param(query, "tuner_freq", tuner_str, sizeof(tuner_str));
    get_param(query, "dest_ip", ip_str, sizeof(ip_str));
    get_param(query, "stream", stream_str, sizeof(stream_str));

    char msg[512] = "Status refreshed.";
    int is_error = 0;

    // Reload FPGA bitstream BEFORE mapping /dev/mem
    if (strcmp(action, "setup") == 0) {
        stop_streamer();
        int rc = system("PATH=/sbin:/usr/sbin:/bin:/usr/bin fpgautil -b "
                        BITSTREAM_PATH " >/dev/null 2>&1");
        usleep(100000);
        int codec_rc = init_ssm2603();
        if (rc != 0) {
            snprintf(msg, sizeof(msg), "Error: fpgautil failed (rc=%d).", rc);
            is_error = 1;
        } else if (codec_rc != 0) {
            snprintf(msg, sizeof(msg),
                     "Bitstream loaded, but SSM2603 codec init failed.");
            is_error = 1;
        } else {
            snprintf(msg, sizeof(msg),
                     "FPGA loaded, SSM2603 initialized, defaults set (1001 kHz / 1000 kHz).");
        }
    }

    int mem_fd = open("/dev/mem", O_RDWR | O_SYNC | O_CLOEXEC);
    if (mem_fd < 0) {
        printf("Content-Type: text/html\r\n\r\n");
        printf("<html><body><h3>Error: cannot open /dev/mem (%s)</h3></body></html>\n",
               strerror(errno));
        return EXIT_FAILURE;
    }

    volatile uint32_t *radio = (volatile uint32_t *)mmap(
        NULL, MAP_SIZE, PROT_READ | PROT_WRITE, MAP_SHARED, mem_fd,
        (off_t)FULL_RADIO_BASE);
    volatile uint32_t *fifo = (volatile uint32_t *)mmap(
        NULL, MAP_SIZE, PROT_READ | PROT_WRITE, MAP_SHARED, mem_fd,
        (off_t)SIMPLE_FIFO_BASE);

    if (radio == MAP_FAILED || fifo == MAP_FAILED) {
        printf("Content-Type: text/html\r\n\r\n");
        printf("<html><body><h3>Error: mmap failed.</h3></body></html>\n");
        if (radio != MAP_FAILED) munmap((void *)radio, MAP_SIZE);
        if (fifo != MAP_FAILED)  munmap((void *)fifo, MAP_SIZE);
        close(mem_fd);
        return EXIT_FAILURE;
    }

    if (strcmp(action, "setup") == 0 && !is_error) {
        radio[RADIO_ADC_PINC_IDX] = freq_to_pinc(1001000.0);
        radio[RADIO_TUNER_IDX]    = freq_to_pinc(1000000.0);
        fifo[FIFO_CTRL_IDX] = 1U;
        usleep(50);
        fifo[FIFO_CTRL_IDX] = 0U;
        radio[RADIO_CTRL_IDX] = 0x00000002U;
    } else if (strcmp(action, "stop") == 0) {
        stop_streamer();
        radio[RADIO_CTRL_IDX] &= ~0x2U;
        snprintf(msg, sizeof(msg),
                 "UDP streaming stopped and hardware stream gate disabled (Bit 1 = 0).");
    } else if (strcmp(action, "apply") == 0) {
        if (adc_str[0] != '\0') {
            radio[RADIO_ADC_PINC_IDX] = freq_to_pinc(strtod(adc_str, NULL));
        }
        if (tuner_str[0] != '\0') {
            radio[RADIO_TUNER_IDX] = freq_to_pinc(strtod(tuner_str, NULL));
        }

        int enable_stream =
            (strcmp(stream_str, "1") == 0 || strcmp(stream_str, "on") == 0);

        if (enable_stream) {
            if (ip_str[0] == '\0') {
                read_saved_ip(ip_str, sizeof(ip_str));
            }
            fifo[FIFO_CTRL_IDX] = 1U;
            usleep(50);
            fifo[FIFO_CTRL_IDX] = 0U;
            uint32_t ctrl = radio[RADIO_CTRL_IDX];
            ctrl &= ~0x1U;  // Release DDS reset
            ctrl |= 0x2U;   // Enable m_axis_tvalid
            radio[RADIO_CTRL_IDX] = ctrl;

            if (ip_str[0] != '\0') {
                int sr = start_streamer(ip_str);
                if (sr == 0) {
                    snprintf(msg, sizeof(msg),
                             "Updated radio and started UDP stream to %s:25344.",
                             ip_str);
                } else {
                    snprintf(msg, sizeof(msg),
                             "Updated radio, but invalid destination IP '%s'.",
                             ip_str);
                    is_error = 1;
                }
            } else {
                snprintf(msg, sizeof(msg),
                         "Updated radio and enabled hardware stream (enter a Destination IP to send UDP).");
            }
        } else {
            stop_streamer();
            radio[RADIO_CTRL_IDX] &= ~0x2U;
            snprintf(msg, sizeof(msg),
                     "Updated frequencies; UDP streaming disabled (Bit 1 = 0).");
        }
    }

    // Read live hardware telemetry
    uint32_t adc_pinc   = radio[RADIO_ADC_PINC_IDX];
    uint32_t tuner_pinc = radio[RADIO_TUNER_IDX];
    uint32_t ctrl       = radio[RADIO_CTRL_IDX];
    uint32_t count      = fifo[FIFO_COUNT_IDX];
    uint32_t status     = fifo[FIFO_STATUS_IDX];

    pid_t spid = 0;
    int running = is_streamer_running(&spid);
    char saved_ip[64];
    read_saved_ip(saved_ip, sizeof(saved_ip));

    munmap((void *)radio, MAP_SIZE);
    munmap((void *)fifo, MAP_SIZE);
    close(mem_fd);

    // Render HTML status response
    printf("Content-Type: text/html\r\n\r\n");
    printf("<!DOCTYPE html><html><head><meta charset='utf-8'><style>"
           "body{font-family:sans-serif;font-size:14px;margin:10px;color:#222;}"
           ".msg{padding:8px 10px;border-radius:4px;margin-bottom:10px;"
           "background:%s;border-left:4px solid %s;}"
           "table{border-collapse:collapse;width:100%%;}"
           "th,td{border:1px solid #ccc;padding:6px 8px;text-align:left;}"
           "th{background:#f0f4f8;width:38%%;}"
           "code{font-family:monospace;}"
           "</style></head><body>\n",
           is_error ? "#fdecea" : "#eef6ee",
           is_error ? "#c62828" : "#2e7d32");

    printf("<div class='msg'>%s</div>\n", msg);
    printf("<table>\n");
    printf("<tr><th>Fake ADC Frequency</th><td>%.2f Hz (<code>0x%08X</code>)</td></tr>\n",
           pinc_to_freq(adc_pinc), adc_pinc);
    printf("<tr><th>Tuner LO Frequency</th><td>%.2f Hz (<code>0x%08X</code>)</td></tr>\n",
           pinc_to_freq(tuner_pinc), tuner_pinc);
    printf("<tr><th>Baseband Offset (ADC - Tuner)</th><td>%.2f Hz</td></tr>\n",
           pinc_to_freq(adc_pinc) - pinc_to_freq(tuner_pinc));
    printf("<tr><th>RADIO_CTRL (0x43C10008)</th><td><code>0x%08X</code> (reset=%u, stream_en=%u)</td></tr>\n",
           ctrl, ctrl & 1U, (ctrl >> 1) & 1U);
    printf("<tr><th>FIFO_COUNT / STATUS (0x43C00004)</th><td>%u words (<code>0x%08X</code>) | empty=%u, full=%u</td></tr>\n",
           count, count, status & 1U, (status >> 1) & 1U);
    if (running) {
        printf("<tr><th>UDP Streamer</th><td><strong>RUNNING</strong> (PID %ld &rarr; <code>%s:25344</code>)</td></tr>\n",
               (long)spid, saved_ip[0] ? saved_ip : "unknown");
    } else {
        printf("<tr><th>UDP Streamer</th><td>STOPPED</td></tr>\n");
    }
    printf("</table></body></html>\n");
    return EXIT_SUCCESS;
}
