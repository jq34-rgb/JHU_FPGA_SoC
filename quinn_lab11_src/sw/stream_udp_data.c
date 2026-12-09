/*==============================================================================
 * File:        stream_udp_data.c
 * Author:      Colin Quinn
 * Course:      EN.525.742 - System-on-a-Chip FPGA Design Laboratory
 * Institution: Johns Hopkins University - Whiting School of Engineering
 * Board:       Digilent Zybo Z7-20 (ARM Cortex-A9 / Embedded Linux)
 * Assignment:  Lab 11 - Continuous Linux SDR UDP Streamer
 *
 * Description:
 *   Maps simple_fifo_0 (default 0x43C00000) via /dev/mem and continuously
 *   drains 256-sample complex I/Q blocks ({Q[15:0], I[15:0]}) into 1028-byte
 *   UDP packets (4-byte LE sequence counter + 1024-byte payload) sent to
 *   UDP port 25344 (~190.73 packets/sec at 48,828.125 Hz).
 *
 * Build:
 *   gcc -O2 -Wall -Wextra -o stream_udp_data stream_udp_data.c
 *
 * Usage:
 *   ./stream_udp_data <dest_ip> [dest_port] [fifo_base_hex]
 *   Example: ./stream_udp_data 192.168.68.50
 *            ./stream_udp_data 192.168.68.50 25344 0x43C00000
 *============================================================================*/

#define _DEFAULT_SOURCE

#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <unistd.h>

#define DEFAULT_FIFO_BASE   0x43C00000UL
#define DEFAULT_UDP_PORT    25344
#define MAP_SIZE            4096UL
#define MAP_MASK            (MAP_SIZE - 1UL)
#define FIFO_DATA_IDX       0U                  // Offset 0x00: Pop 32-bit {Q16, I16}
#define FIFO_COUNT_IDX      1U                  // Offset 0x04: Unread word count
#define FIFO_CTRL_IDX       2U                  // Offset 0x08: Bit 0 = flush/reset
#define FIFO_STATUS_IDX     3U                  // Offset 0x0C: Bit 0 = empty, Bit 1 = full
#define SAMPLES_PER_PACKET  256U

typedef struct __attribute__((packed)) {
    uint32_t counter;
    uint32_t samples[SAMPLES_PER_PACKET];
} sdr_udp_packet_t;

_Static_assert(sizeof(sdr_udp_packet_t) == 1028,
               "UDP SDR packet must be exactly 1028 bytes");

static volatile sig_atomic_t g_running = 1;

static void handle_signal(int sig) {
    (void)sig;
    g_running = 0;
}

int main(int argc, char *argv[]) {
    if (argc < 2) {
        fprintf(stderr, "Usage: %s <dest_ip> [dest_port] [fifo_base_hex]\n",
                argv[0]);
        return EXIT_FAILURE;
    }

    const char *dest_ip = argv[1];
    int dest_port = (argc >= 3) ? atoi(argv[2]) : DEFAULT_UDP_PORT;
    unsigned long base_addr =
        (argc >= 4) ? strtoul(argv[3], NULL, 0) : DEFAULT_FIFO_BASE;

    if (dest_port <= 0 || dest_port > 65535) {
        fprintf(stderr, "Error: invalid UDP port %d\n", dest_port);
        return EXIT_FAILURE;
    }

    /* Install clean shutdown handlers for Ctrl+C and kill/SIGTERM */
    struct sigaction sa;
    memset(&sa, 0, sizeof(sa));
    sa.sa_handler = handle_signal;
    sigaction(SIGINT, &sa, NULL);
    sigaction(SIGTERM, &sa, NULL);

    /* Configure UDP socket */
    int sock = socket(AF_INET, SOCK_DGRAM, 0);
    if (sock < 0) {
        perror("socket");
        return EXIT_FAILURE;
    }

    struct sockaddr_in dest_addr;
    memset(&dest_addr, 0, sizeof(dest_addr));
    dest_addr.sin_family = AF_INET;
    dest_addr.sin_port = htons((uint16_t)dest_port);
    if (inet_pton(AF_INET, dest_ip, &dest_addr.sin_addr) != 1) {
        fprintf(stderr, "Error: invalid destination IPv4 address '%s'\n",
                dest_ip);
        close(sock);
        return EXIT_FAILURE;
    }

    /* Map simple_fifo_0 into userspace */
    int mem_fd = open("/dev/mem", O_RDWR | O_SYNC);
    if (mem_fd < 0) {
        perror("open(/dev/mem)");
        close(sock);
        return EXIT_FAILURE;
    }

    void *map_base = mmap(NULL, MAP_SIZE, PROT_READ | PROT_WRITE, MAP_SHARED,
                          mem_fd, (off_t)(base_addr & ~MAP_MASK));
    if (map_base == MAP_FAILED) {
        perror("mmap");
        close(mem_fd);
        close(sock);
        return EXIT_FAILURE;
    }

    volatile uint32_t *fifo =
        (volatile uint32_t *)((uint8_t *)map_base + (base_addr & MAP_MASK));

    /* Flush stale words before starting the stream */
    fifo[FIFO_CTRL_IDX] = 1U;
    usleep(50);
    fifo[FIFO_CTRL_IDX] = 0U;

    printf("Streaming SDR I/Q from FIFO 0x%08lX -> %s:%d (1028 B/pkt)\n",
           base_addr, dest_ip, dest_port);
    fflush(stdout);

    sdr_udp_packet_t pkt;
    uint32_t seq = 0U;

    while (g_running) {
        uint32_t avail = fifo[FIFO_COUNT_IDX];

        if (avail >= SAMPLES_PER_PACKET) {
            pkt.counter = seq++;
            for (uint32_t i = 0U; i < SAMPLES_PER_PACKET; i++) {
                pkt.samples[i] = fifo[FIFO_DATA_IDX];
            }

            ssize_t sent = sendto(sock, &pkt, sizeof(pkt), 0,
                                  (struct sockaddr *)&dest_addr,
                                  sizeof(dest_addr));
            if (sent < 0) {
                if (errno == EINTR && !g_running) {
                    break;
                }
                perror("sendto");
            }
        } else {
            /* 256 samples take 5.24 ms; 500 us sleep keeps latency and CPU low */
            usleep(500);
        }
    }

    printf("\nStopped streaming after %u packets.\n", seq);

    munmap(map_base, MAP_SIZE);
    close(mem_fd);
    close(sock);
    return EXIT_SUCCESS;
}