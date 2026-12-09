/*******************************************************************************
// File:        udpsender.c
// Author:      Colin Quinn
// Course:      EN.525.742 - System-on-a-Chip FPGA Design Laboratory
// Institution: Johns Hopkins University - Whiting School of Engineering
// Target:      Digilent Zybo Z7-20 (ARM Cortex-A9 / Embedded Linux)
// Date:        November 28, 2026
// Assignment:  Lab 11 - Milestone 1: UDP Packet Sending
//
// Description:
//   Transmits a configurable number of Lab 11-formatted UDP datagrams to a
//   target IPv4 host over Ethernet using the Linux BSD Socket API. Each
//   1028-byte UDP payload contains:
//     - Bytes 0..3:    32-bit unsigned little-endian frame counter (0, 1, ...)
//     - Bytes 4..1027: 256 complex baseband samples (interleaved 16-bit signed
//                      little-endian I and Q values)
//   Synthetic non-zero I/Q samples are generated at Fs = 125 MHz / 2560
//   (48,828.125 Hz) for verification in Wireshark and collect_data_complex.m.
//
// Build:
//   gcc -O2 -Wall -Wextra -o udpsender udpsender.c -lm
//
// Usage:
//   ./udpsender <dest_ip> <num_packets> [port] [pace_us]
//   Example: ./udpsender 192.168.1.23 10
/******************************************************************************/

#define _DEFAULT_SOURCE

#include <arpa/inet.h>
#include <math.h>
#include <netinet/in.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <unistd.h>

#define DEFAULT_UDP_PORT    25344
#define SAMPLES_PER_PACKET  256
#define SAMPLE_RATE_HZ      (125000000.0 / 2560.0) /* 48,828.125 Hz */
#define TEST_TONE_HZ        1000.0
#define TEST_AMPLITUDE      10000.0
#define PI                  3.14159265358979323846

typedef struct __attribute__((packed)) {
    uint32_t counter;                      /* Bytes 0..3: frame sequence number */
    int16_t  iq[SAMPLES_PER_PACKET * 2];   /* Bytes 4..1027: interleaved I, Q   */
} radio_udp_packet_t;

static void print_usage(const char *prog_name) {
    fprintf(stderr,
            "Usage: %s <dest_ip> <num_packets> [port=%d] [pace_us=0]\n"
            "Example: %s 192.168.1.23 10\n",
            prog_name, DEFAULT_UDP_PORT, prog_name);
}

int main(int argc, char *argv[]) {
    if (argc < 3 || argc > 5) {
        print_usage(argv[0]);
        return EXIT_FAILURE;
    }

    const char *dest_ip = argv[1];
    long num_packets = strtol(argv[2], NULL, 10);
    int port = (argc >= 4) ? atoi(argv[3]) : DEFAULT_UDP_PORT;
    useconds_t pace_us = (argc == 5) ? (useconds_t)strtoul(argv[4], NULL, 10) : 0;

    if (num_packets <= 0 || port <= 0 || port > 65535) {
        fprintf(stderr, "Error: invalid packet count or UDP port.\n");
        return EXIT_FAILURE;
    }

    int sockfd = socket(AF_INET, SOCK_DGRAM, 0);
    if (sockfd < 0) {
        perror("socket");
        return EXIT_FAILURE;
    }

    struct sockaddr_in dest_addr;
    memset(&dest_addr, 0, sizeof(dest_addr));
    dest_addr.sin_family = AF_INET;
    dest_addr.sin_port = htons((uint16_t)port);

    if (inet_pton(AF_INET, dest_ip, &dest_addr.sin_addr) != 1) {
        fprintf(stderr, "Error: invalid IPv4 address '%s'\n", dest_ip);
        close(sockfd);
        return EXIT_FAILURE;
    }

    radio_udp_packet_t pkt;
    uint64_t sample_idx = 0;

    printf("Sending %ld UDP packets (%zu bytes each) to %s:%d...\n",
           num_packets, sizeof(pkt), dest_ip, port);

    for (uint32_t i = 0; i < (uint32_t)num_packets; i++) {
        pkt.counter = i;

        for (int s = 0; s < SAMPLES_PER_PACKET; s++) {
            double phase = 2.0 * PI * TEST_TONE_HZ * ((double)sample_idx / SAMPLE_RATE_HZ);
            pkt.iq[2 * s]     = (int16_t)(TEST_AMPLITUDE * cos(phase)); /* I */
            pkt.iq[2 * s + 1] = (int16_t)(TEST_AMPLITUDE * sin(phase)); /* Q */
            sample_idx++;
        }

        ssize_t sent = sendto(sockfd, &pkt, sizeof(pkt), 0,
                              (struct sockaddr *)&dest_addr, sizeof(dest_addr));
        if (sent != (ssize_t)sizeof(pkt)) {
            perror("sendto");
            close(sockfd);
            return EXIT_FAILURE;
        }

        if (pace_us > 0) {
            usleep(pace_us);
        }
    }

    printf("Done. Sent %ld packets.\n", num_packets);
    close(sockfd);
    return EXIT_SUCCESS;
}