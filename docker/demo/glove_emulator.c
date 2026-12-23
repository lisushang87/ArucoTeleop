/* Host-side emulator of the glove UART protocol (STM32/src/USER/main.c).
 *
 * It reuses the firmware's own framing/CRC code (USER/glove_protocol.h) and
 * the 22-channel SAMPLE22 layout of acquire(), but replaces the STM32
 * peripherals with a pseudo-terminal and a simulated board clock:
 *   board_us = host_monotonic_us * (1 + DRIFT_PPM * 1e-6) + OFFSET_US.
 * ADC channel k is a sine of the board time at its own acquisition instant,
 * value = 2048 + 1000 * sin(2*pi*SIGNAL_HZ*t + k*0.25 + phase), so that an
 * offline checker can recompute the ground truth at any host time.
 *
 * Usage: glove_emulator <seconds> <link-path> [phase-rad]
 * Creates a pty, symlinks <link-path> to its slave side, streams 100 Hz
 * frames and answers type-2 sync requests with type-3 responses. */
#define _XOPEN_SOURCE 700
#define _DEFAULT_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>
#include "glove_protocol.h"

#define CHANNELS 22
#define FRAME 128
#define RATE_HZ 100
#define DRIFT_PPM 40.0
#define OFFSET_US 123456789.0
#define SIGNAL_HZ 1.0
#define MUX_SETTLE_US 1000u
#define CONVERSION_US 60u

static double host_s(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec + ts.tv_nsec * 1e-9;
}
static double board_us_exact(double host) {
    return host * 1e6 * (1.0 + DRIFT_PPM * 1e-6) + OFFSET_US;
}
static uint32_t board_us_at(double host) {
    return (uint32_t)(uint64_t)board_us_exact(host); /* 32-bit wrap as on TIM2 */
}
static double phase;
static uint16_t adc_value(double board_us, unsigned channel) {
    const double pi = 3.14159265358979323846;
    double v = 2048.0 + 1000.0 * sin(2.0 * pi * SIGNAL_HZ * board_us * 1e-6 + channel * 0.25 + phase);
    return (uint16_t)lround(v);
}
static int write_all(int fd, const uint8_t *p, size_t n) {
    while (n) {
        ssize_t w = write(fd, p, n);
        if (w < 0) { if (errno == EINTR || errno == EAGAIN) continue; return -1; }
        p += w; n -= (size_t)w;
    }
    return 0;
}
/* Channel order and acquisition offsets follow acquire(): mux step i samples
 * PA0 (channel i, i<6), PB0 (channel 6+i) and PB1 (channel 14+i). */
static void sample_frame(uint8_t *p, uint32_t session, uint32_t seq, double host_start) {
    double board_start = board_us_exact(host_start);
    uint32_t start = (uint32_t)(uint64_t)board_start, t = 0;
    unsigned i, bank;
    memset(p, 0, FRAME);
    put32(p + 4, 0x48415054u); put32(p + 8, 0x494c494eu); put32(p + 12, 0x4b000001u);
    put32(p + 16, session); put32(p + 20, seq); put32(p + 24, start);
    for (i = 0; i < 8; ++i) {
        t += MUX_SETTLE_US;
        for (bank = 0; bank < 3; ++bank) {
            unsigned index;
            if (bank == 0) { if (i >= 6) continue; index = i; }
            else index = 6 + (bank - 1) * 8 + i;
            t += CONVERSION_US;
            put16(p + 32 + 2 * index, (uint16_t)(t - CONVERSION_US / 2));
            put16(p + 32 + 2 * CHANNELS + 2 * index,
                  adc_value(board_start + t - CONVERSION_US / 2.0, index));
        }
    }
    put32(p + 28, start + t);
    seal_frame_size(p, 4, FRAME);
}

int main(int argc, char **argv) {
    double duration, begin, next;
    uint8_t rx[64], frame[FRAME];
    unsigned rx_count = 0;
    uint32_t session = 0, seq = 0, sync_replies = 0, bad_requests = 0;
    int master;
    struct termios tio;
    if (argc != 3 && argc != 4) {
        fprintf(stderr, "usage: %s <seconds> <link-path> [phase-rad]\n", argv[0]);
        return 2;
    }
    duration = atof(argv[1]);
    phase = argc == 4 ? atof(argv[3]) : 0.0;
    master = posix_openpt(O_RDWR | O_NOCTTY);
    if (master < 0 || grantpt(master) || unlockpt(master)) { perror("pty"); return 1; }
    tcgetattr(master, &tio); cfmakeraw(&tio); tcsetattr(master, TCSANOW, &tio);
    fcntl(master, F_SETFL, fcntl(master, F_GETFL) | O_NONBLOCK);
    unlink(argv[2]);
    if (symlink(ptsname(master), argv[2])) { perror("symlink"); return 1; }
    printf("[emulator] pty %s -> %s, %d Hz, %d channels, drift %+.0f ppm\n",
           argv[2], ptsname(master), RATE_HZ, CHANNELS, DRIFT_PPM);
    fflush(stdout);
    begin = next = host_s();
    while (host_s() - begin < duration) {
        uint8_t byte;
        ssize_t r;
        while ((r = read(master, &byte, 1)) == 1) {
            if (!rx_count && byte != 0xaa) continue;
            if (rx_count == 1 && byte != 0x55) { rx_count = byte == 0xaa; continue; }
            rx[rx_count++] = byte;
            if (rx_count == 64) {
                uint32_t t2 = board_us_at(host_s());
                rx_count = 0;
                if (rx[2] == 1 && rx[3] == 2 &&
                    glove_crc(rx + 2, 60) == ((uint16_t)rx[62] | ((uint16_t)rx[63] << 8))) {
                    uint8_t tx[64];
                    if (session != get32(rx + 4)) { session = get32(rx + 4); seq = 0; }
                    memset(tx, 0, sizeof tx);
                    put32(tx + 4, 0x48415054u); put32(tx + 8, 0x494c494eu); put32(tx + 12, 0x4b000001u);
                    put32(tx + 16, session); put32(tx + 20, get32(rx + 8)); put32(tx + 24, t2);
                    put32(tx + 28, board_us_at(host_s()));
                    seal_frame(tx, 3);
                    if (write_all(master, tx, sizeof tx) == 0) ++sync_replies;
                } else ++bad_requests;
            }
        }
        if (host_s() >= next) {
            if (session) {
                sample_frame(frame, session, ++seq, next);
                if (write_all(master, frame, FRAME) != 0 && errno != EIO) { perror("write"); break; }
            }
            next += 1.0 / RATE_HZ;
        }
        usleep(200);
    }
    printf("[emulator] sent %u sample frames, %u sync replies, %u bad requests\n",
           seq, sync_replies, bad_requests);
    unlink(argv[2]);
    close(master);
    return 0;
}
