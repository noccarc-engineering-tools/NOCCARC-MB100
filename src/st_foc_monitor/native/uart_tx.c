/* Windows: QueryPerformanceCounter (uart_tx.dll).
 * Linux:   CLOCK_MONOTONIC (uart_tx.so). Both busy-wait the gap. */
#ifndef _WIN32
#define _POSIX_C_SOURCE 200809L
#endif

#include "uart_tx.h"

#ifdef _WIN32
#include <windows.h>
#else
#include <time.h>
#endif

/* One millisecond tick, plus a little room. Not the old 5 ms Python sleep. */
#define UART_GAP_US 2000u

#ifndef _WIN32
static void wait_us(uint32_t us) {
    struct timespec start;
    struct timespec now;
    unsigned long long need_ns;
    unsigned long long elapsed_ns;

    if (us == 0) {
        return;
    }
    need_ns = (unsigned long long)us * 1000ull;
    if (clock_gettime(CLOCK_MONOTONIC, &start) != 0) {
        struct timespec req;
        req.tv_sec = (time_t)(us / 1000000u);
        req.tv_nsec = (long)((us % 1000000u) * 1000u);
        nanosleep(&req, NULL);
        return;
    }
    for (;;) {
        if (clock_gettime(CLOCK_MONOTONIC, &now) != 0) {
            return;
        }
        elapsed_ns = (unsigned long long)(now.tv_sec - start.tv_sec) * 1000000000ull
            + (unsigned long long)now.tv_nsec - (unsigned long long)start.tv_nsec;
        if (elapsed_ns >= need_ns) {
            return;
        }
    }
}
#else
static void wait_us(uint32_t us) {
    LARGE_INTEGER freq;
    LARGE_INTEGER start;
    LARGE_INTEGER now;
    unsigned long long need;
    unsigned long long elapsed;

    if (us == 0) {
        return;
    }
    if (!QueryPerformanceFrequency(&freq) || freq.QuadPart <= 0) {
        Sleep((us + 999u) / 1000u);
        return;
    }
    QueryPerformanceCounter(&start);
    need = (unsigned long long)freq.QuadPart * (unsigned long long)us / 1000000ull;
    if (need == 0) {
        need = 1;
    }
    for (;;) {
        QueryPerformanceCounter(&now);
        if (now.QuadPart < start.QuadPart) {
            return;
        }
        elapsed = (unsigned long long)(now.QuadPart - start.QuadPart);
        if (elapsed >= need) {
            return;
        }
    }
}
#endif

UART_TX_API int uart_tx_write(
    uart_write_fn write_fn,
    void *user,
    const uint8_t *header,
    uint32_t header_len,
    const uint8_t *payload,
    uint32_t payload_len) {
    int rc;

    if (!write_fn || !header || header_len == 0) {
        return 2;
    }
    rc = write_fn(user, header, header_len);
    if (rc != 0) {
        return rc;
    }
    if (payload != 0 && payload_len != 0) {
        wait_us(UART_GAP_US);
        rc = write_fn(user, payload, payload_len);
    }
    return rc;
}

UART_TX_API uint32_t uart_tx_gap_us(void) {
    return UART_GAP_US;
}
