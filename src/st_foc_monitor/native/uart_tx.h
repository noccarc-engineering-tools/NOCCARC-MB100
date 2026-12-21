/* UART command write. Header, a short gap, then the payload.
 * The gap lets the chip's 1 ms tick arm the DMA. The caller writes the bytes. */
#ifndef UART_TX_H
#define UART_TX_H

#include <stdint.h>

#ifdef _WIN32
#define UART_TX_API __declspec(dllexport)
#else
#define UART_TX_API
#endif

/* Return 0 on success. */
typedef int (*uart_write_fn)(void *user, const uint8_t *data, uint32_t size);

UART_TX_API int uart_tx_write(
    uart_write_fn write_fn,
    void *user,
    const uint8_t *header,
    uint32_t header_len,
    const uint8_t *payload,
    uint32_t payload_len);

UART_TX_API uint32_t uart_tx_gap_us(void);

#endif
