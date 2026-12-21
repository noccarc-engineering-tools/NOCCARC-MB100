/* SWD transaction thread. Command writes outrank variable reads.
 * The caller supplies the memory transfer. This file does not sleep to pace. */
#ifndef SWD_TXN_H
#define SWD_TXN_H

#include <stdint.h>

#ifdef _WIN32
#define SWD_TXN_API __declspec(dllexport)
#else
#define SWD_TXN_API
#endif

typedef struct swd_txn swd_txn;

/* Return 0 on success. buf is size bytes. */
typedef int (*swd_io_fn)(void *user, uint32_t addr, uint8_t *buf, uint32_t size);

SWD_TXN_API swd_txn *swd_txn_open(swd_io_fn read_fn, swd_io_fn write_fn, void *user);
SWD_TXN_API void swd_txn_close(swd_txn *txn);

/* Block until the transfer finishes. 0 = ok. */
SWD_TXN_API int swd_txn_write(swd_txn *txn, uint32_t addr, const uint8_t *data, uint32_t size);
/* Up to 8 steps, repeats included. Returns at once. The worker sends each before the next variable. */
SWD_TXN_API int swd_txn_post_auto(swd_txn *txn, uint32_t addr, const uint8_t *data, uint32_t size);
SWD_TXN_API int swd_txn_read(swd_txn *txn, uint32_t addr, uint8_t *data, uint32_t size);
SWD_TXN_API int swd_txn_read_many(
    swd_txn *txn,
    const uint32_t *addrs,
    const uint32_t *sizes,
    uint32_t count,
    uint8_t *dst,
    uint32_t dst_cap);

SWD_TXN_API void swd_txn_stats(
    swd_txn *txn,
    uint32_t *writes,
    uint32_t *reads,
    uint32_t *queued_writes,
    uint32_t *queued_reads,
    uint32_t *read_fails);

#endif
