/* One worker. Writes are commands and run before the next variable read.
 * Windows: Win32 threads/events (swd_txn_pace.dll).
 * Linux:   pthreads (swd_txn_pace.so). Same queue logic on both. */
#ifndef _WIN32
#define _POSIX_C_SOURCE 200809L
#endif

#include "swd_txn.h"

#include <stdlib.h>
#include <string.h>

#ifdef _WIN32
#include <windows.h>

typedef CRITICAL_SECTION swd_lock;
typedef HANDLE swd_evt;
typedef HANDLE swd_thread;

static void lock_init(swd_lock *lock) { InitializeCriticalSection(lock); }
static void lock_enter(swd_lock *lock) { EnterCriticalSection(lock); }
static void lock_leave(swd_lock *lock) { LeaveCriticalSection(lock); }
static void lock_free(swd_lock *lock) { DeleteCriticalSection(lock); }

/* Auto-reset, initially clear. */
static swd_evt evt_new(void) { return CreateEventA(NULL, 0, 0, NULL); }
static void evt_set(swd_evt evt) { SetEvent(evt); }
static void evt_wait(swd_evt evt) { WaitForSingleObject(evt, INFINITE); }
static void evt_free(swd_evt evt) { CloseHandle(evt); }

#else
#include <pthread.h>

typedef pthread_mutex_t swd_lock;

/* Auto-reset event: one waiter, cleared when the wait returns. */
typedef struct swd_evt_s {
    pthread_mutex_t m;
    pthread_cond_t c;
    int set;
} *swd_evt;

typedef pthread_t swd_thread;

static void lock_init(swd_lock *lock) { pthread_mutex_init(lock, NULL); }
static void lock_enter(swd_lock *lock) { pthread_mutex_lock(lock); }
static void lock_leave(swd_lock *lock) { pthread_mutex_unlock(lock); }
static void lock_free(swd_lock *lock) { pthread_mutex_destroy(lock); }

static swd_evt evt_new(void) {
    swd_evt evt = (swd_evt)calloc(1, sizeof(*evt));
    if (!evt) {
        return NULL;
    }
    if (pthread_mutex_init(&evt->m, NULL) != 0) {
        free(evt);
        return NULL;
    }
    if (pthread_cond_init(&evt->c, NULL) != 0) {
        pthread_mutex_destroy(&evt->m);
        free(evt);
        return NULL;
    }
    return evt;
}

static void evt_set(swd_evt evt) {
    pthread_mutex_lock(&evt->m);
    evt->set = 1;
    pthread_cond_signal(&evt->c);
    pthread_mutex_unlock(&evt->m);
}

static void evt_wait(swd_evt evt) {
    pthread_mutex_lock(&evt->m);
    while (!evt->set) {
        pthread_cond_wait(&evt->c, &evt->m);
    }
    evt->set = 0;
    pthread_mutex_unlock(&evt->m);
}

static void evt_free(swd_evt evt) {
    pthread_cond_destroy(&evt->c);
    pthread_mutex_destroy(&evt->m);
    free(evt);
}
#endif

#define SWD_KIND_WRITE 1
#define SWD_KIND_READ 2
#define SWD_KIND_MANY 3
#define SWD_MAX_MANY 64
#define SWD_MAX_BYTES 256
#define SWD_AUTO_FIFO 8

typedef struct swd_auto_step {
    uint32_t addr;
    uint32_t size;
    uint8_t buf[SWD_MAX_BYTES];
} swd_auto_step;

typedef struct swd_job {
    int kind;
    uint32_t addr;
    uint32_t size;
    uint8_t *buf;
    const uint8_t *src;
    const uint32_t *addrs;
    const uint32_t *sizes;
    uint32_t count;
    int status;
    swd_evt done;
    struct swd_job *next;
} swd_job;

struct swd_txn {
    swd_io_fn read_fn;
    swd_io_fn write_fn;
    void *user;
    swd_lock cs;
    swd_evt wake;
    swd_job *wq;
    swd_job *rq;
    swd_job *wtail;
    swd_job *rtail;
    swd_thread thread;
    int has_thread;
    int stop;
    int opened;
    uint32_t n_write;
    uint32_t n_read;
    uint32_t n_fail;
    uint32_t q_write;
    uint32_t q_read;
    swd_auto_step auto_q[SWD_AUTO_FIFO];
    uint32_t auto_head;
    uint32_t auto_tail;
    uint32_t auto_count;
};

static void job_push(swd_job **head, swd_job **tail, swd_job *job, uint32_t *count) {
    job->next = NULL;
    if (*tail) {
        (*tail)->next = job;
    } else {
        *head = job;
    }
    *tail = job;
    *count += 1;
}

static swd_job *job_pop(swd_job **head, swd_job **tail, uint32_t *count) {
    swd_job *job = *head;
    if (!job) {
        return NULL;
    }
    *head = job->next;
    if (!*head) {
        *tail = NULL;
    }
    job->next = NULL;
    if (*count) {
        *count -= 1;
    }
    return job;
}

static int io_read(swd_txn *txn, uint32_t addr, uint8_t *buf, uint32_t size) {
    /* One try. A second pass used to turn a 2 ms sample into 4 ms. */
    int rc = txn->read_fn(txn->user, addr, buf, size);
    lock_enter(&txn->cs);
    if (rc == 0) {
        txn->n_read += 1;
    } else {
        txn->n_fail += 1;
    }
    lock_leave(&txn->cs);
    return rc;
}

static int io_write(swd_txn *txn, uint32_t addr, uint8_t *buf, uint32_t size) {
    int rc = txn->write_fn(txn->user, addr, buf, size);
    if (rc == 0) {
        lock_enter(&txn->cs);
        txn->n_write += 1;
        lock_leave(&txn->cs);
    }
    return rc;
}

static void finish_job(swd_job *job, int status) {
    job->status = status;
    evt_set(job->done);
}

static void drain_auto(swd_txn *txn) {
    uint8_t buf[SWD_MAX_BYTES];
    swd_auto_step *slot;
    uint32_t addr;
    uint32_t size;
    int rc;
    lock_enter(&txn->cs);
    if (txn->auto_count == 0) {
        lock_leave(&txn->cs);
        return;
    }
    slot = &txn->auto_q[txn->auto_head];
    addr = slot->addr;
    size = slot->size;
    if (size > SWD_MAX_BYTES) {
        size = SWD_MAX_BYTES;
    }
    memcpy(buf, slot->buf, size);
    txn->auto_head = (txn->auto_head + 1u) % SWD_AUTO_FIFO;
    txn->auto_count -= 1u;
    lock_leave(&txn->cs);
    rc = io_write(txn, addr, buf, size);
    (void)rc;
}

static void drain_writes(swd_txn *txn) {
    for (;;) {
        swd_job *job;
        uint8_t stack[SWD_MAX_BYTES];
        uint8_t *buf;
        int rc;
        lock_enter(&txn->cs);
        job = job_pop(&txn->wq, &txn->wtail, &txn->q_write);
        lock_leave(&txn->cs);
        if (!job) {
            return;
        }
        if (job->size > SWD_MAX_BYTES) {
            finish_job(job, 2);
            continue;
        }
        buf = stack;
        if (job->src && job->size) {
            memcpy(buf, job->src, job->size);
        }
        rc = io_write(txn, job->addr, buf, job->size);
        finish_job(job, rc == 0 ? 0 : 1);
    }
}

static void run_job(swd_txn *txn, swd_job *job) {
    uint32_t i;
    uint8_t *cursor;
    if (job->kind == SWD_KIND_WRITE) {
        uint8_t stack[SWD_MAX_BYTES];
        int rc;
        if (job->size > SWD_MAX_BYTES) {
            finish_job(job, 2);
            return;
        }
        if (job->src && job->size) {
            memcpy(stack, job->src, job->size);
        }
        rc = io_write(txn, job->addr, stack, job->size);
        finish_job(job, rc == 0 ? 0 : 1);
        return;
    }
    if (job->kind == SWD_KIND_READ) {
        int rc = io_read(txn, job->addr, job->buf, job->size);
        finish_job(job, rc == 0 ? 0 : 1);
        return;
    }
    cursor = job->buf;
    for (i = 0; i < job->count; i++) {
        int rc;
        drain_writes(txn);
        drain_auto(txn);
        if (job->sizes[i] > SWD_MAX_BYTES) {
            finish_job(job, 2);
            return;
        }
        rc = io_read(txn, job->addrs[i], cursor, job->sizes[i]);
        if (rc != 0) {
            finish_job(job, 1);
            return;
        }
        cursor += job->sizes[i];
    }
    drain_writes(txn);
    drain_auto(txn);
    finish_job(job, 0);
}

static void txn_main(swd_txn *txn) {
    for (;;) {
        swd_job *job;
        lock_enter(&txn->cs);
        if (!txn->stop && !txn->wq && !txn->rq && txn->auto_count == 0) {
            lock_leave(&txn->cs);
            evt_wait(txn->wake);
            continue;
        }
        if (txn->wq) {
            job = job_pop(&txn->wq, &txn->wtail, &txn->q_write);
            lock_leave(&txn->cs);
            run_job(txn, job);
            continue;
        }
        if (txn->auto_count) {
            lock_leave(&txn->cs);
            drain_auto(txn);
            continue;
        }
        if (txn->stop) {
            while (txn->rq) {
                job = job_pop(&txn->rq, &txn->rtail, &txn->q_read);
                lock_leave(&txn->cs);
                finish_job(job, 3);
                lock_enter(&txn->cs);
            }
            lock_leave(&txn->cs);
            return;
        }
        job = job_pop(&txn->rq, &txn->rtail, &txn->q_read);
        lock_leave(&txn->cs);
        if (job) {
            run_job(txn, job);
        }
    }
}

#ifdef _WIN32
static DWORD WINAPI txn_entry(LPVOID arg) {
    txn_main((swd_txn *)arg);
    return 0;
}

static int thread_start(swd_txn *txn) {
    txn->thread = CreateThread(NULL, 0, txn_entry, txn, 0, NULL);
    txn->has_thread = (txn->thread != NULL);
    return txn->has_thread;
}

static void thread_join(swd_txn *txn) {
    WaitForSingleObject(txn->thread, INFINITE);
    CloseHandle(txn->thread);
    txn->thread = NULL;
    txn->has_thread = 0;
}
#else
static void *txn_entry(void *arg) {
    txn_main((swd_txn *)arg);
    return NULL;
}

static int thread_start(swd_txn *txn) {
    txn->has_thread = (pthread_create(&txn->thread, NULL, txn_entry, txn) == 0);
    return txn->has_thread;
}

static void thread_join(swd_txn *txn) {
    pthread_join(txn->thread, NULL);
    txn->has_thread = 0;
}
#endif

static int submit(swd_txn *txn, swd_job *job, int is_write) {
    if (!txn || !txn->opened) {
        return 3;
    }
    job->done = evt_new();
    if (!job->done) {
        return 3;
    }
    job->status = 3;
    job->next = NULL;
    lock_enter(&txn->cs);
    if (txn->stop) {
        lock_leave(&txn->cs);
        evt_free(job->done);
        return 3;
    }
    if (is_write) {
        job_push(&txn->wq, &txn->wtail, job, &txn->q_write);
    } else {
        job_push(&txn->rq, &txn->rtail, job, &txn->q_read);
    }
    evt_set(txn->wake);
    lock_leave(&txn->cs);
    evt_wait(job->done);
    evt_free(job->done);
    job->done = NULL;
    return job->status;
}

SWD_TXN_API swd_txn *swd_txn_open(swd_io_fn read_fn, swd_io_fn write_fn, void *user) {
    swd_txn *txn;
    if (!read_fn || !write_fn) {
        return NULL;
    }
    txn = (swd_txn *)calloc(1, sizeof(*txn));
    if (!txn) {
        return NULL;
    }
    txn->read_fn = read_fn;
    txn->write_fn = write_fn;
    txn->user = user;
    lock_init(&txn->cs);
    txn->wake = evt_new();
    if (!txn->wake) {
        lock_free(&txn->cs);
        free(txn);
        return NULL;
    }
    txn->opened = 1;
    if (!thread_start(txn)) {
        txn->opened = 0;
        evt_free(txn->wake);
        lock_free(&txn->cs);
        free(txn);
        return NULL;
    }
    return txn;
}

SWD_TXN_API void swd_txn_close(swd_txn *txn) {
    swd_job *job;
    if (!txn) {
        return;
    }
    lock_enter(&txn->cs);
    txn->stop = 1;
    evt_set(txn->wake);
    lock_leave(&txn->cs);
    if (txn->has_thread) {
        thread_join(txn);
    }
    lock_enter(&txn->cs);
    while ((job = job_pop(&txn->wq, &txn->wtail, &txn->q_write)) != NULL) {
        finish_job(job, 3);
    }
    while ((job = job_pop(&txn->rq, &txn->rtail, &txn->q_read)) != NULL) {
        finish_job(job, 3);
    }
    txn->opened = 0;
    lock_leave(&txn->cs);
    if (txn->wake) {
        evt_free(txn->wake);
        txn->wake = NULL;
    }
    lock_free(&txn->cs);
}

SWD_TXN_API int swd_txn_post_auto(swd_txn *txn, uint32_t addr, const uint8_t *data, uint32_t size) {
    swd_auto_step *slot;
    if (!txn || !txn->opened) {
        return 3;
    }
    if (size > SWD_MAX_BYTES) {
        return 2;
    }
    lock_enter(&txn->cs);
    if (txn->stop) {
        lock_leave(&txn->cs);
        return 3;
    }
    if (txn->auto_count >= SWD_AUTO_FIFO) {
        txn->auto_head = (txn->auto_head + 1u) % SWD_AUTO_FIFO;
        txn->auto_count -= 1u;
    }
    slot = &txn->auto_q[txn->auto_tail];
    slot->addr = addr;
    slot->size = size;
    if (data && size) {
        memcpy(slot->buf, data, size);
    }
    txn->auto_tail = (txn->auto_tail + 1u) % SWD_AUTO_FIFO;
    txn->auto_count += 1u;
    evt_set(txn->wake);
    lock_leave(&txn->cs);
    return 0;
}

SWD_TXN_API int swd_txn_write(swd_txn *txn, uint32_t addr, const uint8_t *data, uint32_t size) {
    swd_job job;
    memset(&job, 0, sizeof(job));
    job.kind = SWD_KIND_WRITE;
    job.addr = addr;
    job.size = size;
    job.src = data;
    return submit(txn, &job, 1);
}

SWD_TXN_API int swd_txn_read(swd_txn *txn, uint32_t addr, uint8_t *data, uint32_t size) {
    swd_job job;
    memset(&job, 0, sizeof(job));
    job.kind = SWD_KIND_READ;
    job.addr = addr;
    job.size = size;
    job.buf = data;
    return submit(txn, &job, 0);
}

SWD_TXN_API int swd_txn_read_many(
    swd_txn *txn,
    const uint32_t *addrs,
    const uint32_t *sizes,
    uint32_t count,
    uint8_t *dst,
    uint32_t dst_cap) {
    swd_job job;
    uint32_t i;
    uint32_t need = 0;
    if (count == 0 || count > SWD_MAX_MANY) {
        return 2;
    }
    for (i = 0; i < count; i++) {
        need += sizes[i];
    }
    if (need > dst_cap) {
        return 2;
    }
    memset(&job, 0, sizeof(job));
    job.kind = SWD_KIND_MANY;
    job.addrs = addrs;
    job.sizes = sizes;
    job.count = count;
    job.buf = dst;
    return submit(txn, &job, 0);
}

SWD_TXN_API void swd_txn_stats(
    swd_txn *txn,
    uint32_t *writes,
    uint32_t *reads,
    uint32_t *queued_writes,
    uint32_t *queued_reads,
    uint32_t *read_fails) {
    if (!txn) {
        return;
    }
    lock_enter(&txn->cs);
    if (writes) {
        *writes = txn->n_write;
    }
    if (reads) {
        *reads = txn->n_read;
    }
    if (queued_writes) {
        *queued_writes = txn->q_write;
    }
    if (queued_reads) {
        *queued_reads = txn->q_read;
    }
    if (read_fails) {
        *read_fails = txn->n_fail;
    }
    lock_leave(&txn->cs);
}
