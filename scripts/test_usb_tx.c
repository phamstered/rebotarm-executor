/* Host only. No HAL, probe or serial device. */
#include <assert.h>
#include <pthread.h>
#include <sched.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "microros_usb_tx.h"

static uint8_t bytes[USB_TX_BUFFER_SIZE], input[USB_TX_BUFFER_SIZE];
static MicrorosUsbTx tx = {.bytes = bytes};
static size_t produced, consumed;

static uint8_t pattern(size_t offset)
{
    return (uint8_t)(offset * 37U + (offset >> 8));
}

/* The ISR, RX reader and TX writer share this exact operation. End each
 * allocation at the span boundary so sanitizers also catch tail overreads. */
static void check_copy(size_t len, size_t from, size_t to)
{
    uint8_t *src = malloc(from + len);
    uint8_t *dst = malloc(to + len);
    assert(src && dst);
    for (size_t i = 0; i < from + len; ++i) src[i] = pattern(i);
    memset(dst, 0xa5, to + len);
    microros_usb_copy(dst + to, src + from, len);
    for (size_t i = 0; i < to; ++i) assert(dst[i] == 0xa5);
    for (size_t i = 0; i < len; ++i) assert(dst[to + i] == pattern(from + i));
    free(src);
    free(dst);
}

static void test_copy_edges(void)
{
    for (size_t from = 1; from <= 8; ++from) {
        for (size_t to = 1; to <= 8; ++to) {
            for (size_t n = 0; n <= USB_TX_CHUNK_SIZE; ++n) check_copy(n, from, to);
            check_copy(8191, from, to);
            check_copy(USB_TX_BUFFER_SIZE - 1U, from, to);
        }
    }
}

static size_t push(size_t count, bool *notify)
{
    for (size_t i = 0; i < count; ++i) input[i] = pattern(produced + i);
    size_t used = microros_tx_push(&tx, input, count, notify);
    if (used) produced += count;
    return used;
}

static void drain(size_t count)
{
    while (count) {
        uint8_t *p;
        size_t n = microros_tx_peek(&tx, &p);
        assert(n && n <= USB_TX_CHUNK_SIZE && p + n <= bytes + sizeof(bytes));
        if (n > count) n = count;
        for (size_t i = 0; i < n; ++i) assert(p[i] == pattern(consumed + i));
        microros_tx_complete(&tx, n);
        consumed += n;
        count -= n;
    }
}

static void test_capacity_and_retry(void)
{
    bool notify;
    uint8_t *p, *again;
    assert(!microros_tx_peek(&tx, &p));
    assert(!microros_tx_push(&tx, NULL, 1, &notify) && !notify);
    assert(!push(0, &notify) && !notify);
    assert(!push(sizeof(bytes), &notify) && !notify);
    assert(push(31, &notify) == 31 && notify);
    assert(microros_tx_peek(&tx, &p) == 31);
    /* No completion on BUSY or timeout. Previously submitted bytes stay put. */
    assert(microros_tx_peek(&tx, &again) == 31 && again == p);
    assert(push(sizeof(bytes) - 32, &notify) == sizeof(bytes) - 1 && !notify);
    assert(!push(1, &notify) && !notify);
    assert(microros_tx_peek(&tx, &again) == 512 && again == p);
    drain(31);
    assert(!push(32, &notify) && !notify);
    assert(push(31, &notify) == sizeof(bytes) - 1 && !notify);
    drain(sizeof(bytes) - 1);
    assert(!microros_tx_peek(&tx, &p));
}

/* Split the producer at the precise race: usbTx finishes its outstanding
 * chunk after the copy, before publication of the next tail. */
static void test_drain_during_copy(void)
{
    bool notify;
    assert(push(42, &notify) == 42 && notify);
    size_t tail = atomic_load(&tx.tail);
    tx.bytes[tail] = pattern(produced++);
    drain(42);
    uint8_t *p;
    assert(!microros_tx_peek(&tx, &p));
    assert(microros_tx_publish(&tx, tail, 1));
    drain(1);
}

static void test_burst(void)
{
    const size_t parts[] = {42,42,42,42,42,42,42,42,8,42,17};
    for (unsigned cycle = 0; cycle < 500; ++cycle) {
        size_t used = 0;
        for (size_t j = 0; j < sizeof(parts) / sizeof(parts[0]); ++j) {
            bool notify;
            used += parts[j];
            assert(push(parts[j], &notify) == used && notify == (j == 0));
            if (!j) {
                uint8_t *p;
                assert(microros_tx_peek(&tx, &p) > 0);
            }
        }
        drain(used);
    }
}

/* Model a binary data semaphore. The producer does not take the lock when
 * data is outstanding. A timed CI job also bounds any missed wakeup. */
static pthread_mutex_t lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t ready = PTHREAD_COND_INITIALIZER;
static bool token;
#define STREAM_BYTES (8U * 1024U * 1024U)

static void *consumer(void *arg)
{
    size_t end = *(size_t *)arg;
    while (consumed < end) {
        uint8_t *data;
        size_t count = microros_tx_peek(&tx, &data);
        if (count) {
            drain(count);
            continue;
        }
        pthread_mutex_lock(&lock);
        while (!token) pthread_cond_wait(&ready, &lock);
        token = false;
        pthread_mutex_unlock(&lock);
    }
    return NULL;
}

static void test_concurrent(void)
{
    pthread_t reader;
    size_t end = produced + STREAM_BYTES;
    assert(!pthread_create(&reader, NULL, consumer, &end));
    while (produced < end) {
        size_t count = 1U + (produced * 13U) % 117U;
        if (count > end - produced) count = end - produced;
        bool notify;
        if (!push(count, &notify)) {
            sched_yield();
        } else if (notify) {
            pthread_mutex_lock(&lock);
            token = true;
            pthread_cond_signal(&ready);
            pthread_mutex_unlock(&lock);
        }
    }
    assert(!pthread_join(reader, NULL));
    assert(consumed == produced);
}

/* Replay (length, depth after enqueue) pairs from a continuous DWT CSV.
 * Only the occupancy schedule is preserved. Use known bytes for validation. */
static void replay(void)
{
    size_t count, depth, writes = 0, signals = 0, peak = 0;
    int result;
    while ((result = scanf("%zu %zu", &count, &depth)) == 2) {
        assert(count && count <= depth && depth < USB_TX_BUFFER_SIZE);
        size_t previous = depth - count;
        if (!writes && previous) continue;
        assert(previous <= produced - consumed);
        drain(produced - consumed - previous);
        bool notify;
        assert(push(count, &notify) == depth);
        assert(notify == (previous == 0));
        ++writes;
        signals += notify;
        if (depth > peak) peak = depth;
    }
    assert(result == EOF && writes);
    drain(produced - consumed);
    printf("writes=%zu notifications=%zu bytes=%zu peak=%zu\n", writes, signals, consumed, peak);
}

int main(int argc, char **argv)
{
    assert(atomic_is_lock_free(&tx.head) && atomic_is_lock_free(&tx.tail));
    if (argc == 2 && strcmp(argv[1], "--replay") == 0) {
        replay();
        return 0;
    }
    assert(argc == 1);
    test_copy_edges();
    test_capacity_and_retry();
    test_drain_during_copy();
    test_burst();
    test_concurrent();
    puts("USB TX burst, wrap, retry, preemption and concurrent byte checks passed");
    return 0;
}
