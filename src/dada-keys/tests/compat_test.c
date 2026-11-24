#include <assert.h>
#include <pthread.h>
#include "../compat.h"
static volatile int32_t count;
static void *increment(void *unused) {
    (void)unused;
    for (unsigned i = 0; i < 10000; i++) {
        int32_t value = __atomic_load_n(&count, __ATOMIC_SEQ_CST);
        while (DadaInterlockedCompareExchange(&count, value + 1, value) != value)
            value = __atomic_load_n(&count, __ATOMIC_SEQ_CST);
    }
    return 0;
}
int main(void) {
    assert(DadaInterlockedExchange(&count, 5) == 0 && count == 5);
    assert(DadaInterlockedCompareExchange(&count, 6, 4) == 5 && count == 5);
    assert(DadaInterlockedCompareExchange(&count, 6, 5) == 5 && count == 6);
    assert(DadaInterlockedDecrement(&count) == 5);
    DadaInterlockedExchange(&count, 0);
    pthread_t first, second;
    assert(pthread_create(&first, 0, increment, 0) == 0);
    assert(pthread_create(&second, 0, increment, 0) == 0);
    assert(pthread_join(first, 0) == 0 && pthread_join(second, 0) == 0);
    assert(count == 20000);
    return 0;
}
