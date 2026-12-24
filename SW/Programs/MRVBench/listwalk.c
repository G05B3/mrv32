/* Walks a linked list in random memory order: every load depends on the previous one. */
#include "mrv32_bench.h"

#define N BENCH_SIZE(128, 4096)
#define PASSES 4

struct node {
    struct node* next;
    uint32_t value;
};

static struct node nodes[N];
static uint16_t order[N];

BENCH_KERNEL uint32_t walk(const struct node* p) {
    uint32_t sum = 0;
    for (; p; p = p->next) sum += p->value;
    return sum;
}

int main(void) {
    /* Random permutation (Fisher-Yates; the slight bias of the masking loop is irrelevant) */
    for (int i = 0; i < N; i++) order[i] = i;
    for (int i = N - 1; i > 0; i--) {
        uint32_t j = bench_rand() & (N - 1);
        while (j > (uint32_t)i) j >>= 1;
        uint16_t t = order[i];
        order[i] = order[j];
        order[j] = t;
    }
    for (int i = 0; i < N; i++) {
        nodes[order[i]].value = i;
        nodes[order[i]].next = i + 1 < N ? &nodes[order[i + 1]] : 0;
    }

    uint32_t sum = 0;
    bench_start(1);
    for (int i = 0; i < PASSES; i++) sum += walk(&nodes[order[0]]);
    bench_stop();

    return bench_check("listwalk", sum, (uint32_t)PASSES * N * (N - 1) / 2);
}
