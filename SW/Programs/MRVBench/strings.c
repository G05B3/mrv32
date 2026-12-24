/* String length, comparison and search: byte loads in short loops. */
#include "mrv32_bench.h"

#define N BENCH_SIZE(512, 8192)

static char text[N + 1], copy[N + 1];

BENCH_KERNEL int str_length(const char* s) {
    const char* p = s;
    while (*p) p++;
    return p - s;
}

BENCH_KERNEL int str_compare(const char* a, const char* b) {
    while (*a && *a == *b) a++, b++;
    return (uint8_t)*a - (uint8_t)*b;
}

/* Position of the first match, or -1 */
BENCH_KERNEL int str_find(const char* s, const char* word) {
    for (int i = 0; s[i]; i++) {
        int j = 0;
        while (word[j] && s[i + j] == word[j]) j++;
        if (!word[j]) return i;
    }
    return -1;
}

int main(void) {
    /* Only a-d, so that the search has many partial matches; the word itself ends in 'z' */
    for (int i = 0; i < N; i++) text[i] = 'a' + (bench_rand() >> 30);
    const char word[] = "abcaz";
    for (int i = 0; i < 5; i++) text[N - 5 + i] = word[i];
    for (int i = 0; i <= N; i++) copy[i] = text[i];
    copy[N - 1] = 'e';

    bench_start(1);
    int length = str_length(text);
    bench_stop();

    bench_start(2);
    int order = str_compare(text, copy);
    bench_stop();

    bench_start(3);
    int found = str_find(text, word);
    bench_stop();

    return bench_check("strings: length", length, N) |
           bench_check("strings: compare", order, 'z' - 'e') |
           bench_check("strings: find", found, N - 5);
}
