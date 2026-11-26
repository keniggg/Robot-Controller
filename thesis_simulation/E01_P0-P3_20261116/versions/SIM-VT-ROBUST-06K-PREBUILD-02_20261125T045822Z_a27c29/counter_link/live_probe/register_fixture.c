/* SDK-free debugger fixture. Deliberately emits no observation messages. */
#include <stdlib.h>
#include <unistd.h>
#define MARK __attribute__((noinline, used))
typedef struct { double clock; } FixtureData;
static int model;
static char mode;
static FixtureData temporary, unrelated;
FixtureData primary;
MARK void register_tmp(FixtureData **out, const int *m) {
    if (m != &model) _exit(76);
    *out = &temporary;
}
MARK void release_tmp(FixtureData *value) {
    if (value != &temporary) _exit(78);
}
MARK void test_edge(const int *m, FixtureData *value) {
    if (mode == 'c') _exit(79);
    if (m != &model) _exit(83);
    value->clock += 0.002;
}
MARK void phase_begin(void) { __asm__ volatile ("" ::: "memory"); }
MARK void phase_end(void) { __asm__ volatile ("" ::: "memory"); }
MARK void test_caller(void) {
    FixtureData *value = NULL;
    phase_begin();
    register_tmp(&value, &model);
    for (int i = 0; i < (mode == 's' ? 2 : 1); ++i) {
        test_edge(&model, mode == 'u' ? &unrelated : value);
    }
    release_tmp(value);
    phase_end();
}
int main(int argc, char **argv) {
    if (argc != 2) return 88;
    mode = argv[1][0];
    test_caller();
    return 0;
}
