/* No robotics API. Compile with -O0 -fno-omit-frame-pointer -fno-inline. */
#include <signal.h>
#include <stdlib.h>
#include <string.h>

typedef struct { double time; } data_slot;
static int model, distinct_model;
static data_slot temporary, main_slot;
static const char *scenario;
#define MARK __attribute__((noinline, used))
MARK void k06_compile_begin(void) { __asm__ volatile(""); }
MARK void k06_compile_end(void) { __asm__ volatile(""); }
MARK void fixture_new(data_slot **out, int *m) { (void)m; *out = &temporary; }
MARK void fixture_delete(data_slot *d) { (void)d; __asm__ volatile(""); }
MARK void fixture_advance(int *m, data_slot *d) { (void)m; d->time += .002; }
MARK void fixture_step(int *m, data_slot *d) {
    if (!strcmp(scenario, "crash")) raise(SIGABRT);
    fixture_advance(m,d);
}
MARK void fixed_caller(int *m, data_slot *d) { fixture_step(m,d); }
MARK void wrong_caller(int *m, data_slot *d) { fixture_step(m,d); }
int main(int argc, char **argv) {
    if (argc != 2) return 3;
    scenario = argv[1];
    data_slot *d = NULL;
    k06_compile_begin();
    fixture_new(&d,&model);
    if (!strcmp(scenario,"raw_integrator")) fixture_advance(&model,d);
    else if (!strcmp(scenario,"wrong_caller")) wrong_caller(&model,d);
    else if (!strcmp(scenario,"wrong_model")) fixed_caller(&distinct_model,d);
    else if (!strcmp(scenario,"main")) fixed_caller(&model,&main_slot);
    else if (!strcmp(scenario,"formal")) { k06_compile_end(); fixed_caller(&model,d); }
    else if (!strcmp(scenario,"reuse")) { fixture_delete(d); fixed_caller(&model,d); }
    else if (strcmp(scenario,"quiet")) {
        fixed_caller(&model,d);
        if (!strcmp(scenario,"twice")) fixed_caller(&model,d);
    }
    fixture_delete(d);
    k06_compile_end();
    return 0;
}
