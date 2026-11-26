#include <unistd.h>

/* There is deliberately no robot, simulation library or external device in this fixture.
 * Distinct exit codes identify a resolver or constructor executed by the diagnostic loader. */
static void *early(void) {
    _exit(81);
}
int resolver_canary(void) __attribute__((ifunc("early")));
int (*volatile keep_relocation)(void)=resolver_canary;

__attribute__((constructor)) static void constructor_canary(void) {
    _exit(82);
}
