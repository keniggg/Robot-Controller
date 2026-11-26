#include <unistd.h>
// Even reaching this constructor would be a test failure.
__attribute__((constructor)) static void canary(void) { _exit(89); }
int fixture_marker(void) { return 1; }
