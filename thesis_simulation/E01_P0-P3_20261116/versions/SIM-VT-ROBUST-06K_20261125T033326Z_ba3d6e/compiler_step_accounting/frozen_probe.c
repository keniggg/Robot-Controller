/* Fixed no-model probe. Does not link a model loader or call any MuJoCo API. */
#include <dlfcn.h>
#ifndef FROZEN_LIBRARY
#error Absolute frozen SDK path required
#endif
int main(void) {
    void *h = dlopen(FROZEN_LIBRARY, RTLD_NOW | RTLD_LOCAL);
    if (!h) return 3;
    /* Keep module loaded until process exit. */
    return 0;
}
