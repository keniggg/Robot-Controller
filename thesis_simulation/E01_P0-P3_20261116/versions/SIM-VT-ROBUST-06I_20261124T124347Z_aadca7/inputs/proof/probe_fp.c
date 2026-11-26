/* Read the host FP/loader contract without loading MuJoCo or a simulation worker. */
#define _GNU_SOURCE
#include <dlfcn.h>
#include <fenv.h>
#include <float.h>
#include <inttypes.h>
#include <stdint.h>
#include <stdio.h>
#include <xmmintrin.h>
int main(int argc, char **argv) {
    if (argc != 2 || sizeof(double) != 8 || FLT_RADIX != 2 || DBL_MANT_DIG != 53) return 2;
    void *lib = dlopen(argv[1], RTLD_LOCAL | RTLD_NOW);
    if (!lib) return 3;
    const char *names[] = {"sin", "cos"};
    uint64_t offsets[2];
    for (int i = 0; i < 2; ++i) {
        Dl_info info;
        void *symbol = dlsym(lib, names[i]);
        if (!symbol || !dladdr(symbol, &info)) return 4;
        offsets[i] = (uintptr_t)symbol - (uintptr_t)info.dli_fbase;
    }
    unsigned csr = _mm_getcsr();
    printf("{\"sin_offset\":%" PRIu64 ",\"cos_offset\":%" PRIu64 ",\"rounding_mode\":%d,\"mxcsr\":%u,\"mxcsr_control_masked\":%u,\"mantissa_bits\":%d,\"radix\":%d,\"double_bytes\":%zu}\n",
           offsets[0], offsets[1], fegetround(), csr, csr & 0xe040, DBL_MANT_DIG, FLT_RADIX, sizeof(double));
    return fegetround() != FE_TONEAREST || (csr & 0xe040) != 0;
}
