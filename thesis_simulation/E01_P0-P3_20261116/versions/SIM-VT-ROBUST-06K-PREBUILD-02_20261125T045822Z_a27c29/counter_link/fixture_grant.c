/* Separate translation unit for a fixture-only ABI. The parent protocol is test-domain only. */
#define _GNU_SOURCE
#include "probe_wire.h"
#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include <sys/syscall.h>
#include <time.h>
#include <inttypes.h>
#include <execinfo.h>
int issue(const char *event, uintptr_t pc, uintptr_t site, uintptr_t m, uintptr_t d, double sim) {
    struct timespec t;
    if(clock_gettime(CLOCK_MONOTONIC,&t))return 0;
    printf("%s %ld %ld %llu %" PRIuPTR " %" PRIuPTR " %" PRIuPTR " %" PRIuPTR " %.17g",
        event,(long)getpid(),syscall(SYS_gettid),(unsigned long long)t.tv_sec*1000000000ULL+t.tv_nsec,pc,site,m,d,sim);
    void *frames[16]; int n=backtrace(frames,16);
    for(int i=0;i<n;i++) printf(" %" PRIuPTR,(uintptr_t)frames[i]);
    putchar('\n');
    if(fflush(stdout)!=0)return 0;
    char reply[64];
    return fgets(reply,sizeof(reply),stdin) && strcmp(reply,"FIXTURE_ACK\n")==0;
}
__attribute__((noinline)) int k06_verified_parent_build_grant_and_live_counter(void) {
    return issue("BUILD_CHECK",0,0,0,0,0.0);
}
