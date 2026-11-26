#ifndef K06_PROBE_WIRE_H
#define K06_PROBE_WIRE_H
#include <stdint.h>
extern const char *scenario;
extern int issue(const char *event, uintptr_t pc, uintptr_t site, uintptr_t m, uintptr_t d, double sim);
extern int k06_verified_parent_build_grant_and_live_counter(void);
#endif
