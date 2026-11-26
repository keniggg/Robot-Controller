/* No model, I/O device or actuator dependencies. */
#include <stdio.h>
#include <float.h>
#include <fenv.h>
#include <xmmintrin.h>
int main(void) {
  unsigned c=_mm_getcsr();
  printf("{\"mantissa\":%d,\"round_nearest\":%d,\"ftz\":%u,\"daz\":%u}\n",
         DBL_MANT_DIG,fegetround()==FE_TONEAREST,(c>>15)&1,(c>>6)&1);
  return 0;
}
