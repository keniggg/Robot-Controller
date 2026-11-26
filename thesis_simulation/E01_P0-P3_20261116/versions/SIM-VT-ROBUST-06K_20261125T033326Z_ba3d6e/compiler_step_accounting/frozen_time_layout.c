/* ABI query from pinned headers. No linking to libmujoco, no model and no data instance. */
#include <stddef.h>
#include <stdio.h>
#include <mujoco/mujoco.h>
int main(void) {
    printf("{\"mjData_time_offset_bytes\":%zu,\"mjtNum_bytes\":%zu,\"mjData_bytes\":%zu,\"fixture_time_offset_bytes\":0}\n",
           offsetof(mjData,time),sizeof(mjtNum),sizeof(mjData));
    return 0;
}
