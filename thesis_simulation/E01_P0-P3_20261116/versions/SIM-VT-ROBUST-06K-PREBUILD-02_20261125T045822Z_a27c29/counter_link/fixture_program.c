/* This process cannot load a model. It performs a scalar increment only. */
#include "probe_wire.h"
#include <string.h>
#include <unistd.h>
#include <stdlib.h>
const char *scenario;
static int model;
static double temporary,unknown_data;
static uintptr_t alloc_site,step_site,free_site;
#define MARK __attribute__((noinline,used))
MARK void fixture_allocate(void){alloc_site=(uintptr_t)__builtin_return_address(0);}
MARK void fixture_release(void){free_site=(uintptr_t)__builtin_return_address(0);}
MARK void fixture_body(double *d){
    step_site=(uintptr_t)__builtin_return_address(0);
    if(!issue("STEP_BODY",(uintptr_t)&fixture_body,step_site,(uintptr_t)&model,(uintptr_t)d,*d))_exit(77);
    if(!strcmp(scenario,"crash"))_exit(79);
    *d+=0.002;
}
MARK int fixture_compile(void) {
    if(!issue("BEGIN",0,0,0,0,0))return 77;
    fixture_allocate();
    if(!issue("ALLOC_RETURN",0,alloc_site,(uintptr_t)&model,(uintptr_t)&temporary,0))return 77;
    double *d=!strcmp(scenario,"unknown_data")?&unknown_data:&temporary;
    int count=!strcmp(scenario,"second_entry")?2:1;
    for(int i=0;i<count;i++){
        fixture_body(d);
        if(!issue("STEP_RETURN",0,step_site,(uintptr_t)&model,(uintptr_t)d,*d))return 77;
    }
    fixture_release();
    if(!issue("FREE_RETURN",0,free_site,(uintptr_t)&model,(uintptr_t)d,*d))return 77;
    return issue("END",0,0,0,0,0)?0:77;
}
int main(int argc,char **argv){
    if(argc!=2)return 2;
    scenario=argv[1];
    if(!k06_verified_parent_build_grant_and_live_counter())return 77;
    return fixture_compile();
}
