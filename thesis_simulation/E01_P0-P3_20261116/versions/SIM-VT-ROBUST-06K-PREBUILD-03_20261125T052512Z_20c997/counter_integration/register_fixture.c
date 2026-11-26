/* Stand-in ABI. No MuJoCo API or control interface. */
#define _POSIX_C_SOURCE 200809L
#include <stdlib.h>
#include <unistd.h>
typedef struct { double stamp; } FixtureData;
#define EDGE __attribute__((noinline,used))
static int model;
static char mode;
static FixtureData tmp, unknown;
FixtureData primary;
extern int k06_verified_parent_build_grant_and_live_counter(void);
EDGE void allocate_tmp(FixtureData **out,const int *m){if(m!=&model)_exit(72);*out=&tmp;}
EDGE void delete_tmp(FixtureData *d){if(d!=&tmp)_exit(73);}
EDGE void count_body(const int *m,FixtureData *d){
 if(m!=&model)_exit(74);
 if(mode=='c')_exit(79);
 d->stamp+=0.002;
}
EDGE void compile_begin(void){__asm__ volatile("" ::: "memory");}
EDGE void compile_end(void){__asm__ volatile("" ::: "memory");}
EDGE void observed_range(void){
 FixtureData *d=NULL;
 compile_begin();
 for(int i=0;i<(mode=='d'?2:1);++i)allocate_tmp(&d,&model);
 for(int i=0;i<(mode=='s'?2:1);++i)count_body(&model,mode=='u'?&unknown:mode=='m'?&primary:d);
 delete_tmp(d);
 compile_end();
}
int main(int argc,char **argv){
 if(argc!=2)return 76;
 mode=argv[1][0];
 if(k06_verified_parent_build_grant_and_live_counter()!=1)return 77;
 observed_range();
 return 0;
}
