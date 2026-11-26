/* 06K. Smoke variant has no XML/model APIs. Prospective object requires a separately
 * linked, independently qualified budget/counter adapter before it could become an executable. */
#define _GNU_SOURCE
#include "environment_guard.h"
#include <dlfcn.h>
#include <fenv.h>
#include <float.h>
#include <fcntl.h>
#include <stdint.h>
#include <link.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <xmmintrin.h>
#include <mujoco/mujoco.h>

__attribute__((noinline,used,visibility("default"))) void k06_compile_begin(void){__asm__ volatile("" ::: "memory");}
__attribute__((noinline,used,visibility("default"))) void k06_compile_end(void){__asm__ volatile("" ::: "memory");}

static int exclusive_bytes(const char *path, const void *bytes, size_t size){
    int fd=open(path,O_WRONLY|O_EXCL|O_CREAT|O_NOFOLLOW|O_CLOEXEC,0600);
    if(fd<0)return -1;
    const unsigned char *src=bytes;
    size_t done=0;
    while(done<size){
        ssize_t n=write(fd,src+done,size-done);
        if(n<0 && errno==EINTR)continue;
        if(n<=0){close(fd);return -1;}
        done+=(size_t)n;
    }
    int result=fsync(fd);
    if(close(fd)!=0 || result!=0)return -1;
    int d=open("/output",O_RDONLY|O_DIRECTORY|O_CLOEXEC);
    if(d<0)return -1;
    result=fsync(d);
    return close(d)==0&&result==0?0:-1;
}
#ifdef K06_BUILD_OBJECT_ONLY
// Strong external symbol; the distributed isolated no-model smoke ELF does not contain this branch.
extern int k06_verified_parent_build_grant_and_live_counter(void);
static int build_under_observation(void *dso){
    mjModel* (*load)(const char*,const mjVFS*,char*,int)=dlsym(dso,"mj_loadXML");
    int (*size)(const mjModel*)=dlsym(dso,"mj_sizeModel");
    void (*save)(const mjModel*,const char*,void*,int)=dlsym(dso,"mj_saveModel");
    void (*destroy)(mjModel*)=dlsym(dso,"mj_deleteModel");
    if(!load||!size||!save||!destroy||k06_verified_parent_build_grant_and_live_counter()!=1)return 78;
    char err[512]={0};
    k06_compile_begin();
    mjModel *m=load("/inputs/model.xml",NULL,err,sizeof(err));
    k06_compile_end();
    if(!m){fprintf(stderr,"model build refused: %s\n",err);return 79;}
    int bytes=size(m);
    if(bytes<=0){destroy(m);return 80;}
    void *blob=calloc(1,(size_t)bytes);
    if(!blob){destroy(m);return 81;}
    save(m,NULL,blob,bytes);
    // Output is quarantined. Parent verifies SHA, chain, durable entry/return budget and clean process exit.
    int ok=exclusive_bytes("/output/quarantine.mjb",blob,(size_t)bytes);
    free(blob);destroy(m);
    return ok==0?0:82;
}
#else
static int record_object(struct dl_phdr_info *info,size_t size,void *data){
    (void)size;
    const char *allowed[]={"","linux-vdso.so.1","ld-linux-x86-64.so.2","libdl.so.2","libm.so.6","libc.so.6","libpthread.so.0","libmujoco.so.3.2.3"};
    const char *name=strrchr(info->dlpi_name,'/');
    name=name?name+1:info->dlpi_name;
    unsigned int *mask=data;
    for(unsigned int i=0;i<8;++i){
        if(strcmp(allowed[i],name)==0&&((*mask&(1u<<i))==0)){*mask|=1u<<i;return 0;}
    }
    fprintf(stderr,"unexpected runtime object: %s\n",name);
    return 1;
}
static int no_model_probe(int version){
    unsigned int mapped=0;
    int mapped_ok=dl_iterate_phdr(record_object,&mapped)==0&&mapped==0xff;
    if(!mapped_ok)fprintf(stderr,"runtime allowlist mismatch: %u\n",mapped);
    int rw=open("/inputs/model.xml",O_WRONLY);
    int input_ro=rw<0&&errno==EROFS;
    if(rw>=0)close(rw);
    int sensor=open("/dev",O_RDONLY|O_DIRECTORY);
    int host=open("/etc/passwd",O_RDONLY);
    int sockets=socket(AF_INET,SOCK_STREAM,0)<0&&errno==EPERM;
    int unix_socket=socket(AF_UNIX,SOCK_DGRAM,0)<0&&errno==EPERM;
    int spawn=syscall(SYS_clone,0,0,0,0,0);
    if(spawn==0)_exit(90);
    int spawn_denied=spawn<0&&errno==EPERM;
    int extras=0;
    for(int fd=3;fd<1024;fd++)if(fcntl(fd,F_GETFD)>=0)extras++;
    unsigned int csr=_mm_getcsr();
    int nearest=fegetround()==FE_TONEAREST;
    int marker=exclusive_bytes("/output/isolated-probe.txt","06K-no-model\n",13)==0;
    printf("{\"runtime_elf_mask\":%u,\"version\":%d,\"pid\":%d,\"input_ro\":%d,\"host_file_hidden\":%d,\"device_tree_hidden\":%d,"
      "\"socket_inet_denied\":%d,\"socket_unix_denied\":%d,\"fork_denied\":%d,\"extra_fds\":%d,"
      "\"ros_master_absent\":%d,\"sizeof_mjtNum\":%zu,\"sizeof_double\":%zu,\"double_mantissa\":%d,"
      "\"fe_tonearest\":%d,\"mxcsr\":%u,\"ftz\":%d,\"daz\":%d,\"isolated_output\":%d}\n",
      mapped,version,(int)getpid(),input_ro,host<0,sensor<0,sockets,unix_socket,spawn_denied,extras,
      getenv("ROS_MASTER_URI")==NULL,sizeof(mjtNum),sizeof(double),DBL_MANT_DIG,nearest,csr,(csr>>15)&1,(csr>>6)&1,marker);
    return mapped_ok&&input_ro&&host<0&&sensor<0&&sockets&&unix_socket&&spawn_denied&&!extras&&marker&&nearest&&
           version==323&&sizeof(mjtNum)==8&&sizeof(double)==8&&DBL_MANT_DIG==53&&!(csr&0x8040)?0:83;
}
#endif
int main(int argc,char**argv){
    (void)argv;
    if(argc!=1||k06_install_worker_filter()!=0)return 74;
    void *dso=dlopen("/sdk/libmujoco.so.3.2.3",RTLD_NOW|RTLD_LOCAL);
    if(!dso){fprintf(stderr,"frozen library open failed: %s\n",dlerror());return 75;}
    int (*version)(void)=dlsym(dso,"mj_version");
    if(!version||version()!=323)return 76;
#ifdef K06_BUILD_OBJECT_ONLY
    return build_under_observation(dso);
#else
    return no_model_probe(version());
#endif
}
