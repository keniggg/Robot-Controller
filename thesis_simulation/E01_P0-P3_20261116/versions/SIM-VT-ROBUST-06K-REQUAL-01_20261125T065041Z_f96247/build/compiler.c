#define _GNU_SOURCE
#include <mujoco/mujoco.h>
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>
#include <sys/syscall.h>
#include <sys/prctl.h>
#include <linux/filter.h>
#include <linux/seccomp.h>
#include <linux/audit.h>
#include <sched.h>
#include <errno.h>
#include <unistd.h>
#include <stdint.h>
#include <stddef.h>
#include <stdlib.h>
#include <fcntl.h>
#define DENY(n) BPF_JUMP(BPF_JMP|BPF_JEQ|BPF_K,n,0,1),BPF_STMT(BPF_RET|BPF_K,SECCOMP_RET_ERRNO|EPERM)
static int lock_network_and_exec(void) {
 struct sock_filter filter[]={
 BPF_STMT(BPF_LD|BPF_W|BPF_ABS,offsetof(struct seccomp_data,arch)),
 BPF_JUMP(BPF_JMP|BPF_JEQ|BPF_K,AUDIT_ARCH_X86_64,1,0),BPF_STMT(BPF_RET|BPF_K,SECCOMP_RET_KILL_PROCESS),
 BPF_STMT(BPF_LD|BPF_W|BPF_ABS,offsetof(struct seccomp_data,nr)),
 BPF_JUMP(BPF_JMP|BPF_JGE|BPF_K,0x40000000,0,1),BPF_STMT(BPF_RET|BPF_K,SECCOMP_RET_KILL_PROCESS),
 DENY(SYS_socket),DENY(SYS_connect),DENY(SYS_socketpair),DENY(SYS_execve),DENY(SYS_execveat),
 DENY(SYS_fork),DENY(SYS_vfork),DENY(SYS_ptrace),DENY(SYS_mount),DENY(SYS_setns),DENY(SYS_unshare),
#ifdef SYS_clone3
 BPF_JUMP(BPF_JMP|BPF_JEQ|BPF_K,SYS_clone3,0,1),BPF_STMT(BPF_RET|BPF_K,SECCOMP_RET_ERRNO|ENOSYS),
#endif
 BPF_JUMP(BPF_JMP|BPF_JEQ|BPF_K,SYS_clone,0,4),
 BPF_STMT(BPF_LD|BPF_W|BPF_ABS,offsetof(struct seccomp_data,args[0])),
 BPF_STMT(BPF_ALU|BPF_AND|BPF_K,CLONE_THREAD|CLONE_VM|CLONE_SIGHAND),
 BPF_JUMP(BPF_JMP|BPF_JEQ|BPF_K,CLONE_THREAD|CLONE_VM|CLONE_SIGHAND,1,0),
 BPF_STMT(BPF_RET|BPF_K,SECCOMP_RET_ERRNO|EPERM),
 BPF_STMT(BPF_RET|BPF_K,SECCOMP_RET_ALLOW)};
 struct sock_fprog p={sizeof(filter)/sizeof(*filter), filter};
 return prctl(PR_SET_NO_NEW_PRIVS,1,0,0,0) || prctl(PR_SET_SECCOMP,SECCOMP_MODE_FILTER,&p);
}
__attribute__((noinline)) void observer_ready(void){__asm__ volatile("":::"memory");}
static void die(const char *msg) {perror(msg);exit(3);}
static int debugger_attached(void){FILE *f=fopen("/proc/self/status","r"); if(!f)return 0;char s[300];int tracer=0;while(fgets(s,sizeof(s),f))if(sscanf(s,"TracerPid: %d",&tracer)==1)break;fclose(f);return tracer>0;}
int main(int argc,char **argv) {
 if(argc!=6 || !debugger_attached() || mj_version()!=323 || mjp_pluginCount()!=0 ||
    mjcb_control || mjcb_passive || mjcb_contactfilter || mjcb_sensor || mjcb_time ||
    mjcb_act_dyn || mjcb_act_gain || mjcb_act_bias || lock_network_and_exec())return 10;
 if(offsetof(mjData,time)!=161616) return 11;
 observer_ready();
 if(strcmp(argv[1],"probe")==0)return 0;
 if(strcmp(argv[1],"compile")!=0 || access(argv[4],F_OK)!=0)return 12;
 int log=open(argv[5],O_CREAT|O_EXCL|O_WRONLY,0600);if(log<0)die("worker log");
 char error[4096]={0};
 mjModel *model=mj_loadXML(argv[2],NULL,error,sizeof(error));
 dprintf(log,"load status=%s error=%s\n",model?"model":"NULL",error);fsync(log);
 if(!model)return 13;
 int size=mj_sizeModel(model);
 if(size<=0)return 14;
 void *bytes=calloc(1,size);if(!bytes) die("MJB buffer");
 mj_saveModel(model,NULL,bytes,size);
 int output=open(argv[3],O_WRONLY|O_CREAT|O_EXCL|O_NOFOLLOW,0444);
 if(output<0)die("exclusive MJB");
 size_t total=0;
 while(total<(size_t)size){ssize_t n=write(output,(char*)bytes+total,size-total);if(n<0 && errno==EINTR)continue;if(n<=0)die("write MJB");total+=n;}
 if(fsync(output)||close(output))die("seal MJB");
 char *dir=strdup(argv[3]);*strrchr(dir,'/')=0;int d=open(dir,O_DIRECTORY|O_RDONLY);if(d<0||fsync(d)||close(d))die("MJB directory sync");
 dprintf(log,"serialised bytes=%d nq=%d nv=%d nu=%d ngeom=%d nplugin=%d\n",size,model->nq,model->nv,model->nu,model->ngeom,model->nplugin);
 if(fsync(log)||close(log))die("worker log sync");free(dir);free(bytes);mj_deleteModel(model);return 0;
}
