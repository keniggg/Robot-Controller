#ifndef K06_ENVIRONMENT_GUARD_H
#define K06_ENVIRONMENT_GUARD_H
#include <errno.h>
#include <stddef.h>
#include <linux/audit.h>
#include <linux/filter.h>
#include <linux/seccomp.h>
#include <sys/prctl.h>
#include <sys/syscall.h>
#include <unistd.h>
// Installed after the system ELF loader starts, before dlopen or processing model inputs.
// bwrap already mounted the bounded filesystem and removed ambient fds/capabilities.
#define K06_ALLOW(name) BPF_JUMP(BPF_JMP|BPF_JEQ|BPF_K,__NR_##name,0,1), BPF_STMT(BPF_RET|BPF_K,SECCOMP_RET_ALLOW)
static int k06_install_worker_filter(void) {
    const struct sock_filter code[]={
        BPF_STMT(BPF_LD|BPF_W|BPF_ABS,offsetof(struct seccomp_data,arch)),
        BPF_JUMP(BPF_JMP|BPF_JEQ|BPF_K,AUDIT_ARCH_X86_64,1,0),
        BPF_STMT(BPF_RET|BPF_K,SECCOMP_RET_KILL_PROCESS),
        BPF_STMT(BPF_LD|BPF_W|BPF_ABS,offsetof(struct seccomp_data,nr)),
        K06_ALLOW(read),K06_ALLOW(write),K06_ALLOW(readv),K06_ALLOW(writev),
        K06_ALLOW(close),K06_ALLOW(fstat),K06_ALLOW(newfstatat),K06_ALLOW(stat),K06_ALLOW(lstat),
        K06_ALLOW(openat),K06_ALLOW(lseek),K06_ALLOW(pread64),K06_ALLOW(getcwd),K06_ALLOW(readlink),
        K06_ALLOW(fcntl),K06_ALLOW(fsync),K06_ALLOW(fdatasync),K06_ALLOW(getpid),K06_ALLOW(gettid),
        K06_ALLOW(clock_gettime),K06_ALLOW(gettimeofday),K06_ALLOW(getrusage),K06_ALLOW(times),
        K06_ALLOW(mmap),K06_ALLOW(mprotect),K06_ALLOW(munmap),K06_ALLOW(brk),K06_ALLOW(mremap),K06_ALLOW(madvise),
        K06_ALLOW(futex),K06_ALLOW(sched_getaffinity),K06_ALLOW(rt_sigaction),K06_ALLOW(rt_sigprocmask),
        K06_ALLOW(rt_sigreturn),K06_ALLOW(exit),K06_ALLOW(exit_group),
        BPF_STMT(BPF_RET|BPF_K,SECCOMP_RET_ERRNO|EPERM)
    };
    struct sock_fprog prog={.len=(unsigned short)(sizeof(code)/sizeof(code[0])),.filter=(struct sock_filter*)code};
    if(prctl(PR_SET_NO_NEW_PRIVS,1,0,0,0)!=0)return -1;
    return prctl(PR_SET_SECCOMP,SECCOMP_MODE_FILTER,&prog);
}
#endif
