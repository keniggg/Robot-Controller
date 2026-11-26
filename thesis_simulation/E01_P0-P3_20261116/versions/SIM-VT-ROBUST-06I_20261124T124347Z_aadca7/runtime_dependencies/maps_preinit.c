#define _GNU_SOURCE
#include <link.h>
#include <stdio.h>
#include <stdint.h>
#include <unistd.h>
#include <fcntl.h>
#include <sys/auxv.h>

static int emit(struct dl_phdr_info* d,size_t size,void* ctx) {
    FILE* file=ctx;
    fprintf(file,"%lx\t%u\t%s\n",(unsigned long)d->dlpi_addr,(unsigned)d->dlpi_phnum,d->dlpi_name);
    return 0;
}

static void collect(void) {
    FILE* p=fopen("phdr.tsv","wx");
    if(!p || dl_iterate_phdr(emit,p)!=0 || fclose(p)) _exit(71);
    int src=open("/proc/self/maps",O_RDONLY),out=open("proc.maps",O_WRONLY|O_CREAT|O_EXCL,0600);
    if(src<0||out<0)_exit(72);
    char buf[8192];ssize_t n;
    while((n=read(src,buf,sizeof buf))>0) if(write(out,buf,n)!=n)_exit(73);
    if(n!=0||close(src)||close(out))_exit(74);
    FILE* info=fopen("process.tsv","wx");
    if(!info)_exit(75);
    fprintf(info,"pid\t%ld\nparent_pid\t%ld\nclock\tpreinit_before_candidate_constructors\nAT_SECURE\t%lu\n",
        (long)getpid(),(long)getppid(),getauxval(AT_SECURE));
    if(fclose(info))_exit(76);
    _exit(0);
}

__attribute__((section(".preinit_array"),used)) static void (*const first)(void)=collect;

int main(void) { return 77; }
