/* Strictly a fixture protocol. Fixed namespace token files, read-only from child. */
#define _POSIX_C_SOURCE 200809L
#include <fcntl.h>
#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#define MARK __attribute__((noinline,used))
MARK void prepared_wait(void){__asm__ volatile("" ::: "memory");}
MARK void final_wait(void){__asm__ volatile("" ::: "memory");}
static int read_token(const char *filename,const char *expected){
 char kind[20],challenge[96],end; long pid; unsigned long long deadline;
 const char *pin=getenv("K03_CHALLENGE");
 if(!pin)return 0;
 int fd=open(filename,O_RDONLY|O_NOFOLLOW|O_CLOEXEC);
 if(fd<0)return 0;
 FILE *file=fdopen(fd,"r");if(!file){close(fd);return 0;}
 int n=fscanf(file,"%19s %95s %ld %llu %c",kind,challenge,&pid,&deadline,&end);
 fclose(file);
 struct timespec now;
 if(clock_gettime(CLOCK_MONOTONIC,&now)!=0)return 0;
 unsigned long long ns=(unsigned long long)now.tv_sec*1000000000ULL+now.tv_nsec;
 return n==4 && strcmp(kind,expected)==0 && strcmp(challenge,pin)==0 && pid==(long)getpid() && ns<deadline;
}
MARK int k06_verified_parent_build_grant_and_live_counter(void){
 prepared_wait();
 if(!read_token("ACK.token","ACK"))return 0;
 final_wait();
 return read_token("GRANT.token","GRANT") ? 1 : 0;
}
