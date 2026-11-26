#define _GNU_SOURCE
#include <link.h>
#include <sys/mman.h>
#include <unistd.h>
#include <stdint.h>
#include <string.h>

// This auditing module never grants execute permissions. It affects only its child process.
unsigned int la_version(unsigned int version) { return LAV_CURRENT; }

static int protected_name(const char* name) {
    const char* b=strrchr(name,'/');
    b=b ? b+1 : name;
    return !strcmp(b,"native_one.so") || !strcmp(b,"native_zero.so") ||
           !strncmp(b,"libmujoco.so",12) || !strncmp(b,"libfcl.so",9) ||
           !strcmp(b,"fixture_dso.so");
}

unsigned int la_objopen(struct link_map* map,Lmid_t ns,uintptr_t* cookie) {
    if (!protected_name(map->l_name)) return 0;
    if (ns!=LM_ID_BASE || !map->l_addr) _exit(90);
    const ElfW(Ehdr)* e=(const void*)map->l_addr;
    if (memcmp(e->e_ident,ELFMAG,SELFMAG) || e->e_type!=ET_DYN) _exit(91);
    const ElfW(Phdr)* ph=(const void*)(map->l_addr+e->e_phoff);
    const long page=sysconf(_SC_PAGESIZE);
    if(page<=0 || (page&(page-1))) _exit(92);
    for (ElfW(Dyn)* d=map->l_ld;d->d_tag!=DT_NULL;d++)
        if (d->d_tag==DT_TEXTREL || (d->d_tag==DT_FLAGS && (d->d_un.d_val&DF_TEXTREL))) _exit(93);
    int disabled=0;
    for (int k=0;k<e->e_phnum;k++) {
        if(ph[k].p_type!=PT_LOAD || !(ph[k].p_flags&PF_X))continue;
        uintptr_t lo=(map->l_addr+ph[k].p_vaddr)&~(uintptr_t)(page-1);
        uintptr_t hi=(map->l_addr+ph[k].p_vaddr+ph[k].p_memsz+page-1)&~(uintptr_t)(page-1);
        if(hi<=lo || mprotect((void*)lo,hi-lo,PROT_READ)!=0)_exit(94);
        disabled++;
    }
    if(!disabled)_exit(95);
    return 0;
}
