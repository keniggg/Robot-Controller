"""Decode recorded register observations from one fixed 3.2.3 build profile. No process access.
The live OS stop source would have to supply independently authenticated thread/PC/stack/memory.
"""
from edge_machine import Denied,require
SDK_SHA="78f5455cbcbc2b4c1452f09a096aaa1d79893d63bbeb0bad93f610ddde19d264"
OFFSETS={"alloc_call":0x2cf526,"alloc_return":0x2cf52b,"step_return":0x2cf564,"free_call":0x2cf568,"free_return":0x2cf56d}
TIME_OFFSET=161616

class FrozenStops:
    def __init__(self, base, bodies, model_hash, sites, machine):
        require(model_hash==SDK_SHA and sites==machine.sites,"UNBOUND_SDK_OR_MACHINE")
        require(sites["step_body"]==base+bodies["mj_step"],"STEP_BODY_BINDING")
        require(all(sites[k]==base+OFFSETS[k] for k in ('alloc_return','step_return','free_return')),"CALLER_BINDING")
        self.offsets=OFFSETS;self.time_offset=TIME_OFFSET
        self.base=base;self.machine=machine;self.alloc=None;self.free=None;self.where=None

    def consume(self,s,read_word,read_double):
        try:self._consume(s,read_word,read_double)
        except Exception:
            self.machine.phase='FAULT';self.machine.counter_armed=False
            raise

    def _consume(self,s,read_word,read_double):
        require(self.machine.counter_armed and (s["pid"],s["tid"],s["instance"])==
                (self.machine.pid,self.machine.pid,self.machine.instance),"UNTRACKED_STOP")
        require(self.machine.phase=="COMPILER","OUTSIDE_BUILD_PHASE")
        pc=s["pc"];relative=pc-self.base;regs=s["regs"];e={k:s[k] for k in ("pid","tid","instance","mono_ns","pc","stack")}
        e.update(model=0,data=0,site=pc,sim_time=0.0)
        if relative==self.offsets["alloc_call"]:
            require(not self.alloc and self.machine.live is None,"ALLOC_OVERLAP")
            # SysV ABI for mj_makeRawData(mjData** dest, const mjModel* model).
            self.alloc=(regs['rdi'],regs['rsi'])
        elif relative==self.offsets["alloc_return"]:
            require(self.alloc is not None,"ALLOC_RETURN_WITHOUT_CALL")
            where,model=self.alloc;self.alloc=None;self.where=where
            e.update(event="ALLOC_RETURN",model=model,data=read_word(where))
            self.machine.accept(e)
        elif pc==self.machine.sites['step_body']:
            m,d=regs['rdi'],regs['rsi']
            # Validate the identity before any attempt to dereference data.time.
            require(self.machine.live==(m,d) and d!=self.machine.main_data and not self.free,"UNKNOWN_OR_MAIN_DATA")
            rt=read_word(regs['rsp'])
            e.update(event="STEP_BODY",model=m,data=d,site=rt,sim_time=read_double(d+self.time_offset))
            self.machine.accept(e)
        elif relative==self.offsets['step_return']:
            require(self.machine.pending is not None,"STEP_RETURN_WITHOUT_ENTRY")
            m,d,_=self.machine.pending
            e.update(event="STEP_RETURN",model=m,data=d,sim_time=read_double(d+self.time_offset))
            self.machine.accept(e)
        elif relative==self.offsets['free_call']:
            require(self.machine.live is not None and self.machine.live[1]==regs['rdi'] and not self.machine.pending,'FREE_IDENTITY')
            self.free=self.machine.live
        elif relative==self.offsets['free_return']:
            require(self.free is not None,"FREE_WITHOUT_CALL")
            m,d=self.free;self.free=None;self.where=None
            e.update(event="FREE_RETURN",model=m,data=d)
            self.machine.accept(e)
        else:
            raise Denied("UNEXPLAINED_STOP")

class FixtureStops(FrozenStops):
    def __init__(self,sites,machine):
        self.base=0; self.machine=machine; self.alloc=None; self.free=None; self.where=None
        self.offsets=sites; self.time_offset=0
