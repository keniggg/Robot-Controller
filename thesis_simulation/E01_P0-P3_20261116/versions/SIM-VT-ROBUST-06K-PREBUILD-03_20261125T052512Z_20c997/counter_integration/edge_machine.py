"""Pure guard for one identified compiler temporary. No debugger, loader, or model dependencies."""
import math

class Denied(ValueError): pass

def require(ok, reason):
    if not ok: raise Denied(reason)

class TemporaryEdge:
    """Address table belongs to the selected ELF. Actual body-stop adapter owns input truth."""
    def __init__(self, sites, pid, instance, durable, max_entries, main_data=None):
        require(max_entries in (0,1), "BUDGET_RANGE")
        self.sites=sites; self.pid=pid; self.instance=instance; self.durable=durable
        self.max_entries=max_entries; self.main_data=main_data
        self.phase="PREPARED"; self.live=None; self.pending=None
        self.generation=0; self.entries=0; self.returns=0; self.attempts=0
        self.seen_model=None; self.last_mono=-1; self.counter_armed=False

    def arm(self, *, independent_budget_checked, counter_identity_checked):
        require(self.phase=="PREPARED","REPEATED_ARM")
        require(independent_budget_checked and counter_identity_checked,"NO_AUTHORITY_OR_COUNTER")
        self.phase="RESERVING"
        try:
            self.durable("BUILD_RESERVED",{"pid":self.pid,"instance":self.instance})
        except Exception:
            self.phase="FAULT"
            raise
        self.phase="ARMED"; self.counter_armed=True

    def accept(self,e):
        try:
            self._accept(e)
        except Exception:
            self.phase="FAULT";self.counter_armed=False
            raise

    def _accept(self,e):
        event=e["event"]
        require(self.counter_armed and self.phase not in ("FAULT","FINISHED"),"NOT_ARMED")
        require((e["pid"],e["tid"],e["instance"])==(self.pid,self.pid,self.instance),"PROCESS_IDENTITY")
        require(e["mono_ns"]>=self.last_mono,"MONOTONIC_BACKWARDS")
        self.last_mono=e["mono_ns"]
        m,d=e["model"],e["data"]
        if event=="BEGIN":
            require(self.phase=="ARMED","PHASE")
            self.phase="COMPILER"
        elif event=="ALLOC_RETURN":
            require(self.phase=="COMPILER" and self.live is None and self.pending is None,"LIFETIME")
            require(e["site"]==self.sites["alloc_return"] and m and d and d!=self.main_data,"ALLOCATION_ORIGIN")
            self.generation+=1; self.live=(m,d); self.seen_model=m
        elif event=="STEP_BODY":
            self.attempts+=1
            require(self.phase=="COMPILER" and (m,d)==self.live and d!=self.main_data,"UNKNOWN_OR_MAIN_DATA")
            require(e["site"]==self.sites["step_return"] and e["pc"]==self.sites["step_body"],"UNEXPECTED_STEP_ORIGIN")
            require(isinstance(e["stack"],list) and any(self.sites["step_body"] <= pc < self.sites["step_end"] for pc in e["stack"]) and e["site"] in e["stack"],"INCOMPLETE_STACK")
            require(math.isfinite(e["sim_time"]),"INVALID_TIME")
            require(self.entries < self.max_entries and self.pending is None,"SECOND_OR_UNBUDGETED_STEP")
            # Persist both the identified edge and its reservation before the adapter may resume it.
            self.durable("STEP_RESERVED",dict(e,generation=self.generation))
            self.entries+=1; self.pending=(m,d,e["sim_time"])
        elif event=="STEP_RETURN":
            require(self.pending is not None and self.pending[:2]==(m,d),"RETURN_WITHOUT_ENTRY")
            require(e["site"]==self.sites["step_return"] and math.isfinite(e["sim_time"]) and e["sim_time"]>=self.pending[2],"RETURN_IDENTITY")
            self.durable("STEP_RETURN",dict(e,generation=self.generation))
            self.returns+=1; self.pending=None
        elif event=="FREE_RETURN":
            require(self.pending is None and self.live==(m,d) and e["site"]==self.sites["free_return"],"RELEASE_IDENTITY")
            self.live=None
        elif event=="END":
            require(self.phase=="COMPILER" and self.live is None and self.pending is None and self.entries==self.returns,"UNCLOSED_EDGE")
            self.phase="FINISHED"
        else:raise Denied("UNKNOWN_EVENT")

    def classify(self, clean_exit, log_intact):
        if not clean_exit or not log_intact or self.pending is not None:
            return "OUTCOME_UNKNOWN"
        return "CLOSED" if self.phase=="FINISHED" else "BLOCKED"
