"""Sourced by GDB after stopping at main; no inferior function evaluations."""
import gdb,json,os,time
out=os.environ['RQ_STATIC_OUTPUT'];fp=open(out+'/calls.jsonl','x',buffering=1)
def record(x):
    x['monotonic_ns']=time.monotonic_ns();fp.write(json.dumps(x,separators=(',',':'))+'\n')
lib_names=['mj_loadModel','mj_loadModelBuffer','mj_makeData','mj_makeRawData','mj_resetData','mj_copyData','mj_setState','mj_getState','mj_forward','mj_forwardSkip','mj_fwdPosition','mj_kinematics','mj_fullM','mj_deleteModel','mj_deleteData']
forbidden=['mj_step','mj_step1','mj_step2','mj_stepSkip','mj_Euler','mj_EulerSkip','mj_implicit','mj_implicitSkip','mj_RungeKutta','mj_advance','mj_loadXML','mj_parseXML','mj_compile']
fcl=json.load(open(os.environ['RQ_STATIC_IDENTITY']))['fcl_symbols']
class Watch(gdb.Breakpoint):
    def __init__(self,label,pc):
        super().__init__('*'+hex(pc),internal=True);self.label=label;self.silent=True
    def stop(self):
        fr=gdb.newest_frame();outer=fr.older();record(dict(kind='entry',name=self.label,data_or_arg2=hex(int(gdb.parse_and_eval('$rsi'))),caller=outer.name() if outer else None))
        return self.label in forbidden
watch=[]
for n in lib_names+forbidden+fcl:
    pc=int(gdb.parse_and_eval("(void*)&'"+n+"'"))
    source=gdb.solib_name(pc)
    if not source or (('libfcl' if n in fcl else 'libmujoco') not in source):raise RuntimeError('unexpected function owner '+n+' '+str(source))
    label=('fcl_distance' if 'distance' in n else 'fcl_collide') if n in fcl else n
    watch.append(Watch(label,pc));record(dict(kind='registered',name=label,source=source,pc=hex(pc)))
gdb.execute('continue')
if gdb.selected_inferior().pid:
    record(dict(kind='aborted',reason='forbidden or abnormal stop'));gdb.execute('kill');gdb.execute('quit 91')
code=int(gdb.parse_and_eval('$_exitcode'));record(dict(kind='exited',exit_code=code));fp.close()
gdb.execute('quit '+str(code))
