"""Original one-clock deadline and frame freshness discipline for this software bench."""
from pathlib import Path
import sys,time
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'native_launcher_06f'))
from common import *
def read_clock():return time.monotonic_ns()
def feedback_is_current(sample_ns,now_ns,deadline_ns,max_age_ns):
    if not all(type(n)==int for n in (sample_ns,now_ns,deadline_ns,max_age_ns)) or not sample_ns<=now_ns<=deadline_ns or now_ns-sample_ns>max_age_ns:
        raise ValueError('STALE_FEEDBACK')
