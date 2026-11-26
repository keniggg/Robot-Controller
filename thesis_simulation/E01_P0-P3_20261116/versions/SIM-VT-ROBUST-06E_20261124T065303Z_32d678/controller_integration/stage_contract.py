"""Gate the exposed diagnostic event on a complete continuously observed hold."""
def hold_finished(current_boundary,hold_start,mandated_intervals,current_feedback,latch_continuous,drift_passed):
    if type(current_boundary)!=int or type(hold_start)!=int or type(mandated_intervals)!=int or mandated_intervals<1:return False
    return current_boundary>=hold_start+mandated_intervals and all(v is True for v in (current_feedback,latch_continuous,drift_passed))
