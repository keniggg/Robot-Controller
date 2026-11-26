"""Real source methods and synthetic state delivery; no ROS or hardware."""
import threading
from types import SimpleNamespace as NS
import pytest
from alicia_flexible_grasp_supervisor.msg import GraspState
from alicia_grasp_modes.station_compute_wait_producer import StationComputeRetired
import alicia_grasp_modes.station_compute_wait_producer as producer
from test_station_compute_wait_producer import armed
from test_observation_arrival_frame_completion_guards import pending_source

@pytest.mark.parametrize('boundary', ['scope_snapshot', 'lifetime_after_scope'])
def test_normal_pregrasp_state_transition_cannot_split_owner_validation(monkeypatch,boundary):
    n,clock,joint,params,marker,_=armed(monkeypatch)
    source,reference=pending_source(n,clock,joint,capture_gap=.2,start_age=.25)
    n._station_compute_begin_frame(source)
    registration=n._station_compute_registration
    original_source=n.last_good_source_stamp_ns
    main=threading.get_ident();started=threading.Event();done=threading.Event();errors=[];worker=[];fired=[]
    def transition():
        started.set()
        try:n._station_compute_state_cb(GraspState(state='MOVE_PREGRASP',active=True))
        except BaseException as exc:errors.append(exc)
        finally:done.set()
    def inject():
        if fired or threading.get_ident()!=main:return
        fired.append(True);thread=threading.Thread(target=transition);worker.append(thread);thread.start();assert started.wait(1)
        # The original implementation permits callback completion here. With
        # the candidate's original RLock, callback correctly waits until read
        # completion. This is synthetic scheduling, not a new time allowance.
        done.wait(.1)
    if boundary=='scope_snapshot':
        original=producer._candidate_fingerprint
        def fingerprint(value):inject();return original(value)
        monkeypatch.setattr(producer,'_candidate_fingerprint',fingerprint)
    else:
        original=n._station_compute_scope
        def checked(*args,**kwargs):
            value=original(*args,**kwargs);inject();return value
        monkeypatch.setattr(n,'_station_compute_scope',checked)
    try:
        if boundary=='scope_snapshot':assert n._station_compute_scope(registration) is reference
        else:assert n._station_compute_reference_lifetime(reference,marker,source[0].header.stamp.to_nsec(),producer.rospy.Time.now().to_nsec()) is True
    finally:
        for thread in worker:thread.join(2)
    assert fired and done.is_set() and not errors
    assert n._station_compute_task_state.state=='MOVE_PREGRASP'
    assert registration.get('retirement') is not None
    with pytest.raises(StationComputeRetired) as error:n._station_compute_scope(registration)
    assert n._station_compute_retired_frame(source,error.value)
    assert n.first_loss is None and not n.tracker.lost
    assert n.last_good_source_stamp_ns==original_source
    assert n._locked_rgb_hold_reference is reference
    assert reference.get('observation_arrival_retry') is marker
