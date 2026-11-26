from copy import deepcopy
from types import SimpleNamespace

import pytest

from test_r22_gateway_reference_independent import gateway, terminal
from test_r22_typed_client_independent import Peer, case, prepared
from alicia_flexible_grasp.robot import physical_reference_client as client_module


@pytest.fixture
def finished_motion(monkeypatch):
    motion = terminal(prepared(case()))
    node = gateway(motion, monkeypatch)
    motion.events.clear()
    lease = motion.lease
    motion.driver.overrides[lease.QUERY] = {"last_command_sequence": 5649}
    motion.hardware.overrides[lease.QUERY] = {"last_command_sequence": 5650}
    motion.hardware.overrides[lease.QUIESCE] = {"last_command_sequence": 5650}
    return motion, node


def test_gateway_waits_for_last_mapped_packet_before_switching_driver(
    finished_motion, monkeypatch
):
    motion, node = finished_motion
    lease = motion.lease
    peer_call = Peer.__call__
    last_packet = SimpleNamespace(sequence=5650, goal_token=lease.template.goal_token)
    accepted = []
    rejected = []
    drivers_seen_after_hardware_quiesce = []

    def peer_with_inflight_packet(peer, request):
        if peer is motion.driver:
            if request.operation == lease.QUIESCE and not accepted:
                response = peer_call(peer, request)
                # Model the deployed ACTIVE_IDLE rule on a queued tagged packet
                # whose wire words agree with the measured idle reference.
                assert peer.phase == lease.ACTIVE_IDLE and last_packet.goal_token
                rejected.append(last_packet.sequence)
                return SimpleNamespace(success=False,
                    code="REFERENCE_IDLE_COMMAND_CHANGED", state=response.state)
            if (request.operation == lease.QUERY
                    and motion.hardware.phase == lease.ACTIVE_IDLE
                    and motion.driver.phase == lease.EXECUTING):
                drivers_seen_after_hardware_quiesce.append(len(accepted))
                if len(drivers_seen_after_hardware_quiesce) == 2:
                    assert last_packet.goal_token == lease.template.goal_token
                    accepted.append(last_packet.sequence)
                    peer.overrides[lease.QUERY]["last_command_sequence"] = last_packet.sequence
                    peer.overrides[lease.QUIESCE] = {"last_command_sequence": last_packet.sequence}
        return peer_call(peer, request)

    monkeypatch.setattr(Peer, "__call__", peer_with_inflight_packet)
    deadlines = lease.local_deadline, lease.outer_deadline
    node._record_completed_controller_reference(motion.contract.wire_plan())

    assert not rejected and accepted == [5650]
    assert drivers_seen_after_hardware_quiesce == [0, 0]
    mutations = [(name, op) for name, op, _ in motion.events if op != lease.QUERY]
    assert mutations == [("hardware", lease.QUIESCE), ("driver", lease.QUIESCE)]
    assert (lease.local_deadline, lease.outer_deadline) == deadlines
    assert node._completed_command_reference is not None
    receipts = [row for row in lease.transaction_receipts if row["operation"] == lease.QUIESCE]
    assert [row["state"]["last_command_sequence"] for row in receipts] == [5650, 5650]


def test_unreceived_packet_leaves_no_completed_reference(finished_motion):
    motion, node = finished_motion
    lease = motion.lease
    start = motion.clock.mono
    with pytest.raises(ValueError, match="PHYSICAL_QUIESCE_QUEUE_BARRIER_TIMEOUT"):
        node._record_completed_controller_reference(motion.contract.wire_plan())
    assert motion.clock.mono - start == pytest.approx(.1, abs=.0021)
    assert motion.hardware.phase == lease.ACTIVE_IDLE
    assert motion.driver.phase == lease.EXECUTING
    assert not any(name == "driver" and op == lease.QUIESCE for name, op, _ in motion.events)
    assert node._completed_command_reference is None


def test_wrong_hardware_ack_never_quiesces_driver(finished_motion):
    motion, node = finished_motion
    lease = motion.lease
    motion.hardware.overrides[lease.QUIESCE]["request_sequence"] = 0
    with pytest.raises(ValueError, match="PHYSICAL_HARDWARE_QUIESCE_ACK_CHANGED"):
        node._record_completed_controller_reference(motion.contract.wire_plan())
    assert not any(name == "driver" and op == lease.QUIESCE for name, op, _ in motion.events)
    assert node._completed_command_reference is None


def test_expired_barrier_never_sends_final_quiesce_after_delayed_query(
    finished_motion, monkeypatch
):
    motion, _ = finished_motion
    lease = motion.lease
    peer_call = Peer.__call__

    def late_success(peer, request):
        response = peer_call(peer, request)
        if (peer is motion.driver and request.operation == lease.QUERY
                and motion.hardware.phase == lease.ACTIVE_IDLE):
            motion.clock.mono += .101
            response.state.last_command_sequence = 5650
        return response

    monkeypatch.setattr(Peer, "__call__", late_success)
    with pytest.raises(ValueError, match="PHYSICAL_QUIESCE_QUEUE_BARRIER_TIMEOUT"):
        lease.quiesce()
    assert not any(name == "driver" and op == lease.QUIESCE for name, op, _ in motion.events)


def test_two_idle_peers_remain_idempotent(finished_motion):
    motion, _ = finished_motion
    lease = motion.lease
    motion.driver.phase = motion.hardware.phase = lease.ACTIVE_IDLE
    motion.driver.overrides[lease.QUERY]["last_command_sequence"] = 5650
    before = deepcopy(lease.transaction_receipts)
    assert all(state.phase == lease.ACTIVE_IDLE for state in lease.quiesce())
    assert before == lease.transaction_receipts
    assert all(operation == lease.QUERY for _, operation, _ in motion.events)
