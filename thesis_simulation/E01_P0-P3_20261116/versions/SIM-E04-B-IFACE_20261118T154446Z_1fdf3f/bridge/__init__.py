"""SIM-E04-B-IFACE shadow-only bridge package."""

from .adapters import CommandAdapter, DecisionAdapter, EstimatorAdapter, MockBackend
from .certificate import MotionCertificate, make_fixture_certificate, verify_motion_certificate
from .contracts import ContractError, check_state, hash_public_state, make_fixture_state
from .feedback import FeedbackMonitor
from .supervisor import BridgeSupervisor, SafetySupervisor

__all__ = [
    "BridgeSupervisor", "SafetySupervisor", "CommandAdapter", "DecisionAdapter", "EstimatorAdapter",
    "MockBackend", "MotionCertificate", "ContractError", "check_state", "FeedbackMonitor",
    "hash_public_state", "make_fixture_state", "make_fixture_certificate", "verify_motion_certificate",
]
