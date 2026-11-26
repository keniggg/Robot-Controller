"""Linux fixture parent verifies the actual PID on an accepted Unix-domain connection."""
import socket
import struct
from observer.protocol import process_identity

def prepare_peer(tx,accepted,expected_identity):
    pid,uid,gid=struct.unpack("3i",accepted.getsockopt(socket.SOL_SOCKET,socket.SO_PEERCRED,12))
    actual=process_identity(pid)
    if actual!=expected_identity: raise RuntimeError("UNEXPECTED_CHILD_IDENTITY")
    return tx.record("PREPARED",{"child_identity":actual,"peer_uid":uid,"peer_gid":gid})
