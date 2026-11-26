"""Canonical JSON and evidence-only Ed25519 domains."""
import hashlib,json,os,socket,struct
from pathlib import Path
from cryptography.hazmat.primitives.asymmetric.ed25519 import Ed25519PublicKey
from cryptography.hazmat.primitives.serialization import Encoding, PublicFormat

ROOT=Path(__file__).resolve().parents[1]
TAG=ROOT.name
SOCK='\0'+TAG+'_external_qualification'
RELEASE='SIM-VT-ROBUST-06H/RELEASE_CANDIDATE/v1'
TEST='SIM-VT-ROBUST-06H/TEST_WITNESS/v1'
RESERVE='SIM-VT-ROBUST-06H/TEST_WITNESS_RESERVATION/v1'
PROD_RESERVE='SIM-VT-ROBUST-06H/PRODUCTION_WITNESS_RESERVATION/v1'
def canonical(x):
    return json.dumps(x,sort_keys=True,separators=(',',':'),ensure_ascii=True,allow_nan=False).encode()
def sha(x):
    return hashlib.sha256(x).hexdigest()
def must(ok,reason):
    if not ok:raise ValueError(reason)
def pub(sk):
    return sk.public_key().public_bytes(Encoding.Raw,PublicFormat.Raw)
def sign(sk,claim,domain):
    must(claim['domain']==domain,'domain mismatch')
    return {'claim':claim,'signature_hex':sk.sign(canonical(claim)).hex()}
def verify(envelope,pk,expect_sha,domain):
    must(sha(pk)==expect_sha and len(pk)==32,'untrusted key')
    must(set(envelope)=={'claim','signature_hex'} and envelope['claim']['domain']==domain,'wrong signing domain')
    Ed25519PublicKey.from_public_bytes(pk).verify(bytes.fromhex(envelope['signature_hex']),canonical(envelope['claim']))
    return envelope['claim']
def disk(path,data):
    path=Path(path)
    with path.open('xb') as f:
        f.write(data);f.flush();os.fsync(f.fileno())
    fd=os.open(str(path.parent),os.O_DIRECTORY)
    try:os.fsync(fd)
    finally:os.close(fd)
def save(p,v):disk(p,canonical(v)+b'\n')
def peer(sock):
    return struct.unpack('3i',sock.getsockopt(socket.SOL_SOCKET,socket.SO_PEERCRED,12))
def read_json(raw):
    def unique(items):
        d={}
        for k,v in items:
            must(k not in d,'duplicate keys');d[k]=v
        return d
    return json.loads(raw,object_pairs_hook=unique)
def send(s,x):s.sendall(canonical(x))
def recv(s):
    b=s.recv(196608);must(b,'witness disconnected');return read_json(b)
