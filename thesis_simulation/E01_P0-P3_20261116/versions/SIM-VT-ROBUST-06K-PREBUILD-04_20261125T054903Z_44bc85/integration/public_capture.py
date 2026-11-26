"""Record public protocol bodies. No HTTP headers, transport credentials or private keys are logged."""
import json,os,time
from off_guest_witness.off_guest_witness_client import WitnessClient
PUBLIC_PIN=('domain','service_id','ledger_id','public_key_hex','key_fingerprint','max_age_ns')

class PublicCaptureClient(WitnessClient):
 def __init__(self,endpoint,pin,local_client_dir):
    super().__init__(endpoint,pin,local_client_dir)
    with (self.dir/'service_public_pin.json').open('x') as f:
        json.dump({k:pin[k] for k in PUBLIC_PIN},f,sort_keys=True);f.write('\n');f.flush();os.fsync(f.fileno())
    self.exchange_seq=0
 def _post(self,op,body):
    self.exchange_seq+=1
    meta={'ordinal':self.exchange_seq,'op':op,'request_utc_ns':time.time_ns(),'request_mono_ns':time.monotonic_ns(),'request':body}
    response=super()._post(op,body)
    meta.update(received_utc_ns=time.time_ns(),received_mono_ns=time.monotonic_ns(),response=response)
    with (self.dir/'public_exchanges.jsonl').open('a') as f:
        f.write(json.dumps(meta,sort_keys=True,allow_nan=False)+'\n');f.flush();os.fsync(f.fileno())
    return response
