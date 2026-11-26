"""06I read-only trust review and isolated software tests. No runner, network or model imports."""
import argparse
import copy
import hashlib
import importlib.util
import json
import os
import sqlite3
import stat
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime, timezone
from pathlib import Path
from threading import Barrier

import cryptography
from cryptography.exceptions import InvalidSignature
from cryptography.hazmat.primitives.asymmetric.ed25519 import Ed25519PrivateKey, Ed25519PublicKey
from cryptography.hazmat.primitives.serialization import Encoding, PublicFormat


def module(name, source):
    spec = importlib.util.spec_from_file_location(name, str(source))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def digest(raw):
    return hashlib.sha256(raw).hexdigest()


def digest_file(path):
    return digest(path.read_bytes())


def probe(path):
    """lstat only, and never open or connect to the endpoint."""
    try:
        metadata = path.lstat()
        return dict(path=str(path), status='PRESENT_UNAUTHENTICATED',
                    uid=metadata.st_uid, mode=oct(metadata.st_mode),
                    socket=stat.S_ISSOCK(metadata.st_mode))
    except FileNotFoundError:
        return dict(path=str(path), status='ABSENT_ENOENT')
    except OSError as exc:
        return dict(path=str(path), status='UNKNOWN_OS_ERROR', errno=exc.errno)


def run(version, parent):
    evidence = module('evidence_06i', version / 'trust_anchor/evidence.py')
    witness = module('ledger_06i', version / 'off_guest_witness/fixture_ledger.py')
    pregrant = module('pregrant_06i', version / 'off_guest_witness/pregrant.py')
    domain = witness.TEST_DOMAIN
    edge = witness.TEST_EDGE
    assert evidence.TEST == domain and evidence.RESERVE != domain and evidence.EDGE != edge
    tests = []

    def check(case, fn, expected='RETURN'):
        try:
            fn()
            observed = 'RETURN'
        except (ValueError, InvalidSignature) as exc:
            observed = str(exc) or type(exc).__name__
        tests.append(dict(case=case, expected=expected, observed=observed, passed=expected == observed))

    def needs_return(output, **expected):
        for key, value in expected.items():
            if type(output.get(key)) is not type(value) or output[key] != value:
                raise ValueError('OUTPUT_MISMATCH_' + key)

    template_path = version / 'trust_anchor/enrollment.template.json'
    template = json.loads(template_path.read_bytes())
    canonical = evidence.canonical
    release_key = (parent / 'trust_anchor/release_candidate.pub').read_bytes()
    test_key = (parent / 'trust_anchor/test_witness.pub').read_bytes()
    manifest_path = parent / 'release_candidate/RELEASE_CANDIDATE_MANIFEST.json'
    seal = json.loads((parent / 'trust_anchor/RELEASE_CANDIDATE_SIGNATURE.json').read_bytes())

    def verify_release_signature():
        assert digest(release_key) == evidence.CANDIDATE and digest(test_key) == evidence.H_TEST
        assert seal['claim'] == {'domain': 'SIM-VT-ROBUST-06H/RELEASE_CANDIDATE/v1',
                                 'manifest_sha256': digest_file(manifest_path), 'purpose':'RELEASE_EVIDENCE_ONLY'}
        assert digest_file(manifest_path) == evidence.RELEASE_HASH
        Ed25519PublicKey.from_public_bytes(release_key).verify(bytes.fromhex(seal['signature_hex']), canonical(seal['claim']))
    check('candidate_signature_and_domain_evidence_only', verify_release_signature)
    check('missing_independent_enrollment_pin', lambda: evidence.verify_enrollment(template_path.read_bytes(),
          None, release_key, test_key), 'NO_EXTERNAL_RECORD_PIN')
    check('null_enrollment_form_cannot_bind', lambda: evidence.verify_enrollment(template_path.read_bytes(),
          digest_file(template_path), release_key, test_key), 'NO_APPROVAL_RECORD')
    check('duplicate_json_role_rejected', lambda: evidence.load_record(b'{"authority":1,"authority":2}'), 'DUPLICATE_FIELD')

    # Fictional public-byte arrays for format-negative tests. No private production identity exists.
    enrollment = copy.deepcopy(template)
    enrollment['independent_confirmation_record_id'] = 'OFFLINE-FORM-TEST-ONLY'
    enrollment['off_guest'].update(service_id='LOCAL-FIXTURE', ledger_id='LOCAL-DB',
        ledger_origin_sha256=digest(b'fake-origin'), service_identity_sha256=digest(b'fake-service'),
        fencing_evidence_sha256=digest(b'fake-fencing'), guest_and_witness_rollback_domains_separate=True)
    a = bytes([0x41]) * 32
    w = bytes([0x57]) * 32
    def form(a_key, w_key, change=None):
        values = copy.deepcopy(enrollment)
        for role, key in [('authority',a_key), ('witness',w_key)]:
            values[role].update(owner_id='TEST-'+role, organization='SOFTWARE-TEST',
                                custody_evidence_sha256=digest(b'fixture-assertion'), key_sha256=digest(key))
        if change:
            change(values)
        raw = canonical(values)
        return evidence.verify_enrollment(raw, digest(raw), a_key, w_key)
    check('candidate_key_cannot_be_issuer', lambda: form(release_key,w), 'KNOWN_NONPRODUCTION_KEY')
    check('software_key_cannot_be_witness', lambda: form(a,test_key), 'KNOWN_NONPRODUCTION_KEY')
    check('shared_issuer_witness_key', lambda: form(a,a), 'SHARED_ROLE')
    check('shared_custodian', lambda: form(a,w,lambda v:v['authority'].update(owner_id='TEST-witness')), 'SHARED_ROLE')
    check('wrong_release_scope', lambda: form(a,w,lambda v:v['scope'].update(step_count=2)), 'RELEASE_SCOPE')
    check('unconfirmed_external_fence', lambda: form(a,w,lambda v:v['off_guest'].update(guest_and_witness_rollback_domains_separate=False)), 'CUSTODY_EVIDENCE_INCOMPLETE')
    check('wrong_public_key_pin', lambda: form(a,w,lambda v:v['authority'].update(key_sha256=digest(b'wrong'))), 'KEY_BYTES_OR_PIN')

    # This key exists only in process memory and signs exactly one qualification-only reservation.
    sk = Ed25519PrivateKey.generate()
    pk = sk.public_key().public_bytes(Encoding.Raw, PublicFormat.Raw)
    binding = dict(trial_id='06I-QUAL-ONLY', nonce='12'*16, ticket_sha256=digest(b'no ticket'),
                   freeze_sha256=digest(b'freeze'), state_sha256=digest(b'fixture-state'),
                   release_manifest_sha256=digest(b'fixture-only'), edge_id=edge, boot_id='fixture-boot',
                   parent_pid=17, worker_pid=23)
    claim = dict(binding, domain=domain, reservation_seq=1, status='PERMANENTLY_RESERVED')
    envelope = dict(claim=claim, signature_hex=sk.sign(canonical(claim)).hex())
    del sk
    def verify(env=envelope, expected=binding, test_only=True):
        return evidence.verify_reservation(env,pk,digest(pk),expected,test_only=test_only)
    check('signed_qualification_reservation', lambda: needs_return(verify(), verified_reservation_sequence=1, motion_authorized=False))
    check('test_domain_refused_by_production_parser', lambda: verify(test_only=False), 'DOMAIN_OR_STATE')
    check('signed_reservation_rebound_to_other_pid', lambda: verify(expected=dict(binding,worker_pid=24)), 'RESERVATION_BINDING')
    check('tampered_signature', lambda: verify(dict(envelope,signature_hex='00'*64)), 'InvalidSignature')
    check('nonce_rebinding', lambda: verify(expected=dict(binding,nonce='34'*16)), 'RESERVATION_BINDING')
    check('excess_fields', lambda: verify(dict(envelope,claim=dict(claim,unknown=0))), 'FIELDS')

    request = dict(domain=domain, edge=edge, trial='mock-trial', nonce='mock-nonce',
                   ticket='test-digest', instance='guest-A', epoch=1, issued_at_ns=100, expires_at_ns=200)
    def reserve(ledger, changes=None, clock=150):
        return ledger.reserve(dict(request, **(changes or {})), clock)
    with tempfile.TemporaryDirectory(prefix='06I-local-fixture-') as folder:
        path = Path(folder)/'test.sqlite'
        ledger = witness.Ledger(path)
        assert ledger.fixture_fence('guest-A') == 1
        check('production_edge_refused_in_test_ledger', lambda: reserve(ledger,dict(edge=evidence.EDGE)), 'TEST_DOMAIN_REQUIRED')
        check('production_domain_refused_in_test_ledger', lambda: reserve(ledger,dict(domain=evidence.RESERVE)), 'TEST_DOMAIN_REQUIRED')
        check('not_yet_issued', lambda: reserve(ledger,clock=99), 'EXPIRED_OR_FUTURE')
        check('expiry_is_exclusive', lambda: reserve(ledger,clock=200), 'EXPIRED_OR_FUTURE')
        check('wrong_guest_instance', lambda: reserve(ledger,dict(instance='clone')), 'FENCE_STALE')
        assert ledger.fixture_fence('guest-A') == 2
        check('stale_pre_restore_epoch', lambda: reserve(ledger), 'FENCE_STALE')
        request['epoch'] = 2
        def first_insert():
            if reserve(ledger,clock=100) != 1:
                raise ValueError('FIRST_SEQUENCE')
        check('issuance_inclusive_durable_reserve', first_insert)
        ledger.close()
        ledger = witness.Ledger(path)
        def persisted():
            if ledger.state(1) != 'PERMANENTLY_RESERVED':
                raise ValueError('MISSING_COMMIT')
        check('local_close_reopen_durable_commit', persisted)
        check('repeat_reservation_refused', lambda: reserve(ledger), 'ALREADY_SPENT')
        check('same_edge_new_ticket_trial_nonce_refused', lambda: reserve(ledger,dict(trial='next',nonce='next',ticket='next')), 'ALREADY_SPENT')
        ledger.close_unknown(1)
        ledger.close()
        ledger = witness.Ledger(path)
        def permanent():
            if ledger.state(1) != 'OUTCOME_UNKNOWN_PERMANENTLY_CLOSED':
                raise ValueError('CLOSURE_MISSING')
        check('unknown_outcome_closed_after_local_reopen', permanent)
        check('no_retry_after_unknown', lambda: reserve(ledger), 'ALREADY_SPENT')
        check('repeat_close_refused', lambda: ledger.close_unknown(1), 'INVALID_CLOSE')
        ledger.close()
        path2 = Path(folder)/'test-concurrent.sqlite'
        ledger = witness.Ledger(path2)
        ledger.fixture_fence('guest-A')
        ledger.close()
        sync = Barrier(2)
        def compete(idx):
            client = witness.Ledger(path2)
            try:
                sync.wait(timeout=5)
                reserve(client,dict(epoch=1,trial=str(idx),nonce=str(idx),ticket=str(idx)))
                return 'RESERVED'
            except ValueError as exc:
                return str(exc)
            finally:
                client.close()
        def uniqueness():
            with ThreadPoolExecutor(max_workers=2) as pool:
                observed = sorted(pool.map(compete, range(2)))
            if observed != ['ALREADY_SPENT','RESERVED']:
                raise ValueError('NON_UNIQUE_RESERVATION')
        check('two_local_clients_one_edge_one_commit', uniqueness)

    expected = dict(ledger_id='test-local', instance_id='guest-A', epoch=2, reservation_seq=1,
                    reservation_sha256=digest(b'test-only-claim'),status='PERMANENTLY_RESERVED')
    def inspect(remote=None, times=(100,110)):
        return pregrant.inspect_reservation(read_remote=remote or (lambda:expected.copy()),
            expected=expected,source_monotonic_ns=iter(times).__next__,deadline_ns=120)
    def lost():
        raise ConnectionError('synthetic only')
    check('fresh_server_read_only_match', lambda: needs_return(inspect(),status='CURRENT_RECEIPT_MATCHES',motion_authorized=False))
    check('lost_witness_no_grant', lambda:inspect(lost), 'WITNESS_UNAVAILABLE_PERMANENTLY_CLOSE')
    check('stale_epoch_reply', lambda:inspect(lambda:dict(expected,epoch=1)), 'WITNESS_RESERVATION_MISMATCH')
    check('stale_guest_instance_reply', lambda:inspect(lambda:dict(expected,instance_id='cloned')), 'WITNESS_RESERVATION_MISMATCH')
    check('closed_witness_reply', lambda:inspect(lambda:dict(expected,status='OUTCOME_UNKNOWN_PERMANENTLY_CLOSED')), 'WITNESS_RESERVATION_MISMATCH')
    check('expired_before_read', lambda:inspect(times=(120,121)), 'PREGRANT_DEADLINE')
    check('expires_while_reading', lambda:inspect(times=(100,120)), 'PREGRANT_DEADLINE')
    check('clock_regression', lambda:inspect(times=(100,99)), 'PREGRANT_DEADLINE')
    accesses = [probe(Path('/etc/robot-controller/sim-vt-robust-06h')/f) for f in (
        'production-authority.pub','production-authority.sha256','production-witness.pub','production-witness.sha256','approved-trial-id')]
    accesses.extend(probe(Path(p)) for p in ['/run/robot-controller/sim-vt-robust-06h/production-witness.sock','/var/lib/robot-controller/sim-vt-robust-06h/ledger'])
    sources = [version/'trust_anchor/evidence.py',version/'off_guest_witness/fixture_ledger.py',
               version/'off_guest_witness/pregrant.py',template_path,version/'off_guest_witness/production_protocol.json',
               parent/'trust_anchor/codec.py',parent/'trust_anchor/release_candidate.pub',parent/'trust_anchor/test_witness.pub',
               manifest_path,parent/'trust_anchor/RELEASE_CANDIDATE_SIGNATURE.json',parent/'release_candidate/native/receipt.cpp',
               parent/'release_candidate/driver_native.py',parent/'independent_observer/client.py']
    return dict(schema='SIM-VT-ROBUST-06I/TRUST_SOFTWARE_REVIEW/v1',utc=datetime.now(timezone.utc).isoformat(),
                bulk_06H_fault_rerun=False,tests=tests,count=len(tests),passed=sum(t['passed'] for t in tests),
                release_sha256=digest_file(manifest_path),evidence_files=[{'path':str(p),'sha256':digest_file(p)} for p in sources],
                production_authority='UNBOUND',production_witness='NOT_DEPLOYED_OR_VERIFIED_HERE',
                real_off_guest_snapshot_fence='UNVERIFIED',production_installation_probe=accesses,
                production_ticket_created=0,production_authorization_consumed=0,service_connections=0,native_calls=0,
                ephemeral_signature_domain=domain, signing_keys_saved=0, script_sha256=digest_file(Path(__file__)),
                python=sys.version.split()[0],sqlite=sqlite3.sqlite_version,cryptography=cryptography.__version__)

if __name__ == '__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('version', type=Path)
    parser.add_argument('parent_06h', type=Path)
    args=parser.parse_args()
    receipt=run(args.version.resolve(strict=True),args.parent_06h.resolve(strict=True))
    print(json.dumps(receipt,indent=2,ensure_ascii=False))
    sys.exit(0 if receipt['passed']==receipt['count'] else 1)
