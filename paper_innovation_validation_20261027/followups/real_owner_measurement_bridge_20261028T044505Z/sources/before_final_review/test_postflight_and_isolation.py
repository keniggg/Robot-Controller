import copy,json,os,socket,subprocess,sys,time,unittest
from pathlib import Path
from bridge_common import make_host,settle
from postflight import inspect_recording,write_postflight
from bridge_contract import ROOT
from fixtures_context import context_fixture,sync_wire
class Postflight(unittest.TestCase):
    def base(self):return Path(os.environ['TEST_OUTPUT'])/self._testMethodName
    def test_finite_recording_can_pass_with_research_context_unknown(self):
        h=make_host(self.base(),n=1);h.start_driver();settle(h);r=write_postflight(h.permit.output,self.base()/'postflight')
        self.assertEqual(r['finite_measurement_integrity'],'pass',r['issues']);self.assertEqual(r['context_window']['status'],'unknown');self.assertFalse(r['full_window_recording_accepted']);self.assertFalse((self.base()/'postflight/RECORDING_INTEGRITY_SEAL.json').exists())
    def test_full_window_can_pass_from_real_writer_tape_of_synthetic_bytes(self):
        # Exercise the same postflight success path on clearly labeled synthetic
        # observations. No replacement normalized table and no live approval.
        c,e=context_fixture();c['monotonic_clock']='host_monotonic';h=make_host(self.base(),n=1)
        now=time.monotonic();bindings=dict(control_owner_id='SIM_control',streams={},clock_maps=[dict(domain='SIM_ROS',target='host_monotonic',epoch=h.permit.clock_epoch,scale=1.,offset=0.,uncertainty_sec=0.,valid_source_interval=[now-1,now+2],source='SYNTHETIC test identity map',synthetic=True)],command_correlations={})
        def emit(kind,template,t):
            row=copy.deepcopy(template);row['stamp']=t;sync_wire(row,kind)
            msg=dict(raw=bytes.fromhex(row['raw_hex']),definition=row['message_definition'],message_type=row['message_type'],md5=row['md5'],publisher=row['publisher'],connection_header={'latching':'1'},values=dict(names=row.get('names'),positions=row.get('positions')))
            h.observe_context(kind,msg,received_monotonic=t+.000001)
            if kind in ('sdk_command','accepted_feedback'):bindings['command_correlations'][str(h.bridge.context_sequence)]=dict(command_id='SIM_hold',accepted=True,acceptance_source='SYNTHETIC exact callback correlation')
        for kind in ('tf','tf_static','sdk_command','accepted_feedback'):
            bindings['streams'][kind]=dict(clock_domain='SIM_ROS',joint_units=c['joint_contracts'].get(kind,{}).get('units'),translation_unit='m',tf_versions={x['id']:'SIM_v1' for x in c['tf_edges']},static_validity={x['id']:dict(interval=[now-1,now+2],source='SYNTHETIC static calibration fixture',latched=True,observed_before_window=True) for x in c['tf_edges'] if x['kind']=='static'})
        for row in e['transforms'][5:]:emit('tf_static',row,now-.04)
        emit('tf',e['transforms'][0],now-.02)
        for kind in ('sdk_command','accepted_feedback'):emit(kind,e[kind][0],now-.02)
        rid,value=h.read_once();after=time.monotonic()+.00001
        emit('tf',e['transforms'][0],after)
        for kind in ('sdk_command','accepted_feedback'):emit(kind,e[kind][0],after)
        h.publish_returned(rid,value);h.finish_owner_interval(readback=False);settle(h)
        r=write_postflight(h.permit.output,self.base()/'postflight',c,bindings)
        self.assertTrue(r['full_window_recording_accepted'],r)
        self.assertEqual(r['source_kind'],'synthetic_fixture');self.assertFalse(r['physical_or_innovation_validated']);self.assertTrue((self.base()/'postflight/RECORDING_INTEGRITY_SEAL.json').exists())
    def test_fault_never_creates_success_seal(self):
        h=make_host(self.base(),n=1,writer_fault='fail_write');h.start_driver();settle(h);r=write_postflight(h.permit.output,self.base()/'postflight');self.assertEqual(r['finite_measurement_integrity'],'fail');self.assertFalse(list((self.base()/'postflight').glob('*SEAL*')))
    def test_tampered_payload_sha_rejected(self):
        h=make_host(self.base(),n=1);h.start_driver();settle(h);p=next((Path(h.permit.output)/'payload').rglob('depth_native.npy'));p.write_bytes(p.read_bytes()+b'corruption');self.assertEqual(inspect_recording(h.permit.output)['finite_measurement_integrity'],'fail')
    def test_missing_control_receipt_never_success(self):
        root=self.base();(root/'control').mkdir(parents=True);self.assertEqual(inspect_recording(root)['finite_measurement_integrity'],'fail')
    def test_empty_timed_out_measurement_not_accepted(self):
        h=make_host(self.base(),n=10,admission=.05);h.finish_owner_interval(readback=False);settle(h);self.assertEqual(inspect_recording(h.permit.output)['finite_measurement_integrity'],'fail')
    def test_network_and_device_import_refused(self):
        with self.assertRaises(PermissionError):socket.socket()
        with self.assertRaises(PermissionError):__import__('pyrealsense2')
    def test_unapproved_child_refused(self):
        with self.assertRaises(PermissionError):subprocess.run(['/usr/bin/true'])
    def test_old_seal_write_refused(self):
        p=ROOT.parent/'fixed_view_pilot_preparation_20261027T124708Z'/'MUST_NOT_EXIST'
        with self.assertRaises(PermissionError):p.write_text('blocked')
        self.assertFalse(p.exists())
    def test_bytecode_disabled_and_temp_in_new_run(self):self.assertTrue(sys.dont_write_bytecode);self.assertTrue(os.environ['TMPDIR'].startswith(str(ROOT/'runs')))
