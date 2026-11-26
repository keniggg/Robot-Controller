"""Source-bound level-one NPZ storage; actual sensor arrays remain bit exact."""
import inspect
import json
import os
from pathlib import Path
import time
import zipfile
import zlib

from .evidence import checked_path, reference

MANIFEST_KEY='sensor_stream_codec_record'
KIND='isolated_sensor_stream_codec_record'
POLICY='npz_deflate_level1_v1'
SOURCE_NAMES=('sensor_stream_codec_policy.py','sensor_stream.py','live_telemetry.py')
SOURCE_DIRECTORY=Path(__file__).resolve().parent


def _need(value,message):
    if not value:raise ValueError(message)


def _ref(value):
    _need(isinstance(value,dict) and set(value)=={'path','sha256'},'exact codec reference required')
    p=Path(value['path'])
    _need(p.is_absolute() and p.resolve(strict=True)==p and p.is_file(),'canonical codec reference required')
    return checked_path(value)


def _stack():
    import numpy as np
    return dict(numpy_version=np.__version__,numpy_module=reference(np.__file__),
        numpy_savez_source=reference(inspect.getsourcefile(inspect.unwrap(np.savez_compressed))),
        numpy_format_source=reference(inspect.getsourcefile(np.lib.format.write_array)),
        zipfile_source=reference(zipfile.__file__),zlib_runtime_version=zlib.ZLIB_RUNTIME_VERSION)


def record_for_current_runtime(storage_binding):
    """Host preparation returns only data; use the isolated interpreter (-s)."""
    return dict(schema=1,kind=KIND,policy=POLICY,compression_level=1,
        hardware_connected=False,production_files_modified=False,storage_binding=dict(storage_binding),
        source_files={str(SOURCE_DIRECTORY/n):reference(SOURCE_DIRECTORY/n)['sha256'] for n in SOURCE_NAMES},
        numerical_stack=_stack())


def selected_policy():
    name=os.environ.get('INTEGRATED_SOURCE_MANIFEST')
    if name is None:return None
    path=Path(name)
    _need(path.is_absolute() and path.resolve(strict=True)==path,'canonical codec manifest required')
    _need(path.stat().st_size<=16*1024**2,'bounded codec manifest required')
    manifest=json.loads(path.read_bytes())
    selected=manifest.get(MANIFEST_KEY)
    if selected is None:return None
    _need('sensor_stream_storage_record' not in manifest,'codec and hardlink storage policies cannot be combined')
    _need(os.environ.get('INTEGRATED_SANDBOX')=='1','codec policy requires kernel isolation')
    host=os.environ.get('INTEGRATED_HOST_NET_NS');current=os.readlink('/proc/self/ns/net')
    _need(host and current and host!=current,'codec policy requires private network namespace')
    record_path=_ref(selected)
    _need(record_path.stat().st_size<=32768,'bounded codec record required')
    record=json.loads(record_path.read_bytes())
    _need(set(record)=={'schema','kind','policy','compression_level','hardware_connected',
        'production_files_modified','storage_binding','source_files','numerical_stack'},'codec record fields differ')
    _need(type(record['schema']) is int and record['schema']==1 and record['kind']==KIND
        and record['policy']==POLICY and type(record['compression_level']) is int and record['compression_level']==1
        and record['hardware_connected'] is False and record['production_files_modified'] is False,
        'unsupported codec record')
    canonical=manifest['canonical_source_sha256']
    _need(set(record['source_files'])=={str(SOURCE_DIRECTORY/n) for n in SOURCE_NAMES},'codec source allowlist differs')
    for ref in [selected]+[dict(path=p,sha256=h) for p,h in record['source_files'].items()]:
        _need(canonical.get(ref['path'])==ref['sha256'],'codec source not manifest-bound');_ref(ref)
    _need(record['numerical_stack']==_stack(),'codec numerical stack differs')
    root=Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    _need(root.is_absolute() and root.resolve(strict=True)==root,'actual codec output required')
    alias=json.loads((root/'storage_alias.json').read_bytes());binding=record['storage_binding'];s=root.stat()
    _need(binding.get('backend')=='ssd' and binding.get('filesystem_type')=='ext4'
        and isinstance(binding.get('filesystem_uuid'),str) and binding['filesystem_uuid'],
        'verified SSD/ext4 codec binding required')
    _need(alias.get('host_path')==str(root) and alias.get('physical_storage_binding')==binding
        and alias.get('same_physical_output') is True and alias.get('copy_or_fallback') is False
        and alias.get('device')==s.st_dev and alias.get('inode')==s.st_ino,'codec storage alias differs')
    # Source bytes, record bytes and the numerical stack are checked once here.
    # run_isolated also verifies all frozen source bytes before and after the
    # child. Packet writes retain their original SHA/readback checks; no full
    # manifest rehash is added to each captured frame.
    return CodecPolicy(selected,record,root,s.st_dev)


class CodecPolicy:
    def __init__(self,record_ref,record,root,device):
        import numpy as np
        self.record_ref=dict(record_ref);self.record=record;self.root=root;self.device=device
        self.callables=(np.asanyarray,np.asarray,np.lib.format.write_array,zipfile.ZipFile,
            zipfile.ZipFile.open,zipfile.ZipFile.close,zlib.compressobj)

    def _current_writer(self):
        import numpy as np
        current=(np.asanyarray,np.asarray,np.lib.format.write_array,zipfile.ZipFile,
            zipfile.ZipFile.open,zipfile.ZipFile.close,zlib.compressobj)
        _need(all(a is b for a,b in zip(current,self.callables)),'active codec writer changed')

    def write_npz(self,path,arrays):
        import numpy as np
        self._current_writer();path=Path(path);directory=path.parent
        _need(path.name=='sensor.npz' and directory.is_absolute() and self.root in directory.parents
            and directory.resolve(strict=True)==directory and directory.stat().st_dev==self.device,
            'codec destination escapes actual SSD output')
        began=time.perf_counter_ns()
        # This is the same NumPy NPZ member layout/order and write_array call
        # as its original _savez. Only the explicitly selected deflate level
        # differs. No temporary images, array cast, pickle or shared alias.
        with zipfile.ZipFile(path,mode='x',compression=zipfile.ZIP_DEFLATED,compresslevel=1) as archive:
            for key,value in arrays.items():
                with archive.open(key+'.npy','w',force_zip64=True) as member:
                    np.lib.format.write_array(member,np.asanyarray(value),allow_pickle=False)
        return time.perf_counter_ns()-began

    def verify_readback(self,arrays,metadata,restored):
        import numpy as np
        self._current_writer();actual_meta,actual_arrays=restored
        _need(actual_meta==metadata and tuple(actual_arrays)==tuple(arrays),'codec packet metadata/order differs')
        for key,expected in arrays.items():
            expected=np.asarray(expected)
            actual=actual_arrays[key]
            _need(actual.dtype==expected.dtype and actual.shape==expected.shape
                and actual.tobytes(order='C')==expected.tobytes(order='C'),
                'codec changed sensor array bytes: '+key)
