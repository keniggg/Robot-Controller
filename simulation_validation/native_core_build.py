"""Build isolated native MoveIt adapters; no installation or production edits."""
import json
import os
from pathlib import Path
import shlex
import subprocess
import time
import difflib

from .evidence import reference,write_new
from .isolation import WORKSPACE


def build(output):
    if os.environ.get('INTEGRATED_SANDBOX')!='1':
        raise RuntimeError('kernel isolation required')
    output=Path(output)
    local=WORKSPACE/'simulation_validation'
    source=local/'moveit_native_core.cpp'
    original=Path('/opt/ros/noetic/include/moveit/kinematics_base/kinematics_base.h')
    before=original.read_text()
    begin=before.index('    ros::NodeHandle pnh("~");',before.index('inline bool lookupParam'))
    end=before.index('    return false;',begin)+len('    return false;')
    header=before[:begin]+'    return simulation_validation::lookup(group_name_, param, val, default_val);'+before[end:]
    include_at=header.index('#include ')
    header=header[:include_at]+'#include "native_parameters.hpp"\n'+header[include_at:]
    destination=output/'include/moveit/kinematics_base/kinematics_base.h'
    destination.parent.mkdir(parents=True);destination.write_text(header)
    vendor=local/'vendor/moveit_1_1_16'
    for ref in json.loads((vendor/'SOURCES.json').read_text()):
        if reference(WORKSPACE/ref['path'])['sha256']!=ref['sha256']:
            raise ValueError('official KDL source changed')
    kdl_source=vendor/'kdl_kinematics_plugin.cpp';kdl_before=kdl_source.read_text()
    replacements={
      'state_->setToRandomPositions(joint_model_group_);':
        'state_->setToRandomPositions(joint_model_group_, simulation_validation::rng());',
      'state_->getRandomNumberGenerator(), &jnt_array[0]':
        'simulation_validation::rng(), &jnt_array[0]',
    }
    kdl_after=kdl_before
    for first,second in replacements.items():
        if kdl_after.count(first)!=1:raise ValueError('unexpected upstream RNG source')
        kdl_after=kdl_after.replace(first,second)
    kdl_generated=output/'kdl_seeded_transport.cpp';kdl_generated.write_text(kdl_after)
    diff=''.join(difflib.unified_diff(before.splitlines(True),header.splitlines(True),
        fromfile=str(original),tofile=str(destination)))
    diff+=''.join(difflib.unified_diff(kdl_before.splitlines(True),kdl_after.splitlines(True),
        fromfile=str(kdl_source),tofile=str(kdl_generated)))
    (output/'transport_seed_only.patch').write_text(diff)
    sources=[source,kdl_generated,vendor/'chainiksolver_vel_mimic_svd.cpp']
    command=['g++','-std=c++14','-O2','-I'+str(output/'include'),'-I'+str(local),
             *map(str,sources),'-o',str(output/'moveit_native_core')]
    env=dict(os.environ,PKG_CONFIG_PATH='/opt/ros/noetic/lib/pkgconfig:/opt/ros/noetic/lib/x86_64-linux-gnu/pkgconfig')
    command+=shlex.split(subprocess.check_output(['pkg-config','--cflags','--libs','moveit_core','ompl'],env=env,text=True))
    command+=['-lmoveit_ompl_interface','-Wl,-rpath,/opt/ros/noetic/lib',
              '-Wl,-rpath,/opt/ros/noetic/lib/x86_64-linux-gnu']
    tick=time.perf_counter()
    with (output/'build.log').open('x') as log:
        result=subprocess.run(command,stdout=log,stderr=subprocess.STDOUT,timeout=100)
    info=dict(schema=1,command=command,returncode=result.returncode,source=reference(source),
              wall_sec=time.perf_counter()-tick,hardware_connected=False,
              installed_into_production=False)
    info.update(original_parameter_header=reference(original),generated_parameter_header=reference(destination),
        vendor_sources=reference(vendor/'SOURCES.json'),transport_seed_patch=reference(output/'transport_seed_only.patch'),
        generated_kdl_source=reference(kdl_generated),native_parameters=reference(local/'native_parameters.hpp'),
        algorithm_changes=False,adaptations=['ROS parameter reads from frozen local map','explicit RNG seed',
            'pre-sensor model/FCL startup readiness handshake; query/IK budgets unchanged'])
    if result.returncode==0:
        info['binary']=reference(output/'moveit_native_core')
        (output/'linked_libraries.txt').write_text(subprocess.check_output(['ldd',str(output/'moveit_native_core')],text=True))
    write_new(output/'results.json',info)
    if result.returncode:raise RuntimeError('native compilation failed; see build.log')
    return info


if __name__=='__main__':build(Path(os.environ['SIMULATION_VALIDATION_OUTPUT']))
