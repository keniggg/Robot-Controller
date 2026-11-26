"""Scope the already-validated native OBS planner to ANCHOR no-motion queries."""
import difflib
import hashlib
import json
import os
from pathlib import Path
import shlex
import subprocess
import time

HERE = Path(__file__).resolve().parent
BASE = Path('/home/zhuyupei/ssd_data/大论文/E01_P0-P3_20261116/versions')
REUSE=BASE/'SIM-REUSE-01_20261119T012026Z_3b8ebc/source_snapshot/.worktrees/protocol-v3-upgrade/simulation_validation'
PARENT=BASE/'SIM-VT-OBS-PILOT-01_20261120T050147Z_7a7d2f/source/native/native_obs.cpp'
NATIVE_BUILD=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_cuda_campaign_20261107T093118Z/native_build_r217')


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def source():
    original=PARENT.read_text()
    text=original
    def edit(old,new):
        nonlocal text
        if text.count(old)!=1:
            raise ValueError('Cannot uniquely adapt previous native source: '+old)
        text=text.replace(old,new)
    edit('state.setJointGroupPositions(group,start);','''state.setJointGroupPositions(group,start);''')
    edit('scene.setCurrentState(state);out.add_child("actual_start_readback",state_json(state));','''scene.setCurrentState(state);out.add_child("actual_start_readback",state_json(state));
    const std::string operation=input.get<std::string>("operation");
    if(operation=="plan_post_anchor"){
      start=values(input.get_child("anchor_start"),6);state.setJointGroupPositions(group,start);state.update();
      out.put("segment_start_is_planned_anchor_state",true);
    } else require(!input.get_child_optional("anchor_start"),"only explicit post-anchor component may change planning segment start");
    out.add_child("segment_start_readback",state_json(state));''')
    edit('std::string operation=input.get<std::string>("operation");out.put("start_valid",valid(state));',
         'out.put("start_valid",valid(state));')
    edit('}else if(operation=="plan"){','}else if(operation=="plan" || operation=="plan_post_anchor"){')
    edit('require(op=="check" || op=="plan" || op=="verify_references","unsupported operation in research binary");',
         'require(op=="check" || op=="plan" || op=="ik" || op=="plan_post_anchor" || op=="verify_references","unsupported operation in research binary");')
    edit('out.add_child("solution_tool0_transform",transform_json(state.getGlobalLinkTransform("tool0")));}',
         'out.add_child("solution_tool0_transform",transform_json(state.getGlobalLinkTransform("tool0")));out.add_child("solution_full_state_readback",state_json(state));}')
    edit('    else if(operation=="ik"){','''    else if(operation=="ik"){
      require(out.get<bool>("start_valid"),"actual start failed before native IK");''')
    output=HERE/'native_anchor.cpp'
    output.write_text(text)
    (HERE/'native_anchor_source.patch').write_text(''.join(difflib.unified_diff(original.splitlines(True),
        text.splitlines(True),fromfile=str(PARENT),tofile=output.name)))
    return output


def build():
    path=source()
    vendor=REUSE/'vendor/moveit_1_1_16'
    kdl=NATIVE_BUILD/'kdl_seeded_transport.cpp'
    chain=vendor/'chainiksolver_vel_mimic_svd.cpp'
    env=dict(os.environ,PKG_CONFIG_PATH='/opt/ros/noetic/lib/pkgconfig:/opt/ros/noetic/lib/x86_64-linux-gnu/pkgconfig')
    includes=['-I'+str(NATIVE_BUILD/'include'),'-I'+str(REUSE)]
    cflags=shlex.split(subprocess.check_output(['pkg-config','--cflags','moveit_core','ompl'],env=env,text=True))
    lflags=shlex.split(subprocess.check_output(['pkg-config','--libs','moveit_core','ompl'],env=env,text=True))
    library=['-lmoveit_ompl_interface','-lcrypto','-Wl,-rpath,/opt/ros/noetic/lib','-Wl,-rpath,/opt/ros/noetic/lib/x86_64-linux-gnu']
    binary=HERE/'native_anchor'
    watched=(PARENT,kdl,chain,REUSE/'native_parameters.hpp',NATIVE_BUILD/'include/moveit/kinematics_base/kinematics_base.h')
    commands=[['g++','-std=c++14','-O1',*includes,*cflags,'-c',str(s),'-o',str(HERE/(s.stem+'.o'))] for s in (path,kdl,chain)]
    cmd=['g++',*[c[-1] for c in commands],'-o',str(binary),*lflags,*library]
    tick=time.monotonic()
    with (HERE/'native_anchor_build.log').open('w') as log:
        processes=[subprocess.Popen(c,stdout=log,stderr=subprocess.STDOUT) for c in commands]
        results=[p.wait(timeout=100) for p in processes]
        if not any(results):
            results.append(subprocess.run(cmd,stdout=log,stderr=subprocess.STDOUT,timeout=45).returncode)
    receipt=dict(commands=commands+[cmd],returncodes=results,wall_sec=time.monotonic()-tick,
        source_sha256=sha(path),parent_and_frozen_sources={str(p):sha(p) for p in watched},
        binary_sha256=sha(binary) if not any(results) else None,production_written=False,
        scope='no network, rehearsal engine, or control calls; archived geometry and native FK/IK/FCL/OMPL/IPTP only')
    (HERE/'native_anchor_build_receipt.json').write_text(json.dumps(receipt,ensure_ascii=False,indent=2)+'\n')
    if any(results):
        raise RuntimeError('NATIVE_ANCHOR_BUILD_FAILED')


if __name__=='__main__':
    build()
