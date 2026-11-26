"""Bind the planner and its read-only endpoint distance query to the new measured snapshot."""
from pathlib import Path
import difflib
import json
import os
import shutil
import subprocess
import sys
import hashlib
from native_prepare import BASE,ROOT,B0,BUILD,CONF,stage_isolation,sha,ref,read,save

SOURCE=ROOT/'audit/init/independent_camera_settled/observed_start.json'
PREVIOUS=ROOT.parent/'SIM-VT-OBSPOSE-02_20261122T090810Z_26f7d7'
CPP_QUERY = r'''
    else if(operation=="query_endpoint_pairs"){
      // Supplementary read-only diagnostic. The original unmodified valid() call owns endpoint admission.
      const auto q=values(input.get_child("positions"),6);
      moveit::core::RobotState probe(state);
      probe.setJointGroupPositions(group,q);
      probe.update();
      out.put("endpoint_valid",valid(probe));
      out.put("within_mechanical_bounds",probe.satisfiesBounds(0.));
      collision_detection::CollisionRequest collision_req;
      collision_req.contacts=true; collision_req.max_contacts=200;collision_req.max_contacts_per_pair=1;
      collision_detection::CollisionResult collisions;
      scene.checkCollision(collision_req,collisions,probe,acm);
      ptree contacts;
      for(const auto& hit:collisions.contacts){
        ptree row;row.put("a",hit.first.first);row.put("b",hit.first.second);
        if(!hit.second.empty())row.put("penetration_m",hit.second.front().depth);
        contacts.push_back({"",row});
      }
      out.add_child("endpoint_contacts",contacts);
      collision_detection::DistanceRequest dq;
      dq.acm=&acm;
      dq.type=collision_detection::DistanceRequestTypes::SINGLE;
      for(const std::string scope : {"world","self"}){
        collision_detection::DistanceResult distances;
        if(scope=="world")scene.getCollisionEnv()->distanceRobot(dq,distances,probe);
        else scene.getCollisionEnvUnpadded()->distanceSelf(dq,distances,probe);
        ptree pairs;
        for(const auto& pair:distances.distances){
          for(const auto& d:pair.second) {
            ptree row;row.put("a",d.link_names[0]);row.put("b",d.link_names[1]);row.put("distance_m",d.distance);
            pairs.push_back({"",row});
          }
        }
        out.add_child(scope+"_pair_distances",pairs);
        out.put(scope+"_min_m",distances.minimum_distance.distance);
        out.put(scope+"_min_a",distances.minimum_distance.link_names[0]);out.put(scope+"_min_b",distances.minimum_distance.link_names[1]);
      }
      out.add_child("tool0_endpoint",transform_json(probe.getGlobalLinkTransform("tool0")));
      out.add_child("endpoint_measured_finger_full_readback",state_json(probe));
    }
'''


def main():
    iso=read(SOURCE.parent/'isolation_result.json'); check=read(SOURCE.parent/'readback.json')
    measured=read(SOURCE)
    settled=ROOT/'raw/independent_settled'
    assert iso['passed'] and check['passed'] and check['active_support'] and check['original_state']['sha256']==sha(settled/'physically_settled_initial_state.json')
    assert check['current']['sha256']==sha(SOURCE)
    prior=read(PREVIOUS/'audit/init/independent_camera_settled/observed_start.json')
    assert measured['source_group_id']!=prior['source_group_id'] and measured['source_group_id'].startswith(ROOT.name)
    traj=settled/'trajectory.jsonl'
    with traj.open() as stream:
        samples=[json.loads(line) for line in stream]
    support=read(settled/'settling_result.json')
    assert support['passed'] and samples[0]['step']==0 and samples[-1]['step']==support['steps'] and len(samples)==support['steps']+1
    save(ROOT/'kinematics/current_support_source.json',dict(source=ref(SOURCE),settled_original=ref(settled/'physically_settled_initial_state.json'),
        original_guard=ref(settled/'settling_result.json'),raw_trajectory=ref(traj),independent_readback=ref(SOURCE.parent/'readback.json'),
        step_count=support['steps'],stable_window=[support['stable_window_step_start'],support['stable_window_step_end']],
        active_start_step=support['first_active_step'],support_force_n=check['support_force_up_n'],qpos=measured['qpos'],
        ctrl=measured['ctrl'],integration_f64le_sha256=measured['integration_f64le_sha256'],
        previous=ref(PREVIOUS/'audit/init/independent_camera_settled/observed_start.json'),
        previous_state_f64le_sha256=prior['integration_f64le_sha256'],exact_F64LE_equivalence=prior['integration_f64le_sha256']==measured['integration_f64le_sha256'],
        independent_physics_source=measured['source_group_id'],previous_group=prior['source_group_id'],read_previous_state_for_initialization=False,
        formal_exposures=0,rendered_rasters=0,hardware=0,gripper_closing=0,trajectory_execution=False))
    BUILD.mkdir()
    orig=read(B0/'build_receipt.json')
    parent=BASE/orig['source']['path']
    assert sha(parent)==orig['source']['sha256']
    code=parent.read_text()
    default_sha='00b5668d081d51312229c7e9213335aa89ac4907482dfadd5e62a7bc14af50f2'
    initial_step='archived.get<unsigned>("source_step")==128 && archived.get<double>("simulation_time_s")==0.25600000000000017'
    expr='archived.get<unsigned>("source_step")==%d && archived.get<double>("simulation_time_s")==%.17g'%(measured['source_step'],measured['simulation_time_s'])
    assert code.count(default_sha)==1 and code.count(initial_step)==1
    marker='    else if(operation=="verify_references"){'
    assert code.count(marker)==1
    code=code.replace(default_sha,sha(SOURCE)).replace(initial_step,expr).replace(marker,CPP_QUERY+marker)
    allow='op=="verify_references","unsupported operation in research binary"'
    assert code.count(allow)==1
    code=code.replace(allow,'op=="verify_references" || op=="query_endpoint_pairs","unsupported operation in research binary"')
    new=BUILD/'native_measured.cpp'
    new.write_text(code)
    with (BUILD/'delta.patch').open('x') as f:
        f.writelines(difflib.unified_diff(parent.read_text().splitlines(keepends=True),code.splitlines(keepends=True),fromfile=parent.name,tofile=new.name))
    obj=BUILD/'native_measured.o';exe=BUILD/'native_measured'
    changes={str(parent):str(new),str(B0/'obj/native_anchor.o'):str(obj),str(B0/'native_anchor_independent'):str(exe)}
    commands=[]
    for n in [0,3]:
        command=[changes.get(x,x) for x in orig['commands'][n]];commands.append(command)
        with (BUILD/('build_%d.log'%n)).open('xb') as f:
            subprocess.run(command,cwd=BUILD,env={**os.environ,'TMPDIR':str(BUILD)},stdout=f,stderr=subprocess.STDOUT,check=True,timeout=210)
    save(BUILD/'build.json',dict(source=ref(new),binary=ref(exe),prior_source=ref(parent),diff=ref(BUILD/'delta.patch'),measured_exact=ref(SOURCE),commands=commands,
        auxiliary_query_alters_acm=False,original_planner_validity_unchanged=True))
    stage_isolation()


if __name__=='__main__':
    main()

