"""Compile only the isolated read-only FCL reporting wrapper. Never used as planner or permission."""
import difflib,hashlib,json,os,subprocess,sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
OLD=ROOT.parent/'SIM-VT-OBSPOSE-03_20261122T093211Z_dc1228'
src=OLD/'source_snapshot/native_build'
dst=ROOT/'candidate_trajectories/native_readonly_r2'
def sha(p): return hashlib.sha256(p.read_bytes()).hexdigest()
def main():
    source=src/'native_measured.cpp'; meta=json.loads((src/'build.json').read_bytes())
    assert sha(source)==meta['source']['sha256']
    code=source.read_text(); marker='    else if(operation=="query_endpoint_pairs"){'
    diag=r'''
    else if(operation=="inspect_archived_or_counterfactual_states"){
      // Output only: arbitrary observed/counterfactual state. This operation provides no plan/authorization.
      const auto& rows=input.get_child("states");require(rows.size() && rows.size()<=2000,"invalid diagnostic batch count");
      const bool detailed=input.get<bool>("detailed",false);
      ptree results;
      moveit::core::RobotState probe(state);
      for(const auto& x:rows){
        auto q=values(x.second,8);std::vector<double> arm(q.begin(),q.begin()+6);
        probe.setJointGroupPositions(group,arm);probe.setVariablePosition(left,q[6]);probe.setVariablePosition(right,q[7]);probe.update();
        require(probe.getVariablePosition(left)==q[6] && probe.getVariablePosition(right)==q[7],"two finger readback mismatch");
        ptree row;row.put("bounds",probe.satisfiesBounds(0.));row.add_child("q8_readback",numbers(q.data(),q.size()));
        collision_detection::CollisionRequest req;req.contacts=true;req.max_contacts=40;req.max_contacts_per_pair=4;
        collision_detection::CollisionResult hits;scene.checkCollision(req,hits,probe,acm);
        row.put("collision",hits.collision);ptree pairs;
        for(const auto& v:hits.contacts){ptree p;p.put("a",v.first.first);p.put("b",v.first.second);
          double d=0;for(const auto& h:v.second)d=std::max(d,h.depth);p.put("depth",d);pairs.push_back({"",p});}
        row.add_child("contacts",pairs);
        if(!hits.collision){
          collision_detection::DistanceRequest reqd;reqd.acm=&acm;reqd.type=detailed ? collision_detection::DistanceRequestTypes::SINGLE : collision_detection::DistanceRequestTypes::GLOBAL;
          collision_detection::DistanceResult w,s;scene.getCollisionEnv()->distanceRobot(reqd,w,probe);scene.getCollisionEnvUnpadded()->distanceSelf(reqd,s,probe);
          row.put("world",w.minimum_distance.distance);row.put("self",s.minimum_distance.distance);
          row.put("world_a",w.minimum_distance.link_names[0]);row.put("world_b",w.minimum_distance.link_names[1]);
          if(detailed)for(const auto& pair:w.distances){for(const auto& dist:pair.second){
            auto a=dist.link_names[0],b=dist.link_names[1];
            if((a=="Link8" && b=="diagnostic_target")||(b=="Link8"&&a=="diagnostic_target")) row.put("link8_carton",dist.distance);
          }}
        }results.push_back({"",row});
      }
      out.put("diagnostic_only",true);out.put("planning_permission",false);out.add_child("rows",results);
    }
'''
    assert code.count(marker)==1
    code=code.replace(marker,diag+marker)
    positional='const auto& size=x.second.first;const auto pose=object_transform(x.second.second);'
    assert code.count(positional)==1
    code=code.replace(positional,'const auto& size=x.second.first; const auto pose=(x.first=="diagnostic_target" && input.get_child_optional("carton_pose")) ? object_transform(values(input.get_child("carton_pose"),16)) : object_transform(x.second.second);')

    first=code.index('      require(op=="check"');last=code.index('\n',first)
    code=code[:first]+'      require(op=="inspect_archived_or_counterfactual_states","read-only diagnostic operation required");'+code[last:]
    dst.mkdir()
    cpp=dst/'native_measured.cpp';cpp.write_text(code)
    (dst/'delta.patch').write_text(''.join(difflib.unified_diff(source.read_text().splitlines(True),code.splitlines(True),fromfile=str(source),tofile=str(cpp))))
    commands=[]
    for k,command in enumerate(meta['commands']):
        cmd=[x.replace(str(src),str(dst)) for x in command]
        with (dst/('build%d.log'%k)).open('wb') as f:subprocess.run(cmd,cwd=dst,env={**os.environ,'TMPDIR':str(dst)},stdout=f,stderr=subprocess.STDOUT,check=True)
        commands.append(cmd)
    (dst/'build.json').write_text(json.dumps(dict(commands=commands,source_sha256=sha(source),wrapper_sha256=sha(cpp),executable_sha256=sha(dst/'native_measured'),original_native_binary_sha256=sha(src/'native_measured'),only_operation='inspect_archived_or_counterfactual_states',no_rebuild_moveit_fcl_mujoco_or_model=True),indent=2))
if __name__=='__main__':main()

