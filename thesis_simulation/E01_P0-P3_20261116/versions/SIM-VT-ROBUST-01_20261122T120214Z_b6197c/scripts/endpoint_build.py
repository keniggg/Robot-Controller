"""Extend the previous read-only logger with measured scene geometry and collision pair observations."""
from pathlib import Path
import json,hashlib,subprocess,os,difflib
D=Path(__file__).resolve().parents[1];T=D.parent/'SIM-VT-OBSPOSE-03-TRACK-DIAG-01_20261122T103208Z_b1f984'
OLD=T/'candidate_trajectories/native_readonly_r2'; OUT=D/'collision_analysis/endpoint_native'
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
s=(OLD/'native_measured.cpp').read_text()
old=json.loads((OLD/'build.json').read_bytes());assert sha(OLD/'native_measured.cpp')==old['wrapper_sha256']
s=s.replace('#include <fcl/config.h>','#include <fcl/config.h>\n#include <moveit/collision_detection_fcl/collision_common.h>\n#include <fcl/narrowphase/distance.h>')
a=s.index('      const bool detailed=');b=s.index('      out.put("diagnostic_only"',a)
s=s[:a]+r'''
      require(!input.get_child_optional("carton_pose"),"scene pose is frozen for endpoint inspection");
      const bool detailed=input.get<bool>("detailed",true);
      const bool include_worst=input.get<bool>("include_global",true);
      std::vector<std::string> fingers={"Link7","Link8"};
      const std::vector<std::string> objects={"carton_work_support","diagnostic_target"};
      std::map<std::string,collision_detection::FCLGeometryConstPtr> native_geo;
      for(const auto& name:fingers){
        const auto* link=model->getLinkModel(name);require(link && link->getShapes().size()==1,"single original finger mesh");
        native_geo[name]=collision_detection::createCollisionGeometry(link->getShapes()[0],link,0);
      }
      for(const auto& name:objects){
        auto obj=scene.getWorld()->getObject(name);require(obj && obj->shapes_.size()==1,"single world shape");
        native_geo[name]=collision_detection::createCollisionGeometry(obj->shapes_[0],obj.get());
      }
      ptree results;
      moveit::core::RobotState probe(state);
      for(const auto& x:rows){
        auto q=values(x.second,8);std::vector<double> arm(q.begin(),q.begin()+6);
        probe.setJointGroupPositions(group,arm);probe.setVariablePosition(left,q[6]);probe.setVariablePosition(right,q[7]);probe.update();
        std::vector<double> actual;for(const auto& n:names)actual.push_back(probe.getVariablePosition(n));
        require(actual==q,"native q8 readback mismatch");
        ptree row;row.put("bounds",probe.satisfiesBounds(0.));row.add_child("q8_readback",numbers(actual.data(),8));
        collision_detection::CollisionRequest req;req.contacts=true;req.max_contacts=10000;req.max_contacts_per_pair=32;
        collision_detection::CollisionResult hits;scene.checkCollision(req,hits,probe,acm);
        row.put("collision",hits.collision);ptree contacts;std::map<std::pair<std::string,std::string>,double> depth;
        double world_pen=-1,self_pen=-1;std::pair<std::string,std::string> world_key,self_key;
        for(const auto& v:hits.contacts){
          auto labels=v.first;double dep=0;for(const auto& h:v.second)dep=std::max(dep,h.depth);
          ptree p;p.put("a",labels.first);p.put("b",labels.second);p.put("depth",dep);p.put("n",v.second.size());contacts.push_back({"",p});
          depth[labels]=dep;depth[{labels.second,labels.first}]=dep;
          if(world.count(labels.first)||world.count(labels.second)){if(dep>world_pen){world_pen=dep;world_key=labels;}}
          else if(dep>self_pen){self_pen=dep;self_key=labels;}
        }
        row.add_child("contacts",contacts);
        if(include_worst){
          for(bool is_world:{true,false}){
            std::string lab=is_world?"world":"self";double pen=is_world?world_pen:self_pen;
            if(pen>=0){auto k=is_world?world_key:self_key;row.put(lab,-pen);row.put(lab+"_a",k.first);row.put(lab+"_b",k.second);}
            else {
              collision_detection::DistanceRequest rq;rq.acm=&acm;rq.type=collision_detection::DistanceRequestTypes::GLOBAL;
              collision_detection::DistanceResult res;
              if(is_world)scene.getCollisionEnv()->distanceRobot(rq,res,probe);
              else scene.getCollisionEnvUnpadded()->distanceSelf(rq,res,probe);
              require(res.minimum_distance.distance>=0,"missing native contact for nonpositive global distance");
              row.put(lab,res.minimum_distance.distance);row.put(lab+"_a",res.minimum_distance.link_names[0]);row.put(lab+"_b",res.minimum_distance.link_names[1]);
            }
          }
        }
        if(detailed){
          ptree distances;
          for(auto& l:fingers)for(auto& obj:objects){
            collision_detection::AllowedCollision::Type allowed;
            require(!acm.getAllowedCollision(l,obj,allowed)||allowed==collision_detection::AllowedCollision::NEVER,"selected pair excluded");
            const std::string k=l+(obj=="carton_work_support"?"_table":"_carton");
            auto it=depth.find({l,obj});
            if(it!=depth.end()) distances.put(k,-it->second);
            else {
              auto wobj=scene.getWorld()->getObject(obj);
              fcl::Transform3d robot,object;
              collision_detection::transform2fcl(probe.getCollisionBodyTransform(l,0),robot);
              collision_detection::transform2fcl(wobj->shape_poses_[0],object);
              fcl::DistanceRequestd request(false,false);fcl::DistanceResultd res;
              double dist=fcl::distance(native_geo[l]->collision_geometry_.get(),robot,native_geo[obj]->collision_geometry_.get(),object,request,res);
              require(std::isfinite(dist)&&dist>=0,"positive direct FCL pair distance unresolved");
              distances.put(k,dist);
            }
          }
          row.add_child("pairs",distances);
        }
        results.push_back({"",row});
      }
'''+s[b:]
OUT.mkdir(exist_ok=True)
cpp=OUT/'native_measured.cpp';cpp.write_text(s)
(OUT/'delta.patch').write_text(''.join(difflib.unified_diff((OLD/'native_measured.cpp').read_text().splitlines(True),s.splitlines(True))))
cmds=[]
for i,cmd in enumerate(old['commands']):
    cmd=[k.replace(str(OLD),str(OUT)) for k in cmd];cmds.append(cmd)
    with (OUT/('build_%d.log'%i)).open('wb') as f:subprocess.run(cmd,cwd=OUT,env={**os.environ,'TMPDIR':str(OUT)},stdout=f,stderr=subprocess.STDOUT,check=True)
(OUT/'build.json').write_text(json.dumps(dict(commands=cmds,old_source_sha256=old['wrapper_sha256'],cpp_sha256=sha(cpp),exe_sha256=sha(OUT/'native_measured'),
    fixed_fixture_original=True,unchanged_acm=True,only_operation='inspect_archived_or_counterfactual_states',control_operations=0),indent=2))

