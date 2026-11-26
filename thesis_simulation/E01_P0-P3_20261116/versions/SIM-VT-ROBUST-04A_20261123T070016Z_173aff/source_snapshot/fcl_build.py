"""Compile a query-only extension. Existing scene, ACM, guards, pose assignment and collision logic are identical."""
import difflib,hashlib,json,os,subprocess
from pathlib import Path
D=Path(__file__).resolve().parents[1];V=D.parent
P=V/'SIM-VT-ROBUST-01_20261122T120214Z_b6197c';OLD=P/'collision_analysis/endpoint_native'
OUT=D/'source_snapshot/fcl_native'
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def main():
    source=OLD/'native_measured.cpp';build=OLD/'build.json'
    manifest={r.split('  ',1)[1].lstrip('./'):r[:64] for r in (P/'SHA256SUMS').read_text().splitlines() if '  ' in r}
    assert sha(source)==manifest[source.relative_to(P).as_posix()] and sha(build)==manifest[build.relative_to(P).as_posix()]
    config=json.loads(build.read_text());assert config['cpp_sha256']==sha(source)
    s=source.read_text();s0=s
    a=s.index('      std::vector<std::string> fingers=',s.index('else if(operation=="inspect_archived_or_counterfactual_states")'))
    b=s.index('      ptree results;',a)
    s=s[:a]+'''      std::vector<std::string> links;
      for(const auto* link:model->getLinkModelsWithCollisionGeometry()) links.push_back(link->getName());
      std::vector<std::string> objects;
      for(const auto& object:world) objects.push_back(object.first);
      require(links.size()==10 && objects.size()==3,"frozen geometry inventory mismatch");
      std::map<std::string,collision_detection::FCLGeometryConstPtr> native_geo;
      for(const auto& name:links){
        const auto* link=model->getLinkModel(name);
        require(link && link->getShapes().size()==1,"expected one frozen collision shape per link");
        native_geo[name]=collision_detection::createCollisionGeometry(link->getShapes()[0],link,0);
      }
      for(const auto& name:objects){
        const auto obj=scene.getWorld()->getObject(name);
        require(obj && obj->shapes_.size()==1,"single frozen world shape");
        native_geo[name]=collision_detection::createCollisionGeometry(obj->shapes_[0],obj.get());
      }
'''+s[b:]
    a=s.index('          ptree distances;',s.index('else if(operation=="inspect_archived_or_counterfactual_states")'))
    b=s.index('          row.add_child("pairs",distances);',a)+len('          row.add_child("pairs",distances);')
    s=s[:a]+'''          ptree distances, direct;
          int distance_calls=0, inherited_penetrations=0, checked_pairs=0,excluded=0;
          auto inspect=[&](const std::string& a,const std::string& b,bool is_world){
            collision_detection::AllowedCollision::Type allow;
            if(acm.getAllowedCollision(a,b,allow) && allow!=collision_detection::AllowedCollision::NEVER){
              require(allow==collision_detection::AllowedCollision::ALWAYS,"conditional ACM not supported");
              ++excluded;return;
            }
            ++checked_pairs;
            const auto X=probe.getCollisionBodyTransform(a,0);
            const auto Y=is_world ? scene.getWorld()->getObject(b)->shape_poses_[0] : probe.getCollisionBodyTransform(b,0);
            ptree rec;
            rec.put("a",a);rec.put("b",b);rec.put("domain",is_world?"world":"self");
            rec.add_child("a_shape_world",transform_json(X));rec.add_child("b_shape_world",transform_json(Y));
            rec.put("geometry_a_index",0);rec.put("geometry_b_index",0);
            auto hit=depth.find({a,b});double dist;
            if(hit!=depth.end()){
              dist=-hit->second;++inherited_penetrations;rec.put("source","current_MoveIt_FCL_max_contact_depth");
            } else {
              fcl::Transform3d XA,XB;collision_detection::transform2fcl(X,XA);collision_detection::transform2fcl(Y,XB);
              fcl::DistanceRequestd request(false,false);fcl::DistanceResultd measured;
              ++distance_calls;
              dist=fcl::distance(native_geo.at(a)->collision_geometry_.get(),XA,native_geo.at(b)->collision_geometry_.get(),XB,request,measured);
              require(std::isfinite(dist),"nonfinite direct FCL pair distance");
              rec.put("source","direct_fcl_distance");rec.put("unreported_nonpositive_distance",dist<=0);
            }
            rec.put("distance_m",dist); direct.push_back({"",rec});
            if((a=="Link7" || a=="Link8") && is_world){
              const std::string suffix=(b=="carton_work_support"?"_table":(b=="diagnostic_target"?"_carton":"_mount"));
              distances.put(a+suffix,dist);
            }
          };
          for(size_t i=0;i<links.size();i++){
            for(size_t j=i+1;j<links.size();j++) inspect(links[i],links[j],false);
            for(const auto& obj:objects) inspect(links[i],obj,true);
          }
          require(checked_pairs+excluded==75 && checked_pairs==45,"frozen ACM pair allocation mismatch");
          row.add_child("pairs",distances);row.add_child("direct_all_pairs",direct);
          row.put("explicit_fcl_distance_calls",distance_calls);
          row.put("inherited_exact_penetration_pairs",inherited_penetrations);
          row.put("enumerated_robot_pairs",checked_pairs+excluded);
          row.put("guarded_shape_pairs",checked_pairs);row.put("acm_excluded_pairs",excluded);'''+s[b:]
    assert s0[:s0.index('      std::vector<std::string> fingers=')]==s[:s.index('      std::vector<std::string> links;')]
    assert s0[s0.index('    else if(operation=="query_endpoint_pairs")'):]==s[s.index('    else if(operation=="query_endpoint_pairs")'):]
    OUT.mkdir();cpp=OUT/'native_measured.cpp';cpp.write_text(s)
    (OUT/'distance_only.patch').write_text(''.join(difflib.unified_diff(s0.splitlines(True),s.splitlines(True),fromfile='frozen/native_measured.cpp',tofile='04A/native_measured.cpp')))
    commands=[[v.replace(str(OLD),str(OUT)) for v in c] for c in config['commands']]
    for i,cmd in enumerate(commands):
        with (OUT/('build_%d.log'%i)).open('xb') as f:subprocess.run(cmd,cwd=OUT,stdout=f,stderr=subprocess.STDOUT,check=True)
    (OUT/'build.json').write_text(json.dumps(dict(parent_cpp_sha256=sha(source),parent_build_sha256=sha(build),new_cpp_sha256=sha(cpp),new_exe_sha256=sha(OUT/'native_measured'),commands=commands,invoked_native_query=False),indent=2))
if __name__=='__main__':main()

