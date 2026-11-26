"""Derive the bounded native planner from the frozen source1562 planner."""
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
REUSE = BASE/'SIM-REUSE-01_20261119T012026Z_3b8ebc/source_snapshot/.worktrees/protocol-v3-upgrade/simulation_validation'
HAND = BASE/'SIM-VT-CONTROL-HANDOFF-01_20261120T042421Z_0b18bf'
NATIVE_BUILD = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_cuda_campaign_20261107T093118Z/native_build_r217')
CONF = BASE/'SIM-VT-FIXTURE-02_20261119T095348Z_f41a80/plans/native_stationary/native/native_configuration.json'


def sha(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()


def derive():
    src = REUSE/'moveit_native_core.cpp'
    hand = HAND/'source/native_control_handoff.cpp'
    orig = src.read_text()
    h = hand.read_text()
    snap = HAND/'raw/hold/end_snapshot.json'
    profile = json.loads((HAND/'configs/fcl_handoff.json').read_bytes())
    definition = '\n'.join([
        'const std::string start_state_sha = "'+sha(snap)+'";',
        'const std::string native_config_sha = "'+sha(CONF)+'";',
        'const std::map<std::string,std::string> mesh_hashes = {'
        +','.join('{"'+k+'","'+v+'"}' for k,v in profile['mesh_sha256'].items())+'};',
    ])
    addition = h[h.index('const std::vector<std::string> names='):h.index('ptree numbers(')]
    addition = addition.replace(addition[addition.index('std::string read_text'):addition.index('double value')], '')
    addition += h[h.index('bool hash_format('):h.index('ptree shape_geometry(')]
    addition += h[h.index('std::string sha_bytes('):h.index('ptree distance_json(')]
    addition += definition
    def edit(old,new):
        nonlocal orig
        assert orig.count(old)==1,old
        orig=orig.replace(old,new)
    edit('#include <memory>', '#include <memory>\n#include <fcl/config.h>\n#include <moveit/version.h>\n#include <openssl/sha.h>\n#include <sys/prctl.h>\n#include <unistd.h>\n#include <cstring>\n#include <set>\n#include <iomanip>\n#include <algorithm>')
    edit('class Core {', addition+'\n\nclass Core {')
    edit('unsigned seed;', '''unsigned seed;
  std::map<std::string,double> observed;
  Objects world;
  ptree serialized_world;
  std::string source_hash;''')
    edit('const ptree& config){','''const ptree& config,const std::string& mesh_root,const std::string& snapshot){
    validate_runtime_scope();
    source_hash=sha_file(snapshot);
    require(source_hash==start_state_sha,"source integration snapshot changed");
    ptree archived;boost::property_tree::read_json(snapshot,archived);
    require(archived.get<unsigned>("source_step")==228 && archived.get<double>("simulation_time_s")==.45600000000000035 &&
            key(archived,"model_sha256")==model_hash,"wrong observation start");
    const auto q=values(archived.get_child("qpos"),15);
    const auto integrated=values(archived.get_child("state"),146);
    require(integrated[0]==archived.get<double>("simulation_time_s") &&
            std::equal(q.begin(),q.end(),integrated.begin()+1),"source observed positions are not the integrated state");
    for(size_t i=0;i<names.size();i++) {
      require(q[i]==archived.get<double>("robot_named_qpos."+names[i]),"named source position mismatch");
      observed.emplace(names[i],q[i]);
    }
    serialized_world=archived.get_child("world_objects");world=read_objects(serialized_world);
    verify_world(world);''')
    edit('auto urdf=urdf::parseURDF(read_text(urdf_path));if(!urdf)throw std::runtime_error("URDF invalid");\n    auto srdf=std::make_shared<srdf::Model>();if(!srdf->initString(*urdf,read_text(srdf_path)))throw std::runtime_error("SRDF invalid");','''require(sha_file(urdf_path)==handoff_urdf_sha && sha_file(srdf_path)==srdf_hash,"frozen observation model differs");
    auto urdf=urdf::parseURDF(read_text(urdf_path));require(bool(urdf),"URDF invalid");
    auto srdf=std::make_shared<srdf::Model>();require(srdf->initString(*urdf,read_text(srdf_path)),"SRDF invalid");
    std::map<std::string,std::vector<std::string>> mesh_sources;
    std::set<std::string> loaded;resolve_mesh(mesh_sources,loaded,urdf,mesh_root);
    require(mesh_sources.at("Grasp_base")==std::vector<std::string>{mesh_package+measured_mesh} &&
            loaded.size()==mesh_hashes.size(),"unexpected frozen collision resource inventory");
    for(const auto& n:loaded)require(sha_file(mesh_root+"/"+n)==mesh_hashes.at(n),"mesh identity changed");''')
    edit('if(!group||group->getVariableCount()!=6)throw std::runtime_error("alicia six-joint group required");','''require(group && group->getVariableNames()==std::vector<std::string>(names.begin(),names.begin()+6),
            "original alicia planning variables differ");
    require(model->getVariableCount()==8 && !model->getJointModel(left)->getMimic() &&
            !model->getJointModel(right)->getMimic(),"independent surveyed bilateral state required");
    require(model->getVariableBounds(left).min_position_==-.05 && model->getVariableBounds(right).max_position_==.05,
            "read-only finger mechanical bounds differ");
    for(const auto& link:mesh_sources)require(model->getLinkModel(link.first)->getShapes().size()==link.second.size(),
                                            "native robot did not load all collision meshes");''')
    start=orig.index('    if(auto objects=input')
    stop=orig.index('    moveit::core::GroupStateValidityCallbackFn',start)
    old=orig[start:stop]
    edit(old,'''    require(key(input,"source_sha256")==source_hash &&
            !input.get_child_optional("objects") && !input.get_child_optional("allowed_collision_overrides") &&
            !input.get_child_optional("right_finger_position_m"),"world/finger state must derive exclusively from bound source");
    out.put("source_sha256",source_hash);out.put("mujoco_model_sha256",model_hash);
    out.put("moveit_version",MOVEIT_VERSION_STR);out.put("fcl_version",FCL_VERSION);
    require(scene.getPlanningFrame()=="base_link" && scene.getActiveCollisionDetectorName()=="FCL","wrong native scene frame or detector");
    for(const auto& x:world){
      const auto& size=x.second.first;const auto pose=object_transform(x.second.second);
      scene.getWorldNonConst()->addToObject(x.first,shapes::ShapeConstPtr(new shapes::Box(size[0],size[1],size[2])),pose);
      const auto actual=scene.getWorld()->getObject(x.first);
      require(actual && actual->shapes_.size()==1 && actual->shape_poses_.size()==1 &&
              actual->shape_poses_[0].matrix()==pose.matrix(),"world readback mismatch");
    }
    const auto before=scene.getAllowedCollisionMatrix();auto& acm=scene.getAllowedCollisionMatrixNonConst();
    acm.setEntry("base_link","observed_support",true);
    std::vector<std::string> acm_names;before.getAllEntryNames(acm_names);
    for(const auto* link:model->getLinkModels()) acm_names.push_back(link->getName());
    for(const auto& x:world) acm_names.push_back(x.first);
    const std::set<std::string> all_names(acm_names.begin(),acm_names.end());
    for(const auto& a:all_names)for(const auto& b:all_names){
      collision_detection::AllowedCollision::Type pre,post;
      const bool i=before.getAllowedCollision(a,b,pre),j=acm.getAllowedCollision(a,b,post);
      const bool fixed=(a=="base_link" && b=="observed_support") || (b=="base_link" && a=="observed_support");
      require(fixed ? j && post==collision_detection::AllowedCollision::ALWAYS : i==j && (!i || pre==post),
              "unauthorized ACM change");
    }
    for(const auto* link:model->getLinkModelsWithCollisionGeometry()){
      require(scene.getCollisionEnv()->getLinkPadding(link->getName())==0. &&
              scene.getCollisionEnv()->getLinkScale(link->getName())==1.,"unexpected implicit collision padding or scale");
    }
    out.add_child("collision_acm_before",acm_json(before));out.add_child("collision_acm_after",acm_json(acm));
    out.add_child("world_objects",serialized_world);
    moveit::core::RobotState state(model);state.setToDefaultValues();
    std::vector<double> start;for(size_t i=0;i<6;i++)start.push_back(observed.at(names[i]));
    state.setJointGroupPositions(group,start);
    state.setVariablePosition(left,observed.at(left));state.setVariablePosition(right,observed.at(right));state.update();
    require(exactly_named(positions_from_state(state),observed) && state.satisfiesBounds(0.) &&
            state.getGlobalLinkTransform("base_link").matrix().isIdentity(0.) &&
            state.getCollisionBodyTransform("base_link",0).matrix().isIdentity(0.),"exact native model state not reconstructible");
    scene.setCurrentState(state);out.add_child("actual_start_readback",state_json(state));
    size_t checks=0;auto valid=[&](const moveit::core::RobotState& s){++checks;
      require(s.getVariablePosition(left)==observed.at(left) && s.getVariablePosition(right)==observed.at(right),
              "actual independent finger state changed during planning");
      collision_detection::CollisionRequest req;collision_detection::CollisionResult res;
      scene.checkCollision(req,res,s,acm);
      return s.satisfiesBounds(0.)&&!res.collision;};
''')
    edit('class Core {','''std::map<std::string,double> positions_from_state(const moveit::core::RobotState& s){
  std::map<std::string,double> out;
  for(const auto& n:names) out[n]=s.getVariablePosition(n);
  return out;
}
class Core {''')
    s=orig.index('    if(operation=="scene")')
    e=orig.index('    else if(operation=="ik"){',s)
    edit(orig[s:e],'''    if(operation=="check")out.put("valid",valid(state));
    else if(operation=="verify_references"){
      require(out.get<bool>("start_valid"),"measurement start rejected");
      const auto& refs=input.get_child("reference_positions");
      require(refs.size()>=2 && refs.size()<=5001,"admitted interpolation check count out of range");
      moveit::core::RobotState probe(state);ptree results;
      double min_self=std::numeric_limits<double>::infinity();
      double min_world=std::numeric_limits<double>::infinity();
      size_t k=0;
      for(const auto& ref:refs){
        const auto pose=values(ref.second,6);
        probe.setJointGroupPositions(group,pose);probe.update();
        const auto ok=valid(probe);
        ptree row;row.put("step",k++);row.put("valid",ok);
        row.add_child("positions",numbers(pose.data(),pose.size()));
        row.add_child("tool0_transform",transform_json(probe.getGlobalLinkTransform("tool0")));
        if(ok){
          collision_detection::DistanceRequest request;request.acm=&acm;
          collision_detection::DistanceResult world_min,self_min;
          scene.getCollisionEnv()->distanceRobot(request,world_min,probe);
          scene.getCollisionEnvUnpadded()->distanceSelf(request,self_min,probe);
          const double a=world_min.minimum_distance.distance,b=self_min.minimum_distance.distance;
          require(a>0. && b>0. && a<std::numeric_limits<double>::max() && b<std::numeric_limits<double>::max(),
                  "native clearance unavailable or nonpositive");
          min_world=std::min(min_world,a);min_self=std::min(min_self,b);
          row.put("world_distance_m",a);row.put("self_distance_m",b);
          row.put("world_pair_1",world_min.minimum_distance.link_names[0]);row.put("world_pair_2",world_min.minimum_distance.link_names[1]);
          row.put("self_pair_1",self_min.minimum_distance.link_names[0]);row.put("self_pair_2",self_min.minimum_distance.link_names[1]);
        }
        results.push_back({"",row});
        if(!ok){out.add_child("reference_checks",results);out.put("verified",false);return out;}
      }
      out.add_child("reference_checks",results);out.put("verified",true);out.put("reference_count",k);
      out.put("min_world_distance_m",min_world);out.put("min_self_distance_m",min_self);
    }
''')
    orig=orig[:orig.index('int main(int argc')]+'''int main(int argc,char** argv){try{
  require(argc==6,"usage: native_obs research.urdf original.srdf config.json mesh_dir snapshot.json");
  validate_runtime_scope();
  require(sha_file(argv[3])==native_config_sha,"original native limit/config digest changed");
  ptree config;boost::property_tree::read_json(argv[3],config);Core core(argv[1],argv[2],config,argv[4],argv[5]);
  std::string line;
  while(std::getline(std::cin,line)){
    require(line.size()<4000000,"bounded query size exceeded");
    ptree out;
    try {
      ptree input;std::istringstream in(line);boost::property_tree::read_json(in,input);
      const auto op=key(input,"operation");
      require(op=="check" || op=="plan" || op=="verify_references","unsupported operation in research binary");
      out=core.query(input);
    }catch(const std::exception& e){out.put("error",e.what());out.put("solved",false);}
    std::ostringstream encoded;boost::property_tree::write_json(encoded,out,false);
    std::cout<<"SIM_RESULT "<<encoded.str()<<std::flush;
  }
  return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<std::endl;return 2;}}
'''
    path=HERE/'native_obs.cpp'
    path.write_text(orig)
    (HERE/'native_obs_original.patch').write_text(''.join(difflib.unified_diff(src.read_text().splitlines(True),
        orig.splitlines(True),fromfile=str(src),tofile=path.name)))
    tracked=[src,hand,snap,CONF]
    return path,tracked


def build():
    path,tracked=derive()
    vendor = REUSE/'vendor/moveit_1_1_16'
    kdl=NATIVE_BUILD/'kdl_seeded_transport.cpp'
    chain=vendor/'chainiksolver_vel_mimic_svd.cpp'
    env=dict(os.environ,PKG_CONFIG_PATH='/opt/ros/noetic/lib/pkgconfig:/opt/ros/noetic/lib/x86_64-linux-gnu/pkgconfig')
    includes=['-I'+str(NATIVE_BUILD/'include'),'-I'+str(REUSE)]
    compile_flags=shlex.split(subprocess.check_output(['pkg-config','--cflags','moveit_core','ompl'],env=env,text=True))
    link_flags=shlex.split(subprocess.check_output(['pkg-config','--libs','moveit_core','ompl'],env=env,text=True))
    library=['-lmoveit_ompl_interface','-lcrypto','-Wl,-rpath,/opt/ros/noetic/lib',
             '-Wl,-rpath,/opt/ros/noetic/lib/x86_64-linux-gnu']
    binary=HERE/'native_obs'
    tracked.extend([kdl,chain,REUSE/'native_parameters.hpp',
                    NATIVE_BUILD/'include/moveit/kinematics_base/kinematics_base.h'])
    commands=[['g++','-std=c++14','-O1',*includes,*compile_flags,'-c',str(s),'-o',str(HERE/(s.stem+'.o'))]
              for s in (path,kdl,chain)]
    cmd=['g++',*[c[-1] for c in commands],'-o',str(binary),*link_flags,*library]
    tick=time.monotonic()
    with (HERE/'native_obs_build.log').open('w') as log:
        # The two KDL objects are unchanged and independently built.
        processes=[subprocess.Popen(c,stdout=log,stderr=subprocess.STDOUT) for c in commands]
        results=[p.wait(timeout=100) for p in processes]
        if all(code==0 for code in results):
            results.append(subprocess.run(cmd,stdout=log,stderr=subprocess.STDOUT,timeout=45).returncode)
    receipt=dict(commands=commands+[cmd],returncodes=results,wall_sec=time.monotonic()-tick,
        main_source_sha256=sha(path), frozen_sources={str(p):sha(p) for p in tracked},
        binary_sha256=sha(binary) if not any(results) else None,production_written=False)
    (HERE/'native_obs_build_receipt.json').write_text(json.dumps(receipt,indent=2)+'\n')
    if any(results): raise RuntimeError('NATIVE_OBS_BUILD_FAILED')


if __name__=='__main__':
    build()
