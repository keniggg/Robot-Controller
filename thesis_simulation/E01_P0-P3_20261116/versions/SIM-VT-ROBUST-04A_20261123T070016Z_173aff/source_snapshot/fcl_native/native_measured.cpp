// Actual MoveIt 1.1.16 KDL/FCL/CartesianInterpolator/IPTP and OMPL RRTConnect.
// Only stdin/stdout file descriptors. No ROS initialization or network transport.
#include "native_parameters.hpp"
#include <moveit/kdl_kinematics_plugin/kdl_kinematics_plugin.h>
#include <moveit/planning_scene/planning_scene.h>
#include <moveit/collision_detection_fcl/collision_detector_allocator_fcl.h>
#include <moveit/ompl_interface/parameterization/joint_space/joint_model_state_space.h>
#include <moveit/robot_state/cartesian_interpolator.h>
#include <moveit/robot_trajectory/robot_trajectory.h>
#include <moveit/trajectory_processing/iterative_time_parameterization.h>
#include <ompl/geometric/SimpleSetup.h>
#include <ompl/geometric/planners/rrt/RRTConnect.h>
#include <ompl/util/Console.h>
#include <ompl/util/RandomNumbers.h>
#include <urdf_parser/urdf_parser.h>
#include <srdfdom/model.h>
#include <geometric_shapes/shapes.h>
#include <boost/property_tree/json_parser.hpp>
#include <ros/serialization.h>
#include <iomanip>
#include <fstream>
#include <sstream>
#include <iostream>
#include <chrono>
#include <memory>
#include <fcl/config.h>
#include <moveit/collision_detection_fcl/collision_common.h>
#include <fcl/narrowphase/distance.h>
#include <moveit/version.h>
#include <openssl/sha.h>
#include <sys/prctl.h>
#include <unistd.h>
#include <cstring>
#include <set>
#include <iomanip>
#include <algorithm>

using boost::property_tree::ptree;
namespace simulation_validation {
ptree parameters;
std::unique_ptr<random_numbers::RandomNumberGenerator> generator;
random_numbers::RandomNumberGenerator& rng(){if(!generator)throw std::runtime_error("seed absent");return *generator;}
}
std::string read_text(const std::string& p){std::ifstream f(p);if(!f)throw std::runtime_error("missing input");
  std::ostringstream o;o<<f.rdbuf();return o.str();}
std::vector<double> values(const ptree& p,size_t n){std::vector<double>a;for(auto& x:p){double v=x.second.get_value<double>();
  if(!std::isfinite(v))throw std::runtime_error("nonfinite input");a.push_back(v);}if(a.size()!=n)throw std::runtime_error("input size");return a;}
ptree numbers(const double* p,size_t n){ptree a;for(size_t i=0;i<n;++i){if(!std::isfinite(p[i]))throw std::runtime_error("nonfinite output");
  ptree v;v.put_value(p[i]);a.push_back({"",v});}return a;}
Eigen::Isometry3d transform(const ptree& p){auto a=values(p,16);Eigen::Isometry3d t=Eigen::Isometry3d::Identity();
  for(int i=0;i<4;++i)for(int j=0;j<4;++j)t.matrix()(i,j)=a[i*4+j];
  if((t.linear().transpose()*t.linear()-Eigen::Matrix3d::Identity()).norm()>1e-6 ||
     std::abs(t.linear().determinant()-1)>1e-6 || (t.matrix().row(3)-Eigen::RowVector4d(0,0,0,1)).norm()>1e-9)
    throw std::runtime_error("invalid transform");return t;}
ptree transform_json(const Eigen::Isometry3d& t){double a[16];for(int i=0;i<4;++i)for(int j=0;j<4;++j)a[i*4+j]=t.matrix()(i,j);return numbers(a,16);}

const std::vector<std::string> names={"Joint1","Joint2","Joint3","Joint4","Joint5","Joint6",
                                      "left_finger","right_finger"};
const std::string left="left_finger", right="right_finger";
const std::string model_hash="f2dc05fafac156151564496982ebadad54f828720a2fc76e673458cd1a8fae57";
const std::string handoff_urdf_sha="9fd279d45fffdebc7314fa76a311290c0a7ffe29ff1abce3f020684389fa34ec";
const std::string srdf_hash="ac14d9a4de083d30444b3c8e762bc166a61382ec334ac455a93ac792ae6a42c2";
const std::string mesh_package="package://alicia_d_descriptions/meshes/";
const std::string measured_mesh="Grasp_base_measured_camera.STL";
const std::string measured_mesh_sha="07e4d4e1438f859511e38f6978e03347dda50ef204312dd1e5cfb4220f8036e7";

void require(bool v,const char* msg) { if(!v) throw std::runtime_error(msg); }
double value(double v) {require(std::isfinite(v),"nonfinite number");return v;}
std::vector<double> vals(const ptree& p,size_t n) {
  std::vector<double> v;for(const auto& q:p){require(q.first.empty(),"expected positional array");v.push_back(value(q.second.get_value<double>()));}
  require(v.size()==n,"array size mismatch");return v;
}
std::string key(const ptree& p, const char* k) {return p.get<std::string>(k);}
void exact_fields(const ptree& p,const std::set<std::string>& expected) {
  std::set<std::string> found;
  for(const auto& x:p)require(found.insert(x.first).second,"duplicate named field");
  require(found==expected,"exact field identity mismatch");
}
bool hash_format(const std::string& s){
  return s.size()==64 && s.find_first_not_of("0123456789abcdef")==std::string::npos;
}

std::map<std::string,double> positions(const ptree& r) {
  const auto& unit=r.get_child("units");exact_fields(unit,{"prismatic","revolute"});
  require(key(unit,"prismatic")=="m" && key(unit,"revolute")=="rad","explicit SI required");
  const auto& j=r.get_child("joint_positions");
  exact_fields(j,std::set<std::string>(names.begin(),names.end()));
  std::map<std::string,double> v;for(const auto& n:names)v[n]=value(j.get<double>(n));return v;
}
ptree state_json(const moveit::core::RobotState& s) {
  ptree ret;for(const auto& n:names)ret.put(n,value(s.getVariablePosition(n)));return ret;
}
bool equal(const moveit::core::RobotState& s,const std::map<std::string,double>& v) {
  for(const auto& n:names)if(s.getVariablePosition(n)!=v.at(n))return false;return true;
}

void resolve_mesh(std::map<std::string,std::vector<std::string>>& collision_sources,
                  std::set<std::string>& used, urdf::ModelInterfaceSharedPtr u, const std::string& root) {
  const auto& prefix=mesh_package;
  std::map<urdf::Geometry*,std::string> resolved;
  auto geom=[&](const urdf::GeometrySharedPtr& g){
    require(bool(g) && g->type==urdf::Geometry::MESH,"unexpected robot geometry type");
    const auto prior=resolved.find(g.get());if(prior!=resolved.end())return prior->second;
    auto& mesh=*static_cast<urdf::Mesh*>(g.get()); const std::string original=mesh.filename;
    require(original.compare(0,prefix.size(),prefix)==0,"unbound mesh URI");
    const auto basename=original.substr(prefix.size());
    require(!basename.empty() && basename.find_first_not_of("ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789_.-")==std::string::npos &&
            basename.size()>4 && basename.substr(basename.size()-4)==".STL","unbound mesh file");
    const std::string path=root+"/"+basename;
    std::ifstream f(path,std::ios::binary);require(bool(f),"bound archived mesh missing");
    used.insert(basename);
    mesh.filename="file://"+path;resolved[g.get()]=original;return original;
  };
  for(const auto& x:u->links_){
    for(const auto& v:x.second->visual_array){
      require(bool(v->geometry),"missing visual geometry");
      if(v->geometry->type==urdf::Geometry::MESH)geom(v->geometry);
      else require(v->geometry->type==urdf::Geometry::SPHERE && x.first=="tool0",
                   "unverified primitive visual geometry");
    }
    for(const auto& c:x.second->collision_array)collision_sources[x.first].push_back(geom(c->geometry));
  }
}

std::string sha_bytes(const std::string& data) {
  unsigned char digest[SHA256_DIGEST_LENGTH];
  SHA256(reinterpret_cast<const unsigned char*>(data.data()), data.size(), digest);
  std::ostringstream s;
  s << std::hex << std::setfill('0');
  for(const auto b:digest) s << std::setw(2) << static_cast<unsigned>(b);
  return s.str();
}
std::string sha_file(const std::string& p) {return sha_bytes(read_text(p));}

void validate_runtime_scope() {
  const auto sandbox=std::getenv("INTEGRATED_SANDBOX");
  const auto host=std::getenv("INTEGRATED_HOST_NET_NS");
  require(sandbox && std::string(sandbox)=="1" && host &&
          prctl(PR_GET_NO_NEW_PRIVS,0,0,0,0)==1 &&
          prctl(PR_GET_SECCOMP,0,0,0,0)==2,
          "original offline isolation required");
  char process_net[128];
  const auto n=readlink("/proc/self/ns/net",process_net,sizeof(process_net));
  require(n>0 && static_cast<size_t>(n)<sizeof(process_net) &&
          std::string(process_net,static_cast<size_t>(n))!=host,
          "private network isolation required");
}

using ObjectSpec=std::pair<std::vector<double>,std::vector<double>>;
using Objects=std::map<std::string,ObjectSpec>;
Objects read_objects(const ptree& list) {
  Objects out;
  for(const auto& p:list) {
    const auto& j=p.second;
    require(p.first.empty(),"world objects must be an array");
    exact_fields(j,{"id","type","size","transform"});
    const auto n=key(j,"id");
    require(key(j,"type")=="box" && !out.count(n),"world object kind or duplicate ID");
    const auto size=vals(j.get_child("size"),3);
    const auto pose=vals(j.get_child("transform"),16);
    require(size[0]>0 && size[1]>0 && size[2]>0 && pose[12]==0. && pose[13]==0. && pose[14]==0. && pose[15]==1.,
            "world object size or homogeneous transform");
    out.emplace(n,ObjectSpec(size,pose));
  }
  return out;
}
Eigen::Isometry3d object_transform(const std::vector<double>& flat) {
  Eigen::Isometry3d t=Eigen::Isometry3d::Identity();
  for(unsigned i=0;i<4;i++) for(unsigned j=0;j<4;j++) t.matrix()(i,j)=flat[4*i+j];
  // Inherited v1.1.16 native pose well-formedness guard only:
  // not a collision, alignment, clearance, or model equivalence tolerance.
  require((t.linear().transpose()*t.linear()-Eigen::Matrix3d::Identity()).norm()<=1e-6 &&
          std::abs(t.linear().determinant()-1.)<=1e-6, "world object rotation is not a rigid transform");
  return t;
}
std::vector<double> fixed_pose(double x,double y,double z) {
  return {1.,0.,0.,x,0.,1.,0.,y,0.,0.,1.,z,0.,0.,0.,1.};
}
bool exact_vector(const std::vector<double>& a,const std::vector<double>& b) {
  return a.size()==b.size() && std::memcmp(a.data(),b.data(),a.size()*sizeof(double))==0;
}
bool exactly_named(const std::map<std::string,double>& a,const std::map<std::string,double>& b) {
  if(a.size()!=b.size()) return false;
  for(const auto& p:a) {
    const auto it=b.find(p.first);
    if(it==b.end() || std::memcmp(&p.second,&it->second,sizeof(double))!=0) return false;
  }
  return true;
}
void verify_world(const Objects& o) {
  require(o.size()==3 && o.count("observed_support") && o.count("carton_work_support") && o.count("diagnostic_target"),
          "bound world object inventory differs");
  require(exact_vector(o.at("observed_support").first,{0.1550000011920929,0.1550000011920929,.04}) &&
          exact_vector(o.at("observed_support").second,fixed_pose(0.,0.,-.02)), "fixed installation differs");
  require(exact_vector(o.at("carton_work_support").first,{.32,.26,.04}) &&
          exact_vector(o.at("carton_work_support").second,fixed_pose(-.07,-.32,-.02)), "fixed worktop differs");
  const auto& p=o.at("diagnostic_target");
  require(exact_vector(p.first,{.0784,.02571,.0125}) &&
          p.second[11]>0.,
          "continuation carton size/height invalid");
}

ptree acm_json(const collision_detection::AllowedCollisionMatrix& a) {
  moveit_msgs::AllowedCollisionMatrix m; a.getMessage(m);
  ptree o,n,dn,dv,v;
  for(const auto& s:m.entry_names){ptree scalar;scalar.put_value(s);n.push_back({"",scalar});}
  for(const auto& s:m.default_entry_names){ptree scalar;scalar.put_value(s);dn.push_back({"",scalar});}
  for(const bool x:m.default_entry_values){ptree scalar;scalar.put_value(x);dv.push_back({"",scalar});}
  for(const auto& row:m.entry_values){
    ptree r;
    for(const bool x:row.enabled){ptree scalar;scalar.put_value(x);r.push_back({"",scalar});}
    v.push_back({"",r});
  }
  o.add_child("names",n);o.add_child("entries",v);
  o.add_child("default_names",dn);o.add_child("default_values",dv);
  return o;
}
const std::string start_state_sha = "e7793bc1944ade79ccf794d042c3d4a45ca386ce7d719cebb5747a10f98898cf";
const std::string native_config_sha = "2be22dd69bb8a75e097098f9e1e1bb94c15bf9ee2612bdd791e7189ffbb0ba3e";
const std::map<std::string,std::string> mesh_hashes = {{"Grasp_base.STL","ac32d9d5aada7ef2d49a76fefa06fc0c5262567488192020260bbce6475cff48"},{"Grasp_base_measured_camera.STL","07e4d4e1438f859511e38f6978e03347dda50ef204312dd1e5cfb4220f8036e7"},{"base_link.STL","32310d1b2a556da303235b6bb322cac9854ab942554993df50bc81dfc6e3751f"},{"Link1.STL","00ebc589d18069853db01988083deddad2f8f4544df2c4cd10d5fc56da403cc8"},{"Link2.STL","52720425532822c71f0c71c4372f3a198e21095b4238f2dac3cc75a4013ec740"},{"Link3.STL","ac7a05ab3b75e8f244a28d0ca886338e45acd30e992f5489ae033573f590b62f"},{"Link4.STL","d71631f2276387d6f096388edaabf2cf6b6ad081f78768ab72ad02cd31b33d07"},{"Link5.STL","d96dc8d494f05feac03b1f22f749f951542dd521b1c8a3234646a2c1035f9f2c"},{"Link6.STL","4a27d9c31bce70799bda15268007741ef18b0f929aa3d5e810f90edc51e940ac"},{"Link7.STL","ff006151147d25c431d868fc6a0f46b96275690d30526d13c741ffe51ac6fcea"},{"Link8.STL","fd49b1a4c9ecf39854d0de1ee3645239aae2427cca6ce7a24b195bf041c6098e"}};

std::map<std::string,double> positions_from_state(const moveit::core::RobotState& s){
  std::map<std::string,double> out;
  for(const auto& n:names) out[n]=s.getVariablePosition(n);
  return out;
}
class Core {
  moveit::core::RobotModelPtr model;
  const moveit::core::JointModelGroup* group;
  std::shared_ptr<kdl_kinematics_plugin::KDLKinematicsPlugin> solver;
  unsigned seed;
  std::map<std::string,double> observed;
  Objects world;
  ptree serialized_world;
  std::string source_hash;
public:
  Core(const std::string& urdf_path,const std::string& srdf_path,const ptree& config,const std::string& mesh_root,const std::string& snapshot){
    validate_runtime_scope();
    source_hash=sha_file(snapshot);
    require(source_hash==start_state_sha,"source integration snapshot changed");
    ptree archived;boost::property_tree::read_json(snapshot,archived);
    require(archived.get<unsigned>("source_step")==128 && archived.get<double>("simulation_time_s")==0.25600000000000017 &&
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
    verify_world(world);
    seed=config.get<unsigned>("seed");if(!seed)throw std::runtime_error("nonzero seed required");
    simulation_validation::generator.reset(new random_numbers::RandomNumberGenerator(seed));
    ompl::RNG::setSeed(seed);ompl::msg::setLogLevel(ompl::msg::LOG_ERROR);
    simulation_validation::parameters=config.get_child("parameters");
    require(sha_file(urdf_path)==handoff_urdf_sha && sha_file(srdf_path)==srdf_hash,"frozen observation model differs");
    auto urdf=urdf::parseURDF(read_text(urdf_path));require(bool(urdf),"URDF invalid");
    auto srdf=std::make_shared<srdf::Model>();require(srdf->initString(*urdf,read_text(srdf_path)),"SRDF invalid");
    std::map<std::string,std::vector<std::string>> mesh_sources;
    std::set<std::string> loaded;resolve_mesh(mesh_sources,loaded,urdf,mesh_root);
    require(mesh_sources.at("Grasp_base")==std::vector<std::string>{mesh_package+measured_mesh} &&
            loaded.size()==mesh_hashes.size(),"unexpected frozen collision resource inventory");
    for(const auto& n:loaded)require(sha_file(mesh_root+"/"+n)==mesh_hashes.at(n),"mesh identity changed");
    model=std::make_shared<moveit::core::RobotModel>(urdf,srdf);group=model->getJointModelGroup("alicia");
    require(group && group->getVariableNames()==std::vector<std::string>(names.begin(),names.begin()+6),
            "original alicia planning variables differ");
    require(model->getVariableCount()==8 && !model->getJointModel(left)->getMimic() &&
            !model->getJointModel(right)->getMimic(),"independent surveyed bilateral state required");
    require(model->getVariableBounds(left).min_position_==-.05 && model->getVariableBounds(right).max_position_==.05,
            "read-only finger mechanical bounds differ");
    for(const auto& link:mesh_sources)require(model->getLinkModel(link.first)->getShapes().size()==link.second.size(),
                                            "native robot did not load all collision meshes");
    for(auto& row:config.get_child("joint_limits")){
      auto b=model->getVariableBounds(row.first);
      if(row.second.get<bool>("has_velocity_limits")){b.velocity_bounded_=true;b.max_velocity_=row.second.get<double>("max_velocity");b.min_velocity_=-b.max_velocity_;}
      if(row.second.get<bool>("has_acceleration_limits")){b.acceleration_bounded_=true;b.max_acceleration_=row.second.get<double>("max_acceleration");b.min_acceleration_=-b.max_acceleration_;}
      model->getJointModel(model->getJointOfVariable(row.first)->getName())->setVariableBounds(row.first,b);
    }
    solver=std::make_shared<kdl_kinematics_plugin::KDLKinematicsPlugin>();
    if(!solver->initialize(*model,"alicia","base_link",{"tool0"},config.get<double>("search_resolution")))throw std::runtime_error("KDL initialization failed");
    model->setKinematicsAllocators({{"alicia",[this](const moveit::core::JointModelGroup*){return solver;}}});
    model->getJointModelGroup("alicia")->setDefaultIKTimeout(config.get<double>("ik_timeout_sec"));
  }

  ptree query(const ptree& input){
    const auto begin=std::chrono::steady_clock::now();ptree out;out.put("schema",1);out.put("seed",seed);
    out.put("hardware_connected",false);out.put("ros_connections",0);
    planning_scene::PlanningScene scene(model);
    scene.setActiveCollisionDetector(collision_detection::CollisionDetectorAllocatorFCL::create(),true);
    require(key(input,"source_sha256")==source_hash &&
            !input.get_child_optional("objects") && !input.get_child_optional("allowed_collision_overrides") &&
            !input.get_child_optional("right_finger_position_m"),"world/finger state must derive exclusively from bound source");
    out.put("source_sha256",source_hash);out.put("mujoco_model_sha256",model_hash);
    out.put("moveit_version",MOVEIT_VERSION_STR);out.put("fcl_version",FCL_VERSION);
    require(scene.getPlanningFrame()=="base_link" && scene.getActiveCollisionDetectorName()=="FCL","wrong native scene frame or detector");
    for(const auto& x:world){
      const auto& size=x.second.first; const auto pose=(x.first=="diagnostic_target" && input.get_child_optional("carton_pose")) ? object_transform(values(input.get_child("carton_pose"),16)) : object_transform(x.second.second);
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
    const std::string operation=input.get<std::string>("operation");
    if(operation=="plan_post_anchor"){
      start=values(input.get_child("anchor_start"),6);state.setJointGroupPositions(group,start);state.update();
      out.put("segment_start_is_planned_anchor_state",true);
    } else require(!input.get_child_optional("anchor_start"),"only explicit post-anchor component may change planning segment start");
    out.add_child("segment_start_readback",state_json(state));
    size_t checks=0;auto valid=[&](const moveit::core::RobotState& s){++checks;
      require(s.getVariablePosition(left)==observed.at(left) && s.getVariablePosition(right)==observed.at(right),
              "actual independent finger state changed during planning");
      collision_detection::CollisionRequest req;collision_detection::CollisionResult res;
      scene.checkCollision(req,res,s,acm);
      return s.satisfiesBounds(0.)&&!res.collision;};
    moveit::core::GroupStateValidityCallbackFn validity=[&](moveit::core::RobotState* s,const moveit::core::JointModelGroup* g,const double* q){
      s->setJointGroupPositions(g,q);s->update();return valid(*s);};
    out.put("start_valid",valid(state));
    out.add_child("tool0_transform",transform_json(state.getGlobalLinkTransform("tool0")));
    const auto timed=[&](const char* name,double maximum){double v=input.get<double>(name);if(!std::isfinite(v)||v<=0||v>maximum)throw std::runtime_error("invalid bounded deadline");return v;};
    std::vector<moveit::core::RobotStatePtr> states;
    bool solved=false;
    if(operation=="check")out.put("valid",valid(state));


    else if(operation=="inspect_archived_or_counterfactual_states"){
      // Output only: arbitrary observed/counterfactual state. This operation provides no plan/authorization.
      const auto& rows=input.get_child("states");require(rows.size() && rows.size()<=2000,"invalid diagnostic batch count");

      require(!input.get_child_optional("carton_pose"),"scene pose is frozen for endpoint inspection");
      const bool detailed=input.get<bool>("detailed",true);
      const bool include_worst=input.get<bool>("include_global",true);
      std::vector<std::string> links;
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
          ptree distances, direct;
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
          row.put("guarded_shape_pairs",checked_pairs);row.put("acm_excluded_pairs",excluded);
        }
        results.push_back({"",row});
      }
      out.put("diagnostic_only",true);out.put("planning_permission",false);out.add_child("rows",results);
    }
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
    else if(operation=="ik"){
      require(out.get<bool>("start_valid"),"actual start failed before native IK");
      double timeout=timed("timeout_sec",5.);auto target=transform(input.get_child("target"));
      solved=state.setFromIK(group,target,"tool0",timeout,validity);state.update();
      out.put("solved",solved);out.put("valid",solved&&valid(state));
      if(solved){std::vector<double> q;state.copyJointGroupPositions(group,q);out.add_child("solution",numbers(q.data(),q.size()));out.add_child("solution_tool0_transform",transform_json(state.getGlobalLinkTransform("tool0")));out.add_child("solution_full_state_readback",state_json(state));}
    }else if(operation=="plan" || operation=="plan_post_anchor"){
      double budget=timed("planning_time_sec",5.);moveit::core::RobotState goal(state);
      if(input.get_child_optional("goal")){auto q=values(input.get_child("goal"),6);goal.setJointGroupPositions(group,q);goal.update();solved=valid(goal);}
      else {auto target=transform(input.get_child("target"));solved=goal.setFromIK(group,target,"tool0",std::min(budget,input.get<double>("ik_timeout_sec")),validity);goal.update();}
      out.put("goal_valid",solved&&valid(goal));
      if(valid(state)&&solved&&valid(goal)){
        auto space=std::make_shared<ompl_interface::JointModelStateSpace>(ompl_interface::ModelBasedStateSpaceSpecification(model,group));
        space->setLongestValidSegmentFraction(.005);
        ompl::geometric::SimpleSetup setup(space);setup.setStateValidityChecker([&](const ompl::base::State* s){moveit::core::RobotState q(state);space->copyToRobotState(q,s);q.update();return valid(q);});
        ompl::base::ScopedState<> a(space),b(space);space->copyToOMPLState(a.get(),state);space->copyToOMPLState(b.get(),goal);setup.setStartAndGoalStates(a,b,1e-9);
        auto planner=std::make_shared<ompl::geometric::RRTConnect>(setup.getSpaceInformation());planner->setRange(0.);setup.setPlanner(planner);
        double remaining=budget-std::chrono::duration<double>(std::chrono::steady_clock::now()-begin).count();
        if(remaining>0)setup.solve(remaining);solved=setup.haveExactSolutionPath();
        remaining=budget-std::chrono::duration<double>(std::chrono::steady_clock::now()-begin).count();
        if(solved&&remaining>0)setup.simplifySolution(remaining);
        if(solved)for(size_t i=0;i<setup.getSolutionPath().getStateCount();++i){auto q=std::make_shared<moveit::core::RobotState>(state);space->copyToRobotState(*q,setup.getSolutionPath().getState(i));q->update();states.push_back(q);}
      }else solved=false;
      out.put("solved",solved);
    }else if(operation=="cartesian"){
      double step=timed("eef_step_m",.08);double jump=input.get<double>("jump_threshold");if(!std::isfinite(jump)||jump<0)throw std::runtime_error("invalid jump threshold");
      EigenSTL::vector_Isometry3d poses;for(auto& p:input.get_child("waypoints"))poses.push_back(transform(p.second));if(poses.empty()||poses.size()>5)throw std::runtime_error("waypoint bounds");
      double fraction=0.;if(valid(state))fraction=moveit::core::CartesianInterpolator::computeCartesianPath(&state,group,states,model->getLinkModel("tool0"),poses,true,moveit::core::MaxEEFStep(step),moveit::core::JumpThreshold(jump),validity);
      out.put("fraction",fraction);out.put("solved",fraction>=1.-1e-9);solved=states.size()>1;
    }else if(operation=="retime"){
      for(auto& row:input.get_child("path")){auto q=values(row.second,6);auto s=std::make_shared<moveit::core::RobotState>(state);s->setJointGroupPositions(group,q);s->update();states.push_back(s);}
      solved=states.size()>1;if(states.size()>20000)throw std::runtime_error("too many trajectory states");out.put("solved",solved);
    }else throw std::runtime_error("unsupported operation");
    if(solved&&!states.empty()){
      robot_trajectory::RobotTrajectory trajectory(model,"alicia");auto previous=start;size_t dense=0;
      for(auto& st:states){std::vector<double> q;st->copyJointGroupPositions(group,q);double delta=0;for(int j=0;j<6;++j)delta=std::max(delta,std::abs(q[j]-previous[j]));size_t n=std::max<size_t>(1,std::ceil(delta/.005));
        if(dense+n>20000)throw std::runtime_error("dense validation budget exceeded");
        for(size_t k=1;k<=n;++k){std::vector<double> a(6);for(int j=0;j<6;++j)a[j]=previous[j]+(q[j]-previous[j])*double(k)/n;moveit::core::RobotState probe(state);probe.setJointGroupPositions(group,a);probe.update();++dense;if(!valid(probe))throw std::runtime_error("dense path collision or bounds");}
        trajectory.addSuffixWayPoint(*st,0.);previous=q;
      }
      double vs=timed("velocity_scaling",1.),as=timed("acceleration_scaling",1.);
      trajectory_processing::IterativeParabolicTimeParameterization timing;if(!timing.computeTimeStamps(trajectory,vs,as))throw std::runtime_error("retiming failed");
      moveit_msgs::RobotTrajectory msg;trajectory.getRobotTrajectoryMsg(msg);ptree rows,names;
      for(auto& name:msg.joint_trajectory.joint_names){ptree x;x.put_value(name);names.push_back({"",x});}
      for(auto& p:msg.joint_trajectory.points){ptree row;row.add_child("positions",numbers(p.positions.data(),p.positions.size()));row.add_child("velocities",numbers(p.velocities.data(),p.velocities.size()));row.add_child("accelerations",numbers(p.accelerations.data(),p.accelerations.size()));row.put("time_from_start_sec",p.time_from_start.toSec());rows.push_back({"",row});}
      out.add_child("joint_names",names);out.add_child("points",rows);out.put("dense_postcheck_count",dense);
    }
    out.put("validity_checks",checks);out.put("wall_sec",std::chrono::duration<double>(std::chrono::steady_clock::now()-begin).count());return out;
  }
};
int main(int argc,char** argv){try{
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
      require(op=="inspect_archived_or_counterfactual_states","read-only diagnostic operation required");
      out=core.query(input);
    }catch(const std::exception& e){out.put("error",e.what());out.put("solved",false);}
    std::ostringstream encoded;boost::property_tree::write_json(encoded,out,false);
    std::cout<<"SIM_RESULT "<<encoded.str()<<std::flush;
  }
  return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<std::endl;return 2;}}
