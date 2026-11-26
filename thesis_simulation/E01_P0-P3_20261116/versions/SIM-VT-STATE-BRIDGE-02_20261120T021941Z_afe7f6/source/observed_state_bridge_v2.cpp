// Static-only native MoveIt RobotState and FCL observation. No ROS node, IK,
// planning, execution, command bridge, or simulator.
#include <moveit/robot_state/robot_state.h>
#include <moveit/version.h>
#include <geometric_shapes/shapes.h>
#include <urdf_parser/urdf_parser.h>
#include <srdfdom/model.h>
#include <boost/property_tree/json_parser.hpp>
#include <ctime>
#include <cmath>
#include <iomanip>
#include <fstream>
#include <sstream>
#include <iostream>
#include <set>
#include <vector>
#include <map>
#include <limits>
#include <stdexcept>

using boost::property_tree::ptree;
const std::vector<std::string> names={"Joint1","Joint2","Joint3","Joint4","Joint5","Joint6",
                                      "left_finger","right_finger"};
const std::string left="left_finger", right="right_finger";

void require(bool v,const char* msg) { if(!v) throw std::runtime_error(msg); }
std::string read_text(const std::string& p) {
  std::ifstream file(p,std::ios::binary); require(bool(file),"missing input");
  std::ostringstream s;s<<file.rdbuf();return s.str();
}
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
ptree numbers(const double* p,size_t n) {
  ptree a;for(size_t i=0;i<n;i++){ptree b;b.put_value(value(p[i]));a.push_back({"",b});}return a;
}
ptree matrix(const Eigen::Isometry3d& t) {
  double a[16];for(int i=0;i<4;i++)for(int j=0;j<4;j++)a[i*4+j]=t.matrix()(i,j);return numbers(a,16);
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

void resolve_mesh(std::map<std::string,std::vector<std::string>>& collision_sources, urdf::ModelInterfaceSharedPtr u, const std::string& root) {
  const std::string prefix="package://alicia_d_descriptions/meshes/";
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

ptree shape_geometry(moveit::core::RobotState& s,const moveit::core::RobotModelConstPtr& model,
                     const std::map<std::string,std::vector<std::string>>& mesh_sources,ptree& collision_bodies) {
  ptree transforms;
  for(const auto* link:model->getLinkModels()){
    const std::string n=link->getName();transforms.add_child(n,matrix(s.getGlobalLinkTransform(link)));
    if(link->getShapes().empty())continue;
    const auto it=mesh_sources.find(n);
    require(it!=mesh_sources.end() && link->getShapes().size()==it->second.size(),
            "original collision mesh could not all be loaded");
    ptree pieces;
    for(size_t i=0;i<link->getShapes().size();i++){
      const auto& shape=link->getShapes()[i];
      require(shape->type==shapes::MESH,"original collision mesh type differs");
      const auto& mesh=*static_cast<const shapes::Mesh*>(shape.get());
      require(mesh.vertex_count>0 && mesh.triangle_count>0,"collision mesh not instantiated");
      ptree piece;
      piece.put("shape_type","MESH");piece.put("mesh_resource",it->second[i]);
      piece.put("vertex_count",mesh.vertex_count);piece.put("triangle_count",mesh.triangle_count);
      piece.add_child("collision_origin",matrix(link->getCollisionOriginTransforms()[i]));
      piece.add_child("collision_world_transform",matrix(s.getCollisionBodyTransform(link,i)));
      // Arrays permit a geometric cross-check without treating the resource URI
      // or matching vertex counts alone as evidence.
      piece.add_child("vertices_local_xyz",numbers(mesh.vertices,3*mesh.vertex_count));
      ptree vi;
      for(unsigned v=0;v<3*mesh.triangle_count;v++){ptree k;k.put_value(mesh.triangles[v]);vi.push_back({"",k});}
      piece.add_child("triangle_indices",vi);
      pieces.push_back({"",piece});
    }
    collision_bodies.add_child(n,pieces);
  }
  require(collision_bodies.size()==mesh_sources.size(),"model lost collision-geometry links");
  return transforms;
}

int main(int argc,char** argv){
  try{
    require(argc==5 || argc==6,"usage: bridge URDF SRDF OPERATION ARCHIVED_MESH_ROOT [CONTRACT]");
    const std::string mode=argv[3];
    const bool original=mode=="probe_original_state", observed=mode=="probe_observed_state",
               check=mode=="check_observed_state";
    require(original||observed||check,"no such static-only operation");
    require(argc==5,"FCL contract cannot be applied because frozen wrist collision geometry differs");
    ptree req;boost::property_tree::read_json(std::cin,req);
    std::set<std::string> keys={"operation","state_kind","model_hash","scene_hash","source_run_id",
                               "source_step","simulation_time","units","joint_positions"};
    if(check)keys.insert("objects");
    exact_fields(req,keys);
    require(key(req,"operation")==mode && key(req,"state_kind")=="measured_bilateral_joint_state" &&
            hash_format(key(req,"model_hash")) && hash_format(key(req,"scene_hash")) &&
            key(req,"source_run_id")=="SIM-VT-SETTLE-03_20261119T161332Z_970a5b_physical" &&
            req.get<unsigned>("source_step")==128 &&
            req.get<double>("simulation_time")==.25600000000000017,"wrong archive state source");
    const auto q=positions(req);
    auto urdf=urdf::parseURDF(read_text(argv[1]));require(bool(urdf),"invalid URDF");
    auto srdf=std::make_shared<srdf::Model>();require(srdf->initString(*urdf,read_text(argv[2])),"invalid SRDF");
    std::map<std::string,std::vector<std::string>> mesh_sources;resolve_mesh(mesh_sources,urdf,argv[4]);
    auto model=std::make_shared<moveit::core::RobotModel>(urdf,srdf);
    require(model->getVariableCount()==names.size(),"unexpected RobotModel movable variable count");
    const auto& jnames=model->getVariableNames();
    require(std::set<std::string>(jnames.begin(),jnames.end())==std::set<std::string>(names.begin(),names.end()),
            "RobotModel variable names differ");
    require(model->getModelFrame()=="base_link","unexpected planning frame");
    const auto* lj=model->getJointModel(left);const auto* rj=model->getJointModel(right);
    require(lj && rj && !rj->getMimic(),"finger JointModel identity missing");
    const auto& lb=model->getVariableBounds(left);const auto& rb=model->getVariableBounds(right);
    require(lb.position_bounded_ && rb.position_bounded_ &&
            lb.min_position_==-.05 && lb.max_position_==0. && rb.min_position_==0. && rb.max_position_==.05,
            "frozen mechanical bounds differ");
    require((original && lj->getMimic()==rj && lj->getMimicFactor()==-1. && lj->getMimicOffset()==0.) ||
            (!original && !lj->getMimic()),"URDF mimic branch mismatch");
    ptree record;
    for(const char* field:{"operation","state_kind","model_hash","scene_hash","source_run_id","source_step","simulation_time","units","joint_positions"})
      record.add_child(field,req.get_child(field));
    record.put("moveit_version",MOVEIT_VERSION_STR);record.put("fcl_invocation_count",0);
    record.put("planning_frame",model->getModelFrame());
    record.put("original_command_path_invoked",false);record.put("motion_authority",false);
    record.put("hardware_connected",false);record.put("integrations",0);
    record.put("actuator_target_writes",0);record.put("ctrl_writes",0);record.put("planned",false);
    record.put("model_left_is_mimic",bool(lj->getMimic()));
    ptree bounds;
    for(const auto& n:names){
      const auto& b=model->getVariableBounds(n);
      require(b.position_bounded_ && q.at(n)>=b.min_position_ && q.at(n)<=b.max_position_,
              "observed joint violates mechanical position bounds");
      double a[2]={b.min_position_,b.max_position_};
      bounds.add_child(n,numbers(a,2));
    }
    record.add_child("mechanical_position_bounds",bounds);
    moveit::core::RobotState s(model);s.setToDefaultValues();
    for(size_t i=0;i<6;i++)s.setVariablePosition(names[i],q.at(names[i]));
    s.setVariablePosition(left,q.at(left));s.setVariablePosition(right,q.at(right));s.update();
    record.add_child("left_then_right_readback",state_json(s));
    record.put("left_then_right_exact",equal(s,q));record.put("left_then_right_satisfies_bounds",s.satisfiesBounds(0.0));
    if(original){
      s.setVariablePosition(right,q.at(right));s.setVariablePosition(left,q.at(left));s.update();
      record.add_child("right_then_left_readback",state_json(s));
      record.put("right_then_left_exact",equal(s,q));record.put("right_then_left_satisfies_bounds",s.satisfiesBounds(0.0));
      record.put("right_then_left_satisfies_mimic",s.getVariablePosition(left)==-s.getVariablePosition(right));
      s.setVariablePosition(right,q.at(right));s.update();
      record.add_child("after_reapplying_right_readback",state_json(s));
      record.put("after_reapplying_right_exact",equal(s,q));
      record.put("exact_native_state",equal(s,q)&&s.getVariablePosition(left)==-s.getVariablePosition(right));
    }else{
      require(equal(s,q)&&s.satisfiesBounds(0.0),"RobotState readback of exact bilateral positions failed");
      record.put("exact_native_state",true);
    }
    record.add_child("joint_readback",state_json(s));
    ptree geometry;record.add_child("link_world_transforms",shape_geometry(s,model,mesh_sources,geometry));
    record.add_child("collision_bodies",geometry);record.put("actual_fcl_executed",false);
    if(check){
      record.put("collision_status","BLOCKED");
      record.put("collision_blocker","FROZEN_WRIST_COLLISION_GEOMETRY_MISMATCH");
      record.put("collision_result_available",false);
    }
    boost::property_tree::write_json(std::cout,record,false);
    return 0;
  }catch(const std::exception& e){std::cerr<<e.what()<<std::endl;return 2;}
}
