// Static-only native MoveIt RobotState and FCL observation. No ROS node, IK,
// planning, execution, command bridge, or simulator.
#include <moveit/robot_state/robot_state.h>
#include <moveit/version.h>
#include <moveit/planning_scene/planning_scene.h>
#include <moveit/collision_detection_fcl/collision_detector_allocator_fcl.h>
#include <fcl/config.h>
#include <openssl/sha.h>
#include <fcntl.h>
#include <sys/prctl.h>
#include <unistd.h>
#include <cstdlib>
#include <cstring>
#include <cerrno>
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
const std::string model_hash="f2dc05fafac156151564496982ebadad54f828720a2fc76e673458cd1a8fae57";
const std::string handoff_urdf_sha="9fd279d45fffdebc7314fa76a311290c0a7ffe29ff1abce3f020684389fa34ec";
const std::string srdf_hash="ac14d9a4de083d30444b3c8e762bc166a61382ec334ac455a93ac792ae6a42c2";
const std::string mesh_package="package://alicia_d_descriptions/meshes/";
const std::string measured_mesh="Grasp_base_measured_camera.STL";
const std::string measured_mesh_sha="07e4d4e1438f859511e38f6978e03347dda50ef204312dd1e5cfb4220f8036e7";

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
      // State ID, immutable resources and FK are retained; avoid re-emitting geometry arrays.
      pieces.push_back({"",piece});
    }
    collision_bodies.add_child(n,pieces);
  }
  require(collision_bodies.size()==mesh_sources.size(),"model lost collision-geometry links");
  return transforms;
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
ptree distance_json(const collision_detection::DistanceResult& d) {
  ptree out;
  const auto& a=d.minimum_distance;
  out.put("native_collision_flag",d.collision);
  const bool available=std::isfinite(a.distance) && a.distance!=std::numeric_limits<double>::max() &&
                       !a.link_names[0].empty() && !a.link_names[1].empty();
  out.put("available",available);
  out.put("positive_clearance",available && a.distance>0. && !d.collision);
  if(available){
    out.put("distance_m",a.distance);
    out.put("first",a.link_names[0]);out.put("second",a.link_names[1]);
    out.add_child("nearest_point_first_world_m",numbers(a.nearest_points[0].data(),3));
    out.add_child("nearest_point_second_world_m",numbers(a.nearest_points[1].data(),3));
  }
  return out;
}
void verify_checkpoint(const std::string& path,const std::string& expected_sha,const ptree& req) {
  const auto bytes=read_text(path);
  require(sha_bytes(bytes)==expected_sha && expected_sha==key(req,"checkpoint_sha256"),
          "saved checkpoint digest mismatch");
  ptree cp; std::istringstream stream(bytes);boost::property_tree::read_json(stream,cp);
  require(key(cp,"run_id")==key(req,"observation_run_id") &&
          key(cp,"source_run_id")==key(req,"source_run_id") && key(cp,"model_sha256")==model_hash &&
          cp.get<unsigned>("source_step")==req.get<unsigned>("source_step") &&
          cp.get<unsigned>("step")==req.get<unsigned>("source_step")-128 &&
          cp.get<double>("simulation_time_s")==req.get<double>("simulation_time"),
          "saved checkpoint clock/source mismatch");
  const auto state=vals(cp.get_child("state"),146);
  const auto qpos=vals(cp.get_child("qpos"),15);
  (void)vals(cp.get_child("qvel"),14);
  (void)vals(cp.get_child("ctrl"),8);
  require(state[0]==cp.get<double>("simulation_time_s") &&
          std::equal(qpos.begin(),qpos.end(),state.begin()+1), "integration data and positions disagree");
  const auto q=positions(req);
  const auto& cq=cp.get_child("robot_named_qpos");
  exact_fields(cq,std::set<std::string>(names.begin(),names.end()));
  for(size_t i=0;i<names.size();i++)
    require(q.at(names[i])==qpos[i] && qpos[i]==cq.get<double>(names[i]),"checkpoint positions mismatch");
  const auto cp_o=read_objects(cp.get_child("world_objects"));
  const auto req_o=read_objects(req.get_child("objects"));
  require(cp_o.size()==req_o.size(),"different checkpoint world count");
  for(const auto& x:cp_o)
    require(req_o.count(x.first) && exact_vector(x.second.first,req_o.at(x.first).first) &&
            exact_vector(x.second.second,req_o.at(x.first).second),"checkpoint world geometry differs");
  const auto& carton=cp_o.at("diagnostic_target").second;
  require(carton[3]==qpos[8] && carton[7]==qpos[9] && carton[11]==qpos[10],
          "carton center does not match checkpoint free joint");
}
void begin_one_use(const std::string& path,const std::string& content) {
  const auto output=std::getenv("SIMULATION_VALIDATION_OUTPUT");
  // The contract pins a single worker output folder and sentinel. A copied
  // token does not authorize a second worker in a different folder.
  require(output && path==std::string(output)+"/fcl_single_use.lock", "one-use output is not this bound worker");
  const int fd=open(path.c_str(),O_WRONLY|O_CREAT|O_EXCL|O_NOFOLLOW|O_CLOEXEC,0600);
  require(fd>=0,"contract already consumed or marker could not be created");
  const auto n=write(fd,content.data(),content.size());
  const auto synced=fsync(fd);
  const auto closed=close(fd);
  require(n==static_cast<ssize_t>(content.size()) && synced==0 && closed==0,
          "one-use receipt could not be durably recorded");
}

void check_static(const ptree& req,const std::string& raw_request,char** argv,
                  const std::set<std::string>& loaded_meshes,const moveit::core::RobotModelConstPtr& model,
                  const moveit::core::RobotState& s,ptree& out) {
  validate_runtime_scope();
  const auto contract_bytes=read_text(argv[5]);
  ptree c; std::istringstream input(contract_bytes); boost::property_tree::read_json(input,c);
  exact_fields(c,{"kind","authorized","operation","issued_unix","expires_unix","max_queries","motion_authority",
                  "binary_sha256","urdf_sha256","srdf_sha256","request_sha256","model_sha256","scene_sha256",
                  "scene_path","fk_receipt_sha256","fk_receipt_path","compiled_geometry_receipt_sha256",
                  "compiled_geometry_receipt_path","allowed_pair","mesh_sha256","world_objects","joint_positions",
                  "consume_marker","representation","checkpoint_sha256","checkpoint_path"});
  const auto now=std::time(nullptr);
  const auto issued=c.get<long long>("issued_unix"),exp=c.get<long long>("expires_unix");
  require(key(c,"kind")=="same_state_static_fcl_single_use" && c.get<bool>("authorized") &&
          key(c,"operation")=="check_observed_state" && c.get<int>("max_queries")==1 && !c.get<bool>("motion_authority") &&
          issued>0 && now>=issued && now<exp && exp-issued<=600 &&
          key(c,"representation")=="measured_camera_triangle_mesh",
          "invalid, expired or mislabeled diagnostic static contract");
  require(key(c,"binary_sha256")==sha_file("/proc/self/exe") &&
          key(c,"urdf_sha256")==handoff_urdf_sha && key(c,"urdf_sha256")==sha_file(argv[1]) && key(c,"srdf_sha256")==srdf_hash &&
          key(c,"request_sha256")==sha_bytes(raw_request) && key(c,"model_sha256")==model_hash &&
          key(c,"scene_sha256")==key(req,"scene_hash") &&
          key(c,"scene_sha256")==sha_file(key(c,"scene_path")) &&
          key(c,"fk_receipt_sha256")==sha_file(key(c,"fk_receipt_path")) &&
          key(c,"compiled_geometry_receipt_sha256")==sha_file(key(c,"compiled_geometry_receipt_path")),
          "static authority source fingerprint differs");
  verify_checkpoint(key(c,"checkpoint_path"),key(c,"checkpoint_sha256"),req);
  std::vector<std::string> allowed;
  for(const auto& x:c.get_child("allowed_pair")){
    require(x.first.empty(),"allowed_pair must be a two-element array");
    allowed.push_back(x.second.get_value<std::string>());
  }
  require(allowed==std::vector<std::string>({"base_link","observed_support"}),"ACM pair outside fixed installation");
  const auto& hashes=c.get_child("mesh_sha256"); exact_fields(hashes,loaded_meshes);
  for(const auto& name:loaded_meshes)
    require(hashes.get_child(ptree::path_type(name,'/')).get_value<std::string>()==
                sha_file(std::string(argv[4])+"/"+name), "pinned CAD source changed");
  require(s.getGlobalLinkTransform("base_link").matrix().isIdentity(0.) &&
          s.getCollisionBodyTransform("base_link",0).matrix().isIdentity(0.),
          "fixed robot base transform differs");
  const auto objects=read_objects(req.get_child("objects"));
  verify_world(objects);
  const auto bound=read_objects(c.get_child("world_objects"));
  require(bound.size()==objects.size(),"bound world differs");
  for(const auto& x:objects){
    require(bound.count(x.first) && exact_vector(x.second.first,bound.at(x.first).first) &&
            exact_vector(x.second.second,bound.at(x.first).second),"request world differs from contract");
  }
  std::map<std::string,double> q;
  const auto& bound_q=c.get_child("joint_positions");
  exact_fields(bound_q,std::set<std::string>(names.begin(),names.end()));
  for(const auto& n:names) q[n]=value(bound_q.get<double>(n));
  require(exactly_named(positions(req),q) && equal(s,q) && s.satisfiesBounds(0.),
          "same-state exact RobotState gate failed");

  planning_scene::PlanningScene scene(model);
  scene.setActiveCollisionDetector(collision_detection::CollisionDetectorAllocatorFCL::create(),true);
  require(scene.getPlanningFrame()=="base_link" && scene.getActiveCollisionDetectorName()=="FCL","native FCL is not active");
  scene.setCurrentState(s);
  for(const auto& x:objects) {
    const auto& size=x.second.first;
    scene.getWorldNonConst()->addToObject(x.first,shapes::ShapeConstPtr(new shapes::Box(size[0],size[1],size[2])),
                                        object_transform(x.second.second));
    const auto actual=scene.getWorld()->getObject(x.first);
    require(actual && actual->shapes_.size()==1 && actual->shape_poses_.size()==1 &&
            actual->shapes_[0]->type==shapes::BOX &&
            actual->shape_poses_[0].matrix()==object_transform(x.second.second).matrix(),
            "PlanningScene world was not read back exactly");
  }
  const auto before=scene.getAllowedCollisionMatrix();
  auto& acm=scene.getAllowedCollisionMatrixNonConst();
  acm.setEntry("base_link","observed_support",true);
  // Verify effective pair semantics across all robot links/world IDs and
  // preserve native defaults. The only allowed addition is the mount pair.
  std::vector<std::string> acm_names;
  before.getAllEntryNames(acm_names);
  for(const auto* link:model->getLinkModels()) acm_names.push_back(link->getName());
  for(const auto& x:objects) acm_names.push_back(x.first);
  const std::set<std::string> all_names(acm_names.begin(),acm_names.end());
  for(const auto& a:all_names) for(const auto& b:all_names) {
    collision_detection::AllowedCollision::Type oldType,newType;
    const bool oldExists=before.getAllowedCollision(a,b,oldType), newExists=acm.getAllowedCollision(a,b,newType);
    const bool fixture=(a=="base_link" && b=="observed_support") || (b=="base_link" && a=="observed_support");
    if(fixture) require(newExists && newType==collision_detection::AllowedCollision::ALWAYS,"fixed ACM missing");
    else require(oldExists==newExists && (!oldExists || oldType==newType),"additional ACM change");
  }
  ptree pads;
  for(const auto* link:model->getLinkModelsWithCollisionGeometry()){
    const auto n=link->getName();
    const double padding=scene.getCollisionEnv()->getLinkPadding(n);
    const double scale=scene.getCollisionEnv()->getLinkScale(n);
    require(padding==0. && scale==1.,"unexpected implicit collision padding/scale");
    ptree one;one.put("padding_m",padding);one.put("scale",scale);pads.add_child(n,one);
  }
  out.add_child("collision_padding_scale",pads);
  out.add_child("collision_acm_before",acm_json(before));
  out.add_child("collision_acm_after",acm_json(acm));
  out.add_child("world_objects",req.get_child("objects"));
  out.put("used_contract_sha256",sha_bytes(contract_bytes));
  begin_one_use(key(c,"consume_marker"),sha_bytes(contract_bytes)+"\n");
  collision_detection::CollisionRequest request;
  request.contacts=true; request.max_contacts=100000; request.max_contacts_per_pair=2000;
  collision_detection::CollisionResult result;
  scene.checkCollision(request,result,s,acm);  // Single actual static collision request.
  out.put("fcl_invocation_count",1);out.put("actual_fcl_executed",true);
  out.put("numerical_collision",result.collision);out.put("contact_count",result.contact_count);
  out.put("contact_limit_total",request.max_contacts);out.put("contact_limit_per_body_pair",request.max_contacts_per_pair);
  bool capped=result.contact_count>=request.max_contacts;
  ptree pairs;
  for(const auto& p:result.contacts) {
    ptree row,contacts;
    row.put("first",p.first.first);row.put("second",p.first.second);
    capped=capped || p.second.size()>=request.max_contacts_per_pair;
    for(const auto& x:p.second){
      ptree contact;
      contact.put("body_name_1",x.body_name_1);contact.put("body_name_2",x.body_name_2);
      contact.put("body_type_1",x.body_type_1);contact.put("body_type_2",x.body_type_2);
      contact.put("depth_m",value(x.depth));
      contact.add_child("position_world_m",numbers(x.pos.data(),3));
      contact.add_child("normal_world",numbers(x.normal.data(),3));
      contacts.push_back({"",contact});
    }
    row.add_child("contacts",contacts);pairs.push_back({"",row});
  }
  out.add_child("colliding_pairs",pairs);out.put("contact_cap_reached",capped);
  out.put("world_world_queried",false);
  out.put("collision_scope","robot vs world using native environment; robot self using original SRDF and unpadded self environment");
  // The corresponding native helper's distance flag would overwrite the world
  // distance with self. Archive the two separate minima in the same state.
  // These are distance-only diagnostics, not another scene-hit invocation.
  collision_detection::DistanceRequest distances;
  distances.enable_nearest_points=true; distances.acm=&acm;
  collision_detection::DistanceResult world_distance,self_distance;
  scene.getCollisionEnv()->distanceRobot(distances,world_distance,s);
  scene.getCollisionEnvUnpadded()->distanceSelf(distances,self_distance,s);
  out.add_child("distance_robot_world",distance_json(world_distance));
  out.add_child("distance_robot_self",distance_json(self_distance));
  out.put("collision_result_available",true);
  out.put("cross_engine_pass_authority",false);
}

int main(int argc,char** argv){
  try{
    require(argc==5 || argc==6,"usage: bridge URDF SRDF OPERATION ARCHIVED_MESH_ROOT [CONTRACT]");
    const std::string mode=argv[3];
    const bool original=false,check=mode=="check_observed_state";
    require(check && argc==6,"only same-state bounded-hold checkpoint FCL is permitted");
    validate_runtime_scope();
    std::ostringstream inp;inp<<std::cin.rdbuf();
    const auto raw_request=inp.str();
    ptree req;std::istringstream stream(raw_request);boost::property_tree::read_json(stream,req);
    std::set<std::string> keys={"operation","state_kind","model_hash","scene_hash","source_run_id",
                               "source_step","simulation_time","units","joint_positions"};
    keys.insert("objects");keys.insert("observation_run_id");keys.insert("checkpoint_sha256");
    exact_fields(req,keys);
    require(key(req,"operation")==mode && key(req,"state_kind")=="measured_bilateral_joint_state" &&
            key(req,"model_hash")==model_hash && hash_format(key(req,"scene_hash")) &&
            key(req,"source_run_id")=="SIM-VT-SETTLE-03_20261119T161332Z_970a5b_physical" &&
            key(req,"observation_run_id").find("SIM-VT-CONTROL-HANDOFF-01_")==0 &&
            hash_format(key(req,"checkpoint_sha256")) &&
            req.get<unsigned>("source_step")>=128 && req.get<unsigned>("source_step")<=1128,
            "wrong continuation state source or step");
    double derived_t=.25600000000000017;
    for(unsigned k=128;k<req.get<unsigned>("source_step");k++)derived_t+=.002;
    require(req.get<double>("simulation_time")==derived_t,"non-continuous or altered source time");
    const auto q=positions(req);
    auto urdf=urdf::parseURDF(read_text(argv[1]));require(bool(urdf),"invalid URDF");
    const auto srdf_bytes=read_text(argv[2]);
    require(sha_bytes(srdf_bytes)==srdf_hash,"original frozen SRDF source differs");
    auto srdf=std::make_shared<srdf::Model>();require(srdf->initString(*urdf,srdf_bytes),"invalid SRDF");
    std::map<std::string,std::vector<std::string>> mesh_sources;
    std::set<std::string> mesh_files;resolve_mesh(mesh_sources,mesh_files,urdf,argv[4]);
    const auto& wrist=mesh_sources.at("Grasp_base");
    require(wrist.size()==1 && (wrist[0]==mesh_package+measured_mesh ||
          (!check && wrist[0]==mesh_package+"Grasp_base_mujoco_collision_hull.STL")),"unexpected observed collision geometry");
    if(wrist[0]==mesh_package+measured_mesh)
      require(sha_file(std::string(argv[4])+"/"+measured_mesh)==measured_mesh_sha,"frozen measured wrist resource changed");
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
    for(const char* field:{"operation","state_kind","model_hash","scene_hash","source_run_id","source_step","simulation_time","units","joint_positions","observation_run_id","checkpoint_sha256"})
      record.add_child(field,req.get_child(field));
    record.put("moveit_version",MOVEIT_VERSION_STR);record.put("fcl_version_at_compile",FCL_VERSION);
    record.put("wrist_collision_representation",wrist[0]==mesh_package+measured_mesh?
               "measured_camera_triangle_mesh":"mujoco_compiled_collision_hull");
    record.put("fcl_invocation_count",0);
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
    if(check) check_static(req,raw_request,argv,mesh_files,model,s,record);
    boost::property_tree::write_json(std::cout,record,false);
    return 0;
  }catch(const std::exception& e){std::cerr<<e.what()<<std::endl;return 2;}
}
