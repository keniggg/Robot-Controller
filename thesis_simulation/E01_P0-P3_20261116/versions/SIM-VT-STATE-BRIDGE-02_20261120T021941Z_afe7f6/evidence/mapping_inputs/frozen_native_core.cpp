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
#include <set>
#include <ctime>
#include "fixed_fixture_expected.hpp"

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

// Research-only contract. It never accepts a caller-supplied collision pair.
bool apply_fixed_fixture(const ptree& input, planning_scene::PlanningScene& scene,
                         const moveit::core::RobotState& state) {
  const auto binding=input.get_child_optional("fixed_fixture_contact_contract");
  if(!binding)return false;
  using namespace fixed_fixture_research;
  if(binding->size()!=6 || binding->get<std::string>("kind")!="fixed_fixture_contact_contract" ||
     binding->get<std::string>("contract_sha256")!=contract_sha256 ||
     binding->get<std::string>("model_sha256")!=model_sha256 ||
     binding->get<std::string>("scene_sha256")!=scene_sha256)
    throw std::runtime_error("FIXTURE_CONTRACT_IDENTITY_MISMATCH");
  const auto now=std::time(nullptr);
  const auto request_expiry=binding->get<long long>("expires_unix");
  if(now<0 || now>=expires_unix || now>=request_expiry)
    throw std::runtime_error("FIXTURE_CONTRACT_EXPIRED");
  if(request_expiry!=expires_unix)throw std::runtime_error("FIXTURE_CONTRACT_IDENTITY_MISMATCH");
  const bool diagnostic=binding->get<bool>("diagnostic_only");
  if(diagnostic && input.get<std::string>("operation")!="check")
    throw std::runtime_error("FIXTURE_DIAGNOSTIC_CANNOT_PLAN");
  if(scene.getPlanningFrame()!="base_link" ||
     !state.getGlobalLinkTransform("base_link").matrix().isIdentity(0.) ||
     !state.getCollisionBodyTransform("base_link",0).matrix().isIdentity(0.))
    throw std::runtime_error("FIXTURE_BASE_TRANSFORM_CHANGED");
  std::set<std::string> verified;
  for(const auto& item:input.get_child("objects")){
    const auto& shape=item.second;
    const auto id=shape.get<std::string>("id");
    if(!verified.insert(id).second)throw std::runtime_error("FIXTURE_OBJECT_DUPLICATE");
    const WorldObject* expected=nullptr;
    for(const auto& candidate:world)if(id==candidate.id)expected=&candidate;
    if(!expected){
      if(!diagnostic || id.find("diagnostic_obstacle_")!=0)
        throw std::runtime_error("FIXTURE_UNBOUND_OBJECT");
      continue;  // Extra diagnostic geometry is still fully collidable.
    }
    if(shape.get<std::string>("type")!="box")throw std::runtime_error("FIXTURE_SHAPE_CHANGED");
    const auto size=values(shape.get_child("size"),3);
    const auto pose=values(shape.get_child("transform"),16);
    for(int i=0;i<3;++i)if(size[i]!=expected->size[i])throw std::runtime_error("FIXTURE_SIZE_CHANGED");
    for(int i=0;i<16;++i)if(pose[i]!=expected->transform[i])throw std::runtime_error("FIXTURE_POSE_CHANGED");
    const auto actual=scene.getWorld()->getObject(id);
    if(!actual || actual->shapes_.size()!=1 || actual->shapes_.front()->type!=shapes::BOX)
      throw std::runtime_error("FIXTURE_SCENE_OBJECT_CHANGED");
  }
  for(const auto& candidate:world)if(!verified.count(candidate.id))
    throw std::runtime_error("FIXTURE_REQUIRED_OBJECT_MISSING");
  scene.getAllowedCollisionMatrixNonConst().setEntry("base_link","observed_support",true);
  return true;
}

class Core {
  moveit::core::RobotModelPtr model;
  const moveit::core::JointModelGroup* group;
  std::shared_ptr<kdl_kinematics_plugin::KDLKinematicsPlugin> solver;
  unsigned seed;
public:
  Core(const std::string& urdf_path,const std::string& srdf_path,const ptree& config){
    seed=config.get<unsigned>("seed");if(!seed)throw std::runtime_error("nonzero seed required");
    simulation_validation::generator.reset(new random_numbers::RandomNumberGenerator(seed));
    ompl::RNG::setSeed(seed);ompl::msg::setLogLevel(ompl::msg::LOG_ERROR);
    simulation_validation::parameters=config.get_child("parameters");
    auto urdf=urdf::parseURDF(read_text(urdf_path));if(!urdf)throw std::runtime_error("URDF invalid");
    auto srdf=std::make_shared<srdf::Model>();if(!srdf->initString(*urdf,read_text(srdf_path)))throw std::runtime_error("SRDF invalid");
    model=std::make_shared<moveit::core::RobotModel>(urdf,srdf);group=model->getJointModelGroup("alicia");
    if(!group||group->getVariableCount()!=6)throw std::runtime_error("alicia six-joint group required");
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
    if(auto objects=input.get_child_optional("objects"))for(auto& item:*objects){
      auto& o=item.second;shapes::ShapeConstPtr shape;auto kind=o.get<std::string>("type");
      if(kind=="box"){auto v=values(o.get_child("size"),3);for(double x:v)if(x<=0)throw std::runtime_error("invalid box");shape.reset(new shapes::Box(v[0],v[1],v[2]));}
      else if(kind=="plane"){auto v=values(o.get_child("plane"),4);if(std::abs(Eigen::Vector3d(v[0],v[1],v[2]).norm()-1)>1e-6)throw std::runtime_error("nonunit plane");shape.reset(new shapes::Plane(v[0],v[1],v[2],v[3]));}
      else throw std::runtime_error("unsupported scene geometry");
      scene.getWorldNonConst()->addToObject(o.get<std::string>("id"),shape,transform(o.get_child("transform")));
    }
    if(input.get_child_optional("allowed_collision_overrides"))throw std::runtime_error("no ACM override authority");
    moveit::core::RobotState state(model);state.setToDefaultValues();
    auto start=values(input.get_child("start"),6);state.setJointGroupPositions(group,start);
    double opening=input.get<double>("right_finger_position_m");
    if(!std::isfinite(opening)||opening<0||opening>.025)throw std::runtime_error("50mm aperture exceeded");
    state.setVariablePosition("right_finger",opening);state.update();
    scene.setCurrentState(state);
    const bool fixed_fixture=apply_fixed_fixture(input,scene,state);
    out.put("fixed_fixture_pair_applied",fixed_fixture);
    size_t checks=0;auto valid=[&](const moveit::core::RobotState& s){++checks;
      collision_detection::CollisionRequest req;collision_detection::CollisionResult res;scene.checkCollision(req,res,s);
      return s.satisfiesBounds()&&!res.collision;};
    moveit::core::GroupStateValidityCallbackFn validity=[&](moveit::core::RobotState* s,const moveit::core::JointModelGroup* g,const double* q){
      s->setJointGroupPositions(g,q);s->update();return valid(*s);};
    std::string operation=input.get<std::string>("operation");out.put("start_valid",valid(state));
    out.add_child("tool0_transform",transform_json(state.getGlobalLinkTransform("tool0")));
    const auto timed=[&](const char* name,double maximum){double v=input.get<double>(name);if(!std::isfinite(v)||v<=0||v>maximum)throw std::runtime_error("invalid bounded deadline");return v;};
    std::vector<moveit::core::RobotStatePtr> states;
    bool solved=false;
    if(operation=="scene"){
      moveit_msgs::PlanningScene msg;
      auto mask=input.get_optional<uint32_t>("scene_components");
      if(mask){
        moveit_msgs::PlanningSceneComponents components;components.components=*mask;
        scene.getPlanningSceneMsg(msg,components);
      }else scene.getPlanningSceneMsg(msg);
      std::vector<uint8_t> bytes(ros::serialization::serializationLength(msg));
      ros::serialization::OStream stream(bytes.data(),bytes.size());ros::serialization::serialize(stream,msg);
      std::ostringstream encoded;for(uint8_t b:bytes)encoded<<std::hex<<std::setw(2)<<std::setfill('0')<<int(b);
      out.put("scene_wire_hex",encoded.str());
    }else if(operation=="check"){
      out.put("valid",valid(state));
      const auto binding=input.get_child_optional("fixed_fixture_contact_contract");
      if(fixed_fixture && binding->get<bool>("diagnostic_only")){
        collision_detection::CollisionRequest req;
        req.contacts=true;req.max_contacts=100;req.max_contacts_per_pair=1;
        collision_detection::CollisionResult result;
        scene.checkCollision(req,result,state);
        out.put("diagnostic_collision",result.collision);
        out.put("diagnostic_bounds_ok",state.satisfiesBounds());
        ptree contacts;
        for(const auto& pair:result.contacts)for(const auto& item:pair.second){
          ptree contact;
          contact.put("first",pair.first.first);contact.put("second",pair.first.second);
          contact.put("depth_m",item.depth);
          contacts.push_back({"",contact});
        }
        out.add_child("diagnostic_contacts",contacts);
      }
    }
    else if(operation=="ik"){
      double timeout=timed("timeout_sec",5.);auto target=transform(input.get_child("target"));
      solved=state.setFromIK(group,target,"tool0",timeout,validity);state.update();
      out.put("solved",solved);out.put("valid",solved&&valid(state));
      if(solved){std::vector<double> q;state.copyJointGroupPositions(group,q);out.add_child("solution",numbers(q.data(),q.size()));out.add_child("solution_tool0_transform",transform_json(state.getGlobalLinkTransform("tool0")));}
    }else if(operation=="plan"){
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
int main(int argc,char**argv){try{
  if(argc!=4)throw std::runtime_error("usage: core robot.urdf robot.srdf config.json");
  const auto startup_begin=std::chrono::steady_clock::now();
  ptree config;boost::property_tree::read_json(argv[3],config);Core core(argv[1],argv[2],config);
  // Model/FCL construction precedes every sensor-bound request. A neutral
  // collision check establishes readiness only; it grants no motion authority.
  const double neutral[6]={0,0,0,0,0,0};ptree probe;
  probe.put("operation","check");probe.add_child("start",numbers(neutral,6));
  probe.put("right_finger_position_m",0.);ptree ready;
  ready.put("schema",1);ready.put("phase","model_ready");
  ready.put("hardware_connected",false);ready.put("ros_connections",0);
  ready.add_child("neutral_fcl",core.query(probe));
  ready.put("startup_wall_sec",std::chrono::duration<double>(std::chrono::steady_clock::now()-startup_begin).count());
  std::ostringstream ready_json;boost::property_tree::write_json(ready_json,ready,false);
  std::cout<<"SIM_READY "<<ready_json.str()<<std::flush;
  std::string line;while(std::getline(std::cin,line)){if(line.size()>4000000)throw std::runtime_error("query too large");ptree out;try{
      ptree input;std::istringstream in(line);boost::property_tree::read_json(in,input);out=core.query(input);
    }catch(const std::exception&e){out.put("error",e.what());out.put("solved",false);}
    std::ostringstream encoded;boost::property_tree::write_json(encoded,out,false);std::cout<<"SIM_RESULT "<<encoded.str()<<std::flush;
  }return 0;
}catch(const std::exception&e){std::cerr<<e.what()<<std::endl;return 2;}}
