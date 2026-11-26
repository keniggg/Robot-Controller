// Native MoveIt RobotModel/FCL + MoveIt joint state space + OMPL RRTConnect.
// No ros::init, NodeHandle, ROS transport, hardware or execution callbacks.
#include <moveit/planning_scene/planning_scene.h>
#include <moveit/collision_detection_fcl/collision_detector_allocator_fcl.h>
#include <moveit/ompl_interface/parameterization/joint_space/joint_model_state_space.h>
#include <moveit/robot_trajectory/robot_trajectory.h>
#include <moveit/trajectory_processing/iterative_time_parameterization.h>
#include <ompl/geometric/SimpleSetup.h>
#include <ompl/geometric/planners/rrt/RRTConnect.h>
#include <ompl/util/RandomNumbers.h>
#include <urdf_parser/urdf_parser.h>
#include <srdfdom/model.h>
#include <geometric_shapes/shapes.h>
#include <boost/property_tree/ptree.hpp>
#include <boost/property_tree/json_parser.hpp>
#include <fstream>
#include <sstream>
#include <iostream>
#include <chrono>

using boost::property_tree::ptree;
std::string read_text(const std::string& p) {
  std::ifstream f(p);if(!f)throw std::runtime_error("missing input");
  std::ostringstream o;o<<f.rdbuf();return o.str();
}
std::vector<double> values(const ptree& p,size_t count) {
  std::vector<double> a;for(auto& x:p){double v=x.second.get_value<double>();
    if(!std::isfinite(v))throw std::runtime_error("nonfinite input");a.push_back(v);}
  if(a.size()!=count)throw std::runtime_error("input size mismatch");return a;
}
ptree numbers(const double* a,size_t n) {
  ptree out;for(size_t i=0;i<n;++i){if(!std::isfinite(a[i]))throw std::runtime_error("nonfinite result");
    ptree v;v.put_value(a[i]);out.push_back({"",v});}return out;
}
int main(int argc,char** argv) {
 try {
  if(argc!=5)throw std::runtime_error("core robot.urdf robot.srdf query.json result.json");
  auto urdf=urdf::parseURDF(read_text(argv[1]));if(!urdf)throw std::runtime_error("URDF invalid");
  auto srdf=std::make_shared<srdf::Model>();if(!srdf->initString(*urdf,read_text(argv[2])))throw std::runtime_error("SRDF invalid");
  auto model=std::make_shared<moveit::core::RobotModel>(urdf,srdf);
  ptree query;boost::property_tree::read_json(argv[3],query);
  auto group=model->getJointModelGroup("alicia");
  if(!group || group->getVariableCount()!=6)throw std::runtime_error("six-joint alicia group required");
  if(auto limits=query.get_child_optional("joint_limits"))for(auto& row:*limits){
    auto bound=model->getVariableBounds(row.first);
    bound.velocity_bounded_=true;bound.max_velocity_=row.second.get<double>("max_velocity");
    bound.min_velocity_=-bound.max_velocity_;bound.acceleration_bounded_=true;
    bound.max_acceleration_=row.second.get<double>("max_acceleration");bound.min_acceleration_=-bound.max_acceleration_;
    if(bound.max_velocity_<=0 || bound.max_acceleration_<=0)throw std::runtime_error("invalid original joint limits");
    model->getJointModel(model->getJointOfVariable(row.first)->getName())->setVariableBounds(row.first,bound);
  }
  planning_scene::PlanningScene scene(model);
  scene.setActiveCollisionDetector(collision_detection::CollisionDetectorAllocatorFCL::create(),true);
  if(auto items=query.get_child_optional("objects"))for(auto& item:*items){
    const auto& o=item.second;auto kind=o.get<std::string>("type");shapes::ShapeConstPtr shape;
    if(kind=="plane"){
      auto p=values(o.get_child("plane"),4);
      if(std::abs(std::sqrt(p[0]*p[0]+p[1]*p[1]+p[2]*p[2])-1)>1e-6)throw std::runtime_error("non-unit plane");
      shape.reset(new shapes::Plane(p[0],p[1],p[2],p[3]));
    }else if(kind=="box"){
      auto p=values(o.get_child("size"),3);for(double x:p)if(x<=0)throw std::runtime_error("invalid box");
      shape.reset(new shapes::Box(p[0],p[1],p[2]));
    }else throw std::runtime_error("unsupported scene primitive");
    auto pose=values(o.get_child("transform"),16);Eigen::Isometry3d tf=Eigen::Isometry3d::Identity();
    for(int i=0;i<4;++i)for(int j=0;j<4;++j)tf.matrix()(i,j)=pose[4*i+j];
    if((tf.linear().transpose()*tf.linear()-Eigen::Matrix3d::Identity()).norm()>1e-6 ||
       std::abs(tf.linear().determinant()-1)>1e-6)throw std::runtime_error("invalid scene transform");
    scene.getWorldNonConst()->addToObject(o.get<std::string>("id"),shape,tf);
  }
  moveit::core::RobotState state(model);state.setToDefaultValues();
  double finger=query.get<double>("right_finger_position_m");
  if(!std::isfinite(finger)||finger<0||finger>.025)throw std::runtime_error("50mm aperture exceeded");
  state.setVariablePosition("right_finger",finger);
  auto q0=values(query.get_child("start"),6);state.setJointGroupPositions(group,q0);state.update();
  auto valid=[&](const moveit::core::RobotState& st){
    collision_detection::CollisionRequest req;collision_detection::CollisionResult res;
    scene.checkCollision(req,res,st);return st.satisfiesBounds()&&!res.collision;
  };
  ptree out;out.put("schema",1);out.put("ros_connections",0);out.put("start_valid",valid(state));
  out.put("scope","actual native MoveIt/FCL/OMPL; no execution authority");
  const auto started=std::chrono::steady_clock::now();
  if(query.get<std::string>("operation")=="check"){
    out.put("valid",valid(state));auto tf=state.getGlobalLinkTransform("tool0");
    double m[16];for(int i=0;i<4;++i)for(int j=0;j<4;++j)m[4*i+j]=tf.matrix()(i,j);
    out.add_child("tool0_transform",numbers(m,16));
  }else if(query.get<std::string>("operation")=="plan"){
    double seconds=query.get<double>("planning_time_sec");
    if(!std::isfinite(seconds)||seconds<=0||seconds>5.)throw std::runtime_error("bounded planning time required");
    const auto seed=query.get<unsigned>("seed");ompl::RNG::setSeed(seed);
    auto space=std::make_shared<ompl_interface::JointModelStateSpace>(
      ompl_interface::ModelBasedStateSpaceSpecification(model,group));
    space->setLongestValidSegmentFraction(.005); // original ompl_planning.yaml
    ompl::geometric::SimpleSetup setup(space);size_t checked=0;
    setup.setStateValidityChecker([&](const ompl::base::State* s){
      moveit::core::RobotState candidate(state);space->copyToRobotState(candidate,s);
      candidate.update();++checked;return valid(candidate);
    });
    ompl::base::ScopedState<> start(space),goal(space);space->copyToOMPLState(start.get(),state);
    auto goal_q=values(query.get_child("goal"),6);moveit::core::RobotState goal_state(state);
    goal_state.setJointGroupPositions(group,goal_q);goal_state.update();space->copyToOMPLState(goal.get(),goal_state);
    setup.setStartAndGoalStates(start,goal,1e-9);
    auto planner=std::make_shared<ompl::geometric::RRTConnect>(setup.getSpaceInformation());
    planner->setRange(0.);setup.setPlanner(planner);
    bool solved=false;std::string reason="invalid_start_or_goal";
    if(valid(state)&&valid(goal_state)){
      setup.solve(seconds);solved=setup.haveExactSolutionPath();reason=solved?"exact_solution":"no_exact_solution_in_budget";
    }
    out.put("goal_valid",valid(goal_state));out.put("solved",solved);out.put("reason",reason);
    if(solved){
      const auto& path=setup.getSolutionPath();robot_trajectory::RobotTrajectory trajectory(model,"alicia");
      moveit::core::RobotState point(state);std::vector<double> previous=q0;size_t dense_checks=0;
      for(size_t i=0;i<path.getStateCount();++i){
        space->copyToRobotState(point,path.getState(i));point.update();
        std::vector<double> current;point.copyJointGroupPositions(group,current);
        double maximum=0.;for(int j=0;j<6;++j)maximum=std::max(maximum,std::abs(current[j]-previous[j]));
        const size_t n=std::max<size_t>(1,std::ceil(maximum/.005));
        if(dense_checks+n>20000)throw std::runtime_error("postcheck budget exceeded");
        for(size_t k=1;k<=n;++k){std::vector<double> q(6);for(int j=0;j<6;++j)q[j]=previous[j]+(current[j]-previous[j])*double(k)/n;
          moveit::core::RobotState st(state);st.setJointGroupPositions(group,q);st.update();++dense_checks;
          if(!valid(st))throw std::runtime_error("dense postcheck collision or bounds");}
        trajectory.addSuffixWayPoint(point,0.);previous=current;
      }
      double vs=query.get<double>("velocity_scaling"),as=query.get<double>("acceleration_scaling");
      if(!(vs>0&&vs<=1&&as>0&&as<=1))throw std::runtime_error("invalid timing scale");
      trajectory_processing::IterativeParabolicTimeParameterization timing;
      if(!timing.computeTimeStamps(trajectory,vs,as))throw std::runtime_error("MoveIt retiming failed");
      moveit_msgs::RobotTrajectory msg;trajectory.getRobotTrajectoryMsg(msg);ptree rows,names;
      for(auto& name:msg.joint_trajectory.joint_names){ptree n;n.put_value(name);names.push_back({"",n});}
      for(auto& p:msg.joint_trajectory.points){ptree row;row.add_child("positions",numbers(p.positions.data(),p.positions.size()));
        row.add_child("velocities",numbers(p.velocities.data(),p.velocities.size()));row.add_child("accelerations",numbers(p.accelerations.data(),p.accelerations.size()));
        row.put("time_from_start_sec",p.time_from_start.toSec());rows.push_back({"",row});}
      out.add_child("joint_names",names);out.add_child("points",rows);out.put("dense_postcheck_count",dense_checks);
    }
    out.put("validity_checks",checked);out.put("seed",seed);
  }else throw std::runtime_error("unsupported native operation");
  out.put("wall_sec",std::chrono::duration<double>(std::chrono::steady_clock::now()-started).count());
  boost::property_tree::write_json(argv[4],out);return 0;
 }catch(const std::exception& e){std::cerr<<e.what()<<std::endl;return 2;}
}
