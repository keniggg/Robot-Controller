// Offline MoveIt/FCL scene evaluation. No ros::init, NodeHandle, master,
// services, subscriptions, controllers, or execution authority.
#include <moveit/planning_scene/planning_scene.h>
#include <moveit/collision_detection_fcl/collision_detector_allocator_fcl.h>
#include <moveit/collision_detection_fcl/collision_common.h>
#include <fcl/geometry/bvh/BVH_model.h>
#include <fcl/math/bv/OBBRSS.h>
#include <urdf_parser/urdf_parser.h>
#include <srdfdom/model.h>
#include <geometric_shapes/shapes.h>
#include <boost/property_tree/ptree.hpp>
#include <boost/property_tree/json_parser.hpp>
#include <fstream>
#include <sstream>
#include <iostream>
#include <cmath>

using boost::property_tree::ptree;
std::string read_file(const std::string& path) {
  std::ifstream in(path); if (!in) throw std::runtime_error("missing input " + path);
  std::ostringstream text; text << in.rdbuf(); return text.str();
}
std::vector<double> numbers(const ptree& v, size_t n) {
  std::vector<double> out;
  for (const auto& x : v) {
    double a=x.second.get_value<double>();
    if (!std::isfinite(a)) throw std::runtime_error("nonfinite query");
    out.push_back(a);
  }
  if(out.size()!=n) throw std::runtime_error("query dimensions differ");
  return out;
}
ptree vector_json(const Eigen::Vector3d& vector) {
  ptree out;
  for(int i=0;i<3;++i) {ptree v;v.put_value(vector[i]);out.push_back({"",v});}
  return out;
}
ptree transform_json(const Eigen::Isometry3d& transform) {
  ptree out;
  for(int i=0;i<4;++i) for(int j=0;j<4;++j) {
    ptree v;v.put_value(transform.matrix()(i,j));out.push_back({"",v});
  }
  return out;
}
int main(int argc,char** argv) {
  try {
    if(argc!=5) throw std::runtime_error("usage: probe robot.urdf robot.srdf query.json results.json");
    auto urdf=urdf::parseURDF(read_file(argv[1]));
    if(!urdf) throw std::runtime_error("invalid URDF");
    auto srdf=std::make_shared<srdf::Model>();
    if(!srdf->initString(*urdf,read_file(argv[2]))) throw std::runtime_error("invalid SRDF");
    auto model=std::make_shared<moveit::core::RobotModel>(urdf,srdf);
    planning_scene::PlanningScene scene(model);
    scene.setActiveCollisionDetector(collision_detection::CollisionDetectorAllocatorFCL::create(),true);
    ptree query; boost::property_tree::read_json(argv[3],query);
    const auto support=numbers(query.get_child("support_plane"),4);
    if(std::abs(std::sqrt(support[0]*support[0]+support[1]*support[1]+support[2]*support[2])-1.)>1e-6)
      throw std::runtime_error("support normal is not unit length");
    scene.getWorldNonConst()->addToObject("observed_support",
      shapes::ShapeConstPtr(new shapes::Plane(support[0],support[1],support[2],support[3])),Eigen::Isometry3d::Identity());
    auto dimensions=numbers(query.get_child("estimated_object_size"),3);
    auto center=numbers(query.get_child("estimated_object_center"),3);
    auto rotation=numbers(query.get_child("estimated_object_rotation_row_major"),9);
    for(double d:dimensions) if(d<=0) throw std::runtime_error("invalid observed object size");
    Eigen::Isometry3d pose=Eigen::Isometry3d::Identity();
    for(int i=0;i<3;i++) {pose.translation()[i]=center[i];for(int j=0;j<3;j++) pose.linear()(i,j)=rotation[3*i+j];}
    if((pose.linear().transpose()*pose.linear()-Eigen::Matrix3d::Identity()).norm()>1e-6 || std::abs(pose.linear().determinant()-1)>1e-6)
      throw std::runtime_error("invalid observed object rotation");
    scene.getWorldNonConst()->addToObject("observed_target",
      shapes::ShapeConstPtr(new shapes::Box(dimensions[0],dimensions[1],dimensions[2])),pose);
    moveit::core::RobotState state(model); state.setToDefaultValues();
    double finger=query.get<double>("right_finger_position_m");
    if(!std::isfinite(finger) || finger<0 || finger>.025) throw std::runtime_error("50 mm aperture command bound");
    state.setVariablePosition("right_finger",finger);
    collision_detection::CollisionRequest request; request.contacts=true;request.max_contacts=100;request.max_contacts_per_pair=5;
    ptree results,rows;size_t count=0;
    for(const auto& item:query.get_child("states")) {
      if(++count>20000) throw std::runtime_error("bounded probe state limit");
      auto q=numbers(item.second,6);
      for(int i=0;i<6;i++)state.setVariablePosition("Joint"+std::to_string(i+1),q[i]);
      state.update();collision_detection::CollisionResult result;scene.checkCollision(request,result,state);
      ptree row,contacts;row.put("collision",result.collision);row.put("bounds",state.satisfiesBounds());
      for(const auto& pair:result.contacts) {
        for(const auto& contact:pair.second) {
          ptree r;r.put("first",pair.first.first);r.put("second",pair.first.second);r.put("depth_m",contact.depth);
          r.put("fcl_body_name_1",contact.body_name_1);
          r.put("fcl_body_name_2",contact.body_name_2);
          r.add_child("position_in_planning_frame_m",vector_json(contact.pos));
          r.add_child("normal_in_planning_frame",vector_json(contact.normal));
          contacts.push_back(std::make_pair("",r));
        }
      }
      row.add_child("contacts",contacts);
      row.add_child("base_link_in_planning_frame_row_major",
                    transform_json(state.getGlobalLinkTransform("base_link")));
      row.add_child("base_collision_in_planning_frame_row_major",
                    transform_json(state.getCollisionBodyTransform("base_link",0)));
      const auto tool=state.getGlobalLinkTransform("tool0");ptree transform;
      for(int i=0;i<4;i++)for(int j=0;j<4;j++){ptree v;v.put_value(tool.matrix()(i,j));transform.push_back(std::make_pair("",v));}
      row.add_child("tool0_transform_row_major",transform);rows.push_back(std::make_pair("",row));
    }
    results.put("schema",1);results.put("ros_connections",0);results.put("state_count",count);
    results.put("scope","actual MoveIt RobotModel/PlanningScene/FCL evaluation, no planning or execution");
    results.put("diagnostic_only",true);
    results.put("contact_normal_convention","raw FCL direction from fcl_body_name_1 to fcl_body_name_2");
    results.put("planning_frame",scene.getPlanningFrame());
    results.put("fcl_header_version",FCL_VERSION);
    const auto support_object=scene.getWorld()->getObject("observed_support");
    results.add_child("support_shape_in_planning_frame_row_major",
                      transform_json(support_object->global_shape_poses_.at(0)));
    const auto base=model->getLinkModel("base_link");
    const auto env=scene.getCollisionEnv();
    const double scale=env->getLinkScale("base_link"), padding=env->getLinkPadding("base_link");
    results.put("base_link_collision_scale",scale);
    results.put("base_link_collision_padding_m",padding);
    const auto base_fcl=collision_detection::createCollisionGeometry(base->getShapes().at(0),scale,padding,base,0);
    const auto support_fcl=collision_detection::createCollisionGeometry(support_object->shapes_.at(0),support_object.get());
    const auto* bvh=dynamic_cast<const fcl::BVHModel<fcl::OBBRSSd>*>(base_fcl->collision_geometry_.get());
    results.put("base_link_factory_node_type",static_cast<int>(base_fcl->collision_geometry_->getNodeType()));
    results.put("support_factory_node_type",static_cast<int>(support_fcl->collision_geometry_->getNodeType()));
    results.put("support_factory_plane",support_fcl->collision_geometry_->getNodeType()==fcl::GEOM_PLANE);
    results.put("base_link_factory_bvh_obbrss_double",bvh!=nullptr);
    if(bvh) {
      results.put("base_link_factory_vertex_count",bvh->num_vertices);
      results.put("base_link_factory_triangle_count",bvh->num_tris);
    }
    results.add_child("states",rows);boost::property_tree::write_json(argv[4],results);
    return 0;
  } catch(const std::exception& e){std::cerr<<e.what()<<std::endl;return 2;}
}
