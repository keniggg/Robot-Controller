// Static FCL mesh and box queries. No middleware, controller, or simulator runtime.
#include <fcl/fcl.h>
#include <fstream>
#include <iostream>
#include <iomanip>
#include <memory>
#include <string>
#include <vector>
#include <stdexcept>
using Model = fcl::BVHModel<fcl::OBBRSSd>;
template<class T> T read(std::ifstream& f) {
  T x{};
  if(!f.read(reinterpret_cast<char*>(&x),sizeof(x))) throw std::runtime_error("truncated shape stream");
  return x;
}
int main(int argc,char** argv) {
  if(argc!=3) return 2;
  std::ifstream shape(argv[1],std::ios::binary), query(argv[2]);
  int n=read<int32_t>(shape);
  std::vector<std::shared_ptr<fcl::CollisionGeometryd>> models;
  for(int i=0;i<n;++i) {
    int nv=read<int32_t>(shape);
    if(nv==0) {
      double x=read<double>(shape),y=read<double>(shape),z=read<double>(shape);
      models.push_back(std::make_shared<fcl::Boxd>(x,y,z));
    } else {
      int nf=read<int32_t>(shape);
      std::vector<fcl::Vector3d> vs(nv);
      for(auto& v:vs) for(int c=0;c<3;c++) v[c]=read<double>(shape);
      std::vector<fcl::Triangle> fs(nf);
      for(auto& f:fs) for(int c=0;c<3;c++) f[c]=read<int32_t>(shape);
      auto mesh=std::make_shared<Model>();
      mesh->beginModel(nf,nv); mesh->addSubModel(vs,fs); mesh->endModel();
      models.push_back(mesh);
    }
  }
  std::string pose;
  std::cout<<"pose,i,j,collision,distance_m,triangle_i,triangle_j,contact_x_m,contact_y_m,contact_z_m\n"<<std::setprecision(17);
  while(query>>pose) {
    std::vector<fcl::Transform3d> tf(n,fcl::Transform3d::Identity());
    for(auto& t:tf) {
      for(int a=0;a<3;a++) for(int b=0;b<3;b++) query>>t.linear()(a,b);
      for(int a=0;a<3;a++) query>>t.translation()[a];
    }
    unsigned int np;query>>np;
    for(unsigned int p=0;p<np;p++) {
      int i,j;query>>i>>j;
      fcl::CollisionResultd res;
      fcl::CollisionRequestd req(1,true);
      fcl::collide(models.at(i).get(),tf[i],models.at(j).get(),tf[j],req,res);
      bool hit=res.isCollision(); double distance=0;
      std::cout<<pose<<","<<i<<","<<j<<","<<hit<<",";
      if(hit) {
        const auto& c=res.getContact(0);
        std::cout<<"0,"<<c.b1<<","<<c.b2<<","<<c.pos.x()<<","<<c.pos.y()<<","<<c.pos.z()<<"\n";
      } else {
        fcl::DistanceRequestd dr(false,false);fcl::DistanceResultd ds;
        distance=fcl::distance(models.at(i).get(),tf[i],models.at(j).get(),tf[j],dr,ds);
        if(distance<0||!std::isfinite(distance)) return 3;
        std::cout<<distance<<",,,,,\n";
      }
    }
    if(!query) return 4;
  }
  return 0;
}
