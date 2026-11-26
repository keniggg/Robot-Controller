// Build two immutable boundary meshes and query exact triangle distance with FCL's RSS BVH.
#include <fcl/geometry/bvh/BVH_model.h>
#include <fcl/narrowphase/distance.h>
#include <fcl/math/bv/OBBRSS.h>
#include <memory>
#include <vector>
using Model=fcl::BVHModel<fcl::OBBRSSd>;
struct Pair { Model a,b; };
static int fill(Model& m,const double* points,int n,const int* tri,int k){
    std::vector<fcl::Vector3d> vertices;std::vector<fcl::Triangle> faces;
    for(int i=0;i<n;i++)vertices.emplace_back(points[3*i],points[3*i+1],points[3*i+2]);
    for(int i=0;i<k;i++)faces.emplace_back(tri[3*i],tri[3*i+1],tri[3*i+2]);
    if(m.beginModel(k,n)!=0||m.addSubModel(vertices,faces)!=0||m.endModel()!=0)return -1;
    return 0;
}
extern "C" void* build(const double* a,int n,const int* faces,int k,const double* b,int nb,const int* fb,int kb){
    auto p=std::make_unique<Pair>();
    if(fill(p->a,a,n,faces,k)||fill(p->b,b,nb,fb,kb)) return nullptr;
    return p.release();
}
static fcl::Transform3d transform(const double* m){
    fcl::Transform3d t=fcl::Transform3d::Identity();
    for(int i=0;i<3;i++)for(int j=0;j<4;j++)t.matrix()(i,j)=m[i*4+j];
    return t;
}
extern "C" double pair_distance(void* ptr,const double* a,const double* b,double* witness){
    auto& p=*reinterpret_cast<Pair*>(ptr);
    fcl::DistanceRequestd req(true,false,0,0,1e-12);
    fcl::DistanceResultd result;
    const auto d=fcl::distance(&p.a,transform(a),&p.b,transform(b),req,result);
    for(int i=0;i<2;i++)for(int j=0;j<3;j++)witness[i*3+j]=result.nearest_points[i][j];
    return d;
}
extern "C" void release(void* p){delete reinterpret_cast<Pair*>(p);}

