// In-process adaptation of the frozen 06-PREP geometry/fcl_static.cpp.
#include "common.hpp"
#include "generated_pins.hpp"
#include <fcl/fcl.h>
#include <sstream>
using Mesh = fcl::BVHModel<fcl::OBBRSSd>;
template<class T> static T next(std::istream& src){
    T v{};require(bool(src.read(reinterpret_cast<char*>(&v),sizeof v)),"SHAPE_TRUNCATED");return v;
}
struct Geometry::Impl {std::vector<std::shared_ptr<fcl::CollisionGeometryd>> shapes;};
Geometry::~Geometry()=default;
Geometry::Geometry(const Bytes& frozen):impl(std::make_unique<Impl>()) {
    require(digest(frozen)==pins::shape_hash,"SHAPES_HASH");
    std::istringstream stream(frozen);require(next<int32_t>(stream)==17,"SHAPES_COUNT");
    for(int shape=0;shape<17;++shape){
        const int vertices=next<int32_t>(stream);
        if(vertices==0){
            const double x=next<double>(stream),y=next<double>(stream),z=next<double>(stream);
            require(x>0 && y>0 && z>0,"SHAPE_BOX");impl->shapes.push_back(std::make_shared<fcl::Boxd>(x,y,z));continue;
        }
        const int faces=next<int32_t>(stream);
        require(vertices>0&&vertices<1000000&&faces>0&&faces<1000000,"SHAPE_MESH_SIZE");
        std::vector<fcl::Vector3d> vs(vertices);std::vector<fcl::Triangle> fs(faces);
        for(auto& v:vs)for(int axis=0;axis<3;++axis)v[axis]=next<double>(stream);
        for(auto& face:fs)for(int index=0;index<3;++index){
            const int v=next<int32_t>(stream);require(v>=0&&v<vertices,"SHAPE_VERTEX_INDEX");face[index]=v;
        }
        auto mesh=std::make_shared<Mesh>();
        require(mesh->beginModel(faces,vertices)==0 && mesh->addSubModel(vs,fs)==0 && mesh->endModel()==0,"FCL_BVH");
        impl->shapes.push_back(mesh);
    }
    require(stream.peek()==std::char_traits<char>::eof(),"SHAPE_TRAILING_BYTES");
}
void Geometry::query(const std::array<Transform,17>& x,PairResult* out){
    std::array<fcl::Transform3d,17> transforms;
    for(size_t k=0;k<x.size();++k){
        auto& t=transforms[k];t.setIdentity();
        for(int i=0;i<3;++i)for(int j=0;j<3;++j)t.linear()(i,j)=x[k].r[3*i+j];
        for(int i=0;i<3;++i)t.translation()[i]=x[k].p[i];
        require(t.matrix().allFinite(),"TF_NONFINITE");
    }
    for(size_t k=0;k<pins::pairs.size();++k){
        const auto [i,j]=pins::pairs[k];
        fcl::CollisionRequestd rq(1,true);fcl::CollisionResultd res;
        auto* a=impl->shapes.at(i).get();auto* b=impl->shapes.at(j).get();
        fcl::collide(a,transforms[i],b,transforms[j],rq,res);
        auto& result=out[k];result={i,j,res.isCollision()?1:0,0};
        if(!result.collision){
            fcl::DistanceRequestd dr(false,false);fcl::DistanceResultd ds;
            result.distance=fcl::distance(a,transforms[i],b,transforms[j],dr,ds);
            require(std::isfinite(result.distance)&&result.distance>=0,"FCL_INVALID_DISTANCE");
        }
    }
}
