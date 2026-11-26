// Frozen-layout preflight component. It accepts an independently qualified, live 06K model
// and main data from its caller. No loader, control write, solver, motion or step entry.
#include <mujoco/mujoco.h>
#include <fcl/fcl.h>
#include <array>
#include <cmath>
#include <cstring>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>
#include "pair_roster.hpp"

namespace bench06k {
struct PairResult {
    int i, j;
    bool collision;
    double clearance_m;  // only valid for separated pairs
};
struct Results {
    std::array<double,108> before, after;
    std::array<PairResult,85> pairs;
    bool all_clear = true;
};

static void check(bool ok, const char* what) {
    if (!ok) throw std::runtime_error(what);
}

static std::shared_ptr<fcl::CollisionGeometryd> shape(const mjModel& m, int g) {
    const auto* dim=m.geom_size+3*g;
    if (m.geom_type[g]==mjGEOM_BOX) {
        for (int k=0;k<3;k++) check(std::isfinite(dim[k]) && dim[k]>0,"invalid box extents");
        return std::make_shared<fcl::Boxd>(2*dim[0],2*dim[1],2*dim[2]);
    }
    check(m.geom_type[g]==mjGEOM_MESH,"unexpected collidable shape type");
    const int id=m.geom_dataid[g];
    check(id>=0 && id<m.nmesh,"mesh id");
    const int first_v=m.mesh_vertadr[id], nv=m.mesh_vertnum[id];
    const int first_f=m.mesh_faceadr[id], nf=m.mesh_facenum[id];
    check(first_v>=0 && nv>0 && first_v<=m.nmeshvert-nv &&
          first_f>=0 && nf>0 && first_f<=m.nmeshface-nf,"mesh resource range");
    std::vector<fcl::Vector3d> vertices(nv);
    std::vector<fcl::Triangle> faces(nf);
    for (int v=0;v<nv;v++) {
        for (int j=0;j<3;j++) vertices[v][j]=m.mesh_vert[3*(first_v+v)+j];
        check(vertices[v].allFinite(),"nonfinite mesh vertex");
    }
    for (int f=0;f<nf;f++) for (int j=0;j<3;j++) {
        const int local=m.mesh_face[3*(first_f+f)+j];
        check(local>=0 && local<nv,"mesh-local face index"); faces[f][j]=local;
    }
    auto result=std::make_shared<fcl::BVHModel<fcl::OBBRSSd>>();
    check(result->beginModel(nf,nv)==0 && result->addSubModel(vertices,faces)==0 &&
          result->endModel()==0,"FCL BVH construction");
    return result;
}

// expected_state is derived afresh upstream; supplying the historical blob alone cannot
// qualify an instance. Caller owns model identity, global counting and single-writer checks.
// All state readbacks use the same m/d address pair. The caller seals both vectors and all
// pair results, including a failed clearance condition. The output is diagnostic only.
Results observe(const mjModel& m, mjData& d, const std::array<double,108>& expected_state) {
    static_assert(sizeof(mjtNum)==8,"binary64 required");
    check(m.nq==8 && m.nv==8 && m.nu==8 && m.nbody==11 && m.neq==1 &&
          m.nplugin==0 && m.opt.timestep==0.002 && d.time==0 &&
          mj_stateSize(&m,mjSTATE_INTEGRATION)==108,"new model structural requirement");
    Results output;
    mj_getState(&m,&d,output.before.data(),mjSTATE_INTEGRATION);
    check(std::memcmp(output.before.data(),expected_state.data(),sizeof(output.before))==0,
          "unexpected or stale state");
    check(d.ctrl[6]==-0.02499 && d.ctrl[7]==0.02499,"row zero finger references");
    mj_kinematics(&m,&d);
    std::array<std::shared_ptr<fcl::CollisionGeometryd>,17> geometry;
    std::array<fcl::Transform3d,17> transforms;
    std::size_t count=0;
    for (int g=0;g<m.ngeom;g++) {
        if (!(m.geom_contype[g]||m.geom_conaffinity[g])) continue;
        check(count<geometry.size(),"too many collidable geoms");
        const char* name=m.geom_type[g]==mjGEOM_MESH?
            mj_id2name(&m,mjOBJ_MESH,m.geom_dataid[g]):mj_id2name(&m,mjOBJ_GEOM,g);
        check(name && std::strcmp(name,geom_names[count])==0,"ordered collidable geom identity");
        geometry[count]=shape(m,g);
        auto& tf=transforms[count];tf.setIdentity();
        for (int a=0;a<3;a++) {
            tf.translation()[a]=d.geom_xpos[3*g+a];
            for (int b=0;b<3;b++) tf.linear()(a,b)=d.geom_xmat[9*g+3*a+b];
        }
        check(tf.matrix().allFinite(),"nonfinite transform");
        ++count;
    }
    check(count==geometry.size(),"missing collidable geom");
    for (std::size_t n=0;n<output.pairs.size();n++) {
        const int i=pair_ids[n][0],j=pair_ids[n][1];
        auto* a=geometry.at(i).get();auto* b=geometry.at(j).get();
        fcl::CollisionRequestd cr(1,true);fcl::CollisionResultd collision;
        fcl::collide(a,transforms[i],b,transforms[j],cr,collision);
        auto& r=output.pairs[n];
        r={i,j,collision.isCollision(),std::numeric_limits<double>::quiet_NaN()};
        if (!r.collision) {
            fcl::DistanceRequestd request(false,false);fcl::DistanceResultd result;
            r.clearance_m=fcl::distance(a,transforms[i],b,transforms[j],request,result);
            check(std::isfinite(r.clearance_m) && r.clearance_m>=0,"invalid FCL clearance");
        }
        if (r.collision || !(r.clearance_m>0)) output.all_clear=false;
    }
    mj_getState(&m,&d,output.after.data(),mjSTATE_INTEGRATION);
    check(d.time==0 && std::memcmp(output.before.data(),output.after.data(),sizeof(output.after))==0,
          "FCL changed integration state or time");
    return output;
}
}
