/* Field extractor for a separately admitted, already deserialized 3.2.3 mjModel.
 * This object contains no loader, MjData, callback, integrator or actuator entry.
 * The caller owns the returned json_object. Failure returns NULL.
 */
#include <json-c/json.h>
#include <mujoco/mujoco.h>
#include <math.h>
#include <stddef.h>

typedef struct json_object Json;
#define ADD(obj,key,value) json_object_object_add(obj,key,value)
#define INTEGER(obj,key,value) ADD(obj,key,json_object_new_int(value))
#define REAL(obj,key,value) ADD(obj,key,json_object_new_double(value))

static Json* vector(const mjtNum *values,int length) {
    Json* a=json_object_new_array();
    for (int i=0;i<length;++i) json_object_array_add(a,json_object_new_double(values[i]));
    return a;
}
static void named(Json *obj,const mjModel *m,int kind,int id) {
    const char *name=mj_id2name(m,kind,id);
    ADD(obj,"name",name ? json_object_new_string(name) : NULL);
}
Json* k06_inspect_compiled_model(const mjModel* m) {
    if (!m || mj_version()!=323 || sizeof(mjtNum)!=8) return NULL;
    Json *r=json_object_new_object(),*j=json_object_new_array(),*u=json_object_new_array();
    Json *g=json_object_new_array(),*e=json_object_new_array(),*a=json_object_new_array();
    INTEGER(r,"nq",m->nq); INTEGER(r,"nv",m->nv); INTEGER(r,"nu",m->nu);
    INTEGER(r,"nbody",m->nbody); INTEGER(r,"neq",m->neq); INTEGER(r,"nplugin",m->nplugin);
    INTEGER(r,"nmesh",m->nmesh); INTEGER(r,"njnt",m->njnt); INTEGER(r,"ngeom_render_and_collision",m->ngeom);
    REAL(r,"dt_s",m->opt.timestep); ADD(r,"gravity_m_s2",vector(m->opt.gravity,3));
    INTEGER(r,"solver",m->opt.solver); INTEGER(r,"integrator",m->opt.integrator); INTEGER(r,"iterations",m->opt.iterations);
    REAL(r,"tolerance",m->opt.tolerance); ADD(r,"joints",j); ADD(r,"servos",u);
    ADD(r,"geometries",g); ADD(r,"equalities",e); ADD(r,"meshes",a);
    for (int i=0;i<m->njnt;i++) {
        Json *x=json_object_new_object(); named(x,m,mjOBJ_JOINT,i);
        INTEGER(x,"qpos_address",m->jnt_qposadr[i]); INTEGER(x,"velocity_address",m->jnt_dofadr[i]);
        INTEGER(x,"type",m->jnt_type[i]); INTEGER(x,"body_id",m->jnt_bodyid[i]);
        INTEGER(x,"limited",m->jnt_limited[i]); INTEGER(x,"joint_actuator_force_limited",m->jnt_actfrclimited[i]);
        ADD(x,"range",vector(m->jnt_range+2*i,2)); ADD(x,"axis",vector(m->jnt_axis+3*i,3));
        ADD(x,"joint_actuator_force_range",vector(m->jnt_actfrcrange+2*i,2)); json_object_array_add(j,x);
    }
    for(int i=0;i<m->nu;i++) {
        Json* x=json_object_new_object(); named(x,m,mjOBJ_ACTUATOR,i);
        INTEGER(x,"transmission",m->actuator_trntype[i]); INTEGER(x,"joint_id",m->actuator_trnid[2*i]);
        INTEGER(x,"dynamic_type",m->actuator_dyntype[i]); INTEGER(x,"gain_type",m->actuator_gaintype[i]);
        INTEGER(x,"bias_type",m->actuator_biastype[i]); INTEGER(x,"control_limited",m->actuator_ctrllimited[i]);
        INTEGER(x,"force_limited",m->actuator_forcelimited[i]); ADD(x,"gain_parameters",vector(m->actuator_gainprm+mjNGAIN*i,mjNGAIN));
        ADD(x,"bias_parameters",vector(m->actuator_biasprm+mjNBIAS*i,mjNBIAS));
        ADD(x,"control_range",vector(m->actuator_ctrlrange+2*i,2)); ADD(x,"force_range",vector(m->actuator_forcerange+2*i,2));
        json_object_array_add(u,x);
    }
    for(int i=0;i<m->ngeom;i++) {
        Json* x=json_object_new_object(); named(x,m,mjOBJ_GEOM,i);
        INTEGER(x,"body",m->geom_bodyid[i]); INTEGER(x,"resource",m->geom_dataid[i]); INTEGER(x,"type",m->geom_type[i]);
        INTEGER(x,"contype",m->geom_contype[i]); INTEGER(x,"conaffinity",m->geom_conaffinity[i]);
        ADD(x,"size_m",vector(m->geom_size+3*i,3)); ADD(x,"pos_m",vector(m->geom_pos+3*i,3));
        ADD(x,"quat",vector(m->geom_quat+4*i,4)); ADD(x,"friction",vector(m->geom_friction+3*i,3));
        REAL(x,"margin_m",m->geom_margin[i]); REAL(x,"gap_m",m->geom_gap[i]);
        ADD(x,"solref",vector(m->geom_solref+mjNREF*i,mjNREF)); ADD(x,"solimp",vector(m->geom_solimp+mjNIMP*i,mjNIMP));
        json_object_array_add(g,x);
    }
    for(int i=0;i<m->neq;i++) {
        Json *x=json_object_new_object(); named(x,m,mjOBJ_EQUALITY,i);
        INTEGER(x,"type",m->eq_type[i]); INTEGER(x,"obj1",m->eq_obj1id[i]); INTEGER(x,"obj2",m->eq_obj2id[i]);
        INTEGER(x,"active_at_reset",m->eq_active0[i]); ADD(x,"data",vector(m->eq_data+i*mjNEQDATA,mjNEQDATA));
        ADD(x,"solref",vector(m->eq_solref+i*mjNREF,mjNREF)); ADD(x,"solimp",vector(m->eq_solimp+i*mjNIMP,mjNIMP)); json_object_array_add(e,x);
    }
    for(int i=0;i<m->nmesh;i++) {
        Json *x=json_object_new_object(); named(x,m,mjOBJ_MESH,i); INTEGER(x,"vertices",m->mesh_vertnum[i]);
        INTEGER(x,"faces",m->mesh_facenum[i]); json_object_array_add(a,x);
    }
    return r;
}
