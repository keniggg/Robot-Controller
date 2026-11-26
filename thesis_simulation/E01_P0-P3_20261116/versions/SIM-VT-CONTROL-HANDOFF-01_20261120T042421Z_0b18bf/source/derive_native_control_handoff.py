"""Derive a static per-checkpoint profile from the sealed collision-align checker."""
import argparse
from pathlib import Path
import hashlib
import json

PARENT_NATIVE_SHA = '534993a9397865d6863a9e48df8714a6605f748496bb0e129dbb6ed9e7848475'


def build(parent, folder):
    orig = parent/'source/native_collision_align.cpp'
    data=orig.read_bytes()
    assert hashlib.sha256(data).hexdigest()==PARENT_NATIVE_SHA
    text=data.decode()
    def replace(old,new):
        nonlocal text
        assert text.count(old)==1,old
        text=text.replace(old,new,1)
    replace('const std::string srdf_hash=', 'const std::string handoff_urdf_sha="9fd279d45fffdebc7314fa76a311290c0a7ffe29ff1abce3f020684389fa34ec";\nconst std::string srdf_hash=')
    replace('      // Arrays permit a geometric cross-check without treating the resource URI\n'
            '      // or matching vertex counts alone as evidence.\n'
            '      piece.add_child("vertices_local_xyz",numbers(mesh.vertices,3*mesh.vertex_count));\n'
            '      ptree vi;\n'
            '      for(unsigned v=0;v<3*mesh.triangle_count;v++){ptree k;k.put_value(mesh.triangles[v]);vi.push_back({"",k});}\n'
            '      piece.add_child("triangle_indices",vi);\n',
            '      // State ID, immutable resources and FK are retained; avoid re-emitting geometry arrays.\n')
    replace('p.second[3]==-.10774454 && p.second[7]==-.35981311 && p.second[11]==.00588577111949851,\n'
            '          "archived post-settle carton position/size differs");',
            'p.second[11]>0.,\n          "continuation carton size/height invalid");')
    replace('void begin_one_use(const std::string& path,const std::string& content) {',
            '''void verify_checkpoint(const std::string& path,const std::string& expected_sha,const ptree& req) {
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
void begin_one_use(const std::string& path,const std::string& content) {''')
    replace('"compiled_geometry_receipt_path","allowed_pair","mesh_sha256","world_objects","joint_positions",\n'
            '                  "consume_marker","representation"});',
            '"compiled_geometry_receipt_path","allowed_pair","mesh_sha256","world_objects","joint_positions",\n'
            '                  "consume_marker","representation","checkpoint_sha256","checkpoint_path"});')
    replace('key(c,"urdf_sha256")==sha_file(argv[1]) && key(c,"srdf_sha256")==srdf_hash &&',
            'key(c,"urdf_sha256")==handoff_urdf_sha && key(c,"urdf_sha256")==sha_file(argv[1]) && key(c,"srdf_sha256")==srdf_hash &&')
    replace('  std::vector<std::string> allowed;',
            '  verify_checkpoint(key(c,"checkpoint_path"),key(c,"checkpoint_sha256"),req);\n  std::vector<std::string> allowed;')
    replace('    const bool original=false, observed=mode=="probe_observed_state",\n'
            '               check=mode=="check_observed_state";\n'
            '    require(original||observed||check,"no such static-only operation");\n'
            '    require((check && argc==6) || (observed && argc==5),"FCL requires one independently issued current exact-state contract");',
            '    const bool original=false,check=mode=="check_observed_state";\n'
            '    require(check && argc==6,"only same-state bounded-hold checkpoint FCL is permitted");')
    replace('    if(check)keys.insert("objects");','''    keys.insert("objects");keys.insert("observation_run_id");keys.insert("checkpoint_sha256");''')
    replace('            req.get<unsigned>("source_step")==128 &&\n'
            '            req.get<double>("simulation_time")==.25600000000000017,"wrong archive state source");',
            '''            key(req,"observation_run_id").find("SIM-VT-CONTROL-HANDOFF-01_")==0 &&
            hash_format(key(req,"checkpoint_sha256")) &&
            req.get<unsigned>("source_step")>=128 && req.get<unsigned>("source_step")<=1128,
            "wrong continuation state source or step");
    double derived_t=.25600000000000017;
    for(unsigned k=128;k<req.get<unsigned>("source_step");k++)derived_t+=.002;
    require(req.get<double>("simulation_time")==derived_t,"non-continuous or altered source time");''')
    replace('"simulation_time","units","joint_positions"})', '"simulation_time","units","joint_positions","observation_run_id","checkpoint_sha256"})')
    target=folder/'native_control_handoff.cpp'
    with target.open('x') as f:f.write(text)
    recipe=json.loads((parent/'source/native_collision_align_build_command.json').read_bytes())
    translated=[x.replace('native_collision_align.cpp','native_control_handoff.cpp') if x.endswith('native_collision_align.cpp') else 'native_control_handoff'
                if x=='native_collision_align' else x for x in recipe]
    assert 'native_control_handoff.cpp' in translated and 'native_control_handoff' in translated
    (folder/'native_control_handoff_build_command.json').write_text(json.dumps(translated,ensure_ascii=False,indent=2)+'\n')

if __name__=='__main__':
    a=argparse.ArgumentParser(description=__doc__)
    a.add_argument('--parent',type=Path,required=True)
    a.add_argument('--output',type=Path,required=True)
    x=a.parse_args()
    build(x.parent,x.output)
