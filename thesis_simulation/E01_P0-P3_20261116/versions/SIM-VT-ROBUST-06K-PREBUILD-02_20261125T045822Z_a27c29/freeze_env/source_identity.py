"""Read the exact registered file list only. XML is examined as source text, never with a MuJoCo loader."""
import csv
import io
import json
from pathlib import Path
from xml.etree import ElementTree as ET
from common import *

REF={
 'bench scene authority':('world and fixed_mount','m, box half-extents m','fixed mount, six wall boxes','bench MJCF source'),
 'bench MJCF source':('world/body tree; camera in Link6','m, rad, s, kg and SI model quantities','robot, fixed mount, six fixed walls, installed camera','bench geometry | bench scene authority'),
 'carton scene ancestor':('ancestor world and robot body tree','m, rad, kg, s','historical carton and table; removed from bench','ancestor scene selection source'),
 'PREP lineage':('identity ledger; frame not applicable','digest and byte count','provenance of parent geometry and scene','bench MJCF source | bench scene authority'),
 'observed-state FCL URDF':('URDF parent/child link and collision-local coordinates','m, rad','measured Grasp_base collision mesh; independent observed fingers','URDF revision link | bench geometry'),
 'robot exclusion source':('named URDF link pairs','unitless pair identifiers','SRDF disabled link pairs used by 136-pair roster','observed-state FCL URDF'),
 'historic FCL roster implementation':('robot link and fixed-environment FCL coordinates','m, rad','semantic classification and historical FCL code','bench pair semantics | robot exclusion source'),
 'ancestor scene selection source':('ancestor and bench world','m for support and boundary','bench generation lineage; source review only','carton scene ancestor | bench scene authority'),
 'historical compiled semantic evidence':('frozen model joint/body indices','counts; quantities as reported in historic receipt','historical MuJoCo model semantics','bench MJCF source'),
 'planning derivative limits':('joint coordinates','rad/s and rad/s² where provided; finger m/s','planning limits and source declarations','frozen joint reconciliation'),
 'frozen joint reconciliation':('Joint1–6, left and right finger joint coordinates','hinge rad, slide m; derivatives per CSV headers','joint mechanical, control and derivative limits','observed-state FCL URDF | bench MJCF source'),
 'bench pair semantics':('named robot geometry and fixed bodies','unitless pairs','17 collision geoms, 136 unordered pairs','bench MJCF source | robot exclusion source | bench scene authority'),
 '06A frozen binding':('model and scene identity registration','SHA-256, counts','parent resource identities for bench','bench MJCF source | bench geometry'),
 'historical geometric summary':('bench world / joint coordinates','m, rad','historic local and full-travel geometric analysis','bench scene authority | bench pair semantics'),
 'old native triangle/box stream (parent reference only)':('archived collision mesh or box local frames','m for local vertices and box scales per native contract','historical shape stream; excluded from build inputs','bench geometry | bench pair semantics'),
 'last signed state and planned pair roster':('native joint ordering and local/world geometry mappings','SI joint/state components; numerical units depend on field','historical executor pins and 85-pair list','bench scene authority | bench pair semantics'),
 'URDF revision link':('FCL link and mesh-local coordinates','m; local URDF rotations rad','derivation and measured collision mesh','observed-state FCL URDF | paired command URDF'),
 'hand-eye source registration':('Link6, tool0, camera_link, camera GL','m, rotations unitless; image size px','registration of D405 model and projection source','recorded hand-eye calibration | camera coordinate conversion code'),
 'recorded hand-eye calibration':('tool0 to camera_link','m; unit quaternion (named qw,qx,qy,qz)','historical hand-eye calibration identity','paired command URDF | hand-eye source registration'),
 'paired command URDF':('URDF parent→child joints / tool0','m, rad','paired command model and tool transform','URDF revision link | recorded hand-eye calibration'),
 'camera coordinate conversion code':('Link6/tool0/camera_link/camera GL','m; rotations unitless','compose historical hand-eye and body transform','recorded hand-eye calibration | paired command URDF'),
 '3.2.3 frozen default option definition':('world gravity; solver and contact conventions','s, m/s² and dimensionless coefficients as defined','default option and contact parameters for unset fields','bench MJCF source'),
 'original task carton registration':('parent task scene, carton local frame and world','m for geometry, kg where present','upstream carton only; absent from stop bench','carton scene ancestor | upstream carton physics reference'),
 'upstream carton physics reference':('parent carton and camera task configuration','dt s, fps Hz; other units by field','ancestor motion, sensor and contact assumptions; excluded from build','carton scene ancestor'),
}
def make_source():
    manifest=read_parent('source_freeze/source_freeze_manifest.json')
    ident=read_parent('source_freeze/model_input_identity.json')
    structural=read_parent('model_structure/expected_from_source.json')
    rec=ident['recipe'];require(digest(canonical(rec))==ident['source_recipe_sha256']=='d28436891d0ddc58f9aacde6da8480ae21de3d621396bfc4f017a732bd11ca32','RECIPE')
    jtable=frozen(J/'model_sources/source_files.csv',manifest['checked_parent_ledgers']['model_sources/source_files.csv'])
    jrows=list(csv.DictReader(io.StringIO(jtable.decode('utf-8-sig'))))
    require(len(jrows)==len(manifest['rows'])==54,'SOURCE_COUNT')
    stage=K/ident['staged_input']
    xml=frozen(stage/'model.xml',rec['bench_inputs']['model.xml'])
    require(digest(xml)=='c2e4f6d7c16eb34306a412a0b2a035a842cf6f5157fb15730e1181d07724007c','XML_PIN')
    tree=ET.fromstring(xml)
    mount=tree.find('worldbody')
    parents={child:par for par in tree.iter() for child in par}
    meshmap={}
    for e in tree.findall('./asset/mesh'):
        mid=e.attrib['name']; refs=[]
        for g in mount.iter('geom'):
            if g.get('mesh')==mid:
                owner=parents[g].get('name','world')
                refs.append({'body':owner,'role':'collision' if int(g.get('contype',1)) or int(g.get('conaffinity',1)) else 'display','geom_pos':g.get('pos','0 0 0'),'geom_quat_wxyz':g.get('quat','1 0 0 0')})
        meshmap[e.get('file')]={'mesh_id':mid,'scale':e.get('scale','1 1 1'),'geoms':refs}
    expected_names=set(rec['bench_inputs'])-{'model.xml'}
    require({'assets/'+n for n in meshmap}==expected_names and len(meshmap)==10,'MESH_REGISTRATION')
    aliases={};rows=[]
    for row,jr in zip(manifest['rows'],jrows):
        name=row['role'];p=Path(row['original']);h=row['expected_sha256'];size=row['expected_bytes']
        require((jr['role'],jr['version'],jr['path'],jr['sha256'],int(jr['bytes']))==(name,row['parent'],str(p),h,size),'PARENT_DISAGREES')
        b=frozen(p,h,size,name)
        relation=None
        if name in ['bench geometry','parent geometry','06A immutable input copy']:
            relation=meshmap[p.name]
            dep=' | '.join(w for w in ('bench MJCF source','parent geometry','06A immutable input copy','bench geometry') if w!=name)
            frames='STL mesh local, used by '+', '.join(sorted({g['body'] for g in relation['geoms']}))
            unit='STL has no embedded unit; XML scale 1 1 1; model treats vertex lengths as m'
            meaning=relation['mesh_id']
        else:
            frames,unit,meaning,dep=REF[name]
        if h not in aliases:
            if name=='bench MJCF source': dest=D/'inputs/model.xml'
            elif name=='bench geometry':dest=D/'inputs/assets'/p.name
            else:dest=D/'source_bytes'/(h[:16]+'_'+p.name)
            copy_once(dest,b);aliases[h]=dest.relative_to(R).as_posix()
        rows.append({'row_id':len(rows)+1,'role':name,'parent':row['parent'],'original_path':str(p),'packaged_path':aliases[h],
               'parent_and_current_sha256':h,'parent_and_current_size':size,'coordinate_frame':frames,'unit':unit,
               'dependencies_or_definition_links':dep.split(' | '),'geometry_mapping':meaning,'mesh_geometry_record':relation,
               'evidence':'Source bytes, XML text declarations and parent role manifest; historical records retain their original scope.'})
    require(len(set(aliases))==34,'UNIQUE_SHA_COUNT')
    return {'domain':'06K-PREBUILD-02/frozen-inputs/v1','status':'PASS','actual_source_rows':len(rows),'unique_byte_identities':len(aliases),
            'parent_06K_manifest':PINS['source_freeze/source_freeze_manifest.json'],'parent_06J_csv_sha256':digest(jtable),
            'xml_sha256':digest(xml),'source_recipe_sha256':ident['source_recipe_sha256'],'canonical_source_recipe':rec,
            'mesh_count':len(meshmap),'mesh_local_to_body':meshmap,'joint_orders':[r['joint']['joint'] for r in structural['fields']],
            'source_camera_transform':structural['camera'],'geometry_pair_categories':structural['pair_counts'],
            'units_evidence':'Frozen MJCF/compiler angle=radian with default mesh scale 1, URDF and body-local geom offsets; external physical scale calibration not verified. Aggregate ledgers have no single physical unit.',
            'rows':rows}
if __name__=='__main__':save(R/'SOURCE_FREEZE_FINAL.json',make_source())
