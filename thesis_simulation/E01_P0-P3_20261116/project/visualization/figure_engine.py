"""Saved-data-only P3 figures. No model, renderer, ROS or hardware imports."""
import argparse
import csv
import datetime as dt
import hashlib
import json
import math
import os
from pathlib import Path
import platform
import subprocess
import sys

matplotlib = None
plt = None
np = None
Image = None


def initialize_graphics(root):
    global matplotlib, plt, np, Image
    if plt is not None:return
    os.environ.setdefault('MPLCONFIGDIR', str(Path(root)/'logs'/'.mplcache'))
    import matplotlib as mpl
    mpl.use('Agg')
    import matplotlib.pyplot as pyplot
    import numpy as numpy
    from PIL import Image as PillowImage
    matplotlib,plt,np,Image=mpl,pyplot,numpy,PillowImage
    plt.rcParams.update({'font.family':'DejaVu Sans','font.size':10,
                        'axes.grid':False,'figure.facecolor':'white','savefig.facecolor':'white',
                        'pdf.fonttype':42,'path.simplify':False})


def verify_storage(root, output):
    import importlib.util
    root=Path(root).resolve();output=Path(output).resolve()
    if output!=root and root not in output.parents:
        raise RuntimeError('--output-dir must remain within the bound thesis root')
    binding_path=root/'storage_binding.json'
    if not binding_path.is_file():raise RuntimeError('Required SSD storage binding is missing: '+str(binding_path))
    binding=json.loads(binding_path.read_text())
    if binding.get('backend')!='ssd' or Path(binding.get('root','')).resolve()!=root:
        raise RuntimeError('Storage binding does not identify this thesis SSD root')
    guard=root/'project/scripts/storage_guard.py'
    if not guard.is_file():raise RuntimeError('Required SSD storage guard is missing: '+str(guard))
    sys.dont_write_bytecode=True
    spec=importlib.util.spec_from_file_location('e01_figure_storage_guard',guard)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    mount=module.verify(root)
    cache=Path(os.environ.get('MPLCONFIGDIR',str(root/'logs/.mplcache'))).resolve()
    if root not in cache.parents:raise RuntimeError('MPLCONFIGDIR must remain within the bound thesis root')
    return mount

TITLES = {
 1: 'Simulation platform: saved rendered scene',
 2: 'Wrist camera RGB and metric depth preview',
 3: 'Observed visibility stages: actual saved frames',
 4: 'Target visibility over simulation source time',
 5: 'Valid depth over simulation source time',
 6: 'Tracking performance availability',
 7: 'Pose estimation error availability',
 8: 'Visibility heatmap of saved pilot frames',
 9: 'Ideal vs assumed dropout: sensitivity comparison (not fitted D405 noise)',
 10: 'Lowest-visibility saved frames and failure context',
}
NAMES = {
 1:'simulation_platform', 2:'camera_view', 3:'rgbd_visibility_stages',
 4:'visibility_curve', 5:'valid_depth_curve', 6:'tracking_performance',
 7:'pose_error', 8:'visibility_heatmap', 9:'degradation_comparison', 10:'failure_cases'
}

def sha(path):
    h=hashlib.sha256()
    with Path(path).open('rb') as stream:
        for chunk in iter(lambda:stream.read(1024*1024),b''):h.update(chunk)
    return h.hexdigest()


def read_json(path):
    with Path(path).open(encoding='utf-8') as stream:return json.load(stream)


def write_json(path,value):
    Path(path).parent.mkdir(parents=True,exist_ok=True)
    Path(path).write_text(json.dumps(value,ensure_ascii=False,indent=2,allow_nan=False)+'\n',encoding='utf-8')


def resolve(root,value):
    p=Path(value)
    return p if p.is_absolute() else root/p


def finite(value):
    try:return value is not None and math.isfinite(float(value))
    except (TypeError,ValueError):return False


def numeric(row,key):
    value=row.get(key)
    return float(value) if finite(value) else np.nan


def frame_key(row):
    value=row.get('frame_id',0)
    try:return '%03d'%int(value)
    except (TypeError,ValueError):return str(value)


def load_trials(root,manifest_path):
    manifest=read_json(manifest_path)
    trials=manifest.get('trials')
    if not isinstance(trials,list) or not trials:raise ValueError('experiment_manifest.json has no non-empty trials list')
    loaded=[]
    for record in trials:
        trial=dict(record);tid=trial.get('trial_id')
        if not isinstance(tid,str) or not tid:raise ValueError('trial_id missing')
        metrics=resolve(root,trial.get('metrics_path') or str(Path(trial.get('processed_dir', 'datasets/processed/E01/'+tid))/'metrics.json'))
        rows=read_json(metrics)
        if isinstance(rows,dict):rows=rows.get('frames',rows.get('metrics'))
        if not isinstance(rows,list) or not rows:raise ValueError(str(metrics)+': non-empty frame list required')
        for row in rows:
            if not isinstance(row,dict) or not finite(row.get('timestamp_sim')):raise ValueError(str(metrics)+': frame requires finite timestamp_sim')
        if any(float(rows[i]['timestamp_sim'])>float(rows[i+1]['timestamp_sim']) for i in range(len(rows)-1)):
            raise ValueError(str(metrics)+': simulation timestamps must be nondecreasing')
        trial['_metrics']=metrics;trial['_rows']=rows
        trial['_raw']=resolve(root,trial.get('raw_dir','datasets/raw/E01/'+tid))
        trial['_config']=resolve(root,trial['config_path']) if trial.get('config_path') else None
        loaded.append(trial)
    return manifest,loaded


class Inputs:
    def __init__(self,root):self.root=root;self.paths={};self.used=set()
    def add(self,path,required=True):
        path=Path(path).resolve()
        if not path.is_file():
            if required:raise FileNotFoundError(str(path))
            return None
        self.used.add(str(path))
        if str(path) not in self.paths:self.paths[str(path)]=sha(path)
        return path
    def image(self,trial,row,kind):
        path=trial['_raw']/'frames'/(frame_key(row)+'_'+kind+'.png')
        self.add(path)
        with Image.open(path) as im:return np.asarray(im.convert('RGB')).copy(),path


def text_panel(ax,message):
    ax.axis('off');ax.text(.5,.5,message,ha='center',va='center',wrap=True,transform=ax.transAxes,fontsize=11)


def short(trial):return str(trial.get('object_id') or trial['trial_id'])


def decorate(fig,number):
    fig.suptitle(TITLES[number],fontsize=15,y=.985)
    fig.text(.5,.015,'P3 saved-state render replay / geometric counterfactuals only; no new physical grasp or formal E01 statistics.',
             ha='center',fontsize=8,color='#444444')
    fig.subplots_adjust(top=.89,bottom=.18,hspace=.40,wspace=.20)


def draw(number,trials,inputs):
    statuses=[];metrics=[]
    if number==1:
        fig,axes=plt.subplots(1,len(trials),figsize=(5*len(trials),5),squeeze=False)
        for ax,t in zip(axes[0],trials):
            im,path=inputs.image(t,t['_rows'][0],'scene');ax.imshow(im);ax.axis('off');ax.set_title(short(t)+'\nfirst saved pilot state')
        metrics=['saved_scene_rgb']
    elif number==2:
        fig,axes=plt.subplots(len(trials),2,figsize=(11,3.6*len(trials)),squeeze=False)
        for row,t in zip(axes,trials):
            for ax,kind,label in zip(row,['rgb','depth_preview'],['RGB','Depth visualization (raw metric depth saved separately)']):
                im,path=inputs.image(t,t['_rows'][0],kind);ax.imshow(im);ax.axis('off');ax.set_title(short(t)+' / '+label,fontsize=10)
        metrics=['saved_camera_rgb','saved_depth_preview','raw_depth_units_in_config']
    elif number==3:
        fig,axes=plt.subplots(len(trials),4,figsize=(15,3.0*len(trials)),squeeze=False)
        for row,t in zip(axes,trials):
            valid=[r for r in t['_rows'] if finite(r.get('object_visibility_gt'))]
            if not valid:raise ValueError(t['trial_id']+': no finite visibility for stage selection')
            chosen=[max(valid,key=lambda r:r['object_visibility_gt']),min(valid,key=lambda r:abs(r['object_visibility_gt']-.5)),min(valid,key=lambda r:abs(r['object_visibility_gt']-.05)),min(valid,key=lambda r:r['object_visibility_gt'])]
            for ax,r,selection in zip(row,chosen,['maximum observed','nearest 0.50','nearest 0.05','minimum observed']):
                im,path=inputs.image(t,r,'rgb');ax.imshow(im);ax.axis('off')
                ax.set_title('%s\n%s; V/P=%.3f\nf=%s, t=%.3fs, %s'%(short(t),selection,r['object_visibility_gt'],r.get('frame_id'),r['timestamp_sim'],r.get('simulation_phase',r.get('phase','unknown'))),fontsize=8)
        metrics=['object_visibility_gt','timestamp_sim','simulation_phase']
    elif number in (4,5):
        fig,ax=plt.subplots(figsize=(11,6));key='object_visibility_gt' if number==4 else 'valid_depth_ratio'
        for t in trials:
            x=[r['timestamp_sim'] for r in t['_rows']];y=[numeric(r,key) for r in t['_rows']]
            if not np.isfinite(y).any():statuses.append({'trial_id':t['trial_id'],'metric':key,'status':'unavailable'})
            ax.plot(x,y,marker='o',markersize=3,linewidth=1.3,label=short(t))
        ax.set(xlabel='Simulation source time (s)',ylabel='Visible / projected target pixels' if number==4 else 'Valid depth / visible target pixels',ylim=(-.03,1.03));ax.legend();ax.grid(alpha=.2)
        ax.text(.99,.02,'Undefined denominators remain missing; lines join saved samples only.',transform=ax.transAxes,ha='right',fontsize=8)
        metrics=[key,'timestamp_sim']
    elif number in (6,7):
        key='tracking_confidence' if number==6 else 'pose_error_m'
        present=any(finite(r.get(key)) for t in trials for r in t['_rows'])
        fig,ax=plt.subplots(figsize=(11,6))
        if present:
            for t in trials:ax.plot([r['timestamp_sim'] for r in t['_rows']],[numeric(r,key) for r in t['_rows']],marker='o',markersize=3,label=short(t))
            ax.set(xlabel='Simulation source time (s)',ylabel='Reported tracking confidence (not success rate)' if number==6 else 'Reported pose error (m)');ax.legend();ax.grid(alpha=.2)
            statuses.append({'metric':key,'status':'reported_samples_only','note':'No aggregate success rate or confidence calibration claimed.'})
        else:
            message=('UNAVAILABLE\nNo implemented tracker output was recorded.\nVisibility / ideal masks are not YOLO predictions or tracking success.' if number==6 else 'UNAVAILABLE\nNo deployment pose estimator output / pose error was recorded.\nSimulator object truth alone cannot produce an estimation-error curve.')
            text_panel(ax,message);statuses.append({'metric':key,'status':'unavailable','reason':'No finite estimator output in saved pilot metrics.'})
        metrics=[key,'timestamp_sim']
    elif number==8:
        width=max(len(t['_rows']) for t in trials);matrix=np.full((len(trials),width),np.nan)
        for i,t in enumerate(trials):matrix[i,:len(t['_rows'])]=[numeric(r,'object_visibility_gt') for r in t['_rows']]
        fig,ax=plt.subplots(figsize=(12,max(4,.9*len(trials)+2)))
        im=ax.imshow(np.ma.masked_invalid(matrix),vmin=0,vmax=1,aspect='auto',interpolation='nearest',cmap='viridis');fig.colorbar(im,ax=ax,label='Visible / projected target pixels')
        ax.set_yticks(range(len(trials)));ax.set_yticklabels([short(t) for t in trials]);ax.set(xlabel='Saved frame index (no interpolation / no time normalization)',ylabel='Individual pilot trial')
        metrics=['object_visibility_gt','frame_id']
    elif number==9:
        fig,ax=plt.subplots(figsize=(11,6));present=False
        for t in trials:
            keys=('ideal_valid_depth_ratio','degraded_valid_depth_ratio')
            if all(any(finite(r.get(k)) for r in t['_rows']) for k in keys):
                present=True
                for key,style in zip(keys,['-','--']):ax.plot([r['timestamp_sim'] for r in t['_rows']],[numeric(r,key) for r in t['_rows']],style,label=short(t)+' / '+key)
        if present:
            ax.set(xlabel='Simulation source time (s)',ylabel='Valid depth ratio',ylim=(-.03,1.03));ax.legend(fontsize=8);ax.grid(alpha=.2)
        else:
            text_panel(ax,'UNAVAILABLE\nNo paired ideal/degraded validity metrics were recorded.\nA camera-specific noise law cannot be inferred from ideal renderings.');statuses.append({'metric':'degradation_comparison','status':'unavailable'})
        metrics=['ideal_valid_depth_ratio','degraded_valid_depth_ratio','timestamp_sim']
    elif number==10:
        fig,axes=plt.subplots(1,len(trials),figsize=(5*len(trials),5),squeeze=False)
        for ax,t in zip(axes[0],trials):
            valid=[r for r in t['_rows'] if finite(r.get('object_visibility_gt'))]
            if not valid:raise ValueError(t['trial_id']+': no visibility for failure-context selection')
            r=min(valid,key=lambda r:r['object_visibility_gt']);im,path=inputs.image(t,r,'scene');ax.imshow(im);ax.axis('off')
            ax.set_title('%s\nminimum observed V/P=%.3f\nf=%s; t=%.3fs'%(short(t),r['object_visibility_gt'],r.get('frame_id'),r['timestamp_sim']),fontsize=9)
            statuses.append({'trial_id':t['trial_id'],'classification':'lowest_visibility_context_only','note':'Image selection does not classify grasp failure or success.'})
        metrics=['object_visibility_gt','simulation_phase','saved_scene_rgb']
    decorate(fig,number)
    return fig,metrics,statuses


def git_commit(root):
    try:return subprocess.check_output(['git','-C',str(root),'rev-parse','HEAD'],stderr=subprocess.DEVNULL,text=True).strip()
    except (OSError,subprocess.CalledProcessError):return None


def referenced_files(trial):
    value=trial.get('files',{})
    if isinstance(value,dict):
        for path,hash_value in value.items():
            if isinstance(hash_value,str):yield path,hash_value
            elif isinstance(hash_value,dict):yield path,hash_value.get('sha256')
    elif isinstance(value,list):
        for entry in value:
            if isinstance(entry,dict) and entry.get('path'):yield entry['path'],entry.get('sha256')


def generate(root,output,numbers,software_fixture=False):
    root=Path(root).resolve();output=Path(output).resolve()
    if software_fixture:
        if not str(root).startswith('/tmp/e01_figure_tool_fixture_'):
            raise RuntimeError('Software fixture bypass is restricted to explicit temporary fixture roots')
    else:
        verify_storage(root,output)
    initialize_graphics(root)
    inputs=Inputs(root)
    output.mkdir(parents=True,exist_ok=True)
    try:
        manifest_path=inputs.add(root/'experiment_manifest.json')
        manifest,trials=load_trials(root,manifest_path)
        global_references=list(referenced_files(manifest))
        verified_references={}
        for name,expected in global_references:
            path=inputs.add(resolve(root,name))
            if not isinstance(expected,str) or inputs.paths[str(path)]!=expected:
                raise ValueError('Global input SHA256 missing or mismatched: '+str(path))
            verified_references[str(path)]=expected
        for t in trials:
            inputs.add(t['_metrics'])
            if t['_config'] is not None:inputs.add(t['_config'])
            for name,expected in referenced_files(t):
                path=inputs.add(resolve(root,name))
                if not isinstance(expected,str) or inputs.paths[str(path)]!=expected:raise ValueError('Input SHA256 mismatch: '+str(path))
                verified_references[str(path)]=expected
        raw_coverage=[]
        assigned_references=set()
        for t in trials:
            raw_files=sorted(p.resolve() for p in t['_raw'].rglob('*') if p.is_file())
            if not raw_files:raise ValueError('Raw trial directory is empty or missing: '+str(t['_raw']))
            unbound=[str(p) for p in raw_files if str(p) not in verified_references]
            if unbound:raise ValueError('Raw input has no manifest SHA256 binding: '+unbound[0])
            raw_coverage.append({'trial_id':t['trial_id'],'raw_file_count':len(raw_files),'sha256_bound_file_count':len(raw_files)})
            groups={
                'raw':t['_raw'],
                'processed':t['_metrics'].parent,
                'ground_truth':resolve(root,t.get('ground_truth_dir','datasets/ground_truth/E01/'+t['trial_id'])).resolve(),
                'screenshot':resolve(root,t.get('screenshots_dir','screenshots/E01/'+t['trial_id'])).resolve(),
                'video':resolve(root,t.get('videos_dir','videos/E01/'+t['trial_id'])).resolve(),
            }
            exact={}
            if t['_config'] is not None:exact[t['_config'].resolve()]='config'
            if t.get('model_path'):
                model=resolve(root,t['model_path']).resolve()
                inputs.add(model)
                if t.get('model_id') and len(str(t['model_id']))==64 and inputs.paths[str(model)]!=t['model_id']:
                    raise ValueError('Trial model SHA256 mismatched: '+str(model))
                exact[model]='model'
                if model.with_suffix('.json').exists():exact[model.with_suffix('.json')]='geometry_derivation'
            refs={};roles={}
            for name,hash_value in verified_references.items():
                candidate=Path(name)
                role=exact.get(candidate)
                if role is None:
                    role=next((label for label,directory in groups.items()
                               if candidate==directory or directory in candidate.parents),None)
                if role is not None:
                    refs[name]=hash_value;roles[name]=role;assigned_references.add(name)
            for name,role in exact.items():
                inputs.add(name);refs[str(name)]=inputs.paths[str(name)];roles[str(name)]=role
                assigned_references.add(str(name))
            refs[str(t['_metrics'])]=inputs.paths[str(t['_metrics'])];roles[str(t['_metrics'])]='processed'
            t['_references']=refs;t['_reference_roles']=roles
        shared_references={name:hash_value for name,hash_value in verified_references.items() if name not in assigned_references}
        frozen=root/'project/simulation/replay_states.json'
        if manifest.get('frozen_states_sha256'):
            inputs.add(frozen)
            if inputs.paths[str(frozen.resolve())]!=manifest['frozen_states_sha256']:
                raise ValueError('Frozen replay source SHA256 mismatched: '+str(frozen))
            shared_references[str(frozen.resolve())]=inputs.paths[str(frozen.resolve())]
        binding=root/'storage_binding.json'
        if binding.exists():inputs.add(binding)
        source_paths=[Path(__file__).resolve()]+sorted(Path(__file__).parent.glob('figure_[0-9][0-9]_*.py'))
        guard=root/'project/scripts/storage_guard.py'
        if guard.exists():source_paths.append(guard)
        rebuild=root/'scripts/rebuild_all_figures.py'
        if rebuild.exists():source_paths.append(rebuild)
        for p in source_paths:inputs.add(p)
        code_hashes={str(p.resolve()):inputs.paths[str(p.resolve())] for p in source_paths}
        source_copies={}
        for p in source_paths:
            destination=output/'source'/p.name
            destination.parent.mkdir(parents=True,exist_ok=True)
            destination.write_bytes(p.read_bytes())
            source_copies[str(p.resolve())]={'path':str(destination),'sha256':sha(destination)}
        write_json(output/'source/source_manifest.json',source_copies)
        commit=git_commit(root);entries=[]
        for number in numbers:
            inputs.used=set()
            fig,metric_names,statuses=draw(number,trials,inputs)
            fid='figure_%02d'%number;stem=fid+'_'+NAMES[number]
            png=output/'thesis_png'/(stem+'.png');pdf=output/'thesis_pdf'/(stem+'.pdf')
            png.parent.mkdir(parents=True,exist_ok=True);pdf.parent.mkdir(parents=True,exist_ok=True)
            fig.savefig(png,dpi=200,metadata={'Software':'E01 P3 deterministic figure generator','Title':TITLES[number]})
            fixed=dt.datetime(2000,1,1,tzinfo=dt.timezone.utc)
            fig.savefig(pdf,metadata={'Creator':'E01 P3 deterministic figure generator','Producer':'Matplotlib','Title':TITLES[number],'CreationDate':fixed,'ModDate':fixed})
            plt.close(fig)
            direct={str(t['_metrics']):sha(t['_metrics']) for t in trials}
            direct.update({p:inputs.paths[p] for p in inputs.used})
            generated=dt.datetime.now(dt.timezone.utc).isoformat()
            entries.append({'figure_id':fid,'thesis_figure_number':None,'title':TITLES[number],
                'scope':manifest.get('scope','Saved-data figure; no new physical experiment'),
                'script_path':str(Path(__file__).parent/(stem+'.py')),
                'engine_path':str(Path(__file__).resolve()),'source_script_sha256':code_hashes,
                'input_data_paths':list(direct),'input_data_sha256':direct,
                'experiment_manifest_path':str(manifest_path),'experiment_manifest_sha256':sha(manifest_path),
                'trial_input_provenance':{t['trial_id']:{'sha256':t['_references'],'roles':t['_reference_roles']} for t in trials},
                'shared_run_input_sha256':shared_references,
                'experiment_scope':manifest.get('scope'),'new_physics_steps':manifest.get('new_physics_steps'),
                'trial_ids':[t['trial_id'] for t in trials],'metrics':metric_names,
                'processing_parameters':{'saved_frame_order':True,'interpolation':'none','png_dpi':200,'pdf_fixed_metadata_date':'2000-01-01T00:00:00Z','unavailable_metrics_are_explicit':True,'frame_selection':'first or actual visibility-extreme/nearest-stage saved frame; nearest-stage selection is not a claim that a visibility stage occurred'},
                'model_versions':sorted(set(str(t.get('model_id','unknown')) for t in trials)),
                'configs':[{'trial_id':t['trial_id'],'path':str(t['_config']) if t['_config'] else None,'sha256':sha(t['_config']) if t['_config'] else None} for t in trials],
                'source_commits':{t['trial_id']:t.get('source_commit') for t in trials},'git_commit':commit,
                'python_environment':{'python':platform.python_version(),'numpy':np.__version__,'matplotlib':matplotlib.__version__,'pillow':Image.__version__},
                'generated_at':generated,'png_path':str(png),'pdf_path':str(pdf),'sha256':{'png':sha(png),'pdf':sha(pdf)},'availability':statuses})
        fm_path=output/'manifests/figure_manifest.json'
        previous={}
        if fm_path.exists():previous={x['figure_id']:x for x in read_json(fm_path).get('figures',[])}
        previous.update({x['figure_id']:x for x in entries});all_entries=[previous[k] for k in sorted(previous)]
        lineage_inputs={p:h for p,h in inputs.paths.items() if p not in code_hashes}
        write_json(fm_path,{'schema':1,'figures':all_entries,'input_integrity_sha256':lineage_inputs,'raw_inputs_verified':True,'raw_verification_coverage':raw_coverage,'verified_global_manifest_file_count':len(global_references),'upstream_provenance':{k:manifest.get(k) for k in ['reference_model_sha256','frozen_states_sha256','source_trajectory_path','source_trajectory_sha256','new_physics_steps','scope']},'regeneration_policy':'Plots are generated only from saved data. Missing estimator metrics stay unavailable.'})
        # Root-level aliases are metadata only, and are placed under output-dir when testing derived copies.
        write_json(output/'figure_manifest.json',read_json(fm_path))
        lineage=output/'manifests/data_lineage.csv'
        cols=['figure_id','figure_path','script_path','input_data_path','trial_id','object_id','metric','config_path','source_commit','generated_at','sha256','input_sha256','input_role']
        with lineage.open('w',newline='',encoding='utf-8') as stream:
            writer=csv.DictWriter(stream,fieldnames=cols);writer.writeheader()
            for e in all_entries:
                for t in trials:
                    for p,h in sorted(t['_references'].items()):
                        writer.writerow(dict(figure_id=e['figure_id'],figure_path=e['png_path'],script_path=e['script_path'],input_data_path=p,trial_id=t['trial_id'],object_id=t.get('object_id'),metric=';'.join(e['metrics']),config_path=str(t['_config']) if t['_config'] else '',source_commit=t.get('source_commit') or commit,generated_at=e['generated_at'],sha256=e['sha256']['png'],input_sha256=h,input_role=t['_reference_roles'][p]))
                for p,h in sorted(shared_references.items()):
                    writer.writerow(dict(figure_id=e['figure_id'],figure_path=e['png_path'],script_path=e['script_path'],input_data_path=p,trial_id='',object_id='',metric=';'.join(e['metrics']),config_path='',source_commit=commit,generated_at=e['generated_at'],sha256=e['sha256']['png'],input_sha256=h,input_role='shared_run_artifact'))
        (output/'data_lineage.csv').write_bytes(lineage.read_bytes())
        write_json(output/'manifests/rebuild_result.json',{'status':'pass','figure_count':len(entries),'requested_figures':numbers,'all_saved_figure_count':len(all_entries),'missing_inputs':[],'output_dir':str(output)})
        return entries
    except Exception as exc:
        write_json(output/'manifests/rebuild_result.json',{'status':'failed','missing_or_invalid_input':str(exc),'exception_type':type(exc).__name__,'output_dir':str(output),'fabricated_data':False})
        raise


def main(numbers=None):
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root',type=Path,default=Path(__file__).resolve().parents[2])
    parser.add_argument('--output-dir',type=Path)
    args=parser.parse_args()
    output=args.output_dir or args.root/'figures'
    entries=generate(args.root,output,numbers or list(range(1,11)))
    if args.output_dir is None:
        for filename in ['figure_manifest.json','data_lineage.csv']:
            (args.root/filename).write_bytes((output/filename).read_bytes())
    print(json.dumps({'status':'pass','figures':[e['figure_id'] for e in entries],'output_dir':str(args.output_dir or args.root/'figures')}))

if __name__=='__main__':main()
