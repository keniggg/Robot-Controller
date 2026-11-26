"""Rebuild the trajectory, wrist snapshots, Q-state timelines and risk counts from sealed data."""
import argparse
import csv
import hashlib
import json
import shutil
from itertools import product
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection
from matplotlib.lines import Line2D
from matplotlib.patches import Patch
from matplotlib.ticker import MaxNLocator
import numpy as np
from PIL import Image


SCENARIOS = ('N1','N2','N3')
BRANCHES = ('native','assumed_detector_delivery_gap')
BRANCH_LABEL = {'native': 'Native', 'assumed_detector_delivery_gap': 'Assumed delivery gap'}
METHODS = ('V1','V2')
METHOD_COLOR = {'V1':'#146a9a','V2':'#ac5237'}
GATES = {'Q0':'q0_state','Q-age':'q_age_state','Q1':'q1_state'}
STATE_COLOR = {'VALID':'#2a806b','UNCERTAIN':'#dab05b','REJECTED':'#bc4d66'}
NULL_COLOR = '#dde3ea'
INK = '#233448'
SECONDARY = '#53677c'


def sha(path):
    with path.open('rb') as stream:
        value = hashlib.sha256()
        for chunk in iter(lambda: stream.read(1048576), b''):
            value.update(chunk)
        return value.hexdigest()


def read(path):
    return json.loads(path.read_bytes())


def rows(path):
    return [json.loads(line) for line in path.read_bytes().splitlines() if line.strip()]


def truthy(value):
    return value is True or value in ('True', 'true', '1')


def number(value):
    return float(value) if value not in ('', None) else None


def style():
    plt.rcParams.update({
        'font.family':'DejaVu Sans','font.size':9,'text.color':INK,'axes.labelcolor':INK,
        'axes.titlesize':11,'axes.edgecolor':'#aeb9c6','axes.spines.top':False,
        'axes.spines.right':False,'legend.frameon':False,'xtick.color':SECONDARY,
        'ytick.color':SECONDARY,'grid.color':'#dce4ef','grid.alpha':.82,'pdf.fonttype':42,
    })


class Inputs:
    def __init__(self, root, out):
        self.root, self.out = root, out
        self.trace = {}
        self.run = {}
        self.fk = {}
        self.plans = {}
        self.admission = {}
        self.frames = {}
        self.truth = {}
        self.gaps = {}
        self.figure_manifest = []
        self.screenshots = []
        self.metrics_path = root/'results/quality_assessment/quality_per_exposure.csv'
        self.exposure_scores = []
        if self.metrics_path.is_file():
            with self.metrics_path.open(encoding='utf-8-sig',newline='') as f:
                self.exposure_scores = list(csv.DictReader(f))
        for scenario in SCENARIOS:
            plan = root/'plans'/scenario
            run = root/'runs'/scenario
            fk = plan/'reference_camera_fk.json'
            plan_path = plan/'reference_trajectory.json'
            admission_path = plan/'native_admission.json'
            physical = run/'observation_result.json'
            if fk.is_file():
                self.fk[scenario] = (fk, read(fk)['samples'])
            if plan_path.is_file():
                self.plans[scenario] = (plan_path, read(plan_path))
            if admission_path.is_file():
                self.admission[scenario] = (admission_path,read(admission_path))
            if physical.is_file():
                self.run[scenario] = (physical,read(physical))
                index = run/'vision/frames.jsonl'
                trace = run/'trajectory.jsonl'
                if trace.is_file():
                    self.trace[scenario] = (trace, rows(trace))
                if index.is_file():
                    self.frames[scenario] = (index, {f['frame_uid']: f for f in rows(index)})
            truth = root/'supervision'/scenario/'supervision/frames.jsonl'
            if truth.is_file():
                self.truth[scenario] = (truth, {f['frame_id']:f for f in rows(truth)})
            config = root/'configs'/f'{scenario}.json'
            if config.is_file():
                gap = read(config).get('delivery_gap')
                if gap:
                    self.gaps[scenario] = (config, gap)
        self.protocol = root/'configs/experiment_protocol.json'

    def source_info(self, paths):
        return [self.reference_file(path) for path in
                sorted({path.resolve() for path in paths if path and path.is_file()})]

    def reference_file(self,path):
        return {'path': path.relative_to(self.root).as_posix(), 'sha256': sha(path)}

    def artifact_info(self, path):
        return {'path': (Path('figures')/path.relative_to(self.out)).as_posix(), 'sha256': sha(path)}

    def write(self, path, content):
        path.parent.mkdir(parents=True, exist_ok=True)
        with path.open('x',encoding='utf-8') as f:
            json.dump(content,f,indent=2,ensure_ascii=False,allow_nan=False)
            f.write('\n')

    def plot(self, figure_id, title, fig, numbers, source, identities):
        base = self.out
        title_text = base/'thesis_png'/f'{figure_id}.png'
        pdf = base/'thesis_pdf'/f'{figure_id}.pdf'
        numerical = base/'numerical_sources'/f'{figure_id}.json'
        self.write(numerical,numbers)
        for path in (title_text,pdf):
            path.parent.mkdir(parents=True,exist_ok=True)
        with title_text.open('xb') as stream:
            fig.savefig(stream,format='png',dpi=230)
        with pdf.open('xb') as stream:
            fig.savefig(stream,format='pdf',metadata={'CreationDate':None,'ModDate':None,'Title':title})
        plt.close(fig)
        script = self.root/'source'/Path(__file__).name
        if sha(script) != sha(Path(__file__)):
            raise ValueError('figure generation script is not the sealed release script')
        self.figure_manifest.append({
            'figure_id':figure_id,'title':title,'simulation_derived':True,
            'identities':identities,'script':self.reference_file(script),
            'artifacts':[self.artifact_info(path) for path in (title_text, pdf, numerical)],
            'source_files':self.source_info([self.protocol, *source]),
            'rebuild_command':f'python3 -B source/{script.name} --root . --output /path/to/fresh/figures',
        })

    def score_group(self, scenario, branch, method):
        return sorted((row for row in self.exposure_scores if
                       (row['scenario'],row['observation_branch_id'],row['method'])==(scenario,branch,method)),
                      key=lambda row: int(row['source_step']))

    def ids(self, scored_row):
        frame = self.frames[scored_row['scenario']][1][scored_row['frame_uid']]
        run = self.run[scored_row['scenario']][1]
        return {'version':self.root.name,'scenario':scored_row['scenario'],
                'physical_source_group_id':run['source_group_id'],
                'rollout_id':run['run_id'],'observation_branch_id':scored_row['observation_branch_id'],
                'method':scored_row['method'],'exposure_uid':frame['frame_uid'],
                'source_step':frame['source_step'],'sim_time_s':frame['source_time_s'],
                'model_sha256':frame['capture_model_sha256'],
                'appearance_config_sha256':frame['appearance']['config_sha256'],
                'raw_rgb_sha256':frame['rgb_sha256']}

    def file_from_ref(self, base, path, hashcode):
        resolved = (base / path).resolve(strict=True)
        if self.root not in resolved.parents or sha(resolved)!=hashcode:
            raise ValueError('Missing or changed image evidence: '+str(resolved))
        return resolved


def heading(fig,title,subtitle):
    inches=fig.get_figheight()
    fig.text(.075,1-.16/inches,title,fontsize=17,weight='bold',va='top')
    fig.text(.075,1-.45/inches,subtitle,fontsize=8.7,color=SECONDARY,va='top')


def offset(points, origin):
    values = np.asarray(points,dtype=float)
    return np.linalg.norm(values-np.asarray(origin,dtype=float),axis=1)*1000


def geometry(data):
    if not (data.fk or data.trace):
        return 'NO_PLAN_OR_WORKER_GEOMETRY'
    fig,axes=plt.subplots(2,3,figsize=(12.2,5.5),squeeze=False)
    fig.subplots_adjust(top=1-.86/fig.get_figheight(),bottom=.75/fig.get_figheight(),
                        left=.075,right=.975,wspace=.28,hspace=.33)
    heading(fig,'Frozen plans and wrist observations','Dashed camera paths are geometry-only design. Markers report visible-target geometry at actual archived exposures.')
    numerics, sources, all_ids = {}, [], []
    uncertain_raster_coverage = False
    for j, scenario in enumerate(SCENARIOS):
        camera, fov = axes[:,j]
        camera.set_title(scenario,loc='left',weight='bold')
        detail = {'planned_camera':[], 'actual_camera':[], 'actual_fov':[]}
        origin, origin_source = None, None
        if scenario in data.trace and data.trace[scenario][1]:
            origin=data.trace[scenario][1][0]['camera_world_pos_m']
            origin_source='actual_initial_camera_world_position'
        elif scenario in data.fk and data.fk[scenario][1]:
            origin=data.fk[scenario][1][0]['camera_world_pos_m']
            origin_source='planned_initial_camera_world_position'
        detail['comparison_origin']={'position_world_m':origin,'origin_source':origin_source}
        if scenario in data.fk and data.fk[scenario][1]:
            source, plan = data.fk[scenario]
            sources.append(source)
            mm=offset([x['camera_world_pos_m'] for x in plan],origin)
            ts=[x['elapsed_simulation_s'] for x in plan]
            camera.plot(ts,mm,color='#72889d',ls='--',lw=1.65)
            detail['planned_camera']=[{'elapsed_s':x['elapsed_simulation_s'],'translation_mm':float(v),
                                      'source_step':x.get('source_step',x['step']),
                                      'position_world_m':x['camera_world_pos_m'],
                                      'rotation_world_from_camera':x.get('camera_world_rotation'),
                                      'projection_box':x.get('projected_box_uvuv'),
                                      'frustum_clips_box':x.get('frustum_clips_box')}
                                     for x,v in zip(plan,mm)]
            planned_clip=[x['elapsed_simulation_s'] for x in plan if x.get('frustum_clips_box')]
            if planned_clip:
                fov.plot(planned_clip,[.07]*len(planned_clip),ls='none',marker='|',ms=4.0,mew=.9,
                         color='#758b9e',alpha=.32,rasterized=True)
        elif scenario in data.plans:
            sources.append(data.plans[scenario][0])
            camera.text(.5,.62,'No camera FK archive',transform=camera.transAxes,ha='center',color=SECONDARY)
        else:
            camera.text(.5,.62,'No frozen camera path',transform=camera.transAxes,ha='center',color=SECONDARY)
        if scenario in data.admission:
            path, status=data.admission[scenario]
            sources.append(path)
            detail['admission_status']=status['status']
            camera.text(.98,.10,'Admission '+status['status'],transform=camera.transAxes,
                        fontsize=7.9,color=SECONDARY,ha='right')
        if scenario in data.trace and data.trace[scenario][1]:
            trace_source, trace=data.trace[scenario]
            sources += [trace_source,data.run[scenario][0]]
            mm=offset([x['camera_world_pos_m'] for x in trace],origin)
            ts=[x['simulation_time_s']-trace[0]['simulation_time_s'] for x in trace]
            camera.plot(ts,mm,color='#217f78',lw=1.5)
            detail['actual_camera']=[{'elapsed_s':t,'translation_mm':float(v),'source_step':row['source_step'],
                                      'sim_time_s':row['simulation_time_s'],
                                      'position_world_m':row['camera_world_pos_m'],
                                      'rotation_world_from_camera':row['camera_world_rotation_3x3']}
                                     for row,t,v in zip(trace,ts,mm)]
        if scenario in data.truth and data.truth[scenario][1]:
            path, annotations=data.truth[scenario]
            sources.append(path)
            samples=data.score_group(scenario,'native','V1')
            actual=[(row,annotations[int(row['frame_id'])]) for row in samples
                    if int(row['frame_id']) in annotations and truthy(row['truth_evaluable'])]
            if actual:
                sources += [data.frames[scenario][0],data.metrics_path]
            for row, ann in actual:
                group=data.ids(row)
                all_ids.append(group)
                t=group['sim_time_s']-data.run[scenario][1]['source_time_s']
                coverage=ann.get('fov_coverage_ratio',ann.get('fov_coverage'))
                detail['actual_fov'].append(dict(group,elapsed_s=t,in_frame_fraction=coverage,
                                                 clipped=ann['fov_truncated'],visible_px=ann['visible_area_px']))
            if detail['actual_fov']:
                series=detail['actual_fov']
                fov.plot([r['elapsed_s'] for r in series],[r['in_frame_fraction'] for r in series],
                         color='#217f78',lw=1.1,marker='o',ms=2.5)
                clipped=[r for r in series if r['clipped'] and r['in_frame_fraction'] is not None]
                fov.scatter([r['elapsed_s'] for r in clipped],[r['in_frame_fraction'] for r in clipped],
                            color='#c36b46',s=23,zorder=4)
                missing=[r['elapsed_s'] for r in series if r['clipped'] and r['in_frame_fraction'] is None]
                if missing:
                    fov.scatter(missing,[1.045]*len(missing),marker='x',color='#ac5c92',s=26,zorder=5)
                    uncertain_raster_coverage = True
        if not detail['actual_fov']:
            fov.text(.5,.48,'No scored exposures',transform=fov.transAxes,ha='center',color=SECONDARY)
        fov.set_ylim(0,1.08)
        fov.set_xlabel('Elapsed simulation time (s)')
        camera.grid(axis='y')
        fov.grid(axis='y')
        camera.set_ylim(bottom=0)
        numerics[scenario]=detail
    axes[0,0].set_ylabel('Camera offset from start (mm)')
    axes[1,0].set_ylabel('Full projection in frame')
    handles=[Line2D([],[],ls='--',color='#72889d',label='Frozen planned translation'),
             Line2D([],[],color='#217f78',label='Actual simulated state / exposure'),
             Line2D([],[],ls='none',marker='o',color='#c36b46',label='Actual frame clipping'),
             Line2D([],[],ls='none',marker='|',color='#758b9e',label='Planned box crosses frame')]
    if uncertain_raster_coverage:
        handles.append(Line2D([],[],ls='none',marker='x',color='#ac5c92',label='Clipped; fraction unavailable'))
    fig.legend(handles=handles,loc='lower center',bbox_to_anchor=(.53,.015),ncol=len(handles),fontsize=8.1)
    data.plot('F01_plans_and_actual_visibility','Frozen plans, actual simulated motion and target framing',
              fig,numerics,sources,all_ids)
    return 'WRITTEN'


def boundaries(mask):
    s=np.pad(mask,1,mode='constant')
    inside=s[1:-1,1:-1] & s[:-2,1:-1] & s[2:,1:-1] & s[1:-1,:-2] & s[1:-1,2:]
    return mask & ~inside


def read_mask(path, shape):
    array=np.load(path,allow_pickle=False)
    if array.shape != shape:
        raise ValueError('RGB and mask dimensions differ: '+str(path))
    return array.astype(bool)


def selection(data, scenario):
    nominal=data.score_group(scenario,'native','V1')
    assumed=data.score_group(scenario,BRANCHES[1],'V1')
    chosen=[]
    if nominal:
        complete=next((r for r in nominal if number(r['fov_coverage']) is not None
                       and not truthy(r['fov_truncated']) and number(r['visible_area_px'])>0),None)
        if complete:
            chosen.append(('Full projection in frame',complete))
        clipped=next((i for i,r in enumerate(nominal) if truthy(r['fov_truncated']) and
                      0 < (number(r['fov_coverage']) or 0) < 1),None)
        if clipped is not None:
            chosen.append(('Partial frame exit',nominal[clipped]))
            reveal=next((r for r in nominal[clipped+1:] if number(r['fov_coverage']) is not None
                         and not truthy(r['fov_truncated']) and number(r['visible_area_px'])>0),None)
            if reveal:
                chosen.append(('Full projection returns',reveal))
    for branch in (assumed, nominal):
        valid=next((i for i,r in enumerate(branch) if r['q1_state']=='VALID'),None)
        failure=next((i for i,r in enumerate(branch) if valid is not None and i > valid and r['q1_state']!='VALID'),None)
        if failure is not None:
            title='Q1 withholds' if branch[failure]['candidate_path'] else 'Q1 withholds (no candidate)'
            chosen.append((title,branch[failure]))
            recovery=next((r for r in branch[failure+1:] if r['q1_state']=='VALID' and
                           r['candidate_path'] and number(r['iou']) is not None and number(r['iou'])>=.50),None)
            if recovery:
                chosen.append(('Qualified output recovers',recovery))
            break
    return chosen


def screenshots(data):
    selected={scenario:selection(data,scenario) for scenario in SCENARIOS}
    n=max(map(len,selected.values()))
    if not n:
        return 'NO_SCORED_EXPOSURE_EXAMPLES'
    scenarios=[scenario for scenario in SCENARIOS if selected[scenario]]
    fig,axes=plt.subplots(len(scenarios),n,figsize=(max(9.2,n*2.6),len(scenarios)*2.3+1.17),squeeze=False)
    fig.subplots_adjust(top=1-.91/fig.get_figheight(),bottom=.31/fig.get_figheight(),
                        left=.05,right=.98,wspace=.08,hspace=.57)
    heading(fig,'Wrist evidence at scored events','Prediction outline in coral. Independent offline visible region in teal. Every original RGB is retained separately.')
    sources, all_ids, numbers = [], [], []
    for i, scenario in enumerate(scenarios):
        for j, ax in enumerate(axes[i]):
            ax.axis('off')
            if j >= len(selected[scenario]):
                continue
            role, row=selected[scenario][j]
            index_path, frame_map=data.frames[scenario]
            frame=frame_map[row['frame_uid']]
            truth_index, truth_map=data.truth.get(scenario,(None,{}))
            annotation=truth_map.get(int(row['frame_id']))
            image=data.file_from_ref(index_path.parent,frame['rgb_path'],frame['rgb_sha256'])
            with Image.open(image) as stream:
                rgb=np.array(stream.convert('RGB'))
            evidence=[index_path,image,data.metrics_path]
            overlay=rgb.copy()
            if annotation and truthy(row['truth_evaluable']):
                visible=annotation['visible_mask']
                truth=data.file_from_ref(truth_index.parent.parent,visible['path'],visible['sha256'])
                overlay[boundaries(read_mask(truth,rgb.shape[:2]))]=(46,235,196)
                evidence += [truth_index,truth]
            if row['candidate_path']:
                pred=data.file_from_ref(data.root,row['candidate_path'],row['candidate_sha256'])
                overlay[boundaries(read_mask(pred,rgb.shape[:2]))]=(255,112,98)
                evidence.append(pred)
            ax.imshow(overlay,interpolation='none')
            names={'native':'native','assumed_detector_delivery_gap':'assumed gap'}
            ax.set_title(f'{scenario} / {role}\n{names[row["observation_branch_id"]]} · t={float(row["source_time_s"]):.3f} s',
                         loc='left',fontsize=8.5,pad=6)
            ax.text(0,-.06,f'Q1 {row["q1_state"] or "n/a"}   ·   IoU {float(row["iou"]):.3f}' if row['iou']
                    else f'Q1 {row["q1_state"] or "n/a"}   ·   IoU unavailable',
                    transform=ax.transAxes,fontsize=7.6,color=SECONDARY)
            case=data.ids(row)
            all_ids.append(case)
            sources += evidence
            source_subdir=(data.out/'screenshots'/scenario)
            source_subdir.mkdir(parents=True,exist_ok=True)
            suffix=f'{j+1:02d}_frame{frame["frame_id"]:04d}'
            bare, annotated=source_subdir/f'{suffix}_raw.png',source_subdir/f'{suffix}_overlay.png'
            with image.open('rb') as src, bare.open('xb') as dest:
                shutil.copyfileobj(src,dest)
            with annotated.open('xb') as stream:
                Image.fromarray(overlay).save(stream,format='PNG',compress_level=6)
            row_data={'event':role,'identity':case,'candidate_iou':number(row['iou']),
                      'q1_state':row['q1_state'],'source_files':data.source_info(evidence),
                      'artifacts':[data.artifact_info(bare),data.artifact_info(annotated)]}
            numbers.append(row_data)
            data.screenshots.append(row_data)
    data.plot('F02_wrist_event_evidence','Actual wrist examples across visibility and Q1 events',
              fig,numbers,sources,all_ids)
    return 'WRITTEN'


def gate_lanes(data):
    scenarios=[s for s in SCENARIOS if any(data.score_group(s,b,m) for b,m in product(BRANCHES,METHODS))]
    if not scenarios:
        return 'NO_QUALITY_ROWS'
    fig,axes=plt.subplots(len(scenarios),2,figsize=(12.7,3.27*len(scenarios)+1.1),squeeze=False)
    fig.subplots_adjust(top=1-.90/fig.get_figheight(),bottom=.78/fig.get_figheight(),
                        left=.105,right=.942,wspace=.38,hspace=.39)
    heading(fig,'Quality policies on shared candidate masks','Same candidates within each method and branch. Pale shading identifies the assumed non-delivery window.')
    sources=[data.metrics_path]
    frame_keys, numerical = [], []
    for i,s in enumerate(scenarios):
        for j,branch in enumerate(BRANCHES):
            base=axes[i,j]
            base.set_title(f'{s} · {BRANCH_LABEL[branch]}',loc='left',weight='bold')
            base.set_xlim(-.02,max(.5,data.run[s][1]['elapsed_simulation_s']+.02))
            base.set_ylim(-.6,9.4)
            base.set_yticks(range(6),list(reversed([f'{method} {g}' for method,g in product(METHODS,GATES)])),fontsize=7.7)
            base.tick_params(axis='y',length=0)
            if i==len(scenarios)-1:
                base.set_xlabel('Elapsed simulation time (s)')
            base.axhline(5.6,color='#aeb9c6',lw=.6)
            base.axhline(0.50*2.5+6.4,color='#aeb9c6',lw=.9,ls=':')
            t_base=data.run[s][1]['source_time_s']
            terminal=data.run[s][1]['terminal_simulation_time_s']-t_base
            if branch==BRANCHES[1] and s in data.gaps:
                config,gap=data.gaps[s]
                sources.append(config)
                step=data.run[s][1]['source_step']
                base.axvspan(.002*(gap['start_source_step']-step),
                            .002*(gap['end_source_step_exclusive']-step),color='#d5e6f5',alpha=.6,zorder=-1)
            for m,method in enumerate(METHODS):
                seq=data.score_group(s,branch,method)
                if not seq:
                    continue
                sources += [data.frames[s][0], data.truth.get(s,(None,{}))[0]]
                times=[float(r['source_time_s'])-t_base for r in seq]
                iou=[number(r['iou']) for r in seq]
                base.plot(times,[np.nan if r is None else 6.4+2.5*r for r in iou],
                          color=METHOD_COLOR[method],lw=1.2,marker='.' if m==0 else '+',
                          ms=3.4,ls='-' if m==0 else '--')
                for k,(gate,field) in enumerate(GATES.items()):
                    lane=5-3*m-k
                    ends=[float(row['held_end_s'])-t_base for row in seq] if seq[0].get('held_end_s') else times[1:]+[terminal]
                    segments=[[(t,lane),(max(t,end),lane)] for t,end in zip(times,ends)]
                    hues=[STATE_COLOR.get(r[field],NULL_COLOR) for r in seq]
                    base.add_collection(LineCollection(segments,colors=hues,linewidths=4.2,capstyle='butt'))
                for row in seq:
                    evidence=data.ids(row)
                    frame_keys.append(evidence)
                    numerical.append(dict(evidence,candidate_iou=number(row['iou']),
                                          states={gate:row[field] for gate,field in GATES.items()},
                                          q1_reason=row['q1_reason'],window_active=truthy(row['delivery_gap_active'])))
            scale=base.twinx()
            scale.set_ylim(base.get_ylim())
            scale.set_yticks([6.4,7.65,8.9],['0.0','0.5','1.0'])
            scale.tick_params(axis='y',labelsize=6.9,length=0)
            scale.set_ylabel('IoU',fontsize=7.2)
            scale.yaxis.set_label_coords(1.08,.817)
            scale.spines[['top','bottom','left','right']].set_visible(False)
    handles=[Line2D([],[],color=METHOD_COLOR['V1'],label='V1 candidate IoU'),
             Line2D([],[],color=METHOD_COLOR['V2'],ls='--',label='V2 candidate IoU'),
             Line2D([],[],color='#aeb9c6',ls=':',label='0.50 IoU line')]
    handles += [Patch(color=v,label=k) for k,v in STATE_COLOR.items()]
    fig.legend(handles=handles,ncol=6,loc='lower center',bbox_to_anchor=(.54,.018),fontsize=8.1)
    data.plot('F03_quality_gate_timeline','Candidate IoU and frozen quality decisions on each timeline',
              fig,numerical,sources,frame_keys)
    return 'WRITTEN'


def rates(data):
    scenarios=[s for s in SCENARIOS if any(data.score_group(s,b,m) for b,m in product(BRANCHES,METHODS))]
    if not scenarios:
        return 'NO_QUALITY_ROWS'
    fig,axes=plt.subplots(2*len(scenarios),2,figsize=(12.2,3.4*len(scenarios)+1.2),squeeze=False)
    fig.subplots_adjust(top=1-.91/fig.get_figheight(),bottom=.96/fig.get_figheight(),
                        left=.083,right=.978,wspace=.22,hspace=.78)
    heading(fig,'Retained and withheld evidence','Good candidates reach IoU 0.50. Withheld includes uncertain and rejected states. Duration uses left-held exposure intervals.')
    colors=['#2f8d77','#c8654f','#e4b961']
    all_ids, numerics, sources=[],[],[data.metrics_path]
    for i,scenario in enumerate(scenarios):
        for j,branch in enumerate(BRANCHES):
            count_ax, time_ax=axes[2*i:2*i+2,j]
            count_ax.set_title(f'{scenario} · {BRANCH_LABEL[branch]}',loc='left',weight='bold')
            for axis in (count_ax,time_ax):
                axis.grid(axis='y')
                axis.set_axisbelow(True)
            count_ax.yaxis.set_major_locator(MaxNLocator(integer=True,nbins=4))
            time_ax.yaxis.set_major_locator(MaxNLocator(nbins=4))
            counts_range, time_range=[],[]
            for m,method in enumerate(METHODS):
                sequence=data.score_group(scenario,branch,method)
                if not sequence:
                    continue
                terminal=data.run[scenario][1]['terminal_simulation_time_s']
                t=[float(r['source_time_s']) for r in sequence]
                periods=([float(row['held_span_s']) for row in sequence] if sequence[0].get('held_span_s')
                         else [max(0,b-a) for a,b in zip(t,t[1:]+[terminal])])
                all_ids.extend(data.ids(row) for row in sequence)
                for k,(gate,field) in enumerate(GATES.items()):
                    result={'good_retained':0,'false_accept':0,'good_withheld':0,
                            'good_denominator':0, 'bad_denominator':0, 'unscored':0}
                    secs={key:0. for key in ('good_retained','false_accept','good_withheld')}
                    for row,delta in zip(sequence,periods):
                        quality=number(row['iou'])
                        if quality is None:
                            result['unscored']+=1
                            continue
                        good=quality>=.50
                        result['good_denominator' if good else 'bad_denominator']+=1
                        if good:
                            key='good_retained' if row[field]=='VALID' else 'good_withheld'
                        else:
                            key='false_accept' if row[field]=='VALID' else None
                        if key:
                            result[key]+=1
                            secs[key]+=delta
                    counts_range += [result[key] for key in secs]
                    time_range += list(secs.values())
                    for d,(key,color) in enumerate(zip(secs,colors)):
                        x=3.5*m+k+(d-1)*.22
                        count_ax.bar(x,result[key],width=.20,color=color,zorder=2)
                        time_ax.bar(x,secs[key],width=.20,color=color,zorder=2)
                    numerics.append({'scenario':scenario,'branch':branch,'method':method,'gate':gate,
                                     'counts':result,'seconds_left_held':secs})
                sources += [data.frames[scenario][0], data.truth.get(scenario,(None,{}))[0]]
            count_ax.set_ylim(0,max(counts_range + [1])*1.16)
            time_ax.set_ylim(0,max(time_range + [0.05])*1.16)
            count_ax.set_xticks([0,1,2,3.5,4.5,5.5],[])
            time_ax.set_xticks([0,1,2,3.5,4.5,5.5],[*GATES,*GATES])
            time_ax.text(.21,-.38,'V1',transform=time_ax.transAxes,ha='center',fontsize=8,color=SECONDARY)
            time_ax.text(.79,-.38,'V2',transform=time_ax.transAxes,ha='center',fontsize=8,color=SECONDARY)
            if j==0:
                count_ax.set_ylabel('Exposure count')
                time_ax.set_ylabel('Held time (s)')
    legend=[Patch(color=c,label=x) for c,x in zip(colors,('Good accepted','Bad accepted','Good withheld'))]
    fig.legend(handles=legend,loc='lower center',bbox_to_anchor=(.54,.013),ncol=3,fontsize=8.2)
    data.plot('F04_retention_and_errors','Retention, false acceptance and withholding counts and duration',
              fig,numerics,sources,all_ids)
    return 'WRITTEN'


def generate(root,out):
    style()
    data=Inputs(root,out)
    statuses={fn.__name__:fn(data) for fn in (geometry,screenshots,gate_lanes,rates)}
    data.write(out/'figure_manifest.json',{'task':'SIM-VT-QUALITY-TRAJ-01','version':root.name,
               'simulation_derived':True,'software':{'matplotlib':matplotlib.__version__,
                                                       'numpy':np.__version__},
               'plot_status':statuses,'figures':data.figure_manifest,'screenshots':data.screenshots})
    return statuses


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root',type=Path,required=True)
    parser.add_argument('--output',type=Path)
    args=parser.parse_args()
    root=args.root.resolve(strict=True)
    print(json.dumps(generate(root,args.output.resolve() if args.output else root/'figures'),indent=2))
