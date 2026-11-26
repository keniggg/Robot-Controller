"""Draw three publication figures from one sealed contact attempt and its assessment."""
import argparse
import csv
from datetime import datetime, timezone
import hashlib
from functools import lru_cache
import json
from pathlib import Path
import shutil

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
import numpy as np
from PIL import Image, ImageDraw

BLUE='#28618c'
ORANGE='#b95b33'
TEAL='#287f6b'
GREEN='#3f8059'
MUTED='#52657b'
GRAY='#dde5ed'
RED='#a13a53'
INK='#233448'
Q_COLORS={'VALID':TEAL,'UNCERTAIN':'#ddaa44','REJECTED':RED}
ATTEMPT='contact_attempt_001'
SUBTITLE='Simulation-derived · single carton proxy · abstract tactile'
STAMP=datetime(2026,11,20,tzinfo=timezone.utc)


@lru_cache(maxsize=256)
def sha(path):
    h=hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda:stream.read(1048576),b''):
            h.update(block)
    return h.hexdigest()


def read(path, default=None):
    return json.loads(path.read_bytes()) if path.is_file() else default


def table(path):
    if not path.is_file():
        return []
    with path.open('r',encoding='utf-8-sig',newline='') as file:
        return list(csv.DictReader(file))


def rows(path, fields=None):
    if not path.is_file():
        return []
    actual=[]
    with path.open('rb') as stream:
        for line in stream:
            row=json.loads(line)
            if fields is not None:
                row={key:row[key] for key in fields if key in row}
            actual.append(row)
    return actual


def truthy(value):
    return value in (True,'True','true','1',1)


def optional(value):
    try:
        return float(value) if value not in (None,'') else None
    except (ValueError,TypeError):
        return None


def save_json(path,value):
    path.parent.mkdir(parents=True,exist_ok=True)
    with path.open('x',encoding='utf-8') as f:
        json.dump(value,f,ensure_ascii=False,indent=2,allow_nan=False)
        f.write('\n')


def marker(ax, y='Recorded value'):
    ax.grid(axis='y',alpha=.55,color=GRAY)
    ax.set_ylabel(y)
    ax.spines[['top','right']].set_visible(False)


class Evidence:
    def __init__(self,root,out):
        self.root,self.out=root,out
        self.raw=root/'raw'/ATTEMPT
        if not (self.raw/'observation_result.json').is_file():
            attempts=sorted((root/'raw').glob('contact_attempt_*'))
            complete=[p for p in attempts if (p/'observation_result.json').is_file()]
            if complete:
                self.raw=complete[-1]
        self.vision=self.raw/'vision'
        self.physics=rows(self.raw/'trajectory.jsonl',
            ('source_step','simulation_time_s','strict_pad_contacts','ctrl','qpos','phase'))
        self.frames=rows(self.vision/'frames.jsonl')
        self.tracks=rows(self.vision/'tracking_q1.jsonl')
        self.decisions=rows(self.raw/'decisions/coobservation_candidate.jsonl')
        self.stops=rows(self.raw/'decisions/stop_receipts.jsonl')
        self.result=read(self.raw/'observation_result.json',{})
        self.supervisor={}
        sup=root/'supervision'
        indices=[sup/'visible_frames.jsonl', *sorted(sup.glob('*/**/frames.jsonl'))]
        for index in indices:
            for row in rows(index):
                g=row.get('visible_mask')
                if not g:
                    continue
                for p in [index.parent/g['path'],index.parent.parent/g['path'],root/g['path']]:
                    if p.is_file() and sha(p)==g['sha256']:
                        self.supervisor[row['frame_id']]=(p,index)
                        break
        sr=root/'results/coobs'
        self.scores=table(sr/'exposure_evaluation.csv')
        self.segments=table(sr/'coobservation_segments.csv')
        self.figures=[]
        self.screens=[]
        self.stop_reason=str(self.result.get('termination_reason',self.result.get('status','Dynamic acquisition not available')))
        self.trial=self.result.get('run_id')
        self.scope={'trial_id':self.trial,'model_sha256':self.result.get('model_sha256'),
                    'physical_source_group_id':self.result.get('source_group_id')}
        self.step_rows={r['source_step']:r for r in self.physics}
        self.predictions={(r['frame_id'],r['method']):r for r in self.tracks}
        self.isolator=self.raw/'isolation_result.json'

    def ref(self,p):
        p=Path(p)
        if not p.is_absolute():
            p=self.root/p
        return {'path':p.relative_to(self.root).as_posix(),'sha256':sha(p)}

    def art(self,p):
        return {'path':('figures'/p.relative_to(self.out)).as_posix(),'sha256':sha(p)}

    def frame_ref(self,frame,kind):
        p=self.vision/frame[kind+'_path']
        identity=self.ref(p)
        if identity['sha256'] != frame[kind+'_sha256']:
            raise ValueError('Sealed exposure '+kind+' hash changed')
        return identity

    def timebox(self):
        if not self.physics:
            return None
        last=self.physics[-1]['simulation_time_s']
        first=self.physics[0]['simulation_time_s']
        contact=next((r['simulation_time_s'] for r in self.physics if pads(r)),None)
        return [max(first,last-1.25 if contact is None else contact-.22),last]

    def save_figure(self,fig,key,title,numbers,inputs):
        for ext in ('png','pdf'):
            folder=self.out/('thesis_'+ext)
            folder.mkdir(exist_ok=True,parents=True)
            path=folder/f'{key}.{ext}'
            options={'metadata':{'Creator':'SIM-VT-CONTACT-COOBS-01','CreationDate':STAMP,'ModDate':STAMP}} if ext=='pdf' else {
                     'dpi':220,'metadata':{'Software':'SIM-VT-CONTACT-COOBS-01'}}
            fig.savefig(path,**options,bbox_inches='tight',facecolor='white')
        plt.close(fig)
        numeric=self.out/'numerical_sources'/f'{key}.json'
        save_json(numeric,numbers)
        raw=[self.ref(p) if isinstance(p,Path) else p for p in inputs if
             not isinstance(p,Path) or p.is_file()]
        self.figures.append({'figure_id':key,'title':title,'numeric_source':self.art(numeric),
            'artifacts':[self.art(self.out/f'thesis_{ext}/{key}.{ext}') for ext in ('png','pdf')],
            'sources':raw,'generator':self.ref(Path(__file__).resolve()),'domain':SUBTITLE,**self.scope,
            'parameters':{'raster_dpi':220,'contact_window_s':self.timebox()}})

    def select(self):
        if not self.frames:
            return []
        complete=[f for f in self.frames if f['consumer_completed']]
        if not complete:
            return []
        pre=[f for f in complete if f['phase']=='initial_observe']
        chosen=[('observation','Observation seed',(pre or complete)[0])]
        event=self.raw/'approach_arrival_snapshot.json'
        event=read(event,{})
        arrival=[f for f in complete if f['source_step']<=event.get('source_step',-1)]
        if arrival:
            chosen.append(('arrival','Arrival-near exposure',arrival[-1]))
        else:
            monitored=[f for f in complete if f['phase'] in ('motion','terminal_hold')]
            if monitored:
                chosen.append(('approach','Last approach exposure',monitored[-1]))
        contact=[f for f in complete if pads(self.step_rows.get(f['source_step'],{}))]
        if contact:
            chosen.append(('contact','First contact-period exposure',contact[0]))
        posterior=[f for f in complete if f['phase']=='post_stop_observe']
        if posterior:
            chosen.append(('hold','Post-stop observation',posterior[-1]))
        elif complete[-1]['frame_id']!=chosen[-1][2]['frame_id']:
            chosen.append(('terminal','Last completed exposure',complete[-1]))
        used=set()
        selected=[]
        for name,label,frame in chosen:
            if frame['frame_id'] in used:
                continue
            used.add(frame['frame_id'])
            selected.append({'name':name,'label':label,'frame_id':frame['frame_id'],'frame_uid':frame['frame_uid'],
                'trial_id':frame['run_id'],'source_step':frame['source_step'],'simulation_time_s':frame['source_time_s'],
                'phase':frame['phase'],'state':self.frame_ref(frame,'capture_state'),'rgb':self.frame_ref(frame,'rgb')})
        return selected

    def plot_all(self,selection,external):
        self.out.mkdir(exist_ok=True,parents=True)
        figure_stages(self,selection,external)
        figure_tactile(self)
        figure_coobs(self)
        save_json(self.out/'figure_manifest.json',{'schema':1,'experiment':self.root.name,'raw':self.raw.name,
            'generator':self.ref(Path(__file__).resolve()),'plot_command':'python3 -B source/make_contact_coobs_figures.py --root . --plot-only',
            'outputs':self.figures,'screenshots':self.screens,'new_mj_steps':0,'scope':SUBTITLE})


def pads(row):
    return [c for c in row.get('strict_pad_contacts',[])
            if c.get('active_force_contact') and c.get('pad_region_qualified')]


def overlay(image,mask,caption,color):
    base=np.asarray(image.convert('RGB')).copy()
    bits=np.asarray(mask).astype(bool)
    if bits.shape!=base.shape[:2]:
        raise ValueError('Overlay does not bind same exposure dimensions')
    edge=bits.copy()
    edge[1:-1,1:-1]&=~(
        bits[1:-1,:-2]&bits[1:-1,2:]&bits[:-2,1:-1]&bits[2:,1:-1])
    shade=np.asarray(color,dtype=float)
    base[bits]=(.72*base[bits]+.28*shade).astype(np.uint8)
    base[edge]=shade.astype(np.uint8)
    result=Image.fromarray(base)
    draw=ImageDraw.Draw(result)
    draw.rectangle((5,5,5+min(6*len(caption)+12,base.shape[1]-10),23),fill=(18,27,35))
    draw.text((10,8),caption,fill=(247,249,252))
    return result


def empty_figure(ev,key,title,inputs,numbers):
    fig,ax=plt.subplots(figsize=(8.3,2.9))
    ax.axis('off')
    fig.suptitle(title,ha='left',x=.08,y=.95,color=INK)
    ax.text(.0,.71,SUBTITLE,transform=ax.transAxes,color=MUTED)
    ax.text(.0,.44,ev.stop_reason,transform=ax.transAxes,color=RED,wrap=True,fontsize=11)
    ax.text(.0,.22,'No measured series for this panel.',transform=ax.transAxes,color=MUTED)
    ev.save_figure(fig,key,title,numbers,inputs)


def figure_stages(ev,selection,external):
    key='F01_contact_stages'; title='Contact acquisition stages'
    traces=[ev.raw/'observation_result.json',ev.raw/'trajectory.jsonl',ev.vision/'frames.jsonl',ev.vision/'tracking_q1.jsonl',
            ev.root/'audit/contact_figure_selection.json']
    if not selection:
        return empty_figure(ev,key,title,traces,{'selected':[],'stop_reason':ev.stop_reason})
    shown={x['name']:x for x in external}
    out=ev.out/'screenshots'
    out.mkdir(exist_ok=True,parents=True)
    fig,axs=plt.subplots(2,len(selection),figsize=(3.1*len(selection)+.4,5.4),squeeze=False)
    fig.suptitle(title+'  ·  same-state wrist and external view',x=.04,ha='left',color=INK,y=.995)
    fig.text(.04,.95,SUBTITLE+'  ·  Top: wrist RGB  ·  Bottom: external free camera',color=MUTED)
    for i,item in enumerate(selection):
        label=f"{item['label']}\nStep {item['source_step']}  ·  t = {item['simulation_time_s']:.3f} s"
        wrist=ev.root/item['rgb']['path']
        local=out/f"{item['name']}_wrist_raw.png"
        shutil.copyfile(wrist,local)
        traces.extend([wrist,ev.root/item['state']['path']])
        originals=[ev.art(local)]
        with Image.open(local) as img:
            axs[0,i].imshow(img)
            tr=ev.predictions.get((item['frame_id'],'V1'),{})
            raster=tr.get('mask')
            if raster:
                pm=ev.vision/raster['path']
                if sha(pm)!=raster['sha256']:
                    raise ValueError('Archived candidate mask identity differs')
                target=out/f"{item['name']}_wrist_prediction_v1.png"
                overlay(img,np.load(pm,allow_pickle=False),'V1 prediction | '+str(tr.get('q1_state','')), (54,227,182)).save(target)
                traces.append(pm)
                originals.append(ev.art(target))
            if item['frame_id'] in ev.supervisor:
                gm,index=ev.supervisor[item['frame_id']]
                target=out/f"{item['name']}_wrist_offline_supervision.png"
                overlay(img,np.load(gm,allow_pickle=False),'Offline visible-region supervision', (253,195,91)).save(target)
                traces.extend([gm,index])
                originals.append(ev.art(target))
        axs[0,i].set_title(label,loc='left',fontsize=9,color=INK)
        axs[0,i].set_axis_off()
        if item['name'] in shown:
            external_data=shown[item['name']]
            raw=ev.root/'supervision/external_views'/external_data['image']
            if sha(raw)!=external_data['sha256'] or external_data['state']!=item['state']:
                raise ValueError('Outside-view receipt changed')
            copy=out/f"{item['name']}_external_raw.png"
            shutil.copyfile(raw,copy)
            with Image.open(copy) as img:
                axs[1,i].imshow(img)
            traces.append(raw)
            originals.append(ev.art(copy))
        else:
            axs[1,i].text(.5,.5,'Same-state external image unavailable',transform=axs[1,i].transAxes,
                va='center',ha='center',wrap=True,color=MUTED,fontsize=8)
        axs[1,i].set_axis_off()
        ev.screens.append({**item,'sources':{'rgb':item['rgb'],'state':item['state']},
            'artifacts':originals,'external_present':item['name'] in shown})
    traces.append(ev.root/'supervision/external_views/external_render_receipt.json')
    fig.subplots_adjust(top=.84,bottom=.02,left=.04,right=.985,hspace=.04,wspace=.04)
    ev.save_figure(fig,key,title,{'selected':selection,'external':external,'camera_input_scope':'external render display only',
        'physical_first_contact_step':next((r['source_step'] for r in ev.physics if pads(r)),None)},traces)


def events_at(ev,timebox):
    if timebox is None:
        return []
    names={'stop_request_origin':'STOP request','hold_reference_written':'Held ref written',
           'hold_feedback_confirmed':'Hold feedback','physical_stop_confirmed':'Stop confirmed'}
    items=[(s.get('simulation_time_s'),names.get(s.get('event'))) for s in ev.stops if s.get('event') in names]
    first=next((r['simulation_time_s'] for r in ev.physics if pads(r)),None)
    delivered=next((r['sensed_tactile'].get('delivery_time_s') for r in ev.decisions
                    if r.get('sensed_tactile',{}).get('valid_nonzero')),None)
    items.extend([(first,'First solver contact'),(delivered,'First delivered response')])
    return [(t,k) for t,k in items if t is not None and timebox[0]<=t<=timebox[1]]


def event_lines(axes,events):
    shades=['#63484d','#965a39','#253e7e','#79658c','#336f73','#536365']
    for i,(t,name) in enumerate(events):
        for axis in axes:
            axis.axvline(t,color=shades[i%len(shades)],alpha=.55,lw=.85,ls=(':' if i%2 else '--'))
    return [Line2D([0],[0],ls=(':' if i%2 else '--'),lw=1.4,color=shades[i%len(shades)],label=name) for i,(_,name) in enumerate(events)]


def force_pair(row,side):
    return sum(x['normal_force_n'] for x in pads(row) if x['finger_side']==side)


def figure_tactile(ev):
    key='F02_tactile_stop_sync'; title='Contact, abstract tactile and stop feedback'
    raw=[ev.raw/'observation_result.json',ev.raw/'trajectory.jsonl',ev.raw/'decisions/stop_receipts.jsonl',
         ev.raw/'decisions/coobservation_candidate.jsonl',ev.raw/'tactile/abstract_deliveries.jsonl',
         ev.raw/'tactile/r0_decisions.jsonl']
    window=ev.timebox()
    if window is None:
        return empty_figure(ev,key,title,raw,{'steps':[],'stop_reason':ev.stop_reason})
    trace=[r for r in ev.physics if window[0]<=r['simulation_time_s']<=window[1]]
    dec=[r for r in ev.decisions if window[0]<=r['simulation_time_s']<=window[1]]
    t=[r['simulation_time_s'] for r in trace]
    dt=[r['simulation_time_s'] for r in dec]
    refs=[r.get('ctrl',[None]*8) for r in trace]
    measured=[r.get('qpos',[None]*8) for r in trace]
    rowdata=[{'source_step':r['source_step'],'simulation_time_s':r['simulation_time_s'],
              'left_normal_force_n':force_pair(r,'left'),'right_normal_force_n':force_pair(r,'right'),
              'signed_control_qdiff_mm':(c[7]-c[6])*1000.,'signed_feedback_qdiff_mm':(q[7]-q[6])*1000.}
             for r,c,q in zip(trace,refs,measured)]
    sample=[r.get('sensed_tactile',{}) or {} for r in dec]
    fig,ax=plt.subplots(4,1,sharex=True,figsize=(10,8.2))
    fig.suptitle(title,x=.07,ha='left',color=INK,y=.99)
    fig.text(.07,.948,SUBTITLE+' · terminal/contact window',color=MUTED)
    for side,color in [('left',BLUE),('right',ORANGE)]:
        ax[0].plot(t,[r[side+'_normal_force_n'] for r in rowdata],color=color,label=side.capitalize())
        ax[1].step(dt,[v.get(side,np.nan) if v.get('usable') else np.nan for v in sample],where='post',color=color,label=side.capitalize())
    marker(ax[0],'Solved pad force [N]')
    marker(ax[1],'Abstract response')
    states=sorted({str(v['contact_state']) for v in sample if v.get('contact_state')})
    ax[2].step(dt,[states.index(str(v['contact_state'])) if str(v.get('contact_state')) in states else np.nan
                   for v in sample],where='post',lw=1.35,color=TEAL)
    ax[2].set_yticks(list(range(len(states))))
    ax[2].set_yticklabels(states,fontsize=8)
    marker(ax[2],'R0 state')
    ax[3].plot(t,[r['signed_control_qdiff_mm'] for r in rowdata],color=BLUE,label='Reference')
    ax[3].plot(t,[r['signed_feedback_qdiff_mm'] for r in rowdata],color=ORANGE,label='Measured',ls='--')
    marker(ax[3],'q_R − q_L [mm]')
    ax[3].set_xlabel('MuJoCo simulation time [s]')
    ax[3].set_xlim(*window)
    for current in (ax[0],ax[1],ax[3]):
        current.legend(loc='upper right',ncol=2,fontsize=8,frameon=False)
    ev_lines=events_at(ev,window)
    handles=event_lines(ax,ev_lines)
    if handles:
        fig.legend(handles=handles,loc='lower center',ncol=3,fontsize=8,frameon=False)
    fig.subplots_adjust(top=.88,bottom=.13,hspace=.31,left=.18,right=.98)
    ev.save_figure(fig,key,title,{'rows':rowdata,'decision_rows':dec,'event_markers':ev_lines,
        'stop_receipts':ev.stops,'trace_window_simulation_s':window,
        'q_measurement_scope':'q_R − q_L signed joint coordinate difference, no net pad gap calibration'},raw)


def figure_coobs(ev):
    key='F03_visual_q1_coobservation';title='Vision quality, age and contact co-observation'
    files=[ev.raw/'observation_result.json',ev.vision/'frames.jsonl',ev.vision/'tracking_q1.jsonl',
           ev.raw/'decisions/coobservation_candidate.jsonl',ev.root/'results/coobs/exposure_evaluation.csv',
           ev.root/'results/coobs/coobservation_segments.csv',ev.root/'results/coobs/coobservation_summary.json']
    window=ev.timebox()
    if window is None or not ev.frames:
        return empty_figure(ev,key,title,files,{'exposures':[],'stop_reason':ev.stop_reason})
    selected=[r for r in ev.scores if optional(r.get('simulation_time_s')) is not None
              and window[0]<=float(r['simulation_time_s'])<=window[1]]
    frames=[f for f in ev.frames if window[0]<=f['source_time_s']<=window[1]]
    dec=[r for r in ev.decisions if window[0]<=r['simulation_time_s']<=window[1]]
    fig,ax=plt.subplots(4,1,sharex=True,figsize=(10,8.8))
    fig.suptitle(title,x=.08,ha='left',color=INK,y=.988)
    assessment=read(ev.root/'results/coobs/coobservation_summary.json',{})
    v1=assessment.get('per_method',{}).get('V1') or {}
    result_note=(f"Online candidate {v1['longest_online_s']:.3f} s  ·  "
                 f"Offline verified {v1['longest_offline_verified_s']:.3f} s each method"
                 if 'longest_online_s' in v1 else 'Terminal/contact window')
    fig.text(.08,.95,SUBTITLE+'  ·  '+result_note,color=MUTED,fontsize=8.5)
    for mi,(method,color) in enumerate((('V1',BLUE),('V2',ORANGE))):
        rr=[row for row in selected if row['method']==method]
        if not rr:
            rr=[{'simulation_time_s':f['source_time_s'],**ev.predictions[(f['frame_id'],method)]}
                for f in frames if (f['frame_id'],method) in ev.predictions]
        tt=[float(row['simulation_time_s']) for row in rr]
        ious=[optional(r.get('mask_iou')) for r in rr]
        ax[0].plot(tt,[v if v is not None else np.nan for v in ious],label=method,color=color,marker='o',ms=3,lw=.85)
        bad=[(stamp,iou) for row,stamp,iou in zip(rr,tt,ious)
             if iou is not None and iou<.5 and row.get('q1_state')=='VALID']
        if bad:
            ax[0].scatter([stamp for stamp,_ in bad],[iou for _,iou in bad],
                facecolors='none',edgecolors=RED,s=28,linewidths=.7,
                label='Q1 VALID below 0.50' if mi==0 else None,zorder=4)
        for row,stamp in zip(rr,tt):
            state=row.get('q1_state')
            symbol='s' if row.get('evidence_kind')=='detector' else 'o'
            ax[1].scatter(stamp,mi,color=Q_COLORS.get(state,GRAY),marker=symbol,
                          edgecolors=MUTED,linewidths=.25,s=21)
        vt=[(r['simulation_time_s'],optional((r.get('visual',{}).get(method) or {}).get('age_s'))) for r in dec]
        ax[2].plot([t for t,_ in vt],[y if y is not None else np.nan for _,y in vt],color=color,label=f'{method} vision age')
        qual=[row for row in rr if truthy(row.get('offline_qualified_at_capture'))]
        if qual:
            ax[3].scatter([float(row['simulation_time_s']) for row in qual],[.74+.22*mi]*len(qual),
                          marker='s',s=15,color=color,label=f'{method} verified exposure')
    if not selected:
        ax[0].text(.5,.5,'Offline mask IoU unavailable',ha='center',va='center',transform=ax[0].transAxes,color=MUTED)
    ax[0].axhline(.5,ls=':',color=MUTED,lw=.9)
    ax[0].set_ylim(0,1.03)
    marker(ax[0],'Mask IoU')
    ax[1].set_yticks([0,1]);ax[1].set_yticklabels(['V1','V2']);ax[1].set_ylim(-.4,1.4)
    marker(ax[1],'Q1')
    state_keys=[Line2D([0],[0],marker='o',ls='none',color=c,label=k) for k,c in Q_COLORS.items()]
    state_keys.extend([Line2D([0],[0],marker='s',ls='none',color=MUTED,label='Detector'),
                       Line2D([0],[0],marker='o',ls='none',color=MUTED,label='Tracker')])
    ax[1].legend(handles=state_keys,loc='upper right',fontsize=7,ncol=5,frameon=False)
    ages=[(r['simulation_time_s'],optional((r.get('sensed_tactile') or {}).get('age_s'))) for r in dec]
    ax[2].plot([t for t,_ in ages],[a if a is not None else np.nan for _,a in ages],color=TEAL,label='Tactile age')
    marker(ax[2],'Sim frame age [s]')
    ax[3].step([r['simulation_time_s'] for r in dec],[.38 if (r.get('sensed_tactile') or {}).get('valid_nonzero') else 0
                  for r in dec],where='post',color=TEAL,label='Nonzero delivered tactile')
    shown=set()
    spans=set()
    for segment in ev.segments:
        kind=segment.get('kind','').lower()
        if kind not in ('online_candidate','offline_verified','qualified_coobservation'):
            continue
        start,end=[optional(segment.get(k)) for k in ('start_sim_time_s','end_sim_time_s')]
        if start is not None and end is not None and (kind,start,end) not in spans:
            online=kind=='online_candidate'
            label='Online candidate interval' if online else 'Offline verified interval'
            ax[3].axvspan(start,end,alpha=.11 if online else .19,color='#eab260' if online else TEAL,
                          label=label if kind not in shown else None)
            spans.add((kind,start,end))
            shown.add(kind)
    marker(ax[3],'Co-observation');ax[3].set_yticks([])
    ax[3].set_xlabel('MuJoCo simulation time [s]')
    ax[3].set_xlim(*window)
    for c in (ax[0],ax[2],ax[3]):
        if c.get_legend_handles_labels()[0]:
            c.legend(loc='upper right',ncol=3,fontsize=7,frameon=False)
    evs=events_at(ev,window);event_lines(ax,evs)
    fig.subplots_adjust(top=.89,bottom=.09,hspace=.35,left=.16,right=.98)
    ev.save_figure(fig,key,title,{'recorded_visual_exposures':frames,'scores':selected,
        'decisions':dec,'segments':ev.segments,'event_markers':evs,'trace_window_simulation_s':window,
        'coobservation_assessment_summary':assessment},files)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root',type=Path,required=True)
    p.add_argument('--output',type=Path)
    p.add_argument('--select-only',action='store_true')
    p.add_argument('--plot-only',action='store_true')
    a=p.parse_args()
    root=a.root.resolve(strict=True)
    ev=Evidence(root,a.output.resolve() if a.output else root/'figures')
    if a.select_only:
        if ev.result and not ev.isolator.is_file():
            raise ValueError('Wait for the physical isolation receipt before freezing figure selection')
        item=root/'audit/contact_figure_selection.json'
        save_json(item,ev.select())
        return
    selection=read(root/'audit/contact_figure_selection.json',[])
    external=read(root/'supervision/external_views/external_render_receipt.json',[])
    plt.rcParams.update({'font.family':'DejaVu Sans','font.size':9,'text.color':INK,
        'axes.labelcolor':INK,'axes.spines.top':False,'axes.spines.right':False,'pdf.fonttype':42})
    ev.plot_all(selection,external)


if __name__=='__main__':
    main()
