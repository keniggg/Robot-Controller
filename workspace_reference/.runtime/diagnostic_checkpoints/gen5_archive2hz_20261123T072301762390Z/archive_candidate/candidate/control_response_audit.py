"""Analyze already recorded motion, never open a device or contact ROS."""
import csv,hashlib,json,sys
from pathlib import Path
import numpy as np
import rosbag
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

out=Path(sys.argv[1]);out.mkdir()
m=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance')
prefix='gen5_plane20_wide_continuation_20261123T051849612595Z'
paths=[m/(prefix+s) for s in ('_stage20_s02_j4','_stage20_s03_j6','_stage20_s04_j6')]
station=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/ros_log/full_latest_gen36_parameter_review_restart_20261123t030010160356z/fixed_board_passive_20261123T052037221138Z')
read=lambda p:json.loads(p.read_bytes())
sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
events=[json.loads(line) for line in (paths[1]/'events.jsonl').read_text().splitlines()]
cmd=next(e for e in events if e['event']=='command')
t0=cmd['command_stamp_ns'];records=[];sourcehash={}
for folder in paths+[station]:
    bag=folder/('station.bag' if folder==station else 'evidence.bag');sourcehash[str(bag)]=sha(bag)
    with rosbag.Bag(str(bag)) as stream:
        for topic,msg,receipt in stream.read_messages(topics=['/alicia_d/accepted_joint_states','/alicia_d/sdk_command']):
            if not all('Joint'+str(i) in msg.name for i in range(1,7)):continue
            row={'source':str(folder),'topic':topic,'stamp_ns':msg.header.stamp.to_nsec(),'receipt_ns':receipt.to_nsec()}
            row['t_sec']=(row['stamp_ns']-t0)/1e9
            row.update({'J'+str(i)+'_deg':float(np.degrees(msg.position[msg.name.index('Joint'+str(i))])) for i in range(1,7)})
            records.append(row)
with (out/'joint_and_sdk_samples.csv').open('x') as f:
    writer=csv.DictWriter(f,fieldnames=list(records[0]));writer.writeheader();writer.writerows(records)
fig,axes=plt.subplots(2,1,figsize=(10,6),sharex=True)
for axis,j in zip(axes,[4,6]):
    for topic,label,color in [('/alicia_d/accepted_joint_states','Measured','#14639c'),('/alicia_d/sdk_command','Committed SDK','#b85c12')]:
        for folder in paths+[station]:
            rows=sorted([r for r in records if r['topic']==topic and r['source']==str(folder)],key=lambda r:r['stamp_ns'])
            if not rows:continue
            axis.plot([r['t_sec'] for r in rows],[r[f'J{j}_deg'] for r in rows],'.-',markersize=2,lw=.8,color=color,label=label if folder==paths[0] else None)
    axis.axvline(0,color='black',lw=.7);axis.set_ylabel(f'J{j} (deg)');axis.grid(alpha=.2);axis.legend()
axes[-1].set_xlabel('Seconds from J6 command; separate recordings are not connected')
fig.suptitle('Constant J4 SDK target, delayed measured J4 settling after J6 movement')
fig.tight_layout();fig.savefig(out/'joint_response.png',dpi=160);plt.close(fig)
sdk=[r for r in records if r['topic']=='/alicia_d/sdk_command' and r['stamp_ns']>=t0]
post=read(next(paths[1].glob('*_post_hold_geometry.json')))
late=read(paths[2]/'baseline_geometry.json');ss=read(station/'station_summary.json')
angle=lambda R:float(np.degrees(np.arccos(np.clip((np.trace(R)-1)/2,-1,1))))
P0=np.asarray(post['T_camera_board']);C0=np.asarray(post['T_base_tool'])@post['T_tool_camera']
rgb=[];fk=[]
for r in read(station/'station_frames.json'):
    rgb.append(angle((P0@np.linalg.inv(r['T_camera_board']))[:3,:3]))
    fk.append(angle(np.linalg.solve(C0,r['T_base_camera'])[:3,:3]))
result={'scope':'Recorded step response only; no PID settings changed, no new motion','sources_sha256':sourcehash,'J6_command_stamp_ns':t0,'J4_unique_committed_SDK_deg_after_J6_command':sorted(set(r['J4_deg'] for r in sdk)),'J4_post_hold_deg':float(np.degrees(post['accepted_positions_rad'][3])),'J4_next_baseline_deg':float(np.degrees(late['accepted_positions_rad'][3])),'J4_final_station_deg':ss['representative_joint_deg'][3],'post_to_final_RGB_rotation_deg':{'median':float(np.median(rgb)),'p95':float(np.percentile(rgb,95))},'post_to_final_FK_rotation_deg':{'median':float(np.median(fk)),'p95':float(np.percentile(fk,95))},'window_stationary_observations_do_not_prove_no_later_drift':True,'firmware_PID_values_read':False,'firmware_PID_interface_verified':False,'mechanical_flex_cause_proven':False}
(out/'response_summary.json').write_text(json.dumps(result,indent=2))
print(json.dumps(result),flush=True)
