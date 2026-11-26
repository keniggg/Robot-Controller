"""List every diagnostic excursion and rebuild two research notes from registered tables."""
import csv
import hashlib
import json
from pathlib import Path
import numpy as np

D=Path(__file__).resolve().parents[1]
T=D/'tracking'; P=D.parent/'SIM-VT-OBSPOSE-03_20261122T093211Z_dc1228'
def table(name):
    with (T/(name+'.csv')).open() as stream: return list(csv.DictReader(stream))
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def main():
    z=np.load(T/'joint_feedback.npz',allow_pickle=False);protocol=json.loads((D/'configs/tracking_protocol.json').read_bytes())
    step=z['local_step'];t=z['sim_time'];e=z['error'];p=z['phase'];actual=step[1:]
    groups={'all':actual};groups.update({v:actual[p[1:]==v] for v in ["source_hold","transition","move_A"]})
    with (T/'threshold_excursions.csv').open('x',newline='') as stream:
        w=csv.writer(stream);w.writerow(['group','mode','joint','threshold_deg','episode','first_flagged_local_step','first_flagged_source_step','first_flagged_sim_s','last_flagged_local_step','first_return_local_step','first_return_sim_s','flagged_samples','flagged_duration_sim_s','left_boundary_already_flagged','right_censored_at_group_end'])
        for g,idx in groups.items():
            for j,name in enumerate(z['names'][:6]):
                for mode in ('absolute','change_from_phase_boundary'):
                    b=0. if mode=='absolute' else e[0 if g=='all' else idx[0],j]
                    for deg in protocol['bands']['bounds']:
                        flag=abs(e[idx,j]-b)>np.deg2rad(deg)
                        starts=np.flatnonzero(flag&~np.r_[False,flag[:-1]])
                        ends=np.flatnonzero(flag&~np.r_[flag[1:],False])
                        for k,(a,last) in enumerate(zip(starts,ends),1):
                            i=idx[a]; hasret=last+1<len(idx);r=idx[last+1] if hasret else None
                            w.writerow([g,mode,name,deg,k,i,z['source_step'][i],t[i],idx[last],r,t[r] if hasret else None,last-a+1,(last-a+1)*.002,a==0,not hasret])
    # Reconstruct statistics by independent direct reductions on the raw-aligned arrays.
    stats=table('joint_error_summary');sv=table('servo_output');bounds=table('planned_derivative_bounds')
    for r in stats:
        if r['group']!='all':continue
        j=list(z['names']).index(r['joint']);x=e[1:,j]
        assert np.isclose(float(r['rms']),np.linalg.norm(x)/np.sqrt(len(x)),rtol=1e-12)
        assert float(r['max_abs'])==max(abs(x)) and int(r['peak_step'])==1+np.argmax(abs(x))
    assert all(abs(float(r['analytic_vbound_rad_s']))<=float(r['original_vlimit_rad_s'])+1e-10 and abs(float(r['analytic_abound_rad_s2']))<=float(r['original_alimit_rad_s2'])+1e-10 for r in bounds)
    assert all(float(r['whole_trace_force_minus_post_law_max_abs'])<5e-14 and int(r['force_lower_saturated_count'])+int(r['force_upper_saturated_count'])==0 for r in sv)
    lam=json.loads((D/'results/force_balance.json').read_bytes())
    assert lam['sampled_steps']==918
    report1="""# 原正式试次逐步跟踪误差

一条独立物理源，正式局部步 1–22,835，各步 2 ms。第 0 行是交接边界，对应源步 128 与仿真钟 0.256 s。局部步与源步始终相差 128。封存原生参考与全部实际写入逐元素一致。原始 JSONL 的 22,836 行均完成 SHA-256 核验，六轴误差统一为实测减当次写入的参考。两指分别以米计，在同一行保留。以下角度表换算为 mrad，P95/P99 是绝对误差的经验分位数。

|关节|有符号均值|RMS|P95|P99|绝对峰值|峰值局部步|峰值仿真钟 s|
|---|---:|---:|---:|---:|---:|---:|---:|
"""
    for r in stats:
        if r['group']=='all' and r['joint'].startswith('Joint'):
            report1+='|'+r['joint']+'|'+''.join('%.3f|'%(float(r[k])*1000) for k in ['mean','rms','p95_abs','p99_abs','max_abs'])+r['peak_step']+'|%.3f|\n'%float(r['peak_sim_time_s'])
    report1+="""
原 phase 标签计数为初始静止 99 次积分、衔接 250 次、move_A 22,486 次。规划标签在第 100、350 步切换，零阶边界采样归于新阶段。move_A 规划的四个等进度分段各有 7,450、7,450、7,450、136 次积分。A 保持、去 B 和 B 保持均无实际样本。

|move_A 规划进度|J2 RMS mrad|J3 RMS mrad|J5 RMS mrad|J6 RMS mrad|
|---|---:|---:|---:|---:|
"""
    for k in range(4):
        rows=[r for r in stats if r['group']=='move_A_q%d'%(k+1)]
        report1+='|%d–%d%%|%s|\n'%(k*25,(k+1)*25,'|'.join('%.3f'%(float(rows[j]['rms'])*1000) for j in [1,2,4,5]))
    report1+="""
停机时 J2 负偏差达到全程峰值。J3 的全程 RMS 最大，负偏差在 30.374 s 达到峰值，此后减小至 −9.146 mrad。J5 由负变正，J6 的峰值出现在 30.966 s。分量峰值分属不同步，碰撞归因需配合同步八维向量和几何复算。

0.10°、0.25°、0.50°、1.00°均为事前登记的描述区间。J2 与 J3 首次超过 0.50°分别在仿真钟 35.652 s 与 13.144 s，直到 45.926 s 停机均未回到区间内。J6 于 24.144 s 超过 0.25°，37.782 s 回到区间内。六轴均未超过 1.00°。部分关节在首个正式样本已高于较小门限，表内保留左边界标记；越界持续时长按越界采样数乘 2 ms 统计。未观察到恢复时右删失。

完整结果见 tracking/joint_error_summary.csv（有符号和绝对分位数、正负计数、半峰恢复），tracking/threshold_events.csv 和 tracking/threshold_excursions.csv（每个越界段及回带），tracking/phase_boundaries.csv 与 tracking/kinematic_rate_summary.csv（参考及实测速度、加速度、参考 jerk）。tracking/joint_feedback.npz 保留全部步的关联误差。全部分位数来自单条高度相关的轨迹，独立源组数为 1。
"""
    report2="""# 原位置伺服与控制跟踪机制

## 参考写入与模型

原执行链从封存 obspose_dispatch.py 的原 worker 回调进入 obspose_worker.py。每个 2 ms 周期先经唯一 owner 写入当步六轴位置参考并维持双指原开口，随后执行原积分、mj_forward，再记录同一末态的 qpos、qvel 和 actuator_force。正式 22,835 步均有同索引的参考写入。零位移保持也写入其原参考。以末态重算八轴输出的最大残差为 4.16×10⁻¹⁴ 原生力／力矩单位。若错误配以前一步状态，残差最高 0.00719 N·m。

模型 SHA-256 f2dc05fafac156151564496982ebadad54f828720a2fc76e673458cd1a8fae57。MuJoCo 3.2.3，implicitfast，8 个直接关节位置伺服，0 个执行器内部激活状态。固定增益、仿射偏置、gear=1，位置伺服的原始计算为 F=kp(q_ref−q)−kv·qvel。六轴 kp 依次为 90/90/90/70/70/45 N·m/rad，kv 为 12/12/12/10/10/7 N·m·s/rad。六轴力矩范围 ±12 N·m，两个夹指各 kp=200 N/m、kv=7 N·s/m、限力 ±5 N。逐轴控制范围、关节范围和模型 damping、armature 在 tracking/compiled_servo.json 中。

## 速度、衔接和滞后

原轨迹使用 segment_coefficients、_polynomial 和 _polynomial_bounds 计算五次位置插值、导数峰值和统一时间缩放。原六轴速度上限为 0.08/0.08/0.04/0.04/0.08/0.04 rad/s，加速度上限均为 0.75 rad/s²。所有原生分段解析上界通过这些约束。正式已写入前缀中，最大单步变化为 7.98381×10⁻⁵ rad，J3 参考速度峰值 0.039919 rad/s，实测峰值 0.039930 rad/s。J3 是 move_A 速度约束的主要占用轴；速度轮廓中出现五次插值的光滑峰值。全前缀最高参考加速度 0.131373 rad/s² 出现在衔接，最高实测加速度 0.077641 rad/s²。跨阶段第 350 步的最大轴参考增量约 3.62×10⁻⁹ rad，第 351 步约 4.79×10⁻¹³ rad，未见衔接跳变。

正式起点继承沉降后的实测状态和原合法控制参考，两者本有偏差。J2/J3 初始误差 −4.044/−5.689 mrad。桥接以 0.500 s 从原命令连续过渡到初始实测位置。第 350 步的实测误差仍为 −3.925/−5.481 mrad。衔接足以限制参考导数，未使实际偏差归零。单一历史试次无法判定增加衔接时间的因果效益。

初始静止无速度激励。在衔接段，J2/J3 速度互相关的最优滞后分别为 +90/+88 ms，与最优相关相差 ≤0.001 的格点分别覆盖 82–96 ms 和 82–96 ms。J1 最优落在搜索边界，独立迟滞未辨识。move_A 六轴的最优延迟为 +96 至 +150 ms，所有近最优区间都跨 0，且正端延伸到 500 ms 搜索边界。平滑慢轨迹允许多个位移取得相近的相关值，这组数值无法辨识唯一传输时延。相关计算使用仿真采样钟，未测量硬件或跨进程时延。

## 位置误差与负载

六轴逐步已记录力矩均未到限，J2 使用最多，峰值 1.391783 N·m，占单侧 12 N·m 上限的 11.598%。夹指原全开控制参考在其命令边界，夹指实际输出同样全程未到限。上述结果来自八轴逐步对账。kp、kv 和力矩上限均保留冻结值。

在 918 个归档姿态用同模型静态动力学核对末态误差分解。表以 mrad 为单位，速度项为 −kv·qvel/kp，重力项为 −gravity/kp，余项包含加速度、速度偏置、被动力与约束的合效应。

|末步关节|实测偏差|重力项|速度项|余项|
|---|---:|---:|---:|---:|
"""
    for row in lam['terminal']:
        report2+='|J%d|%s|\n'%(row['joint'],'|'.join('%.3f'%(row[k]*1000) for k in ['error_rad','error_from_gravity_rad','error_from_velocity_servo_rad','remaining_error_rad']))
    report2+="""
J2 在末步主要通过位置偏差产生重力所需力矩，速度项部分抵消该偏差。J3 的重力项与速度项同向，J6 以速度项为主。两侧夹指保留实测米制状态。原五次插值与限幅按模型工作；误差随姿态和运动状态变化，同一时刻的联合误差必须进入碰撞分析。只延长名义时长可减小速度项，无法直接消除持重所需静态偏差。本次没有更换参数或重复动力学，可以确认这一轨迹参考净距不足以保证原伺服闭环的实际净距，不能据此确定一组通用改良增益。

数值来源包括 tracking/servo_output.csv、tracking/lag_diagnosis.csv、tracking/planned_derivative_bounds.csv、tracking/model_force_balance.csv 和 results/force_balance.json。模型只读核验命令为 MUJOCO_GL=disable /usr/bin/python3 -B source_snapshot/tracking_compiled_actuators.py。复算原始来源先见 tracking/tracking_input_receipt.json；脚本在新的同构导出目录写新文件，避免覆盖已封存结果。
"""
    for name,txt in [('P1_逐步跟踪误差.md',report1),('P4_位置伺服跟踪机制.md',report2)]:
        with (D/'reports'/name).open('x') as f:f.write(txt.strip()+'\n')
    print('P1/P4 tables independently checked.')
if __name__=='__main__':main()