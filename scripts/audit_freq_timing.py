"""Audit MCAP source timestamps and observation time, using the original analysis windows."""
import csv
import re
import struct
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
from mcap.reader import make_reader

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / 'deliverables/C6/analysis'
OBS = '/humanoid_mpc_observation'
TOPICS = {OBS:'obs','/targetTorque':'torque','/targetPos':'pos','/wbc_solve_time_ms':'wbc',
          '/mpc_solve_time_ms':'mpc','/controlInput':'ctrl','/sim_time':'sim'}


def audit(folder):
    params = dict(x.split('=',1) for x in (folder/'params.txt').read_text().splitlines() if '=' in x)
    with (folder/'analysis/metrics.csv').open() as f:
        metrics = {k:v for group,k,v in csv.reader(f) if group in ('base_tracking','status')}
    log = (folder/'launch.log').read_text(errors='replace')
    rates = re.findall(r'WBC loop rate = ([0-9.]+) Hz',log)
    _,_,cfg,cond,rep = folder.name.split('_')
    row = dict(run=folder.name,cfg=cfg,cond=cond,rep=rep,status=metrics['status'].split('(')[0],
               hz=params['wbc_hz'],mpc_set_hz=params['mpc_hz'],dirty=params['git_dirty'],commit=params['git_commit'][:8],
               launch_hz=rates[0] if rates else '',priority_warnings=log.count('Failed to set threads priority'))
    losses = re.findall(r'messages lost on the transport layer: (\d+)', (folder/'bag_record.log').read_text())
    row['transport_loss_all_topics'] = int(losses[-1]) if losses else ''
    samples = {v:[] for v in TOPICS.values()}
    first = None
    for file in sorted((folder/'bag').glob('*.mcap')):
        with file.open('rb') as f:
            reader = make_reader(f)
            for schema,c,m in reader.iter_messages(topics=[*TOPICS,'/ground_truth/state']):
                if c.topic=='/ground_truth/state':
                    if first is None:
                        first=m.log_time
                    continue
                value=None
                if c.topic in (OBS,'/mpc_solve_time_ms'):
                    if not samples[TOPICS[c.topic]]:
                        assert (b'float64time' if c.topic==OBS else b'float64data') in b''.join(schema.data.split()) and m.data[:2]==b'\x00\x01'
                    value=struct.unpack_from('<d',m.data,4)[0]
                samples[TOPICS[c.topic]].append((m.log_time,m.publish_time,value))
    lo,hi=[first+round(float(metrics[f'window_{k}_s'])*1e9) for k in ('start','end')]
    row['window_s']=(hi-lo)*1e-9
    for key,seq in samples.items():
        selected=[s for s in seq if lo<=s[0]<=hi]
        row[key+'_n']=len(selected)
        if len(selected)<2:
            continue
        pub=np.array([s[1] for s in selected],dtype=np.int64)
        assert pub.min()>0
        row[key+'_reordered']=int((np.diff(pub)<=0).sum())
        delta=np.diff(np.sort(pub))/1e6
        if key=='mpc':
            # Publisher immediately follows endTimer. Subtraction leaves variable publication delay.
            durations=np.array([s[2] for s in selected])[np.argsort(pub)]
            estimated=delta-np.diff(durations)
            row['mpc_start_est_mean_ms']=float(estimated.mean())
            row['mpc_start_est_p99_ms']=float(np.percentile(estimated,99))
            row['mpc_start_est_nonpositive']=int((estimated<=0).sum())
        if key=='obs':
            obs=np.array([s[2] for s in selected])[np.argsort(pub)]
            row['obs_span_error_ms']=float((obs[-1]-obs[0])*1000-delta.sum())
            delta=np.diff(obs)*1000
        row[key+'_nonpositive']=int((delta<=0).sum())
        for k,v in zip(('mean','p50','p95','p99','max','sd'),(delta.mean(),*np.percentile(delta,[50,95,99]),delta.max(),delta.std())):
            row[key+'_'+k+'_ms']=round(float(v),6)
        row[key+'_hz']=round(float(1000/delta.mean()),4)
        if key in ('obs','torque','pos','wbc'):
            row[key+'_gt1p5T_pct']=round(float(100*np.mean(delta>1500/float(row['hz']))),5)
    return row


def report(rows):
    from statistics import mean
    assert len(rows)==118 and all(float(r['launch_hz'])==float(r['hz']) for r in rows)
    assert all(r['priority_warnings']==6 for r in rows)
    main=[r for r in rows if r['cfg'] in ('M1','M2','M4','B','W1','W2','W4') and int(r['rep'])<=3]
    assert len(main)==63
    lines=['# 调频试验时序核验', '',
           '按逐次 metrics.csv 的起止秒数加首条真值消息的 log_time 取窗。obs 用观测消息内的累计时间差，其余话题用 MCAP publish_time 差。频率为间隔均值的倒数。标准差按窗内全部间隔计算。各次等权，失效只保留在分母。', '',
           '| 组 | 工况 | 有效 | 设定规划/执行 Hz | 执行间隔均值/P99/标准差 ms | 力矩间隔均值/P99 ms | 力矩发布 Hz | 规划结果发布 Hz | 估算规划启动间隔均值/P99 ms |',
           '|'+ '---|'*9]
    for cfg in ('M1','M2','B','M4','W1','W2','W4'):
        for cond in 'ABC':
            trials=[r for r in main if r['cfg']==cfg and r['cond']==cond and r['status']=='VALID']
            def avg(key):
                return mean(float(r[key]) for r in trials)
            assert all(r['obs_nonpositive']==r['torque_nonpositive']==0 for r in trials)
            lines.append(f"| {cfg} | {cond} | {len(trials)}/3 | {trials[0]['mpc_set_hz']}/{trials[0]['hz']} | "
                         f"{avg('obs_mean_ms'):.4f}/{avg('obs_p99_ms'):.4f}/{avg('obs_sd_ms'):.4f} | "
                         f"{avg('torque_mean_ms'):.4f}/{avg('torque_p99_ms'):.4f} | {avg('torque_hz'):.2f} | "
                         f"{avg('mpc_hz'):.2f} | {avg('mpc_start_est_mean_ms'):.4f}/{avg('mpc_start_est_p99_ms'):.4f} |")
    lines += ['', '## 数据口径与复核路径','',
              '- 118份 launch.log 的执行频率与 params.txt 一致，每份有6条优先级设置失败告警。安装配置 task_.info 的 SQP 参数为 nThreads=6、threadPriority=50。告警未逐条标注线程，不能从条数反推线程身份、绑核和实际调度策略。',
              '- CheatControllerNode.cpp 的相邻循环启动时间差传给 update。humanoidController.cpp 累加至 /humanoid_mpc_observation.time。若漏记观测或提前返回，间隔可能跨周期。obs_span_error_ms 是观测累计跨度减该话题发布跨度。',
              '- torque、pos、wbc、mpc、ctrl、sim 分别对应 /targetTorque、/targetPos、/wbc_solve_time_ms、/mpc_solve_time_ms、/controlInput、/sim_time。mpc_start_est 用求解耗时消息发布时间减本次耗时后求差，保留计时结束至发布之间的可变开销。',
              '- transport_loss_all_topics 为 bag_record.log 全程全话题传输丢失数，不能分派给某个话题或稳态窗。gt1p5T_pct 表示超过1.5倍名义周期的间隔占比，不等于超预算率。dirty 为运行时记录的 Git 状态条目数，非零时无法仅凭提交号还原工作树。',
              '- humanoid_sim.py 在物理步用缓存目标计算PD与前馈，未记录每条消息的采用时刻。没有完整 update 首尾配对、调度跟踪或硬件反馈回执。主矩阵外的延迟、保持和消融试次只列在逐次CSV中。']
    (OUT/'freq_timing.md').write_text('\n'.join(lines)+'\n')


if __name__=='__main__':
    with ProcessPoolExecutor(6) as pool:
        rows=list(pool.map(audit,sorted((ROOT/'experiments').glob('sim_freq_*'))))
    with (OUT/'freq_timing.csv').open('w') as f:
        w=csv.DictWriter(f,fieldnames=list(dict.fromkeys(k for r in rows for k in r)),lineterminator='\n')
        w.writeheader()
        w.writerows(rows)
    print(len(rows))

    report(rows)
