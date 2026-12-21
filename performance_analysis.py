"""Analyze logged virtual thermal-controller experiments. Run in the project folder."""
import argparse
import csv
import math
import statistics as st
from pathlib import Path

REQUIRED = ('time','sp','pv','model','raw','heater','cooler','bias','alarm','trip','ntc_ok')


def read_rows(path):
    sessions, current = [], []
    with path.open(newline='', encoding='utf-8-sig') as f:
        for r in csv.DictReader(f):
            try:
                d = {k: float(r[k]) for k in REQUIRED}
                if not all(math.isfinite(v) for v in d.values()): continue
                for k in ('max_exec_us','jitter_us','overruns','no_delay','interval_us'):
                    try:
                        v = float(r[k]); d[k] = v if math.isfinite(v) else None
                    except (KeyError, ValueError, TypeError): d[k] = None
            except (KeyError, ValueError, TypeError): continue
            if current and d['time'] < current[-1]['time']:
                sessions.append(current); current = []
            if current and d['time'] == current[-1]['time']: continue
            current.append(d)
    if current: sessions.append(current)
    return sessions


def clean(d):
    return abs(d['bias']) < 0.15 and d['alarm'] == 0 and d['trip'] == 0 and d['ntc_ok'] == 1


def crossing(t, y, level):
    if y[0] >= level: return t[0]
    for i in range(1, len(t)):
        if y[i-1] < level <= y[i]:
            return t[i-1]+(t[i]-t[i-1])*(level-y[i-1])/(y[i]-y[i-1])
    return None


def trap(t, y):
    return sum((b-a)*(u+v)/2 for a,b,u,v in zip(t,t[1:],y,y[1:]))


def analyze_steps(rows, session):
    # Detect large single-sample SP changes. Gradual knob movement is not a step.
    edges = [i for i in range(1,len(rows)) if abs(rows[i]['sp']-rows[i-1]['sp']) >= 2]
    results, plots = [], []
    for n,i in enumerate(edges):
        t0 = rows[i]['time']; sp0 = rows[i-1]['sp']; target = rows[i]['sp']
        end = edges[n+1] if n+1 < len(edges) else len(rows)
        # Exclude any subsequent meaningful SP changes, even if smaller than 2 C.
        for j in range(i+1,end):
            if abs(rows[j]['sp']-target)>0.20:
                end=j; break
        pre = [d for d in rows[:i] if t0-5 <= d['time'] < t0]
        seg = rows[i:end]
        if len(pre)<15 or len(seg)<2: continue
        if pre[-1]['time']-pre[0]['time']<3.0: continue
        if any(not clean(d) or abs(d['sp']-sp0)>0.20 for d in pre): continue
        if any(not clean(d) for d in seg): continue
        if any(b['time']-a['time']>0.5 for a,b in zip(pre+seg,(pre+seg)[1:])): continue
        initial = st.mean(d['model'] for d in pre)
        if abs(initial-sp0)>0.3 or st.stdev(d['model'] for d in pre)>0.15: continue
        delta = target-initial
        if abs(delta)<2: continue
        direction = 1 if delta>0 else -1
        t = [d['time']-t0 for d in seg]
        if t[-1]<15: continue
        y = [d['model'] for d in seg]
        p = [direction*(v-initial) for v in y]
        t10 = crossing(t,p,0.1*abs(delta)); t90 = crossing(t,p,0.9*abs(delta))
        band = 0.02*abs(target-sp0)
        outside = [j for j,v in enumerate(y) if abs(v-target)>band]
        first_inside = outside[-1]+1 if outside else 0
        settled = first_inside<len(t) and t[-1]-t[first_inside]>=10
        final = [d for d in seg if d['time']>=seg[-1]['time']-10]
        e = [d['sp']-d['pv'] for d in seg]
        row = dict(session=session, step_time_s=t0, initial_sp_C=sp0, target_sp_C=target,
                   duration_s=t[-1], rise_or_fall_time_s=None if t10 is None or t90 is None else t90-t10,
                   settling_time_s=t[first_inside] if settled else None,
                   overshoot_pct=max(0,max(direction*(v-target) for v in y))/abs(delta)*100,
                   final_10s_mean_error_C=st.mean(d['sp']-d['pv'] for d in final),
                   steady_state_error_C=st.mean(d['sp']-d['pv'] for d in final) if settled else None,
                   IAE_C_s=trap(t,[abs(v) for v in e]), ISE_C2_s=trap(t,[v*v for v in e]),
                   ITAE_C_s2=trap(t,[a*abs(b) for a,b in zip(t,e)]),
                   mean_abs_error_C=trap(t,[abs(v) for v in e])/t[-1])
        results.append(row); plots.append((row,t,seg,band))
    return results, plots


def noise_metrics(sessions):
    # Stable, fault-free 10-second windows, non-overlapping.
    raw, filtered = [], []
    for rows in sessions:
        start=0
        while start<len(rows):
            end=start+1
            while end<len(rows) and rows[end]['time']-rows[start]['time']<10: end+=1
            block=rows[start:end]; start=end
            if len(block)<35 or block[-1]['time']-block[0]['time']<9: continue
            if any(not clean(d) for d in block): continue
            if max(d['sp'] for d in block)-min(d['sp'] for d in block)>0.2: continue
            if any(abs(d['model']-d['sp'])>0.3 for d in block): continue
            if max(d['model'] for d in block)-min(d['model'] for d in block)>0.2: continue
            if any(b['time']-a['time']>0.5 for a,b in zip(block,block[1:])): continue
            raw.extend(d['raw']-d['model'] for d in block)
            filtered.extend(d['pv']-d['model'] for d in block)
    if len(raw)<2: return {}
    a,b=st.stdev(raw),st.stdev(filtered)
    return {'steady_samples':len(raw),'raw_residual_sd_C':a,'filtered_residual_sd_C':b,
            'sd_reduction_pct':100*(1-b/a) if a>0 else None}


def fault_metrics(path):
    if not path.exists(): return [], 0
    latencies=[]; pending=False; missed=0
    with path.open(newline='',encoding='utf-8-sig') as f:
        for d in csv.DictReader(f):
            event=d.get('event')
            if event=='INJECTION_START': pending=True
            elif event=='FIRST_SIGNAL':
                try: latencies.append(float(d['latency_s'])); pending=False
                except (KeyError,ValueError,TypeError): pass
            elif event=='INJECTION_END':
                missed+=int(pending); pending=False
            elif event=='SIMULATOR_RESTART': pending=False
    return latencies,missed


def fmt(v):
    return 'N/A' if v is None else f'{v:.4f}' if isinstance(v,float) else str(v)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('csv',nargs='?',type=Path,help='spc_process CSV (default: newest valid file)')
    args=parser.parse_args()
    folder=Path(__file__).resolve().parent
    candidates=[args.csv] if args.csv else sorted(folder.glob('spc_process_*.csv'),key=lambda p:p.stat().st_mtime,reverse=True)
    for path in candidates:
        sessions=read_rows(path)
        if sessions: break
    else: raise SystemExit('No valid SPC process CSV found. Record a test first.')
    results,plots=[],[]
    for k,rows in enumerate(sessions,1):
        a,b=analyze_steps(rows,k); results+=a; plots+=b
    print('\nSource:',path.name)
    print('Valid step experiments:',len(results))
    for r in results:
        print('\nSTEP',r['initial_sp_C'],'->',r['target_sp_C'],'C')
        for k,v in r.items(): print(f'  {k}: {fmt(v)}')
    if not results: print('No qualifying clean, stable, abrupt setpoint steps. Record the step experiment as instructed.')
    summary=noise_metrics(sessions)
    rows=[d for s in sessions for d in s]
    for k in ('max_exec_us','jitter_us','overruns','no_delay'):
        v=[d[k] for d in rows if d[k] is not None]
        if v: summary['observed_max_'+k]=max(v)
    periods=[d['interval_us'] for d in rows if d['interval_us'] and d['interval_us']>0]
    if periods: summary['median_sample_frequency_Hz']=1e6/st.median(periods)
    eventpath=path.with_name(path.name.replace('spc_process_','spc_events_',1))
    lat,missed=fault_metrics(eventpath)
    summary['recorded_fault_detections']=len(lat)
    summary['completed_injections_without_signal']=missed if eventpath.exists() else None
    summary['median_detection_latency_s']=st.median(lat) if lat else None
    summary['max_detection_latency_s']=max(lat) if lat else None
    print('\nSIGNAL, TIMING AND SPC SUMMARY')
    for k,v in summary.items(): print(f'  {k}: {fmt(v)}')
    suffix=path.stem.removeprefix('spc_process_')
    if results:
        out=folder/f'performance_steps_{suffix}.csv'
        with out.open('w',newline='',encoding='utf-8') as f:
            w=csv.DictWriter(f,fieldnames=list(results[0]));w.writeheader();w.writerows(results)
        print('\nSaved:',out.name)
    out=folder/f'performance_summary_{suffix}.csv'
    with out.open('w',newline='',encoding='utf-8') as f:
        w=csv.writer(f);w.writerow(['metric','value']);w.writerows(summary.items())
    print('Saved:',out.name)
    if plots:
        import matplotlib.pyplot as plt
        for idx,(r,t,seg,band) in enumerate(plots,1):
            fig,ax=plt.subplots(figsize=(10,5))
            ax.plot(t,[d['sp'] for d in seg],label='Setpoint',ls='--')
            ax.plot(t,[d['model'] for d in seg],label='True temperature')
            ax.plot(t,[d['pv'] for d in seg],label='Filtered PV',alpha=.7)
            target=r['target_sp_C'];ax.axhspan(target-band,target+band,alpha=.12,label='2% settling band')
            ax.set(xlabel='Time after step (s)',ylabel='Temperature (C)',title=f'Step {r["initial_sp_C"]:.2f} to {target:.2f} C')
            ax.legend();ax.grid(alpha=.25);fig.tight_layout()
            img=folder/f'performance_step_{suffix}_{idx}.png';fig.savefig(img,dpi=160);plt.close(fig)
            print('Saved:',img.name)
    print('\nN/A means not established from this recording, not zero. Metrics use simulated time.')


if __name__=='__main__': main()
