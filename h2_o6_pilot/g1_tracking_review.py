"""Offline evidence only. Do not infer motor response from DDS matches."""
import csv,sys,statistics as stat
from pathlib import Path

def review(local,remote):
    with Path(local).open() as f: rows=list(csv.DictReader(f))
    with Path(remote).open() as f: observed=list(csv.DictReader(f))
    if not rows or not any(int(r['writes']) for r in rows):
        raise ValueError('requires execution trace')
    packets={}
    for r in observed:
        packets.setdefault(r['crc'],[]).append(r)
    def seen(x):
        return any(abs(int(y['tick'])-int(x['tick']))<30 and y['machine']=='5'
                   and y['pr']=='0' and y['enabled']=='29' for y in packets.get(x['cmd_crc'],[]))
    count=[sum(r[f'motor_mode_{i}']=='1' for i in range(29)) for r in rows]
    faults=sum(any(int(r[f'motor_flags_{i}']) for i in range(29)) for r in rows)
    print('samples',len(rows),'mode counts',sorted(set(count)),'flags rows',faults,
          'first all 1',next((r['t_s'] for n,r in zip(count,rows) if n==29),None))
    print('Orin rows',len(observed),'matched CRC/tick',sum(map(seen,rows)))
    full=[r for r in rows if float(r['weight'])>=.999 and float(r['t_s'])>=1.1]
    if len(full)<30:
        print('insufficient full-weight samples')
        return False
    print('joint,ff_plus_pd_Nm,tau_est_Nm,mean_abs_error_Nm,range_deg')
    for i in range(15,29):
        cmd=[float(r[f'ff_{i}'])+float(r[f'pd_est_{i}']) for r in full]
        tau=[float(r[f'tau_est_{i}']) for r in full]
        q=[float(r[f'q_rad_{i}']) for r in rows]
        print('%d,%.4f,%.4f,%.4f,%.4f'%(i,stat.mean(cmd),stat.mean(tau),
              stat.mean(abs(c-t) for c,t in zip(cmd,tau)),(max(q)-min(q))*57.29578))
    return not faults and all(seen(r) and all(r[f'motor_mode_{i}']=='1' for i in range(29)) for r in full)
if __name__=='__main__':
    print('full window receipt and mode evidence complete:',review(*sys.argv[1:]))
