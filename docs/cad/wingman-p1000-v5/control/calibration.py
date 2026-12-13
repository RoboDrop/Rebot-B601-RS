"""Offline water weighing worksheet. No hardware control or pipette defaults.
Usage: python calibration.py input.csv output.csv
Use independent net weighings. Supply your measured mg-to-uL conversion
(including evaporation corrections before entry) for each row.
"""
import csv,sys,math,statistics
from collections import defaultdict
def report(rows):
    groups=defaultdict(list)
    for r in rows:
        tag=r['method'].strip()
        target,rate,net,z=[float(r[k]) for k in ('target_uL','rate_uL_s','net_mg','uL_per_mg')]
        if not tag or not all(math.isfinite(x) and x>0 for x in (target,rate,net,z)) or not 10<=target<=1000:
            raise ValueError('invalid or missing measurement')
        groups[tag,rate,target].append(net*z)
    if not groups:raise ValueError('no data')
    for (tag,rate,target),q in sorted(groups.items()):
        n=len(q);mean=statistics.mean(q)
        std=statistics.stdev(q) if n>1 else None
        yield [tag,rate,target,n,mean,mean-target,100*(mean/target-1),
               std if std is not None else '',100*std/mean if std is not None else '',
               'experimental' if target<100 else 'within donor range',
               'insufficient repeats' if n<10 else 'review independently']
if __name__=='__main__':
    with open(sys.argv[1],newline='') as f:data=list(report(csv.DictReader(f)))
    with open(sys.argv[2],'x',newline='') as f:
        w=csv.writer(f);w.writerow('method rate_uL_s target_uL n mean_uL bias_uL bias_pct sd_uL cv_pct range review'.split());w.writerows(data)
