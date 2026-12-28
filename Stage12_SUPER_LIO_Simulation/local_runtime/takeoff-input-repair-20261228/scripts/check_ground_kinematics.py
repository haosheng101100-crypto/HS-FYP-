#!/usr/bin/env python3
"""Check recorded native liftoff for position-clamped hidden upward travel."""
import argparse
import csv
import json
import statistics


def liftoff_consistency(rows):
    if len(rows)<2:raise ValueError('not enough native tap samples')
    ground=statistics.median(-float(r['pd']) for r in rows[:min(100,len(rows))])
    hidden=0.;clamped=0;release=None;previous=None
    for r in rows:
        t=float(r.get('t_sim_us') or r['t_us'])/1e6
        z=-float(r['pd']);up=-float(r['vd'])
        if z>ground+.002:
            release=dict(time_s=t,height_m=z,up_speed_mps=up);break
        if previous is not None:
            dt=t-previous
            if dt<0 or dt>.02:raise ValueError('discontinuous source data before first liftoff')
            if abs(z-ground)<=.0001 and up>.1:
                hidden+=up*dt;clamped+=1
        previous=t
    if release is None:raise ValueError('no liftoff in recorded samples')
    return dict(ground_m=ground,hidden_upward_travel_m=hidden,clamped_rising_samples=clamped,
                first_release=release,limit_m=.005,ok=hidden<=.005)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--tap-csv',required=True)
    parser.add_argument('--output')
    args=parser.parse_args()
    with open(args.tap_csv) as stream:result=liftoff_consistency(list(csv.DictReader(stream)))
    text=json.dumps(result,indent=2)+'\n'
    if args.output:
        with open(args.output,'w') as stream:stream.write(text)
    print(text,end='');return 0 if result['ok'] else 1


if __name__=='__main__':raise SystemExit(main())
