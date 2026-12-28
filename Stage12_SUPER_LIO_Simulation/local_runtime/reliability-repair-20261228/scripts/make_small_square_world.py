"""Fixed compact regression scene; original dense-map geometry is not modified."""
import argparse
import copy
from pathlib import Path

import yaml

from make_validation_worlds import avoidance_geometry,render_world


def build_small_square(template):
    world=copy.deepcopy(template)
    centers=[(3,0),(6,3),(3,6),(0,3),(3,3),
             (-2,-2),(-2,1),(-2,4),(-2,7),(1,-2),(4,-2),(7,-2),
             (8,1),(8,4),(8,7),(1,8),(4,8),(7,8)]
    world['pillars']=[]
    for (x,y),profile in zip(centers,template['pillars']):
        pillar=copy.deepcopy(profile);pillar['x']=float(x);pillar['y']=float(y)
        world['pillars'].append(pillar)
    world['arena']['walls']={'x':[-3.5,9.5],'y':[-3.5,9.5]}
    world['mission']={'takeoff_alt':2.,'hold_s':0.,'laps':1,'shape':'rectangle',
                      'corners':[[6.,0.,2.],[6.,6.,2.],[0.,6.,2.],[0.,0.,2.]]}
    world['v2']={'mode':'fixed-small-square-regression','cols':6,'pitch':3.,
                 'eligible_cells':len(centers),'physical_profiles':'unchanged first18 original dense pillars',
                 'nominal_side_m':6.,'predeclared':True}
    return world


def main():
    root=Path(__file__).resolve().parents[1]
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,default=root/'sim/worlds/small_square18.yaml')
    args=parser.parse_args()
    template=yaml.safe_load((root/'sim/worlds/forest_hex20_dense.yaml').read_text())
    world=build_small_square(template)
    check=avoidance_geometry(world,dense_clearance=.35)
    if not check['route_connected'] or check['local_disconnected_legs']:
        raise RuntimeError('small-square geometry is not feasible: '+str(check))
    args.output.write_text(render_world(world))
    print(str(args.output));print(check)


if __name__=='__main__':main()
