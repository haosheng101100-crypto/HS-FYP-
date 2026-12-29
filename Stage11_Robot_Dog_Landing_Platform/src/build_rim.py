"""Integrate the eight gusseted rim parts, joints, side-loaded nuts and hardware."""
from pathlib import Path
import json,math,hashlib,sys
import cadquery as cq
import numpy as np
sys.stdout.reconfigure(encoding='utf8')
R=Path(__file__).resolve().parents[1];P=R/'generated';P.mkdir(exist_ok=True)
V=cq.Vector

def rectwire(w,z):return cq.Workplane('XY',origin=(0,0,z)).rect(w,w).val()
def loft(vals):return cq.Solid.makeLoft([rectwire(w,z) for w,z in vals],True)
rim=cq.Solid.extrudeLinear(rectwire(500,0),[rectwire(440,0)],V(0,0,4))
rim=rim.fuse(loft([(446,4),(566,64)]).cut(loft([(440,3.9),(560.2,64.1)])))
rim=rim.fuse(cq.Solid.extrudeLinear(rectwire(570,64),[rectwire(560,64)],V(0,0,4))).clean()
assert rim.isValid() and len(rim.Solids())==1
mount_coords=[(x,y) for y in [60,540] for x in [80,160,200,240,360,400,440,520]]
mount_coords += [(x,y) for x in [60,540] for y in [80,160,200,240,360,400,440,520]]
meta=json.loads((R/'data/plate_geometry.json').read_text(encoding='utf8'))
assert len(set(mount_coords))==32 and set(mount_coords).issubset({(h['x'],h['y']) for h in meta['slots']})
spec={'mounts':mount_coords}
def sector(a,b):
    pts=[(0,0),(1500*math.cos(math.radians(a)),1500*math.sin(math.radians(a))),
         (1500*math.cos(math.radians(b)),1500*math.sin(math.radians(b)))]
    return cq.Workplane('XY',origin=(0,0,-1)).polyline(pts).close().extrude(90).val()
parts=[rim.intersect(sector(i*45,(i+1)*45)).clean() for i in range(8)]

def rot(s,a):return s.rotate((0,0,0),(0,0,1),a)
def box(a0,a1,b0,b1,z0,z1):return cq.Solid.makeBox(a1-a0,b1-b0,z1-z0,V(a0,b0,z0))
def profile(a0,a1,pts):return cq.Workplane('YZ',origin=(a0,0,0)).polyline(pts).close().extrude(a1-a0).val()
def cylz(r,z0,z1):return cq.Solid.makeCylinder(r,z1-z0,V(0,0,z0))
def cyla(r,a0,a1,b,z):return cq.Solid.makeCylinder(r,a1-a0,V(a0,b,z),V(1,0,0))
def hexz(af,z0,z1):return cq.Workplane('XY',origin=(0,0,z0)).polygon(6,af/math.cos(math.pi/6)).extrude(z1-z0).val()
def hexa(af,a0,a1,b,z):return cq.Workplane('YZ',origin=(a0,b,z)).polygon(6,af/math.cos(math.pi/6)).extrude(a1-a0).val()
def valid(s,label):assert s.isValid() and len(s.Solids())==1,(label,len(s.Solids()))

# Make a0.30mm assembly gap at all eight mating end planes.
for j in range(8):
    alpha=j*45-90
    gap=rot(box(-.15,.15,0,600,-1,90),alpha)
    for idx in [(j-1)%8,j]:parts[idx]=parts[idx].cut(gap).clean()
# Three underside webs per half-side; positions avoid the nut-loading channels.
rib_counts=[0]*8
for angle in [0,90,180,270]:
    for t in [-200,-120,-50,50,120,200]:
        rr=cq.Workplane('XZ',origin=(0,t+2,0)).polyline([(221,3),(250,3),(275,57)]).close().extrude(4).val()
        rr=rot(rr,angle);c=rr.Center();idx=int((math.degrees(math.atan2(c.y,c.x))%360)//45)
        parts[idx]=parts[idx].fuse(rr).clean();rib_counts[idx]+=1
assert rib_counts==[3]*8
joints=[]
for j in range(8):
    alpha=j*45-90;corner=j%2==1
    positive=(j-1)%8;negative=j
    out=(lambda z:math.sqrt(2)*(219+z)) if corner else (lambda z:219+z)
    positions=[]
    for z in [14,46]:
        b=out(z)+12;positions.append([b,z])
        pts=[(out(z-5)-2,z-5),(out(z-5)+22,z-5),(out(z+5)+22,z+5),(out(z+5)-2,z+5)]
        hole=rot(cyla(2.25,-14,14,b,z),alpha)
        for idx,a0,a1 in [(positive,.15,12),(negative,-12,-.15)]:
            parts[idx]=parts[idx].fuse(rot(profile(a0,a1,pts),alpha)).cut(hole).clean()
    # Small webs underneath the lower joining ears.
    wp=[(314.21572875,3),(337.21572875,3),(341.71572875,10)] if corner else [(223,3),(245,3),(243,10)]
    for idx,a0,a1 in [(positive,4,10),(negative,-10,-4)]:
        parts[idx]=parts[idx].fuse(rot(profile(a0,a1,wp),alpha)).clean()
    bm=240*(math.sqrt(2) if corner else 1)
    male=positive if positive%2==0 else negative
    female=negative if male==positive else positive
    if male==positive:
        tongue=box(-10,2,bm-4,bm+4,0,2);pocket=box(-10.5,.1,bm-4.3,bm+4.3,-.1,2.3)
    else:
        tongue=box(-2,10,bm-4,bm+4,0,2);pocket=box(-.1,10.5,bm-4.3,bm+4.3,-.1,2.3)
    vertical=[e for e in tongue.Edges() if e.BoundingBox().zlen>1.99]
    tongue=tongue.fillet(.6,vertical)
    parts[male]=parts[male].fuse(rot(tongue,alpha)).clean()
    parts[female]=parts[female].cut(rot(pocket,alpha)).clean()
    joints.append(dict(index=j,rotation_deg=alpha,corner=corner,positive=positive,negative=negative,
                       male=male,female=female,positions=positions))
print('Eight integrated joints and24 ribs created.',flush=True)

mounts=[]
for X,Y in spec['mounts']:
    x,y=X-300,Y-300;idx=int((math.degrees(math.atan2(y,x))%360)//45)
    if Y==60:direction=(0,-1);alpha=180;radius=240
    elif Y==540:direction=(0,1);alpha=0;radius=240
    elif X==60:direction=(-1,0);alpha=90;radius=240
    else:direction=(1,0);alpha=-90;radius=240
    boss=cylz(7,0,6).translate((x,y,0))
    nutpocket=rot(hexz(7.4,2.5,6.15),30+alpha).translate((x,y,0))
    # Straight side-loading channel at nut height, opening at the board edge.
    channel=rot(box(-3.75,3.75,-.1,253-radius,2.5,6.15),alpha).translate((x,y,0))
    bore=cylz(2.25,-1,9).translate((x,y,0))
    parts[idx]=parts[idx].fuse(boss).cut(nutpocket.fuse(channel).fuse(bore)).clean()
    mounts.append(dict(x=x,y=y,rotation_deg=alpha,direction=direction,segment=idx,
                       plate_x=X,plate_y=Y,nut_bottom_mm=2.5))
for i,s in enumerate(parts):valid(s,f'segment{i+1}')
assert [sum(m['segment']==i for m in mounts) for i in range(8)]==[4]*8
# All joining hardware uses a local Z axis for reusable native part files.
bolt12=cylz(2,0,12).fuse(cylz(3.61,-4,0)).cut(hexz(3,-4.1,-2)).clean()
bolt35=cylz(2,0,35).fuse(cylz(3.61,-4,0)).cut(hexz(3,-4.1,-2)).clean()
nut=rot(hexz(7,0,3.2),30).cut(cylz(2.05,-1,5)).clean()
washer9=cylz(4.5,0,.8).cut(cylz(2.15,-1,2)).clean()
washer12=cylz(6,0,1).cut(cylz(2.15,-1,2)).clean()
hardware={'bolt12':bolt12,'bolt35':bolt35,'nut':nut,'washer9':washer9,'washer12':washer12}
for k,s in hardware.items():valid(s,k);cq.exporters.export(s,str(P/(k+'.step')))
items=[];hardware_shapes=[]
def add(key,rotation,move,label):
    s=hardware[key]
    # Rotation is a full proper3x3 matrix stored by columns for SW convention.
    m=np.array(rotation).reshape(3,3).T
    assert np.max(abs(m.T@m-np.eye(3)))<1e-9 and abs(np.linalg.det(m)-1)<1e-9
    if abs(rotation[8]-1)<1e-8:
        s=rot(s,math.degrees(math.atan2(rotation[1],rotation[0])))
    else:
        alpha=math.degrees(math.atan2(rotation[7],rotation[6]))
        s=rot(s.rotate((0,0,0),(1,0,0),90),alpha+90)
    s=s.translate(move);hardware_shapes.append(s)
    items.append(dict(key=key,rotation=rotation,move_mm=move,label=label))
identity=[1.,0.,0.,0.,1.,0.,0.,0.,1.]
for j in joints:
    a=math.radians(j['rotation_deg']);n=np.array([math.cos(a),math.sin(a),0.]);bvec=np.array([-math.sin(a),math.cos(a),0.])
    # Local hardware Z follows the joint normal; local X follows radial b.
    rotation=list(bvec)+[0.,0.,1.]+list(n)
    for zidx,(b,z) in enumerate(j['positions']):
        center=b*bvec+np.array([0,0,z])
        for key,pos in [('bolt35',-12.8),('washer9',-12.8),('washer9',12),('nut',12.8)]:
            add(key,rotation,list(center+pos*n),f'join{j["index"]+1}_{zidx+1}_{key}')
for k,m in enumerate(mounts,1):
    a=math.radians(m['rotation_deg']);rotation=[math.cos(a),math.sin(a),0.,-math.sin(a),math.cos(a),0.,0.,0.,1.]
    for key,z in [('bolt12',-4),('washer12',-4),('nut',2.5)]:
        add(key,rotation,[m['x'],m['y'],z],f'mount{k}_{key}')
assert len(items)==160
print('32 side-loaded nut positions and160 hardware instances created.',flush=True)

# Exact final-position interference checks, using the actual integrated bodies.
pair_overlap=[]
for i in range(8):
    for j in range(i+1,8):
        common=parts[i].intersect(parts[j]);v=common.Volume()
        if v>=.01:
            cq.exporters.export(common,str(P/f'overlap_{i}_{j}.step'))
            print('OVERLAP',i,j,[(c.Center().toTuple(),c.Volume()) for c in common.Solids()],flush=True)
        assert v<.01,(i,j,v)
        pair_overlap.append(v)
print('All28 printed-part pairs fit without positive overlap.',flush=True)
assembly=cq.Compound.makeCompound(parts)
# Hardware groups are disjoint spatially. Check the printed bodies against all at once.
hs=cq.Compound.makeCompound(hardware_shapes)
hv=assembly.intersect(hs).Volume();assert hv<.05,hv
print('All160 final fastener instances clear printed material.',flush=True)
plate=cq.importers.importStep(str(R/'models/step/孔板_600x600x3.step')).val().translate((-300,-300,-3))
pv=plate.intersect(hs).Volume();assert pv<.02,pv
rv=plate.intersect(assembly).Volume();assert rv<.02,rv
# Closed-loop assembly: the four bottom-open female parts can be lowered vertically.
male_group=cq.Compound.makeCompound([parts[i] for i in [0,2,4,6]])
drop=[]
for i in [1,3,5,7]:
    for dz in [6,2,0]:
        v=parts[i].translate((0,0,dz)).intersect(male_group).Volume()
        assert v<.01,(i,dz,v);drop.append([i+1,dz,v])
# Side-load a representative nut at each edge type, then check every seated nut.
load_checks=[]
for i,m in enumerate(mounts):
    nuthw=hardware_shapes[64+i*3+2]
    v=nuthw.intersect(parts[m['segment']]).Volume();assert v<.001,(i,v)
    if i in [0,16]:
        travel=13
        for shift in [0,8,travel]:
            dx,dy=m['direction'];v=nuthw.translate((shift*dx,shift*dy,0)).intersect(parts[m['segment']]).Volume()
            assert v<.001,(i,shift,v);load_checks.append([i,shift,v])
for i,s in enumerate(parts,1):
    cq.exporters.export(s,str(P/f'rim_{i:02d}.step'))
    cq.exporters.export(s,str(P/f'rim_{i:02d}.stl'),tolerance=.06,angularTolerance=.12)
cq.exporters.export(cq.Compound.makeCompound(parts+hardware_shapes),str(P/'rim_assembly_expected.step'))
cq.exporters.export(plate,str(P/'plate_centered.step'))
from OCP.Bnd import Bnd_Box
from OCP.BRepBndLib import BRepBndLib
def exact_bounds(shape):
    b=Bnd_Box();BRepBndLib.AddOptimal_s(shape.wrapped,b,False,False);return list(b.Get())
bounds=exact_bounds(cq.Compound.makeCompound(parts+hardware_shapes))
assert bounds[3]-bounds[0]<=590 and bounds[4]-bounds[1]<=590,bounds
sizes=[]
for s in parts:
    b=exact_bounds(s);sizes.append([b[i+3]-b[i] for i in range(3)])
report=dict(main_segments=8,landing_clear_mm=440,upper_clear_mm=560,ramp_rise_mm=60,ramp_run_mm=60,height_mm=68,assembly_bounds_mm=bounds,slope_deg=45,plate_mm=[600,600,3],ribs_per_segment=3,
            base_mount_count=32,joint_count=8,joint_bolt_count=16,hardware_count=160,assembly_component_count=168,
            locating_clearance_side_mm=.3,joint_seam_mm=.3,male_segments=[1,3,5,7],female_segments=[2,4,6,8],
            mounts=mounts,joints=joints,instances=items,segment_envelopes_mm=sizes,
            printed_pair_max_overlap_mm3=max(pair_overlap),hardware_printed_overlap_mm3=hv,
            plate_hardware_overlap_mm3=pv,plate_rim_overlap_mm3=rv,
            vertical_drop_checks=drop,nut_loading_checks=load_checks,
            nut_slot_AF_mm=7.4,nut_channel_width_mm=7.5,nut_slot_bottom_mm=2.5,
            base_fastener='M4x12 cap bolt +4.3/12/1 washer +M4 nut',
            joint_fastener='M4x35 cap bolt +2x4.3/9/0.8 washers +M4 nut',
            material_unconfirmed=True,physical_print_and_load_tested=False,
            parts_volume_mm3=[s.Volume() for s in parts],hardware_volume_mm3={k:s.Volume() for k,s in hardware.items()})
(P/'build.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf8')
print(json.dumps({k:report[k] for k in ['main_segments','base_mount_count','hardware_count','hardware_printed_overlap_mm3','plate_hardware_overlap_mm3','segment_envelopes_mm']},ensure_ascii=False),flush=True)
