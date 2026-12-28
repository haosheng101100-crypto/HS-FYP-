#!/usr/bin/env python3
"""Compile the actual patched SITL contact predicate in a small isolated harness.

This checks the changed contact code, not the full vehicle dynamics. Visible
SITL flights separately verify integration and landing. Requires pinned checkout.
"""
import argparse
from pathlib import Path
import shutil
import subprocess
import tempfile

ROOT=Path(__file__).resolve().parents[1]


def contact_source(ardupilot, patched=True):
    source=subprocess.check_output(['git','show','HEAD:libraries/SITL/SIM_Aircraft.cpp'],
                                   cwd=ardupilot,text=True)
    if patched:
        with tempfile.TemporaryDirectory(prefix='ground-contact-source-') as tmp:
            target=Path(tmp)/'libraries/SITL/SIM_Aircraft.cpp'
            target.parent.mkdir(parents=True);target.write_text(source)
            subprocess.run(['patch','-s','-p1','-i',str(ROOT/'sim/patches/ardupilot-ground-contact.patch')],
                           cwd=tmp,check=True)
            source=target.read_text()
    start=source.index('    // Physical contact uses' if patched else '    // constrain height to the ground')
    end=source.index('        // get speed of ground movement',start)
    # Execute the production contact prefix and NO_MOVEMENT branch unchanged.
    body=source.split('case GROUND_BEHAVIOR_NO_MOVEMENT:',1)[1].split('case GROUND_BEHAVIOR_FWD_ONLY:',1)[0]
    fragment=source[start:end]+'float yaw_rate=0; const Vector3f gnd_movement;\n'+body.replace('break;','')+'    }\n'
    hagl=source.split('float Aircraft::hagl() const\n{',1)[1].split('\n}',1)[0]
    classification=source.split('bool Aircraft::on_ground() const\n{',1)[1].split('\n}',1)[0]
    return fragment,hagl,classification


def check(ardupilot, patched=True):
    fragment,hagl,classification=contact_source(ardupilot,patched)
    harness=r'''#include <cmath>
#include <cstdio>
#include <cstdint>
#define GCS_SEND_TEXT(...) ((void)0)
namespace AP_HAL { static uint32_t millis() { return 0; } }
struct Vector3f {
    float x=0,y=0,z=0;
    void zero() { x=y=z=0; }
};
struct Dcm {
    float r=.2f,p=-.3f,y=.4f;
    void to_euler(float *a,float *b,float *c) { *a=r;*b=p;*c=y; }
    void from_euler(float a,float b,float c) { r=a;p=b;y=c; }
};
struct Aircraft {
    struct { double z; } position;
    struct { int alt; } home;
    float ground_level,frame_height,offset;
    Vector3f velocity_ef,gyro;
    Dcm dcm;
    bool use_smoothing=false;
    float delta_time=.000833f;
    uint32_t last_ground_contact_ms=0;
    float ground_height_difference() const { return offset; }
    float hagl() const {
HAGL
    }
    bool on_ground() const {
CLASSIFICATION
    }
    double plane() const { return -(ground_level + frame_height - home.alt * 0.01f + ground_height_difference()); }
    void constrain(bool was_on_ground=true) { CONTACT }
};
int main() {
    int failures=0,checks=0;
    for (int home : {0,10000,58400}) for (float offset : {0.0f,0.025f,-0.04f}) {
        Aircraft a; a.home.alt=home; a.ground_level=home*.01f; a.frame_height=.1f; a.offset=offset;
        double plane=a.plane();
        a.position.z=plane; a.constrain(); ++checks;
        if (a.position.z!=plane) ++failures;
        a.velocity_ef={1,2,3};a.gyro={1,2,3};a.dcm={.2f,-.3f,.4f};
        a.position.z=plane+.02; a.constrain(); ++checks;
        if (a.position.z!=plane || a.velocity_ef.z!=0 || a.velocity_ef.x!=0 || a.velocity_ef.y!=0 ||
            a.dcm.r!=0 || a.dcm.p!=0 || a.dcm.y!=.4f || a.gyro.x!=0 || !a.use_smoothing) ++failures;
        a.position.z=plane-.0005; bool classified=a.on_ground(); a.constrain(); ++checks;
        if (!classified || a.position.z!=plane-.0005) ++failures;
        a.position.z=plane-.00001*.000833; double micro=a.position.z;
        a.constrain(); ++checks;
        if (a.position.z!=micro || a.position.z>=plane) ++failures;
        a.position.z=plane; float up=0; double integrated=0; const float dt=.000833f;
        for (int i=0;i<700;++i) {
            up+=2*dt; integrated+=double(up*dt); a.position.z-=double(up*dt); a.constrain();
        }
        ++checks;
        if (std::abs((plane-a.position.z)-integrated)>1e-10) ++failures;
    }
    std::printf("contact predicate checks=%d failures=%d\n",checks,failures);
    return failures ? 1 : 0;
}
'''
    harness='#include <initializer_list>\n'+harness.replace('HAGL',hagl).replace('CLASSIFICATION',classification).replace('CONTACT',fragment)
    compiler=shutil.which('g++')
    if compiler is None:raise RuntimeError('C++ compiler is required')
    with tempfile.TemporaryDirectory(prefix='ground-contact-test-') as tmp:
        cpp=Path(tmp)/'contact.cpp';binary=Path(tmp)/'contact';cpp.write_text(harness)
        subprocess.run([compiler,'-std=c++17','-O0',str(cpp),'-o',str(binary)],check=True)
        return subprocess.run([str(binary)],capture_output=True,text=True)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--ardupilot',type=Path,default=ROOT/'.build/ardupilot')
    parser.add_argument('--unpatched',action='store_true')
    args=parser.parse_args();result=check(args.ardupilot,not args.unpatched)
    print(result.stdout,end='');return result.returncode


if __name__=='__main__':raise SystemExit(main())
