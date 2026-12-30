"""Replay the four isolated upstream tests in local coordinates. No vehicle connection."""
from viewer import Pt,Rect,Color,QPainter,QPen,QImage,QFont,QPolygonF,Qt,QTimer,QApplication,QWidget,root,interpolate,math,json,time,sys,subprocess
from pathlib import Path
import re
cases=['corner','pole','wall','outage']
names=['1 米宽直角弯','绕过突现的立柱','前方突然堵墙','激光点云中断']
data=[]
records=root/'state'
def complete(k):
    return any((f.parent/'poses.json').exists() and (f.parent/'exit-code').exists()
               for f in records.glob('checks-*/'+k+'/report.json'))
if not all(complete(k) for k in cases):
    records=root.parent/'results/2026-12-30/records'
print('Replay source:',records)
for key in cases:
    folders=[d.parent for d in sorted(records.glob('checks-*/'+key+'/report.json')) if (d.parent/'poses.json').exists() and (d.parent/'exit-code').exists()]
    if not folders:sys.exit('Missing results for '+key)
    d=folders[-1]
    # For repeated cloud outages show the trial with the smallest measured margin.
    if key=='outage': d=min(folders,key=lambda f:json.loads((f/'report.json').read_text())['margin_to_x_limit_m'])
    report=json.loads((d/'report.json').read_text())
    track=json.loads((d/'poses.json').read_text())
    assert report['exit']==int((d/'exit-code').read_text())
    assert math.dist(track[-1][1:3],report['final']['position'][:2])<1e-4
    m=re.search(r'trigger x=([\d.]+)',(d/('run.log' if (d/'run.log').exists() else 'events.txt')).read_text())
    data.append((report,track,float(m[1]) if m else 1.))
    print(key,d.name,d.parent.name,report['exit'],len(track))
length=max(tr[-1][0] for _,tr,_ in data)
white='#eef5ff'; muted='#a3b8ce'; faint='#8098b2'; teal='#4de7c6'; orange='#ffc16a'; red='#ff9378'; grid='#26394c'; blue='#97bbff'
def draw(p,t,interactive=False,playing=False):
    p.setRenderHint(QPainter.Antialiasing)
    def pen(c,w=1,dash=False):
        q=QPen(Color(c),w);q.setJoinStyle(Qt.RoundJoin);q.setCapStyle(Qt.RoundCap)
        if dash:q.setDashPattern([3.3,3.8])
        p.setPen(q);p.setBrush(Qt.NoBrush)
    def box(x,y,w,h,c,r=0,b=None):
        p.setPen(QPen(Color(b),1) if b else Qt.NoPen);p.setBrush(Color(c));p.drawRoundedRect(Rect(x,y,w,h),r,r)
    def line(x,y,u,v,c,w=1,d=False):
        pen(c,w,d);p.drawLine(Pt(x,y),Pt(u,v))
    def text(x,y,s,n=18,c=white,b=False):
        f=QFont('Noto Sans CJK SC');f.setPixelSize(n);f.setBold(b)
        p.setPen(Color(c));p.setFont(f);p.drawText(Pt(x,y),s)
    def circle(x,y,r,c,w=None):
        if w:pen(c,w)
        else:p.setBrush(Color(c));p.setPen(Qt.NoPen)
        p.drawEllipse(Pt(x,y),r,r)
    box(0,0,1440,900,'#091421')
    for i in range(3):line(31+i*10,50,39+i*10,28,teal,4)
    text(84,52,'M20  导航测试',30,white,True)
    text(336,50,'SCAN   /   MODE 3',18,faint,True)
    line(758,41,804,41,orange,2,True);text(817,48,'参考路线',18,muted)
    line(955,41,1001,41,teal,4);text(1014,48,'实际轨迹',18,muted)
    circle(1165,41,7,white,2);text(1185,48,'原始终点',18,muted)
    text(1322,48,'俯视图',18,muted)
    for i,(r,tr,trigger) in enumerate(data):
        p.save();p.translate(26+(i%2)*704,82+(i//2)*371)
        box(0,0,684,353,'#111f30',16,grid)
        (now,x,y,yaw),j=interpolate(tr,t)
        end=t>=tr[-1][0]
        stop=i>=2
        on=x>=trigger-.0005
        goal=r['waypoints'][-1]
        scale,ox,oy=[(82,250,247),(89,75,203),(116,101,120),(116,101,120)][i]
        X=lambda a:ox+scale*a
        Y=lambda a:oy-scale*a
        text(22,40,'0'+str(i+1),19,teal,True);text(68,41,names[i],23,white,True)
        if end:
            verdict='停车通过' if stop and not r['exit'] else '提前判定到达' if r['summary']['done_reason']=='false_arrival' else '通过' if not r['exit'] else '未通过'
            tint=red if r['exit'] else teal
        else:verdict='运行中';tint=blue
        text(660-len(verdict)*21,40,verdict,20,tint,True)
        p.save();p.setClipRect(Rect(1,55,682,242))
        box(1,55,682,242,'#0f1d2c')
        for a in range(-12,20):line(X(a*.5),55,X(a*.5),297,'#1b2c3f')
        for a in range(-5,8):line(1,Y(a*.5),683,Y(a*.5),'#1b2c3f')
        if i==0:
            for a,b,c,d in [(-2.9,-2,6,-.483),(2.5,-.483,6,3),(-2.9,.517,1.5,3)]:
                box(X(a),Y(d),(c-a)*scale,(d-b)*scale,'#253b51',0,'#4f6981')
            text(26,101,'通道宽 1.00 m',16,muted)
        wp=r['waypoints']
        for a,b in zip(wp,wp[1:]):line(X(a[0]),Y(a[1]),X(b[0]),Y(b[1]),orange,2,True)
        circle(X(wp[0][0]),Y(wp[0][1]),6,teal,2)
        circle(X(goal[0]),Y(goal[1]),9,white,2)
        circle(X(goal[0]),Y(goal[1]),3,white)
        if i==1 and on:
            line(X(3.1),Y(-.12),X(3.1),Y(.12),red,8)
            text(X(3.1)-19,Y(-.12)+32,'立柱',17,red)
        if i==2 and on:
            line(X(1.8),55,X(1.8),297,red,7)
            text(X(1.8)+14,103,'障碍墙',18,red)
        if i==3:
            line(X(1.31),55,X(1.31),297,orange,2,True)
            text(X(1.31)+17,101,'机身中心判定线   1.31 m',16,orange)
            if on:text(365,252,'点云已中断',19,red,True)
        trail=[Pt(X(h[1]),Y(h[2])) for h in tr[:j]]+[Pt(X(x),Y(y))]
        if len(trail)>1:
            pen(teal,4);p.drawPolyline(QPolygonF(trail))
        p.save();p.translate(X(x),Y(y));p.rotate(-math.degrees(yaw));p.scale(scale/100,scale/100)
        for a in (-33,16):
            for b in (-25,15):
                box(a,b,17,10,'#091319',3,'#abbbcc')
                for u in (4,8,12):line(a+u,b+2,a+u,b+8,'#526379',1.6)
        box(-41,-18,82,36,'#cedbe4',9,'#ffffff')
        box(-35,-14,48,28,'#253d4b',6)
        box(20,-14,16,28,'#6a8294',4)
        for k in range(3):line(-29+k*5,-8,-29+k*5,8,'#7894a7',2)
        circle(0,0,9,'#091522');circle(0,0,5,teal)
        line(23,-7,31,0,white,3);line(31,0,23,7,white,3)
        p.restore()
        if i>0:
            line(532,270,532+scale,270,muted,2);text(530+scale/2-14,258,'1 m',15,muted)
        p.restore()
        if stop:
            desc=['','', '墙体尚未出现','点云正常'][i]
            if on:desc='墙体出现' if i==2 else '点云中断'
            msg=f'{desc}    /    前进 {x:.3f} m'
            if end:msg=f"末速 {r['final']['speed_mps']:.2f} m/s     ·     判定余量 {1000*r['margin_to_x_limit_m']:.1f} mm"
        else:
            msg=f'距终点 {math.hypot(goal[0]-x,goal[1]-y):.3f} m'
            if end:msg+=f"     ·     末速 {r['final']['speed_mps']:.2f} m/s"
        text(22,333,msg,18,white)
        text(560,333,f'{now:05.2f} s',17,muted)
        p.restore()
    text(28,853,'位置采样回放    /    机身轮廓示意',17,muted)
    text(28,880,'断流显示三次中余量最小的一次。各图比例不同。',15,faint)
    line(465,857,1170,857,grid,6);line(465,857,465+705*min(1,t/length),857,teal,5)
    circle(465+705*min(1,t/length),857,7,white)
    text(1200,864,f'{min(t,length):05.2f} s',18,white,True)
    if interactive:
        box(1312,834,100,44,teal,9)
        text(1343,862,'暂停' if playing else '重播' if t>=length else '播放',18,'#0b1928',True)
    else:text(1317,864,'1× 回放',18,blue)
class Window(QWidget):
    def __init__(self):
        super().__init__();self.setWindowTitle('M20  ·  四项导航测试回放')
        self.resize(1152,720);self.t=0.;self.playing=True;self.last=time.monotonic()
        self.timer=QTimer(self);self.timer.timeout.connect(self.step);self.timer.start(40)
    def step(self):
        now=time.monotonic()
        if self.playing:
            self.t=min(length,self.t+now-self.last);self.playing=self.t<length;self.update()
        self.last=now
    def paintEvent(self,e):
        p=QPainter(self);p.fillRect(self.rect(),Color('#091421'))
        self.k=min(self.width()/1440,self.height()/900)
        self.dx=(self.width()-1440*self.k)/2;self.dy=(self.height()-900*self.k)/2
        p.translate(self.dx,self.dy);p.scale(self.k,self.k)
        draw(p,self.t,True,self.playing);p.end()
    def toggle(self):
        if self.t>=length:self.t=0
        self.playing=not self.playing;self.update()
    def mousePressEvent(self,e):
        x=(e.position().x()-self.dx)/self.k;y=(e.position().y()-self.dy)/self.k
        if 829<y<881:
            if x>1310:self.toggle()
            elif 453<x<1182:self.t=max(0,min(length,(x-465)*length/705));self.update()
    def keyPressEvent(self,e):
        if e.key()==Qt.Key_Space:self.toggle()
        elif e.key()==Qt.Key_F11:self.showNormal() if self.isFullScreen() else self.showFullScreen()
        elif e.key()==Qt.Key_Escape:self.showNormal()
if __name__=='__main__':
    app=QApplication([])
    if '--export' in sys.argv:
        img=QImage(1440,900,QImage.Format_RGB32)
        proc=subprocess.Popen(['ffmpeg','-y','-loglevel','error','-f','rawvideo','-pix_fmt','bgra','-s','1440x900','-r','20','-i','-','-an','-c:v','libx264','-threads','3','-crf','18','-pix_fmt','yuv420p','-movflags','+faststart',sys.argv[-1]],stdin=subprocess.PIPE)
        for k in range(math.ceil(length*20)+70):
            p=QPainter(img);draw(p,min(length,k/20));p.end()
            proc.stdin.write(img.constBits())
        proc.stdin.close();sys.exit(proc.wait())
    else:
        w=Window();w.show();sys.exit(app.exec())
