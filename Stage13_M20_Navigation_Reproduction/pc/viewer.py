"""Hall Mode 3 monitoring window. The trace is read-only, never a motion command."""
import bisect, json, math, sys, time, subprocess, os
from pathlib import Path
from PySide6.QtCore import Qt, QPointF as Pt, QRectF as Rect, QTimer, QProcess
from PySide6.QtGui import QColor as Color,QPainter,QPen,QFont,QImage,QPolygonF,QLinearGradient
from PySide6.QtWidgets import QApplication,QWidget
root=Path(__file__).resolve().parent
white='#ecf3fa'; gray='#a1b4c7'; dim='#7c95af'; grid='#25384c'
teal='#50e5c5'; gold='#ffc575'; blue='#91baff'; red='#ff9a79'
def history(folder):
    trace=folder/'track.jsonl'
    rows=[]
    if trace.exists():
        for line in trace.read_text().splitlines(keepends=True):
            if line.endswith('\n'):rows.append(json.loads(line))
    try: end=json.loads((folder/'endpoint.json').read_text())
    except (OSError,ValueError):end=None
    return rows,end
def interpolate(rows,t):
    j=bisect.bisect_right(rows,t,key=lambda r:r[0])
    if not j:return rows[0],0
    if j==len(rows):return rows[-1],j
    a,b=rows[j-1],rows[j]; w=(t-a[0])/(b[0]-a[0])
    return [v+(u-v)*w for v,u in zip(a,b)],j
def paint(p,rows,end,t,mode,playing=False,interactive=True):
    p.setRenderHint(QPainter.Antialiasing)
    def pen(c,w=1,dash=False):
        q=QPen(Color(c),w);q.setJoinStyle(Qt.RoundJoin);q.setCapStyle(Qt.RoundCap)
        if dash:q.setDashPattern([3.0,3.5])
        p.setPen(q);p.setBrush(Qt.NoBrush)
    def box(x,y,w,h,c,r=0,stroke=None):
        p.setPen(QPen(Color(stroke),1) if stroke else Qt.NoPen);p.setBrush(Color(c))
        p.drawRoundedRect(Rect(x,y,w,h),r,r)
    def line(x,y,u,v,c,w=1,d=False):
        pen(c,w,d);p.drawLine(Pt(x,y),Pt(u,v))
    def dot(x,y,r,c):
        p.setPen(Qt.NoPen);p.setBrush(Color(c));p.drawEllipse(Pt(x,y),r,r)
    def label(x,y,s,size=18,c=white,bold=False):
        f=QFont('Noto Sans CJK SC');f.setPixelSize(size);f.setBold(bold)
        p.setPen(Color(c));p.setFont(f);p.drawText(Pt(x,y),s)
    def path(points,c,w):
        if len(points)>1:pen(c,w);p.drawPolyline(QPolygonF(points))
    box(0,0,1280,768,'#0a1320')
    live=mode=='实时仿真'
    if rows:
        (now,x,y,yaw,v),j=interpolate(rows,t)
    else: now=x=y=yaw=v=j=0
    final=bool(end and rows and t>=rows[-1][0]-.0001)
    bad=final and end['reason']=='false_arrival'
    for i in range(3):line(37+10*i,49,44+10*i,27,teal,4)
    label(85,50,'M20',29,white,True);line(172,26,172,54,grid,2)
    label(195,49,'自主导航仿真',24,white,True)
    label(376,48,'SCAN  /  MODE 3',16,dim,True)
    label(914,47,'平地直角弯    /    8.00 m',17,gray)
    dot(1140,40,5,teal if live else blue);label(1155,47,mode,17,teal if live else blue,True)
    box(30,84,796,600,'#101e2e',15,grid)
    box(846,84,404,600,'#111f30',15,grid)
    label(54,121,'俯视图',19,white,True)
    label(135,120,'机身轮廓示意',15,gray)
    line(509,114,539,114,gold,2.5,True);label(550,120,'参考路线',16,gray)
    line(660,114,690,114,teal,3.5);label(701,120,'实际轨迹',16,gray)
    X=lambda a:218+100*a
    Y=lambda b:610-100*b
    p.save();p.setClipRect(Rect(32,139,792,533))
    for i in range(-8,25):
        line(X(i/4),139,X(i/4),671,grid if i%4==0 else '#192a3b')
    for i in range(-2,19):
        line(32,Y(i/4),823,Y(i/4),grid if i%4==0 else '#192a3b')
    for i in range(1,4):label(X(i)-4,639,str(i),14,dim)
    for i in range(1,5):label(65,Y(i)+5,str(i),14,dim)
    line(65,584,165,584,gray,2);line(65,580,65,588,gray,2);line(165,580,165,588,gray,2)
    label(101,572,'1 m',15,gray)
    for a,b,u,h in [(0,0,4,0),(4,0,4,4)]:line(X(a),Y(b),X(u),Y(h),gold,2.7,True)
    for a,b in [(1,0),(2,0),(3,0),(4,0),(4,1),(4,2),(4,3)]:
        dot(X(a),Y(b),4,gold)
    gx,gy=X(4),Y(4)
    dot(gx,gy,60.0,'#13ffc575')
    for r,c in [(60.0,gold),(25.0,teal)]:
        pen(c,1.8,r>30);p.drawEllipse(Pt(gx,gy),r,r)
    dot(gx,gy,6,white)
    label(709,196,'终点',18,white,True);label(709,220,'(4, 4)',15,gray)
    label(195,660,'起点',17,white,True)
    dot(X(0),Y(0),7,teal)
    trail=[Pt(X(r[1]),Y(r[2])) for r in rows[:j]]+[Pt(X(x),Y(y))]
    path(trail,'#265753',9);path(trail,teal,4)
    # Body dimensions use the upstream visualization convention (0.82 x 0.506 m).
    p.save();p.translate(X(x),Y(y));p.scale(100/103,100/103);p.rotate(-math.degrees(yaw))
    for a in (-32,16):
        for b in (-26,16):
            box(a,b,17,10,'#091319',3,'#98aebe')
            for u in (4,8,12):line(a+u,b+2,a+u,b+8,'#526379',1.6)
    box(-41,-18,82,36,'#cedbe4',9,'#ffffff')
    box(-35,-14,48,28,'#253d4b',6)
    box(20,-14,16,28,'#6a8294',4)
    for i in range(3):line(-29+i*5,-8,-29+i*5,8,'#7894a7',2)
    dot(0,0,9,'#091522');dot(0,0,5,teal)
    line(47,-9,56,0,white,3);line(56,0,47,9,white,3)
    p.restore()
    box(102,195,282,85,'#0e1926',10,grid)
    for k,(name,c) in enumerate([('规划器到达范围     0.60 m',gold),('仿真验收范围          0.25 m',teal)]):
        pen(c,2,k==0);p.drawEllipse(Pt(127,222+32*k),8,8)
        label(149,228+32*k,name,16,gray)
    p.restore()
    label(875,125,'距原始终点',18,gray,True)
    dist=math.hypot(4-x,4-y)
    label(872,194,f'{dist:.3f}',56,red if bad else white,True);label(1058,192,'m',23,gray)
    line(875,223,1220,223,grid)
    label(875,264,'机身速度',17,gray);label(1066,264,'机身朝向',17,gray)
    label(873,310,f'{v:.2f}',34,teal,True);label(960,308,'m/s',17,gray)
    label(1063,310,f'{math.degrees(yaw):.1f}°',34,white,True)
    label(875,359,'速度变化',16,gray)
    label(1155,359,'m/s',15,dim)
    length=max(20,math.ceil(now/5)*5)
    for h in [0,.3,.6]:
        yy=480-h*160;line(917,yy,1215,yy,grid);label(872,yy+5,f'{h:.1f}',14,gray)
    for i in range(5):label(910+74*i,504,f'{length*i/4:g}',13,dim)
    curve=[Pt(917+298*r[0]/length,480-r[4]*160) for r in rows[:j]]
    curve.append(Pt(917+298*now/length,480-v*160))
    path(curve,teal,2.5);dot(curve[-1].x(),curve[-1].y(),4,teal)
    line(875,528,1220,528,grid)
    if bad:title,detail,colour='提前报告到达','机身中心仍在 0.25 m 验收范围外',red
    elif final:title,detail,colour='本轮结束',str(end['reason']),teal
    elif not rows:title,detail,colour='正在启动','等待 ROS 2 节点和第一帧数据',gray
    elif now<1.2:title,detail,colour='准备出发','起点 (0, 0)     目标 (4, 4)',blue
    elif x<3.5:title,detail,colour='沿第一段前进','沿 X 轴向右，接近直角弯',teal
    elif y<.9:title,detail,colour='左转','机身朝向由 0° 转向 90°',teal
    else:title,detail,colour='接近终点','沿 Y 轴向上，跟踪第二段路线',teal
    label(874,578,title,24,colour,True)
    label(875,618,detail,17,gray)
    label(875,653,'机身位置和朝向来自导航仿真',15,dim)
    label(38,737,f'{now:05.2f} s',19,white,True)
    if live:
        label(180,736,'ROS 2  ·  本机闭环运行中',17,teal)
    else:
        total=rows[-1][0] if rows else 0
        ratio=min(1,now/max(.01,total))
        line(164,730,976,730,grid,5);line(164,730,164+812*ratio,730,teal,5)
        dot(164+812*ratio,730,7,white);label(1000,737,f'{total:05.2f} s',17,gray)
        if interactive:
            box(1114,706,136,46,teal,9)
            label(1162,737,'暂停' if playing else '重播' if final else '播放',18,'#0a1825',True)
        else:label(1143,737,'1×  回放',17,blue)
class View(QWidget):
    def __init__(self,folder=None):
        super().__init__()
        self.setWindowTitle('M20  ·  SCAN  Mode 3  |  平地导航')
        self.resize(1152,692);self.setMinimumSize(720,432)
        self.folder=folder
        self.rows=[];self.end=None;self.t=0;self.playing=False
        self.live=folder is None
        self.last=time.monotonic()
        if self.live:
            self.proc=QProcess(self)
            self.proc.setProcessChannelMode(QProcess.MergedChannels)
            self.proc.readyReadStandardOutput.connect(self.log)
            self.proc.finished.connect(self.finish)
            self.proc.start('/bin/bash',[str(root/'hall.sh')])
        else:
            self.rows,self.end=history(folder);self.playing=True
        self.timer=QTimer(self);self.timer.timeout.connect(self.tick);self.timer.start(40)
    def log(self):
        while self.proc.canReadLine():
            line=bytes(self.proc.readLine()).decode(errors='replace').strip()
            print(line,flush=True)
            if line.startswith(str(root/'state/hall-')):self.folder=Path(line)
    def finish(self,code,*args):
        self.log()
        if self.folder:self.rows,self.end=history(self.folder)
        self.live=False
        if self.rows:self.t=self.rows[-1][0]
        if not self.end:
            print('仿真未生成最终结果，请检查终端日志。',file=sys.stderr)
            QApplication.exit(code or 1);return
        self.update()
        if os.environ.get('M20_VIEW_TEST')=='1':
            self.grab().save('/tmp/m20-view-test.png')
            QApplication.quit()
    def tick(self):
        now=time.monotonic()
        if self.live and self.folder:
            self.rows,self.end=history(self.folder)
            if self.rows:self.t=self.rows[-1][0]
        elif self.playing and self.rows:
            self.t=min(self.rows[-1][0],self.t+now-self.last)
            if self.t>=self.rows[-1][0]:self.playing=False
        self.last=now
        if self.live or self.playing or (self.rows and self.t>=self.rows[-1][0]):self.update()
    def paintEvent(self,event):
        p=QPainter(self);p.fillRect(self.rect(),Color('#0a1320'))
        self.scaleFactor=min(self.width()/1280,self.height()/768)
        self.ox=(self.width()-1280*self.scaleFactor)/2;self.oy=(self.height()-768*self.scaleFactor)/2
        p.translate(self.ox,self.oy);p.scale(self.scaleFactor,self.scaleFactor)
        paint(p,self.rows,self.end,self.t,'实时仿真' if self.live else '轨迹回放',self.playing)
        p.end()
    def toggle(self):
        if self.live or not self.rows:return
        if self.t>=self.rows[-1][0]:self.t=0
        self.playing=not self.playing;self.update()
    def keyPressEvent(self,e):
        if e.key()==Qt.Key_Space:self.toggle()
        elif e.key()==Qt.Key_F11:self.showNormal() if self.isFullScreen() else self.showFullScreen()
        elif e.key()==Qt.Key_Escape:self.showNormal()
    def mousePressEvent(self,e):
        if self.live or not self.rows:return
        x=(e.position().x()-self.ox)/self.scaleFactor;y=(e.position().y()-self.oy)/self.scaleFactor
        if 700<=y<=754 and 1114<=x<=1250:self.toggle()
        if 700<=y<=754 and 154<=x<=986:
            self.t=min(1,max(0,(x-164)/812))*self.rows[-1][0];self.update()
    def mouseMoveEvent(self,e):self.mousePressEvent(e) if (e.position().x()-self.ox)/self.scaleFactor<996 else None
    def closeEvent(self,event):
        if self.live:
            self.hide();QApplication.instance().setQuitOnLastWindowClosed(False)
            self.proc.finished.connect(lambda *args:QApplication.quit())
            event.ignore()
        else:event.accept()
def export(folder,out):
    rows,end=history(folder)
    assert end and rows
    image=QImage(1280,768,QImage.Format_RGB32)
    fps=20
    cmd=['ffmpeg','-y','-loglevel','error','-f','rawvideo','-pix_fmt','bgra','-s','1280x768','-r',str(fps),'-i','-','-an','-c:v','libx264','-threads','3','-crf','18','-pix_fmt','yuv420p','-movflags','+faststart',out]
    proc=subprocess.Popen(cmd,stdin=subprocess.PIPE)
    for i in range(math.ceil(rows[-1][0]*fps)+fps*3):
        p=QPainter(image)
        paint(p,rows,end,min(i/fps,rows[-1][0]),'轨迹回放',False,False)
        p.end()
        proc.stdin.write(image.constBits())
    proc.stdin.close()
    if proc.wait():raise RuntimeError('视频编码失败')
if __name__=='__main__':
    app=QApplication([])
    if '--export' in sys.argv:
        export(Path(sys.argv[2]),sys.argv[3])
    else:
        folder=None
        if '--replay' in sys.argv:
            folder=next((p.parent for p in sorted((root/'state').glob('hall-*/track.jsonl'),reverse=True) if (p.parent/'endpoint.json').exists() and p.stat().st_size),None)
            if not folder:
                archive=root.parent/'results/2026-12-30/records'
                folder=next((p.parent for p in sorted(archive.glob('hall-*/track.jsonl'),reverse=True) if (p.parent/'endpoint.json').exists()),None)
            if not folder:sys.exit('没有回放数据，请先运行 --view')
        w=View(folder);w.show()
        sys.exit(app.exec())
