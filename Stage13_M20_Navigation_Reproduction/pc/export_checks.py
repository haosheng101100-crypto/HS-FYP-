from pathlib import Path
import csv,json,sys,math
root=Path(__file__).resolve().parent
names={'corner':'1米直角弯','wall':'突现墙体','outage':'点云中断','pole':'突现立柱'}
with Path(sys.argv[1]).open('w',encoding='utf-8-sig',newline='') as out:
    table=csv.writer(out)
    table.writerow('批次,场景,测试目标,上游检查,退出码,规划状态,仿真结束原因,最后位姿时间(s),重规划次数,机身末速(m/s),终点水平误差(m),终点垂直误差绝对值(m),终点三维误差(m),停车判定余量(mm),最后5个采样最大速率(m/s),保护暂停计数,替代终点停车日志,目标X(m),目标Y(m),目标Z(m),终点X(m),终点Y(m),终点地面Z(m),ROS,构建范围,地图,地图Git散列,上游提交'.split(','))
    for f in sorted((root/'state').glob('checks-*/*/report.json')):
        d=f.parent
        a=json.loads(f.read_text())
        if a['case'] not in names or 'final' not in a: continue
        s=a['summary'];last=a['final'];rc=int((d/'exit-code').read_text())
        assert rc==a['exit']
        tm=json.loads((d/'poses.json').read_text())[-1][0]
        stop=a['case'] in ('wall','outage')
        dist=math.dist(last['position'],s['goal_xyz'])
        assert abs(dist-s['final_goal_err_3d_m'])<=.00051
        if stop and rc==0:
            assert s['done_reason']=='timeout' and a['max_abs_final_5_vx']<=.01 and a['margin_to_x_limit_m']>0
            if a['case']=='outage':
                assert 'cloud_timeout' in (d/'sim_mode3_controller.log').read_text() and s['execution_hold_ticks']>0
        table.writerow([d.parent.name,names[a['case']],'保护停车' if stop else '到达原目标','通过' if rc==0 else '未通过',rc,s['planner_status'],s['done_reason'],tm,s['total_bspline_replans'],round(last['speed_mps'],6),round(last['xy_m'],6),round(last['z_m'],6),round(dist,6),round(a['margin_to_x_limit_m']*1000,1) if stop else '',round(a['max_speed_final_5'],5),s['execution_hold_ticks'],'有' if a['substitute_stop_logged'] else '未见',*s['goal_xyz'],*[round(x,6) for x in last['position']],a['ros'],a['build'],a['map'],a['map_sha'],a['source']])
