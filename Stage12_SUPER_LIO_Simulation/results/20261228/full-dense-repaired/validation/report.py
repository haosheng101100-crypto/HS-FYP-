"""Publishable full-map report assembled only after all18 attempts finish."""
import json,statistics
from pathlib import Path
BASE=Path(__file__).resolve().parent;HERE=BASE.parents[1];OUT=HERE/'outputs/full-dense-20261228'
NAMES={'forest_hex20_dense.yaml':'密柱六边形','forest_rect14x10_dense.yaml':'密柱矩形','corridor8x100_dense.yaml':'100米密柱直道'}


def main():
 d=json.loads((OUT/'原完整工况修复版18轮核验20261228.json').read_text());rows=d['rows'];t=d['totals'];config=d['config']
 lines=['# 原完整工况：当前修复版18轮可视化复测','',
 f'2026-12-28。按用户要求先跑完2米/秒9轮，再跑4米/秒9轮；原三张密集地图每个速度各3轮。**18轮全部尝试并保留：原任务评分{t["task_pass"]}/18通过，主机/IMU/真值转发及任务同时合格{t["combined_pass"]}/18；发生原始真值接触的轮数{t["contact_runs"]}/18。** 所有轮次实际RViz可见并正常落地，不用后续成功替换失败。','',
 '## 本批含义与配置','',
 f'本批使用本机修复版源码`{config["source_commit"]}`和原六边形、矩形、100米直道完整地图；接地物理修复、真值/传感器UDP异步通信及规划恢复修复均保留。**当前repair规划包络半径0.45米，原始基线为0.25米；真实机体评分半径仍0.225米。** 因此这是当前修复版在原地图上的完整复测，不是保持上游算法/全部参数不变的复现，不能把与旧成功率的差异单独归因于接地或通信修复。','',
 '原地图、航点、原三维评分/接触检查、速度档配对的飞控参数、雷达10Hz/20000射线、IMU200Hz和噪声均不修改。2米/秒及4米/秒是配置上限，绕障和拐弯会减速；未离开起飞点的失败轮不能称作以标称速度完成飞行。全部输入哈希、完整顺序、停机规则和逐轮实际manifest一并归档。','',
 '## 六格结果矩阵','',
 '|原地图|2米/秒任务通过|4米/秒任务通过|2米/秒综合合格|4米/秒综合合格|',
 '|---|---:|---:|---:|---:|']
 for world,name in NAMES.items():
  groups={s:[r for r in rows if r['world']==world and r['speed']==s] for s in [2,4]}
  lines.append('|'+name+'|'+'|'.join(f'{sum(r[key] for r in groups[s])}/3' if key=='combined_ok' else f'{sum(r["status"]=="pass" for r in groups[s])}/3' for key,s in [('status',2),('status',4),('combined_ok',2),('combined_ok',4)])+'|')
 lines+=['',f'主机门 **{t["host_valid"]}/18**；独立接收探针IMU连续性 **{t["imu_valid"]}/18**；真值输入/转发连续性 **{t["truth_valid"]}/18**。任务FAIL仍计入18轮分母。碰撞样本数是SIM2原始真值样本数，不等于独立碰撞次数。','',
 '![原三张完整地图、两档各三次真值轨迹](full_dense_overview.svg)','',
 '## 全部18轮原评分','',
 '|序号|地图|档位/轮次|原评分|航点|接触样本|最小净空m|高度最大误差cm|实际平均/峰值速度m/s|IMU接收最大ms|主机/数据链路综合|',
 '|---:|---|---|---|---|---:|---:|---:|---|---:|---|']
 for r in rows:
  height='—' if r['height_error'] is None else f'{100*r["height_error"]["abs_max_m"]:.2f}'
  speed='—' if r['mean_horizontal_mps'] is None or r['peak_horizontal_mps'] is None else f'{r["mean_horizontal_mps"]:.3f}/{r["peak_horizontal_mps"]:.3f}'
  chain=r['host_valid'] and r['imu_continuity_ok'] and r['truth_chain_ok']
  lines.append(f'|{r["index"]}|{NAMES[r["world"]]}|{r["speed"]}/{r["repeat"]}|{r["status"]}|{r["reached"]}/{r["expected"]}|{r["contact_samples"]}|{r["min_clearance_m"]:.4f}|{height}|{speed}|{r["imu_receiver_max_ms"]:.3f}|{"PASS" if chain else "FAIL"}|')
 lines+=['','## 失败原因与具体证据','',
 '没有生成任何SUPER参考的轮次，启动器会同时报告未通过运行验收；本报告仍照实保留原任务FAIL并计入尝试分母，不把起飞后悬停退出说成跑完全部航线，也不据此计算全航线速度性能。','',
 '任务成功、无碰撞和部署正常是分别检查的三件事。任务失败时优先依据原score、监督器退出原因及规划状态；不把一次优化拒绝计作整个任务失败，也不凭主机门通过就断定所有剩余等待都是算法内部。','',
 '|序号|结果说明|规划参考消息数|恢复超时日志数|无验证安全延续日志数|输入最大ms|真值发布最大ms|',
 '|---:|---|---:|---:|---:|---:|---:|']
 for r in rows:
  count=r['recovery_counts']
  lines.append(f'|{r["index"]}|{r["failure_reason"].replace("|","/")}|{r["reference_messages"]}|{count["RestReplanTimeout"]}|{count["UNSAFE-STOP"]+count["UnsafeExpiredEndpoint"]}|{r["truth_input_max_ms"]:.3f}|{r["truth_publish_max_ms"]:.3f}|')
 lines+=['','### 接收探针与上游边界分别记录','']
 for r in rows:
  if r['receiver_delays']:
   lines.append(f"- 第{r['index']}轮：独立接收最大{r['imu_receiver_max_ms']:.3f}ms，发送最大{r['imu_sender_max_ms']:.3f}ms，truth转发最大{r['truth_fanout_max_ms']:.3f}ms；接收长间隔是否全部在起飞前：{all(e['preflight'] is True for e in r['receiver_delays'])}。")
 lines+=['','独立探针回调长间隔不等于已证明所有订阅者、LIO或飞控同时断流；上游无对应长间隔时只能定位到该接收观测路径，具体等待对象仍未捕获。该轮探针连续性照实FAIL，但不把起飞前事件未经证据就归为之后的规划失败原因。','',
 '连续重规划到8秒期限仍无可用轨迹，会由修复后的恢复协议明确退出并LAND。这代表恢复逻辑正常报告任务失败，不能算航点任务通过；8秒重试期限也不等于某一次计算执行了8秒。主机实时性、raycast耗时、跳帧/覆盖、独立IMU回调与原始转发边界另列，不作混淆。','',
 '日志还逐次记录了A*搜索耗尽原120毫秒预算，以及部分轨迹优化拒绝。8秒恢复退出是多次求解失败后的总期限。整体主机RTF正常不能证明搜索没有计算压力，也不能证明换更快电脑就能解决；可行路线、安全包络与搜索预算需要受控对照，当前证据不能指定唯一原因。','',
 '4米档直道的前置2米过渡目标要求约3.2米/秒过点。规划器多次报告`GOAL-PVA: no clear stop after the requested passage`，目标保持待处理，最终恢复期限退出；这是当前目标速度、安全延续检查与局部地图共同作用的具体拒绝机制，并非一次搜索计算耗时8秒，也不构成所有可能三维路线均不可行的证明。','',
 '先前离线几何检查显示：在约2米固定高度和当前0.45米包络下，原密集六边形的多个航段不连通。它与本批规划停滞可相互对照，但不是“所有三维轨迹都绝对不可能”的证明，也不代表可以随意放宽机体包络来制造成功。要进一步提高通过率，应独立研究几何可行性、规划/跟踪安全余量及路线/高度约束，另建版本验证。','',
 '## 部署和数据核验','',
 '- 本批冻结源码、实际SITL/LIO/规划器二进制、传感器生成与通信代码、三张地图、两份repair配置、原评分和飞控参数。逐轮保留score哈希及manifest，最终再次核对冻结哈希；没有在批次中调参或改原始结果。',
 '- 主机门保持飞行RTF0.98–1.02、raycast最大100ms、跳帧不超过20且覆盖完整；独立IMU收发各自检查50ms回调间隔、10ms内部源步长及倒退。真值输入/转发以50ms边界并检查send失败，约500ms退出静默接收超时另列，不计为活跃空档。',
 '- 每轮核对接地隐藏积分、LIO高度误差、实际通信设置及有界SHM映射。高度仅用原有冻结的起飞前坐标变换离线与真值比较，没有全轨迹拟合或在线注入真值。',
 '- 沿用同日f021273版本已通过的91项单元（跳过1项）和完整无飞行门禁；本批没有生产代码变更，新增实验编排语法检查通过。实际复测的评分/连续性检查及独立结果复核另见[checks](full-dense-repaired/checks)。',
 '- 只上传关键评分、manifest、边界摘要、最多80条恢复事件、5Hz图表样本、必要配置和复现入口；完整本机原始日志保留，不复制整个环境或默认全量rosbag，也未清理历史数据。','',
 '## 结论与后续','',
 f'本批原完整工况18轮的当前修复版任务通过率为 **{t["task_pass"]}/18**，综合合格 **{t["combined_pass"]}/18**。结果以表格和原评分为准；小方阵4/4通过不能代替这份原密集工况结论。若主机与数据链路合格但无法规划或发生接触，应保留为本版本真实能力边界，不再统称电脑性能不足。','',
 '若标称4米档在早期就退出、实际未达到4米/秒，则该轮只能说明本工况未完成，不能拿来证明全航线4米/秒的计算能力或可靠性。实际平均/峰值速度已逐轮列明。','',
 '历史325/340毫秒事件的具体原生等待对象，以及此前一次209毫秒雷达慢帧的唯一触发源仍未确证。本批有限次数通过/未复现也不能承诺永久无异常；移动平台降落集成和真实硬件验证仍不属于本轮。','',
 '见[逐轮核验JSON](原完整工况修复版18轮核验20261228.json)、[本批证据和复现入口](full-dense-repaired)、[此前接地与输入空档修复结论](起飞高度与输入空档修复复测结论20261228.md)。旧18格矩阵和历次小方阵评分继续单独保留，不混算。']
 (OUT/'原完整工况修复版18轮复测结论20261228.md').write_text('\n'.join(lines)+'\n')
 print(json.dumps(t,ensure_ascii=False))


if __name__=='__main__':main()
