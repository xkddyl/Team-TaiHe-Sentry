# V015.4 位姿图效率与独立 ATE 评价

## 1. 结论

状态：`PASS_WITH_LIMITS`。

历史 SE(2) 位姿图在同一批 150 个关键帧上完成了优化前/后独立 Ground Truth
评价。图代价从 0.076693 降至 0.064747，ATE RMSE 从 0.257064 m 变为
0.256818 m，改善 0.000246 m。优化没有显著提升绝对轨迹精度，ATE 目标
0.10 m 仍为 `FAIL`。

历史 64 次在线优化平均耗时约 1.260 s，最大 3.705 s，累计约 80.6 s。
这是前端长期阻塞的直接证据。

## 2. 新运行策略

V015.4 新增参数：

```yaml
pose_graph_optimize_online: false
```

接受回环后只追加经过几何验证的约束并设置 dirty 标志；正式地图保存时执行
一次完整历史优化。该策略避免在每个回环回调内同步求解和重建，但尚未在
新的全场地 150+ 关键帧运行中完成复测。

## 3. 历史独立评价

| 指标 | 优化前 | 优化后 |
|---|---:|---:|
| ATE RMSE | 0.257064 m | 0.256818 m |
| ATE P95 | 0.390469 m | 0.389572 m |
| 平移 RMSE | 0.374460 m | 0.374749 m |
| 旋转 RMSE | 0.002143 rad | 0.002140 rad |
| 图代价 | 0.076693 | 0.064747 |

RPE 变化：

- 平移 RPE RMSE 增加 0.000289 m；
- 旋转 RPE RMSE 改善 0.0000028 rad。

地图几何：

- 优化前后点数均为 11261；
- 对称最近邻 RMSE 0.003279 m；
- P95 0.004692 m；
- 最大 0.033043 m。

## 4. Ground Truth 隔离

Ground Truth 只用于评价和预/后配准，不进入残差、边信息矩阵或优化输入。
图优化使用相邻里程计边和真实 LiDAR 关键帧回环验证边。

## 5. 限制

- 历史轨迹仍为窄范围往返，并非真正多区域；
- 图优化后 ATE 未达到 0.10 m；
- 新延迟优化策略尚未在新全场地图保存中完整执行；
- 没有重写为六自由度位姿图，当前仍为 SE(2)；
- Ground Truth 插值最大间隔约 0.933 s，长间隔样本被保留而非删除。

## 6. 证据

- `runs/pose_graph/RESULT.json`
- `runs/pose_graph_truth_eval/RESULT.json`
- `runs/pose_graph_truth_eval/POSE_BEFORE_AFTER.csv`
- `runs/pose_graph_truth_eval/KEYFRAME_SYNCHRONIZED_GT.csv`
- `runs/pose_graph_truth_eval/PRE_POST_GROUND_TRUTH.png`

## 7. 复现

```bash
python3 tools/evaluate_v015_3_pose_graph_truth.py
python3 - <<'PY'
import json
r=json.load(open('runs/pose_graph_truth_eval/RESULT.json'))
print(r['before']['ate_rmse_m'], r['after']['ate_rmse_m'])
PY
```
