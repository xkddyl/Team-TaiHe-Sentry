# V016 独立审计续跑整改

本轮从1913bd73继续，审计文件SHA256为8bb925929e124fc5895f5d8fdd66e7b54b28f98a2da102ec4282e135c071c811。带(1)和不带后缀文件已经确认相同，不再构成阻塞。历史54/80不变。本交付是部分整改检查点，不是全部任务完成或系统验收。

## 实际修改与证据

- 停车局部整改沿用既有13项JUnit及失败回执，没有另起运动实验；N39仍部分整改。
- 发布入口新增目标与已审核HEAD、现有标签一致性拒绝；临时Git夹具验证旧目标、旧标签、脏工作树拒绝。未运行Release。资产摘要与审核绑定工具仅离线验证，尚未贯穿完整发布流。
- 恢复脚本原`rsync --ignore-existing`可把A代metadata与B代points混合并返回0，临时目录反例保存在`asset_merge_counterexample.json`。改为提升前保留完整历史验收快照，不合并当前地图；事务与链接专项12项通过。alias、relocate和配置仍不是全工程原子事务，N35不关闭。
- 独立SE(3)校验拒绝非刚体矩阵；有限测量校验区分零与无效值。冻结地图152个关键帧通过只读SE(3)检查，17个冻结文件原哈希不变。生产SLAM消费者未修改，N05/N52不关闭。
- 六组清单1730登记、1720路径，1584登记匹配、144大型/私有登记暂缓、2处差异。原导航脚本在009a4268ce0c00472439d22c59199896da7efcb0定位；派生场景在旧USD归档找到原1457字节文件且哈希一致。没有覆盖原文件。五个已知归档建立内部索引；索引不冒充逐内容校验。扫描按设备/inode/大小/mtime/ctime缓存，避免重复读大型layer；支持中断恢复。
- 历史连续轨迹原记录离线复算保存于feedback_recalculation。保留RMS 0.011790→0.038126m、终点0.024800→0.063798m退化结论，不推定物理根因。相同试验内两次序列哈希相同，独立运行来源仍未闭合。

## 回归与构建

固定源码4a66bdb，原pytest.ini范围；本轮独立colcon构建sentry_slam和sentry_fusion。第一次仅source Jazzy：245通过、2失败、12跳过，失败涉及安装资源和子进程导入。加载本轮install后247通过、12跳过、0失败。两次XML、日志和退出码都保留，唯一身份清单见final_overlay/test_identities.json；不累加历史计数。后续变动仅矩阵、文档和证据，不修改被测源码。

统一证据根：`runs/audit_remediation_20261206/resumed/`。构建目录不是外部资产恢复包。

## 目录与展示

整理前根目录146个跟踪文件；现有历史清单及脚本引用广泛，未做破坏性批量迁移。保留根目录入口，旧README和四个project_memory原文件迁入docs/history/pre_independent_audit_resume，新入口明确区分当前与历史。迁移清单见manifests/AUDIT_PATH_MIGRATION.json；未删除文件、缓存或未知overlay。根目录压缩至约20个的任务尚未完成，不能宣称全仓库整理完成；未作磁盘回收声明。

`bash scripts/SHOW_CURRENT_RESULTS.sh`生成`runs/current_results/index.html`，含真实历史轨迹图、截图、Nav2回执和N/C矩阵；本地引用逐项验证。通用四舵轮course.usda与哨兵整车静态场景分列；不连接Isaac、不更换当前stage、不播放timeline。

## 剩余条件

N39消费者链完整性、N35跨目录恢复事务、N40资产/测试/审核全链版本绑定、N05生产异常语义、N52生产加载失败保留旧状态仍未闭合。N01/N09物理坐标及N53实际采集时基仍需外部依据。144项大私有备份未重复读取，不能标为验证通过。N49独立进程来源待核查。N48退出139保留，PB控制器NOT_TESTED，BIT不启动。

所有N01—N53、C01—C13保留原结论，新证据单列，没有任何项目冒充完整系统CLOSED。矩阵原报告未单列的优先级/证据等级使用null或空列表，不臆造等级。

## 恢复和复现

先校验交付包SHA256SUMS，使用01_SOURCE/source.bundle克隆并检出MANIFEST.json所列完整SHA。外部场地、私有CAD、Isaac/ROS和原大型历史归档不在源码bundle内；按原恢复指南定位，禁止把bundle称为完整整车资产包。许可证保留，旧历史独立分发仍有相应义务。

复现：source /opt/ros/jazzy/setup.bash；隔离colcon构建两个包；source对应install/setup.bash；运行pytest.ini范围并保存JUnit。扫描入口为tools/audit_evidence_inventory.py，必须显式指定六组ARTIFACT_MANIFEST和已知归档，不递归整个RoboMaster。
