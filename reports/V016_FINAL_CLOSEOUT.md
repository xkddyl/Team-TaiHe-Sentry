# V016工程收尾与成果展示回执

起点880b7a65025e51ddbb789afa49be712428cf64da。本轮不启动导航研究、BIT或运动实验；完成工程收尾后停止扩展开发，进入成果展示和独立技术评审。当前系统仍有明确未关闭项，不宣布完整系统通过。

## 回归与版本

原4a66bdb的247项通过保留，没有重复整套执行。原12项pxr缺失跳过测试在现有Isaac Python中全部通过，0失败、0跳过；从系统dist-packages加载已安装pytest，不安装依赖、不启动Kit。具体解释器、OpenUSD版本、测试身份和参数在runs/final_closeout_20261206/usd_result.json。

4a66bdb到880b7a65的生产源码差异为发布脚本向门禁显式传入SENTRY_REVIEWED_COMMIT。新增隔离Git/shell测试传入错误外部SHA，验证门禁收到真实目标SHA；门禁退出77时gh未执行。无Release操作。差异文件及XML均在本轮证据目录。

迁移及恢复最终专项5项通过；发布专项2项通过；重定位保护8项通过。各专项有重叠，不相加为总验收数。最初误用不存在的test_relocation.py导致未收集测试，原日志保留，随后采用实际test_relocation_scope.py通过。恢复工具曾把回执写入校验目录导致再次校验失败，反例保留；已改为输出回执而不修改校验文件集合，3项回归通过。

## 工程完整性

新增tools/restore_checkpoint.py只恢复到不存在的新目录。先检查tar成员路径/类型、文件集合与SHA256、完整源码SHA、bundle分支及Git连通性，再在同一文件系统以no-replace方式提升。拒绝已有目录、损坏文件和错误版本；不合并或覆盖真实资产。已实际恢复880b7a65交付包。该范围不等于旧跨目录实机恢复脚本的完整事务，也不表示完整外部场景资产已打包。

144条暂缓记录全部完成用途分类，其中132条小型历史备份/索引内容匹配；12条大型私有layer保留未重算、未分发。它们用于恢复历史试验前的GUI现场，不是当前源码、离线测试或轨迹回放依赖。缺少这些内容时不能宣布历史GUI现场完全恢复。逐文件结果见deferred_scope.json。

## 实际目录迁移

通过git mv迁移74个文件，根目录跟踪文件146→72。41个V014/V015.2旧入口进入scripts/legacy/；33个旧文档、状态和清单进入docs/history/root_handoff/。33份资料按原哈希保留；脚本只适配工程根和引用路径。主动消费者、备份来源解析及发布说明路径已调整；外部旧归档成员名称保持原契约。原始回执不改写，其旧路径按原始SHA解释，当前查找使用manifests/FINAL_PATH_MIGRATION.json。

当前README、project_memory状态一致。CHECK_PROJECT_STATE.sh原来读取旧字段显示None/UNKNOWN，现检查当前状态和三份阶段一致性，错误会返回失败。无缓存或未知目录删除，无磁盘清理收益声明。17份冻结地图哈希不变，原始数据和许可证不变。

## 展示

bash scripts/SHOW_CURRENT_RESULTS.sh生成runs/current_results/index.html。Firefox真实加载验证4张历史图片、68行表格（53项缺陷、13项验收及2行表头）、历史回放推进；保存page_overview.png、page_replay.png和browser_result.json。回放从原5958条记录中选trial 0，每6条绘制1条，显示记录仿真时刻，不冒充新PhysX实验或实时传感器定位。

python3 -m tools.preview_static_model chassis / sentry提供分离的静态入口；默认只打印场景路径。--open要求已有鉴权GUI、停止timeline且无未保存编辑，拒绝自动播放；不会启动新实例。独立底盘场景1层37prim、哨兵派生场景13层235prim均离线打开，无未解析依赖。本轮未发现Isaac运行进程，8226连接拒绝，因此GUI切换及实时渲染NOT_TESTED。既有场景和进程没有被改变。

## 保留限制及下一步

N39完整采集链、N05/N52生产消费者、旧恢复/发布全链版本事务、真实机械坐标与传感器时基仍未闭合；PB控制器NOT_TESTED，整体待独立评审。矩阵已消除“报告身份未确认”“12项仍跳过”“144项均未核查”等过时当前描述，原审计文字仍完整保存。历史54/80不变。

交付入口以Git HEAD确定；固定被测代码及每项验证范围见VALIDATION_SCOPE.json。最后证据/文档提交不替代新源码验证。阶段结束后不自动进入新算法开发。
