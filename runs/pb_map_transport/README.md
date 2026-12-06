# PB 地图通信与通用栅格教学实验

基线 3ba9da7，PB 父仓库 8b23e297279a1eebba2f7a72659f2cd9e25c8c22。地图使用已安装的 PB rmul_2025.yaml，独立 domain 188，太和冻结地图属于另一套资产。

在仓库根目录运行 bash runs/pb_map_transport/run.sh。脚本依赖上轮安装目录。发布者 pb_static_map 在 active 状态提供 RELIABLE、TRANSIENT_LOCAL。Jazzy ros2topic echo 默认 sensor_data；显式指定 durability 走 choose_qos 的显式参数分支，继承 BEST_EFFORT。相同发布者激活后，旧 CLI 再次超时，增加 reliable 的晚加入 CLI 读到地图。当前环境支持晚加入历史样本传输的修复见 qos_ab.log。首次运行没有端点跟踪或RTPS抓包，无法追认首次的逐包过程。check.py 另行比对完整 GetMap 响应和话题消息。

地图为 trinary，negate=0，free_thresh=0.25，occupied_thresh=0.65。实际0为空闲38012格，100为占据1192格，未知值-1有0格。发布原点(-1.25,-7.55,0)，单位四元数，map坐标系，0.05米/格，242×162。

标准 Nav2 教学程序在独立10×10空栅格上调用 ThetaStar 算法，无机器人执行接口。构建及运行命令如下。

    source /opt/ros/jazzy/setup.bash
    cmake -S runs/pb_map_transport -B /tmp/pb-map-lesson
    cmake --build /tmp/pb-map-lesson
    /tmp/pb-map-lesson/grid_lesson

PB配置的ThetaStar斜线类名实际抛出pluginlib异常。Jazzy注册的双冒号类名能构造。SimpleSmoother也能构造，接口接收可修改的Path和时间预算，尚无平滑输出回执。两者依赖nav2_core与pluginlib。PB控制器固定子模块 b542c5794b91fba2bb3fe2cbdc72fcf854fedb1a 的既有静态研究见 reports/NAV_THEORY_20261206.md，其中记录了路径、TF、代价地图和速度命令契约；本轮没有新增该模块编译或加载证据。物理参考点与子步同步仍待验证。
