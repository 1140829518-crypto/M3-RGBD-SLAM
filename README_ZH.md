# M3：动态RGB-D SLAM的像素级语义关联筛选

对应Applied Intelligence投稿论文《Dynamic RGB-D SLAM via Pixel-Level Semantic Association Filtering》。作者Jianing Dong、Chunyan Wang。完整命令及目录见[英文README](README.md)。

方法在原生匹配之后、位姿优化之前，用同帧YOLOv5s-seg人体联合掩膜筛选Frame–MapPoint关联；保留集合采用30条关联、4×4网格至少6格及15条正深度关联的固定支持判据，不满足则撤销该次语义删除。保留实际使用的项目衍生底层，不冒称官方ORB-SLAM2。

`runtime`包含从冻结链接与真实依赖中提取的67个编译单元、188个源码/头文件。`SOURCE_IDENTITIES.csv`记录原始SHA256及路径移植；兼容声明是冻结底层依赖，不是新增方法，也不包含其他论文实验、备份或结果。没有改动原始科研工程。

在独立Linux/WSL环境安装C++14、OpenCV4.2、Eigen3.3、Pangolin及OpenGL依赖，执行`python3 runtime/build.py --check --jobs 2`仅做静态检查；去掉`--check`构建，不会自动运行SLAM。模型使用YOLOv5 **v7.0**、FP32、原有阈值和坐标规则。权重、词典、TUM/Bonn图像/深度/GT均自行从原维护方取得，不随仓库分发。权重SHA及七序列关联列表SHA、相机配置见英文说明及configs；原始实验记录按论文真实安排向通讯作者合理请求。

运行接口`experiments/run_m3.py`接受数据、关联、词典、权重和输出路径，拒绝已有输出及身份不符输入；`evaluation/evaluate.py`复用冻结SE(3)/相邻输入RPE定义。分组消融与阈值源文件、原始分析/作图脚本分别在experiments、analysis。历史控制脚本依赖原始证据目录布局，不能将缺少原始记录的状态写成已经完成复现。M0/M3对照及MASK/BBOX和七组阈值均保持原设置，不搜索新最优值。

435次完整运行、431次全局可评价及70次阈值运行的统计关系保持不变；不把帧当独立重复，不拼接未融合地图，不隐去不利结果。完整系统计时与预计算公开方法的SLAM阶段计时分开解释。原计时环境可能有空闲检测服务，新的简化启动器不能直接声称相同显存/端到端边界。

固定Tag：`m3-applied-intelligence-v1.0.1`。GPLv3及第三方逐文件声明见LICENSE和docs。代码公开不等于所有实验数据公开。本次整理只做静态、许可、哈希及发布检查，新增SLAM和求解器实验均为0。

消融复现的正确编译、原始语义服务和动态库选择见[专项说明](docs/ABLATION_BUILD_AND_LAUNCH.md)。不要用基础run_m3.py选择变体：它优先基础库，且其mask单输出服务不能供MASK/BBOX双区域变体使用。说明采用已有原生驱动和原始服务，不修改启动器或科研源码，不执行新实验。
