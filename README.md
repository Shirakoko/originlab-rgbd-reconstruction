# 游戏 RGB-D 静态场景重建与点云基本体

同一段实录有两条独立的几何输出：**粗模和白模来自 TSDF；primitive 直接来自多帧融合点云上的 [pyRANSAC-3D 0.7.0](https://github.com/leomariga/pyRANSAC-3D) 拟合。** 白模只出现在对照栏，不参与 primitive 拟合。两支视频均对应原片第 0–719 帧，12 秒、60 fps；可停在 00:06（帧 360）比较前景圆桌、台阶和通道。

> 实录仅限获授权的本机内部评估，不随 Git 分发。普通克隆可观看[合成场景演示](docs/figures/sequence-labelled-comparison.mp4)。

### 一：原版｜彩色粗模｜白模

<video controls muted playsinline preload="none" width="100%" aria-label="原版、彩色粗模与同几何白模" poster="outputs/reconstruction/origin-d5389-triptychs/original-rough-white.jpg">
  <source src="outputs/reconstruction/origin-d5389-triptychs/original-rough-white.mp4" type="video/mp4">
</video>

[播放三栏视频一](outputs/reconstruction/origin-d5389-triptychs/original-rough-white.mp4) · [第 6 秒对照图](outputs/reconstruction/origin-d5389-triptychs/original-rough-white.jpg) · [彩色粗模 GLB](outputs/reconstruction/origin-d5389-0000-0719/mesh.glb) · [白模 GLB](outputs/reconstruction/origin-d5389-triptychs/rough-white.glb)

中、右两栏使用同一份几何。中栏显示重建顶点色；右栏移除顶点色和贴图，使用统一哑光白材质，以光照显示起伏。两栏的轮廓、孔洞和遮挡几何不变。

### 二：原版｜白模｜点云 RANSAC 基本体

<video controls muted playsinline preload="none" width="100%" aria-label="原版、白模与 pyRANSAC-3D 有界平面" poster="outputs/reconstruction/pyransac-final-video/original-white-pyransac.jpg">
  <source src="outputs/reconstruction/pyransac-final-video/original-white-pyransac.mp4" type="video/mp4">
</video>

[播放点云 primitive 视频](outputs/reconstruction/pyransac-final-video/original-white-pyransac.mp4) · [第 6 秒对照图](outputs/reconstruction/pyransac-final-video/original-white-pyransac.jpg) · [基本体 GLB](outputs/reconstruction/pyransac-model/primitives.glb) · [视频校验](outputs/reconstruction/pyransac-final-video/review.json)

右栏只渲染 **309 个有界平面**（8,894 个三角面），按各自支持点裁边，没有三角粗模或纹理混入。这次实录没有通过筛选的圆盘或圆柱；桌面可能由多片平面表示，不是识别出的完整桌子。深色背景是未命中，不代表那里一定是空的。

## 两条重建路径

```mermaid
flowchart LR
    A["已标定深度 + 相机位姿"] --> B["反投影、跨视角静态筛选"]
    B --> C["体素点云、去噪、法线估计"]
    C --> D["pyRANSAC-3D：全局及局部拟合、支持点分组"]
    D --> E["裁定边界，按整组首命中深度筛选 → primitive"]
    B --> T["TSDF 融合 → 彩色粗模"]
    T --> W["同几何换材质 → 白模"]
```

### 深度标定、反投影与静态观测筛选

![观测预处理：A，视频帧按元数据关联位姿键，并将相对深度标定为米；B，像素射线与轴向深度平面相交确定空间点；C，对比邻帧的观测深度与预测深度，区分支持、遮挡和自由空间冲突。](docs/figures/rgbd-observation-geometry.svg)

1. **对齐帧号，确定深度尺度。** 每张深度图都要匹配采集时的相机位置和朝向（位姿）。本例的视频帧会复用相机帧编号，不能直接用视频帧号查位姿。脚本先剔除无效深度码、还原对数编码，再利用已知的相机移动距离和图像特征的跨帧位移估计尺度。这个换算只适用于本次实录。
2. **把像素放回三维空间。** 相机内参 `K` 决定像素 `(u, v)` 的观察方向，深度 `Z` 给出表面沿光轴的距离。先算相机坐标 `p_cam = Z · K⁻¹ · [u, v, 1]ᵀ`，再用该帧的旋转和平移得到世界坐标 `p_world = R · p_cam + t`。这样，从不同机位看到的同一张桌子就能在同一坐标系里比较。
3. **筛选静态表面。** 把候选点投回前后第 2、6 帧，比较它预计出现的深度与实际深度。两者接近，表示该帧支持这个点；实际表面更近，可能只是被前景遮住；实际表面明显更远，则说明候选点所在位置本应是空的。本例只保留至少两个不同相机帧编号支持、且没有冲突的点。合成样例有实例掩码，可直接按标注排除移动前景。

### Open3D 多帧 TSDF 融合与表面提取

![TSDF 融合原理：A，沿相机光轴标出观测表面前后的距离符号与截断边界；B，两个机位更新同一世界体素；C，在立方单元的三条异号边上插值并连接成三角面。](docs/figures/tsdf-volume-fusion.svg)

**A · 单帧观测：表面在哪里。** Open3D 把空间分成小格（体素），记录各处在观测表面的前方还是后方。沿图 A 的相机光轴，若桌面深度为 3.0 m，2.9 m 处的距离差就是 +0.1 m，3.1 m 处则是 −0.1 m。TSDF（截断符号距离场）按截断距离 μ 将这些差值归一化；桌面后方超过 μ 的区域不由这一帧更新。负值只是表面附近的估计，不表示相机看到了桌子内部。

**B · 多帧融合：更新同一个位置。** 相机移动后，Open3D 根据新机位把同一体素 X 投影到新的深度图，按权重更新已有估计。例如，两帧给出的归一化距离为 +0.20 和 +0.40，等权平均就是 +0.30。本例的小格边长为 **12 cm**，决定采样有多细；截断距离 **μ = 48 cm**，与相机的最大测距 **40 m** 是两个不同参数。

**C · 零等值面提取。** `extract_triangle_mesh()` 使用 Marching Cubes 检查每个立方单元八个角的 TSDF 值。图 C 示出其中一种情形：只有一个角为负，与之相邻的三条边均发生符号变化。算法在这三条边上分别插值求零点，再将三个零点连接成一个三角面。相邻单元的面片构成网格，再经碎片清理和简化后导出；未观测到的背面不会自动补全。[TSDF 实现](src/reconstruction/tsdf.py) · [实录融合参数](outputs/reconstruction/origin-d5389-0000-0719/fusion.json)

### 从点云直接检测 primitive

![点云聚合：同一体素内的观测合并为质心，再过滤离群点。](docs/figures/static-cloud-sampling.svg)

1. **融合 XYZ。** 85,750,680 次静态深度观测按 12 cm 体素聚合并去除统计离群点，得到 **1,052,168 个点**。拟合器接收位置而非网格。可靠的局部法线仅用于核对内点；不因缺法线就丢弃输入点。[点云](outputs/reconstruction/pyransac-xyz/points.ply) · [融合记录](outputs/reconstruction/pyransac-xyz/cloud.json)
2. **提取候选。** 用 `pyransac3d.Plane.fit` 提出平面、按内点细化，再按投影点的连通区域分组。全局检测之后，在两轮错位的局部网格中补小结构；第一轮还对条件合适的簇尝试 `Cylinder.fit`。本例点面容差 0.065 m、栅格 0.22 m、最小支持数 90、种子 27，得到 1,370 个平面候选，169,993 个点未分配。[拟合记录](outputs/reconstruction/pyransac-fit/fit.json)
3. **限定几何边界。** 从支持点在平面上的占据轮廓生成多边形，保留可分辨的孔洞，再对多边形三角化；不以一个外接矩形跨过整片空区。对足够紧凑的轮廓单独用 `Circle.fit` 测试圆周，须同时满足边缘支持度和面积重合度才改用圆盘。点云太稀或边缘有噪声时仍可能产生碎片、填掉小孔。
4. **选整组模型。** 在 35 个机位先剔除缺少支持或前方冲突过多的候选，再逐个加入能改善整组首命中深度得分的候选。只考虑每条射线最先碰到的表面；新增错误前遮挡会扣分。[输出参数](outputs/reconstruction/pyransac-model/parameters.json)

**效果及局限。** 对另外 34 个机位的 172,011 个有效深度样本，吻合 130,258（75.7%）、错误前遮挡 17,999（10.5%）、未命中 5,310（3.1%）。比此前 qRANSAC_SD 版本的深度吻合率高（63.9%），但前遮挡也更多（此前 5.2%）。在第 360 帧，桌面邻域吻合样本从 3,386 增到 4,332，台阶邻域错误前遮挡从 57 增到 1,732。这里比较的是固定像素窗口，不是物体标注；复核机位未参与候选筛选，但仍在点云融合片段中。[全场复核](outputs/reconstruction/pyransac-model/depth-check.json) · [局部对照](outputs/reconstruction/pyransac-review-regions/regions.json)

### 原机位回放

![同机位回放：射线先命中的表面决定像素内容，阴影射线决定光源遮挡。](docs/figures/camera-ray-review.svg)

左栏来自原始 RGB；白模按原机位渲染。视频二右栏只加载点云 primitive GLB，使用侧光和地面米格，未命中不补图。编码后逐帧回读，核对尺寸、时间戳、三栏缩略图，并与视频一的原片和白模两栏比较。[回放脚本](scripts/d5389_review.py)

## 环境与复现

Windows PowerShell、Python 3.11，从仓库根目录运行。每次导出使用新的输出目录。

```powershell
uv venv --python 3.11 .venv
$p = ".\.venv\Scripts\python.exe"
uv pip install --python $p -r requirements-dev.txt
```

**普通克隆：合成点云 → primitive。** 如已有融合点云，直接从 `fit-cloud` 开始。输入必须是米制、+Z 向上的点 PLY，不要求自带法线；拒绝含三角面的 PLY。输出支持标签与输入点顺序一致。若 `run` 给输出目录加了编号，请调整点云路径。

```powershell
if (-not (Test-Path 'data/sequence-labelled')) {
    & $p -m scripts.reconstruct demo sequence --out data/sequence-labelled --with-instances
}
& $p -m scripts.reconstruct run --session data/sequence-labelled --no-view
& $p -m scripts.reconstruct fit-cloud --cloud outputs/reconstruction/sequence-labelled/v0.04_t0.12/points.ply --epsilon 0.025 --cell 0.10 --min-support 60 --out outputs/sequence-point-fit
& $p -m scripts.reconstruct make-primitives --fit outputs/sequence-point-fit --out outputs/sequence-point-primitives
& $p -m pytest -q
```

不传 `--views` 则只生成几何，不声称做过深度筛选。提供注册深度时，NPZ 中应包含米制轴深 `depth_m[N,H,W]`、整数像素中心内参 `K[3,3]`、相机到 ENU 的变换 `T_world_camera[N,4,4]` 和不重复的 `frame_ids[N]`。体素、邻域和检测阈值需要随场景尺度、密度和噪声调整。

**授权本机：复现视频二。** 以下命令依赖已校验的本地实录前缀、案例标定和原机位轨迹；视频一用于校验共用的原片、白模两栏。前两步不读取粗模几何。输出到新目录以免覆盖当前成片。

```powershell
& $p scripts/d5389_point_primitives.py cloud --out outputs/rerun-cloud
& $p -m scripts.reconstruct fit-cloud --cloud outputs/rerun-cloud/points.ply --epsilon 0.065 --cell 0.22 --min-support 90 --seed 27 --out outputs/rerun-fit
& $p scripts/d5389_point_primitives.py stage --fit outputs/rerun-fit --out outputs/rerun-primitives
& $p scripts/d5389_review.py --primitives outputs/rerun-primitives --out outputs/rerun-video
```

[RGB-D 数据契约与诊断](docs/reconstruction.md) · [实录标定及缓存说明](outputs/reconstruction/origin-d5389-0000-0719/README.md) · [点云检测入口](src/reconstruction/cloud_fit.py) · [基本体生成](src/reconstruction/point_primitives.py)

## 数据许可与使用范围

[Origin Lab Game Recordings v4](https://huggingface.co/datasets/originlab/game-recordings-v4) 的实录、画面及衍生模型仅限获授权的内部评估，保存在 Git 忽略的 `data/`、`outputs/` 中；不得再分发或未经书面同意公开。该批样本及评估产物须在 **2027-01-14 前删除或停止使用**。`docs/figures/` 中随仓库分发的视频与预览帧来自项目自制的合成场景，算法示意图不含实录数据。

检测库 pyRANSAC-3D 使用 [Apache-2.0 许可](https://github.com/leomariga/pyRANSAC-3D/blob/master/LICENSE)，与实录数据的许可分开。
