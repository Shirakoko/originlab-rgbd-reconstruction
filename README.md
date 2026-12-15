# 基于 Origin Lab Game Recordings v4 的 3D 场景重建

本项目以 [Origin Lab Game Recordings v4](https://huggingface.co/datasets/originlab/game-recordings-v4) 为数据源，利用游戏实录中的 RGB、已标定的深度图和逐帧相机位姿，重建静态三维场景。本文以经过标定的 d5389 片段展示实录结果，并提供仓库自带的合成示例来复现流程。

通过筛选的静态深度观测用于两条独立的重建路线：

| 输出 | 生成方式 |
| --- | --- |
| TSDF 网格（彩色粗模、白模） | 使用 [Open3D](https://www.open3d.org/) 融合多帧深度并提取三角网格。案例粗模使用配准后的 RGB 生成顶点色；白模保留同一网格，移除顶点色并改用统一的哑光白材质。 |
| 点云基本体 | 将静态观测聚合为点云，用 [pyRANSAC-3D 0.7.0](https://github.com/leomariga/pyRANSAC-3D) 拟合平面和圆柱候选，再按支持点确定有限边界。有配准深度时可进一步筛选。 |

## 对照视频

以下两支视频均为 d5389 实录的输入视角回放，覆盖原片第 0–719 帧（12 秒，60 fps）。每帧三栏按同一时刻和相机位姿对齐。第 360 帧（00:06）可用于对比前景圆桌、台阶和通道。实录视频和模型仅在授权工作区本地提供；仓库内可查看后文的合成场景示例。

### 视频一：原片、彩色粗模、白模

彩色粗模和白模具有相同的几何、轮廓和孔洞。中栏直接显示网格顶点色，右栏以中性光照呈现表面形状。

<video controls muted playsinline preload="none" width="100%" aria-label="原片、彩色粗模与同一网格的白模" poster="outputs/reconstruction/origin-d5389-triptychs/original-rough-white.jpg">
  <source src="outputs/reconstruction/origin-d5389-triptychs/original-rough-white.mp4" type="video/mp4">
</video>

[播放视频一](outputs/reconstruction/origin-d5389-triptychs/original-rough-white.mp4) · [第 6 秒](outputs/reconstruction/origin-d5389-triptychs/original-rough-white.jpg) · [彩色粗模 GLB](outputs/reconstruction/origin-d5389-0000-0719/mesh.glb) · [白模 GLB](outputs/reconstruction/origin-d5389-triptychs/rough-white.glb)

### 视频二：原片、白模、点云基本体

右栏仅渲染本例导出的 **370 个有界平面，共 10,890 个三角面**。每个平面表示一组共面支持点覆盖的区域。深色背景表示视线落在基本体的覆盖范围之外，对应空间的状态仍是未知。

<video controls muted playsinline preload="none" width="100%" aria-label="原片、白模与点云拟合的有界平面" poster="outputs/reconstruction/pyransac-final-video/original-white-pyransac.jpg">
  <source src="outputs/reconstruction/pyransac-final-video/original-white-pyransac.mp4" type="video/mp4">
</video>

[播放视频二](outputs/reconstruction/pyransac-final-video/original-white-pyransac.mp4) · [第 6 秒](outputs/reconstruction/pyransac-final-video/original-white-pyransac.jpg) · [基本体 GLB](outputs/reconstruction/pyransac-matte-tuned-model/primitives.glb) · [视频校验](outputs/reconstruction/pyransac-final-video/review.json)

## 重建流程

<img src="docs/figures/reconstruction-paths.svg" width="100%" alt="重建路线总览：两路共用筛选后的静态深度观测。TSDF 路线生成粗模与白模，点云路线独立拟合有界基本体。">

### 1. 深度反投影与静态筛选

这一步为两条重建流程准备共同的静态深度观测。反投影解决「每个像素测到的表面在三维空间的哪里」，让不同帧中观测到的同一张桌子对齐；静态筛选解决「哪些观测可以一起融合」，减少人物或其他运动物体留下的重影。

<a href="docs/figures/rgbd-observation-geometry.svg"><img src="docs/figures/rgbd-observation-geometry.svg" width="100%" alt="RGB-D 观测几何：帧与位姿对齐、像素反投影及邻帧深度判定。"></a>

**帧对齐与尺度标定。** d5389 案例按相机帧键关联深度和位姿，多个视频帧可以共用同一相机帧键。案例适配器将有效深度码做逆对数解码，再结合相机遥测位移和跨帧图像特征，估计本段实录的米制尺度。其他实录需单独标定。

**反投影。** 用相机内参 `K` 将像素 `(u, v)` 转换为射线方向。轴向深度 `Z` 表示点沿相机光轴方向的坐标：

```text
p_cam   = Z · K⁻¹ · [u, v, 1]ᵀ
p_world = R · p_cam + t
```

`R` 和 `t` 分别是相机到世界坐标系的旋转和平移。

**静态筛选。** d5389 案例将候选点重投影到前后第 2、6 帧，选择其他相机帧键作为参照，每个帧键比较一次。深度差在 `0.18 m + 0.025 × Z` 内记为支持，其中 `Z` 为重投影后的预测轴向深度。观测明显更近时，候选点可能被遮挡，视为未知；观测明显更远时，说明这一位置与邻帧观测冲突。候选点通过筛选须同时满足两个条件：获得至少两个不同相机帧键的支持，且冲突数为零。

通用 `run` 按已审核的字段映射中声明的动态处理方式执行。下文的合成示例使用配准的实例掩码，仅保留静态标签；若配置为时序筛选，默认参照前后第 1、4 帧，容差为 `0.035 m + 0.01 × Z`。

### 2. TSDF：从多帧深度到彩色粗模

粗模直接融合逐帧静态深度；融合点云则聚合同一批观测中的三维点。生成粗模时，程序把筛选保留的深度值写回对应像素，再将这张深度图和该帧相机位姿交给 Open3D。这样既保留了表面的位置，也保留了观测方向。

<a href="docs/figures/tsdf-volume-fusion.svg"><img src="docs/figures/tsdf-volume-fusion.svg" width="100%" alt="TSDF 示意：用单帧深度判断表面位置，融合多帧估计，再从正负交界处提取三角面。"></a>

**A · 用一帧深度标出表面前后。** Open3D 把场景划分成三维网格，每个小格称为体素。以桌面为例，沿相机看向桌面的视线，体素比桌面更靠近相机时记为正，刚越过桌面时记为负，两者的交界就是这帧估计的桌面位置。负值是表面后方的距离估计，更新仅限紧邻表面的一小段。这种带符号、限制更新范围的距离表示称为 TSDF（截断符号距离场）。

**B · 把不同机位的观测融到同一网格。** 相机移动时，体素网格固定在世界坐标系中。不同帧观测到同一片桌面时，会更新同一批体素；同一体素的有效距离估计取平均，以减弱单帧测量波动。换一个角度后新看到的表面，也会写入这份网格。

**C · 从融合结果提取三角网格。** 融合完成后，Marching Cubes 检查相邻体素。如果一条网格边的两端一正一负，就用两端的距离估计找出边上为零的位置，作为网格顶点。算法再按每个网格单元内的正负分布连接这些顶点，形成三角面。清理碎片并按配置简化网格后，就得到粗模。粗模的覆盖取决于实际观测，遮挡和背面可能留有缺口。

有与深度对齐的 RGB 时，Open3D 会在融合深度的同时累计颜色，并在提取网格时写为顶点色，得到**彩色粗模**。**白模**沿用同一网格，以统一白材质呈现。体素大小、截断距离等具体参数见[案例融合记录](outputs/reconstruction/origin-d5389-0000-0719/fusion.json)，实现见 [TSDF 模块](src/reconstruction/tsdf.py)。

### 3. 从点云拟合基本体

这条流程直接从静态点云拟合，用**有明确边界的简单形状**概括局部结构，例如用平面表示墙面或台阶。

<img src="docs/figures/static-cloud-sampling.svg" width="100%" alt="静态点云生成：将同一体素内的观测聚合为质心，再剔除统计离群点。">

**A · 整理点云：减少重复观测和噪声。** 同一张桌面可能在多帧中被反复采样。程序把落在同一三维小格里的观测**合并为一个代表点**，取这些观测的平均位置，再剔除与周围点明显分离的离群点。这样得到更紧凑的点云，供后续拟合使用。[点云 PLY](outputs/reconstruction/pyransac-xyz/points.ply) · [聚合记录](outputs/reconstruction/pyransac-xyz/cloud.json)

**B · 拟合候选：找出哪些点属于同一个几何形状。** 程序用 RANSAC 反复从少量点拟合一个候选，再检查还有多少点贴合它；贴合的点称为**支持点**。先从整片点云找较大的平面，再把剩余点分区，补找台阶等局部结构，并在合适的区域尝试圆柱。位于同一平面但彼此分离的区域可拆为独立候选。[拟合记录](outputs/reconstruction/pyransac-fit/fit.json)

**C · 确定边界：用支持点限定形状的范围。** 拟合给出平面的位置和方向，支持点决定这片平面延伸到哪里。程序把支持点投到平面上，**沿点分布提取轮廓**，保留可分辨的孔洞，再把轮廓内的区域划分成三角面。与圆形足够吻合的轮廓可简化成圆盘；圆柱按支持点沿轴的分布确定高度，端盖由程序生成。

<img src="docs/figures/primitive-fitting-and-screening.svg" width="100%" alt="基本体拟合与筛选：先找出支持点，再沿点分布确定边界，最后比较候选的首次命中与实测深度。">

**D · 深度筛选：减少对原本可见表面的错误遮挡。** 提供配准深度时，程序先从多个机位检查单个候选与实测深度的吻合程度，再逐个加入能改善整体结果的候选。比较以相机视线**最先碰到的表面**为准：如果新加入的基本体明显挡在实测表面前方，就会降低整组得分。仅提供点云时，可以直接导出成功生成边界的候选。[导出参数](outputs/reconstruction/pyransac-matte-tuned-model/parameters.json)

**E · 复核结果：检查其他机位上的表现。** d5389 案例先选一组机位筛选候选，再**从其余机位中选一组复核**，检查深度吻合、错误遮挡和视线落空的情况。最终版缩小了平面边缘的外扩范围。相比早期版，复核中的深度吻合率提高，错误遮挡减少。两组机位均来自生成点云的同一段实录，结果的适用范围是片段内的深度一致性。[早期评估记录](outputs/reconstruction/qransac-vs-pyransac/comparison.json) · [最终复核记录](outputs/reconstruction/pyransac-matte-tuned-model/depth-check.json)

### 4. 相机轨迹复用、原机位渲染与视频校验

相机路径来自实录中的位置和朝向记录。回放时按这些记录**复现原机位**；跨帧图像特征则用于前面的深度尺度标定。

**读取位姿，让相机和模型处在同一坐标系。** d5389 从实录的位姿表读取相机位置和朝向。程序把位置换算为米，以起始相机位置为原点，再按实录的坐标轴约定转换位置和朝向，得到重建坐标系中的相机位姿。

**按帧对齐，让每帧使用原来对应的机位。** 逐帧深度元数据记录了该帧对应的相机帧键。程序按「视频帧号 → 相机帧键 → 相机位姿」查表，并把结果写入[逐帧轨迹](outputs/reconstruction/origin-d5389-0000-0719/trajectory.csv)。共用同一相机帧键的视频帧直接复用记录的位姿。

<img src="docs/figures/camera-ray-review.svg" width="100%" alt="原机位渲染：相机射线确定可见面，光照射线检测遮挡。">

**沿原路径渲染，在同一视角下比较。** 回放脚本按原片帧序读取轨迹，使用与输出分辨率匹配的相机内参，从对应的位置和朝向渲染固定模型。这样可以逐帧比较轮廓、遮挡和缺失区域。每个像素取相机视线最先碰到的表面：彩色粗模显示插值后的顶点色，白模和基本体按表面朝向和光源遮挡计算明暗。视线落空的像素保留背景色。

**编码后校验，确认各栏逐帧对齐。** 程序逐帧解码成片，核对帧数、分辨率、时间戳及各栏缩略图；视频二还会和视频一核对共用的原片及白模。校验范围是成片与输入的时间和画面对齐。[回放脚本](scripts/d5389_review.py)

## 环境与复现

以下命令在仓库根目录运行，环境为 Windows PowerShell、Python 3.11 和 `uv`。`requirements-dev.txt` 包含生成合成数据和运行测试所需的依赖。

```powershell
uv venv --python 3.11 .venv
$p = ".\.venv\Scripts\python.exe"
uv pip install --python $p -r requirements-dev.txt
```

### 合成数据：运行仓库自带示例

默认 `run` 比较两组「体素边长 / TSDF 截断距离」：4 cm / 12 cm 和 8 cm / 24 cm。每组分别导出点云和网格，共用体素边长；截断距离仅用于 TSDF。下例使用 4 cm 组的点云，每次运行将产物写到新目录。

```powershell
$runDir = Join-Path 'outputs' ('readme-sequence-' + (Get-Date -Format 'yyyyMMdd-HHmmss'))
& $p -m scripts.reconstruct demo sequence --out "$runDir/sequence-labelled" --with-instances
& $p -m scripts.reconstruct run --session "$runDir/sequence-labelled" --out "$runDir/reconstruction" --no-view
& $p -m scripts.reconstruct fit-cloud --cloud "$runDir/reconstruction/v0.04_t0.12/points.ply" --epsilon 0.025 --cell 0.10 --min-support 60 --out "$runDir/fit"
& $p -m scripts.reconstruct make-primitives --fit "$runDir/fit" --out "$runDir/primitives"
```

`run` 的输出目录包含 `quality.md`，每组结果包含 `points.ply` 和 `mesh.glb`。`fit-cloud` 的输入为仅含点的米制 PLY，Z 轴向上，法线可选；其输出 `support.npz` 中的标签与输入点顺序一致。上例采用几何导出模式，`make-primitives` 生成 `primitives.glb` 和 `parameters.json`。可用 `& $p -m pytest -q` 运行测试。

[播放合成场景对照视频](docs/figures/sequence-labelled-comparison.mp4)

向 `make-primitives` 传入 `--views <文件.npz>` 可启用多视角筛选。文件应包含至少两个视图，每个视图使用唯一的帧编号和位姿：

- `depth_m[N,H,W]`：各视图的米制轴向深度，按同一内参配准。
- `K[3,3]`：所有视图共用的内参，采用整数像素中心约定。
- `T_world_camera[N,4,4]`：各帧从相机坐标系到本地东-北-天（ENU）坐标系的变换，与点云处于同一世界坐标系。
- `frame_ids[N]`：与深度和位姿顺序对应的帧编号。

`--footprint-pad` 控制平面轮廓的外扩量，以拟合栅格边长为单位，取值 0–1，默认 0.48。`--front-penalty` 是一次错误前遮挡相对一次正确命中的扣分权重，默认 2；仅在提供深度视图时可调。修改这两个参数可直接重用 `fit-cloud` 的输出。完整的坐标和配置约定见[重建手册](docs/reconstruction.md)。

### 授权本地工作区：复现 d5389 对照视频

以下步骤从已有的实录标定和参考产物开始。运行前请准备：

- `data/v4/case-d5389/`：授权 RGB 与深度片段、获取记录及案例适配器 `inspect_case.py`。
- `data/v4/samples/d5389dcf-d386-4f62-943c-478593f202cc/`：适配器读取的深度契约 `depth/decode_contract.json`、逐帧深度元数据 `depth/depth_meta.jsonl` 和位姿表 `tables/frames.parquet`。
- `outputs/reconstruction/origin-d5389-0000-0719/`：点云步骤用 `fusion.json`、`trajectory.csv`、`frames.csv` 核对位姿和逐帧静态样本数；生成视频一时使用 `mesh.ply` 和 `mesh.glb`。
- 视频二默认读取 `outputs/reconstruction/origin-d5389-triptychs/`，使用其中的视频一、白模 GLB 和 `review.json` 作为对照。

复现视频二：

```powershell
$caseRun = Join-Path 'outputs' ('readme-d5389-' + (Get-Date -Format 'yyyyMMdd-HHmmss'))
& $p scripts/d5389_point_primitives.py cloud --out "$caseRun/cloud"
& $p -m scripts.reconstruct fit-cloud --cloud "$caseRun/cloud/points.ply" --epsilon 0.065 --cell 0.22 --min-support 90 --seed 27 --out "$caseRun/fit"
& $p scripts/d5389_point_primitives.py stage --fit "$caseRun/fit" --footprint-pad 0.12 --out "$caseRun/primitives"
& $p scripts/d5389_review.py --primitives "$caseRun/primitives" --out "$caseRun/video-two"
```

如需从现有网格重新生成视频一，运行 `& $p scripts/d5389_review.py --out "$caseRun/video-one"`；随后可在视频二的渲染命令中用 `--reference "$caseRun/video-one"` 指定这份对照。

[实录标定与缓存说明](outputs/reconstruction/origin-d5389-0000-0719/README.md) · [点云拟合实现](src/reconstruction/cloud_fit.py) · [基本体导出实现](src/reconstruction/point_primitives.py)

## 数据许可与使用范围

[Origin Lab Game Recordings v4](https://huggingface.co/datasets/originlab/game-recordings-v4) 的实录、画面和衍生模型仅限已获授权的内部评估，保存在 Git 忽略的 `data/` 和 `outputs/` 目录中。不得再分发或未经书面同意公开。该批样本及评估产物须在 **2027-01-14** 前删除或停止使用。

`docs/figures/` 中的视频和预览帧来自项目自制的合成场景，算法示意图为独立绘制。

pyRANSAC-3D 代码采用 [Apache-2.0 许可](https://github.com/leomariga/pyRANSAC-3D/blob/master/LICENSE)；实录数据适用上面的授权条款。
