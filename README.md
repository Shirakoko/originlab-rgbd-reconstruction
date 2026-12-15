# 游戏 RGB-D 静态场景重建与导演台灰模

同一段游戏实录可以生成两种用途不同的场景。**重建粗模**把多帧深度合成一张网格，用于检查相机拍到了哪些表面、哪里还有缺面。**导演台灰模**用盒体、圆柱和台阶表示场景中的主要物体，便于调整走位和构图。它按场景布局独立生成，不是粗模去色或降面的结果。

## 同机位视频对比

两版均取自原始录屏第 0–719 帧（12 秒，60 fps）。左侧为原始画面，右侧为固定模型沿原相机轨迹的渲染结果。第 360 帧（00:06）同时包含前景圆桌、后方祭台及两者之间的通道，可作为对照两种表示的参考帧。

> 实录视频和模型仅供获授权的本机内部评估，不随 Git 分发。仓库提供可独立播放的[合成场景对比视频](docs/figures/sequence-labelled-comparison.mp4)。若阅读器不支持内嵌播放，可使用下方 MP4 链接。

### 原始录屏与重建粗模

<video controls muted playsinline preload="none" width="100%" aria-label="原版与重建粗模的同机位对比" poster="outputs/reconstruction/origin-d5389-0000-0719/comparison_poster.jpg">
  <source src="outputs/reconstruction/origin-d5389-0000-0719/original_vs_reconstruction.mp4" type="video/mp4">
</video>

[播放粗模对比（MP4）](outputs/reconstruction/origin-d5389-0000-0719/original_vs_reconstruction.mp4) · [第 6 秒对照图](outputs/reconstruction/origin-d5389-0000-0719/comparison_poster.jpg) · [粗模 GLB](outputs/reconstruction/origin-d5389-0000-0719/mesh.glb)

粗模包含 **449,999 个三角面**。圆桌边缘和台阶高差在原机位下仍可辨认；地砖纹理由顶点颜色近似，细节较原片模糊。深色背景表示射线未命中网格。

### 原始录屏与导演台灰模

<video controls muted playsinline preload="none" width="100%" aria-label="原版与导演台灰模的同机位对比" poster="outputs/reconstruction/origin-d5389-director/same-camera.jpg">
  <source src="outputs/reconstruction/origin-d5389-director/director-replay.mp4" type="video/mp4">
</video>

[播放灰模对比（MP4）](outputs/reconstruction/origin-d5389-director/director-replay.mp4) · [第 6 秒对照图](outputs/reconstruction/origin-d5389-director/same-camera.jpg) · [灰模 GLB](outputs/reconstruction/origin-d5389-director/director.glb) · [全场轴测图](outputs/reconstruction/origin-d5389-director/stage-plan.jpg)

灰模包含 **8 组、50 个可独立编辑的体块，共 1,336 个三角面**。圆柱体表示桌面，地台和阶梯表示祭台；模型保留镜头中的相对尺寸、位置和遮挡关系，不包含砖缝、火焰或角色。地面米格仅用于回放时判断尺度。

## 重建与布景流程

两版的**建模方法不同，回放原理相同**。以圆桌为例，粗模通过深度观测估计桌面的位置和轮廓；灰模则先在布局文件里指定一个扁圆柱，再由代码生成桌面。

| 建模路径 | 形状来源 | 模型生成 |
| --- | --- | --- |
| 重建粗模 | 多帧深度中反复观测到的静态表面 | Open3D 融合深度（TSDF），再用 Marching Cubes 提取三角网格。 |
| 导演台灰模 | 本案例由 Codex 参照原片轮廓和深度测量，将部件形状、尺寸和位置写入布局文件 | 建模脚本读取布局，用 trimesh 生成部件并导出分组 GLB。 |

**共用回放流程：** 固定模型 → 沿原相机轨迹发射像素射线 → 用 Open3D 找到最近的表面 → 为该像素着色，与同帧原片并排显示。两版在着色时才有区别：粗模使用网格顶点的颜色，灰模使用灰色材质、光照与阴影。

```mermaid
flowchart TD
    A["RGB、深度、相机内参与位姿"] --> B["帧同步与深度尺度标定"]
    B --> C["深度反投影至世界坐标系"]
    C --> D["跨视角静态观测筛选"]
    D --> E["Open3D：TSDF 融合与粗模提取"]
    D --> P["可选点云：体素降采样与离群过滤"]
    C --> F["参照原片与测量结果编写布局"]
    F --> G["trimesh：灰模体块生成与分组"]
    E --> H["Open3D：原机位射线求交"]
    G --> H
    H --> I["与同帧录屏对比"]
```

### 深度标定、反投影与静态观测筛选

![观测预处理：A，视频帧按元数据关联位姿键，并将相对深度标定为米；B，像素射线与轴向深度平面相交确定空间点；C，对比邻帧的观测深度与预测深度，区分支持、遮挡和自由空间冲突。](docs/figures/rgbd-observation-geometry.svg)

1. **对齐帧号，确定深度尺度。** 每张深度图都要匹配采集时的相机位置和朝向（位姿）。本例的 720 个视频帧只引用了 511 个不同的相机帧编号，不能直接用视频帧号查位姿。脚本先剔除无效深度码、还原对数编码，再利用已知的相机移动距离和图像特征的跨帧位移估计尺度。这个换算只适用于本次实录。
2. **把像素放回三维空间。** 相机内参 `K` 决定像素 `(u, v)` 的观察方向，深度 `Z` 给出表面沿光轴的距离。先算相机坐标 `p_cam = Z · K⁻¹ · [u, v, 1]ᵀ`，再用该帧的旋转和平移得到世界坐标 `p_world = R · p_cam + t`。这样，从不同机位看到的同一张桌子就能在同一坐标系里比较。
3. **筛选静态表面。** 把候选点投回前后第 2、6 帧，比较它预计出现的深度与实际深度。两者接近，表示该帧支持这个点；实际表面更近，可能只是被前景遮住；实际表面明显更远，则说明候选点所在位置本应是空的。本例只保留至少两个不同相机帧编号支持、且没有冲突的点。合成样例有实例掩码，可直接按标注排除移动前景。

### Open3D 多帧 TSDF 融合与表面提取

![TSDF 融合原理：A，沿相机光轴标出观测表面前后的距离符号与截断边界；B，两个机位更新同一世界体素；C，在立方单元的三条异号边上插值并连接成三角面。](docs/figures/tsdf-volume-fusion.svg)

**A · 单帧观测：表面在哪里。** Open3D 把空间分成小格（体素），记录各处在观测表面的前方还是后方。沿图 A 的相机光轴，若桌面深度为 3.0 m，2.9 m 处的距离差就是 +0.1 m，3.1 m 处则是 −0.1 m。TSDF（截断符号距离场）按截断距离 μ 将这些差值归一化；桌面后方超过 μ 的区域不由这一帧更新。负值只是表面附近的估计，不表示相机看到了桌子内部。

**B · 多帧融合：更新同一个位置。** 相机移动后，Open3D 根据新机位把同一体素 X 投影到新的深度图，按权重更新已有估计。例如，两帧给出的归一化距离为 +0.20 和 +0.40，等权平均就是 +0.30。本例的小格边长为 **12 cm**，决定采样有多细；截断距离 **μ = 48 cm**，与相机的最大测距 **40 m** 是两个不同参数。

**C · 零等值面提取。** `extract_triangle_mesh()` 使用 Marching Cubes 检查每个立方单元八个角的 TSDF 值。图 C 示出其中一种情形：只有一个角为负，与之相邻的三条边均发生符号变化。算法在这三条边上分别插值求零点，再将三个零点连接成一个三角面。相邻单元的面片构成网格。本例初次提取 **860,022 面**，经碎片清理和简化后导出 **449,999 面**；未观测到的背面不会自动补全。[TSDF 实现](src/reconstruction/tsdf.py) · [实录融合参数](outputs/reconstruction/origin-d5389-0000-0719/fusion.json)

### 可选输出：静态点云

![点云分支：同一世界网格内的原始采样点聚合为各体素的质心；过滤邻域距离异常的点后，保留离散空间样本。](docs/figures/static-cloud-sampling.svg)

点云保留的是离散的三维点。脚本把同一小格中的采样合并为一个平均位置，再用 Open3D 去掉与周围点距离异常的样本。点云适合检查位置、尺度和采样密度；它与 TSDF 网格并行生成，不是粗模或灰模的输入。[点云实现](src/reconstruction/fusion.py)

### 导演台灰模的参数化建模

![灰模建模：根据轮廓和深度确定圆桌的半径与标高，在 YAML 中指定桌面的形状、尺寸与位置，再由 trimesh 生成保留桌面和桌柱层级的 GLB。](docs/figures/director-primitive-layout.svg)

**选形发生在编写布局时。** 本次实录中，Codex 查看了不同机位下的画面，并用深度估计地标的位置和尺寸，据此将前景圆桌的桌面指定为扁圆柱、挡墙指定为长方体、入口楼梯指定为阶梯体。这些选择保存在[实录布局文件](data/v4/case-d5389/director-layout.yaml)（授权本机）；用户不需要逐件选择。当前程序没有从新录屏中自动识别或拟合这些形状的步骤。

**生成网格由代码自动完成。** [导出器](src/reconstruction/blockout.py)读取每个部件的 `shape`（形状）、`size`（尺寸）和 `at`（位置）。例如，上图的[公开示例](configs/director-example.yaml)写的是 `shape: cylinder`、`size: [1.1, 0.12]`：代码就生成半径 1.1 m、厚 0.12 m 的桌面。桌面和桌柱分开导出，可以单独移动。重复运行会重建配置中指定的体块，不会重新判断桌面是圆是方。

### 原机位回放与可见性计算

![同机位回放：A，相机射线先命中桌面而非地面；B，从可见地面点朝光源发出的阴影射线被桌面阻挡；C，按同一帧号并置原片与模型渲染。](docs/figures/camera-ray-review.svg)

回放时模型不动，只有相机沿录制轨迹移动。对每个像素，Open3D 的 `cast_rays()` 找出视线最先碰到的三角面。图 A 中，视线先碰到桌面，所以这个像素显示桌面，而不是后面的地面。这一步对两版模型相同。

区别在**命中后如何着色**：粗模根据命中位置混合三角形三个顶点的颜色；灰模结合表面朝向和光照计算灰度，并用 `test_occlusions()` 检查通向光源的射线是否被挡住（图 B）。最后，两版都将结果与同帧原片并排显示（图 C），不把原片当作模型贴图。[粗模回放脚本](data/v4/case-d5389/compare_video.py) · [灰模回放脚本](data/v4/case-d5389/director_review.py)（授权本机）

## 环境配置与示例复现

以下命令适用于 Windows PowerShell 和 Python 3.11，在仓库根目录执行。两组示例均不依赖授权实录。

```powershell
uv venv --python 3.11 .venv
$p = ".\.venv\Scripts\python.exe"
uv pip install --python $p -r requirements-dev.txt

# 路径 A：生成带实例掩码的合成序列，融合为点云和网格
if (-not (Test-Path 'data/sequence-labelled')) {
    & $p -m scripts.reconstruct demo sequence --out data/sequence-labelled --with-instances
}
& $p -m scripts.reconstruct run --session data/sequence-labelled --no-view

# 路径 B：直接从布局导出一个可编辑的小舞台，不运行深度融合
& $p -m scripts.reconstruct blockout --layout configs/director-example.yaml --out outputs/director-example.glb
```

未安装 uv 时，可通过 `py -3.11 -m venv .venv` 创建虚拟环境，再使用虚拟环境的 Python 执行 `-m pip install -r requirements-dev.txt`。通用 `run` 默认输出到 `outputs/reconstruction/<Session名>`，重名时自动加编号；省略 `--no-view` 可打开交互式查看器。灰模导出不覆盖已有 GLB，重复运行须指定新文件名。PLY 使用本地右手坐标系，+Z 向上；两版 GLB 均为 +Y 向上。

| 主题 | 参考资料 |
| --- | --- |
| RGB-D 数据接入 | [数据契约、命令与诊断手册](docs/reconstruction.md) · [连续序列字段配置](configs/sequence.yaml) |
| 算法实现与测试 | [反投影](src/reconstruction/geometry.py) · [时序筛选](src/reconstruction/dynamics.py) · [TSDF](src/reconstruction/tsdf.py) · [测试集](tests/)（`& $p -m pytest -q`） |
| 授权实录复现 | [粗模案例与离线缓存重建](outputs/reconstruction/origin-d5389-0000-0719/README.md) · [灰模布局与导出说明](outputs/reconstruction/origin-d5389-director/README.md)。实录的尺度标定和相机键关联由案例适配器完成，不属于通用 `run` 的默认流程。 |

## 数据许可与使用范围

[Origin Lab Game Recordings v4](https://huggingface.co/datasets/originlab/game-recordings-v4) 的实录、画面及衍生模型仅限获授权的内部评估，保存在 Git 忽略的 `data/`、`outputs/` 中；不得再分发或未经书面同意公开。该批样本及评估产物须在 **2027-01-14 前删除或停止使用**。`docs/figures/` 中随仓库分发的视频与预览帧来自项目自制的合成场景，算法示意图不含实录数据。
