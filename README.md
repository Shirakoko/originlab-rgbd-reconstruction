# World Model Reconstruction｜游戏 RGB-D 静态场景重建

把游戏录制中的同步深度、相机内参和位姿变成可从新角度查看的静态点云或三角网格，再沿原相机轨迹渲染，与录屏逐帧对照。输入不是单独一个 MP4：**深度决定表面离相机多远，位姿决定不同帧里的表面如何拼在一起，RGB 为表面提供颜色，也用于检查投影是否对齐。**

## 1. 先看效果：原片与固定网格

**[播放 12 秒实录对比](outputs/reconstruction/origin-d5389-0000-0719/original_vs_reconstruction.mp4)** · [打开 3D 网格（GLB）](outputs/reconstruction/origin-d5389-0000-0719/mesh.glb) · [逐帧校验记录](outputs/reconstruction/origin-d5389-0000-0719/video_verification.json)

左边是原始游戏画面，右边是一张**固定的三角网格**：每一帧只移动相机，不重新生成场景。看第 6 秒的圆桌、台阶和铺装地面：桌面位置和台阶轮廓能对上，地砖纹理明显变糊，移动角色没有被当作静态模型保留下来。右侧暗底表示射线没有命中网格，不是用原片补出的背景。

<video controls muted playsinline preload="none" width="100%" poster="outputs/reconstruction/origin-d5389-0000-0719/comparison_poster.jpg">
  <source src="outputs/reconstruction/origin-d5389-0000-0719/original_vs_reconstruction.mp4" type="video/mp4">
</video>

| 对比 | 覆盖范围 | 适合看什么 |
| --- | --- | --- |
| [实录：12 秒主片](outputs/reconstruction/origin-d5389-0000-0719/original_vs_reconstruction.mp4) | 原片 0–12 秒，720 帧，60 FPS | 连续移动镜头下的空间布局和缺面。整段独立融合为 449,999 个三角面；两侧各为 480 × 270。 |
| [实录：1 秒诊断片](outputs/reconstruction/origin-d5389-300-359/original_vs_reconstruction.mp4) | 同一 Session 的 5–6 秒，60 帧，60 FPS | 仅用这 60 帧重建的另一份模型，不是主片剪辑。[点云](outputs/reconstruction/origin-d5389-300-359/points.ply) 和 [深度对照与报告](outputs/reconstruction/origin-d5389-300-359/quality.md) 可单独检查。 |
| [合成：可随仓库播放](docs/figures/sequence-labelled-comparison.mp4) | 100 帧，30 FPS，约 3.33 秒 | 比较原始 RGB 和 4 cm 体素网格；移动前景在左侧经过，却不会留在右侧静态场景里。 |

前两项只在有授权产物的本机可打开。若 Markdown 阅读器不支持内嵌视频，请用表中的 MP4 链接，或打开[真实录屏第 6 秒的左右对照图](outputs/reconstruction/origin-d5389-0000-0719/comparison_poster.jpg)；普通克隆请看第三项。

**合成样例：哪些颜色差异是几何误差？** 从左到右是 RGB、观测深度、网格深度和「网格 − 观测」残差。红色前景只在原始观测里，因此它在残差图上可见，不表示背景重建失败。

[![合成序列第 0、49、99 帧的 RGB、观测深度、网格深度和残差；点击播放同帧对比视频](docs/figures/sequence-labelled-preview.png)](docs/figures/sequence-labelled-comparison.mp4)

## 2. 技术路径：从录制数据到逐帧对比

```mermaid
flowchart LR
    A[RGB、深度、内参与位姿] --> B[按帧关联并核验尺度]
    B --> C[反投影到同一世界坐标系]
    C --> D[筛掉动态或缺少支持的观测]
    D --> P[按体素聚合点云]
    D --> M[TSDF 积分与网格提取]
    M --> R[沿原相机轨迹渲染]
    A -->|同帧 RGB| V[左右拼接与帧时间校验]
    R --> V
```

1. **先对齐，再谈几何。** 取深度栅格自身的针孔内参，以显示顺序读取 RGB 和深度。实录的第 `i` 帧用 `depth_meta[i].camera_frame` 关联帧表中的有效位姿，不把 RGB 帧号直接当作相机键。12 秒有 720 个画面，但只对应 511 个不同的相机帧键。
2. **把深度码变成有尺度的轴向距离。** 这个实录使用全范围 10-bit `log_sentinel_v3`，不能照搬合成样例的换算。案例适配器先按契约过滤无效码并逆对数，再利用已知相机平移和跨帧 RGB 特征轨迹拟合尺度，用不同时间段的轨迹检验重投影。所得尺度是**这条 Session 的估计**，不是官方通用公式，也不是物理测量真值。
3. **把相机看到的点放到同一个世界。** 对像素 `(u,v)` 和轴向深度 `Z`，先算 `p_cam = Z · K⁻¹ · [u,v,1]ᵀ`，再用逐帧 `T_world_camera` 变到本地世界系。实录从 1920 × 1080 降到 480 × 270 时同步缩放内参；RGB 与深度确认配准后才给点着色。
4. **先剔除前景，再融合背景。** 合成样例有实例掩码，可直接排除移动物体。实录没有可用实例真值，便把候选点投到前后第 2、6 帧：至少两个不同相机键的深度支持、且没有自由空间冲突才保留。更近的观测可能是遮挡，不算反证。主片中有 718 帧贡献了静态点，另两帧仍正常出现在视频里。
5. **点云和网格回答不同问题。** 点云按体素聚合观测位置、颜色，再做离群点过滤，适合检查采样和尺度。网格将深度积分到截断符号距离场（TSDF），用 Marching Cubes 提取零等值面，清除碎片后简化；它提供可渲染的连续表面。实录采用约 12 cm 体素、48 cm 截断带；1 秒案例同时导出点云和网格，12 秒主片导出网格。
6. **用固定模型回放，不把原片投到右侧。** 按原帧号取相机姿态，逐像素求射线与网格的首次交点，插值得到三角形顶点色；未命中保留暗底。与同帧 RGB 左右拼接为 H.264 后，重新解码每一帧，检查帧数、显示时间戳（PTS）和左右面板内容。这个检查验证视频没错帧，不验证几何绝对正确。

通用实现：[帧读取](src/dataset/session.py) · [反投影与坐标变换](src/reconstruction/geometry.py) · [静态筛选](src/reconstruction/dynamics.py) · [点云融合](src/reconstruction/fusion.py) · [TSDF 网格](src/reconstruction/tsdf.py)。实录的尺度标定、相机键关联和视频导出属于该案例的本地适配，不是通用 `run` 自动完成的步骤。

## 3. 验证：视频对齐、深度吻合、场景覆盖不是一回事

| 检查对象 | 结果 | 能说明什么 |
| --- | --- | --- |
| 12 秒主片：交付完整性 | 720/720 帧回读，60 FPS，12.000 秒 | 原片与网格按相同帧序播放；这是**输入视角回放**，不是未见视角测试。 |
| 实录相机与尺度标定 | 独立时间段的 14,657 个特征对应，重投影误差中位数 0.59 px（480 × 270） | 相机运动和估计深度可解释这段画面的位移；不能证明绝对几何精度。 |
| 1 秒模型：6 个未参与该模型融合的后续帧 | 范围内有效观测的 97.18% 命中网格；73.56% 的深度误差 ≤8 cm，未命中也计入分母 | 检查相邻视角能否重现深度，包含运动前景。这两个比例**不属于 12 秒模型**，也不是完整地图覆盖率。 |

合成场景有地面、后墙和两块面板的完整几何真值，因此还能测量“漏掉了多少表面”。两个参数组使用相同的 100 帧与实例掩码：

| 体素 / 截断带 | 点数 | 三角面 | 输入视角深度吻合率（≤8 cm） | 完整真值覆盖率（≤8 cm） | 网格 → 真值距离 P95 |
| --- | ---: | ---: | ---: | ---: | ---: |
| 4 / 12 cm | 74,975 | 19,999 | 98.85% | 45.37% | 8.4 mm |
| 8 / 24 cm | 14,353 | 19,999 | 96.62% | 44.49% | 12.7 mm |

细体素保留了更多观测细节，但相机从未拍到的背面并不会因此长出来。实录没有完整静态几何真值，不报告同口径的覆盖率或 Chamfer 距离。[指标定义与标定实验](docs/reconstruction.md#质量指标)

## 4. 复现与资料索引

**从零运行公开样例**（Windows PowerShell，Python 3.11，在仓库根目录执行）：

```powershell
uv venv --python 3.11 .venv
$p = ".\.venv\Scripts\python.exe"
uv pip install --python $p -r requirements-dev.txt

if (-not (Test-Path 'data/sequence-labelled')) {
    & $p -m scripts.reconstruct demo sequence --out data/sequence-labelled --with-instances
}
& $p -m scripts.reconstruct run --session data/sequence-labelled --no-view
```

不用 uv 时，可用 `py -3.11 -m venv .venv` 和 `.\.venv\Scripts\python.exe -m pip install -r requirements-dev.txt`。仅处理已有数据可装 `requirements.txt`。去掉 `--no-view` 会在导出后打开 Open3D；首次运行的结果可用 `& $p -m scripts.reconstruct view outputs/reconstruction/sequence-labelled --frame 49` 重开。默认输出目录非空时自动加编号，自定义 `--out` 须为空或不存在。

| 想做什么 | 去哪里 |
| --- | --- |
| 接入一个新 Session | 先用 `probe` 看字段与码流，再用 `audit` 查帧数、时钟和同步。按真实契约编写 `reconstruction.yaml`，勿直接套用合成配置；[数据契约与命令](docs/reconstruction.md)、[示例配置](configs/sequence.yaml)。 |
| 检查结果或导入建模工具 | 通用 `run` 的 `quality.md/json` 记录参数和结果；每组输出含模型、轨迹、帧统计和预览。PLY 为本地右手系、+Z 向上；GLB 为 +Y 向上，可用 Blender 打开。 |
| 查看实录的完整交付与记录 | 授权本机：[12 秒案例索引](outputs/reconstruction/origin-d5389-0000-0719/README.md) · [1 秒质量报告](outputs/reconstruction/origin-d5389-300-359/quality.md)。 |
| 检查代码改动 | `& $p -m pytest -q`；[测试用例](tests/) 覆盖解码、坐标、静态融合、TSDF 与结果复核。 |

**适用边界：** 输出是观测支持的静态、顶点着色几何，不是原引擎地图或角色动画；不补洞，不保证水密，也不做位姿优化。需要碰撞体、精细材质或完整不可见区域时，不能把此网格当作原始游戏资产。

## 5. 数据使用边界

[Origin Lab Game Recordings v4](https://huggingface.co/datasets/originlab/game-recordings-v4) 的样本仅限获授权的内部评估。实录、截图、视频、网格及详细实验记录保存在 Git 忽略的 `data/`、`outputs/` 中；未经书面同意不得公开或再分发。本次下载的数据与评估产物须在 **2027-01-14 前删除或停止使用**。`docs/figures/` 中随仓库提供的媒体仅来自本项目的合成样例。
