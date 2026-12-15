# RGB-D 重建手册

同一个 Session 中的 RGB、深度和相机位姿同步读取。每组参数只解码与筛选所选帧一次，点云与网格使用相同的静态观测。结果使用米制本地东、北、上（ENU）坐标，不代表已知游戏地理北向。

## 命令与输出

安装见 [README](../README.md)。给定已核验的 Session，一条命令同时完成点云、网格、导出、质量评估并打开查看器：

```powershell
$p = ".\.venv\Scripts\python.exe"
& $p -m scripts.reconstruct run --session data/sequence-labelled

# 另选区间和参数、导出到新目录，不打开窗口。
& $p -m scripts.reconstruct run --session data/sequence-labelled --start 20 --end 80 --tsdf 0.04 0.12 --out outputs/my-scene --no-view

# 只重开已有结果，从源视频的第 49 帧开始查看。
& $p -m scripts.reconstruct view outputs/my-scene --frame 49
```

`--schema FILE` 默认用 Session 下的 `reconstruction.yaml`。`--start` 是零基帧号，`--end` 不包含结束帧，也可用 `--count` 指定长度。省略长度时处理到 Session 声明的末尾；无帧数声明时必须提供 `--end` 或 `--count`。默认输出到 `outputs/reconstruction/<session名>/`，若已有结果会自动加编号。指定的 `--out` 必须为空或不存在。交互查看需要 OpenGL 桌面，`--no-view` 不影响计算和导出。

右侧的下拉菜单切换参数、点云和网格，滑条与相邻帧按钮同步显示原始 RGB、观测深度、网格首次命中深度及有符号残差。3D 场景用黄色画相机轨迹、青色画当前视锥；`Camera view` 跳到当前相机视角。即使 3D 中显示的是点云，深度对照仍使用同一参数组的网格。两个深度面板使用同一轴向 Z 色标；默认残差饱和于 ±8 cm（蓝：网格更近；橙：网格更远；紫：观测有效但无网格命中；黑：观测无效）。原始画面和残差包含运动物体，不能把这些偏差当作静态重建错误。

`quality.md` 可直接阅读，`quality.json` 记录所有参数、几何统计、耗时、适用的指标和文件路径。每组参数的结果平铺在一个目录：

| 文件 | 内容 |
| --- | --- |
| `points.ply`、`mesh.ply` | 点云和三角网格，`(E,N,U)`、米、+Z 向上；仅在确认 RGB 配准时有顶点色。 |
| `points.glb`、`mesh.glb` | `(E,U,-N)`、米、+Y 向上，顶点色已转线性。若导入器不支持 glTF POINTS，点云用 PLY。 |
| `trajectory.csv` | 每帧光心、名义时间和 `T_world_camera`。列 `t00..t33` 为行主序，变换作用于相机 RDF 列向量。 |
| `frames.csv`、`objects.csv` | 每帧的共享采样统计；仅有可用动态标注时输出对象轨迹。 |
| `preview.png` | 首、中、末代表帧的 RGB、深度和残差对照。 |

查看器核验字段映射及同步源文件的 SHA-256。向后跳帧时按显示序号从流首重放，不按估算时间戳寻址。移动结果时需保持与 Session 的相对路径，否则应重新生成。

### 可选的数据诊断

`probe` 检查元数据与流，`audit` 检查同步，`preview` 查看原始模态。这些命令用于调查陌生或无法直接重建的数据，不要求对已核验的 Session 单独运行。

`audit.json` 记录实际帧数、格式与色彩范围、发布方审计、缺失/重复键、PTS、pose/QPC、深度与栅格检查。退出码 2 表示发现问题或无法完成命令。帧数与时钟是全流扫描，深度像素默认每 120 帧抽查一次；用 `--depth-step 1` 全查。`timing.csv` 中的名义时间是 `index/fps`，独立保存原生 PTS、time base 和 QPC；原始 QPC tick 不当成秒，也不填补视频时戳。裸 HEVC 通常只有解码序号。读真实样本时应额外与 FFmpeg 参考输出比对灰阶和 mask，并查看内容是否对齐；等帧数和恒定帧率本身不能排除错位。

`preview` 输出逐帧合图、原始相机位置轨迹与 `sample_frames.json`。深度用每图独立的 P2–P98 伪彩，黑色是无效像素；不同图颜色不能直接比较绝对深度。Normal 预览是原始编码 RGB，不是 XYZ 向量真值。若需专门诊断相对深度、独立栅格和显示序，可用 `demo decoder --out data/synthetic`，字段映射为 [configs/synthetic.yaml](../configs/synthetic.yaml)；该样例不能用于米制重建。

### 单帧坐标诊断

`frame` 是独立的标定诊断。它只看一帧、不做静态融合；接受 `--schema FILE`，通过 `--min-depth` 和 `--max-depth` 按轴向 Z（米）裁剪，可用 `--stride N` 每隔 N 行、N 列采样。诊断结果默认输出到 `outputs/<session名>/frame_<六位帧号>/`：

| 输出 | 内容 |
| --- | --- |
| `camera.ply`、`world.ply` | 同一批、同序有效点，相机 RDF / 世界本地 ENU；可选颜色和单位法线。PLY 不自带单位约定，请同时保留报告。 |
| `report.json` | 帧号、深度 K、Log K、近裁面、方向/存储/单位证据、实际使用的 T、范围与各类剔除计数、重投影和刚体往返误差。 |
| `review.png` | RGB、深度、相机斜视正交图、世界侧面正交图。箭头原点均为相机光心。静态正交图直接画原始点，不需要图形环境。 |
| `open3d_01.png` 到 `open3d_04.png` | 可选 `--capture`：Open3D 渲染器的帧缓冲实拍，需要图形上下文，无 RGB 时跳过 01。 |

`--view` 依次打开 Open3D 的 RGB、米制深度伪彩、相机点云、世界点云窗口，关闭当前窗口进入下一项。3D 窗口可绕视；红/绿/蓝箭头表示相机 X/Y/Z，而非重着色的点。相机 RDF 表示右、下、前，世界 ENU 是本地右手参考基，并不意味着已知游戏中的地理北向。

### 重建参数

`--tsdf VOXEL_M BAND_M` 分别设置米制世界体素边长和 TSDF 截断带，可重复指定以比较同一批帧。默认比较 4 / 12 cm 和 8 / 24 cm。体素边长也用于点云降采样；截断带须为 1–16 个体素，和最大测距是两件事。 `--min-depth`、`--max-depth` 的默认范围是 [0.1, 8] m。内参使用原始深度栅格；Open3D 的 TSDF 积分要求无 skew。从 `T_world_camera` 取逆后传给积分器；不做位姿优化。

网格用 Marching Cubes 提取，移除重复、退化三角形和孤立顶点；`--min-component-triangles` 默认剔除面数小于 12 的连通片，`--target-triangles` 默认降到约 20,000 面（0 关闭）。对测距更远的 Session，先用较大体素或较短区间；稀疏 TSDF 不是内存硬上限。不补洞，也不强制水密。

## Origin Lab 样本和数据契约

**2026-12-15 更新：** 已获授权读取一个真实 Session 并完成短片段内部评估。该案例核对了深度契约、逐帧元数据、相机位姿及 RGB 特征重投影；深度尺度由该 Session 的遥测估计，不能当作官方米制公式，也未用完整场景真值验收。原始数据、标定记录、网格与评估报告仅保存在 Git 忽略的本地目录。依样本条款遵守 30 天删除或停止使用要求。

以下是授权前的公开资料调研记录（2026-12-14，Asia/Shanghai），不是本次实录的运行报告。仓库 revision：`528f0bf140eb3026e9d1910556a56e60ad81e4b9`。下表保留当时「发布方文档声明」「公开目录观测」和「未能匿名核验」的区分，不将单一实录的结论推广到整个数据集。

来源：[该 revision 的 README](https://huggingface.co/datasets/originlab/game-recordings-v4/resolve/528f0bf140eb3026e9d1910556a56e60ad81e4b9/README.md)、[公开仓库树 API](https://huggingface.co/api/datasets/originlab/game-recordings-v4/tree/528f0bf140eb3026e9d1910556a56e60ad81e4b9)、[样本目录](https://huggingface.co/datasets/originlab/game-recordings-v4/tree/main/samples)、[许可证](https://huggingface.co/datasets/originlab/game-recordings-v4/resolve/main/LICENSE.md)。

下面的路径相对于 `samples/<uuid>/` 或 `sessions/<uuid>/`。

| 模态 | 路径、发布方说明 | 读取方式与尚未确认项 |
| --- | --- | --- |
| RGB | `video/prehud.mp4`：文档明确为 H.264 / MP4、1080p / 60 FPS CFR、无 HUD、含音频。`video/posthud.mp4` 含 HUD、同钟。 | 用 PyAV 解码视频流的显示顺序，转 RGB24；保存容器 PTS 和 time base。实样的码流参数、色彩标记未核验。 |
| Depth | `depth/depth.hevc`：10-bit HEVC elementary stream，Log 编码的引擎相对深度，**不是** PNG/EXR。 | 依官方流程转 `gray16le` 后逆 Log；不能用 8-bit 灰阶，也不能把原始 10-bit Y 直接除以 65535。深度可能低于 RGB 分辨率；实际像素格式、范围标记及每个 session 的具体转换参数未核验。 |
| Depth 元数据 | `depth/depth_meta.jsonl`：逐帧 `depth_transform`、range、FOV。`depth/decode_contract.json`：近裁面、pinhole 内参、各流 FPS / dup counts、世界坐标定义。 | 只有 README 语义说明；JSON 键名层级、逐行关联字段、分辨率、常量的取法不猜。只有契约确认支持时才使用文档中的近裁面换算；README 指出 Game 8 build 1.2.38、Game 18、Game 20 仅相对。 |
| Camera Intrinsics | `depth/decode_contract.json` 中的针孔内参；不能把 RGB 尺寸直接拿来替代深度尺寸。 | 从授权契约读取内参和对应栅格。真实字段、像素中心约定、RGB/Depth 的投影关系或逐帧内参变化未核验。不由 FOV 猜焦距或中心点。 |
| Camera Pose / 世界坐标 | `telemetry/camera.jsonl`：位置、pitch/yaw/roll，按帧键及 Windows QPC 存储，平均约 2 个 sample/帧。`tables/frames.parquet`：每个视频帧一行的预对齐位姿。`telemetry/world.json`：引擎、world-to-meters、手性、重力。 | 优先按显式字段读取预对齐行；原始遥测保留全部样本及 QPC，不任取最后一条。QPC 不是秒。位姿列名、Euler 单位/轴序/旋转方向、世界轴、缩放值与单位需授权核验；不产出猜测的 4×4 矩阵。 |
| Normal | `video/normals.mp4`：引擎渲染的世界坐标表面朝向，同钟。 | 可解码并显示 RGB 通道字节；README 未说明具体 codec、轴与通道如何映射、量化/零点、无效 mask。不能直接当作已验证的 XYZ 单位向量。 |
| Frame clock / 表 | `session.json`：manifest、帧率、`sync_status` / `sync_report`、`frame_accounting.alignment`；`tables/frames.parquet` 是逐帧网格，`tables/conversion_manifest.json` 记录表构建规则。 | 文档规定，各图像流从共同 frame 0 开始，帧号 k 是 join key；未捕获的 tick 在交付前从所有流丢弃。实际检查仍要区分时钟连续性、重复内容帧、缺帧和遥测缺失。裸流没有可依赖的容器时间戳；标记缺失并单列 k/fps 的名义时钟。 |
| 辅助资料 | `video/mosaic.mp4` 是合图同步预览，不是额外模态；README 还列 `video/mosaic_layout.json`。仓库级索引为 `metadata/sessions.parquet` / `metadata/files.parquet`。 | 三个公开样本树中均未列 `mosaic_layout.json`，因此不设为必需。索引内容与官方 `tools/load_session.py` 目前未获访问。 |

### 官方 Depth 参考流程

`ffmpeg -f hevc -i depth/depth.hevc -f rawvideo -pix_fmt gray16le -`，
读取 `uint16` 数组 ( `luma` ) 后做 `q = luma / 65535`，
按 README 的 `(2**(q * log2(1 + K)) - 1) / K` 还原**归一化的线性相对值**。README 示例 `K=4000`，要求查看 session 的 `depth_transform`；`luma == 65535` 是天空/远裁剪的无效标志。README 对适用的 metric session 说明“乘以 `near_plane_cm`”得到平面深度（cm）；这里不补充未经契约或实样验证的投影/单位推论，也不把该换算套到相对深度的游戏。

### Session 差异

**动态对象资料（2026-12-15 复核）：**固定 revision 的 README 对比表中，Origin 自身的 `Optical flow` 和 `Fg. masks` 均为 🔧（in progress），未声明交付逐像素实例 ID 或按对象的 3D 运动真值。公开示例 `d5389dcf-…` 的递归目录没有专用 mask/flow/对象轨迹流；`telemetry/annotation.jsonl` 据 README 是 AI 识别的玩法区间（标签、类别、置信度），不是像素掩码。`camera.jsonl` 是相机自运动，不是对象运动。此示例的 annotation 文件匿名 HEAD 返回 401，未读到其内容；这些证据不是对所有游戏内部字段的否定。取得本地授权样本后仍须核查表列、遥测和任何另交付的标注。动态过滤的配置见本手册的「动态处理」。

README 说明 Unreal 和 Unity 的事件来源不同；Game 19 的输入仅在原始遥测、Game 20 的 pose 覆盖约四分之一帧、Game 3 无事件，Games 3/6 的 state 仅在原始遥测。深度分辨率、metric 支持和重复帧率均可能因 session 而异。README 报告 session 重复帧比例中位数 13%、最大 57%，不能将画面重复一概判为缺帧。公开树中 `8e0cd3fd-f22f-4ed7-a3d6-051e46073cee` 未列 `telemetry/events.jsonl`，另两个样本有；这验证了文件可选性，不验证内部字段。

### 授权数据接入

在 [Hugging Face 数据页](https://huggingface.co/datasets/originlab/game-recordings-v4) 接受条款并获准后，在本机运行 `\.venv\Scripts\hf.exe auth login`。不要把 token 写进聊天、命令参数或配置。也可直接读取本地已授权 Session。

```powershell
& $p -m scripts.reconstruct download --scope schema
$session = "data/v4/samples/d5389dcf-d386-4f62-943c-478593f202cc"
& $p -m scripts.reconstruct probe $session --output outputs/origin-schema.json
# 核验后再下载媒体；已有本地媒体无需下载。
& $p -m scripts.reconstruct download --scope core
& $p -m scripts.reconstruct audit $session --schema configs/local-origin.yaml --out outputs/origin-audit
& $p -m scripts.reconstruct run --session $session --schema configs/local-origin.yaml --start 120 --count 100 --out outputs/my-origin
```

`--scope schema` 固定调研版本，仅下载小型契约、遥测/表、索引和官方 loader（不自动执行）；默认样本约 160 MB。核心媒体约 17.3 GB；`--scope full` 还会下载 HUD、mosaic 和其余遥测，约 33 GB。缺实样证据时不要套合成字段或凭引擎名猜坐标。

字段映射示例：[读取字段](../configs/synthetic.yaml)、[矩阵及坐标](../configs/calibration.yaml)、[连续融合](../configs/sequence.yaml)。以真实契约填入以下字段：

- `fps`、可选 `frame_count` 取自 manifest。读值用 `{path: [key, nested_key]}`，或有证据的 `{value: ...}`；未映射帧数时审计以实际 RGB 帧数作基准并注明。
- `depth` 映射元数据帧号、解码规则、逐帧 Log K、内参在契约中的矩阵或 `fx/fy/cx/cy/skew` 及独立深度宽高。只有证实近裁面换算有效才启用 `metric`。
- 读取位姿和审计时，顶层 `pose` 映射帧列、三列位置、三列欧拉角、可选 QPC；需要原始多采样时，`camera_samples` 额外映射帧号和原始 QPC。重建使用 `reconstruction.pose` 声明的矩阵或欧拉约定。缺失、重复或非刚体位姿不会被插值或忽略。
- `reconstruction` 填写 `evidence`，省略合成专用的 `fixture_id` 和 `synthetic_fixture`。将 `session.json`、`depth/decode_contract.json`、`telemetry/world.json` 绑定到各自的 `binding_sha256`（PowerShell 可用 `Get-FileHash`，填写小写摘要）。哈希绑定防止选错 Session，不能证明源字段的物理语义。

### 反投影、单位与坐标

- 深度只接受经证实的、已校正针孔栅格的 **planar Z**。`metric_cm` 来自深度度量契约，转成米再反投影；相对深度不与有量纲平移相加。尚不支持射线距离、未校正畸变或时变内参；遇到这些格式须先适配。像素坐标增大方向须为右/下；`pixel_center_offset` 明确指定顶左样本中心在内参坐标中是 0 还是 0.5。使用完整针孔 K（含 skew），不是把 RGB 尺寸当深度尺寸。
- `native_camera_axes_in_rdf` 和 `native_world_axes_in_enu` 按原生 X/Y/Z 顺序写出它们在目标基中的有符号方向，列组成基矩阵。要求显式手性且行列式匹配；不从引擎名推测。只支持正交轴置换；需要别的基变换应扩展适配器。
- 矩阵输入：`pose.representation: matrix` 从帧表中按显式 ID 取唯一的 16 元素列，`storage` 区分行/列主序，`vectors` 区分行/列向量乘法，`direction` 区分 `world_to_camera` / `camera_to_world`，三个概念彼此独立。若是 W2C，先把**矩阵平移项**按 `translation_to_m` 转成米，再求逆，不能把它直接当相机中心。
- 欧拉输入：`pose.representation: euler_translation` 使用字段映射中声明的三列位置和三列角度。须声明 `rotation_product`（如 `zxy` 意为 `Rz(a) @ Rx(b) @ Ry(c)`）、与上述顺序一致的 `angle_columns_in_product_order`、各角 `angle_signs`、`angle_unit`（degrees/radians）、`direction` 及 `translation_to_m`。角使用数学右手旋转矩阵；源引擎的角度正负号必须有依据。位置必须是所声明变换的平移项；不是该语义时不可照用。没有姿态样本就报错，不插值。
- 内部统一列向量，调用关系为 `T_world_camera = B_world × T_native_world_from_camera × inverse(B_camera)`；检验最后一行、刚性、手性和最终旋转行列式 +1。基转换对点和法线一致，平移不作用于法线。
- RGB 和 Normal 是可选项。只有 `same_raster` 明确配准，或有证据为相同视锥、相同画幅和像素边界（`coextensive_pixel_edges`）时才取色；后者在像素中心做最近邻取样。不同裁切、视点、镜头不能直接 resize。未确认时省略对应段，不影响几何。法线须有明确的 RGB8 UNORM 编码、通道轴和符号、基的空间及无效值约定；只支持已声明的编码。若保留点中存在无效法线，整帧 PLY 省略法线并记录原因，不伪造向量或丢弃那些点。

## 动态处理

有可核验的实例掩码或运动范围时，优先按其剔除动态点并输出对象轨迹。只有缺少可用空间标注时才采用时序几何。字段映射的顶层 `dynamics` 必须显式声明所用来源；已配置的标注缺失时不会自动改走无标注模式。

| 数据能证明什么 | 配置和处理 | 轨迹 |
| --- | --- | --- |
| 深度网格配准的实例 ID，跨帧同 ID 指同一对象；明确哪些 ID 可入背景 | `source: instance_masks`，`pattern: "instances/{frame:06d}.png"`、`static_ids: [1,2,3,4]`、`dynamic_ids: [5]`（仅示例）。读取原始单通道无损 uint8/uint16 标签，不用彩色预览或插值。仅静态白名单进入点云；未知 ID 单计并剔除。 | 按 ID 保存有有效采样的可见表面质心；不是物体中心真值。无观测不插值。 |
| 对齐的逐对象运动/空间范围 | `source: world_aabbs`、`path: moving.jsonl`。先将来源转为经过核验的 ENU 米制包围盒，逐帧完整枚举需排除的对象；无对象也需显式空列表。盒内点（含边界）都不入静态图。 | 输出标注的盒中心，即使被遮挡也可记录；盒内可能含背景，宁可多排。 |
| 实样与公开资料均没有可用的空间标注，或只能确认相机运动 | `source: temporal`。有像素支持且无自由空间冲突才收录。 | 不从散点或 SOR 离群点虚构实例 ID / 轨迹。 |

可以先运行 `python -m scripts.reconstruct probe SESSION_PATH`，查看 `dynamic_annotation_review` 中按路径/帧表列名发现的候选项。这只是提醒，空清单不证明没有标注。每个声明都需填写 `evidence`，说明为什么可以采用该规则。示例盒文件的一行：`{"frame":42,"objects":[{"id":7,"min_enu_m":[1,2,0],"max_enu_m":[2,4,1.8]}]}`。只有对象中心、没有像素对应或可核验范围时，不能据此精确去掉深度中的对象；实例 ID 本身也不证明正在运动。

**时序规则。**先将候选点按同帧位姿变到世界系，再投到候选帧前后第 1、4 帧的深度网格，使用完整 K、像素中心偏移、最近邻深度。设预测轴深为 `z`，容差为 `0.035 m + 0.01 × z`。观测与预测接近表示支持；观测显著更远说明相应射线在候选位置应是空的，记为冲突；观测更近可能是遮挡，不投反对票。越界、相机后方或无效深度同样不投票。默认至少需要两个其他帧支持且零冲突，区间边缘不会降低门槛。可显式调 `--offsets`、`--min-views`、`--abs-m`、`--rel`；只有两帧时可用 `--offsets 1 --min-views 1`，证据更弱。

重访太少、深度边缘、配准误差或快速转向会误删背景；暂停、切向同深运动、重复画面和随相机运动的物体可能漏过；一致性不等于实例分割。点云和网格都排除天空、零和非有限深度，只在所选区间内寻找时序参照，不使用区间外的帧改善结果。

**点云融合。**静态观测在固定世界网格上降采样。体素质心和已配准 RGB 按每块原始命中数加权合并，再用 Open3D Statistical Outlier Removal 做空间去噪（默认 20 邻居、2 倍标准差，可用 `--sor-neighbors`、`--sor-std` 调节）。这不是运动检测。顺序解码并缓存有限邻帧和点块；内存仍随已占用体素数增长。

## 质量指标

- **输入视角深度吻合率**始终单列：最多 7 个等距输入帧，每帧至多 8,192 个经静态筛选的观测；网格第一个命中的轴向 Z 与观测相差 ≤8 cm 计为吻合。不命中计入分母。这是同一批输入的自洽检查，不是独立测试或完整场景覆盖率。
- **几何真值指标**仅在有完整静态几何时输出。内置连续合成数据使用渲染器定义的四块完整静态表面（含未观察区域，不含运动演员）。其它数据默认省略这些指标；如有经核验的同世界系静态真值，传 `--gt-mesh FILE --gt-evidence "来源、完整性与米制 ENU 对齐依据"`。不做 ICP、缩放或事后配准。局部扫描或其它重建不能当完整真值。
- **Chamfer L1**：默认每侧固定种子按面积采样 50,000 点，计算两个方向样本最近邻距离的均值再取平均；包含采样间距，会惩罚缺失的表面。**Point-to-Surface**：点到对方三角面最短距离，包含 Mesh ↔ GT 和点云 → GT 的均值、RMSE、P95、最大值。**Mesh Coverage**：完整真值按面积抽样后，距重建三角面不超过阈值的比例。**Normal Consistency**：距离阈值内的最近面法线取绝对点积，双向均值；任一方向无匹配时不报总体值。可调整 `--gt-samples` 和 `--gt-tolerance`（默认 0.08 m，不改变输入视角吻合率口径）。

## 合成验收

### 单帧坐标标定

用 `demo calibration --out data/calibration` 生成，再运行 `frame --session data/calibration --frame 1`（可选 `--view --capture`）。标定样例是三个独立视图，不能用作连续融合序列。

标定帧 1 含左上橙色近板、右下青色中板和棋盘远墙，天空为无效区。相机光心的世界坐标已知为 `(1.25, 2, 1.5) m`，视线指向世界 +Y，图像右方对应世界 +X，下方对应世界 −Z。原生样本特意采用左手轴、W2C、厘米平移、列主序存储，输出使用右手轴和米。

读回两份二进制 PLY：各 **21,312 点**，过滤 1,728 个天空像素。设计 Z = 2/3/4 m，HEVC 解码实测 2.00647/2.98728/4.00696 m，最大差约 1.28 cm（10-bit Log 量化）。测试以独立设计的标志点检查左右、上下、尺度、法线方向和厘米换米；重投影最大误差约 1.42e−14 px，刚体往返约 4.44e−16 m。后两项仅表明数值自洽，不能代替实样的坐标契约验证。单帧遮挡物后方没有观测，从侧方看见孔洞是预期结果。

### 连续静态场景

现有 `data/sequence-labelled` 含 100 帧同步 RGB 和深度（160×96、30 fps）：场景有地面、后墙、两块静态面板和移动前景。4 / 12 cm 组输出 74,975 个点和 19,999 个三角面：输入视角吻合率 **98.85%**，完整真值覆盖率 **45.37%**，已重建表面到真值的 P95 距离 **8.4 mm**。8 / 24 cm 组更快、点云更小，输入视角吻合率 96.62%，完整真值覆盖率 44.49%。

[质量报告](../outputs/reconstruction/sequence-labelled/quality.md) · [同步帧对照](../outputs/reconstruction/sequence-labelled/v0.04_t0.12/preview.png)。这些结果不是实录精度；需在授权样本中单独核验度量、同步和空间标注。

## Python 接口

```python
from src.dataset.session import SessionReader

with SessionReader("data/synthetic", schema="configs/synthetic.yaml") as reader:
    frame = reader.get_frame(8)
    rgb = frame.rgb                       # uint8 RGB, H×W×3
    relative, valid = frame.depth.relative, frame.depth.valid  # float32 / bool, depth H×W
    depth_cm = frame.depth.metric_cm       # None unless configured with contract evidence
    normal_rgb = frame.normal_rgb         # uint8 RGB; not a unit vector
    pose = frame.pose                     # native position and Euler arrays or None
    K = reader.get_camera_intrinsics().K  # float64, 3×3, for the depth raster
```

也可以单独调用 `get_metadata`、`get_rgb`、`get_depth`、`get_normal`、`get_camera_pose`。读取接口只返回原始位置与角度；米制坐标转换由重建配置驱动。对码流使用解码后的显示顺序作为序号；向后查帧会从流首重放，批量预览请传递升序索引以避免反复解码。

`data/`、`outputs/` 和 `configs/local*.yaml` 不纳入源码版本管理。
