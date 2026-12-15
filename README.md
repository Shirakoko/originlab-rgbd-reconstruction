# World Model Reconstruction

从 RGB-D Session 读取视频、深度和相机位姿，重建米制单帧点云或连续帧的静态场景。所有命令共用一个入口：`python -m scripts.reconstruct`。可直接调用 `frame`、`fuse` 或 `compare`，不用先导出中间点云。

## 快速运行（Windows PowerShell，Python 3.11）

```powershell
uv venv --python 3.11 .venv
uv pip install --python .venv/Scripts/python.exe -r requirements-dev.txt
$p = ".\.venv\Scripts\python.exe"
& $p -m scripts.reconstruct --help

# 仅当样例目录不存在时生成。
& $p -m scripts.reconstruct demo sequence --out data/sequence-unlabelled
& $p -m scripts.reconstruct compare --session data/sequence-unlabelled --out outputs/my-comparison
& $p -m pytest -q
```

只处理已有数据可安装 `requirements.txt`；生成样例和跑测试使用 `requirements-dev.txt`。命令从项目根目录执行。重建输出目录须为空或不存在。

`compare` 默认独立融合从同一起点开始的 10、50、100 帧，每组保存点云、逐帧位姿、点数、耗时和覆盖范围。有经核验的动态标注时还保存对象轨迹；无标注时使用时序几何一致性过滤，不当作实例分割。

[使用手册：数据格式、坐标配置、命令和实验结果](docs/reconstruction.md) · [已有合成实验输出](outputs/static-scene/)。真实 Origin Lab 样本仍需授权，合成验收不代表游戏实样验收。
