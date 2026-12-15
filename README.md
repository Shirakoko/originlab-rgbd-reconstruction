# World Model Reconstruction

从一个 RGB-D Session 重建静态点云和三角网格。一条命令会完成重建、导出 PLY / GLB、生成质量报告，并打开 Open3D 查看器。

## 快速运行（Windows PowerShell，Python 3.11）

```powershell
uv venv --python 3.11 .venv
uv pip install --python .venv/Scripts/python.exe -r requirements-dev.txt
$p = ".\.venv\Scripts\python.exe"

# 仅当样例目录不存在时生成。
& $p -m scripts.reconstruct demo sequence --out data/sequence-labelled --with-instances

& $p -m scripts.reconstruct run --session data/sequence-labelled
```

默认处理到 Session 声明的最后一帧，结果写入 `outputs/reconstruction/<session名>/`；已有结果时自动加编号，不覆盖。也可用 `--out` 指定目录。批处理或无桌面时加 `--no-view`，仍会输出全部模型、预览和指标。只想重开已有结果可用 `view <结果目录>`，无需重新计算。

只处理已有数据可安装 `requirements.txt`；生成样例和跑 `python -m pytest -q` 使用 `requirements-dev.txt`。请从项目根目录运行。

[使用手册：参数、数据契约、结果和评估口径](docs/reconstruction.md) · [合成样例质量报告](outputs/reconstruction/sequence-labelled/quality.md)。真实 Origin Lab 样本尚未验收。
