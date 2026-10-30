"""fNIRS 双接收五波长采集、预处理与 MBLL 离线/在线分析管线。

⚠️ **这里刻意不做急切导入**（2026-10-30 改）。

改之前这个文件顶上是 `from .capture import ...`，于是
`import fnirs_pipeline.srs` 会顺着
    __init__.py → capture.py → online_android/__init__.py → live_plotter.py
把 **pyqtgraph 和 PyQt5 拖进来** —— 而 srs.py 是纯算术的反演核心，
和界面一点关系都没有。

后果不是"慢一点"：解码链要交付安卓端，而安卓上没有、也不该有 PyQt。
实测把界面库从导入路径里封死后，改之前 `import fnirs_pipeline.srs` 当场
ImportError；改之后整条解码链（protocol → darksub → robust → quality →
chpipe → srs）**只需要 numpy**。

改成 PEP 562 的 `__getattr__` 之后：
  · `from fnirs_pipeline import run_pipeline` 等老写法**照常可用**，
    只是推迟到真正取属性时才导入；
  · `import fnirs_pipeline.srs` 不再触碰 capture / online_android / 界面库。

自检 t22 盯着这条：解码路径上一旦出现 PyQt5 / pyqtgraph / matplotlib 就报红。
"""

from __future__ import annotations

import importlib

# 属性名 → 它所在的子模块。只在被取用时才导入那个子模块。
_LAZY: dict[str, str] = {
    "capture_data": ".capture",
    "send_analysis_result_to_android": ".capture",
    "calculate_concentration_series": ".mbll",
    "compute_all_channel_concentrations": ".mbll",
    "process_csv_dataset": ".mbll",
    "summarize_processed_concentrations": ".mbll",
    "run_pipeline": ".pipeline",
    "aggregate_wavelength_cycles": ".preprocessing",
    "prepare_interleaved_dataframe": ".preprocessing",
    "sliding_window_rms": ".preprocessing",
    "stack_intensities_for_detector": ".preprocessing",
    "threshold_filter": ".preprocessing",
}

__all__ = sorted(_LAZY)


def __getattr__(name: str):
    """PEP 562：按名字惰性导入，保持 `from fnirs_pipeline import X` 可用。"""
    where = _LAZY.get(name)
    if where is None:
        raise AttributeError(f"module {__name__!r} has no attribute {name!r}")
    return getattr(importlib.import_module(where, __name__), name)


def __dir__() -> list[str]:
    return sorted(set(__all__) | set(globals()))
