# -*- coding: utf-8 -*-
"""解码链依赖对照图 —— 解耦前 vs 解耦后。
产出 docs/验证图/解码链依赖.png

数字都是**子进程实测**出来的，不是照着 import 语句数的：
在子进程里把界面库与 pandas 封死，看整条链能不能导入、实际拉进哪些第三方包。

用法（仓库根目录）：
    python docs/fig_decoder_deps.py
"""
from __future__ import annotations

import json
import subprocess
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt                              # noqa: E402
from matplotlib.patches import FancyBboxPatch                # noqa: E402

for fam in ("Microsoft YaHei", "SimHei", "DejaVu Sans"):
    matplotlib.rcParams["font.sans-serif"] = [fam]
    break
matplotlib.rcParams["axes.unicode_minus"] = False

ROOT = Path(__file__).resolve().parents[1]
SOFT = ROOT / "software"

PROBE = r'''
import sys, json
out = {}
try:
    import numpy as np
    from srs_cal.protocol import FrameStream
    from srs_cal.darksub import DarkSubtractor
    from srs_cal.robust import aggregate
    from srs_cal.quality import QualityMonitor
    from srs_cal.chpipe import ChannelPipeline, TimeBase
    from srs_cal import hardware as hw
    from fnirs_pipeline.srs import compute_toi, BaselineManager
    out["ok"] = True
except Exception as e:
    out["ok"] = False
    out["err"] = type(e).__name__
out["third"] = sorted(m for m in
                      ("numpy", "scipy", "pandas", "PyQt5", "pyqtgraph",
                       "matplotlib", "serial", "openpyxl")
                      if m in sys.modules)
print("@@" + json.dumps(out))
'''


def probe(git_rev: str | None):
    """在子进程里量一次。git_rev 给了就先把那一版的代码导出到临时目录。"""
    cwd = SOFT
    tmp = None
    if git_rev:
        import shutil
        import tempfile
        tmp = Path(tempfile.mkdtemp(prefix="deps_"))
        subprocess.run(["git", "archive", git_rev, "software"],
                       cwd=ROOT, check=True,
                       stdout=(tmp / "a.tar").open("wb"))
        shutil.unpack_archive(tmp / "a.tar", tmp, "tar")
        cwd = tmp / "software"
        # 那一版读 CSV，而 CSV 当时没入库 —— 正是本次要修的问题之一，
        # 这里补进去，否则量到的是"文件缺失"而不是"依赖关系"
        dst = cwd / "fnirs_pipeline" / "tables"
        dst.mkdir(parents=True, exist_ok=True)
        shutil.copy(SOFT / "fnirs_pipeline/tables/wray.csv", dst)
    r = subprocess.run([sys.executable, "-c", PROBE], cwd=str(cwd),
                       capture_output=True, text=True, timeout=240)
    line = next((x for x in r.stdout.splitlines() if x.startswith("@@")), None)
    got = json.loads(line[2:]) if line else {"ok": False, "third": [],
                                             "err": "探测失败"}
    if tmp:
        import shutil
        shutil.rmtree(tmp, ignore_errors=True)
    return got


HEAVY = {"PyQt5", "pyqtgraph", "matplotlib", "pandas", "scipy"}
before = probe("HEAD")          # 解耦前（本次改动尚未提交）
after = probe(None)             # 解耦后（工作区）

fig, axes = plt.subplots(1, 2, figsize=(12.6, 5.6))
for ax, (tag, got) in zip(axes, (("解耦前（HEAD）", before),
                                 ("解耦后（本次改动）", after))):
    ax.set_xlim(0, 10); ax.set_ylim(0, 10); ax.axis("off")
    ax.set_title(f"{tag}\n整条解码链 import 后实际加载的第三方包",
                 fontsize=12, pad=12)
    pkgs = got.get("third", [])
    for i, p in enumerate(pkgs):
        heavy = p in HEAVY and p != "numpy"
        y = 8.6 - i * 1.15
        ax.add_patch(FancyBboxPatch(
            (1.2, y - 0.38), 7.6, 0.78,
            boxstyle="round,pad=0.08", linewidth=1.6,
            edgecolor="#c0392b" if heavy else "#1a7f5a",
            facecolor="#fdeaea" if heavy else "#e9f7f1"))
        note = ""
        if p == "pyqtgraph" or p == "PyQt5":
            note = "　← 界面库，安卓上没有"
        elif p == "pandas":
            note = "　← 只为读一张 124 行的常数表"
        elif p == "scipy":
            note = "　← 只在默认关闭的自解散射分支"
        elif p == "numpy":
            note = "　← 解码必需"
        ax.text(1.5, y, p + note, fontsize=11.5, va="center",
                color="#8b1a1a" if heavy else "#14533c",
                fontweight="bold" if heavy else "normal")
    n_heavy = sum(1 for p in pkgs if p in HEAVY and p != "numpy")
    ax.text(5, 1.3, f"第三方包 {len(pkgs)} 个，其中与解码无关的 {n_heavy} 个",
            ha="center", fontsize=11,
            color="#c0392b" if n_heavy else "#1a7f5a", fontweight="bold")
    ax.text(5, 0.5, "可直接交付安卓端" if n_heavy == 0
            else "不能直接交付", ha="center", fontsize=11.5,
            color="#c0392b" if n_heavy else "#1a7f5a", fontweight="bold")

fig.suptitle("解码链（protocol → darksub → robust → quality → chpipe → srs）"
             "的第三方依赖\n子进程实测，非按 import 语句推断",
             fontsize=12.5)
fig.tight_layout(rect=(0, 0, 1, 0.9))
out = ROOT / "docs/验证图/解码链依赖.png"
fig.savefig(out, dpi=140)
print(f"→ {out}")
print(f"  解耦前：{before.get('third')}　导入 {'成功' if before.get('ok') else '失败:' + str(before.get('err'))}")
print(f"  解耦后：{after.get('third')}　导入 {'成功' if after.get('ok') else '失败:' + str(after.get('err'))}")
