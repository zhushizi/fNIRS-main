# -*- coding: utf-8 -*-
"""把消光系数 CSV 转成代码内常驻的 Python 表。

    python software/tools/gen_extinction_table.py [表名，默认 wray]

产出 `fnirs_pipeline/tables/<表名>.py`，内容与同名 CSV 逐行逐值相同。

为什么要有这一步（2026-10-30）：
  · `.gitignore` 的 `*.csv` 把 `tables/wray.csv` 排除在版本控制外了 ——
    这张「整个 TOI 计算都依赖的物理常数表」只存在于原作者那台机器上，
    克隆仓库跑不起来（实际撞到过 FileNotFoundError）。
  · 解码链要交付安卓端，读表不该再依赖 pandas，也不该随包带数据文件。

CSV 仍是**唯一的数值源头**：改数值改 CSV，然后重跑本脚本。
自检 t22 会拿 CSV 把生成结果再核一遍，手改 .py 会被当场抓出来。
"""
from __future__ import annotations

import csv
import hashlib
import io
import sys
from pathlib import Path

TABLES = Path(__file__).resolve().parents[1] / "fnirs_pipeline" / "tables"


def _fmt(x: str) -> str:
    """整数写成整数 —— 原表全是整数，写成 506.0 徒增阅读噪声。"""
    f = float(x)
    return str(int(f)) if f == int(f) else repr(f)


def generate(name: str = "wray") -> Path:
    src = TABLES / f"{name}.csv"
    if not src.exists():
        raise SystemExit(f"找不到 {src}")
    raw = src.read_bytes()
    rows = list(csv.DictReader(io.StringIO(raw.decode("utf-8"))))
    if not rows:
        raise SystemExit(f"{src} 里没有数据行")
    body = "\n".join(
        f"    ({_fmt(r['lambda'])}, {_fmt(r['hbo'])}, {_fmt(r['hbr'])}),"
        for r in rows)
    out = TABLES / f"{name}.py"
    out.write_text(
        f'# -*- coding: utf-8 -*-\n'
        f'"""{name.capitalize()} 消光系数表（HbO / HbR，1/(M·cm)），'
        f'**代码内常驻**。\n\n'
        f"由 tools/gen_extinction_table.py 从同目录的 {name}.csv 生成，"
        f"逐行逐值相同。\n"
        f"⚠️ 要改数值请改 CSV 再重新生成；手改本文件会被自检 t22 抓出来。\n\n"
        f"波长 {rows[0]['lambda']} ~ {rows[-1]['lambda']} nm，共 {len(rows)} 行。\n"
        f"CSV 的 SHA-256：{hashlib.sha256(raw).hexdigest()}\n"
        f'"""\n\n'
        f"# (波长 nm, HbO, HbR)\n"
        f"TABLE = (\n{body}\n)\n\n"
        f"WAVELENGTH_NM = tuple(r[0] for r in TABLE)\n"
        f"HBO = tuple(r[1] for r in TABLE)\n"
        f"HBR = tuple(r[2] for r in TABLE)\n",
        encoding="utf-8")
    print(f"→ {out}：{len(rows)} 行，CSV SHA-256 "
          f"{hashlib.sha256(raw).hexdigest()[:16]}…")
    return out


if __name__ == "__main__":
    generate(sys.argv[1] if len(sys.argv) > 1 else "wray")
