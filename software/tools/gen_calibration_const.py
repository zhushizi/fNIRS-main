# -*- coding: utf-8 -*-
"""把标定 JSON 转成代码内常驻的 Python 模块。

    python software/tools/gen_calibration_const.py [标定文件名]

产出 `srs_cal/calibration_const.py`，内容与 `标定参数/<文件名>` 逐值相同。

为什么要这一步（2026-10-30）：
  解码器要交付安卓端（Chaquopy），而 `Calibration.load()` 读的是
  `srs_cal/标定参数/*.json`。往 APK 里塞数据文件要配 gradle 的
  sourceSets、路径还得在运行期拼 —— 为了 6 个数不值得。
  同一个理由、同一个做法，见 `fnirs_pipeline/tables/wray.py`。

⚠️ JSON 仍是**唯一的数值源头**：换标定就换 JSON，再重跑本脚本。
   自检 t23 会拿 JSON 把生成结果再核一遍，手改 .py 会被当场抓出来。
"""
from __future__ import annotations

import hashlib
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parents[1] / "srs_cal"
CAL_DIR = HERE / "标定参数"
DEFAULT = "标定_v5_探头优化_双波长.json"


def generate(name: str = DEFAULT) -> Path:
    src = CAL_DIR / name
    if not src.exists():
        have = sorted(p.name for p in CAL_DIR.glob("*.json"))
        raise SystemExit(f"找不到 {src}\n现有：{have}")
    raw = src.read_bytes()
    doc = json.loads(raw.decode("utf-8"))
    sha = hashlib.sha256(raw).hexdigest()

    def lit(x):
        return repr(x)

    caveats = doc.get("caveats", [])
    cav = "\n".join(f"    {lit(c)}," for c in caveats)
    out = HERE / "calibration_const.py"
    out.write_text(
        f'# -*- coding: utf-8 -*-\n'
        f'"""标定常数，**代码内常驻** —— 交付安卓端时不必随包带 JSON。\n\n'
        f"由 tools/gen_calibration_const.py 从 标定参数/{name} 生成，逐值相同。\n"
        f"⚠️ 要换标定请换 JSON 再重新生成；手改本文件会被自检 t23 抓出来。\n\n"
        f"标定版本：{doc.get('version')}\n"
        f"JSON 的 SHA-256：{sha}\n"
        f'"""\n\n'
        f"SOURCE_JSON = {lit(name)}\n"
        f"SOURCE_SHA256 = {lit(sha)}\n"
        f"VERSION = {lit(doc.get('version'))}\n"
        f"CREATED = {lit(doc.get('created'))}\n\n"
        f"WAVELENGTHS_NM = {lit(doc.get('wavelengths_nm'))}\n"
        f"RHO_CM = {lit(doc.get('rho_cm'))}\n"
        f"GAIN_CORRECTION = {lit(doc.get('gain_correction'))}\n"
        f"# 降氧标定：TOI_真 = k·TOI_读 + b。k=1/b=0 表示**尚未标定**，\n"
        f"# 此时 TOI 只是趋势量，不是绝对血氧值 —— 必须在界面上显形。\n"
        f"K = {lit(doc.get('k'))}\n"
        f"B = {lit(doc.get('b'))}\n"
        f"CALIBRATED = {lit(not (doc.get('k') == 1.0 and doc.get('b') == 0.0))}\n\n"
        f"# 这份标定是按**哪个采集通道**的探头标的。2026-10-29 决定四个通道\n"
        f"# 共用它，所以别的通道的 TOI 绝对值不可信（相对变化仍可看）。\n"
        f"CAL_CHANNEL = 1\n\n"
        f"CAVEATS = (\n{cav}\n)\n",
        encoding="utf-8")
    print(f"→ {out}")
    print(f"  版本 {doc.get('version')}　G(λ)={doc.get('gain_correction')}")
    print(f"  k={doc.get('k')} b={doc.get('b')}　JSON SHA-256 {sha[:16]}…")
    return out


if __name__ == "__main__":
    generate(sys.argv[1] if len(sys.argv) > 1 else DEFAULT)
