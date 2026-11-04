# -*- coding: utf-8 -*-
"""从仓库**生成**交付给安卓的 Python 包。

    python software/tools/build_android_bundle.py [输出目录]

默认产出 `software/dist/android_python/`，直接覆盖安卓工程的
`app/src/main/python/` 即可（那六个旧文件可以留着，互不冲突）。

⚠️ **为什么必须是生成的，不能手工拷贝。**
   这个项目已经被"拷贝分叉"害过三次 —— 三份 config.py 各自演进，
   连 `0x01` 代表哪个波长都不一样：

       APK 的 python/（10-30）   01=940 02=660              单探测器 3cm
       近红外解码.rar（07-15）    01=850 02=810 03=770 …     3cm + 1cm 短距
       当前设备                   01=670 02=770 03=810 …     3cm + 4cm

   拿旧那份解当前设备的帧，实测**波长解错 24/24、ADC 解错 13/24**
   （它按无符号读，而设备 ADC 有符号且真的过零）。

   所以：`BUNDLE.json` 记下来源 commit 与每个文件的 SHA-256，
   自检 t23 逐个核对。**安卓侧手改会被当场抓出来；要改请改仓库再重新生成。**
"""
from __future__ import annotations

import hashlib
import io
import json
import shutil
import subprocess
import sys
from datetime import datetime
from pathlib import Path

# Windows 控制台默认 GBK，打不出 ⚠ 之类的字符 —— 直接把 stdout 换成 UTF-8。
if hasattr(sys.stdout, "buffer"):
    sys.stdout = io.TextIOWrapper(sys.stdout.buffer, encoding="utf-8",
                                  errors="replace")

SOFT = Path(__file__).resolve().parents[1]

# 标定常数只用来往 BUNDLE.json 的 caveats 里写版本与探头编号，不参与打包。
if str(SOFT) not in sys.path:
    sys.path.insert(0, str(SOFT))
from srs_cal import calibration_const as CAL            # noqa: E402

# 交付清单。每一项都是实测追踪出来的 —— 封死界面库后把整条链跑一遍，
# 看 sys.modules 里实际加载了本仓库的哪些文件（见自检 t22 / t23）。
FILES = [
    # 接入说明。**跟着代码一起走** —— 文档和它描述的版本分家，就会变成
    # 这个项目已经吃过亏的那种"描述另一棵树的文档"（见 2026-10-30 记录）。
    ("android/README_安卓接入.md", "README_安卓接入.md"),
    # 安卓入口：Java 用 Chaquopy 调它的 dispatch_message()
    ("android/android_embedded_decode.py", "android_embedded_decode.py"),
    # 解码器门面
    ("srs_cal/decoder.py", "srs_cal/decoder.py"),
    ("srs_cal/calibration_const.py", "srs_cal/calibration_const.py"),
    # 解码链本体
    ("srs_cal/__init__.py", "srs_cal/__init__.py"),
    ("srs_cal/protocol.py", "srs_cal/protocol.py"),
    ("srs_cal/darksub.py", "srs_cal/darksub.py"),
    ("srs_cal/robust.py", "srs_cal/robust.py"),
    ("srs_cal/quality.py", "srs_cal/quality.py"),
    ("srs_cal/chpipe.py", "srs_cal/chpipe.py"),
    ("srs_cal/hardware.py", "srs_cal/hardware.py"),
    # 反演与消光系数
    ("fnirs_pipeline/__init__.py", "fnirs_pipeline/__init__.py"),
    ("fnirs_pipeline/srs.py", "fnirs_pipeline/srs.py"),
    ("fnirs_pipeline/mbll_core.py", "fnirs_pipeline/mbll_core.py"),
    ("fnirs_pipeline/tables/__init__.py", "fnirs_pipeline/tables/__init__.py"),
    ("fnirs_pipeline/tables/wray.py", "fnirs_pipeline/tables/wray.py"),
]

# 这些包**不许**出现在交付链路里。安卓上没有，也不该有。
FORBIDDEN = ("PyQt5", "pyqtgraph", "matplotlib", "tkinter", "pandas", "scipy")


def _sha(p: Path) -> str:
    return hashlib.sha256(p.read_bytes()).hexdigest()


def _git(*args: str) -> str:
    try:
        return subprocess.run(["git", *args], cwd=SOFT.parent,
                              capture_output=True, text=True,
                              check=True).stdout.strip()
    except Exception:                                        # noqa: BLE001
        return ""


def build(out_dir: Path) -> Path:
    missing = [s for s, _ in FILES if not (SOFT / s).exists()]
    if missing:
        raise SystemExit("源文件缺失：\n  " + "\n  ".join(missing))

    if out_dir.exists():
        shutil.rmtree(out_dir)
    manifest = {}
    total = 0
    for src, dst in FILES:
        s, d = SOFT / src, out_dir / dst
        d.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(s, d)
        manifest[dst] = {"from": src, "sha256": _sha(s),
                         "bytes": s.stat().st_size}
        total += s.stat().st_size

    dirty = bool(_git("status", "--porcelain"))
    bundle = {
        "name": "fNIRS SRS decoder for Android (Chaquopy)",
        "built_at": datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
        "source_commit": _git("rev-parse", "HEAD"),
        "source_branch": _git("rev-parse", "--abbrev-ref", "HEAD"),
        # ⚠️ 工作区有未提交改动时生成的包**无法追溯到一个 commit**。
        #    不拦，但记下来 —— 现场排障时这一行能省半天。
        "source_dirty": dirty,
        "entry": "android_embedded_decode.dispatch_message(json) -> json",
        "requires": ["numpy"],
        "forbidden_imports": list(FORBIDDEN),
        "total_bytes": total,
        "files": manifest,
        # 交付时最容易被忽略、后果最重的两条，写进清单里
        "caveats": [
            "k/b 未标定（k=1.0 b=0.0）：TOI 是趋势量，**不是绝对血氧值**。"
            "每个数据包里的 calibrated=false 必须在安卓界面上显形。",
            "四个采集通道共用 1 号通道的标定（cal_channel=1）。"
            "channel != cal_channel 时该通道的绝对值不可信，只能看相对变化。",
            # 同一条理由再往上一层：通道之间不能共用 G，机器之间也不能。
            f"G(λ) 是**单台器件的装配属性**（两个探测器之间的增益失配），"
            f"不跨探头、不跨整机转移。本包的 G 来自标定 "
            f"{CAL.VERSION}，探头/整机编号 "
            + (f"{CAL.CAL_UNIT}。" if CAL.CAL_UNIT is not None else
               "**未记录** —— 无法回查这份 G 属于哪台机器。")
            + "装到另一台机器上 G 就是错的，而且不会报错，只会悄悄偏。"
              "量产前必须改为一机一标（一机一包，或由设备上报 G）。",
            "serial_data 建议带 t_host_ms（这批字节从串口读到的时刻）。"
            "不给则退回 Python 自己的时钟，含 JNI 排队延迟；"
            "插值扣暗按时间插，时间轴偏了读数就偏。",
        ],
    }
    (out_dir / "BUNDLE.json").write_text(
        json.dumps(bundle, ensure_ascii=False, indent=2), encoding="utf-8")

    print(f"→ {out_dir}")
    print(f"  {len(FILES)} 个文件，{total/1024:.0f} KB，依赖只有 numpy")
    print(f"  来源 commit {bundle['source_commit'][:12] or '（非 git 仓库）'}"
          + ("  ⚠ 工作区有未提交改动" if dirty else ""))
    return out_dir


def verify(out_dir: Path) -> list[str]:
    """核对包内文件与仓库源文件逐位一致。返回不一致的清单。"""
    bad = []
    man = json.loads((out_dir / "BUNDLE.json").read_text(encoding="utf-8"))
    for dst, info in man["files"].items():
        f = out_dir / dst
        if not f.exists():
            bad.append(f"{dst}：包里缺失")
        elif _sha(f) != info["sha256"]:
            bad.append(f"{dst}：与仓库源文件不一致（被手改过？）")
        elif _sha(SOFT / info["from"]) != info["sha256"]:
            bad.append(f"{dst}：仓库源文件已变，包是旧的（请重新生成）")
    return bad


if __name__ == "__main__":
    out = Path(sys.argv[1]) if len(sys.argv) > 1 else SOFT / "dist" / "android_python"
    d = build(out.resolve())
    bad = verify(d)
    print("  校验：" + ("全部一致" if not bad else "✗ " + "；".join(bad)))
    sys.exit(1 if bad else 0)
