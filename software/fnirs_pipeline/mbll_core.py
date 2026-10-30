"""MBLL 基础公式与消光系数表（替代 nirsimple.preprocessing）。"""

from __future__ import annotations

import importlib
import warnings
from pathlib import Path

import numpy as np

_TABLES_DIR = Path(__file__).resolve().parent / "tables"


def get_dpf(wavelength_nm: float, age: float) -> float:
    """
    差分路径长度因子 DPF（Scholkmann & Wolf, 2013）。

    与 nirsimple.preprocessing.get_dpf 公式一致。
    """
    wl = float(wavelength_nm)
    return (
        223.3
        + 0.05624 * float(age) ** 0.8493
        - 5.723e-7 * wl**3
        + 0.001245 * wl**2
        - 0.9025 * wl
    )


def intensities_to_od_changes(
    intensities: np.ndarray,
    refs: list[float] | np.ndarray | None = None,
) -> np.ndarray:
    """
    光强 → 相对光密度变化 ΔOD。

    ΔOD = -log10(I_t / I_ref)；无 refs 时 I_ref 为各通道时间均值。
    形状：(n_channels, n_timepoints)。
    """
    data = np.asarray(intensities, dtype=float)
    if refs is None:
        means = np.mean(np.abs(data), axis=1, keepdims=True)
        delta_od = -np.log10(np.abs(data) / means)
    else:
        references = np.asarray(refs, dtype=float).reshape(-1, 1)
        delta_od = -np.log10(np.abs(data) / references)
        if np.any(references <= 0):
            warnings.warn("some references are negative or equal to zero", stacklevel=2)
    if np.any(data <= 0):
        warnings.warn("some intensities are negative or equal to zero", stacklevel=2)
    return delta_od


def read_extinction_csv(table: str = "wray") -> np.ndarray:
    """直接从 CSV 读消光系数表，返回 (n, 3) 的 [波长, HbO, HbR]。

    **数值源头**，但解码链不走这条路 —— 见下面 `hemoglobin_extinctions`。
    自检 t22 用它把代码内的表核一遍，确保两边没分叉。
    用标准库 `csv` 而不是 pandas：这个函数会被自检调用，而自检
    不该把 pandas 拖进来。
    """
    import csv

    ex_path = _TABLES_DIR / f"{table}.csv"
    with ex_path.open(encoding="utf-8", newline="") as fh:
        rows = list(csv.DictReader(fh))
    return np.array([[float(r["lambda"]), float(r["hbo"]), float(r["hbr"])]
                     for r in rows], dtype=float)


def hemoglobin_extinctions(
    wavelengths: list[float],
    table: str = "wray",
) -> np.ndarray:
    """
    HbO/HbR 摩尔消光系数，插值到目标波长。

    返回 shape (n_wavelengths, 2)，列顺序为 [hbo, hbr]。

    ⚠️ 2026-10-30 起读的是**代码内常驻**的 `tables/<table>.py`，
       不再 `pd.read_csv`。两个理由都是实打实的问题：

       ① `.gitignore` 的 `*.csv` 把 `tables/wray.csv` 排除在版本控制外了。
          也就是说这张「整个 TOI 计算都依赖的物理常数表」只存在于原作者
          那台机器上 —— 把仓库导出到别处当场 FileNotFoundError。
          （CSV 现已加例外规则入库，但依赖落在 .py 上更稳。）
       ② 解码链要交付安卓端。读一张 124 行的常数表不值得拖一个 pandas
          进来，也不该随包带数据文件。

       数值**一个没动**：.py 由 CSV 生成，自检 t22 两边逐位核对。
    """
    try:
        mod = importlib.import_module(f".tables.{table}", __package__)
    except ModuleNotFoundError as e:                       # noqa: BLE001
        raise ValueError(
            f"没有消光系数表 {table!r}。若刚加了 {table}.csv，"
            f"先跑 tools/gen_extinction_table.py {table} 生成 .py") from e
    table_wls = np.asarray(mod.WAVELENGTH_NM, dtype=float)
    hbo = np.asarray(mod.HBO, dtype=float)
    hbr = np.asarray(mod.HBR, dtype=float)
    return np.column_stack(
        [
            np.interp(wavelengths, table_wls, hbo),
            np.interp(wavelengths, table_wls, hbr),
        ]
    )


def mbll_hbo_hbr(
    delta_od: np.ndarray,
    ch_names: list[str],
    ch_wls: list[float],
    ch_dpfs: list[float],
    ch_distances: list[float],
    *,
    unit: str = "cm",
    table: str = "wray",
) -> tuple[np.ndarray, list[str], list[str]]:
    """
    双波长经典 MBLL，反演 HbO/HbR（兼容旧脚本 nirsimple.mbll 接口）。

    返回 (delta_c, new_ch_names, new_ch_types)。
    delta_c shape: (2 * n_logical_channels, n_timepoints)，行交替 hbo/hbr。
    """
    if unit == "cm":
        distances = [float(d) for d in ch_distances]
    elif unit == "mm":
        distances = [float(d) / 10.0 for d in ch_distances]
    else:
        raise ValueError("unit should be 'cm' or 'mm'")

    delta_c_blocks: list[np.ndarray] = []
    new_ch_names: list[str] = []
    new_ch_types: list[str] = []

    for name in np.unique(ch_names):
        idx_pair = [idx for idx, ch in enumerate(ch_names) if ch == name]
        if len(idx_pair) != 2:
            raise ValueError(f"channel {name!r} must have exactly two wavelengths for mbll_hbo_hbr")

        idx_1, idx_2 = idx_pair
        sub_delta_od = np.stack([delta_od[idx_1], delta_od[idx_2]], axis=0)
        sub_delta_od = np.swapaxes(sub_delta_od, 0, 1)[:, :, np.newaxis]

        ex = hemoglobin_extinctions([ch_wls[idx_1], ch_wls[idx_2]], table=table)
        ex_inv = np.linalg.inv(ex)
        ex_inv = np.tile(ex_inv, (sub_delta_od.shape[0], 1, 1))

        pathlength = np.array(
            [
                ch_dpfs[idx_1] * distances[idx_1],
                ch_dpfs[idx_2] * distances[idx_2],
            ],
            dtype=float,
        )
        pathlength = np.tile(pathlength, (sub_delta_od.shape[0], 1))[:, :, np.newaxis]

        sub_delta_c = np.matmul(ex_inv, sub_delta_od / pathlength)
        sub_delta_c = np.swapaxes(sub_delta_c, 0, 1)

        delta_c_blocks.append(sub_delta_c[0])
        delta_c_blocks.append(sub_delta_c[1])
        new_ch_names.extend([name, name])
        new_ch_types.extend(["hbo", "hbr"])

    delta_c = np.squeeze(np.array(delta_c_blocks))
    return delta_c, new_ch_names, new_ch_types
