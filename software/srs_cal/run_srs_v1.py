# -*- coding: utf-8 -*-
"""旧入口。实际标定和验证见 srs_cal.calibrate_srs。"""
import sys
from pathlib import Path

if not __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from srs_cal.calibrate_srs import (  # noqa: F401
    CAL_DIR, DATA_DIR, DOCS_FIG, N, RHO, WL, batch_se, flat_is_linear,
    load_measured, main, measured_slopes, recover_mua, so2_cost, toi_cost,
)

if __name__ == "__main__":
    raise SystemExit(main())
