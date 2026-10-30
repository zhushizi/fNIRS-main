# -*- coding: utf-8 -*-
"""验证、对照与出图用的独立脚本。

**不是运行时依赖** —— `srs_cal` / `fnirs_pipeline` 都不 import 这里的东西，
只有自检会引用 `srs_reference`（拿一份独立写的参考实现来对账）。

这个 `__init__.py` 是 2026-10-30 加的，为的是让
`from tools.srs_reference import ...` 成为**正经的包路径导入**。

改之前自检里写的是裸名 `from srs_reference import ...`，靠
`sys.path.insert(0, .../tools)` 在运行时兜住。运行没问题，但编辑器做静态
分析时不会执行那行 insert，于是一直给这个导入划波浪线 —— 一条长期挂在那里
的假警告，会把真警告淹掉。

⚠️ 目录里的脚本彼此之间仍用裸名互相 import（如 `from srs_reference import
   attenuation`）。那是按「直接 `python tools/xxx.py` 跑」设计的：那种跑法
   下脚本自己的目录就在 `sys.path` 里。加这个文件不影响它们。
"""
