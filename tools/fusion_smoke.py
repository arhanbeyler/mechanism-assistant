"""
Regression smoke test in Fusion: builds every module's default design (the slider defaults, plus a four-bar)
through the add-in's local bridge, one request per module, and reports ok / design status / error.

Usage (Fusion running with the MechanismAssistant add-in, from the repository root):
    python tools/fusion_smoke.py              every module
    python tools/fusion_smoke.py geneva cam   only these (spline_involute: the DIN 5480 variant)
Each build replaces the drawing in the add-in's document.
"""

import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
import pipeline  # noqa: E402
from tools import bridge  # noqa: E402

VARIANTS = {"spline_involute": ("spline", {"spline_profile": "involute"})}     # a non-default choice worth building

CODE = '''
import time
pipeline, fourbar = reload_modules()
kind, extra = {kind!r}, {extra!r}
try:
    if kind == "fourbar":
        r = pipeline.design_from_params(crank_length_mm=30, output_swing_deg=60)
    else:
        kw = {{p["key"]: p["default"] for p in pipeline.MODULES[kind]["params"]}}
        kw = {{a: (None if v == 0 else v) for a, v in kw.items()}}
        kw.update(extra)
        r = pipeline.design_from_params(kind=kind, **kw)
    if r["status"] != "ok":
        print(kind, "design", r["status"])
    else:
        t = time.time()
        des = fourbar.build(r["fusion"])
        print(kind, "ok", des.rootComponent.occurrences.count, "occurrences", round(time.time() - t), "s")
except Exception as e:
    print(kind, "ERROR", str(e)[:200])
'''


def run(kind):
    kind, extra = VARIANTS.get(kind, (kind, {}))
    try:
        return bridge.execute(CODE.format(kind=kind, extra=extra))
    except RuntimeError as e:
        return f"{kind} ERROR {str(e)[-300:]}"


def main():
    kinds = sys.argv[1:] or ["fourbar"] + list(pipeline.MODULES) + list(VARIANTS)
    bad = 0
    for k in kinds:
        line = run(k)
        print(line)
        bad += " ok " not in f" {line} "
    print(f"\n{len(kinds) - bad}/{len(kinds)} built")
    return bad


if __name__ == "__main__":
    sys.exit(main())
