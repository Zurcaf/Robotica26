"""Test: the recomputed blocks must equal the original study's blocks on the same grid and search
domain (reference files in validation/reference/), and numbers.tex must equal the macros recomputed
from results/. Also lists (without failing) what changes with the non-truncating search domain and
against the provisional numbers.tex. Reads results/ and validation/reference/; prints a table and
writes results/test_report.json. Exit code 0 = pass.
"""
from __future__ import annotations

import json
import re
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
PKG = HERE.parent
sys.path.insert(0, str(PKG))
from study import numbers  # noqa: E402

REF = HERE / "reference"


def _mm(b):
    """BLOCK record (m) -> [area mm2, a, L, W, top] as in the original study's files."""
    if b is None:
        return None
    return [round(b["area_m2"] * 1e6), round(b["start_from_axis_m"] * 1000), round(b["depth_m"] * 1000),
            round(b["width_m"] * 1000), round(b["top_below_base_m"] * 1000)]


def _same(got, exp):
    if got is None or exp is None:
        return got is None and exp is None
    return all(abs(a - b) < 0.5 for a, b in zip(got, exp))


def _fmt(b):
    if b is None:
        return "none"
    return f"{b[3] / 1000:.1f}x{b[2] / 1000:.1f} m, start {b[1] / 1000:+.1f}, top {b[4] / 1000:+.1f}"


def run(results: Path, numbers_tex: Path):
    main = json.load(open(results / "curves.json"))
    old = json.load(open(results / "curves_old_domain.json"))
    refpts = json.load(open(results / "reference_points.json"))
    rows = []

    def check(name, got, exp):
        rows.append(dict(item=name, expected=_fmt(exp), got=_fmt(got), ok=_same(got, exp)))

    def curve(cur, mounting, H, kind):
        c = [x for x in cur if x["mounting"] == mounting and abs(x["height_m"] * 1000 - H) < 1]
        return _mm(c[0][kind])

    # 1. suspended mounting, original domain (x from -1.5 m), 17 heights x reach-only/printable
    for r in json.load(open(REF / "original_curves_ceiling.json")):
        kind = "printable" if r["com_peca"] else "reach_only"
        check(f"suspended (old domain) H={r['H'] / 1000:.1f} {kind}", curve(old, "suspended", r["H"], kind), r["bloco"])
    # 2. floor and pedestal (floor variant)
    for r in json.load(open(REF / "original_curves_floor_variant.json")):
        mnt = {"chao": "floor", "livre": "pedestal"}[r["caso"]]
        kind = "printable" if r["com_peca"] else "reach_only"
        check(f"{mnt} H={r['H'] / 1000:.1f} {kind}", curve(main, mnt, r["H"], kind), r["bloco"])
    # 3. control case (suspended with floor-variant limits), nozzle vertical, original domain
    for r in json.load(open(REF / "original_control_case.json")):
        if r["caso"] == "livre" and r["T"] == 0.0:
            check(f"control (old domain) H={r['H'] / 1000:.1f} printable", refpts[f"control_H{int(r['H'])}"]["block_mm"], r["bloco"])
    # 4. blocks of the original continuity study (heights off the 0.2 m grid)
    for f, pairs in (("original_blocks_ceiling.json", (("teto_eixo_T0_H05", "suspended_H500"), ("teto_eixo_T0_H06", "suspended_H600"),
                                                         ("teto_eixo_T0_H07", "suspended_H700"), ("teto_lado_T0_H05", "suspended_one_side_H500"),
                                                         ("teto_lado_T0_H10", "suspended_one_side_H1000"))),
                     ("original_blocks_floor_variant.json", (("portico_T0_H15", "pedestal_H1500"), ("chao_T0_H10", "floor_H1000")))):
        ref = json.load(open(REF / f))
        for k_ref, k_new in pairs:
            check(f"{k_new} (continuity-study block)", refpts[k_new]["block_mm"], ref[k_ref]["bloco"])
    # 5. numbers.tex = macros recomputed from results
    tex = numbers_tex.read_text()
    written = dict(re.findall(r"\\newcommand\{\\(\w+)\}\{([^}]*)\}", tex))
    recomputed = numbers.macros(results)
    for k, v in recomputed.items():
        rows.append(dict(item=f"numbers.tex \\{k}", expected=v, got=written.get(k, "missing"), ok=written.get(k) == v))
    prov = dict(re.findall(r"\\newcommand\{\\(\w+)\}\{([^}]*)\}", (REF / "numbers_provisional.tex").read_text()))
    for k in prov:
        if k not in written:
            rows.append(dict(item=f"numbers.tex keeps \\{k}", expected="present", got="missing", ok=False))
    # informational: domain effect and provisional numbers
    info = []
    for mnt in ("suspended", "control"):
        for c_new in [x for x in main if x["mounting"] == mnt]:
            for kind in ("reach_only", "printable"):
                a, b = _mm(c_new[kind]), curve(old, mnt, c_new["height_m"] * 1000, kind)
                if not _same(a, b):
                    info.append(f"domain: {mnt} H={c_new['height_m']:.1f} {kind}: old domain {_fmt(b)} "
                                f"(area {b[0] / 1e6 if b else 0:.2f}) -> x from -3.4 m {_fmt(a)} (area {a[0] / 1e6 if a else 0:.2f})")
    for k, v in prov.items():
        if k in written and written[k].replace("\\,", "") != v.replace("\\,", ""):
            info.append(f"numbers.tex: \\{k} provisional {v} -> generated {written[k]}")
    return rows, info


def main(results=PKG / "results", numbers_tex=PKG.parent / "numbers.tex"):
    rows, info = run(Path(results), Path(numbers_tex))
    w = max(len(r["item"]) for r in rows)
    print(f"{'item':<{w}}  {'result':6s}  expected  |  got")
    for r in rows:
        print(f"{r['item']:<{w}}  {'PASS' if r['ok'] else 'FAIL':6s}  {r['expected']}  |  {r['got']}")
    n_fail = sum(not r["ok"] for r in rows)
    print(f"\n{len(rows) - n_fail}/{len(rows)} checks passed")
    if info:
        print("\nDifferences that are expected (not failures):")
        for s in info:
            print("  " + s)
    json.dump(dict(rows=rows, informational=info, passed=n_fail == 0), open(Path(results) / "test_report.json", "w"), indent=1)
    return n_fail == 0


if __name__ == "__main__":
    sys.exit(0 if main() else 1)
