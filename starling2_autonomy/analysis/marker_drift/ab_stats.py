#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""조건 간 드리프트 비교 통계 (표준 라이브러리만).

실기 런 폴더(`marker_drift_flight.py` 출력: md_<조건><런>_<시각>_drift_log.csv …)에서 런별 **정지 시 값**을 뽑아
조건별 표와 정확 순위 검정(Mann-Whitney 독립 / Wilcoxon 부호순위 짝)을 낸다. docs/12 2026-11-24 설계.

런별 지표 (모두 out 레그 move_out 구간의 첫/마지막 태그 추정 행 기준):
  out_err      정지 시 along 오차 = 자기 추정 − 태그 실측 (m)  ← 주 지표(최종 드리프트 E)
  standoff_dm  이격 변화 = 정지 시 실측 이격 − 출발 실측 이격 (m, + = 현수막에서 멀어짐)
  eps_deg      헤딩-위치 프레임 편향 = atan(standoff_dm / 실측 along 이동)  (°)
  scale        along 스케일 = 자기 추정 이동 / 실측 이동
  back_err     복귀 정지 시 along 오차 (m)
  along_true   정지 시 실측 along (m; 4.5 미만이면 가드/상한 조기 정지)

사용:
  python3 ab_stats.py <런 폴더 또는 glob>...  [--a A --b B] [--pairs A1:B1,A2:B2] [--exclude A2] [--json out.json]
"""
import argparse, csv, glob, json, math, os, re, sys
from functools import lru_cache


def _f(x):
    try:
        return float(x)
    except (TypeError, ValueError):
        return float("nan")


def read_run(run_dir):
    logs = glob.glob(os.path.join(run_dir, "*_drift_log.csv"))
    if not logs:
        return None
    name = os.path.basename(logs[0])
    m = re.match(r"md_([A-Za-z]+)(\d+)_", name)
    cond, run = (m.group(1), int(m.group(2))) if m else ("?", 0)
    with open(logs[0], encoding="utf-8") as fh:
        rows = list(csv.DictReader(fh))

    def seg(leg, stage):
        return [r for r in rows if r["leg"] == leg and r["stage"] == stage
                and r["truth_along"] not in ("", "nan") and r["err_along"] not in ("", "nan")]

    out, back = seg("out", "move_out"), seg("back", "move_back")
    res = {"dir": run_dir, "cond": cond, "run": run, "label": "%s%d" % (cond, run)}
    if len(out) >= 2:
        a0, a1 = out[0], out[-1]
        along_mv = _f(a1["truth_along"]) - _f(a0["truth_along"])
        own_mv = _f(a1["own_along_b"]) - _f(a0["own_along_b"])
        sdm = _f(a1["truth_standoff"]) - _f(a0["truth_standoff"])
        ok = along_mv > 0.5
        res.update(out_err=_f(a1["err_along"]), standoff_dm=sdm,
                   eps_deg=math.degrees(math.atan2(sdm, along_mv)) if ok else float("nan"),
                   scale=own_mv / along_mv if ok else float("nan"),
                   along_true=_f(a1["truth_along"]), standoff_stop=_f(a1["truth_standoff"]),
                   standoff_start=_f(a0["truth_standoff"]), n_out_rows=len(out))
    if back:
        res["back_err"] = _f(back[-1]["err_along"])
    ev = glob.glob(os.path.join(run_dir, "*_events.csv"))
    if ev:
        with open(ev[0], encoding="utf-8") as fh:
            for r in csv.DictReader(fh):
                sr = r.get("stop_reason") or ""
                tag = (r.get("label") or "") + " " + (r.get("event") or "")
                if sr and "out" in tag:
                    res["out_stop"] = sr
                elif sr and "back" in tag:
                    res["back_stop"] = sr
    return res


METRICS = [("out_err", "out 정지 along 오차 m"), ("standoff_dm", "이격 변화 m"), ("eps_deg", "편향 deg"),
           ("scale", "스케일"), ("back_err", "back 정지 오차 m"), ("along_true", "정지 along m")]


def _midranks(vals):
    order = sorted(range(len(vals)), key=lambda i: vals[i])
    ranks = [0.0] * len(vals)
    i = 0
    while i < len(order):
        j = i
        while j + 1 < len(order) and vals[order[j + 1]] == vals[order[i]]:
            j += 1
        for k in range(i, j + 1):
            ranks[order[k]] = (i + j) / 2.0 + 1.0
        i = j + 1
    return ranks


def mann_whitney_exact(x, y):
    """양측 정확 p (동점은 중간 순위; 분포는 동점 없는 가정 — 연속 측정값이라 충분)."""
    n1, n2 = len(x), len(y)
    ranks = _midranks(list(x) + list(y))
    r1 = sum(ranks[:n1])
    u1 = r1 - n1 * (n1 + 1) / 2.0
    u = min(u1, n1 * n2 - u1)

    @lru_cache(maxsize=None)
    def cnt(a, b, k):
        if k < 0:
            return 0
        if a == 0 or b == 0:
            return 1 if k == 0 else 0
        return cnt(a - 1, b, k - b) + cnt(a, b - 1, k)

    total = math.comb(n1 + n2, n1)
    lo = sum(cnt(n1, n2, k) for k in range(0, int(math.floor(u + 1e-9)) + 1))
    return {"U": u, "p": min(1.0, 2.0 * lo / total), "p_min": min(1.0, 2.0 / total), "n1": n1, "n2": n2}


def wilcoxon_exact(d):
    """부호순위 양측 정확 p (모든 부호 조합 열거, n ≤ 20). d = 쌍 차이, 0 은 제외."""
    d = [v for v in d if v == v and v != 0]
    n = len(d)
    if n == 0:
        return {"n": 0, "p": float("nan"), "p_min": float("nan"), "W": float("nan"), "n_pos": 0}
    rk = _midranks([abs(v) for v in d])
    wp = sum(r for r, v in zip(rk, d) if v > 0)
    wm = sum(r for r, v in zip(rk, d) if v < 0)
    w = min(wp, wm)
    cnt = 0
    for mask in range(1 << n):
        s = sum(rk[i] for i in range(n) if mask >> i & 1)
        if s <= w + 1e-9:
            cnt += 1
    return {"n": n, "W": w, "p": min(1.0, 2.0 * cnt / (1 << n)), "p_min": min(1.0, 2.0 / (1 << n)),
            "n_pos": sum(1 for v in d if v > 0)}


def mean_sd(v):
    v = [x for x in v if x == x]
    if not v:
        return float("nan"), float("nan"), 0
    m = sum(v) / len(v)
    sd = math.sqrt(sum((x - m) ** 2 for x in v) / (len(v) - 1)) if len(v) > 1 else float("nan")
    return m, sd, len(v)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("runs", nargs="+", help="런 폴더 또는 glob")
    ap.add_argument("--a", default="A")
    ap.add_argument("--b", default="B")
    ap.add_argument("--pairs", default="", help="짝 비교: A1:B1,A2:B2 …")
    ap.add_argument("--exclude", default="", help="제외 라벨: A2,A8")
    ap.add_argument("--json", default="")
    args = ap.parse_args(argv)
    dirs = []
    for pat in args.runs:
        hits = [h for h in sorted(glob.glob(pat)) if os.path.isdir(h)]
        dirs += hits or ([pat] if os.path.isdir(pat) else [])
    excl = set(s.strip() for s in args.exclude.split(",") if s.strip())
    runs = [r for r in (read_run(d) for d in dirs) if r and r["label"] not in excl and "out_err" in r]
    if not runs:
        print("런 없음")
        return 1
    runs.sort(key=lambda r: (r["cond"], r["run"]))
    nan = float("nan")
    print("런별 정지 시 값")
    print("%-5s %8s %9s %7s %6s %9s %7s  %s" % ("run", "out_err", "d_stand", "eps", "scale", "back_err", "along", "dir"))
    for r in runs:
        print("%-5s %+8.3f %+9.3f %+7.1f %6.3f %+9.3f %7.2f  %s" % (
            r["label"], r["out_err"], r["standoff_dm"], r["eps_deg"], r["scale"], r.get("back_err", nan),
            r["along_true"], os.path.basename(r["dir"])))
    res = {"runs": runs, "tests": {}}
    for cond in sorted(set(r["cond"] for r in runs)):
        print("\n조건 %s (n=%d)" % (cond, sum(1 for r in runs if r["cond"] == cond)))
        for k, name in METRICS:
            m, sd, n = mean_sd([r.get(k, nan) for r in runs if r["cond"] == cond])
            print("  %-22s mean %+8.3f  sd %7.3f  n %d" % (name, m, sd, n))
    A = [r for r in runs if r["cond"] == args.a]
    B = [r for r in runs if r["cond"] == args.b]
    if A and B:
        print("\n독립 비교 Mann-Whitney 정확 양측: %s(n=%d) vs %s(n=%d)" % (args.a, len(A), args.b, len(B)))
        for k, name in METRICS:
            x = [r[k] for r in A if k in r and r[k] == r[k]]
            y = [r[k] for r in B if k in r and r[k] == r[k]]
            if not x or not y:
                continue
            t = mann_whitney_exact(x, y)
            ma, sa, _ = mean_sd(x)
            mb, sb, _ = mean_sd(y)
            if len(x) + len(y) > 2 and sa == sa and sb == sb:
                sp = math.sqrt(((len(x) - 1) * sa ** 2 + (len(y) - 1) * sb ** 2) / (len(x) + len(y) - 2))
                dmin = 2.8 * sp * math.sqrt(1.0 / len(x) + 1.0 / len(y))  # alpha .05, power .8 (정규 근사)
            else:
                dmin = nan
            print("  %-22s %s %+8.3f  %s %+8.3f  diff %+8.3f  U %5.1f  p %.4f (min %.4f)  detectable ~ %.3f" % (
                name, args.a, ma, args.b, mb, mb - ma, t["U"], t["p"], t["p_min"], dmin))
            res["tests"]["mw_" + k] = dict(t, mean_a=ma, mean_b=mb, delta_detectable=dmin)
    if args.pairs:
        by = {r["label"]: r for r in runs}
        pairs = [p.split(":") for p in args.pairs.split(",") if ":" in p]
        print("\n짝 비교 Wilcoxon 부호순위 정확 양측 (%s)" % args.pairs)
        for k, name in METRICS:
            d = [by[b][k] - by[a][k] for a, b in pairs if a in by and b in by and k in by[a] and k in by[b]]
            d = [v for v in d if v == v]
            if not d:
                continue
            t = wilcoxon_exact(d)
            print("  %-22s n %d  B-A mean %+8.3f  pos %d/%d  W %5.1f  p %.4f (min %.4f)" % (
                name, t["n"], sum(d) / len(d), t["n_pos"], t["n"], t["W"], t["p"], t["p_min"]))
            res["tests"]["wx_" + k] = dict(t, diffs=d)
    if args.json:
        with open(args.json, "w", encoding="utf-8") as fh:
            json.dump(res, fh, ensure_ascii=False, indent=1)
        print("\nJSON ->", args.json)
    return 0


if __name__ == "__main__":
    sys.exit(main())
