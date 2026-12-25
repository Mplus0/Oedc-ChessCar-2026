"""Batch evaluation suite over suite_seeds.json for solo, dual, and golden matches."""
import argparse
import json
import statistics
from pathlib import Path
import numpy as np

from run_match import run


def load_seeds(split, limit=None):
    data = json.loads((Path(__file__).resolve().parent / "suite_seeds.json").read_text())
    seeds = list(data[split])
    return seeds[:limit] if limit else seeds


def eval_solo(seeds, *, white=False, mirror=False):
    rows = []
    for seed in seeds:
        r = run(seed, white=white, golden=False, dual=False, mirror=mirror)
        score = r["white"] if white else r["red"]
        gd = r["goal_depth"][0]
        rows.append(dict(
            seed=seed, score=score, count=gd["count"],
            avg_depth=gd["avg"], min_depth=gd["min"], max_depth=gd["max"],
            wall=r["wall_contact_steps"][0], slow_s=r["max_unfinished_slow_s"][0],
            p95_ms=r["ms"][0][1], p99_ms=r["ms"][0][2], first_full=r["first_full"][0],
        ))
        print(f"[SOLO] seed={seed} score={score:2d}/45 n={gd['count']:2d} "
              f"depth={gd['avg']:.3f}m(min {gd['min']:.3f}) "
              f"slow={r['max_unfinished_slow_s'][0]:4.1f}s wall={r['wall_contact_steps'][0]} "
              f"p95={r['ms'][0][1]:.2f}ms", flush=True)
    scores = [x["score"] for x in rows]
    depths = [x["avg_depth"] for x in rows if x["count"]]
    min_depths = [x["min_depth"] for x in rows if x["count"]]
    print(f"SOLO SUMMARY ({len(rows)}): mean={statistics.mean(scores):.2f} "
          f"median={statistics.median(scores):.1f} min={min(scores)} full={sum(s==45 for s in scores)}/{len(rows)} "
          f"avg_depth={statistics.mean(depths):.3f}m min_depth={statistics.mean(min_depths):.3f}m "
          f"max_slow={max(x['slow_s'] for x in rows):.2f}s wall={sum(x['wall'] for x in rows)} "
          f"p95_max={max(x['p95_ms'] for x in rows):.2f}ms", flush=True)
    return rows


def eval_golden(seeds, *, white=False, mirror=False):
    rows = []
    for seed in seeds:
        r = run(seed, white=white, golden=True, dual=False, mirror=mirror)
        won = r["result"] == ("white" if white else "red")
        rows.append(dict(seed=seed, won=won, time=r["final_time"], wall=r["wall_contact_steps"][0]))
        print(f"[GOLDEN] seed={seed} result={r['result']:5s} time={r['final_time']:5.2f}s "
              f"wall={r['wall_contact_steps'][0]}", flush=True)
    times = [x["time"] for x in rows if x["won"]]
    p90 = float(np.percentile(times, 90)) if times else 0.
    print(f"GOLDEN SUMMARY ({len(rows)}): win={len(times)}/{len(rows)} "
          f"mean={statistics.mean(times):.2f}s p90={p90:.2f}s max={max(times):.2f}s "
          f"wall={sum(x['wall'] for x in rows)}", flush=True)
    return rows


def eval_dual(seeds):
    rows = []
    for seed in seeds:
        r = run(seed, dual=True)
        gd_r, gd_w = r["goal_depth"]
        rows.append(dict(
            seed=seed, red=r["red"], white=r["white"], result=r["result"],
            contact_s=r["longest_contact_s"], wall=sum(r["wall_contact_steps"]),
            avg_depth=(gd_r["avg"] + gd_w["avg"]) / 2 if gd_r["count"] and gd_w["count"] else 0.,
        ))
        print(f"[DUAL] seed={seed} R:W={r['red']:2d}:{r['white']:2d} ({r['result']:5s}) "
              f"depth=({gd_r['avg']:.3f}/{gd_w['avg']:.3f}) "
              f"max_contact={r['longest_contact_s']:.3f}s wall={sum(r['wall_contact_steps'])}", flush=True)
    print(f"DUAL SUMMARY ({len(rows)}): red_mean={statistics.mean(x['red'] for x in rows):.2f} "
          f"white_mean={statistics.mean(x['white'] for x in rows):.2f} "
          f"max_contact={max(x['contact_s'] for x in rows):.3f}s wall={sum(x['wall'] for x in rows)}", flush=True)
    return rows


def main():
    p = argparse.ArgumentParser(description="Run batch evaluation on suite_seeds.json")
    p.add_argument("--split", choices=("dev", "val", "regression"), default="dev")
    p.add_argument("--mode", choices=("solo", "golden", "dual", "all"), default="solo")
    p.add_argument("--limit", type=int, default=None)
    p.add_argument("--white", action="store_true")
    p.add_argument("--mirror", action="store_true")
    args = p.parse_args()
    seeds = load_seeds(args.split, args.limit)
    if args.mode in ("solo", "all"):
        eval_solo(seeds, white=args.white, mirror=args.mirror)
    if args.mode in ("golden", "all"):
        eval_golden(seeds, white=args.white, mirror=args.mirror)
    if args.mode in ("dual", "all"):
        eval_dual(seeds)


if __name__ == "__main__":
    main()
