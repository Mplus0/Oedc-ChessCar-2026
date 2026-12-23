"""P10.9 大规模整场评测：120 s 常规赛与 60 s 金球加赛双队镜像批量统计。"""
import argparse
import statistics

import mujoco as mj
import numpy as np

from arena import Match, model
from referee import inside_ids


def run_match(m, seed, white, golden):
    g = Match(m, mj.MjData(m), seed=seed, white=white, golden=golden, contact=True, auto=True)
    car = m.body("car").id
    wall_hits = 0
    bad_retreat = 0
    while not g.ref.result:
        g.step()
        t = g.trip
        if t and t.active and t.phase == "retreat":
            vx, vy, w = g.drive.sent
            if t.lane.mode == "wing":
                if vx != 0. or w != 0. or vy * t.lane.push_side > 0.:
                    bad_retreat += 1
            else:
                if vx > 0. or vy != 0. or w != 0.:
                    bad_retreat += 1
        pairs = m.geom_bodyid[g.data.contact.geom]
        if np.any(((pairs[:, 0] == car) & (pairs[:, 1] == 0))
                  | ((pairs[:, 1] == car) & (pairs[:, 0] == 0))):
            wall_hits += 1
    own_score = g.ref.score.white if white else g.ref.score.red
    own_valid = sum(1 for i in g.ref.score.valid_ids if (i >= 16) == white)
    all_in_goal = inside_ids(g.data, white=white)
    enemy_in_goal = sum(1 for i in all_in_goal if (i >= 16) != white)
    lost_total = sum(len(tr["lost"]) for tr in g.agent.trips)
    return {
        "seed": seed,
        "team": g.team,
        "result": g.ref.result,
        "won": g.ref.result == g.team,
        "score": own_score,
        "own_valid": own_valid,
        "enemy_in_goal": enemy_in_goal,
        "time": g.data.time,
        "trips": len(g.agent.trips),
        "success_trips": sum(1 for tr in g.agent.trips if tr["phase"] == "success"),
        "lost": lost_total,
        "wall": wall_hits,
        "bad_retreat": bad_retreat,
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--seeds", type=int, default=6)
    parser.add_argument("--mode", choices=("both", "regular", "golden"), default="both")
    args = parser.parse_args()
    m = model()

    if args.mode in ("both", "regular"):
        print("=== REGULAR 120s ===")
        rows = []
        for seed in range(args.seeds):
            for white in (False, True):
                r = run_match(m, seed, white, False)
                rows.append(r)
                print(f"seed={seed:2d} {r['team']:5s} score={r['score']:2d}/45 "
                      f"own={r['own_valid']:2d} enemy_in={r['enemy_in_goal']:2d} "
                      f"trips={r['success_trips']}/{r['trips']} lost={r['lost']} "
                      f"wall={r['wall']} bad_ret={r['bad_retreat']}", flush=True)
        scores = [r["score"] for r in rows]
        ge25 = sum(s >= 25 for s in scores)
        print(f"REGULAR SUMMARY ({len(rows)} matches): mean={statistics.mean(scores):.1f} "
              f"median={statistics.median(scores):.1f} min={min(scores)} max={max(scores)} "
              f">=25: {ge25}/{len(rows)} wall={sum(r['wall'] for r in rows)} "
              f"bad_ret={sum(r['bad_retreat'] for r in rows)} lost={sum(r['lost'] for r in rows)}", flush=True)

    if args.mode in ("both", "golden"):
        print("=== GOLDEN 60s ===")
        rows = []
        for seed in range(args.seeds):
            for white in (False, True):
                r = run_match(m, seed, white, True)
                rows.append(r)
                print(f"seed={seed:2d} {r['team']:5s} result={r['result']:5s} "
                      f"time={r['time']:5.2f}s wall={r['wall']}", flush=True)
        wins = [r for r in rows if r["won"]]
        times = [r["time"] for r in wins]
        print(f"GOLDEN SUMMARY ({len(rows)} matches): win={len(wins)}/{len(rows)} "
              f"mean_t={statistics.mean(times):.2f}s max_t={max(times):.2f}s "
              f"wall={sum(r['wall'] for r in rows)}", flush=True)


if __name__ == "__main__":
    main()
