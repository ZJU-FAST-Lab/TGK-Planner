#!/usr/bin/env python3
"""Goal benchmark for the headless TGK-Planner simulation (OSRR replication).

Sends N random goals 10-15 m away from the hovering quadrotor (Table I of the paper: "10-15m goals in
150 obstacles environment"), waits for the planner's own front-end report on /rosout, lets the drone
fly to the goal, and summarises the first trajectory found by the kinodynamic front-end:
success rate, computing time, segment number, control cost (acceleration integral), duration, length.

Environment: N_GOALS (30), SEED (1), TGK_OUT (output directory), GOAL_TIMEOUT (s to reach a goal, 40).
"""
import csv
import json
import math
import os
import random
import re
import threading

import numpy as np
import rospy
from nav_msgs.msg import Odometry
from quadrotor_msgs.msg import PositionCommand
from rosgraph_msgs.msg import Log
from self_msgs_and_srvs.srv import GlbObsRcv
from sensor_msgs import point_cloud2
from sensor_msgs.msg import PointCloud2

# Paper, Table I, "Proposed First Traj." row.
PAPER = {"time_ms": 4.76, "seg": 4.05, "ctrl_cost": 24.97, "duration": 5.49, "length": 13.21, "succ": 96.01}
# Pass criterion, fixed before the first run (see the replication log).
MIN_SUCC = 90.0
MAX_TIME_MS = 3.0 * PAPER["time_ms"]
LEN_TOL = 0.20
MIN_CLEARANCE = 0.1

FLOAT = r"([-+0-9.eE]+|nan|inf)"
FIELDS = {
    "seg": r"seg nums:\s*" + FLOAT,
    "time_s": r"-\s+time:\s*" + FLOAT,
    "ctrl_cost": r"acc integral:\s*" + FLOAT,
    "jerk": r"jerk integral:\s*" + FLOAT,
    "duration": r"traj duration:\s*" + FLOAT,
    "length": r"path length:\s*" + FLOAT,
}


def parse_report(text):
    out = {}
    for key, pat in FIELDS.items():
        m = re.search(pat, text)
        out[key] = float(m.group(1)) if m else float("nan")
    return out


class Bench:
    def __init__(self):
        self.lock = threading.Lock()
        self.pos = None
        self.speed = 0.0
        self.obs = None
        self.logs = []
        self.track = False
        self.min_clear = float("inf")
        rospy.Subscriber("/visual_slam/odom", Odometry, self.odom_cb, queue_size=50)
        rospy.Subscriber("/random_forest/all_map", PointCloud2, self.map_cb, queue_size=1)
        rospy.Subscriber("/rosout_agg", Log, self.log_cb, queue_size=1000)
        self.goal_pub = rospy.Publisher("/goal", PositionCommand, queue_size=1)
        self.last_check = rospy.Time(0)

    def odom_cb(self, msg):
        p = msg.pose.pose.position
        v = msg.twist.twist.linear
        with self.lock:
            self.pos = np.array([p.x, p.y, p.z])
            self.speed = math.sqrt(v.x * v.x + v.y * v.y + v.z * v.z)
        now = rospy.Time.now()
        if self.track and self.obs is not None and (now - self.last_check).to_sec() > 0.05:
            self.last_check = now
            self.min_clear = min(self.min_clear, self.clearance(self.pos))

    def map_cb(self, msg):
        pts = np.array([[x, y, z] for x, y, z in point_cloud2.read_points(msg, ("x", "y", "z"), skip_nans=True)])
        if len(pts):
            self.obs = pts

    def log_cb(self, msg):
        if msg.name.endswith("state_machine_node"):
            with self.lock:
                self.logs.append((msg.header.stamp.to_sec(), msg.msg))

    def clearance(self, p):
        return float(np.min(np.linalg.norm(self.obs - p, axis=1)))

    def sample_goal(self, rng, start):
        for _ in range(5000):
            d = rng.uniform(10.0, 15.0)
            a = rng.uniform(-math.pi, math.pi)
            g = np.array([start[0] + d * math.cos(a), start[1] + d * math.sin(a), rng.uniform(1.0, 2.0)])
            if abs(g[0]) > 19.0 or abs(g[1]) > 19.0:
                continue
            if self.clearance(g) < 1.0:
                continue
            return g
        return None

    def wait_outcome(self, since, timeout=5.0):
        """Return (outcome, metrics, optimize_time) from the first front-end report after `since`."""
        deadline = rospy.Time.now() + rospy.Duration(timeout)
        while not rospy.is_shutdown() and rospy.Time.now() < deadline:
            rospy.sleep(0.05)
            with self.lock:
                msgs = [m for t, m in self.logs if t >= since]
            outcome, report = None, None
            for i, m in enumerate(msgs):
                if "[front-end first path]" in m:
                    outcome, report = "tree", m
                elif "one shot connected" in m:
                    nxt = [x for x in msgs[i + 1:] if "[front-end final path]" in x]
                    if not nxt:
                        break
                    outcome, report = "one_shot", nxt[0]
                elif "choose a bypass" in m:
                    outcome = "bypass"
                elif "NOT CONNECTED TO GOAL" in m or "found no valid end pos" in m or "Start pos collide" in m:
                    outcome = "fail"
                if outcome:
                    break
            if outcome:
                rospy.sleep(0.3)
                with self.lock:
                    later = [m for t, m in self.logs if t >= since]
                opt = [float(x.split(":")[1]) for x in later if x.startswith("optimize time:")]
                metrics = parse_report(report) if report else {}
                return outcome, metrics, (opt[0] if opt else float("nan"))
        return "timeout", {}, float("nan")


def mean(xs):
    xs = [x for x in xs if not math.isnan(x)]
    return sum(xs) / len(xs) if xs else float("nan")


def main():
    rospy.init_node("goal_benchmark", anonymous=True)
    n_goals = int(os.environ.get("N_GOALS", "30"))
    rng = random.Random(int(os.environ.get("SEED", "1")))
    out_dir = os.environ["TGK_OUT"]
    reach_timeout = float(os.environ.get("GOAL_TIMEOUT", "40"))
    b = Bench()

    rospy.loginfo("waiting for odometry and the global map")
    rospy.wait_for_service("/pub_glb_obs", timeout=120)
    srv = rospy.ServiceProxy("/pub_glb_obs", GlbObsRcv)
    while not rospy.is_shutdown() and (b.pos is None or b.obs is None):
        srv()
        rospy.sleep(1.0)
    print("[bench] map points: %d, start %s" % (len(b.obs), np.round(b.pos, 2)), flush=True)
    rospy.sleep(3.0)  # let the planner build its occupancy map

    rows = []
    b.track = True
    for i in range(n_goals):
        start = b.pos.copy()
        goal = b.sample_goal(rng, start)
        if goal is None:
            print("[bench] no valid goal from %s" % start, flush=True)
            break
        msg = PositionCommand()
        msg.header.stamp = rospy.Time.now()
        msg.position.x, msg.position.y, msg.position.z = goal
        since = rospy.Time.now().to_sec()
        b.goal_pub.publish(msg)
        outcome, met, opt = b.wait_outcome(since)
        t0 = rospy.Time.now()
        reached = False
        while not rospy.is_shutdown() and (rospy.Time.now() - t0).to_sec() < reach_timeout:
            if np.linalg.norm(b.pos - goal) < 0.5 and b.speed < 0.3:
                reached = True
                break
            rospy.sleep(0.1)
        row = {"goal": i, "dist": float(np.linalg.norm(goal - start)), "outcome": outcome, "reached": reached,
               "optimize_time_ms": opt * 1e3, "time_ms": met.get("time_s", float("nan")) * 1e3}
        row.update({k: met.get(k, float("nan")) for k in ("seg", "ctrl_cost", "jerk", "duration", "length")})
        rows.append(row)
        print("[bench] goal %2d dist %.2f m: %-8s time %.2f ms seg %s ctrl %.2f dur %.2f s len %.2f m "
              "opt %.2f ms reached %s" % (i, row["dist"], outcome, row["time_ms"], row["seg"], row["ctrl_cost"],
                                          row["duration"], row["length"], row["optimize_time_ms"], reached),
              flush=True)
        if not reached:
            rospy.sleep(2.0)

    b.track = False
    ok = [r for r in rows if r["outcome"] in ("tree", "one_shot")]
    succ = 100.0 * len(ok) / max(1, len(rows))
    res = {k: mean([r[k] for r in ok]) for k in ("time_ms", "seg", "ctrl_cost", "duration", "length")}
    res.update({"succ": succ, "n": len(rows), "one_shot": sum(r["outcome"] == "one_shot" for r in rows),
                "reached": sum(r["reached"] for r in rows), "min_clearance_m": b.min_clear,
                "optimize_time_ms": mean([r["optimize_time_ms"] for r in rows])})
    with open(os.path.join(out_dir, "goals.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()) if rows else ["goal"])
        w.writeheader()
        w.writerows(rows)
    with open(os.path.join(out_dir, "summary.json"), "w") as f:
        json.dump({"ours": res, "paper_table1": PAPER}, f, indent=2)

    print("[bench] %-24s %10s %10s" % ("metric (Table I)", "ours", "paper"))
    for k, label in (("time_ms", "comp. time (ms)"), ("seg", "seg. num"), ("ctrl_cost", "ctrl cost (m2/s3)"),
                     ("duration", "traj. duration (s)"), ("length", "traj. length (m)"), ("succ", "succ. rate (%)")):
        print("[bench] %-24s %10.2f %10.2f" % (label, res[k], PAPER[k]))
    print("[bench] goals %d, one-shot %d, reached %d, min clearance %.2f m, mean optimize time %.2f ms"
          % (res["n"], res["one_shot"], res["reached"], res["min_clearance_m"], res["optimize_time_ms"]))
    checks = [succ >= MIN_SUCC, res["time_ms"] <= MAX_TIME_MS,
              abs(res["length"] - PAPER["length"]) <= LEN_TOL * PAPER["length"], b.min_clear >= MIN_CLEARANCE,
              len(rows) == n_goals]
    verdict = "PASS" if all(checks) else "FAIL"
    print("[demo] RESULT: %s (succ %.1f%% >= %.0f; time %.2f ms <= %.2f; length %.2f m within 20%% of %.2f; "
          "min clearance %.2f m >= %.1f; goals %d/%d)" % (verdict, succ, MIN_SUCC, res["time_ms"], MAX_TIME_MS,
                                                          res["length"], PAPER["length"], b.min_clear,
                                                          MIN_CLEARANCE, len(rows), n_goals), flush=True)
    return 0 if verdict == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main())
