"""Run a seeded kinematic check of the mission and optionally render a video."""
import argparse
import csv
from pathlib import Path
from random import Random
from statistics import mean
import sys
from math import dist

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ros2_ws/src/uav_ugv_tracker"))

from uav_ugv_tracker.mission import Mission, State, Target, horizontal


def approach(current, goal, limit):
    distance = dist(current, goal)
    if distance <= limit:
        return goal
    return tuple(a + (b - a) * limit / distance for a, b in zip(current, goal))


def simulate():
    rng = Random(7)
    mission = Mission((0., 0., 0.))
    uav, ugv = (0., 0., 0.), (3., 0., 0.)
    route = [(5., 0., 0.), (5., 4., 0.), (8., 4., 0.)]
    target = None
    landed, armed = False, True
    rows = []
    for tick in range(1000):
        now = tick / 10
        if now >= 8 and route:
            ugv = approach(ugv, route[0], 0.055)
            if ugv == route[0]:
                route.pop(0)
        if tick % 2 == 0 and now >= 6 and not 13 <= now < 16.6:
            measured = (*[c + rng.gauss(0, 0.06) for c in ugv[:2]], 0.) if route else ugv
            target = Target(measured, now)
        result = mission.step(now, uav, target, goal=not route, landed=landed, armed=armed)
        rows.append((now, mission.state.value, horizontal(uav, ugv), int(armed),
                     int(landed), uav, ugv))
        if mission.state is State.DONE:
            break
        if result.request_land:
            uav = approach(uav, (*result.position[:2], 0.), 0.05)
            landed = uav[2] == 0.
            armed = not landed
        elif result.position is not None:
            uav = approach(uav, result.position, 0.20)
    return rows


def render(rows, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.animation import FFMpegWriter

    fig, (map_ax, trace_ax) = plt.subplots(1, 2, figsize=(9.6, 4.8), layout="constrained")
    fig.suptitle("AlfaisalX · UAV–UGV tracking | Offline kinematic demo", fontsize=14)
    map_ax.set(xlabel="East (m)", ylabel="North (m)", xlim=(-1, 10), ylim=(-2, 6))
    map_ax.set_aspect("equal")
    map_ax.grid(alpha=.25)
    uav_line, = map_ax.plot([], [], c="#1764aa", label="UAV")
    ugv_line, = map_ax.plot([], [], c="#c26720", label="UGV")
    uav_point, = map_ax.plot([], [], "o", c="#1764aa")
    ugv_point, = map_ax.plot([], [], "s", c="#c26720")
    map_ax.legend(loc="upper left")
    trace_ax.set(xlabel="Mission time (s)", ylabel="Horizontal separation (m)",
                 xlim=(0, rows[-1][0]), ylim=(0, 4.2))
    trace_ax.axvspan(13, 16.6, color="#f0c44b", alpha=.3, label="UGV pose dropout")
    trace_ax.axhline(2, color="grey", ls="--", label="2 m tracking target")
    separation, = trace_ax.plot([], [], c="#1764aa")
    trace_ax.legend(loc="upper right", fontsize=8)
    trace_ax.grid(alpha=.25)
    status = map_ax.set_title("")
    writer = FFMpegWriter(fps=10, bitrate=650, extra_args=["-pix_fmt", "yuv420p"])
    with writer.saving(fig, str(path), dpi=100):
        for end, (t, state, _, armed, landed, uav, ugv) in enumerate(rows, 1):
            sample = rows[:end]
            for line, point, index in [(uav_line, uav_point, 5), (ugv_line, ugv_point, 6)]:
                line.set_data([r[index][0] for r in sample], [r[index][1] for r in sample])
                point.set_data([sample[-1][index][0]], [sample[-1][index][1]])
            separation.set_data([r[0] for r in sample], [r[2] for r in sample])
            status.set_text(f"{state} | Altitude {uav[2]:.1f} m | {'Armed' if armed else 'Disarmed'}")
            writer.grab_frame()
        for _ in range(15):
            writer.grab_frame()
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--csv", type=Path, default=ROOT / "docs/offline_validation.csv")
    parser.add_argument("--video", type=Path)
    args = parser.parse_args()
    rows = simulate()
    args.csv.parent.mkdir(parents=True, exist_ok=True)
    with args.csv.open("w", newline="") as file:
        out = csv.writer(file)
        out.writerow(("time_s", "state", "ground_truth_distance_m", "armed", "landed", "altitude_m"))
        out.writerows((t, s, round(d, 4), a, l, round(u[2], 4)) for t, s, d, a, l, u, _ in rows)
    transitions = [(r[0], r[1]) for i, r in enumerate(rows) if i == 0 or r[1] != rows[i-1][1]]
    assert [s for _, s in transitions] == [
        "TAKEOFF", "SEARCH", "TRACK", "HOLD", "SEARCH", "TRACK", "ASSIST", "LAND", "DONE"]
    first_track = next(t for t, s, d, *_ in rows if s == "TRACK" and d <= 2.)
    recovery = next(t for t, s, *_ in rows if t >= 16.6 and s == "TRACK") - 16.6
    assert recovery <= 5 and rows[-1][2] <= 1.5 and rows[-1][3:5] == (0, 1)
    print(f"Transitions: {transitions}")
    print(f"Mean TRACK error: {mean(r[2] for r in rows if r[1] == 'TRACK'):.3f} m")
    print(f"First within 2 m: {first_track:.1f} s")
    print(f"Reacquisition: {recovery:.1f} s after poses resumed")
    print(f"Final separation: {rows[-1][2]:.3f} m; disarmed")
    if args.video:
        args.video.parent.mkdir(parents=True, exist_ok=True)
        render(rows, args.video)


if __name__ == "__main__":
    main()
