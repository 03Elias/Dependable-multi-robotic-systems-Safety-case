"""Runs the mission. The WMS plans routes, the robots move one step per tick,
and the safety monitor decides when the WMS must replan.

Usage: python main.py [warehouse | headon]
"""

import sys

from common.models import Grid, Robot, Task
from robot.robot import tick
from wms.wms import WMS
from wms import safety_monitor

SCENARIOS = {
    # 5 x 7 warehouse, cells numbered 1..35 row by row, the obstacles are shelves
    "warehouse": dict(
        grid=Grid(rows=5, cols=7, obstacles={10, 11, 12, 24, 25, 26}),
        robots=[Robot(1, 1, 30), Robot(2, 7, 30), Robot(3, 29, 30), Robot(4, 35, 30)],
        mission=[
            Task(pickup=4, dropoff=32),   # conveyor belt -> shelf
            Task(pickup=18, dropoff=2),   # shelf -> conveyor belt
            Task(pickup=31, dropoff=6),   # shelf -> shelf
            Task(pickup=17, dropoff=30),  # shelf -> shelf
        ],
    ),
    # Small 3 x 5 grid where two robots meet head on and one must sidestep
    "headon": dict(
        grid=Grid(rows=3, cols=5),
        robots=[Robot(1, 7, 10), Robot(2, 8, 10), Robot(3, 1, 10), Robot(4, 15, 10)],
        mission=[Task(7, 10), Task(8, 6), Task(1, 5), Task(15, 11)],
    ),
}


def draw(grid, robots):
    where = {r.position: str(r.id) for r in robots.values()}
    for row in range(grid.rows):
        cells = range(row * grid.cols + 1, (row + 1) * grid.cols + 1)
        print("   " + " ".join(where.get(c, "#" if c in grid.obstacles else ".") for c in cells))


def main(scenario="warehouse", max_ticks=60):
    grid, robots, mission = SCENARIOS[scenario].values()
    wms = WMS(grid, robots)

    # Goal decomposition: each task of the mission is given to a robot
    wms.allocate(mission)
    print("Mission decomposition:")
    for i, task in wms.tasks.items():
        print(f"   R{i}: bring box from {task.pickup} to {task.dropoff}")

    wms.plan_routes()
    draw(grid, wms.robots)

    for t in range(1, max_ticks + 1):
        print(f"\nTick {t}")

        # Local control: every robot takes one step, or sidesteps to avoid a collision
        for r in tick(wms, grid):
            if r.outcome == "deviated":
                print(f"   R{r.robot_id} avoids a collision: sidesteps to {r.actual} (planned {r.intended})")
            elif r.outcome == "blocked":
                print(f"   R{r.robot_id} waits, {r.intended} is occupied")
            for event in r.events:
                print(f"   R{r.robot_id} {event}")

        # Central control: the safety monitor checks the plan and decides on replanning
        findings = safety_monitor.check(wms)
        for kind, msg in findings:
            print(f"   [monitor] {kind}: {msg}")
        if any(kind in ("deviation", "conflict") for kind, _ in findings):
            wms.plan_routes()
            print("   [wms] replanned routes")

        draw(grid, wms.robots)

        if not wms.tasks:
            print(f"\nMission completed after {t} ticks.")
            return

    print("\nStopped: tick limit reached.")


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else "warehouse")
