from common.models import Grid, Robot, Task
from robot.robot import tick
from wms.wms import WMS


def mission():
    # the middle pair meet head on the others cross the outer rows
    grid = Grid(3, 5)
    tasks = [Task(7, 10), Task(8, 6), Task(1, 5), Task(15, 11)]
    robots = [Robot(i, task.pickup, 10) for i, task in enumerate(tasks, 1)]
    wms = WMS(grid, robots, seed=0)
    if wms.allocate(tasks):
        raise RuntimeError("Not all demo tasks were allocated")
    return grid, wms


def demonstration(grid, wms):
    for _ in range(30):
        if not wms.tasks:
            return
        yield tick(wms, grid)
    if wms.tasks:
        raise RuntimeError("Demo stalled after 30 ticks")


def test_pickup_and_delivery():
    grid = Grid(1, 4)
    robot = Robot(1, 1, 3)
    wms = WMS(grid, [robot])
    assert not wms.allocate([Task(2, 4)])
    assert tick(wms, grid)[0].events == ("pickup",)
    assert wms.routes[1] == [2, 3, 4]
    tick(wms, grid)
    assert tick(wms, grid)[0].events == ("delivery",)
    assert not wms.tasks and robot.position == 4 and robot.battery == 0


def test_shared_target():
    # the lower ID gets the cell even when listed second
    grid = Grid(1, 3)
    wms = WMS(grid, [Robot(2, 3, 4), Robot(1, 1, 4)])
    wms.allocate([Task(1, 2), Task(3, 2)])
    assert [r.actual for r in tick(wms, grid)] == [2, 3]


def test_fleet_replans_after_sidestep():
    grid, wms = mission()
    reports = tick(wms, grid)
    assert [r.actual for r in reports] == [7, 13, 2, 14]
    assert reports[1].outcome == "deviated"
    assert reports[1].intended == 7
    for r in reports:
        route = wms.routes[r.robot_id]
        assert route[0] == r.actual
        assert route[-1] == wms.targets[r.robot_id]


def test_low_battery_blocks_detour():
    grid, wms = mission()
    wms.robots[2].battery = 2
    reports = tick(wms, grid)
    assert [r.outcome for r in reports[:2]] == ["blocked", "blocked"]
    assert wms.robots[2].battery == 2


def test_four_robot_trace():
    grid, wms = mission()
    events = {i: [] for i in wms.robots}
    charge = {i: r.battery for i, r in wms.robots.items()}
    for reports in demonstration(grid, wms):
        starts = {r.start for r in reports}
        assert len({r.actual for r in reports}) == 4
        for r in reports:
            if r.actual != r.start:
                assert r.actual in grid.neighbours(r.start)
                assert r.actual not in starts
                charge[r.robot_id] -= 1
            assert r.battery == charge[r.robot_id] >= 0
            events[r.robot_id].extend(r.events)
    assert not wms.tasks
    assert all(history == ["pickup", "delivery"] for history in events.values())


if __name__ == "__main__":
    grid, wms = mission()
    for step, reports in enumerate(demonstration(grid, wms), 1):
        print(f"\nTick {step}")
        for r in reports:
            action = r.outcome
            if action == "deviated":
                action += f" (planned {r.intended})"
            print(f"R{r.robot_id}  {r.start:2} -> {r.actual:2}  battery {r.battery:2}  {action}",
                  *r.events, sep=" | ")
        if any(r.outcome == "deviated" for r in reports):
            print("WMS replanned all routes")
    print("\nAll boxes delivered")
