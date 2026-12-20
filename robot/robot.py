"""one synchronized fleet step using the routes planned by WMS"""

from dataclasses import dataclass

from common.models import Robot  # share the same robot class as WMS


@dataclass(frozen=True)
class Report:
    robot_id: int
    start: int
    intended: int
    actual: int
    battery: int
    phase: str
    outcome: str
    events: tuple[str, ...]


def handle_arrival(wms, robot):
    # WMS switches the target from pickup to delivery
    i = robot.id
    if robot.position != wms.targets.get(i):
        return ()

    task = wms.tasks[i]
    wms.arrived(i)
    if task.pickup == task.dropoff:
        # both stops are at the same cell
        del wms.tasks[i], wms.targets[i]
        return ("pickup", "delivery")
    return ("pickup",) if i in wms.tasks else ("delivery",)


def select_route(robot, wms):
    # save enough charge for delivery after pickup
    i = robot.id
    goal = wms.targets[i]
    budget = robot.battery - wms.distance(goal, wms.tasks[i].dropoff)
    route = wms.routes[i]
    if route[1] != robot.position and len(route) - 1 > budget:
        # try the shortest path if the ICA route costs too much
        route = wms.paths[robot.position, goal]
        wms.routes[i] = route
    return route, budget


def find_sidestep(robot, target, cols, available, wms, budget):
    # try left, then right, relative to the robot's heading
    if cols == 1:
        return None
    start = robot.position
    goal = wms.targets[robot.id]
    left = {1: -cols, -1: cols, cols: 1, -cols: -1}
    offset = left[target - start]
    for side in (start + offset, start - offset):
        if side in available and 1 + wms.distance(side, goal) <= budget:
            return side
    return None


def choose_move(robot, wms, grid, reserved, blocked):
    start = robot.position
    if robot.id not in wms.tasks:
        return start, start, "idle"

    route, budget = select_route(robot, wms)
    target = route[1]
    if target == start:
        return start, start, "planned_wait"
    if len(route) - 1 > budget:
        reason = "empty_battery" if robot.battery == 0 else "insufficient_battery"
        return target, start, reason

    neighbours = set(grid.neighbours(start))
    if target not in neighbours:
        return target, start, "invalid_route"
    if target not in reserved:
        return target, target, "moved"

    # only step aside if another robot tried the reverse move
    if (target, start) in blocked:
        side = find_sidestep(robot, target, grid.cols, neighbours - reserved, wms, budget)
        if side is not None:
            return target, side, "deviated"
    return target, start, "blocked"


def prepare_tick(wms, grid):
    # lower IDs go first, and starting cells stay reserved all tick
    robots = [wms.robots[i] for i in sorted(wms.robots)]
    reserved = {r.position for r in robots}
    if len(reserved) != len(robots) or not reserved.issubset(grid.free_cells()):
        raise ValueError("Robots need distinct, accessible starting cells")

    events = {r.id: handle_arrival(wms, r) for r in robots}
    for i, goal in wms.targets.items():
        route = wms.routes.get(i)
        if not route or route[0] != wms.robots[i].position or route[-1] != goal:
            wms.plan_routes()
            break
    return robots, reserved, events


def decide_moves(robots, wms, grid, reserved):
    # decide all moves before changing any positions
    blocked = set()
    decisions = []
    for r in robots:
        intended, actual, outcome = choose_move(r, wms, grid, reserved, blocked)
        if outcome == "blocked":
            blocked.add((r.position, intended))
        reserved.add(actual)
        decisions.append((r, intended, actual, outcome))
    return decisions


def apply_move(wms, decision, initial_events):
    robot, intended, actual, outcome = decision
    i = robot.id
    start = robot.position
    if start != actual:
        robot.position = actual
        robot.battery -= 1
    if outcome in ("moved", "planned_wait"):
        wms.routes[i] = wms.routes[i][1:]

    arrival = handle_arrival(wms, robot)
    events = initial_events[i] + arrival
    if i in wms.tasks:
        phase = "to_pickup" if wms.targets[i] == wms.tasks[i].pickup else "carrying"
    else:
        phase = "delivered" if "delivery" in events else "idle"
        wms.routes[i] = [actual]
    return Report(i, start, intended, actual, robot.battery, phase, outcome, events), arrival


def apply_moves(wms, decisions, events):
    reports = []
    deviation = None
    replan = False
    for decision in decisions:
        report, arrival = apply_move(wms, decision, events)
        reports.append(report)
        if report.outcome == "deviated":
            deviation = report
        if arrival or report.outcome in ("blocked", "invalid_route"):
            replan = True
    return reports, deviation, replan


def tick(wms, grid):
    robots, reserved, events = prepare_tick(wms, grid)
    decisions = decide_moves(robots, wms, grid, reserved)
    reports, deviation, replan = apply_moves(wms, decisions, events)

    # one position report replans the whole fleet
    if deviation:
        wms.report_position(deviation.robot_id, deviation.actual)
    elif replan and wms.tasks:
        wms.plan_routes()
    return reports
