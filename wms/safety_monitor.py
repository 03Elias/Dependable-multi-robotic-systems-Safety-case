"""Safety monitor: the Monitor and Analyze part of the MAPE-K loop.

Checks the planned routes after every tick and returns what it finds.
It does not plan, main asks the WMS to replan when something is found.
"""

from itertools import combinations


def at(route, step):
    """Position at a given step; a robot stays at the end of its route."""
    return route[min(step, len(route) - 1)]


def check(wms, lookahead=2):
    """Returns a list of (kind, message). wms.routes[i][0] is where robot i
    should be now, since the robots remove each step they take."""
    findings = []

    for i, r in wms.robots.items():
        route = wms.routes.get(i, [r.position])
        # Deviation: the robot is not where its route says
        if r.position != route[0]:
            findings.append(("deviation", f"R{i} at {r.position}, planned {route[0]}"))
        # Battery: must cover the rest of the actual route
        if r.battery < len(route) - 1:
            findings.append(("low_battery", f"R{i} has {r.battery}, needs {len(route) - 1}"))

    # Conflict: same cell, or swapping cells, within the next steps
    for i, j in combinations(wms.robots, 2):
        ri = wms.routes.get(i, [wms.robots[i].position])
        rj = wms.routes.get(j, [wms.robots[j].position])
        for k in range(1, lookahead + 1):
            a, b = at(ri, k), at(rj, k)
            if a == b or (a == at(rj, k - 1) and b == at(ri, k - 1)):
                findings.append(("conflict", f"R{i} and R{j} meet at {a} in {k} step(s)"))
                break

    return findings
