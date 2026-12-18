"""Imperialist Competitive Algorithm for multi-robot routing.

Some terms to remember when reading the code:

- country: one waypoint per robot. Robot i drives start_i -> waypoint_i -> goal_i  along the precomputed shortest paths, so the waypoints fix all routes.
- cost: the fitness of a country, lower = more powerful.
- imperialist: one of the best countries (after first sorting), all other countries are colonies.
- empire: an imperialist and its colonies.
- assimilation: a colony copies genes from its imperialist (crossover).
- revolution: a random gene of a colony changes (mutation).
- competition: the weakest empire loses its weakest colony to the strongest empire. An empire without colonies collapses.
"""


def decode(country, starts, goals, paths):
    return [
        paths[(s, w)] + paths[(w, g)][1:] for s, w, g in zip(starts, country, goals)
    ]


def time_gap(route_a, route_b, cell):
    """Smallest time difference between two robots at cellj.
    A robot stays at the last cell of its route."""
    times_a = [t for t, c in enumerate(route_a) if c == cell]
    times_b = [t for t, c in enumerate(route_b) if c == cell]

    if route_a[-1] == cell and times_b[-1] >= times_a[-1]:
        return 0
    if route_b[-1] == cell and times_a[-1] >= times_b[-1]:
        return 0

    return min(abs(a - b) for a in times_a for b in times_b)


def fitness(routes, alpha, beta, threshold=1):
    """F = total distance + alpha * number of cross points + beta * level.
    Level of a cross point is 1 if the time gap is above the threshold else 2."""
    distance = sum(len(r) - 1 for r in routes)
    cross_points = level = 0

    for i in range(len(routes)):
        for j in range(i + 1, len(routes)):
            for cell in set(routes[i]) & set(routes[j]):
                cross_points += 1
                level += 1 if time_gap(routes[i], routes[j], cell) > threshold else 2

    return distance + alpha * cross_points + beta * level
