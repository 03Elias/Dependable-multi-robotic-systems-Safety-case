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

import random
from dataclasses import dataclass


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


@dataclass
class Empire:
    imperialist: tuple
    colonies: list


def ica(
    starts,
    goals,
    paths,
    alpha,
    beta,
    rng=random,
    n_countries=40,
    n_imperialists=4,
    iterations=100,
    revolution_rate=0.3,
    xi=0.1,
):
    """Returns (best country, its routes)."""
    cache = {}

    def cost(country):
        if country not in cache:
            cache[country] = fitness(decode(country, starts, goals, paths), alpha, beta)

        return cache[country]

    def total_cost(empire):
        colonies = sum(cost(c) for c in empire.colonies) / max(1, len(empire.colonies))
        return cost(empire.imperialist) + xi * colonies

    # Possible waypoints is any cell the robot can reach. A robot without a goal stays put.
    candidates = [
        [s] if s == g else [w for (a, w) in paths if a == s]
        for s, g in zip(starts, goals)
    ]

    # Step 1: random countries, plus the plain shortest paths (waypoint = start)
    countries = [tuple(starts)]
    countries += [
        tuple(rng.choice(c) for c in candidates) for _ in range(n_countries - 1)
    ]
    countries.sort(key=cost)

    # Step 2: the best countries become imperialists; colonies are dealt out in turn
    empires = [Empire(imp, []) for imp in countries[:n_imperialists]]

    for k, colony in enumerate(countries[n_imperialists:]):
        empires[k % len(empires)].colonies.append(colony)
    best = countries[0]

    for _ in range(iterations):
        # Step 3: assimilation and revolution, a better colony takes over its empire
        for e in empires:
            for k, colony in enumerate(e.colonies):
                new = tuple(
                    imp if rng.random() < 0.5 else own
                    for own, imp in zip(colony, e.imperialist)
                )
                if rng.random() < revolution_rate:
                    i = rng.randrange(len(new))
                    new = new[:i] + (rng.choice(candidates[i]),) + new[i + 1 :]
                e.colonies[k] = new
                if cost(new) < cost(e.imperialist):
                    e.colonies[k], e.imperialist = e.imperialist, new
            best = min(best, e.imperialist, key=cost)

        # Step 4: competition
        if len(empires) == 1:
            break

        empires.sort(key=total_cost)
        strongest, weakest = empires[0], empires[-1]

        if weakest.colonies:
            worst = max(weakest.colonies, key=cost)
            weakest.colonies.remove(worst)
            strongest.colonies.append(worst)
        if not weakest.colonies:
            strongest.colonies.append(weakest.imperialist)
            empires.pop()

    return best, decode(best, starts, goals, paths)
