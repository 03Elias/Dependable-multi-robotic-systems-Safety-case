"""Warehouse management system: gives tasks to robots and gets their routes from ICA."""

import math
import random

from optimization.ica import ica


class WMS:
    def __init__(self, grid, robots, seed=0):
        self.robots = {r.id: r for r in robots}
        self.paths = grid.shortest_paths()
        self.tasks = {}  # robot id -> its task
        self.targets = {}  # robot id -> cell it is heading to
        self.routes = {}  # robot id -> planned route
        self.rng = random.Random(seed)
        self.alpha = max(1, len(robots) / 2)
        self.beta = math.sqrt(grid.rows * grid.cols)

    def distance(self, a, b):
        return len(self.paths[(a, b)]) - 1

    def allocate(self, tasks):
        """Give each task to the closest idle robot with enough battery.
        Returns the tasks that could not be allocated."""
        left = []

        for task in tasks:
            idle = [
                r
                for r in self.robots.values()
                if r.id not in self.tasks
                and r.battery
                >= self.distance(r.position, task.pickup)
                + self.distance(task.pickup, task.dropoff)
            ]

            if not idle:
                left.append(task)
                continue

            robot = min(idle, key=lambda r: self.distance(r.position, task.pickup))
            self.tasks[robot.id] = task
            self.targets[robot.id] = task.pickup
        return left

    def plan_routes(self):
        """Plan the routes of all robots at once with ICA."""
        ids = sorted(self.robots)
        starts = [self.robots[i].position for i in ids]
        goals = [self.targets.get(i, self.robots[i].position) for i in ids]
        _, routes = ica(starts, goals, self.paths, self.alpha, self.beta, rng=self.rng)
        self.routes = dict(zip(ids, routes))
        return self.routes

    def report_position(self, robot_id, position):
        """A robot left its route, for example to avoid collision, replan all routes."""
        self.robots[robot_id].position = position
        return self.plan_routes()

    def arrived(self, robot_id):
        """The robot reached its target, after the pickup it heads for the
        drop-off, after the drop-off its task is done."""
        robot, task = self.robots[robot_id], self.tasks[robot_id]
        robot.position = self.targets[robot_id]
        if robot.position == task.pickup:
            self.targets[robot_id] = task.dropoff
        else:
            del self.tasks[robot_id], self.targets[robot_id]
