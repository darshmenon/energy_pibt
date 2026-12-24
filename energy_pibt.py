"""Battery-aware lifelong multi-robot planning on a grid warehouse. Standalone, no ROS.

PIBT moves the robots. On top of it each robot has a battery:
  move -MOVE_COST, wait -WAIT_COST, charging +CHARGE_RATE per tick (capped at CAPACITY).
A robot at zero is flat: it stops for good and stays on its cell as an obstacle.
Energy-aware mode (aware=True):
  * a new goal is accepted only if the battery covers the trip to it, the trip from it to the
    nearest charger and a reserve; otherwise the robot goes to charge first;
  * on the way, a robot whose battery falls to the trip to the nearest charger plus a reserve
    heads for a charger;
  * chargers hold one robot each; a charging robot is frozen until full and other robots
    queue next to it.
Baselines: aware=False never charges; aware='threshold' charges whenever the battery drops to
THRESHOLD, with no trip planning (goals are picked without an energy check).

Rule declared before the reported run of `compare` (10 seeds x 400 ticks, 6 and 10 robots):
at every robot count the energy-aware mode has 0 collisions, at most 10% of robot-runs flat,
fewer flat robots than the baseline, and at least as many goals as the baseline. A first run,
with a reserve of 8 and chargers that could be claimed twice, left 85-95% of robots flat and
failed this rule; the charger-claim bug was fixed and the reserve raised before the next run.
"""
import random
from collections import deque

MAP = [
    "####################",
    "#..................#",
    "#.##.##.##.##.##.#.#",
    "#.##.##.##.##.##.#.#",
    "#..................#",
    "#.##.##.##.##.##.#.#",
    "#.##.##.##.##.##.#.#",
    "#..................#",
    "####################",
]
CHARGERS = ((1, 4), (9, 4), (18, 4))
CAPACITY = 60.0
MOVE_COST = 1.0
WAIT_COST = 0.2
CHARGE_RATE = 6.0
RESERVE = 20.0
THRESHOLD = 25.0
MOVES = ((0, 0), (1, 0), (-1, 0), (0, 1), (0, -1))


class Grid:
    def __init__(self, rows=None):
        rows = rows or MAP
        self.free = {(x, y) for y, r in enumerate(rows) for x, c in enumerate(r) if c != '#'}
        self._dist = {}

    def neighbours(self, c):
        for dx, dy in MOVES:
            n = (c[0] + dx, c[1] + dy)
            if n in self.free:
                yield n

    def dist_to(self, goal):
        if goal not in self._dist:
            d, q = {goal: 0}, deque([goal])
            while q:
                c = q.popleft()
                for n in self.neighbours(c):
                    if n not in d:
                        d[n] = d[c] + 1
                        q.append(n)
            self._dist[goal] = d
        return self._dist[goal]


class Pibt:
    """Priority Inheritance with Backtracking. frozen: indices that must not move."""

    def __init__(self, grid, starts, goals, seed=0):
        self.grid = grid
        self.cells = list(starts)
        self.goals = list(goals)
        self.waited = [0] * len(starts)
        self.rng = random.Random(seed)
        self.bias = None               # optional per-robot sort key placed before wait time

    def step(self, frozen=frozenset()):
        n = len(self.cells)
        here = {c: i for i, c in enumerate(self.cells)}
        nxt = [None] * n
        reserved = {}
        for i in frozen:
            nxt[i] = self.cells[i]
            reserved[self.cells[i]] = i

        def decide(i, parent):
            dist = self.grid.dist_to(self.goals[i])
            cands = list(self.grid.neighbours(self.cells[i]))
            self.rng.shuffle(cands)
            cands.sort(key=lambda c: (dist[c], c in here and here[c] != i))
            for c in cands:
                if c in reserved:
                    continue
                if parent is not None and c == self.cells[parent]:
                    continue
                nxt[i] = c
                reserved[c] = i
                j = here.get(c)
                if j is not None and j != i and nxt[j] is None:
                    if not decide(j, i):
                        continue
                return True
            nxt[i] = self.cells[i]
            reserved[self.cells[i]] = i
            return False

        bias = self.bias or [(0, 0)] * n
        for i in sorted(range(n), key=lambda i: (bias[i], -self.waited[i], i)):
            if nxt[i] is None:
                decide(i, None)
        self.cells = nxt
        self.waited = [0 if c == g else w + 1
                       for c, g, w in zip(self.cells, self.goals, self.waited)]


def collisions(before, after):
    """Vertex clashes plus head-on swaps in one tick."""
    swaps = sum(1 for i in range(len(after)) for j in range(i + 1, len(after))
                if after[i] == before[j] and after[j] == before[i] and after[i] != before[i])
    return len(after) - len(set(after)) + swaps


def run(n, seed, aware, ticks=400, capacity=CAPACITY, chargers=CHARGERS,
        queue_priority=False, charge_rate=CHARGE_RATE, reserve=RESERVE):
    """Returns dict: goals, collisions, flat (robots at zero at the end), charge_ticks.

    capacity: one number, or a list with one capacity per robot (mixed fleet).
    queue_priority: robots heading to a charger move first, lowest battery first.
    """
    policy = 'energy' if aware is True else 'threshold' if aware == 'threshold' else 'none'
    grid = Grid()
    rng = random.Random(seed)
    spots = sorted(grid.free - set(chargers))
    starts = rng.sample(spots, n)
    goals = list(starts)
    pl = Pibt(grid, starts, goals, seed=seed)
    caps = list(capacity) if hasattr(capacity, '__len__') else [capacity] * n
    batt = list(caps)
    mode = ['work'] * n            # work | to_charge | charging | flat
    claim = {}                     # charger cell -> robot charging on it
    stats = dict(goals=0, collisions=0, flat=0, charge_ticks=0)

    def nearest_charger(cell, free_only):
        opts = [c for c in chargers if not free_only or c not in claim]
        return min(opts, key=lambda c: grid.dist_to(c)[cell]) if opts else None

    def new_goal(i):
        cell = pl.cells[i]
        taken = set(pl.goals)
        for _ in range(20):
            g = rng.choice(spots)
            if g == cell or g in taken:
                continue
            if policy == 'energy':
                trip = (grid.dist_to(g)[cell] + grid.dist_to(nearest_charger(g, False))[g]) * MOVE_COST
                if batt[i] < trip + reserve:
                    break
            pl.goals[i] = g
            return
        go_charge(i)

    def go_charge(i):
        c = nearest_charger(pl.cells[i], True) or nearest_charger(pl.cells[i], False)
        pl.goals[i] = c
        mode[i] = 'to_charge'

    for i in range(n):
        if policy != 'none':
            new_goal(i)
        else:
            pl.goals[i] = rng.choice(spots)
    for _ in range(ticks):
        frozen = {i for i in range(n) if mode[i] in ('charging', 'flat')}
        before = list(pl.cells)
        if queue_priority:
            pl.bias = [(0, batt[i]) if mode[i] == 'to_charge' else (1, 0) for i in range(n)]
        pl.step(frozen)
        after = pl.cells
        stats['collisions'] += collisions(before, after)
        for i in range(n):
            if mode[i] == 'flat':
                continue
            if mode[i] == 'charging':
                batt[i] = min(caps[i], batt[i] + charge_rate)
                stats['charge_ticks'] += 1
                if batt[i] >= caps[i]:
                    claim.pop(after[i], None)
                    mode[i] = 'work'
                    new_goal(i)
                continue
            batt[i] -= MOVE_COST if after[i] != before[i] else WAIT_COST
            if batt[i] <= 0:
                batt[i], mode[i] = 0.0, 'flat'
                continue
            if mode[i] == 'to_charge':
                if after[i] in chargers and after[i] not in claim:
                    claim[after[i]] = i
                    mode[i] = 'charging'
                elif pl.goals[i] in claim:
                    go_charge(i)          # target is occupied: pick another free charger
                continue
            if after[i] == pl.goals[i]:
                stats['goals'] += 1
                new_goal(i)
            elif policy == 'threshold':
                if batt[i] <= THRESHOLD:
                    go_charge(i)
            elif policy == 'energy':
                back = grid.dist_to(nearest_charger(after[i], False))[after[i]] * MOVE_COST
                if batt[i] <= back + reserve:
                    go_charge(i)
    stats['flat'] = sum(m == 'flat' for m in mode)
    return stats


def compare(counts=(6, 10), seeds=10, ticks=400, chargers=CHARGERS, queue_priority=False):
    out = {}
    for n in counts:
        out[n] = {}
        for name, aware in (('baseline', False), ('threshold', 'threshold'), ('energy', True)):
            runs = [run(n, s, aware, ticks, chargers=chargers,
                         queue_priority=queue_priority) for s in range(seeds)]
            out[n][name] = {k: sum(r[k] for r in runs) for k in runs[0]}
    return out


MORE_CHARGERS = ((1, 4), (6, 4), (9, 4), (13, 4), (18, 4))


def show(title, **kw):
    print(title)
    print('agents mode      goals collisions flat/total charge_ticks')
    for n, row in compare(**kw).items():
        for name, s in row.items():
            print(f"{n:6} {name:9} {s['goals']:5} {s['collisions']:10} "
                  f"{s['flat']:4}/{n * 10:<5} {s['charge_ticks']:6}")


if __name__ == '__main__':
    import sys
    qp = '--queue-priority' in sys.argv
    tag = ' with queue priority' if qp else ''
    show(f'3 chargers, 10 seeds x 400 ticks{tag}', queue_priority=qp)
    show(f'5 chargers, 10 robots, 10 seeds x 400 ticks{tag}',
         counts=(10,), chargers=MORE_CHARGERS, queue_priority=qp)
