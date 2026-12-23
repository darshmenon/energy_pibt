# energy_pibt

Battery-aware lifelong multi-robot planning on a grid warehouse. Pure Python, no ROS, no dependencies.

[PIBT](https://arxiv.org/abs/1901.11282) moves the robots. Each robot has a battery: a move costs 1.0, a wait 0.2, charging adds 6 per tick (capacity 60). At zero a robot is flat: it stops and stays as an obstacle.

Energy-aware mode:
- a new goal is accepted only if the battery covers the trip there, the trip on to the nearest charger and a reserve of 20; otherwise the robot charges first
- a robot already on its way heads to a charger when its battery falls to the trip back plus the reserve
- a charger holds one robot, which is frozen until full; others retarget a free charger or queue

The baseline never charges.

## Run

    python3 energy_pibt.py
    python3 -m pytest -q tests

## Pass rule (declared before the reported run)

At 6 and 10 robots with 3 chargers: 0 collisions, at most 10% of robot-runs flat, fewer flat robots than the baseline, at least as many goals as the baseline.

## Results

20x9 warehouse, 10 seeds x 400 ticks, totals over seeds.

3 chargers (the declared rule):

| robots | mode | goals | collisions | flat |
|---|---|---|---|---|
| 6 | baseline | 330 | 0 | 60/60 |
| 6 | energy | 1578 | 0 | 5/60 |
| 10 | baseline | 526 | 0 | 100/100 |
| 10 | energy | 1309 | 0 | 42/100 |

- 6 robots: rule met (5/60 flat is 8%).
- 10 robots: rule not met. 42% of robot-runs go flat because 3 chargers saturate: each robot needs about 10 charging ticks every 40 ticks.

5 chargers, 10 robots (added after seeing the failure, so not part of the declared rule):

| robots | mode | goals | collisions | flat |
|---|---|---|---|---|
| 10 | baseline | 506 | 0 | 100/100 |
| 10 | energy | 2411 | 0 | 0/100 |

The baseline is weak by design: with a 60-unit battery every robot is flat within about 80 ticks, so the goal counts mostly show the cost of not charging. Earlier runs while building this failed the rule (85-95% flat) because of a charger-claim bug and a small reserve; both were fixed before the numbers above.

Limits: one fixed map, one battery model, random goals, no charger queue priority, no check against real robot discharge curves.

## Credits

- PIBT: Okumura, Machida, Défago, Tamura, "Priority Inheritance with Backtracking for Iterative Multi-agent Path Finding"
- Lifelong MAPF warehouse setting and flat-battery framing follow common lifelong MAPF benchmarks
