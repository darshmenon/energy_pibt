# energy_pibt

Battery-aware lifelong multi-robot planning on a grid warehouse. Pure Python, no ROS, no dependencies.

[PIBT](https://arxiv.org/abs/1901.11282) moves the robots. Each robot has a battery: a move costs 1.0, a wait 0.2, charging adds 6 per tick (capacity 60). At zero a robot is flat: it stops and stays as an obstacle.

Energy-aware mode:
- a new goal is accepted only if the battery covers the trip there, the trip on to the nearest charger and a reserve of 20; otherwise the robot charges first
- a robot already on its way heads to a charger when its battery falls to the trip back plus the reserve
- a charger holds one robot, which is frozen until full; others retarget a free charger or queue

Two baselines: `baseline` never charges; `threshold` charges whenever the battery drops to 25, with no trip planning (goals are picked without an energy check).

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
| 6 | threshold | 1136 | 0 | 9/60 |
| 6 | energy | 1578 | 0 | 5/60 |
| 10 | baseline | 526 | 0 | 100/100 |
| 10 | threshold | 716 | 0 | 63/100 |
| 10 | energy | 1309 | 0 | 42/100 |

- 6 robots: rule met (5/60 flat is 8%).
- 10 robots: rule not met. 42% of robot-runs go flat because 3 chargers saturate: each robot needs about 10 charging ticks every 40 ticks.

5 chargers, 10 robots (added after seeing the failure, so not part of the declared rule):

| robots | mode | goals | collisions | flat |
|---|---|---|---|---|
| 10 | baseline | 506 | 0 | 100/100 |
| 10 | threshold | 2067 | 0 | 0/100 |
| 10 | energy | 2411 | 0 | 0/100 |

The `threshold` rows were added later for a fair comparison; no pass rule was written down before that run. Energy-aware has fewer flat robots than `threshold` with 3 chargers (5 vs 9 of 60, 42 vs 63 of 100) and more goals everywhere (1578 vs 1136, 1309 vs 716, 2411 vs 2067); with 5 chargers both have none flat.

The never-charging baseline is weak by design: with a 60-unit battery every robot is flat within about 80 ticks, so the goal counts mostly show the cost of not charging. Earlier runs while building this failed the rule (85-95% flat) because of a charger-claim bug and a small reserve; both were fixed before the numbers above.

Charger placement (10 robots, 3 chargers, energy mode, same seeds; tried after the results above, no rule set beforehand): chargers on the middle aisle (row 4) gave 1309 goals and 42/100 flat; at the corners (1,1), (18,1), (1,7) 657 goals and 66/100 flat; on rows 1 and 7 at (9,1), (9,7), (18,4) 703 goals and 62/100 flat. Guess, not tested: chargers near the middle shorten trips more than keeping the aisle clear helps.

Charger queue priority (`queue_priority=True`: robots heading to a charger move first, lowest battery first; tried with no rule set beforehand): at 10 robots and 3 chargers, energy mode goes from 42/100 flat and 1309 goals to 32/100 flat and 1413 goals; at 6 robots 0/60 flat and 1575 goals.

Capacity and charge rate (10 robots, 3 chargers, energy mode with queue priority, 10 seeds x 400 ticks; flat robots out of 100, goals in brackets):

| capacity \ charge rate | 3 | 6 | 12 |
|---|---|---|---|
| 40 | 54 (545) | 57 (643) | 59 (692) |
| 60 | 22 (1131) | 32 (1413) | 23 (1606) |
| 90 | 21 (1083) | 8 (1811) | 9 (2012) |

3 chargers are enough for 10 robots (at most 10% flat) only at capacity 90 with charge rate 6 or more. At capacity 40 the fixed reserve of 20 is half the battery, so robots spend their time charging and still go flat. The 60 row is not monotone in charge rate (22, 32, 23), so with 10 seeds treat differences of around 10 as noise.

Reserve scaled with capacity (`reserve=` argument; rule set before running: reserve = capacity/3, and at capacity 40 it must leave fewer flat robots than the fixed 20, with 0 collisions). 10 robots, 3 chargers, energy mode with queue priority, 10 seeds x 400 ticks, flat of 100 (goals):

| capacity | fixed 20 | capacity/3 |
|---|---|---|
| 40 | 57 (643) | 62 (664) |
| 60 | 32 (1413) | 32 (1413) |
| 90 | 8 (1811) | 0 (2171) |

The rule failed at capacity 40 (62 vs 57 flat, within noise of each other): a smaller reserve did not rescue the small battery. At capacity 90 the larger reserve removed all flat robots and added goals. The default stays 20.

Run `python3 energy_pibt.py --queue-priority` to see the main tables with queue priority.

Charge-rate-aware reserve (rule set before running: reserve = min(120 / charge rate, capacity / 2); at rate 3 it must leave fewer flat robots than the fixed 20 at capacities 60 and 90, and at rate 12 no more than 5 extra). 10 robots, 3 chargers, energy mode with queue priority, 10 seeds x 400 ticks, flat of 100 (goals):

| capacity, rate | fixed 20 | scaled |
|---|---|---|
| 60, 3 | 22 (1131) | 21 (908) |
| 90, 3 | 21 (1083) | 3 (1414) |
| 60, 12 | 23 (1606) | 48 (1123) |
| 90, 12 | 9 (2012) | 25 (1264) |

The rule failed: a bigger reserve at slow charging helps at capacity 90 (21 to 3 flat) but barely at 60, and the smaller reserve at fast charging (10) made things much worse. A reserve that only grows for slow chargers was not tried.

Mixed fleet (`capacity=[40, 90, ...]`, one per robot; 10 robots, 3 chargers, 10 seeds x 400 ticks, no rule set beforehand): half at 40 and half at 90 gave 43/100 flat and 1016 goals, against 15/100 and 1690 for a uniform 65 with a similar mean. The small batteries dominate the failures.

Limits: one fixed map, one battery model, random goals, no charger queue priority, no check against real robot discharge curves.

## Credits

- PIBT: Okumura, Machida, Défago, Tamura, "Priority Inheritance with Backtracking for Iterative Multi-agent Path Finding"
- Lifelong MAPF warehouse setting and flat-battery framing follow common lifelong MAPF benchmarks
