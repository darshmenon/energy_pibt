import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
import energy_pibt as e  # noqa: E402


def totals(n, aware, chargers, seeds=3, ticks=300):
    runs = [e.run(n, s, aware, ticks, chargers=chargers) for s in range(seeds)]
    return {k: sum(r[k] for r in runs) for k in runs[0]}


def test_baseline_runs_flat_and_never_charges():
    t = totals(6, False, e.CHARGERS)
    assert t['flat'] == 18 and t['charge_ticks'] == 0 and t['collisions'] == 0


def test_energy_mode_charges_and_has_fewer_flat():
    base, aware = totals(6, False, e.CHARGERS), totals(6, True, e.CHARGERS)
    assert aware['collisions'] == 0
    assert aware['charge_ticks'] > 0
    assert aware['flat'] < base['flat']
    assert aware['flat'] <= 0.1 * 18
    assert aware['goals'] >= base['goals']


def test_ten_robots_with_five_chargers_none_flat():
    aware = totals(10, True, e.MORE_CHARGERS)
    assert aware['collisions'] == 0 and aware['flat'] == 0


def test_frozen_robots_do_not_move():
    g = e.Grid()
    pl = e.Pibt(g, [(2, 1), (3, 1)], [(10, 1), (2, 1)])
    for _ in range(5):
        pl.step(frozen={0})
    assert pl.cells[0] == (2, 1)


def test_threshold_baseline_charges_and_energy_beats_it():
    thr, aware = totals(6, 'threshold', e.CHARGERS), totals(6, True, e.CHARGERS)
    assert thr['charge_ticks'] > 0 and thr['collisions'] == 0
    assert aware['flat'] <= thr['flat']
    assert aware['goals'] >= thr['goals']


def test_queue_priority_runs_clean_and_does_not_hurt():
    plain = [e.run(10, s, True, 300) for s in range(3)]
    queued = [e.run(10, s, True, 300, queue_priority=True) for s in range(3)]
    assert sum(r['collisions'] for r in queued) == 0
    assert sum(r['flat'] for r in queued) <= sum(r['flat'] for r in plain)


def test_larger_reserve_helps_big_battery():
    small = [e.run(10, s, True, 300, capacity=90, queue_priority=True, reserve=5.0) for s in range(3)]
    big = [e.run(10, s, True, 300, capacity=90, queue_priority=True, reserve=30.0) for s in range(3)]
    assert sum(r['collisions'] for r in big) == 0
    assert sum(r['flat'] for r in big) <= sum(r['flat'] for r in small)


def test_mixed_capacity_list_is_accepted():
    r = e.run(6, 0, True, 200, capacity=[40, 90, 40, 90, 40, 90], queue_priority=True)
    assert r['collisions'] == 0 and r['goals'] > 0
