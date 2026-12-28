"""Blind speed-grid replay. Compare on identical unseen speeds per motor."""
import concurrent.futures
import csv
import math
import sys
if __package__:
    from . import bench
    from .motion_models import centre, records
else:
    import bench
    from motion_models import centre, records


def choose(motor, available, count):
    if sorted(set(available)) != list(available) or any(v <= 0 for v in available):
        raise ValueError('expected increasing positive speeds')
    if count < 7 or count > len(available):
        raise ValueError('grid requires at least seven usable points')
    chosen = set(bench.select(motor, available, 7, 'fixed'))
    while len(chosen) < count:
        points = {(r['speed'], r['h'], r['dir']): r for r in motor['rows']
                  if r['speed'] in chosen and r['ok']}
        intervals = []
        order = sorted(chosen)
        for a, b in zip(order, order[1:]):
            options = [v for v in available if a < v < b]
            if not options:
                continue
            risk = 0.
            for h in motor['hs']:
                for d in (-1, 1):
                    left, right = (points.get((v, h, d)) for v in (a, b))
                    if left and right:
                        x, y = (complex(*r['c']) for r in (left, right))
                        change = abs(x-y)/max(.002, abs(x), abs(y))
                        signal = min(abs(complex(*r['d']))/max(r['noise'], 1e-8)
                                     for r in (left, right))
                        risk = max(risk, min(2., change)*min(1., signal/8))
                    elif left or right:
                        risk = max(risk, .35)
            mid = min(options, key=lambda v: abs(math.log(v/math.sqrt(a*b))))
            intervals.append((math.log(b/a)*(1+1.5*risk), mid))
        chosen.add(max(intervals)[1])
    return sorted(chosen)


def blend(tabs, motor, use):
    for d, table in tabs.items():
        pts = [p for p in motor['rows'] if p['h'] == 1 and p['ok'] and
               int(p['dir'] > 0) == d and p['speed'] in use]
        if len(pts) < 5 or not table.get(1):
            continue
        mid = centre(pts)
        if abs(mid) > .06:
            continue
        updated = []
        for v, mag, phase in table[1]:
            z = bench.models.lookup(table[1], v)
            c = (mid+z)*.5 if any(r['speed'] == v for r in pts) else z
            angle = math.atan2(c.imag, c.real)
            if updated:
                angle = updated[-1][-1]+math.remainder(angle-updated[-1][-1], math.tau)
            updated.append((v, abs(c), angle))
        table[1] = updated
    bench.profiles.check_limits(tabs, motor['hs'])


def evaluate(case):
    ident, motor = case
    plan = motor['plan']
    if len(plan) < 10:
        return []
    choices = ('full', 'seven', 'fixed', 'adaptive', 'adaptive_h1')
    sums = dict.fromkeys(choices, 0.)
    baseline = 0.
    count = min(len(plan)-1, max(7, int(.8*len(plan))))
    try:
        for v in plan[1:-1]:
            available = [s for s in plan if s != v]
            test = [p for p in motor['rows'] if p['speed'] == v and
                    p.get('G') and abs(complex(*p['G']))]
            weight = sum(abs(complex(*p['d']))**2/(v*p['h'])**4 for p in test)
            if not weight:
                continue
            active = choose(motor, available, count)
            for k, use in zip(choices, [available,
                    bench.select(motor, available, 7, 'fixed'),
                    bench.select(motor, available, count, 'fixed'), active, active]):
                tables = bench.clipped(motor, use)
                if k == 'adaptive_h1':
                    blend(tables, motor, use)
                sums[k] += weight*bench.predict(tables, test, motor['period'])**2
            baseline += weight
    except bench.profiles.ProfileError as e:
        print(ident, str(e), file=sys.stderr)
        return []
    return [*ident, len(plan)-1, count,
            *[100*math.sqrt(sums[k]/baseline) for k in choices]] if baseline else []


if __name__ == '__main__':
    writer = csv.writer(sys.stdout)
    writer.writerow('source group session motor full_n active_n full seven fixed adaptive adaptive_h1'.split())
    with concurrent.futures.ProcessPoolExecutor(5) as pool:
        for result in pool.map(evaluate, records(sys.argv[1])):
            if result:
                writer.writerow(result)
