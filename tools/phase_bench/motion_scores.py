"""Summarise matched held-out predictions, retaining issue-level dispersion."""
from collections import defaultdict
import csv
import math
import statistics
import sys


def summary(rows):
    by_point = defaultdict(dict)
    for r in rows:
        source, group = r['source'], r['group']
        key = (source, group, r['session'], r['motor'], r['h'], r['dir'], r['v'])
        if r['model'] in by_point[key]:
            raise ValueError('duplicate prediction %r' % (key,))
        by_point[key][r['model']] = r
    bins = defaultdict(list)
    for key, predictions in by_point.items():
        source, group, session, _, h, _, _ = key
        cluster = source, session if group == '0' else group
        ref = float(predictions['polar']['residual_um'])
        for name, row in predictions.items():
            for scope in ('all', source):
                bins[scope, h, name].append((cluster, ref, row))

    for (scope, h, name), items in sorted(bins.items()):
        errors, residuals = [], []
        wins = worse = recheck = 0
        groups = defaultdict(list)
        for cluster, ref, row in items:
            p = float(row['residual_um'])
            errors.append(float(row['error_mrad']))
            residuals.append(p)
            wins += p < ref
            worse += p > 1.10*ref + .01
            fitted, noise = float(row['fitted_um']), float(row['noise_um'])
            recheck += fitted-p > max(2*noise, .10*fitted)
            groups[cluster].append((p, ref))
        ratios = []
        for pairs in groups.values():
            denom = sum(q*q for _, q in pairs)
            if denom > 1e-12:
                ratios.append(100*(math.sqrt(sum(p*p for p, _ in pairs)/denom)-1))

        def stats(xs):
            return [round(statistics.median(xs), 4),
                    round(statistics.quantiles(xs, n=10)[-1], 4)
                    if len(xs) > 1 else '']
        yield [scope, h, name, len(items), *stats(errors), *stats(residuals),
               wins, worse, round(statistics.median(ratios), 2) if ratios else '',
               sum(r > 10 for r in ratios), len(ratios), recheck]


if __name__ == '__main__':
    writer = csv.writer(sys.stdout)
    writer.writerow('scope h model n med_mrad p90_mrad med_um p90_um better '
                    'worse10 group_med group_losses10 groups recheck'.split())
    with open(sys.argv[1], newline='') as f:
        writer.writerows(summary(csv.DictReader(f)))
