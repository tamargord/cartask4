"""Estimate future clearance from similar recorded turns, offline only."""
import argparse
import csv
import json
from pathlib import Path

import numpy as np


def samples(folder, horizon=2.0):
    # Never join separate drives or predict across a stopped motor.
    config = json.loads((folder/'config.json').read_text(encoding='utf-8-sig'))
    if config['mode'] != 'physical' or config.get('task') == 'recenter':
        raise ValueError('Expected a physical race recording')
    with (folder/'commands.csv').open(encoding='utf-8-sig') as stream:
        rows = list(csv.DictReader(stream))
    def column(key):
        return np.array([float(row[key] or 'nan') for row in rows])
    t, wheel, gap, x, speed = map(column, ('time','wheel','estimated_clearance_m','target_x','speed'))
    features, outcomes, times = [], [], []
    for i in range(len(t)):
        j,k = np.searchsorted(t,[t[i]-.8,t[i]+horizon])
        if k>=len(t) or t[i]-t[j]<.7 or max(np.diff(t[j:k+1]))>.2:
            continue
        if np.any(speed[j:k]<=0) or not np.isfinite(gap[j:k+1]).all():
            continue
        # Inputs end at i. Only the training label uses later frames.
        f = [gap[i]/.05, (gap[i]-gap[j])/.04, np.mean(wheel[j:i+1])/12,
             np.mean(x[j:i+1])/.08]
        if np.isfinite(f).all():
            features.append(f)
            outcomes.append(min(gap[i:k+1]))
            times.append(t[i])
    if not features:
        raise ValueError('No continuous driving samples')
    return np.array(features), np.array(outcomes), np.array(times)


def forecast(bank, labels, query):
    # Reject unfamiliar approaches instead of borrowing a distant example.
    distance = np.linalg.norm(bank-query,axis=1)
    nearest = np.argsort(distance)[:10]
    if len(nearest)<10 or distance[nearest[-1]]>1.5:
        return np.nan
    return float(np.median(labels[nearest]))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('training', type=Path)
    parser.add_argument('validation', type=Path)
    args = parser.parse_args()
    if args.training.resolve()==args.validation.resolve():
        parser.error('Use two different recordings')
    bank, labels, _ = samples(args.training)
    features, actual, times = samples(args.validation)
    predicted = np.array([forecast(bank,labels,f) for f in features])
    ok = np.isfinite(predicted)
    print('Matched',ok.sum(),'of',len(times),'validation frames')
    if ok.any():
        print('Mean absolute error in estimated metres',np.mean(abs(predicted[ok]-actual[ok])))
        print('Current clearance baseline',np.mean(abs(features[ok,0]*.05-actual[ok])))
        print('Lowest forecast at time, predicted gap, observed gap')
        i = np.nanargmin(predicted)
        print(times[i],predicted[i],actual[i])
    np.savez_compressed(args.training/'bend_samples.npz', features=bank, labels=labels)

