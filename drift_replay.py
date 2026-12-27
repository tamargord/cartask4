"""Fit a short-horizon clearance trend on earlier drives, then score unseen runs."""
import argparse
import json
from pathlib import Path

import numpy as np
from bend_forecast import samples


def approach(features):
    # Falling clearance during a sustained hard left turn, in metres.
    return np.where((features[:, 2] < .5) & (features[:, 3] < -2),
                    np.maximum(0., -features[:, 1]*.04), 0.)


def fit(runs):
    features, outcomes = map(np.concatenate, zip(*(samples(path,.6)[:2] for path in runs)))
    trend = approach(features)
    if trend @ trend < 1e-6:
        raise ValueError('Insufficient cornering examples')
    loss = features[:,0]*.05-outcomes
    return float(np.clip((trend @ loss)/(trend @ trend), 0., 1.))


def learn_after_drive(folder):
    """Score each drive with earlier data only, then include it for the next fit."""
    current = json.loads((folder/'config.json').read_text(encoding='utf-8-sig'))
    cross = energy = 0.
    used = []
    for path in sorted(folder.parent.iterdir(), reverse=True):
        if path.name > folder.name or not (path/'summary.json').is_file():
            continue
        try:
            config = json.loads((path/'config.json').read_text(encoding='utf-8-sig'))
            if any(config.get(k)!=current.get(k) for k in ('mode','controller','camera','task')):
                continue
            features, outcomes, times = samples(path,.6)
        except (ValueError, OSError, KeyError, IndexError):
            continue
        used.append((path.name,features,outcomes,times))
        if len(used)==15:
            break
    if not used or used[0][0]!=folder.name:
        return
    scores = []
    for name,features,outcomes,times in reversed(used):
        gap = features[:,0]*.05
        trend = approach(features)
        if energy>1e-6:
            estimate = gap-np.clip(cross/energy,0.,1.)*trend
            warnings = np.flatnonzero((estimate<.10)&(gap>=.10))
            scores.append(dict(run=name,frames=len(gap),
                baseline_mae_m=float(np.mean(abs(gap-outcomes))),
                forecast_mae_m=float(np.mean(abs(estimate-outcomes))),
                first_warning_s=float(times[warnings[0]]) if warnings.size else None,
                warning_frames=len(warnings),confirmed_frames=int(sum(outcomes[warnings]<.10))))
        cross += float(trend @ (gap-outcomes))
        energy += float(trend @ trend)
    if energy>1e-6:
        report = dict(horizon_s=.6,training_runs=[item[0] for item in reversed(used)],
                      next_factor=float(np.clip(cross/energy,0.,1.)),scores=scores)
        (folder/'drift_learning.json').write_text(json.dumps(report,indent=2))
        return report


def replay(folder, factor):
    features, actual, times = samples(folder,.6)
    gap = features[:,0]*.05
    estimate = gap-factor*approach(features)
    warning = np.flatnonzero((estimate<.10) & (gap>=.10))
    print(folder.name, 'frames', len(gap), 'baseline vs fitted MAE (m)',
          np.mean(abs(actual-gap)), np.mean(abs(actual-estimate)))
    if len(warning):
        i = warning[0]
        print('First warning (s), current, forecast, observed minimum (m)',
              times[i],gap[i],estimate[i],actual[i])
    print('Early warning frames, supported by outcome',len(warning),sum(actual[warning]<.10))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--train', nargs='+', type=Path, required=True)
    parser.add_argument('--test', nargs='+', type=Path, required=True)
    args = parser.parse_args()
    if {p.resolve() for p in args.train} & {p.resolve() for p in args.test}:
        parser.error('Keep evaluation drives separate from training')
    factor = fit(args.train)
    print('Learned factor',factor)
    for path in args.test:
        replay(path,factor)

