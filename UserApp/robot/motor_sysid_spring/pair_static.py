"""Optional position-residual correction. Never interpolate in time or pool opposite directions."""
import argparse
from pathlib import Path

import numpy as np
import pandas as pd
from scipy.spatial import Delaunay
from check_csv import CSV_LIMIT_RAD


def match(baseline, report):
    if len(report) == 0 or report.side.nunique() != 1 or report.visit.duplicated().any():
        raise ValueError('Expected one nonempty static capture from a single side')
    side = report.side.iloc[0]
    off = baseline[baseline.side == side].set_index('visit')
    angle = ['front_rad', 'rear_rad']
    torque = ['front_nm', 'rear_nm']
    if set(off.index) != set(range(7, 227)) or len(off) != 220:
        raise ValueError('Wrong side or incomplete baseline')
    pairs = []
    for sign, group in report.groupby('sign'):
        data = off[(off.sign == sign) & (off.phase == 1)]
        q = data[angle].to_numpy()
        tau = data[torque].to_numpy()
        mesh = Delaunay(q)
        for _, row in group.iterrows():
            src = off.loc[row.visit]
            actual = row[angle].to_numpy(dtype=float)
            error = row[['front_error_rad', 'rear_error_rad']].to_numpy(dtype=float)
            if (src.sign != sign or max(abs(error)) > CSV_LIMIT_RAD or
                    max(abs(actual - src[angle].to_numpy(dtype=float) - error)) > 1e-6):
                raise ValueError(f'Target mismatch for ID {row.visit}')
            item = row.to_dict()
            item['no_spring_phase'] = src.phase
            if src.phase != 1 or row.aim_only:
                item['status'] = 'aim_only'
            else:
                i = int(mesh.find_simplex(actual))
                if i < 0:
                    item['status'] = 'outside_hull'
                else:
                    ids = mesh.simplices[i]
                    # Exclude long, thin boundary triangles. No extrapolation.
                    if np.linalg.norm(q[ids] - actual, axis=1).max() > .16:
                        item['status'] = 'too_far'
                    else:
                        weights = mesh.transform[i, :2] @ (actual - mesh.transform[i, 2])
                        ref = np.r_[weights, 1 - weights.sum()] @ tau[ids]
                        item.update(status='interpolated', neighbours=';'.join(map(str, data.index[ids])),
                                    base_front_nm=ref[0], base_rear_nm=ref[1],
                                    delta_front_nm=row.front_nm-ref[0], delta_rear_nm=row.rear_nm-ref[1])
            pairs.append(item)
    return pd.DataFrame(pairs).sort_values('visit')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('baseline', type=Path, help='make_targets.py --audit output')
    parser.add_argument('report', type=Path, help='check_csv.py --report output')
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    if args.output.resolve() in (args.baseline.resolve(), args.report.resolve()):
        parser.error('Do not overwrite inputs')
    result = match(pd.read_csv(args.baseline), pd.read_csv(args.report))
    result.to_csv(args.output, index=False, encoding='utf-8-sig')
    print(result.status.value_counts().to_dict())

