"""Research-only spatial sensitivity of a static-window registration."""
import math

import numpy as np


# Engineering screening budgets, not probabilistic error bounds.
SPATIAL_BUDGET_M = np.array([.25, .50])
YAW_BUDGET_DEG = 3.
RANGE_NOISE_M = .10
ANCHOR_SHARED_SIGMA_M = np.array([.06, .10])
PROFILE_COST_DELTA = 2.


def soft_cost(residual, sigma):
    return float(np.sum(np.hypot(1., residual / sigma) - 1.))


def local_spatial_sensitivity(params, points, anchors, train, residual, jac, predict):
    """One error block per parking window plus a common per-station bias."""
    n = int(np.count_nonzero(train))
    station = np.tile(np.eye(2), (n, 1))
    block = RANGE_NOISE_M**2 * np.array([[1., .25], [.25, 1.]])
    measurement_cov = np.kron(np.eye(n), block) + (station * ANCHOR_SHARED_SIGMA_M**2) @ station.T
    w = 1. / np.sqrt(np.hypot(1., residual[train].ravel() / RANGE_NOISE_M))
    rows = w[:, None] * jac[np.repeat(train, 2)]
    info = rows.T @ np.linalg.solve(measurement_cov, rows)
    u, singular, vt = np.linalg.svd(info)
    conditioned = bool(singular[-1] > 1e-9 * singular[0] and singular[-1] > 0)
    cov = (vt.T / singular) @ u.T if conditioned else None
    length = float(anchors[1, 0] - anchors[0, 0])
    probes_u = np.array([[x, y, points[0, 2]] for x in (0., length*.5, length) for y in (-1., 0., 1.)])
    c, s = math.cos(params[0]), math.sin(params[0])
    rotation = np.array([[c, -s], [s, c]])
    probe_points = probes_u.copy()
    probe_points[:, :2] = (probes_u[:, :2]-params[1:]) @ rotation.T
    bounds = correlation = yaw_deg = None
    if conditioned:
        derivatives = np.zeros((len(probes_u), 2, 3))
        derivatives[:, :, 1:] = np.eye(2)
        derivatives[:, 0, 0] = probes_u[:, 1]-params[2]
        derivatives[:, 1, 0] = -(probes_u[:, 0]-params[1])
        bounds = (2. * np.sqrt(np.maximum(0.,np.einsum('nai,ij,naj->na', derivatives,cov,derivatives)))).tolist()
        std = np.sqrt(np.diag(cov))
        correlation = (cov / np.outer(std,std)).tolist()
        yaw_deg = math.degrees(2.*std[0])
    return dict(info=info.tolist(), info_singular=singular.tolist(), parameter_correlation=correlation,
                two_sigma_yaw_deg=yaw_deg, probes_U=probes_u.tolist(), two_sigma_xy_m=bounds), probe_points


def profile_axis(params, points, measured, anchors, train, probe_points, sigma, predict):
    """Profile yaw or either pivot coordinate by reoptimizing the other two on training only."""
    _, original, _ = predict(params, points, anchors)
    baseline = soft_cost(original[train]-measured[train], sigma)
    base_probes = predict(params, probe_points, anchors)[0][:, :2]
    rows = []
    scan = (np.radians([-12,-8,-5,-3,-1.5,1.5,3,5,8,12]),
            np.array([-.75,-.50,-.25,-.10,.10,.25,.50,.75]),
            np.array([-1.50,-1.,-.75,-.50,-.25,.25,.50,.75,1.,1.50]))
    for fixed, offsets in enumerate(scan):
        free = np.arange(3) != fixed
        for offset in offsets:
            x = params.copy()
            x[fixed] += offset
            damping = 1e-3
            for _ in range(18):
                _, dist, jac = predict(x, points[train], anchors)
                res = (dist-measured[train]).ravel()
                w = 1. / np.hypot(1.,res/sigma)
                j = jac[:, free]
                step = np.linalg.solve(j.T @ (w[:,None]*j)+damping*np.eye(2), -j.T@(w*res))
                trial = x.copy()
                trial[free] += step
                predicted = predict(trial,points[train],anchors)[1]
                if soft_cost(predicted-measured[train],sigma) <= soft_cost(res,sigma):
                    x = trial
                    damping = max(1e-6,damping*.3)
                    if np.linalg.norm(step)<1e-6:
                        break
                else:
                    damping *= 10.
            _, dist, _ = predict(x, points, anchors)
            residual = dist-measured
            delta = predict(x,probe_points,anchors)[0][:,:2]-base_probes
            difference = np.max(abs(delta),axis=0)
            held = residual[~train]
            cost_delta = soft_cost(residual[train],sigma)-baseline
            close = bool(cost_delta <= PROFILE_COST_DELTA and np.sqrt(np.mean(held**2)) <= .18
                         and np.percentile(abs(held),95) <= .25 and np.sqrt(np.mean(residual[train]**2)) <= .15)
            rows.append(dict(fixed=('yaw_rad','pivot_x_m','pivot_y_m')[fixed], offset=float(offset),
                             cost_delta=cost_delta, validation_rmse_m=float(np.sqrt(np.mean(held**2))),
                             max_x_m=float(difference[0]),max_y_m=float(difference[1]),
                             yaw_delta_deg=math.degrees(math.remainder(x[0]-params[0],2*math.pi)),
                             params=x.tolist(), prediction_delta_xy_m=delta.tolist(),low_cost=close))
    return rows


def spatial_failures(local, profiles):
    reasons=[]
    scales=local['two_sigma_xy_m']
    if scales is None:
        return ['SPATIAL_INFORMATION_SINGULAR']
    if np.any(np.max(scales,axis=0)>SPATIAL_BUDGET_M) or local['two_sigma_yaw_deg']>YAW_BUDGET_DEG:
        reasons.append('SPATIAL_LINEAR_SENSITIVITY')
    if any(r['low_cost'] and (r['max_x_m']>SPATIAL_BUDGET_M[0]+1e-8 or
                             r['max_y_m']>SPATIAL_BUDGET_M[1]+1e-8 or abs(r['yaw_delta_deg'])>YAW_BUDGET_DEG+1e-8)
           for r in profiles):
        reasons.append('SPATIAL_NONLINEAR_AMBIGUITY')
    return reasons
