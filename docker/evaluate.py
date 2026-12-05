#!/usr/bin/env python3
"""Error metrics for AgriColMap results (replication helper).

Result files: params/output/results/<moving>_AffineGroundTruth_<id>_<sn>_<tn>_<yn>.txt
  (3x4 affine [A|t] row-major, initial scale (2), scale noise sn (2), transl. noise (2), yaw noise yn [deg])
Ground truth: params/output/<moving>_AffineGroundTruth.txt (3x4 affine, initial scale).

The affine A maps the *perturbed* moving cloud onto the fixed one, so the injected noise is removed
before comparing with the ground truth G:  C = A * diag(sn_x, sn_y, 1) * Rz(-yn).
(The sign of the yaw compensation was checked empirically: with yaw-only noise of +5 and -5 deg on row 4,
Rz(-yn) brings the in-plane rotation within 0.05 deg of G, while Rz(+yn), as written in
params/output/compute_errors.m, leaves a 2*yn residual.)

Paper metrics (Sec. V, eq. 5-6) and success criterion e_t <= 0.05 m, e_R <= 0.1 rad, e_s <= 2.5 %:
  e_t = ||t - t_gt||,  e_R = rotation angle between the rotation parts (polar decomposition) of C and G,
  e_s = ||s ./ s_gt - 1|| * 100 with s = x/y column norms of C and G.
Also printed: the in-plane yaw error and the literal port of compute_errors.m (yaw compensated with +yn,
thresholds 0.2 rad / 2.5 / 0.1 m) for reference.
Usage: evaluate.py <gt_file> <result_file> [...]   (exit 0 iff all results pass the paper criterion)
"""
import math
import sys

import numpy as np


def rz(deg):
    a = math.radians(deg)
    return np.array([[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1]])


def polar(M):
    U, _, Vt = np.linalg.svd(M)
    R = U @ Vt
    if np.linalg.det(R) < 0:
        U[:, -1] *= -1
        R = U @ Vt
    return R


def angle(R):
    return math.acos(min(1.0, max(-1.0, (np.trace(R) - 1.0) / 2.0)))


def yaw2d(M):
    R = polar(M[:2, :2])
    return math.degrees(math.atan2(R[1, 0], R[0, 0]))


def literal_repo(A, t, sn, yn, G, t_gt):
    s = np.linalg.norm(A, axis=0)
    s_gt = np.linalg.norm(G, axis=0)
    An = rz(yn * 180 / math.pi * 3.14 / 180) @ (A / s)
    diff = np.linalg.solve(An, G / s_gt)
    ang = max(0.005, angle(diff))
    se = max(0.005, np.linalg.norm(s[:2] * sn - s_gt[:2]))
    te = max(0.005, np.linalg.norm(t - t_gt))
    return ang <= 0.2 and se <= 2.5 and te <= 0.1, ang


def main():
    gt = np.loadtxt(sys.argv[1]).ravel()
    G = np.array([gt[0:3], gt[4:7], gt[8:11]])
    t_gt = np.array([gt[3], gt[7], gt[11]])
    files = sys.argv[2:]
    n_ok = n_lit = 0
    for f in files:
        d = np.loadtxt(f).ravel()
        A = np.array([d[0:3], d[4:7], d[8:11]])
        t = np.array([d[3], d[7], d[11]])
        sn, tn, yn = d[14:16], d[16:18], d[18]
        C = A @ np.diag([sn[0], sn[1], 1.0]) @ rz(-yn)
        e_t = np.linalg.norm(t - t_gt)
        e_R = angle(polar(C).T @ polar(G))
        s, s_gt = np.linalg.norm(C, axis=0)[:2], np.linalg.norm(G, axis=0)[:2]
        e_s = 100 * np.linalg.norm(s / s_gt - 1)
        e_yaw = yaw2d(C) - yaw2d(G)
        ok = e_t <= 0.05 and e_R <= 0.1 and e_s <= 2.5
        lit_ok, lit_ang = literal_repo(A, t, sn, yn, G, t_gt)
        n_ok += ok
        n_lit += lit_ok
        print(f"[eval] {f.split('/')[-1]}: noise(scale={np.linalg.norm(sn - 1):.3f}, transl={np.linalg.norm(tn):.3f} m, "
              f"yaw={yn:.2f} deg) -> e_t={e_t:.4f} m  e_R={e_R:.4f} rad ({math.degrees(e_R):.2f} deg; in-plane yaw {e_yaw:+.2f} deg)  "
              f"e_s={e_s:.2f} %  -> paper-criterion {'SUCCESS' if ok else 'FAIL'}  "
              f"[literal compute_errors.m: {'ok' if lit_ok else 'no'}, angle {lit_ang:.3f} rad]")
    print(f"[eval] success {n_ok}/{len(files)} (paper criterion), {n_lit}/{len(files)} (literal compute_errors.m port)")
    return 0 if (files and n_ok == len(files)) else 1


if __name__ == "__main__":
    sys.exit(main())
