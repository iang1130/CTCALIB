# -*- coding: utf-8 -*-
"""Hand-eye solve using the real flange TCP (XYZABC) from build/out/<dataset>/robotPos.csv.
  G_k : T_base<-flange   (from CSV, KUKA A/B/C -> Rz(A)Ry(B)Rx(C))
  D_k : detector center  (roll-invariant, from geometry.json P)
  n_k : beam normal      (roll-invariant)
  Solve:  Z * [D_k n_k] = G_k * X   ->  Z = T_base<-phantom, X = T_flange<-beam
"""
import json, csv, glob, os, math
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation as Rot

OUT = r"C:\CODE\NEWCALIB\build\out"
RESULT = r"C:\CODE\NEWCALIB\handeye_result.json"

# 零滚转参考帧判定阈值（度）：平板边缘与法兰轴的偏差小于该值时视为随动 0° 状态
ZERO_ROLL_TOL_DEG = 5.0

def R_abc(a, b, c):
    return Rot.from_euler("ZYX", [a, b, c], degrees=True).as_matrix()

def beam_from_P(P, iso, axis, f, u0, v0, pix):
    M = P[:, :3]; p4 = P[:, 3]
    C = -np.linalg.solve(M, p4)
    Kinv = np.array([[1 / f, 0, -u0 / f], [0, 1 / f, -v0 / f], [0, 0, 1.0]])
    A = Kinv @ M
    s = np.cbrt(abs(np.linalg.det(A)))
    R = A / s
    U, S, Vt = np.linalg.svd(R)
    R = U @ Vt
    u = R[0, :]
    v = R[1, :]
    n = R[2, :]
    if np.dot(n, iso - C) < 0:
        n = -n
        v = np.cross(n, u)
    D = C + f * pix * n
    return C, D, n, u, v

def load():
    groups = {}
    for name in sorted(os.listdir(OUT)):
        d = os.path.join(OUT, name)
        pos_csv = os.path.join(d, "robotPos.csv")
        geo_json = os.path.join(d, "geometry.json")
        if not (os.path.isfile(pos_csv) and os.path.isfile(geo_json)):
            continue
        rows = list(csv.DictReader(open(pos_csv, encoding="utf-8-sig")))
        g = json.load(open(geo_json, encoding="utf-8"))
        K = g["K"]; f = float(K["f"]); u0 = float(K["u0"]); v0 = float(K["v0"]); pix = float(g["pixel_mm"])
        iso = np.array(g["diagnostics"]["gantry"]["isocenter"], float)
        axis = np.array(g["diagnostics"]["gantry"]["axis"], float); axis /= np.linalg.norm(axis)
        G, D, N, C, U, V = [], [], [], [], [], []
        for k, r in enumerate(rows):
            T = np.eye(4)
            T[:3, :3] = R_abc(float(r["A"]), float(r["B"]), float(r["C"]))
            T[:3, 3] = [float(r["X"]), float(r["Y"]), float(r["Z"])]
            P = np.array(g["frames"][k]["P"], float)
            c, d, n, u, v = beam_from_P(P, iso, axis, f, u0, v0, pix)
            G.append(T); D.append(d); N.append(n); C.append(c); U.append(u); V.append(v)
        groups[name] = dict(G=np.array(G), D=np.array(D), N=np.array(N), C=np.array(C),
                            U=np.array(U), V=np.array(V),
                            iso=iso, axis=axis, n=len(rows))
        print("%-44s frames=%d" % (name, len(rows)))
    return groups

def vecT(rv, t):
    T = np.eye(4); T[:3, :3] = Rot.from_rotvec(rv).as_matrix(); T[:3, 3] = t; return T

def main():
    groups = load()
    allG = np.concatenate([g["G"] for g in groups.values()])
    allD = np.concatenate([g["D"] for g in groups.values()])
    allN = np.concatenate([g["N"] for g in groups.values()])
    W = 600.0  # weight for the normal residual (mm)

    def point_resid(p, idx, Ds=allD, Gs=allG):
        Z = vecT(p[0:3], p[3:6]); xd = p[6:9]
        out = []
        for i in idx:
            out.extend(Z[:3, :3] @ Ds[i] + Z[:3, 3] - (Gs[i][:3, :3] @ xd + Gs[i][:3, 3]))
        return np.array(out)

    # --- step 1: per-group point solves (diagnostics) ---
    inits = []
    print("\n--- per-group point solve (detector center) ---")
    for name, gd in groups.items():
        idx = list(range(0, gd["n"], 3))
        def r(p, idx=idx, Ds=gd["D"], Gs=gd["G"]):
            return point_resid(p, idx, Ds, Gs)
        x0 = np.mean([gd["G"][i][:3, :3].T @ gd["D"][i] for i in range(0, gd["n"], 40)], axis=0)
        sol = least_squares(r, np.r_[0, 0, 0, 0, 0, 0, x0], method="trf", x_scale="jac", max_nfev=200)
        Z = vecT(sol.x[0:3], sol.x[3:6])
        dt = np.array([np.linalg.norm(Z[:3, :3] @ gd["D"][i] + Z[:3, 3] - (gd["G"][i][:3, :3] @ sol.x[6:9] + gd["G"][i][:3, 3])) for i in range(gd["n"])])
        inits.append(sol.x)
        print("%-44s med %6.2f mm   xd=%s  Zt=%s" % (name, np.median(dt), np.round(sol.x[6:9], 0), np.round(Z[:3, 3], 0)))

    # --- step 2: global point solve (multi-start) ---
    idx = list(range(0, len(allD), 3))
    best = None
    rng = np.random.default_rng(1)
    starts = list(inits)
    for _ in range(12):
        starts.append(np.r_[Rot.random(random_state=rng).as_rotvec(), rng.normal(0, 1500, 3), rng.normal(0, 1000, 3)])
    for p0 in starts:
        sol = least_squares(point_resid, p0, args=(idx,), method="trf", x_scale="jac", max_nfev=400)
        Z = vecT(sol.x[0:3], sol.x[3:6])
        dt = np.array([np.linalg.norm(Z[:3, :3] @ allD[i] + Z[:3, 3] - (allG[i][:3, :3] @ sol.x[6:9] + allG[i][:3, 3])) for i in range(len(allD))])
        if best is None or np.median(dt) < best[0]:
            best = (np.median(dt), sol.x)
    print("\n--- global point solve: median %.2f mm ---" % best[0])

    # --- step 3: global point + normal solve ---
    def full_resid(p, idx, Ds=allD, Ns=allN, Gs=allG):
        Z = vecT(p[0:3], p[3:6]); xd = p[6:9]; nf = p[9:12]
        nf = nf / np.linalg.norm(nf)
        out = []
        for i in idx:
            out.extend(Z[:3, :3] @ Ds[i] + Z[:3, 3] - (Gs[i][:3, :3] @ xd + Gs[i][:3, 3]))
            out.extend((Z[:3, :3] @ Ns[i] - Gs[i][:3, :3] @ nf) * W)
        return np.array(out)
    p0 = np.r_[best[1][0:9], 0, 0, 1.0]
    sol = least_squares(full_resid, p0, args=(idx,), method="trf", x_scale="jac", max_nfev=400, verbose=1)
    Z = vecT(sol.x[0:3], sol.x[3:6]); xd = sol.x[6:9]; nf = sol.x[9:12] / np.linalg.norm(sol.x[9:12])

    dt = np.array([np.linalg.norm(Z[:3, :3] @ allD[i] + Z[:3, 3] - (allG[i][:3, :3] @ xd + allG[i][:3, 3])) for i in range(len(allD))])
    dn = np.array([np.degrees(np.arccos(np.clip((Z[:3, :3] @ allN[i]) @ (allG[i][:3, :3] @ nf), -1, 1))) for i in range(len(allD))])
    print("\n=== final ===")
    print("Zt =", np.round(Z[:3, 3], 2), "  Zrot(deg) =", np.round(np.degrees(Rot.from_matrix(Z[:3, :3]).as_rotvec()), 3))
    print("xd (detector center in flange) =", np.round(xd, 2))
    print("nf (beam normal in flange) =", np.round(nf, 5))
    print("point residual: med %.3f mm, p95 %.3f, max %.3f" % (np.median(dt), np.percentile(dt, 95), dt.max()))
    print("normal residual: med %.3f deg, p95 %.3f, max %.3f" % (np.median(dn), np.percentile(dn, 95), dn.max()))
    # per group：残差 + 机器人系下的等中心/旋转轴
    off = 0
    group_stats = []
    for name, gd in groups.items():
        seg = slice(off, off + gd["n"]); off += gd["n"]
        dtg = np.array([np.linalg.norm(Z[:3, :3] @ gd["D"][i] + Z[:3, 3] - (gd["G"][i][:3, :3] @ xd + gd["G"][i][:3, 3])) for i in range(gd["n"])])
        dng = np.array([np.degrees(np.arccos(np.clip((Z[:3, :3] @ gd["N"][i]) @ (gd["G"][i][:3, :3] @ nf), -1, 1))) for i in range(gd["n"])])
        iso_bg = Z[:3, :3] @ gd["iso"] + Z[:3, 3]
        ax_bg = Z[:3, :3] @ gd["axis"]
        ax_bg = ax_bg / np.linalg.norm(ax_bg)
        group_stats.append({
            "name": name,
            "frames": int(gd["n"]),
            "isocenter_base_mm": iso_bg.tolist(),
            "axis_base": ax_bg.tolist(),
            "residual_point_mm": {"median": float(np.median(dtg))},
            "residual_normal_deg": {"median": float(np.median(dng))},
        })
        print("  %-44s pt med %6.2f mm | normal med %6.3f deg | iso_base=(%.2f, %.2f, %.2f) | axis_base=(%.4f, %.4f, %.4f)"
              % (name, np.median(dtg), np.median(dng), *iso_bg, *ax_bg))

    # --- output transforms ---
    # 工具 +X/+Y 由实际平板边缘 u/v 决定；法兰只用于选择 0/90/180/270 象限。
    # 取“平板边缘最贴近法兰轴”的帧作为随动 0° 参考，平均其 u 方向后作为工具 +X；
    # 再用法兰 -Y 约束象限，保证 +X 靠近法兰 -Y。
    y_ref = np.array([0.0, -1.0, 0.0])
    cands = []
    for name, gd in groups.items():
        for k in range(gd["n"]):
            Rg = gd["G"][k][:3, :3]
            ub = Rg.T @ (Z[:3, :3] @ gd["U"][k])
            vb = Rg.T @ (Z[:3, :3] @ gd["V"][k])
            best = None
            for w in (ub, -ub, vb, -vb):
                wp = w - (w @ nf) * nf
                nw = np.linalg.norm(wp)
                if nw < 1e-9:
                    continue
                wp = wp / nw
                d = np.degrees(np.arccos(np.clip(wp @ y_ref, -1.0, 1.0)))
                if best is None or d < best[0]:
                    best = (d, wp)
            if best is not None:
                cands.append(best)
    zero = [c for c in cands if c[0] <= ZERO_ROLL_TOL_DEG]
    if zero:
        x_new = np.mean([c[1] for c in zero], axis=0)
        x_new = x_new - (x_new @ nf) * nf
        x_new = x_new / np.linalg.norm(x_new)
    else:
        x_new = y_ref - (y_ref @ nf) * nf
        x_new = x_new / np.linalg.norm(x_new)
        print("WARNING: no zero-roll panel frame found (tol %.1f deg); fallback to flange -Y" % ZERO_ROLL_TOL_DEG)
    if x_new @ y_ref < 0:
        x_new = -x_new
    y_new = np.cross(nf, x_new)
    X = np.eye(4)
    X[:3, 0] = x_new; X[:3, 1] = y_new; X[:3, 2] = nf; X[:3, 3] = xd
    print("\nX = T_flange<-beam(detector):")
    print(np.array2string(X, precision=4, suppress_small=True))

    # isocenter / axis in base
    g0 = groups[list(groups.keys())[0]]
    iso_b = Z[:3, :3] @ g0["iso"] + Z[:3, 3]
    ax_b = Z[:3, :3] @ g0["axis"]
    print("isocenter in base:", np.round(iso_b, 2))
    print("gantry axis in base:", np.round(ax_b, 4))

    # ---- XYZABC (KUKA ZYX) representation of the two hand-eye transforms ----
    def to_xyzabc(T):
        abc = Rot.from_matrix(T[:3, :3]).as_euler("ZYX", degrees=True)
        return {"x": round(T[0, 3], 3), "y": round(T[1, 3], 3), "z": round(T[2, 3], 3),
                "A": round(float(abc[0]), 4), "B": round(float(abc[1]), 4), "C": round(float(abc[2]), 4)}

    X_xyzabc = to_xyzabc(X)
    Z_xyzabc = to_xyzabc(Z)
    print("X (flange<-beam) XYZABC:", X_xyzabc)
    print("Z (base<-phantom) XYZABC:", Z_xyzabc)

    # ---- isocenter / axis expressed in the flange frame (averaged over all frames) ----
    isoF_acc = np.zeros(3); axF_acc = np.zeros(3); nF = 0
    for name, gd in groups.items():
        isoB_g = Z[:3, :3] @ gd["iso"] + Z[:3, 3]
        axB_g = Z[:3, :3] @ gd["axis"]
        for k in range(gd["n"]):
            R = gd["G"][k][:3, :3]; t = gd["G"][k][:3, 3]
            isoF_acc += R.T @ (isoB_g - t)
            axF_acc += R.T @ axB_g
            nF += 1
    iso_F = isoF_acc / nF
    ax_F = axF_acc / nF; ax_F /= np.linalg.norm(ax_F)
    print("isocenter in flange:", np.round(iso_F, 2))
    print("gantry axis in flange:", np.round(ax_F, 4))

    # flange<-detector frame (= X) and flange<-isocenter frame (same rotation, origin=iso_F)
    X_det = X.copy()
    X_iso = X.copy(); X_iso[:3, 3] = iso_F
    X_det_xyzabc = to_xyzabc(X_det)
    X_iso_xyzabc = to_xyzabc(X_iso)
    print("\nX (flange<-detector) 4x4:", np.array2string(X_det, precision=4, suppress_small=True))
    print("X (flange<-detector) XYZABC:", X_det_xyzabc)
    print("X (flange<-isocenter) 4x4:", np.array2string(X_iso, precision=4, suppress_small=True))
    print("X (flange<-isocenter) XYZABC:", X_iso_xyzabc)

    json.dump({
        "Z_base_phantom": Z.tolist(),
        "Z_base_phantom_xyzabc": Z_xyzabc,
        "X_flange_beam": X.tolist(),
        "X_flange_beam_xyzabc": X_xyzabc,
        "X_flange_detector": X_det.tolist(),
        "X_flange_detector_xyzabc": X_det_xyzabc,
        "X_flange_isocenter": X_iso.tolist(),
        "X_flange_isocenter_xyzabc": X_iso_xyzabc,
        "xd_flange": xd.tolist(),
        "nf_flange": nf.tolist(),
        "residual_point_mm": {"median": float(np.median(dt)), "p95": float(np.percentile(dt, 95))},
        "residual_normal_deg": {"median": float(np.median(dn)), "p95": float(np.percentile(dn, 95))},
        "isocenter_base_mm": iso_b.tolist(),
        "axis_base": ax_b.tolist(),
        "isocenter_flange_mm": np.round(iso_F, 3).tolist(),
        "axis_flange": np.round(ax_F, 6).tolist(),
        "groups": group_stats,
    }, open(RESULT, "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    print("\nwritten", RESULT)

if __name__ == "__main__":
    main()
