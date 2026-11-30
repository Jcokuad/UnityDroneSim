"""
precompute_rf.py - bake Sionna RT results for the Unity drone sim.

Reads the folder written by Unity's  Tools > RF > Export Sionna Scene  menu
(scene.xml, meshes/*.ply, rf_config.json, flight_path.csv) and writes
rf_dataset.json (plus optional radio-map PNGs) back into the same folder.

    python precompute_rf.py  /path/to/Assets/StreamingAssets/RF
    python precompute_rf.py  RF_DIR --radio-maps --variant cuda_ad_mono_polarized

What gets precomputed
  * the flight path, resampled at a fixed time step (same algorithm as Unity)
  * for every antenna grid point x every flight sample:
      - ray paths (top-K by power) for drawing in Unity
      - narrowband per-element channel matrix H, reduced to link metrics for
        four phased-array strategies (single element, steer at drone,
        steer at strongest path, optimal SVD beamforming)
      - Doppler and RMS delay spread
  * optional coverage (radio) maps per grid point, as PNGs

Coordinates: Unity is left-handed, Y up. Sionna/Mitsuba is right-handed, Z up.
The mapping (x, y, z)_unity <-> (x, z, y)_sionna swaps Y and Z, which is its
own inverse. Every position in the JSON files is in Unity coordinates.
"""

import argparse
import csv
import json
import math
import os
import sys
import time

import numpy as np


# --------------------------------------------------------------------------
# Coordinates and flight path
# --------------------------------------------------------------------------

def u2s(p):
    """Unity (x, y, z) -> Sionna (x, z, y). Works on (..., 3) arrays."""
    p = np.asarray(p, dtype=np.float64)
    return p[..., [0, 2, 1]]


s2u = u2s  # swapping Y and Z is its own inverse


def read_waypoints(path):
    pts = []
    with open(path, newline="") as f:
        reader = csv.reader(f)
        for row in reader:
            if not row or row[0].strip().startswith("#"):
                continue
            try:
                x, y, z = (float(v) for v in row[:3])
            except ValueError:
                continue  # header row
            pts.append((x, y, z))
    if len(pts) < 2:
        sys.exit(f"Need at least 2 waypoints in {path}")
    return np.array(pts)


def resample_path(waypoints, speed, dt):
    """Constant-speed resampling. Mirrors FlightPath.Resample in Unity."""
    seg = np.diff(waypoints, axis=0)
    seg_len = np.linalg.norm(seg, axis=1)
    cum = np.concatenate([[0.0], np.cumsum(seg_len)])
    total = cum[-1]
    step = speed * dt
    n = int(math.floor(total / step)) + 1
    s = np.arange(n) * step
    if total - s[-1] > 1e-6:
        s = np.append(s, total)
    pos = np.zeros((len(s), 3))
    vel = np.zeros((len(s), 3))
    for i, si in enumerate(s):
        k = int(np.searchsorted(cum, si, side="right") - 1)
        k = min(max(k, 0), len(seg) - 1)
        t = 0.0 if seg_len[k] < 1e-9 else (si - cum[k]) / seg_len[k]
        pos[i] = waypoints[k] + t * seg[k]
        if seg_len[k] > 1e-9:
            vel[i] = seg[k] / seg_len[k] * speed
    vel[-1] = 0.0  # drone stops at the last waypoint
    return pos, vel, s / speed


def P3(v):
    """numpy -> mi.Point3f (Mitsuba won't take numpy float64 scalars)."""
    import mitsuba as mi
    return mi.Point3f(*(float(c) for c in v))


def V3(v):
    import mitsuba as mi
    return mi.Vector3f(*(float(c) for c in v))


def yaw_rotate_unity(v, yaw_rad):
    """Rotate a Unity vector about +Y (same as Quaternion.Euler(0, yaw, 0))."""
    c, s = math.cos(yaw_rad), math.sin(yaw_rad)
    x, y, z = v
    return np.array([x * c + z * s, y, -x * s + z * c])


# --------------------------------------------------------------------------
# Beamforming metrics
# --------------------------------------------------------------------------

def r_hat(theta, phi):
    return np.stack([np.sin(theta) * np.cos(phi),
                     np.sin(theta) * np.sin(phi),
                     np.cos(theta)], axis=-1)


def steering(offsets, direction, k):
    """Conjugate array response for unit direction(s).
    offsets [..., N, 3], direction [..., 3] -> weights [..., N], unit norm."""
    phase = k * np.einsum("...nc,...c->...n", offsets, direction)
    n = offsets.shape[-2]
    return np.exp(-1j * phase) / math.sqrt(n)


def element_offsets(array, wavelength, orientation):
    """World-frame element offsets [num_ant, 3] in the same order as the
    antenna axis of paths.a. Dual-polarized arrays (VH, cross) list every
    position once per polarization, polarization-major."""
    pos = np.array(array.rotate(wavelength, orientation)).T   # [array_size, 3]
    n_pol = array.num_ant // array.array_size
    return np.tile(pos, (n_pol, 1))


def bf_gain(H, wr, wt):
    """|wr^T H wt|^2 with H [Nr, Nt]."""
    return float(np.abs(wr @ H @ wt) ** 2)


def to_db(x, floor=-250.0):
    return float(10 * math.log10(x)) if x > 0 else floor


def solve_links(scene, solver, ps, tx_positions, pos_u,
                tx_offsets, rx_offsets, k, p_tx, top_k):
    """Solve and extract entries in transmitter-major, receiver-minor order."""
    import drjit as dr
    from sionna.rt.constants import InteractionType

    start = time.perf_counter()
    paths = solver(scene, **ps)
    dr.sync_thread()
    solve_ms = (time.perf_counter() - start) * 1000
    entries = []
    a_re, a_im = paths.a
    a = np.array(a_re) + 1j * np.array(a_im)       # [S, Nr, B, Nt, P]
    valid = np.array(paths.valid)                   # [S, B, P]
    tau = np.array(paths.tau)                       # [S, B, P]
    dop = np.array(paths.doppler)                   # [S, B, P]
    th_t, ph_t = np.array(paths.theta_t), np.array(paths.phi_t)
    th_r, ph_r = np.array(paths.theta_r), np.array(paths.phi_r)
    verts = np.array(paths.vertices)                # [D, S, B, P, 3]
    inter = np.array(paths.interactions)            # [D, S, B, P]
    a = a * valid[:, None, :, None, :]

    for bi, tx_position in enumerate(tx_positions):
        tx_s = u2s(tx_position)
        for i in range(len(pos_u)):
            rx_s = u2s(pos_u[i])
            ap_ = a[i, :, bi, :, :]                 # [Nr, Nt, P]
            vmask = valid[i, bi]
            H = ap_.sum(axis=-1)                     # narrowband at carrier
            p_path = np.mean(np.abs(ap_) ** 2, axis=(0, 1))  # per-path power

            g_single = float(np.mean(np.abs(H) ** 2))
            d = rx_s - tx_s
            d /= np.linalg.norm(d) + 1e-12
            g_steer = bf_gain(H, steering(rx_offsets[i], -d, k),
                              steering(tx_offsets, d, k))
            if vmask.any():
                pb = int(np.argmax(p_path))
                aod = r_hat(th_t[i, bi, pb], ph_t[i, bi, pb])
                aoa = r_hat(th_r[i, bi, pb], ph_r[i, bi, pb])
                g_best = bf_gain(H, steering(rx_offsets[i], aoa, k),
                                 steering(tx_offsets, aod, k))
                sv = np.linalg.svd(H, compute_uv=False)
                g_opt = float(sv[0] ** 2)
                w = p_path[vmask]
                tt = tau[i, bi][vmask]
                total_power = np.sum(w)
                if total_power > 0:
                    mean_t = np.sum(w * tt) / total_power
                    ds = math.sqrt(max(np.sum(w * (tt - mean_t) ** 2) / total_power, 0.0))
                else:
                    ds = 0.0
                doppler = float(dop[i, bi, pb])
            else:
                aod = aoa = np.zeros(3)
                g_best = g_opt = 0.0
                ds = doppler = 0.0

            # Top-K paths for drawing
            order = [p for p in np.argsort(-p_path) if vmask[p]][:top_k]
            kinds, pdb, counts, pts = [], [], [], []
            los = False
            for p in order:
                it = inter[:, i, bi, p]
                kind = int(np.bitwise_or.reduce(it))
                los |= kind == InteractionType.NONE
                poly = [tx_s] + [verts[dd, i, bi, p] for dd in range(len(it))
                                 if it[dd] != InteractionType.NONE] + [rx_s]
                kinds.append(kind)
                pdb.append(round(to_db(p_path[p]), 2))
                counts.append(len(poly))
                for q in poly:
                    pts.extend(round(float(c), 3) for c in s2u(q))

            def rss(gain):
                return round(p_tx + to_db(gain), 2)

            entries.append(dict(
                rssSingleDbm=rss(g_single), rssSteeredDbm=rss(g_steer),
                rssBestBeamDbm=rss(g_best), rssOptimalDbm=rss(g_opt),
                numValidPaths=int(vmask.sum()), losVisible=bool(los),
                dopplerHz=round(doppler, 2), delaySpreadNs=round(ds * 1e9, 2),
                bestAod={c: round(float(v), 4) for c, v in zip("xyz", s2u(aod))},
                bestAoa={c: round(float(v), 4) for c, v in zip("xyz", s2u(aoa))},
                pathKinds=kinds, pathPowerDb=pdb, pathPointCount=counts,
                pathPoints=pts))
    return entries, {
        "solveMs": solve_ms,
        "totalMs": (time.perf_counter() - start) * 1000,
    }


def build_scene(rf_dir, cfg):
    from sionna.rt import PlanarArray, load_scene

    scene = load_scene(os.path.join(rf_dir, "scene.xml"), merge_shapes=True)
    scene.frequency = cfg["frequencyHz"]
    scene.bandwidth = cfg["bandwidthHz"]
    lam = float(scene.wavelength[0]) if hasattr(scene.wavelength, "__len__") else float(scene.wavelength)
    k = 2 * math.pi / lam

    def make_array(a):
        return PlanarArray(num_rows=a["rows"], num_cols=a["cols"],
                           vertical_spacing=a["verticalSpacing"],
                           horizontal_spacing=a["horizontalSpacing"],
                           pattern=a["pattern"], polarization=a["polarization"])

    scene.tx_array = make_array(cfg["txArray"])
    scene.rx_array = make_array(cfg["rxArray"])
    return scene, lam, k


def solver_options(cfg):
    return dict(max_depth=cfg["maxDepth"],
                max_num_paths_per_src=cfg["maxPathsPerSrc"],
                samples_per_src=cfg["samplesPerSrc"],
                synthetic_array=True,  # per-element phases added analytically
                los=True, specular_reflection=True, diffuse_reflection=False,
                refraction=cfg["refraction"], diffraction=cfg["diffraction"])


# --------------------------------------------------------------------------
# Main
# --------------------------------------------------------------------------

def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("rf_dir", help="Folder exported by Unity (contains rf_config.json)")
    ap.add_argument("--variant", default=None,
                    help="Mitsuba variant, e.g. cuda_ad_mono_polarized (GPU) or "
                         "llvm_ad_mono_polarized (CPU). Default: Sionna picks.")
    ap.add_argument("--radio-maps", action="store_true",
                    help="Also bake one coverage PNG per antenna grid point")
    ap.add_argument("--max-samples", type=int, default=0,
                    help="Debug: only use the first N flight samples")
    args = ap.parse_args()

    if args.variant:
        import mitsuba as mi
        mi.set_variant(args.variant)
    import mitsuba as mi
    import sionna.rt as rt
    from sionna.rt import Transmitter, Receiver, PathSolver, RadioMapSolver

    rf_dir = os.path.abspath(args.rf_dir)
    with open(os.path.join(rf_dir, "rf_config.json")) as f:
        cfg = json.load(f)

    print(f"Sionna RT {rt.__version__}, Mitsuba variant {mi.variant()}")

    # ---- flight path ------------------------------------------------------
    wps = read_waypoints(os.path.join(rf_dir, cfg["waypointsFile"]))
    pos_u, vel_u, times = resample_path(wps, cfg["flightSpeed"], cfg["sampleDt"])
    if args.max_samples:
        pos_u, vel_u, times = (pos_u[:args.max_samples], vel_u[:args.max_samples],
                               times[:args.max_samples])
    S = len(pos_u)

    grid_u = np.array(cfg["gridPoints"], dtype=np.float64).reshape(-1, 3)
    G = len(grid_u)
    print(f"{S} flight samples, {G} antenna grid points -> {S*G} links")

    # ---- scene -------------------------------------------------------------
    scene, lam, k = build_scene(rf_dir, cfg)
    Nt, Nr = scene.tx_array.num_ant, scene.rx_array.num_ant
    print(f"TX array {Nt} elements, RX array {Nr} elements, lambda = {lam*100:.2f} cm")

    # Drone receivers: one per flight sample, each a phased array whose
    # boresight follows the drone's heading.
    b_local = np.array([cfg["droneArrayBoresightLocal"][c] for c in "xyz"])
    yaw = 0.0
    rx_offsets = np.zeros((S, Nr, 3))
    for i in range(S):
        v = vel_u[i]
        if math.hypot(v[0], v[2]) > 1e-6:
            yaw = math.atan2(v[0], v[2])  # keep last heading when stopped
        bore_u = yaw_rotate_unity(b_local, yaw)
        p_s = u2s(pos_u[i])
        rx = Receiver(f"rx{i}", position=P3(p_s),
                      velocity=V3(u2s(vel_u[i])))
        rx.look_at(P3(p_s + u2s(bore_u)))
        scene.add(rx)
        rx_offsets[i] = element_offsets(scene.rx_array, lam, rx.orientation)

    tx_bore_s = u2s([cfg["antennaBoresight"][c] for c in "xyz"])

    solver = PathSolver()
    ps = solver_options(cfg)

    noise_dbm = -174 + 10 * math.log10(cfg["bandwidthHz"]) + cfg["noiseFigureDb"]
    p_tx = cfg["txPowerDbm"]
    top_k = cfg["topKPaths"]
    batch = max(1, cfg["txBatch"])

    entries = [None] * (G * S)
    t0 = time.time()
    for g0 in range(0, G, batch):
        gs = list(range(g0, min(G, g0 + batch)))
        for name in list(scene.transmitters):
            scene.remove(name)
        tx_offsets = None
        for g in gs:
            p_s = u2s(grid_u[g])
            tx = Transmitter(f"tx{g}", position=P3(p_s), power_dbm=p_tx)
            tx.look_at(P3(p_s + tx_bore_s))
            scene.add(tx)
            tx_offsets = element_offsets(scene.tx_array, lam, tx.orientation)

        batch_entries, timing = solve_links(
            scene, solver, ps, grid_u[gs], pos_u, tx_offsets, rx_offsets, k, p_tx, top_k)
        entries[g0 * S:(g0 + len(gs)) * S] = batch_entries
        print(f"  Sionna solve: {timing['solveMs']:.1f} ms; "
              f"including RF extraction: {timing['totalMs']:.1f} ms")
        done = gs[-1] + 1
        el = time.time() - t0
        print(f"  grid {done}/{G}  ({el:.1f} s, ~{el/done*(G-done):.0f} s left)")

    # ---- radio maps -------------------------------------------------------
    radio_maps = []
    if args.radio_maps:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        mn = np.array([cfg["sceneMin"][c] for c in "xyz"])
        mx = np.array([cfg["sceneMax"][c] for c in "xyz"])
        h = float(np.mean(pos_u[:, 1]))
        cell = cfg["radioMapCellSize"]
        center_u = np.array([(mn[0] + mx[0]) / 2, h, (mn[2] + mx[2]) / 2])
        size_x, size_z = (mx[0] - mn[0]), (mx[2] - mn[2])
        for name in list(scene.receivers):
            scene.remove(name)  # radio maps don't need receivers
        rms = RadioMapSolver()
        for g0 in range(0, G, batch):
            gs = list(range(g0, min(G, g0 + batch)))
            for name in list(scene.transmitters):
                scene.remove(name)
            for g in gs:
                p_s = u2s(grid_u[g])
                tx = Transmitter(f"tx{g}", position=P3(p_s), power_dbm=p_tx)
                tx.look_at(P3(p_s + tx_bore_s))
                scene.add(tx)
            rm = rms(scene, center=P3(u2s(center_u)),
                     orientation=mi.Point3f(0, 0, 0),
                     size=mi.Point2f(float(size_x), float(size_z)),
                     cell_size=mi.Point2f(float(cell), float(cell)),
                     max_depth=cfg["maxDepth"], samples_per_tx=cfg["samplesPerSrc"],
                     refraction=cfg["refraction"], diffraction=cfg["diffraction"])
            pg = np.array(rm.path_gain)                 # [B, ny, nx], row 0 = min y
            for bi, g in enumerate(gs):
                db = 10 * np.log10(np.maximum(pg[bi], 1e-30)) + p_tx
                lo, hi = -120.0, float(np.max(db))
                fn = f"radiomap_g{g}.png"
                # flipud: PNG row 0 is the top of the image = max Unity Z
                plt.imsave(os.path.join(rf_dir, fn), np.flipud(db),
                           vmin=lo, vmax=hi, cmap="viridis")
                radio_maps.append(dict(grid=g, file=fn, centerX=center_u[0],
                                       centerZ=center_u[2], sizeX=size_x, sizeZ=size_z,
                                       height=h, minDbm=lo, maxDbm=round(hi, 1)))
            print(f"  radio maps {gs[-1]+1}/{G}")

    out = dict(version=1, frequencyHz=cfg["frequencyHz"], txPowerDbm=p_tx,
               noiseDbm=round(noise_dbm, 2), numGrid=G, numSamples=S,
               sampleDt=cfg["sampleDt"], flightSpeed=cfg["flightSpeed"],
               gridPoints=[round(float(v), 3) for v in grid_u.ravel()],
               samplePositions=[round(float(v), 3) for v in pos_u.ravel()],
               sampleVelocities=[round(float(v), 3) for v in vel_u.ravel()],
               sampleTimes=[round(float(v), 3) for v in times],
               entries=entries, radioMaps=radio_maps)
    out_path = os.path.join(rf_dir, "rf_dataset.json")
    with open(out_path, "w") as f:
        json.dump(out, f, separators=(",", ":"))
    print(f"Wrote {out_path} ({os.path.getsize(out_path)/1e6:.1f} MB) "
          f"in {time.time()-t0:.0f} s")


if __name__ == "__main__":
    main()
