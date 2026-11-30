"""Single-process Sionna scene for on-demand replay samples."""

import json
import math
from pathlib import Path
from time import perf_counter

import numpy as np

from precompute_rf import (P3, V3, build_scene, element_offsets, read_waypoints,
                           resample_path, solve_links, solver_options, u2s,
                           yaw_rotate_unity)


class LiveSolver:
    def __init__(self, rf_dir, variant=None):
        import mitsuba as mi

        if variant:
            mi.set_variant(variant)
        import sionna.rt as rt

        self.backend = mi.variant()
        self.version = rt.__version__
        rf_dir = Path(rf_dir)
        self.config = cfg = json.loads((rf_dir / "rf_config.json").read_text())
        waypoints = read_waypoints(rf_dir / cfg["waypointsFile"])
        self.positions, self.velocities, self.times = resample_path(
            waypoints, cfg["flightSpeed"], cfg["sampleDt"])
        self.grid = np.array(cfg["gridPoints"]).reshape(-1, 3)
        self.scene, self.wavelength, self.wave_number = build_scene(rf_dir, cfg)
        self.solver = rt.PathSolver(deterministic=True)
        self.options = solver_options(cfg)
        self.tx = rt.Transmitter("ground", position=P3(u2s(self.grid[0])),
                                 power_dbm=cfg["txPowerDbm"])
        self.rx = rt.Receiver("drone", position=P3(u2s(self.positions[0])))
        self.scene.add(self.tx)
        self.scene.add(self.rx)
        self.tx_bore = u2s([cfg["antennaBoresight"][axis] for axis in "xyz"])
        bore = [cfg["droneArrayBoresightLocal"][axis] for axis in "xyz"]
        self.rx_bores = []
        yaw = 0.0
        for vx, _, vz in self.velocities:
            if math.hypot(vx, vz) > 1e-6:
                yaw = math.atan2(vx, vz)
            self.rx_bores.append(u2s(yaw_rotate_unity(bore, yaw)))

    def solve(self, frame, grid):
        tx_position = self.grid[grid]
        rx_position = self.positions[frame]
        tx_s, rx_s = u2s(tx_position), u2s(rx_position)
        self.tx.position = P3(tx_s)
        self.tx.look_at(P3(tx_s + self.tx_bore))
        self.rx.position = P3(rx_s)
        self.rx.velocity = V3(u2s(self.velocities[frame]))
        self.rx.look_at(P3(rx_s + self.rx_bores[frame]))
        tx_offsets = element_offsets(self.scene.tx_array, self.wavelength,
                                     self.tx.orientation)
        rx_offsets = element_offsets(self.scene.rx_array, self.wavelength,
                                     self.rx.orientation)
        entries, timing = solve_links(
            self.scene, self.solver, self.options, [tx_position], [rx_position],
            tx_offsets, [rx_offsets], self.wave_number, self.config["txPowerDbm"],
            self.config["topKPaths"])
        return {"frame": frame, "antennaIndex": grid, "timing": timing, "rf": entries[0]}


# Initialized and accessed only inside the single solver process.
_solver = None


def open_solver(rf_dir, dataset, variant=None):
    global _solver
    start = perf_counter()
    _solver = LiveSolver(rf_dir, variant)
    n = dataset["numSamples"]
    # Precompute stores positions and times rounded to three decimal places.
    for key, actual in (
        ("gridPoints", _solver.grid.ravel()),
        ("samplePositions", _solver.positions[:n].ravel()),
        ("sampleVelocities", _solver.velocities[:n].ravel()),
        ("sampleTimes", _solver.times[:n]),
    ):
        expected = np.asarray(dataset[key])
        if actual.shape != expected.shape or not np.allclose(actual, expected, atol=0.00051, rtol=0):
            raise ValueError(f"Dataset {key} does not match the live scene inputs")
    return {"backend": _solver.backend, "sionnaVersion": _solver.version,
            "sceneSetupMs": (perf_counter() - start) * 1000}


def solve_frame(frame, grid):
    return _solver.solve(frame, grid)
