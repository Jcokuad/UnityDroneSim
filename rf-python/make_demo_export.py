"""
make_demo_export.py - write a small test scene in exactly the format that
Unity's  Tools > RF > Export Sionna Scene  produces, so you can check that
Sionna works before touching Unity.

    python make_demo_export.py demo_rf
    python precompute_rf.py demo_rf --radio-maps
"""

import json
import os
import struct
import sys

import numpy as np


def write_ply(path, verts, faces):
    """Binary little-endian PLY, same layout the Unity exporter writes."""
    with open(path, "wb") as f:
        f.write(b"ply\nformat binary_little_endian 1.0\n")
        f.write(f"element vertex {len(verts)}\n".encode())
        f.write(b"property float x\nproperty float y\nproperty float z\n")
        f.write(f"element face {len(faces)}\n".encode())
        f.write(b"property list uchar int vertex_indices\nend_header\n")
        for v in verts:
            f.write(struct.pack("<3f", *v))
        for tri in faces:
            f.write(struct.pack("<B3i", 3, *tri))


def box(cx, cy, w, d, h):
    """Axis-aligned box in Sionna coordinates (Z up), base at z = 0."""
    x0, x1, y0, y1 = cx - w / 2, cx + w / 2, cy - d / 2, cy + d / 2
    v = [(x0, y0, 0), (x1, y0, 0), (x1, y1, 0), (x0, y1, 0),
         (x0, y0, h), (x1, y0, h), (x1, y1, h), (x0, y1, h)]
    f = [(0, 2, 1), (0, 3, 2), (4, 5, 6), (4, 6, 7), (0, 1, 5), (0, 5, 4),
         (1, 2, 6), (1, 6, 5), (2, 3, 7), (2, 7, 6), (3, 0, 4), (3, 4, 7)]
    return v, f


def main(out):
    os.makedirs(os.path.join(out, "meshes"), exist_ok=True)
    shapes = []
    gv = [(-100, -100, 0), (100, -100, 0), (100, 100, 0), (-100, 100, 0)]
    write_ply(os.path.join(out, "meshes", "Ground.ply"), gv, [(0, 1, 2), (0, 2, 3)])
    shapes.append(("Ground", "medium_dry_ground", 0.1))
    # Buildings: (x, y_sionna, width, depth, height)
    for i, (x, y, w, d, h) in enumerate([(-20, 25, 16, 16, 30), (25, 20, 14, 20, 22),
                                         (0, -30, 30, 10, 18)]):
        v, f = box(x, y, w, d, h)
        write_ply(os.path.join(out, "meshes", f"Building{i}.ply"), v, f)
        shapes.append((f"Building{i}", "concrete", 0.3))

    mats = sorted({(m, t) for _, m, t in shapes})
    xml = ['<scene version="2.1.0">']
    for m, t in mats:
        xml += [f'  <bsdf type="itu-radio-material" id="mat-{m}-{t}">',
                f'    <string name="type" value="{m}"/>',
                f'    <float name="thickness" value="{t}"/>', '  </bsdf>']
    for n, m, t in shapes:
        xml += [f'  <shape type="ply" id="mesh-{n}">',
                f'    <string name="filename" value="meshes/{n}.ply"/>',
                '    <boolean name="face_normals" value="true"/>',
                f'    <ref id="mat-{m}-{t}" name="bsdf"/>', '  </shape>']
    xml.append("</scene>")
    open(os.path.join(out, "scene.xml"), "w").write("\n".join(xml))

    # Flight path in Unity coordinates (x, y-up, z): a loop between buildings
    wps = [(-40, 12, -10), (0, 15, 5), (40, 12, -5), (40, 20, 45), (-40, 20, 45), (-40, 12, -10)]
    with open(os.path.join(out, "flight_path.csv"), "w") as f:
        f.write("x,y,z\n")
        for p in wps:
            f.write(",".join(str(v) for v in p) + "\n")

    # 3 x 1 x 3 antenna grid (AntennaGrid at (0, 3, -50), size (60, 0, 20)), Unity coordinates
    grid = [(x, 3.0, z) for z in (-60, -50, -40) for x in (-30, 0, 30)]
    cfg = dict(
        version=1, frequencyHz=3.5e9, bandwidthHz=20e6, txPowerDbm=30.0,
        noiseFigureDb=7.0, maxDepth=3, samplesPerSrc=1000000, maxPathsPerSrc=1000000,
        diffraction=True, refraction=True, topKPaths=5, txBatch=9,
        flightSpeed=5.0, sampleDt=0.5, waypointsFile="flight_path.csv",
        txArray=dict(rows=4, cols=4, verticalSpacing=0.5, horizontalSpacing=0.5,
                     pattern="tr38901", polarization="V"),
        rxArray=dict(rows=2, cols=2, verticalSpacing=0.5, horizontalSpacing=0.5,
                     pattern="iso", polarization="VH"),
        antennaBoresight=dict(x=0.0, y=0.25, z=1.0),
        droneArrayBoresightLocal=dict(x=0.0, y=-1.0, z=0.0),
        gridPoints=[c for p in grid for c in p],
        sceneMin=dict(x=-100.0, y=0.0, z=-100.0), sceneMax=dict(x=100.0, y=30.0, z=100.0),
        radioMapCellSize=2.0)
    json.dump(cfg, open(os.path.join(out, "rf_config.json"), "w"), indent=2)
    print(f"Demo export written to {os.path.abspath(out)}")


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else "demo_rf")
