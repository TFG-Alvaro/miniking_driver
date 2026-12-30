#!/usr/bin/env python3
from pathlib import Path
import numpy as np
from rosbags.highlevel import AnyReader
from geometria_piscina import pose_desde_un_cable, polar_a_piscina

YAW_DEG = 10.0
SX, SY, _ = pose_desde_un_cable("A", 1.050, "B", 0.930, yaw_deg=YAW_DEG)
BOYA_GT = np.array([1.955, -0.250])

carpetas = sorted(Path("../bags").glob("2026-*"))
for r_tag in ["_r3.bag", "_r5.bag"]:
    bags = sorted(carpetas[-1].glob(f"*_g80_*_High_b200{r_tag}"))
    if not bags:
        bags = sorted(carpetas[-1].glob(f"*_g80_*{r_tag}"))
    ruta = bags[0]
    xs, ys, is_ = [], [], []
    with AnyReader([ruta]) as reader:
        for conn, _, rawdata in reader.messages():
            if conn.topic != "/sonar/scan":
                continue
            msg = reader.deserialize(rawdata, conn.msgtype)
            r = np.asarray(msg.ranges, dtype=np.float32)
            ang = np.degrees(msg.angle_min + np.arange(len(r)) * msg.angle_increment) / 0.9 + 20.0
            inten = np.asarray(msg.intensities, dtype=np.float32)
            val = (r > 0.65) & (r < 3.0) & np.isfinite(r) & (inten > 60.0)
            for ri, ai, ii in zip(r[val], ang[val], inten[val]):
                xp, yp = polar_a_piscina(float(ri), -float(ai), SX, SY, YAW_DEG)
                if np.hypot(xp - BOYA_GT[0], yp - BOYA_GT[1]) < 0.50:
                    xs.append(xp); ys.append(yp); is_.append(float(ii))
    if xs:
        cx = float(np.average(xs, weights=is_))
        cy = float(np.average(ys, weights=is_))
        dx, dy = cx - BOYA_GT[0], cy - BOYA_GT[1]
        dist_gt = float(np.hypot(BOYA_GT[0] - SX, BOYA_GT[1] - SY))
        dist_est = float(np.hypot(cx - SX, cy - SY))
        print(f"{ruta.name}")
        print(f"  Centroide boya: ({cx:.3f}, {cy:.3f}) | GT: ({BOYA_GT[0]:.3f}, {BOYA_GT[1]:.3f})")
        print(f"  Desfase (dx, dy): ({dx*100:+.1f} cm, {dy*100:+.1f} cm) | Radial: {(dist_est - dist_gt)*100:+.1f} cm\n")
    else:
        print(f"{ruta.name}: sin ecos > 60 cerca de la boya\n")
