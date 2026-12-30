#!/usr/bin/env python3
from pathlib import Path
import numpy as np
import matplotlib.pyplot as plt
from rosbags.highlevel import AnyReader
from geometria_piscina import poligono_piscina, pose_desde_un_cable, polar_a_piscina

YAW_DEG = 10.0
SX, SY, _ = pose_desde_un_cable("A", 1.050, "B", 0.930, yaw_deg=YAW_DEG)
BOYA_GT = (1.955, -0.250)

carpetas = sorted(Path("../bags").glob("2026-*"))
bags_g80 = sorted(carpetas[-1].glob("*_g80_*_High_*.bag"))
if not bags_g80:
    bags_g80 = sorted(carpetas[-1].glob("*_g80_*.bag"))
ruta_bag = bags_g80[0]
print(f"Usando: {ruta_bag.name}")

xs, ys, inten_list = [], [], []
with AnyReader([ruta_bag]) as reader:
    for conn, _, rawdata in reader.messages():
        if conn.topic != "/sonar/scan":
            continue
        msg = reader.deserialize(rawdata, conn.msgtype)
        r = np.asarray(msg.ranges, dtype=np.float32)
        ang_pub = np.degrees(msg.angle_min + np.arange(len(r)) * msg.angle_increment)
        ang_real = ang_pub / 0.9 + 20.0
        inten = np.asarray(msg.intensities, dtype=np.float32)
        valido = (r > 0.65) & (r < 3.0) & np.isfinite(r) & (inten > 25.0)
        for ri, ai, ii in zip(r[valido], ang_real[valido], inten[valido]):
            xp, yp = polar_a_piscina(float(ri), -float(ai), SX, SY, YAW_DEG)
            xs.append(xp); ys.append(yp); inten_list.append(float(ii))

px, py = poligono_piscina.exterior.xy
plt.figure(figsize=(8, 7))
plt.plot(px, py, "k-", linewidth=2, label="Pared piscina")
sc = plt.scatter(xs, ys, c=inten_list, s=6, cmap="viridis", alpha=0.7)
plt.colorbar(sc, label="Intensidad (0-255)")
plt.plot(SX, SY, "ro", markersize=8, label=f"Sonar (yaw={YAW_DEG}°)")
plt.plot(*BOYA_GT, "c*", markersize=14, label="Boya GT (1.955, -0.250)")
circ = plt.Circle(BOYA_GT, 0.25, color="cyan", fill=False, linewidth=2, linestyle="--", label="ROI 25 cm")
plt.gca().add_patch(circ)
plt.xlim(0.8, 2.8); plt.ylim(-1.2, 1.0)
plt.gca().set_aspect("equal")
plt.grid(True, alpha=0.3); plt.legend()
plt.title(f"Zoom Boya en g80 — {ruta_bag.name}")
out = Path("resultados/ver_boya_g80.png")
out.parent.mkdir(parents=True, exist_ok=True)
plt.savefig(out, dpi=150, bbox_inches="tight")
print(f"Guardado en: {out.resolve()}")
