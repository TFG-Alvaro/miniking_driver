#!/usr/bin/env python3
import sys
from pathlib import Path
import numpy as np
import matplotlib.pyplot as plt
from rosbags.highlevel import AnyReader
from geometria_piscina import (
    POSTES_PISCINA,
    poligono_piscina,
    pose_desde_un_cable,
    polar_a_piscina,
)

# Pose calculada desde los postes A y B (1 cable + yaw = 0°)
SONAR_X, SONAR_Y, YAW_DEG = pose_desde_un_cable("A", 1.050, "B", 0.930, yaw_deg=0.0)

# Coordenadas reales (Ground Truth) de los objetos en el agua
BARRA_F = (2.350, 0.392)
BOYA = (1.955, -0.250)

carpetas = sorted(Path("../bags").glob("2026-*"))
carpeta_campana = carpetas[-1]

# Por defecto abre el ensayo ganador #1 del Top 10, o el nombre que le pases por terminal
nombre_objetivo = sys.argv[1] if len(sys.argv) > 1 else "piscina_1014_g80_low45_sp220_Low_b400_r5.bag"
ruta_bag = carpeta_campana / nombre_objetivo
if not ruta_bag.exists():
    raise FileNotFoundError(f"No se encontró {ruta_bag}")

print(f"Mostrando: {ruta_bag.name} | Pose Sonar: ({SONAR_X:.3f}, {SONAR_Y:.3f}, {YAW_DEG:.1f}°)")

xs, ys, intens = [], [], []
with AnyReader([ruta_bag]) as reader:
    for conn, _, rawdata in reader.messages():
        if conn.topic == "/sonar/scan":
            msg = reader.deserialize(rawdata, conn.msgtype)
            r = np.asarray(msg.ranges, dtype=np.float32)
            ang_deg = np.degrees(msg.angle_min + np.arange(len(r)) * msg.angle_increment)
            inten = (
                np.asarray(msg.intensities, dtype=np.float32)
                if len(msg.intensities) == len(r)
                else np.ones_like(r)
            )

            # Excluimos r < 0.65 m (ringing inicial) y r > 3.0 m (rebotes largos)
            valido = (r > 0.65) & (r < 3.0) & np.isfinite(r)
            for ri, ai, ii in zip(r[valido], ang_deg[valido], inten[valido]):
                xp, yp = polar_a_piscina(float(ri), -float(ai), SONAR_X, SONAR_Y, YAW_DEG)
                xs.append(xp)
                ys.append(yp)
                intens.append(ii)

fig, ax = plt.subplots(figsize=(9, 6))
x_ext, y_ext = poligono_piscina.exterior.xy
ax.plot(x_ext, y_ext, "k-", linewidth=2, label="Pared piscina (A-P)")

zona_util = poligono_piscina.buffer(-0.10)
x_int, y_int = zona_util.exterior.xy
ax.plot(x_int, y_int, "b--", linewidth=1.1, label="Zona útil agua (-0.10 m)")

for nombre, (px, py) in POSTES_PISCINA.items():
    ax.text(px * 1.05, py * 1.05, nombre, fontsize=8, fontweight="bold", ha="center", va="center")

xs, ys, intens = np.array(xs), np.array(ys), np.array(intens)
mask = intens > 25
sc = ax.scatter(xs[mask], ys[mask], c=intens[mask], cmap="inferno", s=18, alpha=0.85, label="Ecos > 25")
plt.colorbar(sc, ax=ax, label="Intensidad eco")

ax.scatter([SONAR_X], [SONAR_Y], c="red", marker="^", s=140, zorder=5, label=f"Sonar ({SONAR_X:.3f}, {SONAR_Y:.3f})")
ax.scatter([BARRA_F[0]], [BARRA_F[1]], c="lime", marker="X", s=160, edgecolors="black", zorder=5, label="Barra F (GT)")
ax.scatter([BOYA[0]], [BOYA[1]], c="cyan", marker="X", s=160, edgecolors="black", zorder=5, label="Boya (GT)")

ax.set_aspect("equal")
ax.set_xlabel("X - Largo piscina (m)")
ax.set_ylabel("Y - Ancho piscina (m)")
ax.grid(True, alpha=0.3)
ax.legend(loc="upper left", fontsize=8)
ax.set_title(f"Ensayo óptimo #1: {ruta_bag.name}")
plt.tight_layout()
plt.savefig(f"./resultados/mapa_{ruta_bag.stem}.png", dpi=200)
plt.show()
