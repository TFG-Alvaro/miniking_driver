#!/usr/bin/env python3
"""
ver_un_barrido.py
=================
Separa los mensajes /sonar/scan de un .bag por barrido_id usando el timestamp
y el cambio de sentido del ángulo, e imprime/grafica un solo barrido encima
de las paredes de la piscina y los objetos GT.
"""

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

# Coordenadas reales (Ground Truth)
BARRA_F = (2.350, 0.392)
BOYA = (1.955, -0.250)

# Elegir campaña y archivo
carpetas = sorted(Path("../bags").glob("2026-*"))
carpeta_campana = carpetas[-1]
nombre_objetivo = sys.argv[1] if len(sys.argv) > 1 else "piscina_1014_g80_low45_sp220_Low_b400_r5.bag"
BARRIDO_A_VER = int(sys.argv[2]) if len(sys.argv) > 2 else 0

ruta_bag = carpeta_campana / nombre_objetivo
if not ruta_bag.exists():
    raise FileNotFoundError(f"No se encontró {ruta_bag}")

print(f"Analizando: {ruta_bag.name}")

# 1. Leer todos los /sonar/scan guardando timestamp y ángulo medio de cada mensaje
t0 = None
barrido_id = 0
sentido_prev = None
ang_prev = None

# Lista de tuplas: (barrido_id, t_rel, xp, yp, intensidad)
puntos = []
info_barridos = {}

with AnyReader([ruta_bag]) as reader:
    for conn, ts_ns, rawdata in reader.messages():
        if conn.topic != "/sonar/scan":
            continue

        if t0 is None:
            t0 = ts_ns
        t_rel = (ts_ns - t0) * 1e-9  # segundos desde el primer scan

        msg = reader.deserialize(rawdata, conn.msgtype)
        r = np.asarray(msg.ranges, dtype=np.float32)
        ang_deg = np.degrees(msg.angle_min + np.arange(len(r)) * msg.angle_increment)
        inten = (
            np.asarray(msg.intensities, dtype=np.float32)
            if len(msg.intensities) == len(r)
            else np.ones_like(r)
        )

        # Detectar cambio de sentido usando el ángulo central del mensaje
        ang_centro = float(np.mean(ang_deg))
        if ang_prev is not None:
            delta = ang_centro - ang_prev
            if abs(delta) > 0.01:  # evita ruido si repite ángulo
                sentido_actual = 1 if delta > 0 else -1
                if sentido_prev is not None and sentido_actual != sentido_prev:
                    barrido_id += 1
                sentido_prev = sentido_actual
        ang_prev = ang_centro

        # Guardar estadísticas de cada barrido
        if barrido_id not in info_barridos:
            info_barridos[barrido_id] = {"t_ini": t_rel, "t_fin": t_rel, "n_scans": 0, "ang_min": ang_centro, "ang_max": ang_centro}
        b = info_barridos[barrido_id]
        b["t_fin"] = t_rel
        b["n_scans"] += 1
        b["ang_min"] = min(b["ang_min"], ang_centro)
        b["ang_max"] = max(b["ang_max"], ang_centro)

        valido = (r > 0.65) & (r < 3.0) & np.isfinite(r)
        for ri, ai, ii in zip(r[valido], ang_deg[valido], inten[valido]):
            xp, yp = polar_a_piscina(float(ri), -float(ai), SONAR_X, SONAR_Y, YAW_DEG)
            puntos.append((barrido_id, t_rel, xp, yp, float(ii)))

print(f"\nBarridos detectados: {len(info_barridos)}")
for bid, b in info_barridos.items():
    print(
        f"  Barrido {bid}: t=[{b['t_ini']:.2f}s .. {b['t_fin']:.2f}s] | "
        f"scans={b['n_scans']} | ang=[{b['ang_min']:.1f}°, {b['ang_max']:.1f}°]"
    )

if BARRIDO_A_VER not in info_barridos:
    print(f"\nAviso: barrido {BARRIDO_A_VER} no existe, mostrando barrido 0.")
    BARRIDO_A_VER = 0

# 2. Filtrar SOLO los puntos del barrido elegido
pts_b = np.array([p for p in puntos if p[0] == BARRIDO_A_VER and p[4] > 25])

fig, ax = plt.subplots(figsize=(9, 6))
x_ext, y_ext = poligono_piscina.exterior.xy
ax.plot(x_ext, y_ext, "k-", linewidth=2, label="Pared piscina (A-P)")

zona_util = poligono_piscina.buffer(-0.15)
x_int, y_int = zona_util.exterior.xy
ax.plot(x_int, y_int, "b--", linewidth=1.1, label="Zona útil agua (-0.15 m)")

for nombre, (px, py) in POSTES_PISCINA.items():
    ax.text(px * 1.05, py * 1.05, nombre, fontsize=8, fontweight="bold", ha="center", va="center")

if len(pts_b) > 0:
    sc = ax.scatter(pts_b[:, 2], pts_b[:, 3], c=pts_b[:, 4], cmap="inferno", s=22, alpha=0.9, label=f"Ecos barrido {BARRIDO_A_VER} (>25)")
    plt.colorbar(sc, ax=ax, label="Intensidad eco")

ax.scatter([SONAR_X], [SONAR_Y], c="red", marker="^", s=140, zorder=5, label=f"Sonar ({SONAR_X:.3f}, {SONAR_Y:.3f})")
ax.scatter([BARRA_F[0]], [BARRA_F[1]], c="lime", marker="X", s=160, edgecolors="black", zorder=5, label="Barra F (GT)")
ax.scatter([BOYA[0]], [BOYA[1]], c="cyan", marker="X", s=160, edgecolors="black", zorder=5, label="Boya (GT)")

# dibujo los circulos GT para ver qué ecos entran dentro
ax.add_patch(plt.Circle(BARRA_F, 0.25, color="lime", fill=False, linestyle="--", linewidth=1.2, label="ROI 0.25 m"))
ax.add_patch(plt.Circle(BOYA, 0.25, color="cyan", fill=False, linestyle="--", linewidth=1.2))

ax.set_aspect("equal")
ax.set_xlabel("X - Largo piscina (m)")
ax.set_ylabel("Y - Ancho piscina (m)")
ax.grid(True, alpha=0.3)
ax.legend(loc="upper left", fontsize=8)
ax.set_title(f"Barrido #{BARRIDO_A_VER} | {ruta_bag.name}")
plt.tight_layout()
#guargo la imagen para comprobar
plt.savefig(f"./resultados/barrido_{BARRIDO_A_VER}_{ruta_bag.stem}.png", dpi=200)
plt.show()