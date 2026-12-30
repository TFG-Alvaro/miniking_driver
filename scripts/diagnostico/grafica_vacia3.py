#!/usr/bin/env python3
"""
grafica_vacia3.py
=================
Representa los ecos en Rango (m) vs Azimut (deg) para g65 y g80 (sp100)
y marca la posicion teorica de Vacia_3 y Boya para diagnosticar el origen
de los falsos positivos en Vacia_3.
"""

import re
from pathlib import Path
import numpy as np
import matplotlib.pyplot as plt
from rosbags.highlevel import AnyReader
from geometria_piscina import pose_desde_un_cable

SONAR_X, SONAR_Y, YAW_DEG = pose_desde_un_cable("A", 1.050, "B", 0.930, yaw_deg=0.0)
BOYA = (1.955, -0.250)
VACIA_3 = (1.20, -0.60)

R_MIN, R_MAX = 0.65, 3.0
UMBRAL_INTEN = 25.0
MAX_BAGS_POR_GAIN = 20  # Para que sea rapido y legible


def xy_a_rango_azimut(x, y):
    dx = x - SONAR_X
    dy = y - SONAR_Y
    r = np.hypot(dx, dy)
    az = -np.degrees(np.arctan2(dy, dx)) + YAW_DEG
    return r, az


def cargar_ecos(bags):
    az_list, r_list, i_list = [], [], []
    for ruta in bags:
        with AnyReader([ruta]) as reader:
            for conn, _, rawdata in reader.messages():
                if conn.topic != "/sonar/scan":
                    continue
                msg = reader.deserialize(rawdata, conn.msgtype)
                r = np.asarray(msg.ranges, dtype=np.float32)
                ang_deg = np.degrees(msg.angle_min + np.arange(len(r)) * msg.angle_increment)
                inten = (
                    np.asarray(msg.intensities, dtype=np.float32)
                    if len(msg.intensities) == len(r)
                    else np.ones_like(r)
                )
                valido = (r > R_MIN) & (r < R_MAX) & np.isfinite(r) & (inten > UMBRAL_INTEN)
                if np.any(valido):
                    az_list.append(ang_deg[valido])
                    r_list.append(r[valido])
                    i_list.append(inten[valido])
    if not az_list:
        return np.array([]), np.array([]), np.array([])
    return np.concatenate(az_list), np.concatenate(r_list), np.concatenate(i_list)


def main():
    carpeta = sorted(Path("../bags").glob("2026-*"))[-1]
    bags_todos = sorted(carpeta.glob("*.bag"))

    r_boya, az_boya = xy_a_rango_azimut(*BOYA)
    r_v3, az_v3 = xy_a_rango_azimut(*VACIA_3)

    fig, axes = plt.subplots(1, 2, figsize=(13, 5), sharey=True)
    for ax, g in zip(axes, [65, 80]):
        bags_g = [
            b for b in bags_todos
            if f"_g{g}_" in b.name and "_sp100_" in b.name
        ][:MAX_BAGS_POR_GAIN]
        az, r, inten = cargar_ecos(bags_g)
        sc = ax.scatter(az, r, c=inten, s=2, cmap="viridis", alpha=0.5, vmin=25, vmax=255)
        ax.scatter([az_v3], [r_v3], c="red", s=120, marker="x", linewidths=2.5, label=f"Vacia_3 ({r_v3:.2f} m, {az_v3:.1f}°)")
        ax.scatter([az_boya], [r_boya], c="cyan", s=100, marker="o", edgecolors="black", label=f"Boya ({r_boya:.2f} m, {az_boya:.1f}°)")
        ax.axhline(r_v3, color="red", linestyle="--", alpha=0.4)
        ax.set_title(f"g{g} (sp100) — {len(bags_g)} bags")
        ax.set_xlabel("Azimut (grados)")
        ax.grid(True, alpha=0.3)
        ax.legend(loc="upper right", fontsize=8)

    axes[0].set_ylabel("Rango (m)")
    fig.colorbar(sc, ax=axes, label="Intensidad (0-255)")
    plt.tight_layout()
    salida = Path("resultados/diagnostico_vacia3_rango_azimut.png")
    salida.parent.mkdir(parents=True, exist_ok=True)
    plt.savefig(salida, dpi=150)
    print(f"Grafica guardada en: {salida.resolve()}")
    plt.show()


if __name__ == "__main__":
    main()
