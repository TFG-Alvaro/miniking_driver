#!/usr/bin/env python3
from pathlib import Path
import numpy as np
import matplotlib.pyplot as plt
from rosbags.highlevel import AnyReader
from geometria_piscina import poligono_piscina, pose_desde_un_cable, polar_a_piscina

# Coge un bag con buena visibilidad de pared (puedes cambiarlo si quieres)
carpetas = sorted(Path("../bags").glob("2026-*"))
bags = sorted(carpetas[-1].glob("*_g50_*_Medium_*.bag"))
if not bags:
    bags = sorted(carpetas[-1].glob("*.bag"))
ruta_bag = bags[0]
print(f"Usando bag: {ruta_bag.name}")

# Leer todos los ecos fuertes (paredes) aplicando la correccion de angulo
rs, angs, intens = [], [], []
with AnyReader([ruta_bag]) as reader:
    for conn, _, rawdata in reader.messages():
        if conn.topic != "/sonar/scan":
            continue
        msg = reader.deserialize(rawdata, conn.msgtype)
        r = np.asarray(msg.ranges, dtype=np.float32)
        ang_pub = np.degrees(msg.angle_min + np.arange(len(r)) * msg.angle_increment)
        # CORRECCION DE TONI: angulo real = angulo publicado / 0.9 + 20
        ang_real = ang_pub / 0.9 + 20.0
        inten = np.asarray(msg.intensities, dtype=np.float32)

        # Solo ecos fuertes y fuera del ringing inicial para cazar la pared
        valido = (r > 0.65) & (r < 3.5) & np.isfinite(r) & (inten > 60.0)
        if np.any(valido):
            rs.append(r[valido])
            angs.append(ang_real[valido])
            intens.append(inten[valido])

r_all = np.concatenate(rs)
ang_all = np.concatenate(angs)
inten_all = np.concatenate(intens)

# Probar yaw_deg de 10.0 a 30.0 en pasos de 0.5 grados
yaws = np.arange(10.0, 30.5, 0.5)
borde = poligono_piscina.boundary
mejor_yaw, mejor_err = None, 1e9

for yaw in yaws:
    sx, sy, _ = pose_desde_un_cable("A", 1.050, "B", 0.930, yaw_deg=float(yaw))
    dists = []
    # Muestrear hasta 1500 puntos para ir rapido
    step = max(1, len(r_all) // 1500)
    for ri, ai in zip(r_all[::step], ang_all[::step]):
        xp, yp = polar_a_piscina(float(ri), -float(ai), sx, sy, float(yaw))
        dists.append(borde.distance(plt.matplotlib.path.Path([(xp, yp)])) if False else borde.distance(__import__("shapely.geometry", fromlist=["Point"]).Point(xp, yp)))
    med_err = float(np.median(dists))
    if med_err < mejor_err:
        mejor_err = med_err
        mejor_yaw = float(yaw)

print(f"\n>>> MEJOR YAW ESTIMADO: {mejor_yaw:.1f}° (distancia mediana a la pared: {mejor_err*100:.1f} cm)")

# Guardar grafica de comprobacion
sx, sy, _ = pose_desde_un_cable("A", 1.050, "B", 0.930, yaw_deg=mejor_yaw)
xs, ys = [], []
for ri, ai in zip(r_all, ang_all):
    xp, yp = polar_a_piscina(float(ri), -float(ai), sx, sy, mejor_yaw)
    xs.append(xp)
    ys.append(yp)

px, py = poligono_piscina.exterior.xy
plt.figure(figsize=(7, 6))
plt.plot(px, py, "k-", linewidth=2, label="Pared piscina")
plt.scatter(xs, ys, c=inten_all, s=4, cmap="viridis", alpha=0.6)
plt.plot(sx, sy, "ro", markersize=8, label=f"Sonar (yaw={mejor_yaw:.1f}°)")
plt.plot(1.955, -0.250, "c*", markersize=12, label="Boya GT")
plt.axis("equal")
plt.grid(True, alpha=0.3)
plt.legend()
plt.title(f"Ajuste de pared tras corregir ángulos — yaw = {mejor_yaw:.1f}°")
out = Path("resultados/ajuste_yaw.png")
out.parent.mkdir(parents=True, exist_ok=True)
plt.savefig(out, dpi=150, bbox_inches="tight")
print(f"Grafica guardada en: {out.resolve()}")
