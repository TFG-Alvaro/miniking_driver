#!/usr/bin/env python3
"""
prueba_zonas_vacias.py
======================
Evalúa el criterio de detección en zonas vacías del agua (sin objetos GT)
para cuantificar la tasa de falsos positivos frente a los objetos de referencia,
probando distintas combinaciones de MIN_ECOS_DET y umbral de SNR en dB reales.
"""

import re
from pathlib import Path
import numpy as np
import pandas as pd
from rosbags.highlevel import AnyReader
from shapely.geometry import Point
from shapely.prepared import prep
from geometria_piscina import (
    poligono_piscina,
    pose_desde_un_cable,
    polar_a_piscina,
)

# --- FILTRO DE AD_SPAN ---
FILTRAR_AD_SPAN = None

# --- CORRECCIÓN DE ÁNGULOS PARA CAMPAÑA ANTIGUA (bug de gradianes) ---
CORREGIR_ANGULOS_ANTIGUOS = True

# Pose del sonar y Ground Truth
SONAR_X, SONAR_Y, YAW_DEG = pose_desde_un_cable("A", 1.050, "B", 0.930, yaw_deg=10.0)
OBJETOS_GT = {
    # "Barra_F": (2.350, 0.392),  # Excluida en campaña antigua (a ~18 cm de la pared)
    "Boya":    (1.955, -0.250),
}

# Parámetros geométricos y de detección
MARGEN_PARED = 0.15
RADIO_ROI = 0.25
R_MIN, R_MAX = 0.65, 3.0
MIN_ECOS_DET = 1             # Base permisiva para guardar todos los datos antes de barrer umbrales
UMBRAL_INTEN = 25.0          # Umbral para contar ecos candidatos (NO para la mediana del fondo)
MIN_COBERTURA_ANG_DEG = 90.0 # Solo barridos completos (igual que analizar_campana.py)
ESCALA_DB = 80.0 / 255.0     # Conversión de cuentas 0-255 a dB reales (0-80 dB)

# Zonas de agua vacía (dentro de la zona barrida y lejos de paredes y objetos GT)
ZONAS_VACIAS = {
    "Vacia_1": (1.20, 0.60),
    "Vacia_2": (1.20, 0.00),
    "Vacia_3": (1.20, -0.60),
    "Vacia_4": (1.60, 0.70),
    "Vacia_5": (1.50, 0.10),
    "Vacia_6": (1.60, -0.50),
}

LIMITE_BAGS = None


def parse_params(nombre_archivo: str):
    m_gain = re.search(r"_g(\d+)_", nombre_archivo)
    m_span = re.search(r"_sp(\d+)_", nombre_archivo)
    m_res = re.search(r"_(Low|Medium|High)_", nombre_archivo)
    return (
        int(m_gain.group(1)) if m_gain else -1,
        int(m_span.group(1)) if m_span else -1,
        m_res.group(1) if m_res else "Unknown",
    )


def evaluar_roi(pts_x, pts_y, pts_i, centro, fondo_mediana):
    if len(pts_x) == 0:
        return 0, 0, 0.0, 0.0
    dist = np.hypot(pts_x - centro[0], pts_y - centro[1])
    en_roi = (dist <= RADIO_ROI) & (pts_i > UMBRAL_INTEN)
    n_ecos = int(np.sum(en_roi))
    if n_ecos >= MIN_ECOS_DET:
        inten_max = float(np.max(pts_i[en_roi]))
        # SNR en dB reales (0-255 -> 0-80 dB)
        snr_db = (inten_max - fondo_mediana) * ESCALA_DB
        return 1, n_ecos, inten_max, snr_db
    return 0, n_ecos, 0.0, 0.0


def main():
    carpetas = sorted(Path("../bags").glob("2026-*"))
    carpeta_campana = carpetas[-1]
    bags = sorted(carpeta_campana.glob("*.bag"))
    if LIMITE_BAGS is not None:
        bags = bags[:LIMITE_BAGS]

    zona_util = poligono_piscina.buffer(-MARGEN_PARED)
    minx, miny, maxx, maxy = zona_util.bounds
    zona_util_prep = prep(zona_util)

    filas = []
    procesados = 0
    for k, ruta_bag in enumerate(bags, start=1):
        gain, ad_span, res = parse_params(ruta_bag.name)
        if FILTRAR_AD_SPAN is not None and ad_span != FILTRAR_AD_SPAN:
            continue

        procesados += 1
        barrido_id = 0
        sentido_prev = None
        ang_prev = None
        por_barrido = {}
        info_barridos = {}

        with AnyReader([ruta_bag]) as reader:
            for conn, _, rawdata in reader.messages():
                if conn.topic != "/sonar/scan":
                    continue
                msg = reader.deserialize(rawdata, conn.msgtype)
                r = np.asarray(msg.ranges, dtype=np.float32)
                ang_deg = np.degrees(msg.angle_min + np.arange(len(r)) * msg.angle_increment)
                if CORREGIR_ANGULOS_ANTIGUOS:
                    ang_deg = ang_deg / 0.9 + 20.0

                inten = (
                    np.asarray(msg.intensities, dtype=np.float32)
                    if len(msg.intensities) == len(r)
                    else np.ones_like(r)
                )

                ang_centro = float(np.mean(ang_deg))
                if ang_prev is not None:
                    delta = ang_centro - ang_prev
                    if abs(delta) > 0.01:
                        sentido_actual = 1 if delta > 0 else -1
                        if sentido_prev is not None and sentido_actual != sentido_prev:
                            barrido_id += 1
                        sentido_prev = sentido_actual
                ang_prev = ang_centro

                if barrido_id not in por_barrido:
                    por_barrido[barrido_id] = []
                    info_barridos[barrido_id] = {"ang_min": ang_centro, "ang_max": ang_centro}
                else:
                    info_barridos[barrido_id]["ang_min"] = min(info_barridos[barrido_id]["ang_min"], ang_centro)
                    info_barridos[barrido_id]["ang_max"] = max(info_barridos[barrido_id]["ang_max"], ang_centro)

                # Sin filtro por UMBRAL_INTEN aquí: guardamos todas las muestras para la mediana del fondo
                valido = (r > R_MIN) & (r < R_MAX) & np.isfinite(r)
                if not np.any(valido):
                    continue

                for ri, ai, ii in zip(r[valido], ang_deg[valido], inten[valido]):
                    xp, yp = polar_a_piscina(float(ri), -float(ai), SONAR_X, SONAR_Y, YAW_DEG)
                    if minx <= xp <= maxx and miny <= yp <= maxy and zona_util_prep.contains(Point(xp, yp)):
                        por_barrido[barrido_id].append((xp, yp, float(ii)))

        # Evaluar solo barridos completos (arco >= MIN_COBERTURA_ANG_DEG)
        for bid, pts in por_barrido.items():
            info = info_barridos[bid]
            if (info["ang_max"] - info["ang_min"]) < MIN_COBERTURA_ANG_DEG:
                continue

            if len(pts) > 0:
                arr = np.asarray(pts, dtype=np.float32)
                xs, ys, is_ = arr[:, 0], arr[:, 1], arr[:, 2]
                fondo_mediana = float(np.median(is_))
            else:
                xs = np.array([], dtype=np.float32)
                ys = np.array([], dtype=np.float32)
                is_ = np.array([], dtype=np.float32)
                fondo_mediana = 0.0

            fila = {
                "archivo": ruta_bag.name,
                "gain": gain,
                "ad_span": ad_span,
                "resolution": res,
                "barrido_id": bid,
                "fondo_mediana": fondo_mediana,
            }

            for nom, pos in OBJETOS_GT.items():
                det, n, imax, snr_db = evaluar_roi(xs, ys, is_, pos, fondo_mediana)
                fila[f"{nom}_det"] = det
                fila[f"{nom}_n"] = n
                fila[f"{nom}_snr_db"] = snr_db

            for nom, pos in ZONAS_VACIAS.items():
                det, n, imax, snr_db = evaluar_roi(xs, ys, is_, pos, fondo_mediana)
                fila[f"{nom}_det"] = det
                fila[f"{nom}_n"] = n
                fila[f"{nom}_snr_db"] = snr_db

            filas.append(fila)

        if procesados % 50 == 0 or k == len(bags):
            print(f"[{procesados} procesados | {k}/{len(bags)}] {ruta_bag.name}")

    df = pd.DataFrame(filas)
    print(f"\nTotal barridos completos evaluados: {len(df)} (de {procesados} bags)")
    if len(df) == 0:
        return

    print("\n=== BARRIDO DE UMBRALES (GT vs FALSOS POSITIVOS, SNR en dB reales) ===")
    zonas_v = list(ZONAS_VACIAS.keys())
    resultados = []
    for min_ecos in [1, 3, 5]:
        for min_snr_db in [0.0, 5.0, 10.0, 15.0, 20.0]:
            fila_res = {"min_ecos": min_ecos, "min_snr_db": min_snr_db}
            for nom in OBJETOS_GT:
                det_pct = ((df[f"{nom}_n"] >= min_ecos) & (df[f"{nom}_snr_db"] >= min_snr_db)).mean() * 100
                fila_res[f"{nom}_%"] = round(det_pct, 1)
            fp_todas = [
                ((df[f"{z}_n"] >= min_ecos) & (df[f"{z}_snr_db"] >= min_snr_db)).mean() * 100
                for z in zonas_v
            ]
            fp_v3 = ((df["Vacia_3_n"] >= min_ecos) & (df["Vacia_3_snr_db"] >= min_snr_db)).mean() * 100
            fila_res["FP_media_%"] = round(float(np.mean(fp_todas)), 1)
            fila_res["Vacia_3_%"] = round(fp_v3, 1)
            resultados.append(fila_res)

    print(pd.DataFrame(resultados).to_string(index=False))


if __name__ == "__main__":
    main()