#!/usr/bin/env python3
"""
analizar_campana.py
===================
Procesa en lote los ensayos (.bag) de una campaña experimental del sonar
MiniKing, proyecta los ecos en el plano global de la piscina, filtra el ringing
inicial y las paredes, y evalúa la detección de cada objeto de referencia.
"""

import csv
import re
import sys
from pathlib import Path
import numpy as np
from rosbags.highlevel import AnyReader
from shapely.geometry import Point
from shapely.prepared import prep

from geometria_piscina import (
    pose_desde_un_cable,
    pose_desde_dos_cables,
    polar_a_piscina,
    obtener_zona_util_piscina,
)

# =============================================================================
# 1. CONFIGURACIÓN DE LA CAMPAÑA A ANALIZAR
# =============================================================================
BASE_BAGS = Path("../bags")
CARPETA_SALIDA = Path("./resultados")

# --- FILTRO DE AD_SPAN ---
# En modo 8-bit se pueden procesar los 1.080 bags completos
FILTRAR_AD_SPAN = None

# --- CORRECCIÓN DE ÁNGULOS PARA CAMPAÑA ANTIGUA (bug de gradianes) ---
# Para la próxima campaña (ya grabada con miniking_node.cpp corregido), pon False
CORREGIR_ANGULOS_ANTIGUOS = True

# Pose del sonar (Modo "1_CABLE" o "2_CABLES")
MODO_POSE = "1_CABLE"
if MODO_POSE == "1_CABLE":
    SONAR_X, SONAR_Y, YAW_DEG = pose_desde_un_cable("A", 1.050, "B", 0.930, yaw_deg=10.0)
else:
    SONAR_X, SONAR_Y, YAW_DEG = pose_desde_dos_cables("A", 1.080, "B", 1.040, 1.050, 0.930)

# --- OBJETOS DE REFERENCIA (Ground Truth, en metros) ---
OBJETOS_GT = {
    # "Barra_F": (2.350, 0.392),  # Excluida en campaña antigua (a ~18 cm de la pared, ROI 25 cm)
    "Boya":    (1.955, -0.250),
}

# Parámetros de filtrado físico y evaluación
R_MIN_RINGING = 0.65         # Descarta ecos a menos de 0.65 m (ringing del soporte/transductor)
R_MAX_UTIL = 3.00            # Descarta rebotes múltiples más allá de 3.00 m
MARGEN_PARED = 0.15          # Recorte de pared de 15 cm
UMBRAL_INTENSIDAD = 25.0     # Umbral para contar ecos candidatos (NO se usa para la mediana del fondo)
RADIO_ROI_OBJETO = 0.25      # Radio (m) alrededor de cada objeto GT para asociar ecos
MIN_COBERTURA_ANG_DEG = 90.0 # Mínimo arco (grados) para considerar un barrido "completo"
MIN_ECOS_POR_BARRIDO = 2     # Mínimo de ecos en un barrido para contar como detectado

ESCALA_DB = 80.0 / 255.0     # Conversión de cuentas 0-255 a dB reales (0-80 dB)

PATRON_NOMBRE = re.compile(
    r"piscina_(?P<idx>\d+)_g(?P<gain>\d+)_low(?P<ad_low>\d+)_sp(?P<ad_span>\d+)_"
    r"(?P<res>[A-Za-z]+)_b(?P<bins>\d+)_r(?P<range>\d+)(?:_rep(?P<rep>\d+))?\.bag$"
)


# =============================================================================
# 2. PREPARACIÓN DE GEOMETRÍA Y FUNCIONES AUXILIARES
# =============================================================================
def construir_poligono_valido():
    rois = {
        nombre: Point(coords).buffer(RADIO_ROI_OBJETO)
        for nombre, coords in OBJETOS_GT.items()
    }
    zona = obtener_zona_util_piscina(objetos_roi=rois, margen_pared=MARGEN_PARED)
    return prep(zona)


def seleccionar_campana():
    carpetas = sorted([d for d in BASE_BAGS.iterdir() if d.is_dir()])
    if not carpetas:
        raise FileNotFoundError(f"No se encontraron carpetas en {BASE_BAGS.resolve()}")

    if len(sys.argv) > 1:
        filtro = sys.argv[1]
        coincidencias = [d for d in carpetas if d.name.startswith(filtro)]
        if not coincidencias:
            disponibles = ", ".join(d.name for d in carpetas)
            raise FileNotFoundError(f"Sin coincidencias para '{filtro}'. Disponibles: {disponibles}")
        return coincidencias[-1]
    return carpetas[-1]


def procesar_un_bag(ruta_bag, zona_preparada):
    # Guardamos TODAS las muestras en rango/zona (incluidas inten <= 25) para la mediana del fondo
    xs, ys, intens, bids = [], [], [], []
    n_scans = 0
    info_barridos = {}
    t0 = None
    barrido_id = 0
    sentido_prev = None
    ang_prev = None

    with AnyReader([ruta_bag]) as reader:
        for conn, ts_ns, rawdata in reader.messages():
            if conn.topic != "/sonar/scan":
                continue
            n_scans += 1
            if t0 is None:
                t0 = ts_ns
            t_rel = (ts_ns - t0) * 1e-9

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

            # Detectar cambio de sentido en el barrido
            ang_centro = float(np.mean(ang_deg))
            if ang_prev is not None:
                delta = ang_centro - ang_prev
                if abs(delta) > 0.01:
                    sentido_actual = 1 if delta > 0 else -1
                    if sentido_prev is not None and sentido_actual != sentido_prev:
                        barrido_id += 1
                    sentido_prev = sentido_actual
            ang_prev = ang_centro

            if barrido_id not in info_barridos:
                info_barridos[barrido_id] = {
                    "t_ini": t_rel, "t_fin": t_rel, "n_scans": 0,
                    "ang_min": ang_centro, "ang_max": ang_centro,
                }
            b = info_barridos[barrido_id]
            b["t_fin"] = t_rel
            b["n_scans"] += 1
            b["ang_min"] = min(b["ang_min"], ang_centro)
            b["ang_max"] = max(b["ang_max"], ang_centro)

            # Sin filtro por UMBRAL_INTENSIDAD aquí: conservamos todas las muestras para el fondo
            valido = (r > R_MIN_RINGING) & (r < R_MAX_UTIL) & np.isfinite(r)
            for ri, ai, ii in zip(r[valido], ang_deg[valido], inten[valido]):
                xp, yp = polar_a_piscina(float(ri), -float(ai), SONAR_X, SONAR_Y, YAW_DEG)
                if zona_preparada.contains(Point(xp, yp)):
                    xs.append(xp)
                    ys.append(yp)
                    intens.append(float(ii))
                    bids.append(barrido_id)

    return (
        n_scans,
        info_barridos,
        np.array(bids, dtype=np.int32),
        np.array(xs, dtype=np.float32),
        np.array(ys, dtype=np.float32),
        np.array(intens, dtype=np.float32),
    )


# =============================================================================
# 3. EJECUCIÓN EN LOTE SOBRE TODA LA CAMPAÑA
# =============================================================================
def main():
    ruta_campana = seleccionar_campana()
    archivos_bag = sorted(ruta_campana.glob("*.bag"))
    if not archivos_bag:
        raise FileNotFoundError(f"No hay .bag en {ruta_campana.resolve()}")

    CARPETA_SALIDA.mkdir(parents=True, exist_ok=True)
    sufijo = f"_sp{FILTRAR_AD_SPAN}" if FILTRAR_AD_SPAN is not None else ""
    csv_salida = CARPETA_SALIDA / f"resultados_{ruta_campana.name}{sufijo}.csv"
    zona_preparada = construir_poligono_valido()

    print(f"=== ANALIZANDO CAMPAÑA: {ruta_campana.name} ({len(archivos_bag)} archivos) ===")
    print(f"Filtro ad_span: {FILTRAR_AD_SPAN if FILTRAR_AD_SPAN is not None else 'Ninguno (todos)'}")
    print(f"Corrección ángulos antiguos: {CORREGIR_ANGULOS_ANTIGUOS}")
    print(f"Pose Sonar: ({SONAR_X:.3f}, {SONAR_Y:.3f}, {YAW_DEG:.1f}°) | Margen pared: {MARGEN_PARED} m")
    print(f"Objetos GT: {OBJETOS_GT if OBJETOS_GT else 'Ninguno (piscina vacía)'}\n")

    columnas = [
        "idx", "archivo", "gain", "ad_low", "ad_span", "resolution", "bins", "range_scale",
        "barrido_id", "duracion_s", "cobertura_ang_deg",
        "n_scans", "ecos_totales", "ruido_fondo_ecos", "ruido_fondo_mediana", "ruido_fondo_p95"
    ]
    for nombre_obj in OBJETOS_GT:
        columnas.extend([
            f"{nombre_obj}_detectado",
            f"{nombre_obj}_n_ecos",
            f"{nombre_obj}_inten_max",
            f"{nombre_obj}_inten_media",
            f"{nombre_obj}_error_pos_m",
            f"{nombre_obj}_snr_db",
        ])

    with open(csv_salida, "w", newline="", encoding="utf-8") as f_csv:
        writer = csv.DictWriter(f_csv, fieldnames=columnas)
        writer.writeheader()

        total = len(archivos_bag)
        procesados = 0
        for i, ruta_bag in enumerate(archivos_bag, start=1):
            m = PATRON_NOMBRE.match(ruta_bag.name)
            if not m:
                continue
            meta = m.groupdict()

            if FILTRAR_AD_SPAN is not None and int(meta["ad_span"]) != FILTRAR_AD_SPAN:
                continue

            procesados += 1
            n_scans, info_barridos, bids, xs, ys, intens = procesar_un_bag(ruta_bag, zona_preparada)

            # Filtrar solo barridos completos (arco >= MIN_COBERTURA_ANG_DEG)
            barridos_validos = [
                bid for bid, info in info_barridos.items()
                if (info["ang_max"] - info["ang_min"]) >= MIN_COBERTURA_ANG_DEG
            ]

            for bid in barridos_validos:
                mask = (bids == bid)
                n_muestras = int(np.sum(mask))

                xb = xs[mask] if n_muestras > 0 else np.array([], dtype=np.float32)
                yb = ys[mask] if n_muestras > 0 else np.array([], dtype=np.float32)
                ib = intens[mask] if n_muestras > 0 else np.array([], dtype=np.float32)

                # Ecos sobre el umbral de intensidad (solo para detección/conteo)
                mask_eco = (ib > UMBRAL_INTENSIDAD) if n_muestras > 0 else np.array([], dtype=bool)
                ecos_totales = int(np.sum(mask_eco))

                info = info_barridos[bid]
                duracion_s = round(info["t_fin"] - info["t_ini"], 2)
                cobertura_ang = round(info["ang_max"] - info["ang_min"], 1)

                mascara_objetos_todas = np.zeros(n_muestras, dtype=bool)
                metricas_obj = {}

                for nombre_obj, (ox, oy) in OBJETOS_GT.items():
                    if n_muestras > 0:
                        distancias = np.hypot(xb - ox, yb - oy)
                        en_roi_todas = distancias <= RADIO_ROI_OBJETO
                        mascara_objetos_todas |= en_roi_todas
                        en_roi_eco = en_roi_todas & mask_eco
                        n_obj = int(np.sum(en_roi_eco))
                    else:
                        en_roi_eco = np.array([], dtype=bool)
                        n_obj = 0

                    if n_obj > 0:
                        int_obj = ib[en_roi_eco]
                        x_est = float(np.average(xb[en_roi_eco], weights=int_obj))
                        y_est = float(np.average(yb[en_roi_eco], weights=int_obj))
                        err_pos = round(float(np.hypot(x_est - ox, y_est - oy)), 4)
                        int_max = round(float(np.max(int_obj)), 2)
                        int_med = round(float(np.mean(int_obj)), 2)
                    else:
                        err_pos, int_max, int_med = "", 0.0, 0.0

                    metricas_obj[nombre_obj] = (n_obj, int_max, int_med, err_pos)

                # Mediana y p95 del fondo con TODAS las muestras fuera de los ROIs (incluidas inten <= 25)
                int_ruido = ib[~mascara_objetos_todas] if n_muestras > 0 else np.array([], dtype=np.float32)
                ruido_ecos = int(len(int_ruido))
                ruido_mediana = round(float(np.median(int_ruido)), 2) if ruido_ecos > 0 else 0.0
                ruido_p95 = round(float(np.percentile(int_ruido, 95)), 2) if ruido_ecos > 0 else 0.0

                fila = {
                    "idx": int(meta["idx"]),
                    "archivo": ruta_bag.name,
                    "gain": int(meta["gain"]),
                    "ad_low": int(meta["ad_low"]),
                    "ad_span": int(meta["ad_span"]),
                    "resolution": meta["res"],
                    "bins": int(meta["bins"]),
                    "range_scale": int(meta["range"]),
                    "barrido_id": int(bid),
                    "duracion_s": duracion_s,
                    "cobertura_ang_deg": cobertura_ang,
                    "n_scans": info["n_scans"],
                    "ecos_totales": ecos_totales,
                    "ruido_fondo_ecos": ruido_ecos,
                    "ruido_fondo_mediana": ruido_mediana,
                    "ruido_fondo_p95": ruido_p95,
                }

                for nombre_obj in OBJETOS_GT:
                    n_obj, int_max, int_med, err_pos = metricas_obj[nombre_obj]
                    # SNR en dB reales: escala 0-255 -> 0-80 dB
                    snr_db = round((int_max - ruido_mediana) * ESCALA_DB, 2) if n_obj > 0 else 0.0
                    fila[f"{nombre_obj}_detectado"] = 1 if n_obj >= MIN_ECOS_POR_BARRIDO else 0
                    fila[f"{nombre_obj}_n_ecos"] = n_obj
                    fila[f"{nombre_obj}_inten_max"] = int_max
                    fila[f"{nombre_obj}_inten_media"] = int_med
                    fila[f"{nombre_obj}_error_pos_m"] = err_pos
                    fila[f"{nombre_obj}_snr_db"] = snr_db

                writer.writerow(fila)

            if procesados % 50 == 0 or i == total:
                print(f"[{procesados} procesados | {i}/{total}] {ruta_bag.name} | Barridos válidos: {len(barridos_validos)}/{len(info_barridos)}")

    print(f"\n=== ANÁLISIS COMPLETADO ({procesados} bags) ===")
    print(f"Resultados guardados en: {csv_salida.resolve()}")


if __name__ == "__main__":
    main()