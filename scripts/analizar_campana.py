#!/usr/bin/env python3
"""
analizar_campana.py
===================
Procesa en lote los 1.080 ensayos (.bag) de una campaña experimental del sonar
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

# Pose del sonar (Modo "1_CABLE" o "2_CABLES")
MODO_POSE = "1_CABLE"
if MODO_POSE == "1_CABLE":
    SONAR_X, SONAR_Y, YAW_DEG = pose_desde_un_cable("A", 1.050, "B", 0.930, yaw_deg=0.0)
else:
    SONAR_X, SONAR_Y, YAW_DEG = pose_desde_dos_cables("A", 1.080, "B", 1.040, 1.050, 0.930)

# Coordenadas reales (Ground Truth) de los objetos en el agua (en metros).
# Si la campaña era con piscina vacía, deja: OBJETOS_GT = {}
OBJETOS_GT = {
    "Barra_F": (2.350, 0.392),
    "Boya":    (1.955, -0.250), 
}

# Parámetros de filtrado físico y evaluación
R_MIN_RINGING = 0.65         # Descarta ecos a menos de 0.65 m (ringing del soporte/transductor)
R_MAX_UTIL = 3.00            # Descarta rebotes múltiples más allá de 3.00 m
MARGEN_PARED = 0.15          # Recorte de pared de 15 cm 
UMBRAL_INTENSIDAD = 25.0     # Filtra ruido acústico de fondo muy bajo
RADIO_ROI_OBJETO = 0.25      # Radio (m) alrededor de cada objeto GT para asociar ecos
MIN_COBERTURA_ANG_DEG = 90.0 # Mínimo arco (grados) para considerar un barrido "completo"
MIN_ECOS_POR_BARRIDO = 2     # Mínimo de ecos en un barrido para contar como detectado

PATRON_NOMBRE = re.compile(
    r"piscina_(?P<idx>\d+)_g(?P<gain>\d+)_low(?P<ad_low>\d+)_sp(?P<ad_span>\d+)_"
    r"(?P<res>[A-Za-z]+)_b(?P<bins>\d+)_r(?P<range>\d+)\.bag$"
)


# =============================================================================
# 2. PREPARACIÓN DE GEOMETRÍA Y FUNCIONES AUXILIARES
# =============================================================================
def construir_poligono_valido():
    # Construye la zona útil del agua tras recortar 15 cm del borde de la piscina preservando las zonas de los objetos GT."""
    rois = {
        nombre: Point(coords).buffer(RADIO_ROI_OBJETO)
        for nombre, coords in OBJETOS_GT.items()
    }
    zona = obtener_zona_util_piscina(objetos_roi=rois, margen_pared=MARGEN_PARED)
    return prep(zona)


def seleccionar_campana():
    carpetas = sorted([d for d in BASE_BAGS.iterdir() if d.is_dir()]) #guardo en RAM lista de carpetas, la ordena alfabeticamente, cojo primera 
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
    #Abro .bag, válido laser/scan, deserializo distancia, angulo e intensidad Numpy, filtro valido, zip para coger 123 de cada bin, lo a posicion con sonar a piscina append lo pone al final de la lista para devolver todos.
    xs, ys, intens = [], [], []
    n_scans = 0
    bids = [] #por cada punto valido anotamos el numero de barrido al que pertenece
    info_barridos = {} # ficha donde guardo el resumen de cada barrido (t_ini,t_fin,n_scans,ang_min,ang_max)
    t0 = None 
    barrido_id = 0 # contador de barrido
    sentido_prev = None # guardo direccion de barrido (+1 sube, -1 baja). Comparo con actual para ver si hay cambio
    ang_prev = None # guardo angulo de mensaje anterior para restarlo al anterior y saber si hay cambio de direccion

    with AnyReader([ruta_bag]) as reader:
        for conn, ts_ns, rawdata in reader.messages():
            if conn.topic != "/sonar/scan":
                continue
            n_scans += 1
            if t0 is None:
                t0 = ts_ns
            t_rel = (ts_ns - t0) * 1e-9 # marca el instante en que llega el mensaje pasado a segundos (x10⁻⁹)

            msg = reader.deserialize(rawdata, conn.msgtype)
            r = np.asarray(msg.ranges, dtype=np.float32)
            ang_deg = np.degrees(msg.angle_min + np.arange(len(r)) * msg.angle_increment)
            inten = (
                np.asarray(msg.intensities, dtype=np.float32)
                if len(msg.intensities) == len(r)
                else np.ones_like(r)
            )

            #detectamos cuando el sonar cambia de sentido
            ang_centro = float(np.mean(ang_deg))#angulo centro y delta calculan angulo de mensaje actual y cuanto se ha movido respecto al anterior
            if ang_prev is not None:
                delta = ang_centro - ang_prev
                if abs(delta) > 0.01: #ignoro miniruidos o mensaje repetido en el mismo angulo
                    sentido_actual = 1 if delta > 0 else -1
                    if sentido_prev is not None and sentido_actual != sentido_prev: #si antes va en un dirección y ahora en otra = nuevo barrido
                        barrido_id += 1
                    sentido_prev = sentido_actual
            ang_prev = ang_centro
            #creo ficha barrido con t_fin, numero scans y arco abarcado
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
                        
            valido = (r > R_MIN_RINGING) & (r < R_MAX_UTIL) & np.isfinite(r) & (inten > UMBRAL_INTENSIDAD)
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
    csv_salida = CARPETA_SALIDA / f"resultados_{ruta_campana.name}.csv"
    zona_preparada = construir_poligono_valido()

    print(f"=== ANALIZANDO CAMPAÑA: {ruta_campana.name} ({len(archivos_bag)} archivos) ===")
    print(f"Pose Sonar: ({SONAR_X:.3f}, {SONAR_Y:.3f}, {YAW_DEG:.1f}°) | Margen pared: {MARGEN_PARED} m")
    print(f"Objetos GT: {OBJETOS_GT if OBJETOS_GT else 'Ninguno (piscina vacía)'}\n")

    # Cabecera dinámica según los objetos definidos
    columnas = [ #lista de texto con los titulos que pondré
        "idx", "archivo", "gain", "ad_low", "ad_span", "resolution", "bins", "range_scale",
        "barrido_id", "duracion_s", "cobertura_ang_deg",
        "n_scans", "ecos_totales", "ruido_fondo_ecos", "ruido_fondo_mediana", "ruido_fondo_p95"
    ]
    for nombre_obj in OBJETOS_GT:
        columnas.extend([ #si hay GT añade 6 mas (ej barra-F_detectado, barraF_n_ecos...)
            f"{nombre_obj}_detectado",
            f"{nombre_obj}_n_ecos",
            f"{nombre_obj}_inten_max",
            f"{nombre_obj}_inten_media",
            f"{nombre_obj}_error_pos_m",
            f"{nombre_obj}_snr",
        ])

    # Creo un excel con 12 columnas fijas (idx,archivo,ad_low,ad_span,resolution,bins,range_scale,n_scans,ecos_totales,ruido_fondo_ecos,ruido_fondo_inten_media)
    # y con 6 columnas por objeto conocido a detectar (nombreobjeto_detectado,nombreobjeto_n_ecos,nombreobjeto_inten_max,nombreobjeto_inten_media,nombreobjeto_error_pos_m)
    # genera un numero de filas igual al numero de bags que haya en mi subcarpeta para poder comparar resultados y elegir los mejores
    with open(csv_salida, "w", newline="", encoding="utf-8") as f_csv:
        writer = csv.DictWriter(f_csv, fieldnames=columnas)
        writer.writeheader()

        total = len(archivos_bag)
        for i, ruta_bag in enumerate(archivos_bag, start=1):
            m = PATRON_NOMBRE.match(ruta_bag.name)
            if not m:
                continue
            meta = m.groupdict()

            n_scans, info_barridos, bids, xs, ys, intens = procesar_un_bag(ruta_bag, zona_preparada)

            # 1. Filtrar barridos completos (arco >= MIN_COBERTURA_ANG_DEG)
            barridos_validos = [
                bid for bid, info in info_barridos.items()
                if (info["ang_max"] - info["ang_min"]) >= MIN_COBERTURA_ANG_DEG
            ]
            print(f"Barridos totales: {len(info_barridos)} | Válidos: {len(barridos_validos)}")

            for bid in barridos_validos:
                mask = (bids == bid)
                ecos_totales = int(np.sum(mask))
                if ecos_totales < MIN_ECOS_POR_BARRIDO:
                    continue

                xb = xs[mask]
                yb = ys[mask]
                ib = intens[mask]
                info = info_barridos[bid]
                duracion_s = round(info["t_fin"] - info["t_ini"], 2)
                cobertura_ang = round(info["ang_max"] - info["ang_min"], 1)

                # Separar ecos asociados a cada objeto vs ruido residual en el agua
                mascara_objetos = np.zeros(ecos_totales, dtype=bool)
                metricas_obj = {}

                for nombre_obj, (ox, oy) in OBJETOS_GT.items():
                    distancias = np.hypot(xb - ox, yb - oy)
                    en_roi = distancias <= RADIO_ROI_OBJETO

                    mascara_objetos |= en_roi
                    n_obj = int(np.sum(en_roi))
                    if n_obj > 0:
                        int_obj = ib[en_roi]
                        # Centroide ponderado por intensidad para estimar la posición detectada
                        x_est = float(np.average(xb[en_roi], weights=int_obj))
                        y_est = float(np.average(yb[en_roi], weights=int_obj))
                        err_pos = round(float(np.hypot(x_est - ox, y_est - oy)), 4)
                        int_max = round(float(np.max(int_obj)), 2)
                        int_med = round(float(np.mean(int_obj)), 2)
                    else:
                        err_pos, int_max, int_med = "", 0.0, 0.0

                    metricas_obj[nombre_obj] = (n_obj, int_max, int_med, err_pos)

                # Ruido residual fuera de los objetos (falsos positivos en el agua)
                int_ruido = ib[~mascara_objetos]
                ruido_ecos = int(len(int_ruido))
                # Con la media se disoara si hay un eco muy fuerte, para ello usamos la mediana para el nivel real de ruido de fondo, y el percentil mide cómo de altos son los picos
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
                    "ruido_fondo_p95":ruido_p95
                }

                for nombre_obj in OBJETOS_GT:
                    n_obj, int_max, int_med, err_pos = metricas_obj[nombre_obj]
                    snr = round(int_max / (ruido_mediana + 1.0), 2) if n_obj > 0 else 0.0
                    fila[f"{nombre_obj}_detectado"] = 1 if n_obj >= MIN_ECOS_POR_BARRIDO else 0
                    fila[f"{nombre_obj}_n_ecos"] = n_obj
                    fila[f"{nombre_obj}_inten_max"] = int_max
                    fila[f"{nombre_obj}_inten_media"] = int_med
                    fila[f"{nombre_obj}_error_pos_m"] = err_pos
                    fila[f"{nombre_obj}_snr"] = snr

                writer.writerow(fila)

            if i % 50 == 0 or i == total:
                print(f"[{i}/{total}] Procesado {ruta_bag.name} | Barridos válidos: {len(barridos_validos)}/{len(info_barridos)}")

    print(f"\n=== ANÁLISIS COMPLETADO ===")
    print(f"Resultados guardados en: {csv_salida.resolve()}")


if __name__ == "__main__":
    main()
