#!/usr/bin/env python3
"""
resumen_resultados.py
=====================
Lee el CSV generado por analizar_campana.py, muestra el Top 10 de
combinaciones óptimas y guarda gráficas de análisis para la memoria.
"""

import sys
from pathlib import Path
import numpy as np
import pandas as pd
import matplotlib.pyplot as plt

carpeta_res = Path("./resultados")
csvs = sorted(carpeta_res.glob("resultados_*.csv"))
if not csvs:
    raise FileNotFoundError("No hay archivos CSV en ./resultados")

ruta_csv = Path(sys.argv[1]) if len(sys.argv) > 1 else csvs[-1]
df = pd.read_csv(ruta_csv)
print(f"=== ANALIZANDO RESULTADOS: {ruta_csv.name} ({len(df)} ensayos) ===\n")

if "Barra_F_detectado" in df.columns and "Boya_detectado" in df.columns:
    validos = df[(df["Barra_F_detectado"] == 1) & (df["Boya_detectado"] == 1)].copy()
    print(f"Ensayos que detectan ambos objetos simultáneamente: {len(validos)} / {len(df)}")

    # Penalizamos también el exceso de ruido de fondo para desempatar
    validos["score"] = (
        (validos["Barra_F_snr"] + validos["Boya_snr"]) / 2.0
        - 10.0 * (validos["Barra_F_error_pos_m"] + validos["Boya_error_pos_m"])
        - 0.0002 * validos["ruido_fondo_ecos"]
    )
    top10 = validos.sort_values(by="score", ascending=False).head(10)

    cols_mostrar = [
        "archivo", "gain", "ad_low", "ad_span", "resolution", "bins", "range_scale",
        "Barra_F_snr", "Boya_snr", "Barra_F_error_pos_m", "Boya_error_pos_m", "ruido_fondo_ecos"
    ]
    print("\n--- TOP 10 MEJORES CONFIGURACIONES ---")
    print(top10[cols_mostrar].to_string(index=False))

    # Gráficas con matplotlib puro (compatible con cualquier versión de pandas)
    fig, axes = plt.subplots(1, 2, figsize=(12, 5))

    # 1. SNR media por Ganancia
    g_grp = df.groupby("gain")[["Barra_F_snr", "Boya_snr"]].mean()
    x1 = np.arange(len(g_grp.index))
    w = 0.35
    axes[0].bar(x1 - w/2, g_grp["Barra_F_snr"], width=w, label="Barra F")
    axes[0].bar(x1 + w/2, g_grp["Boya_snr"], width=w, label="Boya")
    axes[0].set_xticks(x1)
    axes[0].set_xticklabels([f"{g}%" for g in g_grp.index])
    axes[0].set_title("SNR media según Ganancia (%)")
    axes[0].set_xlabel("Ganancia")
    axes[0].set_ylabel("SNR")
    axes[0].legend()
    axes[0].grid(True, alpha=0.3)

    # 2. Error medio de posición por Resolución (solo en ensayos donde se detectan)
    orden_res = [r for r in ["Low", "Medium", "High"] if r in validos["resolution"].unique()]
    r_grp = validos.groupby("resolution")[["Barra_F_error_pos_m", "Boya_error_pos_m"]].mean().reindex(orden_res)
    x2 = np.arange(len(r_grp.index))
    axes[1].bar(x2 - w/2, r_grp["Barra_F_error_pos_m"], width=w, label="Barra F")
    axes[1].bar(x2 + w/2, r_grp["Boya_error_pos_m"], width=w, label="Boya")
    axes[1].set_xticks(x2)
    axes[1].set_xticklabels(r_grp.index)
    axes[1].set_title("Error medio de posición según Resolución")
    axes[1].set_xlabel("Resolución angular")
    axes[1].set_ylabel("Error de posición (m)")
    axes[1].legend()
    axes[1].grid(True, alpha=0.3)

    plt.tight_layout()
    ruta_img = carpeta_res / f"grafica_{ruta_csv.stem}.png"
    plt.savefig(ruta_img, dpi=200)
    print(f"\nGráfica guardada en: {ruta_img.resolve()}")
    plt.show()
else:
    top_limpios = df.sort_values(by=["ruido_fondo_ecos", "ruido_fondo_inten_media"]).head(10)
    print("--- TOP 10 CONFIGURACIONES CON MENOR RUIDO DE FONDO ---")
    print(top_limpios[["archivo", "gain", "ad_low", "ad_span", "resolution", "ruido_fondo_ecos"]].to_string(index=False))
