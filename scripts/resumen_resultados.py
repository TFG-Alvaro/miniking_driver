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
# Excluimos CSV antiguos *_sp100.csv por defecto
csvs = sorted([p for p in carpeta_res.glob("resultados_*.csv") if "_sp100" not in p.stem])
if not csvs:
    raise FileNotFoundError("No hay archivos CSV válidos en ./resultados")

ruta_csv = Path(sys.argv[1]) if len(sys.argv) > 1 else csvs[-1]
df = pd.read_csv(ruta_csv)
print(f"=== ANALIZANDO RESULTADOS: {ruta_csv.name} ({len(df)} barridos) ===\n")

if "Boya_detectado" in df.columns and "Boya_snr_db" in df.columns:
    validos = df[df["Boya_detectado"] == 1].copy()
    print(f"Barridos que detectan la boya: {len(validos)} / {len(df)} ({len(validos)/len(df)*100:.1f}%)")

    # Score: maximizar SNR (dB), minimizar error posicional (m) y penalizar ruido de fondo
    validos["score"] = (
        validos["Boya_snr_db"]
        - 100.0 * validos["Boya_error_pos_m"]
        - 0.0002 * validos["ruido_fondo_ecos"]
    )
    top10 = validos.sort_values(by="score", ascending=False).head(10)

    cols_mostrar = [
        "archivo", "gain", "ad_low", "ad_span", "resolution", "bins", "range_scale",
        "Boya_snr_db", "Boya_error_pos_m", "ruido_fondo_ecos", "ruido_fondo_mediana"
    ]
    print("\n--- TOP 10 MEJORES CONFIGURACIONES (Boya) ---")
    print(top10[cols_mostrar].to_string(index=False))

    # Gráficas con matplotlib
    fig, axes = plt.subplots(1, 2, figsize=(12, 5))

    # 1. SNR mediana (dB) por Ganancia
    g_grp = validos.groupby("gain")["Boya_snr_db"].median()
    x1 = np.arange(len(g_grp.index))
    axes[0].bar(x1, g_grp.values, width=0.5, color="steelblue", label="Boya (mediana)")
    axes[0].set_xticks(x1)
    axes[0].set_xticklabels([f"{g}%" for g in g_grp.index])
    axes[0].set_title("SNR mediana (dB) según Ganancia (%)")
    axes[0].set_xlabel("Ganancia")
    axes[0].set_ylabel("SNR (dB)")
    axes[0].legend()
    axes[0].grid(True, alpha=0.3)

    # 2. Error posicional mediano (cm) por Resolución
    orden_res = [r for r in ["Low", "Medium", "High"] if r in validos["resolution"].unique()]
    r_grp = validos.groupby("resolution")["Boya_error_pos_m"].median().reindex(orden_res) * 100.0
    x2 = np.arange(len(r_grp.index))
    axes[1].bar(x2, r_grp.values, width=0.5, color="darkorange", label="Boya (mediana)")
    axes[1].set_xticks(x2)
    axes[1].set_xticklabels(r_grp.index)
    axes[1].set_title("Error posicional mediano según Resolución")
    axes[1].set_xlabel("Resolución angular")
    axes[1].set_ylabel("Error de posición (cm)")
    axes[1].legend()
    axes[1].grid(True, alpha=0.3)

    plt.tight_layout()
    ruta_img = carpeta_res / f"grafica_{ruta_csv.stem}.png"
    plt.savefig(ruta_img, dpi=200)
    print(f"\nGráfica guardada en: {ruta_img.resolve()}")
    plt.show()
else:
    col_ruido = "ruido_fondo_mediana" if "ruido_fondo_mediana" in df.columns else "ruido_fondo_ecos"
    top_limpios = df.sort_values(by=["ruido_fondo_ecos", col_ruido]).head(10)
    print("--- TOP 10 CONFIGURACIONES CON MENOR RUIDO DE FONDO ---")
    print(top_limpios[["archivo", "gain", "ad_low", "ad_span", "resolution", "ruido_fondo_ecos"]].to_string(index=False))