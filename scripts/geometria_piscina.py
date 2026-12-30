#!/usr/bin/env python3
"""
Modos de posicionamiento incluidos:
  - Caso 1 (pose_desde_un_cable): Triangulación del cable delantero + orientación conocida (yaw_deg).
  - Caso 2 (pose_desde_dos_cables): Triangulación de ambos cables (calcula posición y ángulo automáticamente).
"""

import math
import matplotlib.pyplot as plt
from shapely.geometry import Point, Polygon
from shapely.affinity import rotate, translate

# =============================================================================
# 1. GEOMETRÍA FIJA DE LA PISCINA (Coordenadas cartesianas en metros, origen (0,0))
# =============================================================================
POSTES_PISCINA = { #midiendo distancia entre postes obtenemos el origen y de desde ahi cada una de las coordenadas
    "A": (-0.550, -1.600),
    "B": ( 0.550, -1.600),
    "C": ( 1.300, -1.550),
    "D": ( 2.050, -1.150),
    "E": ( 2.550, -0.425),
    "F": ( 2.550,  0.425),
    "G": ( 2.050,  1.150),
    "H": ( 1.300,  1.550),
    "I": ( 0.550,  1.600),
    "J": (-0.550,  1.600),
    "K": (-1.300,  1.550),
    "L": (-2.050,  1.150),
    "M": (-2.550,  0.425),
    "N": (-2.550, -0.425),
    "O": (-2.050, -1.150),
    "P": (-1.300, -1.550),
}

ORDEN_POSTES = [
    "A", "B", "C", "D", "E", "F", "G", "H",
    "I", "J", "K", "L", "M", "N", "O", "P"
]

poligono_piscina = Polygon([POSTES_PISCINA[p] for p in ORDEN_POSTES])

# Constantes físicas de la estructura de suspensión (en metros)
SEPARACION_CABLES = 0.140       # 7 cm del mástil central a cada cable (14 cm entre cables)
DIST_CABLE_FIN_SONAR = 0.200    # 20 cm desde cable mas cercano al sonar hasta el extremo final del cabezal
OFFSET_CENTRO_ACUSTICO = 0.030  # ~3 cm hacia atrás desde la punta hasta el centro del transductor
DIST_CABLE_CABEZAL = DIST_CABLE_FIN_SONAR - OFFSET_CENTRO_ACUSTICO  # 0.170 m
# Para calibrar el offset que se producia al introducir la estructura en el agua en la campaña dic-2026 se crearon (ver_boya_g80.py y test_dist0.png)
# de esa manera se compensa el r_min=0.05m del driver y el desfase residual de posicionamiento al introduci la estructura con grua en el agua
OFFSET_CALIBRACION = -0.170
DIST_CABLE_CABEZAL_EFECTIVA = DIST_CABLE_CABEZAL + OFFSET_CALIBRACION #


# =============================================================================
# 2. TRIANGULACIÓN Y CÁLCULO DE POSE DEL SONAR EN LA ESTRUCTURA
# =============================================================================
def triangular_desde_postes(poste1, dist1, poste2, dist2):
    """
    Calcula las coordenadas (x, y) dentro de la piscina a partir de las distancias
    medidas desde dos postes conocidos (poste1, poste2), seleccionando la solución
    que cae dentro del contorno de la piscina.
    """
    x1, y1 = POSTES_PISCINA[poste1]
    x2, y2 = POSTES_PISCINA[poste2]
    d = math.hypot(x2 - x1, y2 - y1)

    if d == 0 or d > (dist1 + dist2) or d < abs(dist1 - dist2):
        raise ValueError(
            f"Triangulación imposible entre {poste1} ({dist1} m) y {poste2} ({dist2} m)."
        )

    a = (dist1**2 - dist2**2 + d**2) / (2.0 * d)
    h = math.sqrt(max(0.0, dist1**2 - a**2))

    xm = x1 + a * (x2 - x1) / d
    ym = y1 + a * (y2 - y1) / d

    sol1 = (xm + h * (y2 - y1) / d, ym - h * (x2 - x1) / d)
    sol2 = (xm - h * (y2 - y1) / d, ym + h * (x2 - x1) / d)

    pt = sol1 if poligono_piscina.contains(Point(sol1)) else sol2
    return (round(pt[0], 4), round(pt[1], 4))


def pose_desde_un_cable(poste1, dist1_del, poste2, dist2_del, yaw_deg,
                        dist_cabezal=DIST_CABLE_CABEZAL_EFECTIVA):
    """
    CASO 1: Calcula (sonar_x, sonar_y, yaw_deg) conociendo la distancia de dos
    postes al cable delantero y la orientación conocida yaw_deg.
    """
    cx, cy = triangular_desde_postes(poste1, dist1_del, poste2, dist2_del)
    yaw_rad = math.radians(yaw_deg)
    sonar_x = round(cx + dist_cabezal * math.cos(yaw_rad), 4)
    sonar_y = round(cy + dist_cabezal * math.sin(yaw_rad), 4)
    return sonar_x, sonar_y, round(float(yaw_deg), 2)


def pose_desde_dos_cables(poste1, dist1_tras, poste2, dist2_tras,
                          dist1_del, dist2_del, dist_cabezal=DIST_CABLE_CABEZAL_EFECTIVA):
    """
    CASO 2: Calcula automáticamente la posición y el ángulo yaw_deg triangulando
    tanto el cable trasero como el cable delantero desde los mismos dos postes.
    """
    c_tras = triangular_desde_postes(poste1, dist1_tras, poste2, dist2_tras)
    c_del = triangular_desde_postes(poste1, dist1_del, poste2, dist2_del)

    dx = c_del[0] - c_tras[0]
    dy = c_del[1] - c_tras[1]
    yaw_rad = math.atan2(dy, dx)
    yaw_deg = math.degrees(yaw_rad)

    sonar_x = round(c_del[0] + dist_cabezal * math.cos(yaw_rad), 4)
    sonar_y = round(c_del[1] + dist_cabezal * math.sin(yaw_rad), 4)
    return sonar_x, sonar_y, round(yaw_deg, 2)


# =============================================================================
# 3. TRANSFORMACIÓN DE LECTURAS DEL SONAR Y FILTRADO ESPACIAL
# =============================================================================
def polar_a_piscina(r, theta_deg, sonar_x, sonar_y, yaw_deg):
    """
    Transforma una lectura polar del sonar (distancia r en m, ángulo theta_deg
    en grados respecto al eje del transductor) al plano global (X, Y) de la piscina.
    """
    theta_rad = math.radians(theta_deg)
    xs = r * math.cos(theta_rad)
    ys = r * math.sin(theta_rad)

    yaw_rad = math.radians(yaw_deg)
    xp = sonar_x + xs * math.cos(yaw_rad) - ys * math.sin(yaw_rad)
    yp = sonar_y + xs * math.sin(yaw_rad) + ys * math.cos(yaw_rad)
    return xp, yp


def obtener_zona_util_piscina(objetos_roi=None, margen_pared=0.10):
    """
    Devuelve el polígono interior de agua en coordenadas globales de la piscina,
    descontando 'margen_pared' m de la lona/postes e incluyendo las regiones
    de interés (objetos_roi) para no recortar blancos próximos a la pared.
    """
    zona_agua = poligono_piscina.buffer(-margen_pared)
    if objetos_roi:
        for roi in objetos_roi.values():
            zona_agua = zona_agua.union(roi)
    return zona_agua


def obtener_zona_util_sonar(sonar_x, sonar_y, yaw_deg, margen_pared=0.10):
    """
    Devuelve el polígono interior de la piscina expresado en el sistema local
    del sonar (X delante, Y izquierda).
    """
    zona_agua = poligono_piscina.buffer(-margen_pared)
    zona_trasladada = translate(zona_agua, xoff=-sonar_x, yoff=-sonar_y)
    return rotate(zona_trasladada, angle=-yaw_deg, origin=(0, 0), use_radians=False)


# =============================================================================
# 4. VISUALIZACIÓN DE REFERENCIA
# =============================================================================
def visualizar_plano_piscina(sonar_pose=None, cables=None, objetos_gt=None,
                             titulo="Geometría de referencia de la piscina"):
    fig, ax = plt.subplots(figsize=(9, 6))

    x_ext, y_ext = poligono_piscina.exterior.xy
    ax.plot(x_ext, y_ext, 'k-', linewidth=2, label='Contorno postes (A-P)')

    zona_util = poligono_piscina.buffer(-0.10)
    x_int, y_int = zona_util.exterior.xy
    ax.plot(x_int, y_int, 'b--', linewidth=1.2, label='Zona útil agua (-0.10 m)')

    for nombre, (px, py) in POSTES_PISCINA.items():
        ax.plot(px, py, 'ro', markersize=5)
        ax.text(px * 1.06, py * 1.06, nombre, fontsize=9, fontweight='bold', ha='center', va='center')

    if cables:
        for nombre_c, (cx, cy) in cables.items():
            ax.scatter([cx], [cy], c='deepskyblue', marker='o', s=65, edgecolors='black', zorder=5,
                       label=f'{nombre_c} ({cx:.3f}, {cy:.3f})')

    if sonar_pose is not None:
        sx, sy, syaw = sonar_pose
        ax.scatter([sx], [sy], c='red', marker='^', s=140, zorder=6,
                   label=f'Sonar ({sx:.3f}, {sy:.3f}, {syaw:.1f}°)')
        dx = 0.45 * math.cos(math.radians(syaw))
        dy = 0.45 * math.sin(math.radians(syaw))
        ax.arrow(sx, sy, dx, dy, head_width=0.10, head_length=0.12, fc='red', ec='red', zorder=6)

    if objetos_gt:
        for nombre_obj, (ox, oy) in objetos_gt.items():
            ax.scatter([ox], [oy], marker='X', s=140, edgecolors='black', zorder=5,
                       label=f'{nombre_obj} ({ox:.2f}, {oy:.2f})')

    ax.axhline(0, color='gray', linestyle=':', linewidth=0.8)
    ax.axvline(0, color='gray', linestyle=':', linewidth=0.8)
    ax.set_aspect('equal')
    ax.set_xlabel('X - Largo piscina (m) [N-M a la izq, E-F a la der]')
    ax.set_ylabel('Y - Ancho piscina (m) [A-B abajo, J-I arriba]')
    ax.set_title(titulo)
    ax.legend(loc='upper left', fontsize=8)
    ax.grid(True, alpha=0.3)
    plt.tight_layout()
    plt.show()


# =============================================================================
# 5. PRUEBA DIRECTA DE LOS DOS CASOS EN ESTRUCTURA FIJA
# =============================================================================
if __name__ == '__main__':
    # Cambia MODO entre "1_CABLE" (Campañas 1 y 2) o "2_CABLES" (futuras pruebas giradas)
    MODO = "2_CABLES"

    if MODO == "1_CABLE":
        c_del = triangular_desde_postes("A", 1.050, "B", 0.930)
        pose_sonar = pose_desde_un_cable("A", 1.050, "B", 0.930, yaw_deg=0.0)
        print(f"[CASO 1 - 1 Cable + Yaw fijo] Cable del: {c_del} -> Pose Sonar: {pose_sonar}")
        visualizar_plano_piscina(
            sonar_pose=pose_sonar,
            cables={"Cable del": c_del},
            titulo="Caso 1: Pose calculada con 1 cable + ángulo fijo"
        )

    elif MODO == "2_CABLES":
        dA_tras, dB_tras = 1.080, 1.040
        dA_del,  dB_del  = 1.050, 0.930
        c_tras = triangular_desde_postes("A", dA_tras, "B", dB_tras)
        c_del  = triangular_desde_postes("A", dA_del,  "B", dB_del)
        pose_sonar = pose_desde_dos_cables("A", dA_tras, "B", dB_tras, dA_del, dB_del)
        print(f"[CASO 2 - 2 Cables] C_tras: {c_tras}, C_del: {c_del} -> Pose Sonar: {pose_sonar}")
        visualizar_plano_piscina(
            sonar_pose=pose_sonar,
            cables={"Cable tras": c_tras, "Cable del": c_del},
            titulo="Caso 2: Pose y ángulo auto-calculados con 2 cables"
        )
