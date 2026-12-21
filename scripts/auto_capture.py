#!/usr/bin/env python3
from datetime import datetime
import itertools
import os
import signal
import subprocess
import time
import yaml
import rospkg

def main():
    rospack = rospkg.RosPack()
    pkg_path = rospack.get_path('miniking_driver')
    yaml_path = os.path.join(pkg_path, 'config', 'sonar_params.yaml')
    bags_dir = os.path.join(pkg_path, 'bags', datetime.now().strftime('%Y-%m-%d_%H-%M-%S'))
    os.makedirs(bags_dir, exist_ok=True)

    # Arrays de parámetros seleccionados para detección de objetos en piscina
    gains = [20, 35, 50, 65, 80]              # Ganancia (%)
    ad_lows = [15, 30, 45, 60]                # Umbral mínimo de ruido
    ad_spans = [100, 160, 220]                # Contraste / rango dinámico
    resolutions = ["Low", "Medium", "High"]   # Paso angular (incluye Low)
    bins_list = [200, 300, 400]               # Resolución radial (muestras)
    ranges = [3, 5]                           # Escala en metros

    # Tiempos por resolución con margen de 1.5x para asegurar 120° completos
    # imaginando que empieza en -59º, va a 60º y vuelve a -60º (1.5x)
    tiempos_por_res = {
        "Low": 6,
        "Medium": 10,
        "High": 16,
    }

    with open(yaml_path, 'r') as f:
        base_params = yaml.safe_load(f)

    combinaciones = list(itertools.product(
        gains, ad_lows, ad_spans, resolutions, bins_list, ranges
    ))
    total = len(combinaciones)
    print(f"=== INICIANDO CAMPAÑA COMPLETA PISCINA: {total} ENSAYOS ===")

    for idx, (gain, ad_low, ad_span, res, n_bins, rng) in enumerate(combinaciones, start=1):
        if idx < 0:
            continue

        duracion_ensayo = tiempos_por_res.get(res, 16) #tiempo respaldo comando invalido = tiempo maximo (modificar en caso de usar Ultimate)
        nombre_ensayo = (
            f"piscina_{idx:04d}_g{gain}_low{ad_low}_sp{ad_span}_"
            f"{res}_b{n_bins}_r{rng}"
        )
        bag_file = os.path.join(bags_dir, f"{nombre_ensayo}.bag")

        # 1. Actualizar parámetros en sonar_params.yaml
        params = base_params.copy()
        params['ensayo'] = nombre_ensayo
        params['duracion'] = 0
        params['gain'] = gain
        params['ad_low'] = ad_low
        params['ad_span'] = ad_span
        params['resolution'] = res
        params['bins'] = n_bins
        params['range_scale'] = rng
        params['left_lim_deg'] = -60.0
        params['right_lim_deg'] = 60.0
        params['inverted'] = False  # False: asume angulos en sentido antihorario, true en sentido horario

        with open(yaml_path, 'w') as f:
            yaml.safe_dump(params, f, default_flow_style=False)#cojo los valores de params lo borro dejando el espacio vacio, pongo los nuevos y guardo

        print(f"\n[{idx}/{total}] Lanzando {nombre_ensayo} ({duracion_ensayo} s)...")

        # 2. Lanzar sonar.launch con rosbag record (sin abrir ventana RViz)
        cmd = [
            "roslaunch", "miniking_driver", "sonar.launch",
            "rviz:=false",
            "record_bag:=true",
            f"bag_prefix:={os.path.join(os.path.basename(bags_dir), nombre_ensayo)}"
        ]
        proceso = subprocess.Popen(cmd, preexec_fn=os.setsid)#con la funcion popen puedo ejecutar roslaunch en segundo plano, permitiendio detenerla con  killpg(SIGINT)

        try:
            time.sleep(duracion_ensayo)
        except KeyboardInterrupt:
            print("\nCampaña interrumpida manualmente.")
            os.killpg(os.getpgid(proceso.pid), signal.SIGINT)
            proceso.wait()
            break

        # 3. Detener roslaunch y cerrar el .bag limpiamente
        print(f"[{idx}/{total}] Guardado {bag_file}")
        os.killpg(os.getpgid(proceso.pid), signal.SIGINT)
        proceso.wait()
        time.sleep(2.0)  # Pausa para liberar /dev/ttyUSB0 entre ensayos

    print("\n=== CAMPAÑA FINALIZADA ===")

if __name__ == '__main__':
    main()


