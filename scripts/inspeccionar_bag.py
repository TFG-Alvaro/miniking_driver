#!/usr/bin/env python3
import sys
from pathlib import Path
from rosbags.highlevel import AnyReader


def main():

    # =========================================================================
    # 1. ANALIZAR LA RUTA Y ELEGIR LA CARPETA DE CAMPAÑA
    # =========================================================================
    
    # Carpeta donde se guardan todas las campañas
    base_bags = Path("../bags")

    # Ignora archivos libres, listando solo las subcarpetas 
    # y las ordenamos alfabéticamente (como son AÑO-MES-DIA_HORA-MIN-SEG, quedan por fecha)
    
    carpetas = sorted([d for d in base_bags.iterdir() if d.is_dir()])

    # Comprobación: si ../bags está vacía, avisa con un error claro

    if not carpetas:
        raise FileNotFoundError(f"No se encontraron carpetas de campaña en {base_bags.resolve()}")

    if len(sys.argv) > 1:
        # >1 hay fecha, Modo manual: escribiste una fecha en la terminal (ej: python3 inspeccionar_bag.py 2026-12-10)
        filtro_fecha = sys.argv[1]
        coincidencias = [d for d in carpetas if d.name.startswith(filtro_fecha)]

        # Comprobación: si escribiste una fecha que no existe, te muestra cuáles hay disponibles
        if not coincidencias:
            disponibles = ", ".join(d.name for d in carpetas)
            raise FileNotFoundError(
                f"No hay ninguna campaña que empiece por '{filtro_fecha}'. "
                f"Disponibles: {disponibles}"
            )
        # Al poner una fecha, si hay varias campañas selecciona la ultima
        ruta_campana = coincidencias[-1]
    else:
        # <1 no hay fecha, coge automáticamente la carpeta más nueva
        ruta_campana = carpetas[-1]




    # =========================================================================
    # 2. LOCALIZAR LOS ARCHIVOS .BAG Y ABRIR EL PRIMERO
    # =========================================================================
    
    # Obtenemos todos los .bag de esa campaña ordenados de piscina_0001 a piscina_1080
    archivos_bag = sorted(ruta_campana.glob("*.bag")) # busco todos los archivos .bag de la carpeta ruta campana, ignoro los demas y sorted los ordeno

    # Si la carpeta existe pero no tiene archivos .bag dentro
    if not archivos_bag:
        raise FileNotFoundError(f"No hay archivos .bag dentro de {ruta_campana.resolve()}")

    # Seleccionamos el primer archivo de la campaña como muestra
    primer_bag = archivos_bag[0]

    print(f"=== CAMPAÑA SELECCIONADA: {ruta_campana.name} ===")
    print(f"Total de ensayos (.bag): {len(archivos_bag)}")
    print(f"Inspeccionando muestra: {primer_bag.name}\n")

    # =========================================================================
    # 3. LEER Y DESERIALIZAR LOS DATOS DEL TÓPICO /sonar/scan
    # =========================================================================
    with AnyReader([primer_bag]) as reader: 
        # Mostramos qué tópicos hay grabados dentro del .bag y cuántos mensajes tiene cada uno
        for conn in reader.connections:
            print(f"Tópico: {conn.topic} | Tipo: {conn.msgtype} | Mensajes: {conn.msgcount}")

        # Recorremos los mensajes hasta encontrar el primero del sonar
        for conn, timestamp, rawdata in reader.messages(): # conn indica el topic (/sonar/scan o /tf), timestamp tiempo en nanosegundos y rawdata los datos binarios
            if conn.topic == "/sonar/scan": # entro con sonar scan, si es tf ignoro
                # Convertimos los datos binarios al mensaje ROS (sensor_msgs/msg/LaserScan)
                msg = reader.deserialize(rawdata, conn.msgtype)

                # Listamos todos los campos internos del mensaje (ignorando los privados con _)
                campos = [a for a in dir(msg) if not a.startswith("_")]
                print(f"\nCampos en {conn.topic}: {campos}")

                # Imprimimos el valor o longitud de cada campo
                for c in campos:
                    val = getattr(msg, c)
                    resumen = (
                        f"array/lista len={len(val)}"
                        if hasattr(val, "__len__") and not isinstance(val, str)
                        else val
                    )
                    print(f"  - {c}: {resumen}")

                # Cortamos tras el primer mensaje del sonar porque solo queríamos inspeccionar su estructura
                break


# Punto de entrada estándar: ejecuta main() cuando lanzas este archivo desde la terminal
if __name__ == "__main__":
    main()