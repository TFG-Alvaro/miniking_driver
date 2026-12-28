# miniking_driver - Adquisicion y analisis de sonar MiniKing (TFG)

Paquete ROS para la captura automatizada, calibracion y analisis de datos del sonar de barrido mecanico Tritech MiniKing.

## Dependencias

### ROS / C++
- ROS (Probado con catkin_make)
- roscpp, sensor_msgs
- Libreria libminiking

### Python 3 (scripts de analisis)
pip3 install numpy pandas matplotlib rosbags shapely pyyaml

## Compilacion
cd ~/catkin_ws_sonar
catkin_make

## Scripts principales (scripts/)
- auto_capture.py: Lanza campanas automatizadas en lote guardando archivos .bag en bags/.
- analizar_campana.py: Procesa los .bag en lote, filtra ringing y paredes, calcula la SNR en dB y exporta resultados a resultados/*.csv.
- prueba_zonas_vacias.py: Evalua la tasa de deteccion frente a falsos positivos en zonas vacias barriendo umbrales de min_ecos y min_snr_db.
- grafica_vacia3.py: Genera la grafica en Rango (m) vs. Azimut (deg) para diagnosticar anillos de ringing o ecos persistentes (resultados/diagnostico_vacia3_rango_azimut.png).

## Notas de configuracion
- ad_span y ad_low en dB: miniking_node.cpp exige valores en el rango [0, 80] dB (valor por defecto de ad_span = 18 dB).
- Filtro FILTRAR_AD_SPAN: en analizar_campana.py y prueba_zonas_vacias.py se mantiene FILTRAR_AD_SPAN = 100 para procesar unicamente los 360 .bag validos de la campana antigua; para futuras campanas grabadas con el driver corregido, cambiar a FILTRAR_AD_SPAN = None.
- Objetos GT: Barra_F esta comentada con # en la campana antigua por su cercania a la pared (~18 cm con ROI de 25 cm).

## Uso rapido
cd ~/catkin_ws_sonar/src/miniking_driver/scripts
python3 analizar_campana.py
python3 prueba_zonas_vacias.py
python3 grafica_vacia3.py
