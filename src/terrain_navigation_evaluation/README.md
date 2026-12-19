# Referencia GPS de la simulación

El nodo `gps_ground_truth` genera datos de evaluación independientes de
las estimaciones visuales y LiDAR. El launch de `terrain_navigation_sim`
lo arranca automáticamente en mundos con mapas exportados. Para ejecutarlo
por separado, arranca la simulación con `gps_ground_truth:=false` y usa
otra terminal en la raíz del workspace.

```bash
source install/setup.bash
ros2 run terrain_navigation_evaluation gps_ground_truth --ros-args \
  -r __ns:=/drone0 -p use_sim_time:=true \
  -p map_file:="$PWD/results/worlds/alamillo_hd/map.yaml"
```

El nodo lee `/drone0/ground_truth/pose` en el marco `earth`. Suma el
origen de `map.yaml` a la posición XYZ de Gazebo y convierte las coordenadas
horizontales del CRS del mapa a latitud y longitud WGS84. La proyección
sigue la vertical del mundo, independientemente de dónde mire la cámara.
La altura de la superficie se interpola sobre el mismo triángulo de la
malla que se encuentra bajo el vehículo. Incluye edificios y vegetación.

| Tópico relativo al dron | Mensaje | Contenido |
| --- | --- | --- |
| `ground_truth/gps` | `sensor_msgs/NavSatFix` | Posición geográfica del UAV |
| `ground_truth/ground_gps` | `sensor_msgs/NavSatFix` | Misma latitud y longitud, altitud de la superficie |
| `ground_truth/height_agl` | `std_msgs/Float64` | Distancia vertical en metros, positiva por encima de la superficie |
| `ground_truth/ground_point` | `geometry_msgs/PointStamped` | Proyección en XYZ locales de Gazebo para RViz |

Ambas referencias GPS y el punto comparten la marca de tiempo de la pose.
Para comparar medidas sincronizadas, resta las altitudes GPS con la misma
marca. El mensaje de altura simple sirve para consulta directa.

Se supone que las cotas del mapa son ortométricas y se usa EGM96 de PROJ
para aproximar las altitudes elipsoidales de los mensajes GPS. El mapa
del Alamillo no especifica el datum vertical exacto. La diferencia de
alturas se calcula en el propio mapa y no depende de esta corrección.
Si falta la rejilla EGM96, las altitudes GPS se publican como `NaN`.
Fuera de la malla el GPS del UAV continúa, la referencia del suelo pasa
a `STATUS_NO_FIX`, la altura es `NaN` y no se publica un punto de suelo.

Para ensayos sin GNSS, utiliza estos tópicos solo al evaluar los resultados.
El nodo no publica medidas en `sensor_measurements` ni modifica el estimador.
