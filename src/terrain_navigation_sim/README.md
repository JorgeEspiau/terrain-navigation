# Generar mundos PNOA para Gazebo y Aerostack2

El generador se ejecuta una vez por zona. Conserva juntos los archivos
del directorio de salida para poder volver a lanzar la simulación sin leer
los mapas originales. Probado con ROS 2 Humble y Gazebo Fortress.

## Preparación

Desde la raíz del workspace, con ROS 2 y los paquetes de Aerostack2 del
proyecto instalados, ejecuta lo siguiente. El comando de instalación solo
hace falta si faltan las dependencias cartográficas.

```bash
sudo apt install pdal python3-gdal python3-pyproj python3-numpy python3-pil python3-jinja2 python3-yaml
source /opt/ros/humble/setup.bash
colcon build --packages-up-to terrain_navigation_sim --symlink-install
source install/setup.bash
```

## Ejemplo con tres archivos

```bash
ros2 run terrain_navigation_sim generate_world.py \
  --dem maps/dem/MDS_alamillo.tif \
  --lidar maps/pointclouds/LIDAR_alamillo.LAZ \
  --ortho maps/orthophotos/PNOA_alamillo.tif \
  --output results/worlds/alamillo_pnoa

ros2 launch terrain_navigation_sim simulation.launch.py \
  world:="$PWD/results/worlds/alamillo_pnoa/world.yaml"
```

Añade `gui:=false` para ejecutar solo el servidor o `teleop:=true` para
usar el control por teclado. El argumento `world` recibe el YAML de
Aerostack2. El launch busca el SDF en el mismo directorio y conserva el
mundo original del proyecto cuando se omite `world`.

## Mayor resolución para LiDAR y visión

Para repetir el experimento del Alamillo, conserva el lado de 1000 m y el
mismo centro. El mundo anterior aporta el origen XYZ y la posición inicial
del primer dron. Se genera una carpeta independiente.

```bash
ros2 run terrain_navigation_sim generate_world.py \
  --dem maps/dem/MDS_alamillo.tif \
  --lidar maps/pointclouds/LIDAR_alamillo.LAZ \
  --ortho maps/orthophotos/PNOA_alamillo.tif \
  --size 1000 --step 1 --pixels 6667 \
  --reference-world results/worlds/alamillo_pnoa/world.yaml \
  --lidar-visual --output results/worlds/alamillo_hd

ros2 launch terrain_navigation_sim simulation.launch.py \
  world:="$PWD/results/worlds/alamillo_hd/world.yaml" \
  gui:=true rviz:=true teleop:=true camera_pitch:=45 \
  teleop_takeoff_height:=30 teleop_takeoff_speed:=3
```

Si ya has arrancado el servidor con `gui:=false`, en ROS 2 Humble con
Gazebo Fortress puedes abrir la ventana 3D desde otra terminal sin reiniciar
el vuelo. Ejecuta estos comandos desde la raíz del workspace.

```bash
source install/setup.bash
export IGN_GAZEBO_RESOURCE_PATH="$PWD/results/worlds/alamillo_hd:$IGN_GAZEBO_RESOURCE_PATH"
ign gazebo -g
```

La ortofoto del Alamillo tiene 0,15 m/píxel. El recorte de 6667 píxeles
conserva aproximadamente esa resolución en el kilómetro completo.
La malla tiene dos millones de triángulos. El paso de 1 m es la separación
de los vértices, no una garantía de precisión. El MDS de respaldo tiene
un paso nativo de 2 m. La resolución del sensor de cámara sigue siendo
1280 × 960 píxeles.

El generador guarda tres referencias para procesar las medidas fuera de Gazebo.

- `map.yaml` contiene el CRS y el origen proyectado del mundo en metros.
  Para pasar de coordenadas locales de Gazebo a coordenadas del mapa, suma
  `gazebo_origin_m` a [x, y, z]. Los ejes horizontales siguen la cuadrícula.
- `texture.vrt` permite abrir `texture.png` en GDAL o QGIS con su
  georreferenciación. Los bordes exteriores coinciden con los del terreno.
- `surface.tif` contiene las cotas absolutas de los vértices. El centro
  de cada píxel coincide con un vértice, por eso la extensión ráster
  incluye medio paso adicional por lado. Usa las geotransformaciones
  de ambos archivos para relacionarlos, en lugar de igualar sus índices.

La opción `--lidar-visual` sustituye el GPS del UAV por un LiDAR 3D fijo
a 15° hacia abajo y mantiene la cámara del gimbal. La nube LAZ de entrada
construye el mapa. El LiDAR simulado mide la superficie de Gazebo.
Los tópicos del primer dron son `/drone0/sensor_measurements/lidar/points`
y `/drone0/sensor_measurements/gimbal/camera/image_raw`. Usa también
`camera_info`, las marcas de tiempo y las transformaciones entre sensores.

Aerostack2 sigue usando la pose real del simulador para controlar el UAV.
Para evaluar localización sin GNSS, separa ese dato del estimador en prueba.
Usa la pose real solo como referencia de evaluación y evita introducirla
indirectamente mediante la TF global. Los mapas exportados proceden de la
misma escena que se observa en simulación. Para medir generalización
conviene evaluar también contra mapas de otra adquisición.

## Referencia GPS y altura sobre la superficie

Cuando encuentra `map.yaml` y `surface.tif` junto a `world.yaml`, el launch
inicia [gps_ground_truth](../terrain_navigation_evaluation/README.md) por
cada dron. Usa `gps_ground_truth:=false` para desactivarlo. Con el perfil
de RViz, **Ground projection** muestra en naranja el punto bajo el UAV.

En ROS 2 Humble, pulsa **t** en la ventana de teleoperación para pedir
un ascenso de 30 m a 3 m/s en mundos con mapa. En los demás se conserva
el ascenso de 1 m a 1 m/s. Puedes cambiar los valores con
`teleop_takeoff_height` y `teleop_takeoff_speed`. La altura es relativa
al punto de despegue. Al desplazarte, consulta la altura sobre la superficie
con `ros2 topic echo /drone0/ground_truth/height_agl`. El controlador no
mantiene una separación constante respecto al relieve.

## Velocidad del teclado

Con `teleop:=true` se inicia el modo velocidad. Las flechas solicitan
3 m/s en horizontal y las teclas de ascenso y descenso, 1,5 m/s.
Para cambiar ambas consignas añade, por ejemplo,
`teleop_speed:=5.0 teleop_vertical_speed:=2.0` al launch.
Para volver al modo de posición usa `teleop_mode:=pose`. En ese modo
el teclado solicita desplazamientos y las consignas de velocidad no se aplican.
El aterrizaje y el giro conservan sus ajustes anteriores.

## GPU en portátiles híbridos con Linux

El argumento `gpu:=auto` conserva la selección del sistema. Con
`gpu:=nvidia` el launch solicita la GPU dedicada para la cámara del
servidor, la interfaz de Gazebo y RViz. Detecta el controlador NVIDIA
o la dirección PCI de la primera tarjeta con Nouveau. La selección solo
se aplica a los procesos del launch. La física sigue en la CPU.

```bash
ros2 launch terrain_navigation_sim simulation.launch.py \
  world:="$PWD/results/worlds/alamillo_pnoa/world.yaml" gpu:=nvidia
```

En Fortress, comprueba el renderizador tras arrancar la cámara con
`grep -a GL_RENDERER ~/.ignition/rendering/ogre2.log`. Si abres varias
ventanas, pueden compartir el registro. Para medir solo el servidor usa
`gui:=false rviz:=false`. El factor de tiempo real de Gazebo indica cuántos
segundos simulados transcurren por segundo de reloj.

## Inclinación de la cámara

El launch inclina el soporte del gimbal 15° hacia abajo respecto al dron
cuando el YAML no especifica `rpy` en el gimbal. Para elegir otro ángulo,
añade `camera_pitch:=30` al comando de lanzamiento. El valor está en grados
y reemplaza la inclinación del soporte para las cámaras con gimbal.
Usa `camera_pitch:=0` para mirar al frente o `camera_pitch:=90` para
mirar hacia el suelo con el dron nivelado. Los ángulos negativos apuntan
hacia arriba. El cambio se aplica al arrancar, sin regenerar el terreno.

## Cámara en RViz

Añade `rviz:=true` al launch para abrir el perfil `config/uav.rviz` con
tiempo simulado, marco fijo `earth` y la vista `Image` de la cámara del
primer UAV. Esta vista muestra los píxeles sin esperar transformaciones TF.
Puedes usar `gui:=false rviz:=true` para dejar abierta solo la ventana de RViz.

Si la simulación ya está en marcha, abre únicamente RViz en otra terminal
con el workspace cargado. Este comando usa el nombre predeterminado `drone0`.

```bash
rviz2 -d "$(ros2 pkg prefix --share terrain_navigation_sim)/config/uav.rviz" \
  --ros-args -p use_sim_time:=true
```

Para superponer geometría 3D, añade la vista `Camera` con el tópico
`/drone0/sensor_measurements/gimbal/camera/image_raw`, fiabilidad
`Best Effort` y marco fijo `earth`. Esta vista también requiere
`camera_info` y una cadena TF válida en la marca temporal de cada imagen.

## Cambiar de zona

Las rutas pueden tener cualquier nombre. Cambia las entradas y usa un
directorio de salida diferente por zona. Repetir el comando sobre un mismo
directorio reemplaza los archivos generados.

| Opción | Uso |
| --- | --- |
| `--dem` | MDS o MDT GeoTIFF georreferenciado con cotas en metros en la primera banda. Obligatorio. |
| `--lidar` | Un LAS/LAZ en coordenadas proyectadas en metros. Se puede omitir si hay ortofoto. |
| `--lidar-crs EPSG:25830` | Ejemplo de cómo indicar el CRS real de una nube sin metadatos. No cambia las coordenadas de la nube. |
| `--ortho` | GeoTIFF RGB de 8 bits, incluido COG. Sin ortofoto se aproxima el color con los canales RGB del LiDAR y se interpolan los huecos. |
| `--center LAT LON` | Centro WGS84 en grados, por ejemplo `--center 37.409556 -5.988458`. Por defecto, centro del LiDAR o del DEM si se omite el LiDAR. |
| `--size 1000` | Lado del recorte cuadrado en metros. |
| `--step 2` | Paso máximo de la malla en metros. Se ajusta a un número par de celdas, entre 4 y 1024 por lado. |
| `--pixels 2048` | Lado en píxeles de la textura de ortofoto. Hasta 8192. |
| `--output` | Directorio de salida. Obligatorio. |
| `--reference-world` | YAML previo del mismo centro. Conserva origen y posición inicial. Repite el valor de `--size` para mantener la extensión. |
| `--lidar-visual` | Cambia la carga del UAV a cámara y LiDAR 3D sin GPS. |

Para una primera prueba rápida añade `--size 200 --step 2 --pixels 512`.
El recorte tiene que quedar dentro de la ortofoto y el DEM, sin píxeles
sin datos. Deja medio paso de margen para el muestreo del DEM. Si los
mapas solo se solapan parcialmente, elige un centro común y reduce el lado.
GDAL reproyecta los rásteres al CRS de la nube o a la zona UTM local si
solo hay rásteres. Verifica que las cotas LiDAR y DEM usen el mismo datum
vertical. El script no transforma alturas entre geoide y elipsoide.

## Qué representa el mundo

- El eje X sigue el este de la cuadrícula y el Y, el norte de la cuadrícula.
  El origen horizontal está en el centro del recorte. Para comparaciones
  GNSS precisas ten en cuenta la convergencia entre norte UTM y norte real.
- En cada vértice se toma la altura máxima LiDAR a menos de un paso
  dividido por √2, excluyendo las clases de ruido 7 y 18. Donde faltan
  retornos se usa el DEM. Sin LiDAR se usa únicamente el DEM.
- La altura de referencia es la cota elegida para el despegue. El script
  busca en un radio de 50 m el vértice más cercano cuyo entorno de 3 × 3
  vértices tenga un desnivel máximo de 30 cm. Si no lo encuentra, avisa
  y usa el centro. Revisa el punto inicial, que puede estar en una cubierta
  o sobre agua. Se conserva la separación inicial del UAV del YAML base.
- El SDF usa la misma malla OBJ para aspecto y colisiones. El MTL enlaza
  la textura PNG. Solo hay una altura por posición horizontal, por lo que
  no se representan huecos bajo puentes ni bajo copas de árboles. Fuera
  del recorte no hay suelo.
