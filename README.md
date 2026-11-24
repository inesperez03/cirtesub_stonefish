# Cámaras CIRTESUB en Stonefish

## CIRTESUB con brida sin red

```bash
ros2 launch cirtesub_stonefish cirtesub_cirtesu.launch.py zip_tie:=true
```

Carga `scenarios/cirtesub_cirtesu_zip_tie.scn`: el tanque CIRTESU, CIRTESUB con
los Alpha de física simplificada y la misma brida articulada de la escena con
red, inicialmente sujeta en la pinza derecha. Conserva los contactos y la
asistencia de agarre de ambas pinzas. Usa `stonefish_net_simulator` a 200 Hz
con `net_config=none`, sin crear red, boyas, amarres ni solver de red.

El argumento `zip_tie` vale `false` por defecto: sin él, o con
`zip_tie:=false`, se mantiene la escena original `cirtesub_cirtesu_arucos.scn`
y su simulador a 50 Hz. El launch `cirtesub_cirtesu_net.launch.py` sigue
cargando la escena con red.

## Cámaras

Las variantes `scenarios/cirtesub/cirtesub_alpha.scn` y
`scenarios/cirtesub/cirtesub_alpha_lowpoly.scn` incluyen el par estéreo y las dos
cámaras de muñeca de `cirtesub_description`. La escena de la red incluye la
variante lowpoly, por lo que recibe sus cámaras. La variante crab no se
modifica. Se conserva la cámara inferior y se reutiliza el par fijo existente,
sin duplicarlo: cada variante tiene cinco cámaras activas en total.

## Imágenes y TF

| Cámara | Enlace físico Stonefish | Base ROS estándar | Base ROS lowpoly/red | `frame_id` |
|---|---|---|---|---|
| Estéreo izquierda | `Vehicle` | `/cirtesub/stonefish/left_camera` | `/cirtesub/left_camera/camera` | `cirtesub/stereo_left_camera/optical_frame` |
| Estéreo derecha | `Vehicle` | `/cirtesub/stonefish/right_camera` | `/cirtesub/right_camera/camera` | `cirtesub/stereo_right_camera/optical_frame` |
| Muñeca izquierda | `rs1_124L` | `/cirtesub/stonefish/wrist_left_camera` | `/cirtesub/wrist_left_camera/camera` | `cirtesub/wrist_left_camera/optical_frame` |
| Muñeca derecha | `rs1_124R` | `/cirtesub/stonefish/wrist_right_camera` | `/cirtesub/wrist_right_camera/camera` | `cirtesub/wrist_right_camera/optical_frame` |

Las cuatro publican `<base>/image_color` y `<base>/camera_info` con resolución
800×600, frecuencia de 10 Hz y FOV horizontal de 82°. Los tópicos de lowpoly/red
reflejan la configuración editada de esa escena. El nombre de cada sensor es
`<cámara>/optical_frame`: Stonefish añade
el prefijo del robot y usa ese nombre tanto en Image como en CameraInfo.
Las TF se publican desde el URDF mediante robot_state_publisher.

Los frames ópticos estéreo del URDF usan RPY `(pi/2, 0, pi/2)` respecto a sus
enlaces `camera`: Z óptico apunta hacia delante (+X de `base_link`), X hacia
la derecha (+Y) e Y hacia abajo (+Z). Esto coincide, dentro del redondeo de
sus RPY, con la orientación frontal editada en lowpoly (`1.57 3.1416 0`). La
variante estándar conserva la orientación estéreo anterior hacia +Z de
`base_link`; sus rotaciones no se han actualizado con la edición de lowpoly.
Las orientaciones de las muñecas se mantienen. No se añade calibración real,
rectificación, sincronización estéreo ni configuración de `sura_cameras`.
CameraInfo contiene los intrínsecos sintéticos que genera Stonefish para cada
cámara, sin una matriz de proyección estéreo rectificada.

## Conversión de montajes

Se usa la convención `T_A_B`: transforma coordenadas de B al sistema A.
`T_Vehicle_base` procede del origen del sensor `Odometry`, que es la pose base
publicada por Stonefish. Las cámaras fijas se colocan con:

```text
T_Vehicle_camera = T_Vehicle_base * T_base_camera(URDF)
```

El montaje fijo de las muñecas se calcula en la referencia `B=C=D=E=0`:

```text
T_palma_camera = inverse(T_Vehicle_palma(0))
                 * T_Vehicle_base * T_base_camera_URDF(0)
```

El URDF se expande con las fuentes locales de `alpha_description`. La cinemática
de la palma se calcula con los joints de cada escena. Las dos variantes tienen
los mismos joints y montajes de muñeca. La orientación estéreo de lowpoly ha
sido editada para mirar al frente; las posiciones permanecen iguales en ambas:

| Cámara | XYZ en su enlace padre (m) | RPY lowpoly/red (rad) |
|---|---|---|
| Estéreo izquierda | `0.059999485749 -0.200000220392 -0.029999559215` | `1.57 3.1416 0` |
| Estéreo derecha | `-0.060000514247 -0.199999779607 -0.030000440784` | `1.57 3.1416 0` |
| Muñeca izquierda | `-0.045694032136 0.044599459529 0.015666345718` | `1.562015999801 -0.521993771331 1.573589011642` |
| Muñeca derecha | `-0.044367481249 0.043241199614 0.021898242885` | `1.562015999801 -0.521993771331 1.573589011642` |

## Centros mecánicos y sentido de giro de B

Las variantes estándar y lowpoly conservan los montajes originales del CAD:
orígenes de los joints, conexiones entre piezas, orígenes visuales y físicos,
masas, servos y posiciones iniciales. Se ha retirado la alineación completa con
los marcos del URDF porque desplazaba los pivotes respecto a las piezas.

El único cambio en la cinemática original es el sentido de B, en ambos brazos:
`axis=(1, 0, 0)` pasa a `axis=(-1, 0, 0)`. B conserva su centro en
`xyz=(0.1025, 0, 0)`, conecta `rs1L/R` con `rs1_124L/R`, y mantiene su límite
original `[0, 3.22]` rad. El adaptador fijo `alpha_axis_c_3.1L/R` vuelve a unir
`m2_1_3L/R` con `rs1L/R`. No se cambian los joints de los dedos ni las referencias
de agarre y captura de la red. E mantiene `[0, 6.1]`, C `[0, 3.22]` y D
`[0, 3.49]`. La variante crab no se modifica.

Las cámaras wrist conservan el montaje calibrado en B=C=D=E=0 y siguen rígidamente
sus palmas físicas. No coinciden exactamente con las TF del URDF durante todo
el movimiento, pues se conservan las diferencias geométricas entre modelos.

Errores calculados de la pose óptica Stonefish respecto al URDF, moviendo una
sola articulación a 0,2 rad y dejando las demás a cero (idénticos en ambas escenas):

| Joint | Posición izquierda (mm) | Posición derecha (mm) | Orientación, ambos brazos (°) |
|---|---:|---:|---:|
| B | 1,868 | 0,610 | 0,08894 |
| C | 2,689 | 1,787 | 0,02573 |
| D | 0,657 | 0,742 | 0,02571 |
| E | 1,352 | 0,306 | 0,01814 |

Estos son resultados de cinemática declarada en XML, no medidas del simulador
ni cotas máximas para todo el recorrido. La inversión de B elimina la discrepancia
principal de aproximadamente 22,9° que presentaba ese ensayo; no elimina todos
los errores de montaje. Se conservan los tópicos y orientaciones estéreo editados
en lowpoly.

## Comprobaciones sin compilar

Desde la raíz de este directorio de fuentes (`src`), con Python, xacro, numpy y
scipy disponibles:

```bash
python3 -B cirtesub_stonefish/test/test_camera_mounts.py -v
```

La prueba expande single/dual y otro `robot_name`, valida el árbol de TF,
comprueba posiciones, montajes de muñeca, tópicos y ajustes de ambas variantes,
verifica que Z óptico estéreo apunta a +X y coincide con las vistas de lowpoly
con tolerancia de 0,001 rad para los RPY redondeados, y comprueba que las muñecas
acompañan a sus palmas al mover B–E. Verifica los centros y orígenes de malla
originales y el sentido de B a 0,2, 0,7 y 3,22 rad, sin exigir igualdad cinemática
completa con el URDF. No inicia ROS ni el simulador y no compila código.

Se ha retirado `tools/align_alpha_kinematics.py`: su regeneración de marcos
volvería a desplazar los centros respecto al CAD.

## Sensores de fuerza y momento en los wrists

Las variantes `cirtesub_alpha.scn` y `cirtesub_alpha_lowpoly.scn` incorporan un
sensor Stonefish `forcetorque` de seis ejes en cada wrist. El escenario de la red
incluye la variante lowpoly y recibe los mismos sensores automáticamente.

| Lado | Articulación | Tópico `geometry_msgs/WrenchStamped` | `header.frame_id` |
| --- | --- | --- | --- |
| Izquierdo | `alpha_left/axis_b` | `/cirtesub/sensors/alpha_left/wrench/sensed` | `cirtesub/alpha_left/ee_base_link` |
| Derecho | `alpha_right/axis_b` | `/cirtesub/sensors/alpha_right/wrench/sensed` | `cirtesub/alpha_right/ee_base_link` |

El montaje del sensor se expresa respecto a la palma hija (`rs1_124L/R`), con
XYZ/RPY calibrados para alinear origen y ejes con `ee_base_link` en
la pose de referencia. Este frame coincide en origen y ejes con
`standard_jaws_base_link` en el URDF; por eso se conservan los montajes numéricos
calibrados anteriores al unificar el nombre en `ee_base_link`. Se solicita una frecuencia de 100 Hz, limitada por los pasos
reales de la simulación, e historial de una muestra. No se añade ruido ni rango
artificial de saturación. Los canales de fuerza son N y los de momento N·m.

El nombre del sensor coincide con el link URDF y el puente original lo utiliza
en `header.frame_id`. El TF ya lo publica `robot_state_publisher`; no se crean
frames `wrist_ft`, publicadores TF adicionales ni modificaciones del puente
`stonefish_ros2`. La precisión del montaje durante el movimiento queda limitada
por las diferencias existentes entre la geometría CAD de Stonefish y el URDF.

Después de recompilar los paquetes afectados y reiniciar la simulación:

```bash
ros2 topic echo /cirtesub/sensors/alpha_right/wrench/sensed --once
ros2 topic echo /cirtesub/sensors/alpha_left/wrench/sensed --once
```

`PullNet` de `sura_task_priority_actions` utiliza el sensor derecho por defecto
si `force_topic` está vacío. Para tirar usando la medida izquierda, enviar
`force_topic: /cirtesub/sensors/alpha_left/wrench/sensed` en el objetivo.
La medida es la reacción del joint, incluyendo las cargas del gripper; no es
una estimación aislada de la fuerza de la red ni incluye compensación de tara.
`EstimateNetWrench` publica también en estos frames, aplicando el giro y cambio
de origen desde su punto de contacto, y conserva su referencia de carga cero.

Validación sin compilar:

```bash
python3 -m unittest discover -s cirtesub_stonefish/test -p test_wrist_force_sensors.py -v
```
