# Brida articulada de 60 cm

El original es `ziptie.obj` y no se modifica ni se escala. Incluye el soporte
rojo de 25 × 35 × 25 mm y la brida blanca. El conjunto mide 618,14 mm en su
eje largo; fuera del soporte quedan 593,14 mm de tira, de 8 × 1,5 mm.

`articulated_6/asset.json` registra la huella SHA-256 del original, las posiciones
de las piezas y 6 secciones de tira de unos 98,86 mm. Se incluye también
`articulated_24/asset.json`, con 24 tramos. Las mallas `*_vis.obj` conservan las
superficies originales recortadas; las `*_phy.obj` son envolventes convexas
cerradas, centradas en cada pieza para calcular masas e inercias. Los huecos
del soporte y de la cabeza se simplifican en las colisiones. Soporte y cabeza
forman un único cuerpo rígido; la tira alojada dentro del soporte también es
rígida. Cada articulación bloquea las traslaciones y permite flexión y torsión
con recuperación elástica y amortiguamiento. La brida no tiene cierre.

Las mallas físicas de la tira comparten vértices y normales entre caras, y
sus triángulos tienen un área máxima de 250 mm². Esta triangulación conserva
la superficie convexa, las dimensiones y el número de cuerpos; no añade
articulaciones. Evita que el refinado automático de Stonefish vuelva a crear
posiciones duplicadas: esas duplicaciones producían pesos incorrectos en la
aproximación elipsoidal de la punta de 6 tramos, con masa añadida e inercia
`NaN`. Al iniciar la dinámica esos valores invalidaban también el robot.

La escena `cirtesub_cirtesu_net.scn` activa esta extensión de
`stonefish_net_simulator` mediante `<zip_tie>`. En escenas sin ese elemento no
se añade nada ni se modifica el arranque del robot. El bloque debe estar en
el archivo principal de escena, no en un `include`.

La escena coloca entre los dedos derechos un punto de la tira blanca a
30 cm de la punta libre: `grasp_from_tip="0.30"` (metros). Con 6 tramos,
ese punto está dentro del tercer tramo, que es el cuerpo unido inicialmente
a la palma. La distancia se mide sobre la tira recta, sin redondearla al
centro de un tramo. `grasp_xyz` coloca ese punto respecto a `rs1_124R`;
`grasp_rpy="1.570796326795 0 0"` orienta la tira transversalmente a la palma
para que la mitad que termina en la cabeza quede fuera del brazo.
Si se omite `grasp_from_tip`, se conserva el agarre por el centro del soporte.
El brazo derecho empieza en las posiciones de sus servos y los
dedos se ajustan a la geometría de colisión real, dejando inicialmente
`grasp_clearance` metros. Durante la resolución de condiciones iniciales, sin
gravedad, cierran `grasp_preload` radianes adicionales con un máximo de
`grasp_torque` Nm por dedo. Se intenta confirmar al menos 0,02 N de contacto
de cada dedo durante 20 ms consecutivos, con la pieza estable respecto a
la pinza. El mensaje `Agarre inicial confirmado` indica que se ha conseguido.
Si no se consigue en dos segundos simulados, se emite una única advertencia
con las fuerzas por dedo y el estado de estabilidad, y se permite continuar
la simulación. En ambos casos se restaura el esfuerzo para el paso normal
del simulador y se mantienen disponibles las órdenes habituales del gripper.
La falta de agarre no detiene el simulador; la brida puede quedar libre y caer.
Con `grasp_assist initial_grasp="true"` la escena utiliza directamente el
agarre por software: la unión con la pinza derecha existe antes del primer
paso físico, los dedos empiezan cerrados alrededor de la pieza seleccionada y se omite
la espera de presión de contacto descrita arriba. Esa espera se conserva para
las escenas que no activan el agarre inicial por software.
La escena configura ambos grippers con `<gripper_contact>`: rozamiento
estático 1,0, dinámico 0,75, apoyo efectivo de 4 mm y par máximo de 0,5 Nm
por dedo para cualquier objeto. La brida empieza con 0,4 Nm por dedo. El
rozamiento se actualiza también en contactos que ya existían; el apoyo
tangencial persistente de Bullet y la resistencia al giro siguen limitados
por la presión normal. Al abrir desaparece la capacidad de sujeción.
Si se para el cierre por velocidad sobre un contacto cargado, se mantiene
una pequeña precarga de posición (`hold_preload`, 0,015 rad), limitada por
el par del servo. Una orden de apertura o posición se respeta normalmente.
Al recibir una consigna distinta para un
dedo se restaura su límite de esfuerzo original; las órdenes ROS habituales
siguen funcionando. Para abrir, los ángulos de esta configuración son
`alpha_right/axis_a = 0.5` y `alpha_right/axis_a1R = -0.5`.

Los parámetros se configuran en el bloque `<zip_tie>` de
`scenarios/cirtesub_cirtesu_net.scn`:

```xml
asset="zip_tie/articulated_{segments}/asset.json"
segments="6"
stiffness_scale="1.5"
grasp_from_tip="0.30"
grasp_xyz="0.077 0 0"
grasp_rpy="1.570796326795 0 0"
young_modulus="1000000000"
poisson_ratio="0.4"
damping_ratio="0.35"
```

`segments` selecciona cuántos tramos articulados se cargan. Las variantes 6 y
24 ya están incluidas: basta cambiar ese atributo y reiniciar con la escena
actualizada para alternar entre ellas, sin modificar C++ ni generar mallas.
`stiffness_scale` multiplica el módulo elástico de referencia; 1,0 conserva
el original, 1,5 lo aumenta un 50 %, y 2,0 lo duplica. El valor actual es 1,5,
un aumento moderado frente a los 3 GPa del intento anterior. El módulo base
`young_modulus` está en Pa. `poisson_ratio` y `damping_ratio` conservan sus
valores anteriores; el segundo permite ajustar el amortiguamiento por separado.
La inicialización y la física de la tira conservan su comportamiento; el agarre
posterior puede usar la unión temporal configurada en `grasp_assist`.

El bloque hijo `<grasp_assist enabled="true">` permite agarrar el soporte,
la cabeza o un tramo blanco con cualquiera de las dos pinzas. No exige buen
rozamiento: al cerrar rodeando una pieza, la fija a la palma en su pose actual
hasta ordenar abrir. Los otros tramos mantienen sus articulaciones flexibles.
Las órdenes normales del gripper se respetan; se han eliminado el cierre lento
y la retención al primer roce de la versión anterior. Una sola pinza puede
tener la unión activa a la vez; para transferirla, abrir primero la que sujeta.

Sus parámetros son:

- `initial_grasp="true"`: inicia con la pieza seleccionada por `grasp_from_tip`
  unida a la pinza derecha,
  sin esperar una nueva orden de cierre ni un primer contacto.
- `max_force="100"` y `max_torque="2"`: límites por eje, en N y Nm. Evitan
  impulsos ilimitados al enganchar; se adaptan al paso real del simulador.
- `erp="0.1"`: corrección de posición propia de la unión; no cambia el ERP
  del robot, la red ni otras articulaciones.
- `max_distance="0.01"`: tolerancia de proximidad a cada dedo, en metros.
- `min_closure="0.2"`: fracción mínima de cierre real de ambos dedos para
  agarrar después de soltar. La inicialización ajusta los dedos a la pieza elegida.
- `capture_xyz="0.077 0 0"` y `capture_half_extents="0.045 0.025 0.035"`:
  centro y semiejes de la región de agarre, en metros en el marco de la palma.
- `release_angle="0.03"`: tolerancia angular para detectar una apertura por
  posición; una velocidad de apertura suelta inmediatamente.
- Cada `<gripper>` identifica palma, dedos, servos y sus ángulos abiertos y
  cerrados. La condición solo afecta a la brida de esta escena.

Mientras está pegada, se omiten las colisiones entre la brida y esa palma y
sus dos dedos. Al soltar se reactivan al separarse, para evitar impulsos por
solapamiento. La unión conserva fuerzas y movimiento a través de Bullet;
no se teletransporta la brida ni se inmoviliza el robot.
Para crear la unión se usa la pose física actual, no la pose gráfica del
`MotionState`, que dentro del callback puede corresponder al paso anterior.

Al cambiar la discretización se recalculan masas, inercias y rigideces usando
la longitud real de cada tramo; las dimensiones y la masa total de la brida
se conservan. El aumento del módulo describe la rigidez del material, no un
valor angular idéntico para articulaciones de longitudes diferentes.
Las rigideces se calculan como EI/L para cada eje
de flexión y GJ/L para torsión, con resortes angulares implícitos para conservar
la diferencia entre ancho y espesor a 200 Hz. El solver limita la complacencia
para evitar inestabilidad con valores de rigidez extremadamente pequeños.
`density` está en kg/m³; `static_friction` y
`dynamic_friction` definen el contacto de la brida con los materiales de la
escena, salvo en los dedos que usan los del bloque `<gripper_contact>`.
Los parámetros de la tira aproximan nylon; los del apoyo son ajustables
y requieren validación dinámica del agarre en el simulador.

Para regenerar las piezas se necesita Python con numpy y scipy, únicamente
durante la preparación del asset:

```bash
python3 prepare_zip_tie.py --segments 6
python3 prepare_zip_tie.py --segments 24
python3 prepare_zip_tie.py --segments 6 --check
python3 prepare_zip_tie.py --segments 24 --check
```

Las mallas derivadas ya se incluyen y el simulador no ejecuta este script.
Para otro número de tramos entre 2 y 64, generar antes esa variante con
`--segments N`, instalar los datos actualizados y configurar `segments="N"`.
Cada variante se escribe en `articulated_N` y no modifica las demás.
El directorio antiguo `articulated` se conserva para escenas anteriores que
referencien directamente ese asset. Las escenas sin `stiffness_scale` usan 1,0;
si omiten `segments`, se respeta el número del asset indicado sin plantilla.

Las comprobaciones geométricas están en `test/test_zip_tie_asset.py`. Verifican
la reproducción de los assets, mallas físicas convexas cerradas, medidas y
que ambos dedos alcancen la pieza de agarre inicial.
`test/test_zip_tie_midstrip_pose.py` comprueba, con 6 y 24 tramos, la distancia
de 30 cm a la punta y que ninguna pieza cruce las mallas físicas del robot
con los dedos ajustados. Estas comprobaciones no sustituyen la
comprobación dinámica del agarre y la liberación en el simulador.
También comprueban que el cargador conserve vértices únicos, que no se active
el refinado problemático y que las varianzas iniciales del elipsoide sean positivas.
Las variantes corregidas de 6 y 24 se han comprobado con el ejecutable existente:
arranque, confirmación del agarre y 100 pasos a 200 Hz, conservando posiciones
y velocidades válidas del robot. Esta prueba corta no evalúa manipulaciones
prolongadas ni garantiza la retención de la brida bajo cualquier movimiento.

## Inserción bimanual con la brida XPBD

`cirtesub_cirtesu_zip_tie_pbd_bimanual_insertion.launch.py` carga la escena
`cirtesub_cirtesu_zip_tie_pbd_bimanual_insertion.scn`. La pinza izquierda fija
la cabeza y el soporte. La derecha fija la tira a 10 cm de la punta libre.
Los agarres siguen a las palmas mediante sujeciones cinemáticas. Con los servos
en su posición inicial, la cuerda entre los extremos interiores de las
sujeciones mide 0,378 m y el arco mide 0,445 m. La flexión conserva los
parámetros de la escena XPBD de una pinza.

Cuando la cuerda excede el arco libre, el actuador aplica fuerzas opuestas
entre los puntos de agarre. La rigidez es de 2000 N/m, el amortiguamiento
durante la separación de 20 N·s/m y el límite de 60 N. A partir de 40 N se
avisa como máximo una vez cada dos segundos. La tira tensa se dibuja recta y
roja. Si las palmas superan la longitud disponible, la separación adicional
aparece en los bordes del tramo libre y las mallas conservan su longitud.

- `/cirtesub/brida/tip_pose` publica `PoseStamped` en
  `cirtesub/alpha_right/standard_jaws_tool`, con el giro local de 180° en X.
- `/cirtesub/brida/head_pose` publica `PoseStamped` en
  `cirtesub/alpha_left/standard_jaws_tool`, con los ejes del asset.
- `/cirtesub/brida/tension` publica `std_msgs/msg/Float64MultiArray` con
  `data = [exceso_m, fuerza_N]` del último paso de Bullet. El exceso es la
  cuerda menos el arco libre.
- `/cirtesub/brida/markers` publica `MarkerArray` en la herramienta derecha,
  con la tira, sus extremos y una esfera en cada agarre.
