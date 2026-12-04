# Corredor verde en FPGA: acelerador de rutas adaptativas y prioridad semafórica para vehículos de emergencia

**Pablo Robles, Diego Camargo Padilla y Bruno García**
Sistemas Embebidos, Universidad de las Américas Puebla (UDLAP) — San Andrés Cholula, Puebla, México

---

> **Resumen —** Desarrollamos un sistema para calcular una ruta de costo mínimo para una ambulancia y coordinar los semáforos virtuales de los cruces por donde debe pasar. Utilizamos una ciudad de 8×8 intersecciones y 112 calles, donde cada una tiene un costo que cambia dependiendo del tráfico o de un cierre. El cálculo de rutas se implementó en una DE10-Lite con Verilog y 64 elementos de procesamiento que realizan relajaciones sincrónicas. También integramos máquinas de estados para la prioridad semafórica, un enlace UART mediante ESP32 y una aplicación en Python para representar los recorridos. Comparamos el algoritmo de referencia con Dijkstra: las pruebas pasaron en 506 casos aleatorios y dos casos fijos. En la demostración física, los displays muestran el origen 9, el destino 45 y un costo de 8 unidades. El sistema se estudia como una ciudad simulada, sin conexión con semáforos de tránsito reales.
>
> **Palabras clave —** FPGA, DE10-Lite, Bellman-Ford paralelo, cálculo de rutas, prioridad semafórica, Verilog, ESP32, UART.

---

## Tabla de contenidos

- [I. Introducción](#i-introducción)
- [II. Antecedentes y trabajos relacionados](#ii-antecedentes-y-trabajos-relacionados)
- [III. Modelo de ciudad y algoritmo](#iii-modelo-de-ciudad-y-algoritmo)
- [IV. Arquitectura e implementación](#iv-arquitectura-e-implementación)
- [V. Pruebas y resultados](#v-pruebas-y-resultados)
- [VI. Análisis y responsabilidad del diseño](#vi-análisis-y-responsabilidad-del-diseño)
- [VII. Tiempo de ejecución](#vii-tiempo-de-ejecución)
- [VIII. Integración en una ciudad inteligente](#viii-integración-en-una-ciudad-inteligente)
- [IX. Escalamiento y costo en hardware](#ix-escalamiento-y-costo-en-hardware)
- [X. Trabajo a futuro: comunicación entre vehículos](#x-trabajo-a-futuro-comunicación-entre-vehículos)
- [XI. Conclusiones](#xi-conclusiones)
- [Archivos complementarios](#archivos-complementarios)
- [Referencias](#referencias)
- [Estructura del repositorio y ejecución](#estructura-del-repositorio-y-ejecución)

---

## I. Introducción

Cuando una ambulancia se dirige a una emergencia, el camino más corto no necesariamente es el más conveniente. Una calle puede estar congestionada, quedar cerrada o tener una espera larga en un semáforo. Por eso nuestro proyecto aborda dos decisiones que deben trabajar juntas: elegir por dónde se moverá el vehículo y preparar los cruces para que pueda avanzar. La FHWA explica que la prioridad para vehículos de emergencia puede alterar el ciclo normal de los semáforos y requiere transiciones de seguridad y recuperación [1].

Construimos una ciudad simulada de 64 cruces sobre una FPGA DE10-Lite. A diferencia de calcular una sola ruta fija, cada calle tiene un peso modificable que representa el costo de circular por ella. Cuando cambiamos esos valores, el sistema vuelve a calcular el recorrido. El control de semáforos se realiza mediante máquinas de estados por intersección, mientras que una aplicación en Python muestra las calles, los cierres y el camino seleccionado.

El objetivo fue integrar ambas funciones dentro de un diseño digital y poder observarlas tanto en la computadora como en la tarjeta. El proyecto parte de la propuesta presentada en la primera entrega [2]; la implementación que presentamos aquí utiliza comunicación UART con un ESP32 para la visualización en computadora, además de los displays y LEDs de la FPGA.

## II. Antecedentes y trabajos relacionados

Existen propuestas que combinan decisiones de ruta y control semafórico. EMVLight, de Su y colaboradores, utiliza aprendizaje por refuerzo descentralizado para coordinar el paso de vehículos de emergencia [3]. Nuestro enfoque es diferente: usamos una arquitectura determinista en Verilog y trabajamos con un modelo urbano acotado.

En el área de control de intersecciones, Mohamad Hadis y colaboradores presentaron un controlador semafórico sobre FPGA con detección simulada de vehículos de emergencia [4]. Ese trabajo se enfoca en el funcionamiento de un cruce; nosotros integramos la elección de una ruta a través de varios cruces. Por otra parte, Nery, da Costa Sena y Guedes desarrollaron un sistema de búsqueda de caminos sobre FPGA para cómputo cercano a la red [5]. Esteves y colaboradores también estudiaron aceleradores de hardware para resolver caminos mínimos en navegación robótica [6]. Estos antecedentes muestran que la FPGA puede usarse para calcular rutas, pero nuestro trabajo reúne ese cálculo con la prioridad semafórica en la misma simulación.

## III. Modelo de ciudad y algoritmo

### III-A. Representación del mapa

La ciudad se representa como un grafo $G = (V, E)$, con $|V| = 64$ intersecciones y $|E| = 112$ calles bidireccionales. Hay 56 calles horizontales y 56 verticales. Cada nodo se identifica con un número entre 0 y 63. El costo de una calle ocupa 4 bits y puede tomar los siguientes valores:

```math
(1)\quad w_e = \begin{cases} 0, & \text{calle cerrada,} \\ 1, & \text{tránsito normal,} \\ 2, \dots, 15, & \text{congestión.} \end{cases}
```

Una ruta $P$ se evalúa sumando sus costos positivos:

```math
(2)\quad C(P) = \sum_{e \in P} w_e, \qquad w_e > 0.
```

El resultado representa unidades del modelo; no equivale directamente a minutos de recorrido. En la aplicación podemos elegir el origen y el destino, modificar una calle o generar escenarios con varios cierres y penalizaciones.

### III-B. Relajaciones paralelas

Para calcular la ruta usamos una variante sincrónica de Bellman-Ford [7], en lugar de recorrer los nodos de forma secuencial. Cada uno de los 64 elementos de procesamiento (PE) revisa las alternativas que llegan desde sus vecinos. La actualización de distancia es

```math
(3)\quad d_v^{(k+1)} = \min\left\{ d_v^{(k)}, \; \min_{u \in N(v),\, w(u,v) > 0} \left[ d_u^{(k)} + w(u,v) \right] \right\}.
```

Inicialmente, la distancia al origen es cero y las demás se consideran infinitas. Los PE trabajan en paralelo durante 63 rondas, suficientes para propagar una ruta óptima en un grafo de 64 nodos con pesos positivos. Después, el motor reconstruye el camino a partir de los predecesores y obtiene la secuencia que seguirá el vehículo. Las 63 rondas corresponden a la etapa de relajación; la inicialización y la reconstrucción utilizan pasos adicionales.

Para revisar el resultado, programamos una versión secuencial de Dijkstra [8] en el modelo de referencia. La comparación permite verificar los costos calculados sin suponer que ambas implementaciones tienen la misma organización interna.

### III-C. Prioridad de los semáforos

Cada cruce tiene una máquina de estados finitos (FSM). Cuando la ambulancia necesita pasar, el controlador recibe una solicitud y realiza la transición por amarillo y despeje antes de habilitar el verde del eje correspondiente. Después regresa al ciclo normal. En el diseño se revisa que no se concedan al mismo tiempo dos verdes para movimientos incompatibles. Así, el avance del vehículo depende tanto del camino calculado como de la autorización virtual del cruce [1].

## IV. Arquitectura e implementación

### IV-A. Bloques del sistema

La DE10-Lite utiliza un dispositivo MAX 10, adecuado para integrar el cálculo digital, la lógica secuencial y las salidas físicas del prototipo [9]. El módulo principal organiza el motor de rutas, las FSM, la comunicación serie y los indicadores de la tarjeta. La Tabla I resume los archivos principales.

**Cuadro I. Módulos principales de Verilog**

| Archivo | Función |
|---|---|
| [`pe_node.v`](rtl/pe_node.v) | Compara distancias entre nodos vecinos. |
| [`route_engine.v`](rtl/route_engine.v) | Ejecuta relajaciones y reconstruye la ruta. |
| [`fsm_intersection.v`](rtl/fsm_intersection.v) | Coordina fases y prioridad por cruce. |
| [`uart_link.v`](rtl/uart_link.v) | Recibe los parámetros y envía datos. |
| [`hex7seg.v`](rtl/hex7seg.v) | Controla los displays de siete segmentos. |
| [`green_corridor_top.v`](rtl/green_corridor_top.v) | Conecta todos los módulos con la FPGA. |

El diagrama RTL generado en Quartus es extenso porque muestra numerosos registros y conexiones, incluidas las 64 instancias de las FSM. En él identificamos el motor `route_engine.v`, el enlace `uart_link.v`, los registros de pesos `cfg_weights` y los decodificadores de los displays. Para consultar las cuatro páginas completas y ampliar las conexiones dejamos el archivo **[docs/RTL.pdf](docs/RTL.pdf)** en este repositorio. Los módulos de código se encuentran en la carpeta [`rtl/`](rtl/) del proyecto.

### IV-B. Comunicación con la computadora

Para modificar los pesos y visualizar la ciudad usamos una aplicación de escritorio hecha en Python y Tkinter. La computadora se conecta al ESP32 por USB serie a 115200 baudios y el ESP32 sirve como puente de comunicación con la FPGA mediante UART a 9600 baudios. La PC envía origen, destino y los 112 pesos de las calles; la FPGA devuelve datos de la ruta, posición del vehículo y estado del sistema.

En la aplicación, las calles verdes corresponden al recorrido seleccionado, las rojas a calles cerradas y las anaranjadas a calles con congestión. También podemos observar una representación del vehículo mientras avanza por la ciudad simulada. En la FPGA, los LEDs muestran estados del sistema y los seis displays presentan el origen, destino y costo.

## V. Pruebas y resultados

### V-A. Comparación de algoritmos

Ejecutamos `tools/test_software.py`, que compara el modelo de relajaciones paralelas en Python con Dijkstra. La prueba utiliza escenarios con diferentes orígenes, destinos y combinaciones de calles abiertas, cerradas o congestionadas. Obtuvimos el mensaje `PASS 506 randomized/reference cases and 2 fixed cases`. Los dos escenarios fijos incluyen una ruta de 0 a 63 con costo 14 cuando todas las calles tienen peso 1 y el caso de todas las calles cerradas, donde no existe camino.

La coincidencia de costos muestra que el modelo de referencia obtiene rutas válidas en las configuraciones probadas. Este resultado se refiere a la ejecución del programa de comparación, que usamos como referencia para el diseño [10].

### V-B. Escenarios en el mapa

En la Fig. 1 mostramos dos escenarios creados con el mismo modelo de 64 nodos. En el primero todas las calles tienen peso 1 y la ruta de 0 a 63 cuesta 14 unidades. En el segundo modificamos cierres y penalizaciones; el trayecto cambia para evitar los tramos que dejan de ser convenientes.

<p align="center">
  <img src="docs/images/simulacion_ciudad.png" alt="Simulación de la ciudad" width="720">
</p>

<p align="center"><em><b>Figura 1.</b> Simulación de la ciudad. Izquierda: ruta de costo mínimo con tráfico normal. Derecha: ruta adaptada a cierres y congestión. Las imágenes se generaron con el modelo y la lógica visual del proyecto.</em></p>

### V-C. Demostración en la DE10-Lite

En la tarjeta observamos los valores `09 2d 08`. Los dos primeros campos indican el origen 9 y el destino 45 en hexadecimal, mientras que el último muestra costo 8 en decimal. La distancia mínima entre los nodos 9 y 45 en una cuadrícula de 8 × 8 es

```math
(4)\quad |5 - 1| + |5 - 1| = 8,
```

El resultado mostrado en la tarjeta coincide con el costo de la ruta cuando las calles utilizadas tienen peso unitario. La Figura 2 muestra el montaje junto con la representación equivalente del recorrido entre los nodos 9 y 45.

<p align="center">
  <img src="docs/images/evidencia_hardware.png" alt="Evidencia en hardware DE10-Lite y ESP32" width="720">
</p>

<p align="center"><em><b>Figura 2.</b> Evidencia del proyecto. Izquierda: DE10-Lite y ESP32, con salida 09 2d 08. Derecha: ruta equivalente en el mapa entre los nodos 9 y 45.</em></p>

### V-D. Pruebas por módulo

También desarrollamos cuatro bancos de prueba: `tb_route_engine.v` para rutas, cierres y penalizaciones; `tb_fsm_intersection.v` para transiciones y verdes incompatibles; `tb_top.v` para integración y avance; y `tb_uart.v` para comunicación. Se encuentran en la carpeta [`tb/`](tb/) y están organizados para ejecutarse mediante `simulate_windows.bat`. El paquete del proyecto señala que la simulación Verilog y las pruebas físicas de serie no se ejecutaron durante su empaquetado, de modo que conviene registrar esos resultados en una siguiente iteración [10].

## VI. Análisis y responsabilidad del diseño

Una ventaja de la FPGA es que los PE evalúan sus distancias simultáneamente en cada ronda. Esto organiza el cálculo como operaciones paralelas en lugar de un ciclo secuencial sobre todos los nodos. Al mismo tiempo, usar un peso por calle refleja la diferencia entre un camino corto y otro más congestionado.

En los semáforos, dar prioridad a la ambulancia no equivale a cambiar la luz directamente a verde. Se incluyen fases intermedias para que la solicitud respete el orden lógico de los cruces. Aunque se trate de una simulación, el problema representa decisiones que afectarían a conductores y peatones. Por eso se distingue el costo abstracto de un tiempo real y no se presentan resultados como mediciones de reducción de accidentes o minutos en una ciudad real [1].

### VI-A. Campos de mejora

La siguiente etapa debería completar la validación del hardware: ejecutar los cuatro testbenches, registrar compilación y ajuste en Quartus, y comparar rutas, costos y estados de la tarjeta con el modelo de referencia. También conviene medir elementos lógicos, registros, memoria, frecuencia máxima alcanzada, consumo y estabilidad de UART; el proyecto no incluye un reporte de utilización de recursos ni mediciones de rendimiento físico.

El modelo usa pesos abstractos. Una mejora sería estimarlos con datos agregados de velocidad, longitud de calle, incidentes y espera semafórica, e indicar la incertidumbre del cálculo. Para actualizaciones frecuentes, se podrían enviar solo los cambios de calles en vez de toda la configuración, validar paquetes y definir una respuesta segura ante pérdida de comunicación.

Antes de cualquier uso vial real harían falta requisitos de seguridad más amplios: coordinación entre cruces vecinos, prevención de conflictos con peatones y otras emergencias, operación normal ante fallas, registro de eventos y pruebas con controladores certificados. La versión actual es una simulación académica y no debe conectarse a infraestructura vial real [10].

## VII. Tiempo de ejecución

La restricción `green_corridor.sdc` fija un reloj de 50 MHz, equivalente a 20 ns por ciclo. El motor de rutas ejecuta 63 rondas síncronas y luego reconstruye el camino con los predecesores. La reconstrucción requiere un ciclo por tramo y un ciclo para reconocer el origen. Para una ruta de $H$ tramos, el diseño necesita aproximadamente $65 + H$ ciclos desde que acepta el inicio hasta que indica que está listo.

**Estimación derivada del RTL:** el tiempo es $(65 + H) \times 20\text{ ns}$. Para el recorrido de 9 a 45, de 8 tramos, son unos 73 ciclos o 1.46 microsegundos. Para el máximo de 63 tramos en una ciudad de 64 nodos, son unos 128 ciclos o 2.56 microsegundos. Es una estimación del cálculo en la FPGA, no una medición física.

El tiempo completo de respuesta es distinto. El comando UART contiene 115 bytes (comando, origen, destino y 112 pesos); a 9600 baudios y 8N1 tarda cerca de 120 ms en transmitirse por ese enlace, sin contar USB/ESP32 ni el procesamiento del anfitrión. La animación, configurada a 2 s por cruce, es una escala visual y no el tiempo del algoritmo ni una predicción de viaje. Para medir el sistema se recomienda registrar aceptación del comando y activación de `ready`, separando el tiempo de UART, cálculo y movimiento simulado.

## VIII. Integración en una ciudad inteligente

Una posible arquitectura tendría cuatro niveles. (1) Sensores viales y vehículos reportan velocidades agregadas, cierres e incidentes. (2) Un centro de gestión de tráfico o nodos de cómputo de borde validan esos datos y actualizan el grafo. (3) El vehículo de emergencia solicita prioridad y recibe una ruta recomendada; los vehículos inteligentes cercanos reciben avisos de aproximación y alternativas de desvío. (4) Controladores semafóricos compatibles aplican una solicitud solo después de comprobar fases seguras y coordinación local.

La FPGA podría servir como prototipo de cálculo para un cruce o una zona. Una interfaz V2X permitiría avisos entre vehículos e infraestructura; los mensajes autenticados y la protección contra avisos falsos serían requisitos básicos, relacionados con los servicios de seguridad vehicular de IEEE 1609.2 [11]. La versión actual solo tiene un enlace local ESP32-UART y una aplicación de escritorio; no integra radio V2X, sensores urbanos, centro de tráfico ni controladores certificados.

La recomendación de ruta no debe forzar maniobras. Cada cruce debe poder rechazar solicitudes incompatibles y volver a un ciclo seguro si pierde conectividad. Para proteger la privacidad, se pueden compartir avisos de emergencia y condiciones de calle con identificadores temporales y retención limitada, sin distribuir historiales personales de ubicación.

## IX. Escalamiento y costo en hardware

La implementación asigna un PE y una FSM por intersección. Para una cuadrícula de $s \times s$, hay $V = s^2$ cruces y $E = 2s(s-1)$ calles. Por ello, PE y FSM crecen aproximadamente con el número de cruces; el almacenamiento de pesos crece con el número de calles. Las rondas de relajación también aumentan con $V$, aunque los nodos se actualizan en paralelo en cada ronda.

| Cuadrícula | Cruces / PE / FSM | Calles | Pesos (bits) | Rondas |
|---|---|---|---|---|
| 8 × 8 (actual) | 64 | 112 | 448 | 63 |
| 16 × 16 | 256 (4×) | 480 (4.3×) | 1,920 (4.3×) | 255 (4.0×) |
| 32 × 32 | 1,024 (16×) | 1,984 (17.7×) | 7,936 (17.7×) | 1,023 (16.2×) |

La tabla cuenta bloques y bits; no representa dólares ni elementos lógicos sintetizados. En el peor caso, el tiempo crece aproximadamente con las rondas y la longitud del camino: pasar de 64 a 256 cruces puede multiplicar cerca de cuatro veces los PE/FSM y la latencia; llegar a 1,024 cruces multiplica los PE/FSM por 16 y la latencia máxima por unas 16. El ajuste real puede crecer más por comparadores, registros, conexiones y cierre de temporización.

No es posible afirmar el número de FPGA ni el costo monetario de una ciudad sin compilar en Quartus y conocer cobertura, frecuencia objetivo, entradas de tráfico y redundancia requerida. Como ruta gradual se propone probar primero 16 × 16 y medir síntesis; después, dividir la ciudad en zonas con ruta de alto nivel y rutas locales; y, si cada zona rebasa recursos o frecuencia, distribuirlas entre varias FPGA o equipos de borde. Esa división exige coordinar rutas y datos en los límites entre zonas.

## X. Trabajo a futuro: comunicación entre vehículos

Una ampliación sería instalar comunicación en los automóviles para que no solo la ambulancia y los semáforos reciban información. Mediante V2X, el sistema podría avisar a los vehículos cercanos sobre la ruta que seguirá un vehículo de emergencia.

Los automóviles que aún no entren al corredor podrían recibir alternativas por calles paralelas. La recomendación debería considerar también los costos de esas rutas para no trasladar todo el tráfico a una sola calle y actualizarse conforme cambien las condiciones. El intercambio necesitaría mensajes autenticados y protección frente a avisos falsos [11], además de respetar las decisiones de los conductores y limitar el uso de datos personales.

## XI. Conclusiones

Integramos cálculo de rutas, prioridad semafórica virtual y comunicación entre la DE10-Lite y una aplicación de computadora. La ciudad de 64 nodos permite modificar el costo de cualquier calle y observar cómo cambia el trayecto. La comparación del modelo de referencia con Dijkstra pasó 506 casos aleatorios y dos fijos. En la demostración física, los displays presentaron el recorrido del nodo 9 al 45 con costo 8, consistente con calles de peso unitario.

El análisis del RTL estima que el cálculo de ruta toma microsegundos en el reloj configurado; la transmisión UART y la animación aportan tiempos separados. El escalamiento aumenta los bloques de procesamiento y control aproximadamente con los cruces, por lo que ciudades más grandes requerirían síntesis, partición por zonas y pruebas de temporización. La integración con V2X y controladores urbanos es una línea futura, no una función de la versión actual.

## Archivos complementarios

El proyecto incluye los archivos Verilog en [`rtl/`](rtl/), las pruebas en [`tb/`](tb/) y el diagrama extendido de Quartus en [`docs/RTL.pdf`](docs/RTL.pdf).

## Referencias

1. Federal Highway Administration, *Traffic Signal Timing Manual*, cap. 9, “Traffic Signal Preemption.” [En línea]. Disponible: https://ops.fhwa.dot.gov/publications/fhwahop08024/chapter9.htm.
2. P. Robles, D. Camargo y B. García, *Corredor verde en FPGA: acelerador de rutas adaptativas y prioridad semafórica para vehículos de emergencia*, propuesta de proyecto CACEI–ABET SO-4, Universidad de las Américas Puebla, 2026.
3. H. Su, Y. D. Zhong, B. Dey y A. Chakraborty, “EMVLight: A decentralized reinforcement learning framework for efficient passage of emergency vehicles,” en *Proc. AAAI Conf. Artificial Intelligence*, vol. 36, núm. 4, pp. 4593–4601, 2022, doi: 10.1609/aaai.v36i4.20383.
4. N. S. Mohamad Hadis et al., “Design and implementation of smart traffic light controller with emergency vehicle detection on FPGA,” *Int. J. Reconfigurable and Embedded Systems*, vol. 14, núm. 1, pp. 48–59, 2025, doi: 10.11591/ijres.v14.i1.pp48-59.
5. A. S. Nery, A. da Costa Sena y L. S. Guedes, “An efficient pathfinding system in FPGA for edge/fog computing,” *Int. J. Grid and Utility Computing*, vol. 10, núm. 3, pp. 212–223, 2019, doi: 10.1504/IJGUC.2019.099687.
6. L. T. C. Esteves, W. L. A. de Oliveira y P. C. M. de A. Farias, “Analysis and construction of hardware accelerators for calculating the shortest path in real-time robot route planning,” *Electronics*, vol. 13, núm. 11, art. 2167, 2024, doi: 10.3390/electronics13112167.
7. R. Bellman, “On a routing problem,” *Quarterly of Applied Mathematics*, vol. 16, núm. 1, pp. 87–90, 1958.
8. E. W. Dijkstra, “A note on two problems in connexion with graphs,” *Numerische Mathematik*, vol. 1, pp. 269–271, 1959.
9. Intel Corporation, *MAX 10 FPGA Device Overview*, documento técnico 683658. [En línea]. Disponible: https://cdrdv2-public.intel.com/666776/m10_overview-683658-666776.pdf.
10. Equipo del proyecto, *Corredor verde en FPGA: código RTL, banco de pruebas, modelo de referencia e interfaz Python*, material de desarrollo, UDLAP, 2026.
11. IEEE, *IEEE Standard for Wireless Access in Vehicular Environments—Security Services for Application and Management Messages*, IEEE Std 1609.2-2025, 2025.

---

## Estructura del repositorio y ejecución

> Ciudad académica simulada; no hay conexión con infraestructura vial real. 64 intersecciones, 112 calles no dirigidas con peso 0 (cerrada), 1 (normal) o 2–15 (congestión). Los costos son abstractos, no minutos de recorrido.

```
Reporte-Proyecto-Final/
├── rtl/                 # Verilog: pe_node, route_engine, fsm_intersection, uart_link, hex7seg, green_corridor_top
├── tb/                  # Testbenches: tb_route_engine, tb_fsm_intersection, tb_top, tb_uart
├── quartus/             # green_corridor.qpf / .qsf / .sdc (DE10-Lite, MAX 10, 50 MHz)
├── esp32/uart_bridge/   # Firmware puente USB (115200) <-> UART FPGA (9600 8N1)
├── tools/               # control_center.py (GUI Tkinter), software_reference.py, test_software.py
├── scripts/             # simulate_windows.bat, simulate.sh (Icarus Verilog)
├── docs/                # RTL.pdf (diagrama RTL de Quartus) e images/
├── requirements.txt
├── START_WINDOWS.bat
└── INSTALL_SERIAL.bat
```

### Modo offline (Windows / Python)

1. Instalar Python 3 con Tkinter y dar doble clic en `START_WINDOWS.bat` (no se necesita la dependencia serie en modo offline).
2. Elegir origen y destino (0–63). Con *Click street weight* se da clic en el centro de una calle para cambiar su peso.
3. Indicar el número de calles cerradas y congestionadas (suma ≤ 112) y pulsar *Random traffic*; *Clear traffic* reinicia los costos.
4. *Offline demo* calcula y anima la ruta. Rojo = cerrada, ámbar = congestión, verde = ruta. Los escenarios aleatorios pueden desconectar la ciudad.

### Compilación en Quartus (DE10-Lite)

Abrir `quartus/green_corridor.qpf` en Quartus Prime con soporte para MAX 10, compilar y programar el SOF generado mediante USB-Blaster.

- **KEY0**: reset activo en bajo. **KEY1**: botón de acción; muestrea los switches al presionarse:
  - `SW[7:6]=00` fija origen con `SW[5:0]`; `01` fija destino; `10` limpia pesos; `11` recalcula la ruta.
- **HEX5:4** origen (hex), **HEX3:2** destino (hex), **HEX1:0** costo en decimal (máx. 99; `EE` = inválido/no listo).
- **LEDs**: 9 KEY1 detectado, 8:7 reflejan `SW[7:6]`, 6 reset liberado, 0 ready, 1 valid, 2 busy, 3 driving, 4 arrived, 5 no route.
- Prueba rápida: liberar KEY0 (LEDR6 encendido), `SW[7:6]=11`, presionar KEY1 → LEDR9 se enciende y HEX1:0 muestra el costo (ruta por defecto 0→63 cuesta 14).

### Conexión ESP32 ↔ FPGA (UART)

- Cargar `esp32/uart_bridge/uart_bridge.ino` en el ESP32 si es necesario.
- Cableado (lógica de 3.3 V): ESP32 **GPIO17 TX → FPGA UART_RX (GPIO[0])**, ESP32 **GPIO16 RX → FPGA UART_TX (GPIO[1])**, **GND común**.
- Instalar la dependencia serie con `INSTALL_SERIAL.bat`, abrir `START_WINDOWS.bat`, elegir el puerto COM del ESP32 y pulsar *Connect* (cerrar antes el Serial Monitor de Arduino). Editar calles y pulsar *Calculate* para enviar la configuración completa.
- **Protocolo V4**: PC → FPGA: `C0`, origen, destino y 112 bytes de pesos. FPGA → PC: `A6 5A` + 88 bytes (origen, destino, vehículo, banderas, costo 16 bits LE, saltos, versión 4, máscara de ruta de 14 bytes, máscara de nodos de 8 bytes, 56 bytes de pesos empaquetados, 2 bytes en cero). FPGA a 9600 8N1; host del ESP32 a 115200.

### Pruebas

```bash
# Modelo de referencia (relajaciones paralelas) vs. Dijkstra
python3 tools/test_software.py        # en Windows: py tools/test_software.py
# Salida esperada: PASS 506 randomized/reference cases and 2 fixed cases

# Testbenches Verilog (requiere Icarus Verilog)
scripts/simulate_windows.bat          # Windows
bash scripts/simulate.sh              # Linux / macOS
```

> Nota: las pruebas de Python y la revisión de sintaxis se hicieron durante el empaquetado; la compilación en Quartus, la simulación Verilog y las pruebas físicas serie/GUI no se ejecutaron en ese entorno de empaquetado.