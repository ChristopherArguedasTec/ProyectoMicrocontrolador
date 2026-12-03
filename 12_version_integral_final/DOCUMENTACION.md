# Documentación técnica: versión integral final

Esta es la versión que se entrega del carro seguidor de línea. Reúne todo lo desarrollado entre V1 y V13: seguimiento de línea, detección de colores, acciones por color, conteo de segmentos, bifurcación en "Y" y mando desde la Raspberry Pi por I2C.

| Archivo | Corre en | Qué hace |
|---|---|---|
| [`Version_final_Interfaz_y_funcionalidades.ino`](Version_final_Interfaz_y_funcionalidades/Version_final_Interfaz_y_funcionalidades.ino) | ESP32 DevKit V1 | Control del carro en tiempo real y esclavo I2C |
| [`pi/protocolo_esp32.py`](pi/protocolo_esp32.py) | Raspberry Pi 5 | Arma, envía y verifica las tramas I2C |
| [`pi/interfaz_web.py`](pi/interfaz_web.py) | Raspberry Pi 5 | Interfaz web NiceGUI en el puerto 8080 |
| [`INSTALACION.txt`](INSTALACION.txt) | — | Instalación desde cero y pruebas de aceptación |

El código es el mismo de la entrada 11 (V13). En esta entrada se le agregó documentación: un encabezado en cada archivo, una descripción de cada función y comentarios en las constantes y en las máquinas de estado. Para comprobar que no cambió nada más, se comparó el firmware con los comentarios eliminados y los `.py` por su árbol sintáctico sin docstrings: el código es idéntico.

---

## 1. Arquitectura

```mermaid
flowchart LR
    U[Navegador] -- "HTTP :8080" --> PI
    subgraph PI[Raspberry Pi 5]
      W[interfaz_web.py<br/>NiceGUI] --> P[protocolo_esp32.py<br/>tramas + CRC-8]
    end
    P -- "I2C bus A<br/>100 kHz, esclavo 0x42" --> ESP
    subgraph ESP[ESP32 DevKit V1]
      L[loop: control cada 5 ms]
    end
    COL[APDS-9960] -- "I2C bus B (Wire1)<br/>+ INT → GPIO 27" --> ESP
    IR[BFD-1000<br/>5 sensores IR] --> ESP
    ESP -- "PWM 20 kHz + dirección" --> DRV[TB6612FNG] --> M[4 motores TT]
```

Las tareas están repartidas así:

- **ESP32:** todo lo que necesita tiempo real. Lee los sensores, ejecuta el control PD, detecta los colores, hace las acciones y la bifurcación, y aplica los paros de seguridad. No depende de la Pi para seguir la línea.
- **Raspberry Pi:** la interfaz con el usuario. Manda INICIO y FIN, cambia la configuración y muestra el estado y los contadores. Si deja de comunicarse, el ESP32 detiene el carro en 1 s.

### Conexiones

| Función | ESP32 | Otro extremo |
|---|---|---|
| I2C con la Pi (bus A) | GPIO 21 SDA, 22 SCL, GND | Pi pin 3, pin 5, pin 6 |
| I2C del APDS-9960 (bus B) | GPIO 32 SDA, 33 SCL | SDA, SCL del sensor |
| Interrupción de color | GPIO 27 (entrada con pull-up, flanco de bajada) | INT del APDS-9960 |
| Sensor de línea S1…S5 | GPIO 39, 36, 34, 35, 19 | BFD-1000 (LOW = negro) |
| Rueda izquierda | PWMA 25, AIN1 26, AIN2 14 | TB6612FNG canal A |
| Rueda derecha | PWMB 13, BIN1 16, BIN2 17 | TB6612FNG canal B |
| Habilitación del driver | STBY 4 | TB6612FNG |
| LED de estado y botón | GPIO 2 (LED), GPIO 0 (BOOT) | En la placa |

Los motores se alimentan con 2 celdas 18650 (8.4 V con carga completa) por VM del driver. El ESP32 se alimenta por USB desde la Pi y todas las tierras están unidas.

---

## 2. Organización del firmware

El `.ino` tiene nueve secciones, marcadas con encabezados en el código:

| # | Sección | Contenido principal |
|---|---|---|
| 1 | Constantes de configuración | Pines, PWM, ganancias PD, tiempos, protocolo |
| 2 | Variables de estado | Máquina de estados, Y, colores, acciones, historial |
| 3 | APDS-9960 | `iniciarRGB`, `isrRGB`, `actualizarRGB`, `clasificarRGB` |
| 4 | Motores | `mover`, `frenar`, `soltar`, `detenerPorSeguridad`, `actualizarLed` |
| 5 | Seguimiento de línea | `seguirLinea`, `calcularComando`, búsqueda, giro, `atenderBifurcacion` |
| 6 | INICIO y FIN | `iniciarMarcha`, `detenerMarcha` |
| 7 | Interfaz local, registros y acciones | Comandos seriales, registros en RAM, freno, retroceso y velocidad |
| 8 | Comunicación I2C | `alRecibirComando`, `procesarComando`, `llenarEstado`, `revisarWatchdog` |
| 9 | setup() y loop() | Configuración inicial y lazo principal |

### Interrupciones

| Interrupción | Fuente | Qué hace dentro | Quién completa el trabajo |
|---|---|---|---|
| `isrRGB()` (en IRAM) | Flanco de bajada del INT del APDS-9960 en GPIO 27 | Pone `avisoRGB = true` | `actualizarRGB()` lee el sensor por I2C en el loop |
| `alRecibirComando()` | La Pi escribe en el bus A (callback de `Wire`) | Copia hasta 6 bytes y pone `hayComandoNuevo = true` | `procesarComando()` al inicio del loop |

Dentro de las interrupciones no se hace I2C, ni se imprime, ni se mueve un motor. Solo se levantan banderas, y el loop hace el resto.

### Lazo principal

En cada vuelta de `loop()`, sin bloquear:

1. Procesa el comando I2C pendiente.
2. Revisa el watchdog, termina el freno pendiente, atiende el botón BOOT, lee el sensor de color si hay dato nuevo y actualiza el LED.
3. Si el carro está en marcha y pasaron 5 ms desde el último ciclo, ejecuta un **ciclo de control**, con este orden de prioridad:

| Prioridad | Bloque | Condición |
|---|---|---|
| 1 | Lectura IR y estadísticas | Siempre |
| 2 | Diagnóstico IR | Solo si `DIAG ON` (pruebas) |
| 3 | Vencimiento de la anticipación de color | El color confirmado no se cruzó en 300 ms |
| 4 | Inicio del cruce de color | Los IR pierden la línea y hay un color confirmado y válido |
| 5 | Cruce y acción en curso | Estado `CRUZANDO_COLOR` |
| 6 | Bifurcación en Y | Marca negra transversal |
| 7 | Giro asistido | Solo un sensor extremo ve la línea |
| 8 | Verificación de recuperación | Durante `BUSCANDO` |
| 9 | Lógica base | Tolerancia y búsqueda, paro por todo negro, o control PD |
| 10 | Salida | Aplica motores, registra el ciclo y traza |

---

## 3. Máquina de estados

```mermaid
stateDiagram-v2
    [*] --> DETENIDO
    DETENIDO --> SIGUIENDO: INICIO (hay línea y dato RGB)
    SIGUIENDO --> TOLERANCIA: 0 sensores en negro
    TOLERANCIA --> SIGUIENDO: vuelve la línea
    TOLERANCIA --> BUSCANDO: más de 100 ms sin línea
    BUSCANDO --> SIGUIENDO: 3 lecturas útiles confirmadas
    SIGUIENDO --> GIRO: solo un extremo ve la línea
    GIRO --> SIGUIENDO: centro, lado opuesto o 300 ms
    GIRO --> BUSCANDO: más de 120 ms sin línea
    SIGUIENDO --> CRUZANDO_COLOR: color confirmado y los IR pierden la línea
    CRUZANDO_COLOR --> SIGUIENDO: línea útil al otro lado del segmento
    SIGUIENDO --> BIFURCACION: 5 sensores en negro (3 lecturas)
    BIFURCACION --> SIGUIENDO: rama elegida confirmada y centrada
    SIGUIENDO --> DETENIDO: FIN, watchdog o paro de seguridad
```

Cualquier estado vuelve a `DETENIDO` con FIN, con el watchdog o con un paro de seguridad. La Pi recibe un estado simplificado (byte D0 de `LEER_ESTADO`):

| Estado interno | Se informa como |
|---|---|
| `DETENIDO` | 0 `DETENIDO` |
| `SIGUIENDO`, `TOLERANCIA`, `GIRO` | 1 `SIGUIENDO` |
| `CRUZANDO_COLOR` con freno | 2 `FRENANDO` |
| `CRUZANDO_COLOR` con retroceso, retorno o reentrada | 3 `RETROCEDIENDO` |
| `BUSCANDO` | 4 `BUSCANDO` |
| `CRUZANDO_COLOR` sin acción | 5 `CRUZANDO_COLOR` |
| `BIFURCACION` | 6 `BIFURCACION` |

---

## 4. Seguimiento de línea

### Error y control PD
Cada sensor tiene un peso: S1 = −2, S2 = −1, S3 = 0, S4 = +1, S5 = +2. El error es el promedio de los pesos de los sensores que ven negro, entre −2 y +2; un valor negativo indica que la línea está a la izquierda.

$$e_f[k] = e_f[k-1] + \alpha\,(e[k] - e_f[k-1]),\qquad \alpha = 0.2$$

$$u = K_P\,e_f[k] + K_D\,(e_f[k] - e_f[k-1])$$

La velocidad base baja en las curvas: $base = PWM_{BASE}\,(1 - 0.3\,|e_f|/2)$. La corrección frena solo la rueda del lado de la línea. Si la corrección es grande, esa rueda puede invertir el giro hasta −base, lo que permite tomar curvas cerradas.

### Perfiles de velocidad
Al encender, `setup()` deja activos dos perfiles. Las ganancias se escalan con la velocidad para conservar el mismo comportamiento:

| Parámetro | Lenta (al arrancar) | Rápida |
|---|---|---|
| PWM_BASE | 360 (≈ 3.0 V) | 480 (≈ 3.9 V) |
| KP = 0.6 · PWM_BASE | 216 | 288 |
| KD = 1.5 · PWM_BASE | 540 | 720 |
| PWM de cruce de color | 308 | 411 |

Ninguna orden supera **548 = 4.5 V / 8.4 V × 1023**, el voltaje nominal de los motores. `setup()` se detiene con error si ese límite superara el 70 % (716).

### Pérdida de línea
1. **Tolerancia (100 ms):** mantiene la última orden, porque la línea suele reaparecer.
2. **Búsqueda:** gira sobre su eje hacia el último lado donde vio la línea, en pulsos de 80 ms (PWM 411) con 40 ms de freno entre pulsos. Hace 4 tramos de 3, 6, 9 y 12 pulsos, y cambia de sentido en cada tramo.
3. **Verificación:** cuando un sensor ve negro, frena, espera 25 ms y exige 3 lecturas útiles seguidas antes de volver a seguir la línea.
4. Si se acaban los tramos o pasan 4.5 s, se detiene con el motivo 1.

### Giro asistido
Si solo S1, o solo S5, ve la línea con el centro en blanco, se trata de una curva cerrada. Entonces la rueda interior se detiene y la exterior avanza hasta que S3 vuelva a ver la línea, o por un máximo de 300 ms.

---

## 5. Detección de colores

### Configuración del APDS-9960
| Registro | Valor | Efecto |
|---|---|---|
| ATIME | 0xF6 | 10 ciclos × 2.78 ms = 27.8 ms por conversión |
| CONTROL | 0x02 | Ganancia 16x |
| PERS | 0 | Interrumpe en cada conversión |
| Umbrales 0x84…0x87 | bajo 0xFFFF, alto 0 | Cualquier valor queda fuera de la ventana, así que interrumpe siempre |
| ENABLE | 0x13 | PON + AEN + AIEN |

Cada vez que termina una conversión, el sensor baja el pin INT y la ISR levanta la bandera. `actualizarRGB()` lee el STATUS y los 8 bytes de datos, y después borra la interrupción (CICLEAR). Si se pierde un flanco, de todos modos consulta el sensor cada 45 ms.

### Clasificación
Se usan proporciones respecto a R + G + B, porque dependen menos de la distancia y de la luz que los valores absolutos:

| Resultado | Regla |
|---|---|
| NINGUNO | R + G + B < 60, o algún canal saturado (≥ 10250) |
| ROJO | R ≥ 45 % |
| VERDE | G ≥ 40 % y G supera a R y a B por al menos 4 puntos porcentuales |
| AZUL | B ≥ 45 % |

Las reglas opcionales de "firma roja" y "firma verde" quedaron apagadas en la versión final.

### Anticipación y cruce
- **Anticipación:** el sensor de color está adelante de los IR. Cuando lee el mismo color 2 veces seguidas mientras el carro sigue la línea, ese color queda *pendiente*.
- **Cruce:** si los IR pierden la línea mientras hay un color pendiente (dentro de 300 ms), el carro entra a `CRUZANDO_COLOR`. Ahí cuenta el segmento, ejecuta la acción y avanza recto. Lo hace al revés de cuando pierde la línea normalmente, que es cuando empieza a buscarla.
- **Fin del cruce:** termina con una lectura IR útil al otro lado. Si pasan 800 ms o el dato de color deja de ser válido, se detiene con el motivo 3.

---

## 6. Acciones por color

Las acciones se asignan desde la interfaz. Al encender, todas están en "Ninguna".

| Acción | Código | Comportamiento |
|---|---|---|
| Ninguna | 0 | Solo cuenta el segmento |
| Frenar | 1 | Frena 10 s y continúa |
| Retroceso | 2 | Frena 150 ms, retrocede 3 s, frena 150 ms, avanza 3 s por el mismo camino y vuelve a entrar al color (máximo 800 ms) |
| Velocidad | 3 | Alterna entre la velocidad lenta y la rápida |

**Retroceso sin encoders:** el carro guarda en un búfer circular las órdenes de motor de cada ciclo de 5 ms, con 700 muestras, lo que cubre más de 3 s. El retroceso reproduce esas órdenes de la más reciente a la más antigua, con el signo invertido. Después, el retorno las reproduce de nuevo hacia adelante. Si no hay 3 s de historial continuo, por ejemplo justo después de INICIO, el carro se detiene con el motivo 5.

**Mismo color antes de 15 s:** el segmento se cuenta, pero la acción no se repite. Esto evita que un mismo segmento dispare su acción dos veces, por ejemplo al volver a entrar al color después del retroceso. Las acciones ignoradas se muestran en la interfaz, y cada INICIO borra estos bloqueos.

Todas las acciones avanzan un paso por ciclo y no bloquean el programa, así que FIN y el watchdog siguen funcionando durante el freno de 10 s y el retroceso.

---

## 7. Bifurcación en "Y"

La pista marca la Y con una franja negra transversal que cubre los 5 sensores.

1. **Detección:** con el carro siguiendo la línea, sin acción ni color pendiente, los 5 sensores en negro durante 3 lecturas. Mientras confirma, avanza a PWM 300.
2. **Fase MARCA:** avanza recto hasta tener 3 lecturas sin todo negro. Esta fase dura como máximo 450 ms.
3. **Fase ELEGIR:** gira hacia la ruta configurada con la rueda interior detenida. Primero tiene que ver la rama solo del lado elegido, y después 3 lecturas con la línea centrada (S3 en negro, S1 y S5 en blanco, |error| ≤ 0.5).
4. **Salida:** vuelve a `SIGUIENDO` y no detecta otra Y durante 400 ms.
5. **Paros:** si la maniobra completa pasa de 1.2 s se detiene con el motivo 6, y con todo negro persistente, con el motivo 2.

---

## 8. Protocolo I2C

La Pi es el maestro y el ESP32, el esclavo en `0x42`, a 100 kHz.

```
Comando  (Pi → ESP32), 6 bytes:   [CMD, SEQ, P0, P1, P2, CRC]
Respuesta(ESP32 → Pi), 14 bytes:  [CMD, RES, SEQ, D0 … D9, CRC]
CRC-8: polinomio 0x07, inicial 0x00 (SMBus). Prueba: "123456789" → 0xF4
```

1. La Pi escribe el comando.
2. En `onReceive`, el ESP32 solo copia los bytes.
3. El `loop()` verifica el CRC, ejecuta el comando y deja la respuesta lista con `Wire.slaveWrite`.
4. La Pi espera 10 ms, lee los 14 bytes y verifica el CRC, el eco de CMD y la secuencia SEQ.

| Comando | Código | Parámetros | Datos de la respuesta |
|---|---|---|---|
| `PING` | 0x01 | — | D0 versión del protocolo (1), D1 versión del firmware (13) |
| `LEER_ESTADO` | 0x02 | — | Estado (ver abajo) |
| `LEER_CONFIG` | 0x04 | — | Configuración (ver abajo) |
| `INICIAR` | 0x10 | — | Estado |
| `DETENER` | 0x11 | — | Estado |
| `CONFIG_ACCIONES` | 0x20 | P0, P1, P2 = acción de rojo, verde y azul (0–3) | Configuración |
| `CONFIG_BIFURCACION` | 0x21 | P0 = 0 izquierda, 1 derecha | Configuración |
| `REINICIAR_CONTADORES` | 0x22 | — | Estado |

**Datos de estado:** D0 estado (0–6) · D1 banderas (bit 0 = velocidad alta, bit 1 = ruta derecha) · D2 último color (0 ninguno, 1 rojo, 2 verde, 3 azul) · D3 motivo del paro · D4–D5, D6–D7, D8–D9 = segmentos rojos, verdes y azules (16 bits, byte bajo primero).

**Datos de configuración:** D0–D2 acción de cada color · D3 ruta · D4 sensor de color con datos válidos · D5–D7 acciones ignoradas por el bloqueo de 15 s · D8 bloqueo en segundos (15).

| Resultado | Código | Cuándo |
|---|---|---|
| `OK` | 0x00 | Aceptado |
| `ERR_COMANDO` | 0x01 | Código de comando desconocido |
| `ERR_EN_MOVIMIENTO` | 0x02 | Configuración con el carro en marcha, frenando o en prearranque |
| `ERR_PARAMETRO` | 0x03 | Parámetro fuera de rango |
| `ERR_CRC` | 0x04 | El CRC del comando no coincide |
| `ERR_SIN_LINEA` | 0x05 | INICIO sin línea bajo el sensor (0 o 5 sensores en negro) |
| `ERR_RGB` | 0x06 | INICIO sin datos válidos del sensor de color |

---

## 9. Interfaz web

La Pi la sirve en `http://IP_DE_LA_PI:8080`. Tiene cuatro tarjetas:

| Tarjeta | Contenido |
|---|---|
| Movimiento | Estado en texto y color, motivo del último paro, velocidad, último color, botones INICIO y FIN |
| Bifurcación | Selector Izquierda / Derecha |
| Colores y acciones | Un selector de acción por color: Ninguna, Frenar, Retroceso o Velocidad |
| Segmentos encontrados | Contadores de rojo, verde y azul en tiempo real, acciones ignoradas y botón Reiniciar contadores |

- **Consultas:** un solo temporizador global consulta el estado cada 0.2 s y la configuración cada 1 s, aunque haya varios navegadores abiertos. Esas consultas también mantienen vivo el watchdog del ESP32.
- **Error de configuración en movimiento:** la interfaz no envía el cambio, muestra una ventana de **Error** y el selector vuelve al valor que tiene el ESP32. Si el comando llega igual, el ESP32 lo rechaza con `ERR_EN_MOVIMIENTO`.
- **Seguridad:** FIN se reintenta hasta 3 veces. Si el carro anda y no queda ninguna página abierta durante 1 s, se envía FIN. Al cerrar el programa también se envía FIN.

---

## 10. Seguridad

| Protección | Dónde | Efecto |
|---|---|---|
| Límite de 4.5 V en los motores | `moverLado()` | Toda orden se recorta a ±548 |
| Tope de configuración | `setup()` | Si el límite pasara del 70 %, el programa no arranca |
| Watchdog de comunicación | `revisarWatchdog()` | 1 s sin comandos válidos de la Pi: paro (motivo 7) |
| Todo negro persistente | Lazo, cruce, retroceso y Y | Más de 0.5 s: paro (motivo 2) |
| Límite de búsqueda | `avanzarBusqueda()`, `atenderVerificacion()` | 4 tramos o 4.5 s: paro (motivo 1) |
| Límite de cruce de color | Lazo | 800 ms o dato de color inválido: paro (motivo 3) |
| Retroceso sin historial | `prepararRetro()` | Paro (motivo 5) |
| Bifurcación no confirmada | `atenderBifurcacion()` | 1.2 s: paro (motivo 6) |
| Botón BOOT | `revisarInterfazLocal()` | Detiene siempre |
| INICIO condicionado | `iniciarMarcha()` | Exige línea y dato de color válido |
| Configuración solo detenido | ESP32 e interfaz | Error en la interfaz y `ERR_EN_MOVIMIENTO` |

Con el carro detenido por seguridad, el LED de la placa parpadea tantas veces como el número de motivo. Encendido fijo significa detenido sin falla, y apagado, en marcha.

| Motivo | Significado |
|---|---|
| 0 | Ninguno (FIN o recién encendido) |
| 1 | No encontró la línea tras el barrido |
| 2 | Todos los sensores en negro (carro levantado o marca no prevista) |
| 3 | Cruce de color agotado o sensor de color sin datos |
| 4 | Diagnóstico IR (solo en pruebas) |
| 5 | Retroceso sin historial o retorno fallido |
| 6 | Bifurcación: no se confirmó la rama elegida |
| 7 | Sin comunicación con la Raspberry Pi |

---

## 11. Modo de pruebas por Monitor Serie

El firmware conserva los comandos seriales que se usaron entre V1 y V12 para calibrar: `HELP`, `INFO`, `LINEA`, `RGB`, `DUMP`, `KP`, `KD`, `PWM` y los demás. En la versión final están desactivados con `COMANDOS_SERIAL = false`, para que el carro solo responda a la interfaz. Para una prueba de banco se pone en `true`, se carga el programa y se usan a 115200 baud. Con `HELP` aparece la lista completa.

---

## 12. Observaciones de la revisión

- Al encender, el ESP32 imprime `=== LF6 V12 - acciones RGB y bifurcacion Y, sin Raspberry ===`, un texto que quedó de V12. No afecta el funcionamiento, pero conviene cambiarlo por el nombre de la versión final si se vuelve a compilar.
- La configuración de acciones y ruta vive en la RAM del ESP32: al reiniciarlo, todas las acciones vuelven a "Ninguna" y la ruta, a Izquierda. Hay que configurarlas de nuevo desde la interfaz antes de cada recorrido.
- El retroceso es en lazo abierto (reproduce órdenes, no mide distancia), así que su exactitud depende de la batería y del piso.
