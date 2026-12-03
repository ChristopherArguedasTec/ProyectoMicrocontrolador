# ProyectoMicrocontrolador: carro con seguimiento de pista

Proyecto final de **MT-7003 Microprocesadores y Microcontroladores**
Escuela de Ingeniería Mecatrónica, Instituto Tecnológico de Costa Rica (TEC), II Semestre 2026
Profesor: Dr.-Ing. Carlos Adrián Salazar García

## Integrantes

- Arguedas Maroto Christopher Andrés
- Cascante Chinchilla Ignacio Alberto
- Miranda Granados Dylan Johel
- Rodríguez López Brayan Audiel
- Rodríguez Mora Bryam Samuel

## Descripción general

El proyecto consiste en un carro que sigue una pista marcada con tape negro de unos 2 cm de ancho, con curvas de hasta 45°. A lo largo de la pista hay segmentos rojos, verdes y azules de 5 a 10 cm. Cada color se asocia desde la interfaz con una acción:

- **Frenar** durante 10 s y continuar.
- **Retroceder** durante 3 s y continuar en la dirección original.
- **Cambiar** entre dos velocidades.

El carro también debe contar cuántos segmentos de cada color encuentra y escoger un camino en una bifurcación en forma de "Y". El enunciado completo está en [`docs/Proyecto_Microprocesador_II_SEM_2026.pdf`](docs/Proyecto_Microprocesador_II_SEM_2026.pdf).

El trabajo se divide entre dos tarjetas:

- **Raspberry Pi 5 (Python):** procesa la información y maneja la interfaz web con los botones INICIO y FIN, la configuración y el estado del carro.
- **ESP32 DevKit V1 (Arduino IDE, core esp32 3.3.12):** controla los motores y lee los sensores de línea y de color.

Ambas tarjetas se comunican solo por **I2C**: la Pi es el maestro y el ESP32 es el esclavo en la dirección `0x42`.

```mermaid
flowchart LR
    U[Navegador<br/>de una computadora] -- HTTP :8080 --> PI[Raspberry Pi<br/>Python + NiceGUI]
    PI -- "I2C (bus A)<br/>ESP32 esclavo 0x42<br/>CRC-8" --> ESP[ESP32 DevKit V1]
    ESP -- "I2C (bus B)<br/>+ INT" --> COL[APDS-9960<br/>sensor de color]
    LIN[BFD-1000<br/>5 sensores de línea] --> ESP
    ESP -- PWM + dirección --> DRV[2 × TB6612FNG]
    DRV --> MOT[4 motores TT]
    BAT[2 × 18650<br/>8.4 V] --> DRV
```

## Hardware

| Componente | Uso |
|---|---|
| Raspberry Pi 5 | Interfaz y procesamiento |
| ESP32 DevKit V1 (HW-463) | Control de motores y sensores |
| APDS-9960 | Detección de rojo, verde y azul |
| BFD-1000 | Seguimiento de la línea (5 sensores digitales) |
| 2 × TB6612FNG | Drivers de los motores (canal A izquierdo, canal B derecho) |
| 4 motores TT con caja reductora | Tracción |
| 2 celdas 18650 en serie | Alimentación de los motores (8.4 V con carga completa) |

### Pines del ESP32

| Función | GPIO |
|---|---|
| I2C con la Pi (bus A): SDA, SCL | 21, 22 |
| I2C con el APDS-9960 (bus B): SDA, SCL | 32, 33 |
| Interrupción del APDS-9960 (INT) | 27 |
| Sensor de línea S1 a S5 | 39, 36, 34, 35, 19 (desde V1; antes 36 y 39 estaban invertidos) |
| Driver: PWMA, AIN1, AIN2 | 25, 26, 14 |
| Driver: PWMB, BIN1, BIN2 | 13, 16, 17 |
| Driver: STBY | 4 |

## Bitácora de software

Cada carpeta numerada es una entrada de la bitácora. Guarda los programas de esa etapa tal como se usaron y un `BITACORA.md` con el objetivo, las conexiones, los problemas, las decisiones, el resultado y lo pendiente.

| # | Fecha | Entrada | Qué se logró |
|---|---|---|---|
| 00 | 14/10/2026 | [Prueba del sensor de color](00_prueba_color_esp32/BITACORA.md) | El ESP32 lee el APDS-9960 e identifica rojo, verde y azul en el Serial Monitor |
| 01 | 20/10/2026 | [Demo de color por I2C](01_demo_color_i2c/BITACORA.md) | La Pi muestra el color que el ESP32 lee del APDS-9960, con interrupción del sensor |
| 02 | 24/10/2026 | [Prueba de motores y drivers](02_prueba_motores_drivers/BITACORA.md) | Los 4 motores se mueven con 2 TB6612FNG, ya calibrados |
| 03 | 01/11/2026 | [Seguidor de línea con INICIO y FIN](03_seguidor_inicio_fin/BITACORA.md) | Control PD, búsqueda de línea, paros de seguridad y mando desde la Pi |
| 04 | 03/11/2026 | [Interfaz web con NiceGUI](04_interfaz_web_nicegui/BITACORA.md) | INICIO, FIN y estado del carro desde el navegador |
| 05 | Noviembre 2026 | [Seguidor de línea de referencia, V1–V2](05_seguidor_referencia/BITACORA.md) | Interfaz serial local, corrección S1/S2, memoria lateral y registro de eventos |
| 06 | Noviembre 2026 | [Integración y diagnóstico RGB, V3–V5](06_integracion_rgb/BITACORA.md) | APDS-9960 en el carro con interrupción, anticipación del cruce y registro en marcha |
| 07 | Noviembre 2026 | [Sintonización PD y recuperación de línea, V6–V8.1](07_sintonizacion_seguimiento/BITACORA.md) | Ajuste serial del PD, recuperación, giro asistido y diagnóstico de la primera pérdida |
| 08 | Noviembre 2026 | [Firmas RGB y cruce de segmentos, V9–V10.4](08_calibracion_cruce_rgb/BITACORA.md) | Los tres colores se confirmaron en marcha (7 de 9 cruces completos) |
| 09 | Noviembre 2026 | [Conteo y acciones por color, V11–V11.1](09_acciones_color/BITACORA.md) | Freno de 10 s, cambio de velocidad, retroceso por historial y contadores |
| 10 | 30/11/2026 | [Bifurcación en Y, V12](10_bifurcacion_y/BITACORA.md) | Selección de rama izquierda o derecha con marca transversal |
| 11 | 02/12/2026 | [Integración I2C e interfaz completa, V13](11_integracion_i2c_interfaz/BITACORA.md) | V12 manejado desde la Pi: ruta, acción por color, contadores, error en movimiento y watchdog |
| 12 | 02/12/2026 | [**Versión integral final**](12_version_integral_final/BITACORA.md) | Código de V13 documentado por completo, con su [documentación técnica](12_version_integral_final/DOCUMENTACION.md) |

Las fechas de las entradas 01 a 03 son las de última modificación de los archivos, no necesariamente las del día de la prueba.

Las entradas 05 a 10 son versiones acumulativas del firmware del ESP32 (V1 a V12): cada una conserva lo anterior, salvo los cambios indicados. Estas versiones se manejan por el monitor serial a 115200 baud y no incluyen la comunicación I2C con la Raspberry Pi; esa integración se hizo en V13 (entrada 11). La [memoria técnica del firmware](docs/Memoria_tecnica_firmware_V1_V12.pdf) describe cada versión, las pruebas y sus resultados, y los comandos de configuración.

## Estructura del repositorio

```
ProyectoMicrocontrolador/
├── 00_prueba_color_esp32/
│   └── PruebaColor/PruebaColor.ino
├── 01_demo_color_i2c/
│   ├── demo_color_carrito/demo_color_carrito.ino
│   └── pi/  demo_color.py, protocolo_esp32.py
├── 02_prueba_motores_drivers/
│   └── Demo_RuedasDrivers_Funcional/Demo_RuedasDrivers_Funcional.ino
├── 03_seguidor_inicio_fin/
│   ├── PruebaInicioFin_Linea_Interfaz/PruebaInicioFin_Linea_Interfaz.ino
│   └── pi/  interfaz_grafica.py, protocolo_esp32.py
├── 04_interfaz_web_nicegui/
│   └── pi/  interfaz_web.py, protocolo_esp32.py
├── 05_seguidor_referencia/          LF6_Referencia_V1, V2
├── 06_integracion_rgb/              LF6_Anticipacion_RGB_V3, V4, LF6_Diagnostico_RGB_V5
├── 07_sintonizacion_seguimiento/    V6, V7, V8, V8_1
├── 08_calibracion_cruce_rgb/        V9, V10, V10_1, V10_2, V10_3, V10_4
├── 09_acciones_color/               LF6_Acciones_Color_V11, V11_1
├── 10_bifurcacion_y/                LF6_Bifurcacion_Y_V12
├── 11_integracion_i2c_interfaz/     LF6_Interfaz_V13, pi/ (interfaz_web.py, protocolo_esp32.py), INSTALACION.txt
├── 12_version_integral_final/       ★ versión que se entrega: firmware y Python documentados,
│                                    DOCUMENTACION.md, INSTALACION.txt
└── docs/
    ├── Proyecto_Microprocesador_II_SEM_2026.pdf
    ├── Memoria_tecnica_firmware_V1_V12.pdf
    └── Mapa_conexiones_carrito.pdf
```

Cada programa del ESP32 está en una carpeta con su mismo nombre, porque el Arduino IDE lo exige.

## Cómo usarlo

### ESP32
1. Instalar en el Arduino IDE el core **esp32 3.3.12** (Espressif) y seleccionar la placa *ESP32 Dev Module*.
2. Abrir el `.ino` de la entrada que se quiere probar y cargarlo. Si aparece `Wrong boot mode`, mantener presionado BOOT mientras dice `Connecting...`.
3. El Serial Monitor trabaja a 115200 baud.

**Versión final:** [`12_version_integral_final`](12_version_integral_final/). Su firmware `Version_final_Interfaz_y_funcionalidades.ino` y los archivos de su carpeta `pi/` van juntos. La guía de instalación y las pruebas de aceptación están en [`INSTALACION.txt`](12_version_integral_final/INSTALACION.txt), y el funcionamiento completo, en [`DOCUMENTACION.md`](12_version_integral_final/DOCUMENTACION.md).

### Raspberry Pi
Los archivos de la carpeta `pi/` de la entrada que se use van en `~/proyecto_carrito`. Con I2C habilitado en `raspi-config`:

```bash
cd ~/proyecto_carrito
python3 -m venv venv
source venv/bin/activate
pip install smbus2 nicegui
i2cdetect -y 1              # debe aparecer 42
python interfaz_web.py      # luego abrir http://IP_DE_LA_PI:8080
```

La batería de 8 V de los motores se conecta de último y se desconecta antes de cerrar la interfaz.

Se enciende primero la Pi y luego el ESP32, para que el bus I2C no quede en un estado inválido.

## Protocolo de comunicación Pi–ESP32

- **Comando** (Pi → ESP32), 6 bytes: `[CMD, SEQ, P0, P1, P2, CRC]`
- **Respuesta** (ESP32 → Pi), 14 bytes: `[CMD, RES, SEQ, 10 datos, CRC]`
- **CRC-8:** polinomio 0x07, valor inicial 0. Vector de prueba: `"123456789"` da `0xF4`.
- La Pi espera 10 ms entre escribir y leer, porque el ESP32 precarga la respuesta con `Wire.slaveWrite`.
- **Watchdog:** si el ESP32 pasa más de 1 s sin comandos válidos, detiene el carro.

| Comando | Código | Desde |
|---|---|---|
| `PING` | 0x01 | Entrada 01 |
| `LEER_ESTADO` | 0x02 | Entrada 03; en V13 incluye el último color y los contadores |
| `LEER_COLOR` | 0x03 | Solo entrada 01 (demo) |
| `LEER_CONFIG` | 0x04 | V13 |
| `INICIAR` | 0x10 | Entrada 03 |
| `DETENER` | 0x11 | Entrada 03 |
| `CONFIG_ACCIONES` | 0x20 | V13 |
| `CONFIG_BIFURCACION` | 0x21 | V13 |
| `REINICIAR_CONTADORES` | 0x22 | V13 |

Códigos de respuesta: `OK`, `ERR_COMANDO`, `ERR_EN_MOVIMIENTO`, `ERR_PARAMETRO`, `ERR_CRC`, `ERR_SIN_LINEA` y `ERR_RGB` (V13). El detalle de los datos de cada respuesta está en la [bitácora 11](11_integracion_i2c_interfaz/BITACORA.md#protocolo). Todo está definido en `protocolo_esp32.py`.

## Estado de los requisitos

Estado con la versión integral final (02/12/2026), que tiene el mismo código que V13. Los resultados de las pruebas son los de V12, según la memoria técnica; V13 conserva ese comportamiento y agrega el mando por I2C.

| Requisito | Estado |
|---|---|
| Seguir la línea de tape negro y curvas | Circuito negro completado, pero con pérdidas y barridos frecuentes. Falta la robustez en el circuito final |
| Detectar rojo, verde y azul | Lectura estática correcta y los tres colores confirmados en marcha (7 de 9 cruces completos en V10.3) |
| Frenar 10 s | Verificado (prueba Y1): acción iniciada y terminada, y cruce rojo completo |
| Dos velocidades | Cambio de PWM 360 a 480 verificado (Z1). Falta confirmar el regreso a 360 y que el cambio sea apreciable en la pista final |
| Retroceder 3 s | 3000 ms ejecutados (Z2). El retorno se interrumpió a los 2711 ms. Faltan las curvas. Es lazo abierto |
| Conteo de segmentos por color | Contadores coherentes en Y1, Y3, Z1 y Z2. Falta un ensayo integral |
| Bifurcación en "Y" | Ambas rutas funcionaron, según el equipo, con una marca transversal más delgada. No hay registros YINFO |
| Interrupciones en el microcontrolador | Implementadas desde V3: la ISR del APDS-9960 (GPIO 27) solo levanta una bandera |
| Comunicación I2C con la Pi (CRC-8) | Integrada en V13, con 8 comandos y un watchdog de 1 s. Falta registrar las pruebas |
| Interfaz: INICIO, FIN, configuración de colores y ruta, error en movimiento y contadores en tiempo real | Implementada en V13. Faltan las pruebas de aceptación y la prueba en pista |
| Mismo color antes de 15 s | V13: cuenta el segmento, pero no repite la acción |

**Prioridad siguiente:** hacer las pruebas de aceptación de la versión final sin motores y una prueba integral en la pista desde la interfaz, y registrar los resultados en la bitácora 12.

## Seguridad eléctrica

- El + de la batería va solo a VM de los drivers y se conecta de último.
- VCC de los drivers va a 3.3 V del ESP32, para que reconozcan las señales de 3.3 V como nivel alto.
- El ESP32 se alimenta aparte, con tierra común.
- El seguidor limita los motores a PWM 548 de 1023, unos 4.5 V con la batería llena.
