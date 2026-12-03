# 11. Integración I2C con la Raspberry Pi e interfaz completa, V13 (02/12/2026)

## Objetivo
Unir las dos líneas de trabajo del proyecto: el firmware V12, que ya sigue la línea, reconoce los colores, ejecuta las acciones y elige la rama de la bifurcación, y la comunicación I2C con la Raspberry Pi de las entradas 01, 03 y 04. Con V13 todo el carro se maneja desde la interfaz web, como pide el enunciado.

## Archivos
| Archivo | Dónde va | Qué es |
|---|---|---|
| [LF6_Interfaz_V13/LF6_Interfaz_V13.ino](LF6_Interfaz_V13/LF6_Interfaz_V13.ino) | ESP32 | V12 con esclavo I2C, watchdog y bloqueo de 15 s |
| [pi/protocolo_esp32.py](pi/protocolo_esp32.py) | Raspberry Pi | Protocolo I2C con los comandos de V13 (reemplaza al de la entrada 04) |
| [pi/interfaz_web.py](pi/interfaz_web.py) | Raspberry Pi | Interfaz NiceGUI completa (reemplaza a la de la entrada 04) |
| [INSTALACION.txt](INSTALACION.txt) | — | Pasos para reinstalar la Pi y el ESP32 desde cero, con las pruebas de aceptación |
| [Mapa de conexiones](../docs/Mapa_conexiones_carrito.pdf) | — | Conexiones del carro (estado al 31/10; S1 y S2 están al revés, ver abajo) |

Los tres programas van juntos: la interfaz V13 no funciona con el ESP32 cargado con LF6 o V12, ni el firmware V13 con la interfaz de la entrada 04.

## Conexiones I2C entre la Pi y el ESP32
| Raspberry Pi 5 | ESP32 |
|---|---|
| Pin 3 (SDA) | GPIO 21 |
| Pin 5 (SCL) | GPIO 22 |
| Pin 6 (GND) | GND |
| USB | USB-C (alimentación del ESP32) |

El sensor de color sigue en GPIO 32 (SDA), 33 (SCL) y 27 (INT). Los sensores de línea S1 y S2 están en GPIO 39 y 36 desde V1, al revés que en el mapa de conexiones de octubre.

## Protocolo
Es el mismo formato de las entradas 01 y 03: comando de 6 bytes, respuesta de 14, CRC-8 (polinomio 0x07) y ESP32 esclavo en 0x42. Al arrancar, el ESP32 comprueba su CRC con el vector `"123456789"` → `0xF4`.

| Comando | Código | Parámetros | Respuesta (10 bytes de datos) |
|---|---|---|---|
| `PING` | 0x01 | — | — |
| `LEER_ESTADO` | 0x02 | — | Estado, banderas (velocidad alta, ruta derecha), último color, motivo del paro y contadores rojo, verde y azul (16 bits) |
| `LEER_CONFIG` | 0x04 | — | Acción de cada color, ruta, sensor de color válido, acciones ignoradas por color y bloqueo en segundos |
| `INICIAR` | 0x10 | — | `ERR_SIN_LINEA` si no hay línea bajo el sensor; `ERR_RGB` si el sensor de color no tiene datos |
| `DETENER` | 0x11 | — | — |
| `CONFIG_ACCIONES` | 0x20 | P0, P1, P2 = acción de rojo, verde y azul (0 Ninguna, 1 Frenar, 2 Retroceso, 3 Velocidad) | `ERR_EN_MOVIMIENTO` si el carro no está detenido |
| `CONFIG_BIFURCACION` | 0x21 | P0 = 0 izquierda, 1 derecha | `ERR_EN_MOVIMIENTO` si el carro no está detenido |
| `REINICIAR_CONTADORES` | 0x22 | — | `ERR_EN_MOVIMIENTO` si el carro no está detenido |

El ESP32 recibe el comando en la rutina `onReceive`, que solo copia los bytes y levanta una bandera. El `loop()` lo procesa y deja la respuesta lista con `Wire.slaveWrite` antes de que la Pi la lea, 10 ms después.

## Qué cambió respecto a V12
- **Mando desde la interfaz:** INICIO, FIN, la ruta de la bifurcación y la acción de cada color se envían por I2C. Los comandos del monitor serial y el INICIO con BOOT quedan desactivados (`COMANDOS_SERIAL = false`), pero BOOT todavía detiene el carro.
- **Watchdog de 1 s:** si la Pi deja de enviar comandos con el carro en marcha, el ESP32 lo detiene con el motivo "sin comunicación con la Raspberry Pi" (el LED parpadea 7 veces).
- **Mismo color antes de 15 s:** el contador aumenta, pero la acción no se repite. Los 15 s se miden desde que empezó la acción anterior de ese color. Un color distinto sí ejecuta su acción, y cada INICIO borra estos bloqueos.
- **Configuración solo con el carro detenido:** se rechaza también durante el freno de 10 s, el retroceso y el prearranque.
- **Contadores:** ya no se borran con cada INICIO, solo con "Reiniciar contadores".
- **Bifurcación siempre activa:** antes había que enviar `Y ON`; la ruta se elige en la interfaz.
- **Dos velocidades desde el arranque:** antes había que enviar `VELOCIDADES 360 480`. El carro arranca en lenta (PWM 360) y la acción Velocidad alterna con 480.
- **Al encender:** todas las acciones quedan en "Ninguna" y la ruta en Izquierda. La configuración vive en el ESP32 y se pierde al reiniciarlo.

## Interfaz web (Raspberry Pi)
- INICIO y FIN, estado del carro en texto y color, y motivo del último paro.
- Selector de ruta (Izquierda o Derecha) y selector de acción para cada color.
- Contadores de rojo, verde y azul en tiempo real y botón "Reiniciar contadores".
- Si se intenta cambiar la configuración con el carro en marcha, aparece una ventana de Error y el selector vuelve al valor anterior. La interfaz lo revisa antes de enviar, y el ESP32 lo vuelve a revisar.
- Una sola consulta al ESP32 cada 0,2 s, aunque haya varias páginas abiertas, y la configuración se lee cada 1 s.
- **Seguridad:** si no queda ninguna página abierta durante 1 s con el carro en marcha, la interfaz envía FIN. Al cerrar el programa también lo envía, con hasta 3 intentos.

## Revisión del código
- Los códigos de comando y resultado, los estados (0 a 6), los motivos de paro (0 a 7), el CRC y las longitudes coinciden entre `LF6_Interfaz_V13.ino` y `protocolo_esp32.py`.
- Los dos archivos de Python compilan sin errores.
- Los programas son idénticos en los dos paquetes recibidos (`carrito_V13` y `reinstalacion_carrito_V13`).

## Resultado
Pendiente. Falta registrar las pruebas sin motores (paso 9 de [INSTALACION.txt](INSTALACION.txt)) y la prueba en pista con la interfaz.

## Pendiente
- Ejecutar las cinco pruebas de aceptación sin motores y anotar el resultado.
- Hacer una prueba integral en la pista: colores con acciones, conteo, las dos rutas de la bifurcación y FIN desde la interfaz.
- Actualizar el mapa de conexiones con S1 = GPIO 39 y S2 = GPIO 36, y con las conexiones I2C hacia la Pi.
