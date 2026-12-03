# 12. Versión integral final (02/12/2026)

## Objetivo
Dejar en el repositorio la versión que se entrega del carro, con el código documentado por completo, para que cualquier persona del equipo, o el profesor, pueda entender qué hace cada parte sin conocer el historial de V1 a V13.

## Archivos
| Archivo | Qué es |
|---|---|
| [Version_final_Interfaz_y_funcionalidades.ino](Version_final_Interfaz_y_funcionalidades/Version_final_Interfaz_y_funcionalidades.ino) | Firmware final del ESP32 |
| [pi/protocolo_esp32.py](pi/protocolo_esp32.py) | Protocolo I2C del lado de la Raspberry Pi |
| [pi/interfaz_web.py](pi/interfaz_web.py) | Interfaz web NiceGUI |
| [DOCUMENTACION.md](DOCUMENTACION.md) | Documentación técnica completa |
| [INSTALACION.txt](INSTALACION.txt) | Instalación desde cero y pruebas de aceptación |

## Relación con V13
El código de la versión integral final es **idéntico** al de V13 (entrada 11); solo cambia el nombre del sketch. También son iguales la guía de instalación y el mapa de conexiones. Lo que agrega esta entrada es la documentación.

## Qué se documentó
- **Firmware** (de 1849 a 2398 líneas):
  - Encabezado con el proyecto, el equipo, las funciones del carro, las conexiones, la organización del archivo y las interrupciones.
  - Nueve secciones numeradas.
  - Explicación de cada grupo de constantes: de dónde sale el límite de 548, cómo funciona el filtro del PD y qué controla cada tiempo.
  - Descripción de las máquinas de estado: la principal, la de las fases de una acción y la de la bifurcación.
  - Un bloque de documentación en cada función: qué hace, sus parámetros, qué devuelve y en qué contexto se llama.
  - Comentarios por bloque dentro de `loop()`, con el orden de prioridad del ciclo de control.
  - El historial de versiones del equipo se mantuvo.
- **`protocolo_esp32.py`:** formato de las tramas, secuencia de una transacción, datos de cada respuesta y comentarios en las verificaciones.
- **`interfaz_web.py`:** cómo se ejecuta y cómo funciona (consulta única, latido de las páginas, watchdog, FIN de seguridad), y docstrings en todas las funciones de los botones y selectores.
- **`DOCUMENTACION.md`:** arquitectura, conexiones, organización, interrupciones, lazo principal, máquina de estados, control PD y perfiles de velocidad, pérdida de línea, detección de colores, acciones, bifurcación, protocolo, interfaz, protecciones, códigos de motivo y modo de pruebas.

## Verificación
Se comprobó que la documentación no cambió el código:
- **Firmware:** se eliminaron los comentarios (preprocesador de `gcc`) y los espacios del original y del documentado. Los dos dan el mismo hash SHA-256.
- **Python:** se comparó el árbol sintáctico (`ast`) del original y del documentado sin docstrings, y es idéntico. Los dos archivos compilan.

## Observaciones
- Al encender, el firmware todavía imprime el texto de V12 (`=== LF6 V12 - ... sin Raspberry ===`). No se cambió, porque la consigna era documentar sin modificar el código.
- La configuración de acciones y ruta se pierde al reiniciar el ESP32 (vuelve a "Ninguna" e Izquierda).
- `INSTALACION.txt` es la guía de V13, con la ruta del sketch actualizada al nombre de la versión final.

## Resultado
Pendiente: falta registrar las pruebas de aceptación y la prueba integral en la pista con esta versión.
