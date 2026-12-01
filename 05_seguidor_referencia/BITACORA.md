# 05. Referencia del seguidor de línea

## Objetivo
Establecer una referencia local para el controlador PD y el seguimiento IR.

## Versiones
- [LF6_Referencia_V1](LF6_Referencia_V1/LF6_Referencia_V1.ino): LF6 de la entrada 03 con interfaz serial local (START, STOP, LINEA, INFO, TRACE), orden S1/S2 corregido (S1 = GPIO 39, S2 = GPIO 36) y medición del periodo de control. Sin I2C ni APDS-9960.
- [LF6_Referencia_V2](LF6_Referencia_V2/LF6_Referencia_V2.ino): Memoria lateral, tolerancia configurable y registro de eventos.

## Resultado
Se obtuvo una base para las pruebas posteriores. Esta versión no integra el RGB ni la Raspberry Pi.

## Pendiente
Repetibilidad en pista completa.

## Uso
Abrir cada sketch en su propia carpeta con Arduino IDE. Monitor serial a 115200 baud. Las versiones de esta etapa son de control local; no sustituyen todavía el firmware integrado con la Raspberry Pi.
