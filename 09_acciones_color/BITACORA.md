# 09. Conteo y acciones por color

## Objetivo
Implementar las acciones del enunciado y comprobarlas mediante comandos locales.

## Versiones
- [LF6_Acciones_Color_V11](LF6_Acciones_Color_V11/LF6_Acciones_Color_V11.ino): Contadores, acciones configurables, frenado, dos velocidades y retroceso por historial.
- [LF6_Acciones_Color_V11_1](LF6_Acciones_Color_V11_1/LF6_Acciones_Color_V11_1.ino): Historial conserva barridos y frenos; cambio de velocidad por confirmación RGB.

## Resultado
Y1: frenado de 10 s y continuación verificados. Z1: cambio de PWM 360 a 480, una acción iniciada y finalizada. Z2: historial de 3000 ms con 62 muestras de barrido y 9 de freno; retroceso de 3000 ms. STOP interrumpió el retorno a los 2711 ms.

## Pendiente
Validar reducción de velocidad, retorno completo y retroceso en curvas. El retroceso es en lazo abierto.

## Uso
Abrir cada sketch en su propia carpeta con Arduino IDE. Monitor serial a 115200 baud. Las versiones de esta etapa son de control local; no sustituyen todavía el firmware integrado con la Raspberry Pi.
