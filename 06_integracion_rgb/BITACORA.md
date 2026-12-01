# 06. Integración y diagnóstico RGB

## Objetivo
Integrar el sensor de color al seguimiento de línea y estudiar las pérdidas de referencia sobre los segmentos.

## Versiones
- [LF6_Anticipacion_RGB_V3](LF6_Anticipacion_RGB_V3/LF6_Anticipacion_RGB_V3.ino): Integración local del APDS-9960, interrupción y anticipación del cruce.
- [LF6_Anticipacion_RGB_V4](LF6_Anticipacion_RGB_V4/LF6_Anticipacion_RGB_V4.ino): Calibración RGB con iluminación propia y condiciones separadas para verde.
- [LF6_Diagnostico_RGB_V5](LF6_Diagnostico_RGB_V5/LF6_Diagnostico_RGB_V5.ino): Registro de muestras en marcha y diagnóstico A/B con RGB ON/OFF.

## Resultado
Se reconocieron colores en pruebas estáticas; la detección dinámica y el seguimiento presentaron dificultades. Se trasladó el RGB al frente del carrito y se probó iluminación propia.

## Pendiente
Mejorar detección dinámica y recuperación de línea.

## Uso
Abrir cada sketch en su propia carpeta con Arduino IDE. Monitor serial a 115200 baud. Las versiones de esta etapa son de control local; no sustituyen todavía el firmware integrado con la Raspberry Pi.
