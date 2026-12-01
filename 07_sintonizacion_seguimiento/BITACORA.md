# 07. Sintonización y recuperación de línea

## Objetivo
Evaluar el controlador y las maniobras de recuperación mediante pruebas comparativas.

## Versiones
- [LF6_Sintonizacion_PD_V6](LF6_Sintonizacion_PD_V6/LF6_Sintonizacion_PD_V6.ino): Ajuste serial de PWM, KP, KD, ALFA y búsqueda.
- [LF6_Recuperacion_V7](LF6_Recuperacion_V7/LF6_Recuperacion_V7.ino): Verificación de recuperación mediante frenado y lecturas estables.
- [LF6_Giro_Asistido_V8](LF6_Giro_Asistido_V8/LF6_Giro_Asistido_V8.ino): Giro asistido por sensores extremos e histograma IR.
- [LF6_Diagnostico_Primera_Perdida_V8_1](LF6_Diagnostico_Primera_Perdida_V8_1/LF6_Diagnostico_Primera_Perdida_V8_1.ino): Captura de la primera pérdida sostenida de línea.

## Resultado
Se identificaron problemas intermitentes de sensores y se obtuvieron recorridos completos en pista negra. Los modos REC y GIRO quedaron disponibles como opciones experimentales.

## Pendiente
Robustez del seguimiento y cruces de color.

## Uso
Abrir cada sketch en su propia carpeta con Arduino IDE. Monitor serial a 115200 baud. Las versiones de esta etapa son de control local; no sustituyen todavía el firmware integrado con la Raspberry Pi.
