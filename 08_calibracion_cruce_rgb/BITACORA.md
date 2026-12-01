# 08. Calibración y validación de cruces RGB

## Objetivo
Mejorar la detección de segmentos y la transición a la línea negra.

## Versiones
- [LF6_Validacion_Cruce_V9](LF6_Validacion_Cruce_V9/LF6_Validacion_Cruce_V9.ino): PWM de cruce, confirmación de salida y diagnóstico temporal.
- [LF6_Calibracion_Verde_V10](LF6_Calibracion_Verde_V10/LF6_Calibracion_Verde_V10.ino): Umbral y margen verde configurables.
- [LF6_Calibracion_Verde_V10_1](LF6_Calibracion_Verde_V10_1/LF6_Calibracion_Verde_V10_1.ino): Margen verde experimental de 1 punto porcentual.
- [LF6_Firma_Verde_V10_2](LF6_Firma_Verde_V10_2/LF6_Firma_Verde_V10_2.ino): Firma verde alternativa por contraste G-R.
- [LF6_Firma_RGB_V10_3](LF6_Firma_RGB_V10_3/LF6_Firma_RGB_V10_3.ino): Firma roja configurable.
- [LF6_Salida_Centrada_V10_4](LF6_Salida_Centrada_V10_4/LF6_Salida_Centrada_V10_4.ino): Balance de motores y salida centrada opcionales; diagnóstico IR del cruce.

## Resultado
V10.3 reconoció las cinco superficies estáticas y confirmó los tres colores en tres recorridos (7 de 9 cruces completos). V10.4 diagnosticó recuperación lateral y pérdidas completas en verde. Se conservó SALIDACOLOR OFF como referencia provisional.

## Pendiente
Estabilidad de salida, compensación de motores y cruces en curvas.

## Uso
Abrir cada sketch en su propia carpeta con Arduino IDE. Monitor serial a 115200 baud. Las versiones de esta etapa son de control local; no sustituyen todavía el firmware integrado con la Raspberry Pi.
