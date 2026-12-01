# 10. Bifurcación Y

## Objetivo
Seleccionar la rama izquierda o derecha mediante comandos seriales con el carrito detenido.

## Versiones
- [LF6_Bifurcacion_Y_V12](LF6_Bifurcacion_Y_V12/LF6_Bifurcacion_Y_V12.ino): Detección de marca transversal negra, selección de rama y maniobra acotada.

## Resultado
El equipo informó que ambas rutas funcionaron al reducir el grosor de la marca transversal. Validación física inicial; no se aportaron dimensiones exactas ni registros YINFO de estas pruebas.

## Pendiente
Integrar el firmware con la comunicación I2C de la Raspberry Pi y la interfaz NiceGUI existente; completar pruebas de trayectoria y acciones.

## Uso
Abrir cada sketch en su propia carpeta con Arduino IDE. Monitor serial a 115200 baud. Las versiones de esta etapa son de control local; no sustituyen todavía el firmware integrado con la Raspberry Pi.
