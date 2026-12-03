/*
 * ==========================================================================
 *  ProyectoMicrocontrolador - Carro seguidor de línea con detección de color
 *  Firmware del ESP32: versión integral final (V13)
 * ==========================================================================
 *  Curso: MT-7003 Microprocesadores y Microcontroladores
 *         Escuela de Ingeniería Mecatrónica, TEC, II Semestre 2026
 *  Integrantes: Arguedas Maroto Christopher Andrés
 *               Cascante Chinchilla Ignacio Alberto
 *               Miranda Granados Dylan Johel
 *               Rodríguez López Brayan Audiel
 *               Rodríguez Mora Bryam Samuel
 *
 *  Placa:   ESP32 DevKit V1 (core esp32 3.3.12, placa "ESP32 Dev Module")
 *  Monitor: 115200 baud
 *
 *  QUÉ HACE
 *  --------
 *  - Sigue una línea negra de unos 2 cm con 5 sensores IR digitales (BFD-1000) y un
 *    control PD con error filtrado, cada 5 ms.
 *  - Detecta segmentos rojos, verdes y azules con el APDS-9960. El sensor avisa por
 *    interrupción (pin INT) cuando termina una conversión.
 *  - Cuenta los segmentos de cada color y ejecuta la acción asignada al color:
 *    frenar 10 s, retroceder 3 s y volver, o alternar entre dos velocidades.
 *  - En la bifurcación en "Y" (marca negra transversal) toma la rama elegida.
 *  - Funciona como esclavo I2C (dirección 0x42) de la Raspberry Pi, que le envía INICIO,
 *    FIN y la configuración desde la interfaz web, y le consulta el estado.
 *  - Seguridad: watchdog de comunicación, límite de voltaje en los motores, paro si todo
 *    está negro, límites de tiempo en búsqueda, cruce, retroceso y bifurcación.
 *
 *  CONEXIONES (ver docs/Mapa_conexiones_carrito.pdf)
 *  ------------------------------------------------
 *  Driver TB6612FNG ....... PWMA 25, AIN1 26, AIN2 14 (rueda izquierda)
 *                           PWMB 13, BIN1 16, BIN2 17 (rueda derecha), STBY 4
 *  Sensor de línea ........ S1..S5 = GPIO 39, 36, 34, 35, 19 (LOW = negro)
 *  APDS-9960 (bus B) ...... SDA 32, SCL 33, INT 27 (Wire1, 100 kHz)
 *  Raspberry Pi (bus A) ... SDA 21, SCL 22 (Wire, esclavo 0x42, 100 kHz)
 *  LED de la placa ........ GPIO 2;  botón BOOT ...... GPIO 0
 *
 *  ORGANIZACIÓN DEL ARCHIVO
 *  ------------------------
 *   1. Constantes de configuración (pines, PWM, PD, tiempos, protocolo).
 *   2. Variables de estado: máquina de estados, bifurcación, RGB, acciones.
 *   3. APDS-9960: inicio, lectura por interrupción, clasificación y anticipación.
 *   4. Motores: mover, frenar, soltar, paros y LED de estado.
 *   5. Seguimiento de línea: PD, cruce de color, búsqueda, giro asistido y "Y".
 *   6. INICIO y FIN.
 *   7. Interfaz local por Serial (diagnóstico, desactivada en la versión final),
 *      registros en RAM y acciones por color (freno, retroceso y velocidad).
 *   8. Comunicación I2C con la Raspberry Pi (protocolo v1 con CRC-8).
 *   9. setup() y loop().
 *
 *  INTERRUPCIONES
 *  --------------
 *  - isrRGB(): flanco de bajada del INT del APDS-9960. Solo levanta la bandera avisoRGB;
 *    la lectura I2C se hace después en actualizarRGB(), fuera de la interrupción.
 *  - alRecibirComando(): la llama la librería Wire cuando la Pi escribe un comando.
 *    Solo copia los bytes y levanta hayComandoNuevo; loop() lo procesa.
 *
 *  HISTORIAL DE VERSIONES (resumen original del equipo)
 *  ----------------------------------------------------
 */
#include <Arduino.h>
#include <Wire.h>
#include <cstring>
#include <cstdlib>
#include <cmath>
#include <cstdio>

// LF6 referencia: blob Git fec3e9b05ede7229069528f1dedda17ea5350aa3.
// Solo interfaz local, orden S1/S2 corregido y medicion de periodo.
// LF6 referencia v2: memoria lateral, tolerancia ajustable y registro de eventos.
// V3: APDS local y cruce de color; sin Raspberry ni cambios en ecuaciones PD.
// V4: calibracion RGB con iluminacion propia; umbral y margen separados para verde.
// V5: diagnostico A/B de RGB y captura de muestras en marcha sin imprimir.
// V6: sintonizacion local del seguimiento y barrido, sin cambiar el PD ni RGB por defecto.
// V7: G2 por defecto; verificacion de recuperacion con freno y lecturas estables.
// V8: modo de giro por sensor extremo, salida por centro y busqueda acotada.
// V8.1: diagnostico de primera perdida sostenida, opcional, sin modificar el PD.
// V9: PWM de cruce ajustable, salida IR confirmable y diagnostico temporal de cruces.
// V10: ajuste local de umbral y margen verde; conserva rojo, azul y control de V9.
// V10.1: habilita margen verde experimental de 1 pp, sin cambiar valores por defecto.
// V10.2: firma verde alternativa opcional (contraste G-R), sin cambiar el control.
// V10.3: firma roja opcional y configurable, sin cambios en verde, azul ni control.
// V10.4: balance de cruce y salida centrada opcionales, diagnostico IR por ultimo cruce.
// V11: conteo por entrada confirmada, acciones temporizadas y retroceso por historial.
// V11.1: historial incluye barridos y frenos; disparo RGB opcional de velocidad sin duplicar conteo.
// V12: bifurcacion Y por marca transversal, eleccion y recuperacion acotadas.
// V13: mando desde la Raspberry Pi por I2C (esclavo 0x42, protocolo v1) con watchdog;
//      un color repetido antes de 15 s se cuenta pero no repite su accion.
//      Comandos seriales y START por BOOT desactivados (COMANDOS_SERIAL); BOOT sigue deteniendo.
// Los ajustes se guardan en RAM; solo se permiten detenido y con el freno completado.


// ==========================================================================
// 1. CONSTANTES DE CONFIGURACIÓN
// ==========================================================================
// Las variables que no son "const" se pueden ajustar en marcha de banco con
// los comandos seriales (ver atenderComandoLocal). En la versión final esos
// comandos están desactivados (COMANDOS_SERIAL = false) y valen los de aquí.

// TB6612FNG: canal A = rueda izquierda, canal B = rueda derecha.
// INx = HIGH/LOW fija el sentido; PWMx fija la velocidad; STBY en LOW apaga el driver.
// --- Pines del driver ---
const int PIN_PWMA = 25;
const int PIN_AIN1 = 26;
const int PIN_AIN2 = 14;
const int PIN_PWMB = 13;
const int PIN_BIN1 = 16;
const int PIN_BIN2 = 17;
const int PIN_STBY = 4;
const int PIN_LED  = 2;   // LED azul de la placa

// --- Pines del sensor de línea, en orden S1, S2, S3, S4, S5 ---
const int NUM_SENSORES = 5;
// LOW = el sensor ve negro (línea). Los pines 34, 35, 36 y 39 son solo de entrada.
// Desde V1, S1 = GPIO 39 y S2 = GPIO 36 (antes estaban invertidos).
const int PINES_SENSORES[NUM_SENSORES] = {39, 36, 34, 35, 19};

// true invierte el signo de la orden para que "positivo" sea siempre avanzar.
// --- Sentido de los motores (calibrado en la prueba D2) ---
const bool INVERTIR_IZQUIERDA = true;
const bool INVERTIR_DERECHA   = true;

// --- Orientación del sensor ---
// true: S1 está del lado izquierdo del carro. Si se monta el sensor al revés,
// poner false y el signo del error se invierte en todas las funciones.
const bool S1_A_LA_IZQUIERDA = true;

// --- Interruptor general de los motores ---
// false: el programa corre completo pero nunca energiza los motores (pruebas de banco).
const bool MOTORES_HABILITADOS = true;

// --- PWM ---
// 20 kHz queda fuera del rango audible; 10 bits => órdenes de 0 a 1023.
const uint32_t FRECUENCIA_PWM = 20000;
const uint8_t  RESOLUCION_PWM = 10;
const int32_t  PWM_TOPE = 1023;

// --- Velocidad y límite de voltaje ---
// Las baterías 2x18650 dan 8.4 V llenas, pero los motores TT son de 4.5 V.
// PWM_BASE_ORIGINAL = 4.5 / 8.4 * 1023 = 548. Ninguna orden supera ese valor
// (PWM_LIMITE_MOTOR), y setup() se detiene si superara el 70 % (716).
// PWM_BASE es la velocidad de avance actual; con los perfiles de velocidad
// la fija aplicarPerfilVelocidad() (360 lenta / 480 rápida).
const float VOLTAJE_BATERIA = 8.4;   // batería llena
const float VOLTAJE_MOTOR   = 4.5;   // voltaje nominal de los motores
const int32_t PWM_BASE_ORIGINAL = (int32_t)(VOLTAJE_MOTOR / VOLTAJE_BATERIA * PWM_TOPE);
int32_t PWM_BASE = 480; // G2, referencia experimental
const int32_t PWM_LIMITE_MOTOR = PWM_BASE_ORIGINAL;   // ninguna orden puede pasar de 4.5 V
const int32_t PWM_TOPE_SEGURIDAD = 716;      // revisión: PWM_BASE nunca debe pasar del 70 %

// --- Control PD ---
// Error de línea = promedio de los PESOS de los sensores que ven negro, en [-2, 2].
// Corrección = KP*error + KD*(cambio del error filtrado en un ciclo de 5 ms).
// ALFA_FILTRO: filtro exponencial ef += alfa*(e - ef), suaviza el error discreto.
// REDUCCION_EN_CURVA: con |error| = 2 la velocidad base baja ese porcentaje.
// Con perfiles de velocidad, KP y KD se escalan con PWM_BASE (kpPorPWM, kdPorPWM).
const int   PESOS[NUM_SENSORES] = {-2, -1, 0, 1, 2};
float KP = 288.0;       // corrección por unidad de error
float KD = 720.0;       // corrección por cambio del error en un ciclo
float ALFA_FILTRO = 0.2;         // fracción que avanza el error filtrado en cada ciclo
float REDUCCION_EN_CURVA = 0.3;  // con error 2, la velocidad base baja 30 %

// --- Pérdida de línea ---
// Al perder la línea: primero TOLERANCIA (mantiene la última orden por
// TIEMPO_TOLERANCIA_MS); después BUSCANDO, que gira sobre su eje en pulsos de
// PULSO_MS separados por PAUSA_MS de freno. Cada tramo cambia de sentido y tiene
// más pulsos que el anterior (3, 6, 9, 12). Si se acaban los tramos, se detiene.
unsigned long TIEMPO_TOLERANCIA_MS = 100;               // pérdida breve: mantiene la última orden
int32_t PWM_BUSQUEDA = (int32_t)(0.75 * PWM_BASE_ORIGINAL);       // velocidad de los pulsos de búsqueda
unsigned long PULSO_MS = 80;                            // duración de cada pulso de giro
const unsigned long PAUSA_MS = 40;                            // frenado entre pulsos
const int NUM_TRAMOS = 4;
const int PULSOS_POR_TRAMO[NUM_TRAMOS] = {3, 6, 9, 12};

// --- Seguridad y tiempos ---
// TIEMPO_TODO_NEGRO_MS: los 5 sensores en negro más de 0.5 s => carro levantado o
// marca no prevista: paro. DURACION_FRENO_MS: freno activo antes de apagar el driver.
// PERIODO_CONTROL_MS: período del lazo de control (5 ms = 200 Hz).
const unsigned long TIEMPO_TODO_NEGRO_MS = 500;
const unsigned long DURACION_FRENO_MS    = 300;    // freno activo antes de apagar el driver
const unsigned long PERIODO_CONTROL_MS   = 5;
const unsigned long PERIODO_IMPRESION_MS = 200;

// El LED de la placa parpadea "motivo" veces en cada ciclo cuando el carro está
// detenido por seguridad (ver actualizarLed). La interfaz muestra el texto.
// Motivo del último paro (byte 3 de LEER_ESTADO y número de parpadeos del LED)
const uint8_t MOTIVO_NINGUNO          = 0;   // detenido por FIN o recién encendido
const uint8_t MOTIVO_BARRIDO          = 1;   // terminó el barrido sin encontrar la línea
const uint8_t MOTIVO_CRUCE_COLOR      = 3;   // tiempo de cruce agotado
const uint8_t MOTIVO_RETROCESO = 5; // historial insuficiente o retorno inseguro
const uint8_t MOTIVO_DIAG_IR          = 4;   // paro voluntario de diagnostico IR
const uint8_t MOTIVO_TODO_NEGRO       = 2;   // todos los sensores en negro por más de 0.5 s
const uint8_t MOTIVO_SIN_COMUNICACION = 7;   // la Pi dejo de enviar comandos (watchdog)


// ==========================================================================
// PROTOCOLO I2C CON LA RASPBERRY PI (v1)
// ==========================================================================
// La Pi es maestro; el ESP32 es esclavo en 0x42 sobre Wire (GPIO 21/22).
//   Comando  (Pi -> ESP32), 6 bytes:  [CMD, SEQ, P0, P1, P2, CRC]
//   Respuesta(ESP32 -> Pi), 14 bytes: [CMD, RES, SEQ, D0..D9, CRC]
// CRC-8: polinomio 0x07, valor inicial 0x00, sobre todos los bytes menos el último.
// SEQ es un contador de la Pi que el ESP32 devuelve igual, para emparejar
// cada respuesta con su comando. Las constantes deben coincidir con pi/protocolo_esp32.py.
// COMANDOS_SERIAL = false: los comandos por el Monitor Serie y el INICIO con BOOT
// quedan desactivados; todo se maneja desde la interfaz. BOOT sigue deteniendo.
// --- V13: protocolo I2C con la Raspberry Pi (igual al de LF6) ---
const bool COMANDOS_SERIAL = false;          // true solo para pruebas de banco con el Monitor Serie
const int PIN_SDA_A = 21, PIN_SCL_A = 22;
const uint32_t FRECUENCIA_I2C = 100000;
const uint8_t DIRECCION_ESCLAVO  = 0x42;
const uint8_t LONGITUD_COMANDO   = 6;
const uint8_t LONGITUD_RESPUESTA = 14;
const uint8_t LONGITUD_DATOS     = 10;
const uint8_t VERSION_PROTOCOLO  = 1;
const uint8_t VERSION_FIRMWARE   = 13;
const uint8_t CMD_PING = 0x01, CMD_LEER_ESTADO = 0x02, CMD_LEER_CONFIG = 0x04;
const uint8_t CMD_INICIAR = 0x10, CMD_DETENER = 0x11;
const uint8_t CMD_CONFIG_ACCIONES = 0x20, CMD_CONFIG_BIFURCACION = 0x21, CMD_REINICIAR_CONTADORES = 0x22;
const uint8_t RES_OK = 0x00, RES_ERR_COMANDO = 0x01, RES_ERR_EN_MOVIMIENTO = 0x02;
const uint8_t RES_ERR_PARAMETRO = 0x03, RES_ERR_CRC = 0x04, RES_ERR_SIN_LINEA = 0x05, RES_ERR_RGB = 0x06;
// Estado que se informa a la Pi (byte 0 de LEER_ESTADO)
const uint8_t INFORME_DETENIDO = 0, INFORME_SIGUIENDO = 1, INFORME_FRENANDO = 2, INFORME_RETROCEDIENDO = 3;
const uint8_t INFORME_BUSCANDO = 4, INFORME_CRUZANDO_COLOR = 5, INFORME_BIFURCACION = 6;
const uint8_t BANDERA_VELOCIDAD_ALTA = 0x01, BANDERA_RUTA_DERECHA = 0x02;
// Watchdog: si la Pi no envía un comando válido en 1 s mientras el carro anda
// (y la marcha la pidió la Pi), se detiene con MOTIVO_SIN_COMUNICACION.
// Las variables volatile las escribe el callback de Wire (alRecibirComando).
const unsigned long TIEMPO_WATCHDOG_MS = 1000;   // sin comandos de la Pi por 1 s: se detiene
unsigned long ultimoComandoMs = 0;
bool marchaPorI2C = false;                       // el watchdog solo vigila marchas pedidas por la Pi
volatile bool hayComandoNuevo = false;
volatile uint8_t bufferComando[LONGITUD_COMANDO];
volatile uint8_t longitudComando = 0;


// ==========================================================================
// 2. VARIABLES DE ESTADO
// ==========================================================================
// Máquina de estados principal (variable "estado"):
//   DETENIDO ....... motores apagados; espera INICIO.
//   SIGUIENDO ...... control PD sobre la línea.
//   TOLERANCIA ..... perdió la línea hace poco: mantiene la última orden.
//   BUSCANDO ....... barrido por pulsos para reencontrar la línea.
//   GIRO ........... giro asistido cuando solo un sensor extremo ve la línea (curva cerrada).
//   CRUZANDO_COLOR . pasa sobre un segmento de color (los IR no ven negro) y ejecuta su acción.
//   BIFURCACION .... maniobra en la "Y": cruza la marca y entra en la rama elegida.
// NOMBRES_ESTADO son las abreviaturas que se imprimen en el registro serial.
// --- Estado general ---
enum Estado { SIGUIENDO, TOLERANCIA, BUSCANDO, DETENIDO, CRUZANDO_COLOR, GIRO, BIFURCACION };
const char *NOMBRES_ESTADO[] = {"SIG", "TOL", "BUS", "DET", "COLOR", "GIRO", "Y"};
const uint8_t MOTIVO_BIFURCACION = 6;
// --- Bifurcación en "Y" ---
// La Y se señala con una marca negra transversal que cubre los 5 sensores.
// Fases: Y_MARCA (avanza recto hasta salir de la marca) -> Y_ELEGIR (gira hacia
// yLado hasta ver la rama de ese lado y quedar centrado) -> vuelve a SIGUIENDO.
// yLado: -1 izquierda, +1 derecha (lo fija CONFIG_BIFURCACION desde la Pi).
// yPWM / yInterior: velocidad de la rueda exterior / interior durante el giro.
// yLimiteMs: tiempo máximo total de la maniobra; Y_LIMITE_MARCA_MS: máximo sobre la marca.
// Y_BLOQUEO_MS: tras completar una Y, no se detecta otra durante ese tiempo.
// Y_MUESTRAS_*: lecturas consecutivas exigidas para confirmar cada condición.
// yDetectadas, yCompletadas, ...: estadísticas para diagnóstico (YINFO).
// Y: marca negra transversal, confirmacion de rama del lado elegido y centro.
// OFF mantiene el comportamiento del V11.1. V13: ON por defecto; la ruta se elige en la interfaz.
bool yHabilitada=true, yRamaVista=false, yEnBloqueo=false;
int yLado=-1;
int32_t yPWM=300, yInterior=0;
unsigned long yLimiteMs=1200, yInicioMs=0, yInicioGiroMs=0, yFinMs=0;
const unsigned long Y_LIMITE_MARCA_MS=450, Y_BLOQUEO_MS=400, Y_MIN_GIRO_MS=40;
const uint8_t Y_MUESTRAS_MARCA=3, Y_MUESTRAS_CENTRO=3, Y_MUESTRAS_LIBRE=3;
enum FaseY { Y_INACTIVA, Y_MARCA, Y_ELEGIR };
FaseY yFase=Y_INACTIVA;
uint8_t yMarcaRep=0, yLibreRep=0, yCentroRep=0;
unsigned long yDetectadas=0,yCompletadas=0,yIzquierdas=0,yDerechas=0,yDuracionMs=0;
const char *yResultado="NINGUNO";
// --- Estado general ---
// motivoParo: último motivo de paro (MOTIVO_*), se informa a la Pi.
// ultimoLado: lado donde se vio la línea por última vez; orienta la búsqueda.
// conservarMemoria: si es true, ultimoLado no se borra cuando el error vuelve a 0.
// diagnosticoIR: modo de prueba que detiene el carro en la primera pérdida (DIAG ON).
// traza: imprime eventos por Serial (apagado por defecto para no frenar el lazo).
// frenoPendiente / inicioFrenoMs: freno activo en curso antes de apagar el driver.
// lecturas[]: última lectura de los 5 sensores (LOW = negro).
Estado estado = DETENIDO;            // al encender espera START o BOOT
uint8_t motivoParo = MOTIVO_NINGUNO;
int ultimoLado = 0;                  // -1 izquierda, 0 sin memoria, +1 derecha
bool conservarMemoria = true;
bool diagnosticoIR = false;
uint8_t muestrasSinLineaDiag = 0;
const uint8_t MUESTRAS_DIAG_IR = 3;
bool traza = false;                  // evitar impresiones durante marcha por defecto
unsigned long inicioPerdidaMs = 0;
bool todoNegroActivo = false;
unsigned long inicioTodoNegroMs = 0;
unsigned long ultimoInstanteControlMs = 0;
unsigned long ultimoInstanteImpresionMs = 0;
bool frenoPendiente = false;
unsigned long inicioFrenoMs = 0;
int lecturas[NUM_SENSORES];

// errorFiltrado / errorFiltradoAnterior: salida del filtro exponencial en este ciclo
// y en el anterior; su diferencia es la derivada. reiniciarFiltro = true hace que el
// próximo ciclo arranque el filtro con el error actual (derivada 0).
// comandoIzq / comandoDer: orden de cada rueda calculada en el ciclo (-548..548).
// --- Control PD ---
float errorFiltrado = 0;
float errorFiltradoAnterior = 0;
bool reiniciarFiltro = true;
int32_t comandoIzq = 0;
int32_t comandoDer = 0;


// --- APDS-9960 (sensor de color) ---
// Bus I2C propio (Wire1) para no mezclarlo con el bus esclavo de la Pi.
// Registros usados (hoja de datos): ENABLE 0x80, ATIME 0x81, PERS 0x8C,
// CONTROL 0x8F (ganancia), ID 0x92, STATUS 0x93, datos 0x94..0x9B,
// CICLEAR 0xE6 (borra la interrupción de color). 0x84..0x87 = umbrales de interrupción.
// --- APDS-9960: mismo bus B y pines del demo de color ---
const int PIN_SDA_RGB = 32, PIN_SCL_RGB = 33, PIN_INT_RGB = 27;
const uint8_t APDS_DIRECCION = 0x39;
const uint8_t REG_ENABLE = 0x80, REG_ATIME = 0x81, REG_CONTROL = 0x8F;
const uint8_t REG_PERS = 0x8C, REG_ID = 0x92, REG_STATUS = 0x93;
const uint8_t REG_CDATAL = 0x94, REG_CICLEAR = 0xE6;
// ATIME 0xF6 => 256-246 = 10 ciclos x 2.78 ms = 27.8 ms por conversión.
// Saturación del canal = 1025 cuentas por ciclo x 10 ciclos = 10250.
const uint8_t ATIME_RGB = 0xF6; // 10 x 2.78 ms = 27.8 ms
const uint8_t GANANCIA_RGB = 0x02; // 16x, provisional; compensar integracion corta
const uint16_t SATURACION_RGB = 10250; // 1025 x 10 ciclos
// Clasificador (ver clasificarRGB): se trabaja con la proporción de cada canal
// respecto a R+G+B, que depende menos de la distancia y de la luz que el valor absoluto.
//   SUMA_MINIMA_RGB: por debajo no hay suficiente señal => NINGUNO.
//   PORCENTAJE_DOMINANTE: rojo o azul deben ser >= 45 % de la suma.
//   Verde: >= PORCENTAJE_VERDE % y además MARGEN_VERDE puntos porcentuales sobre R y B.
//   firmaVerde / firmaRoja: reglas complementarias opcionales (apagadas por defecto).
const uint32_t SUMA_MINIMA_RGB = 60, PORCENTAJE_DOMINANTE = 45;
uint32_t PORCENTAJE_VERDE = 40, MARGEN_VERDE = 4; // margen en puntos porcentuales
bool firmaVerde = false; // OFF conserva exactamente el clasificador V10.1
bool firmaRoja = false; // OFF conserva la regla roja original de 45%
uint32_t umbralFirmaRoja = 37, margenRojoVerde = 7, margenRojoAzul = 4;
// SONDEO_RGB_MS: si no llega la interrupción, se consulta el sensor cada 45 ms.
// CADUCIDAD_RGB_MS: un dato de color con más de 150 ms se considera vencido.
// MUESTRAS_COLOR: lecturas iguales seguidas para confirmar un color (anticipación).
// MUESTRAS_SALIDA: lecturas sin color para rearmar la detección.
// VENTANA_COLOR_MS: tiempo que una anticipación espera a que los IR pierdan la línea.
// LIMITE_CRUCE_MS: tiempo máximo para atravesar el segmento de color.
const unsigned long SONDEO_RGB_MS = 45, CADUCIDAD_RGB_MS = 150;
const uint8_t MUESTRAS_COLOR = 2, MUESTRAS_SALIDA = 2;
unsigned long VENTANA_COLOR_MS = 300, LIMITE_CRUCE_MS = 800;
// Cruce de color: mientras los IR no ven negro se avanza recto a PWM_CRUCE.
// MUESTRAS_FIN_COLOR: lecturas IR útiles seguidas para dar el cruce por terminado.
int32_t PWM_CRUCE = PWM_BASE_ORIGINAL * 3 / 4; // por defecto, comportamiento V8.1
uint8_t MUESTRAS_FIN_COLOR = 1; // configurable: 1 conserva salida original
uint8_t muestrasFinColor = 0;
// balanceCruce corrige una deriva del carro durante el cruce (diferencia de PWM).
// salidaCentradaColor: si es true, al reaparecer la línea se guía con KP_SALIDA_COLOR
// y se exige que esté centrada para terminar el cruce.
// Balance positivo: reducir el lado derecho (giro hacia derecha).
int32_t balanceCruce = 0;
bool salidaCentradaColor = false;
const int32_t PWM_SALIDA_COLOR = 260, KP_SALIDA_COLOR = 60;
// Variables de diagnóstico del último cruce (se imprimen con INFO): lecturas IR
// útiles, centradas y laterales, máscaras de entrada y salida, latencias y resultado.
unsigned long irUtilCruce=0, irCentroCruce=0, irLateralCruce=0;
long primeraIRCruce=-1;
const char *resultadoCruce="NINGUNO";
uint8_t ultimaMascaraUtil=0, mascaraEntradaCruce=0, mascaraSalidaCruce=0;
unsigned long ultimoIRUtilMs=0, edadIREntrada=0;
unsigned long rechazosFinColor = 0, recaidasColor = 0, anticipacionesExpiradas = 0;
unsigned long ultimaLatenciaColor = 0, ultimaDuracionColor = 0, ultimoFinColor = 0;
bool observarFinColor = false, ultimoCruceCompleto = false;
const unsigned long VIGILANCIA_FIN_COLOR_MS = 50;


// --- Colores y acciones ---
// Los arreglos indexados por ColorRGB tienen 4 posiciones: [0] NINGUNO, [1] ROJO,
// [2] VERDE, [3] AZUL. La posición 0 no se usa en conteos ni acciones.
// colorRGB: clasificación de la última lectura. candidatoRGB: color que se está
// confirmando. colorPendiente: color confirmado que espera el cruce (anticipación).
// colorCruce: color que se está cruzando. ultimoColorCruzado: se informa a la Pi.
enum ColorRGB { COLOR_NINGUNO, COLOR_ROJO, COLOR_VERDE, COLOR_AZUL };
ColorRGB colorRGB = COLOR_NINGUNO, candidatoRGB = COLOR_NINGUNO;
ColorRGB colorPendiente = COLOR_NINGUNO, colorCruce = COLOR_NINGUNO;
ColorRGB ultimoColorCruzado = COLOR_NINGUNO;
// Acciones locales: asignables solo en DET; NINGUNA permite diagnostico.
// Acción asignada a cada color (la configura CONFIG_ACCIONES desde la Pi):
//   ACC_NINGUNA   solo cuenta el segmento.
//   ACC_FRENO     frena 10 s y continúa.
//   ACC_RETRO     retrocede 3 s reproduciendo al revés las órdenes recientes y vuelve.
//   ACC_VELOCIDAD alterna entre la velocidad baja y la alta.
enum AccionColor { ACC_NINGUNA, ACC_FRENO, ACC_RETRO, ACC_VELOCIDAD };
const char *NOMBRES_ACCION[]={"NINGUNA","FRENO","RETROCESO","VELOCIDAD"};
AccionColor accionesColor[4]={ACC_NINGUNA,ACC_NINGUNA,ACC_NINGUNA,ACC_NINGUNA};
// segmentosColor: contador de segmentos por color (lo lee la Pi).
// accionesIniciadas / accionesTerminadas: por tipo de acción, para diagnóstico.
unsigned long segmentosColor[4]={0}, accionesIniciadas[4]={0}, accionesTerminadas[4]={0};
// V13: el mismo color antes de 15 s (aun no completo la vuelta) se cuenta, pero no repite la accion.
const unsigned long BLOQUEO_MISMO_COLOR_MS=15000;
unsigned long ultimaAccionColorMs[4]={0}, accionesIgnoradas[4]={0};
bool accionColorReciente[4]={false};
/**
 * Indica si la acción del color c está bloqueada porque ese mismo color ya
 * ejecutó su acción hace menos de 15 s (BLOQUEO_MISMO_COLOR_MS).
 * @param c      color que se acaba de detectar
 * @param ahora  millis() actual
 * @return true si se debe contar el segmento pero NO repetir la acción
 */
bool colorBloqueado(ColorRGB c, unsigned long ahora) {
  return accionColorReciente[c] && ahora-ultimaAccionColorMs[c]<BLOQUEO_MISMO_COLOR_MS;
}
/** Guarda el instante en que el color c ejecutó su acción (inicia los 15 s de bloqueo). */
void registrarAccionColor(ColorRGB c, unsigned long ahora) {
  accionColorReciente[c]=true; ultimaAccionColorMs[c]=ahora;
}
// Fases de una acción en curso (estado CRUZANDO_COLOR):
//   FA_FRENO .......... 10 s frenado.
//   FA_PAUSA_RETRO .... 150 ms frenado antes de invertir el sentido.
//   FA_RETRO .......... 3 s reproduciendo el historial hacia atrás.
//   FA_PAUSA_ADELANTE . 150 ms frenado antes de volver a avanzar.
//   FA_RETORNO ........ 3 s reproduciendo el mismo historial hacia adelante.
//   FA_REENTRADA ...... sigue la línea hasta volver a entrar al color (máx. 800 ms).
enum FaseAccion { FA_NINGUNA, FA_FRENO, FA_PAUSA_RETRO, FA_RETRO, FA_PAUSA_ADELANTE, FA_RETORNO, FA_REENTRADA };
const char *NOMBRES_FASE[]={"NINGUNA","FRENO","PAUSA_RETRO","RETROCESO","PAUSA_ADELANTE","RETORNO","REENTRADA"};
FaseAccion faseAccion=FA_NINGUNA;
unsigned long inicioFaseAccion=0;
const unsigned long FRENO_COLOR_MS=10000, RETRO_COLOR_MS=3000, PAUSA_SENTIDO_MS=150;
const unsigned long LIMITE_REENTRADA_MS=800;
// Retroceso por historial: el carro no tiene encoders, así que para retroceder
// "por donde vino" se guardan las órdenes de motor aplicadas en cada ciclo de 5 ms
// (700 muestras >= 3.5 s) en un búfer circular. El retroceso las reproduce al revés
// con signo negativo y el retorno las vuelve a reproducir hacia adelante.
// flags: RET_FRENO = en ese ciclo el motor estaba frenado; RET_BUS = estaba buscando.
// Historial de ordenes realmente aplicadas, no odometria. 700*5ms >=3s.
struct OrdenRetro { uint32_t t; int16_t izq,der; uint8_t flags; };
const uint8_t RET_FRENO=1, RET_BUS=2;
bool motorEnFreno=true;
unsigned long histRetroMs=0, retroEjecutadoMs=0, retornoEjecutadoMs=0;
uint16_t histRetroMuestras=0,histRetroBarrido=0,histRetroFreno=0;
bool velocidadPorRGB=false, velocidadPendienteEjecutada=false;
const uint16_t CAP_RETRO=700;
OrdenRetro historialRetro[CAP_RETRO];
uint16_t posRetro=0,cantRetro=0, cursorRetro=0, inicioRetroIndice=0, finRetroIndice=0;
uint32_t anclaRetro=0;
// Perfiles de velocidad: velocidadBaja / velocidadAlta son el PWM_BASE de cada nivel.
// kpPorPWM, kdPorPWM y crucePorPWM guardan KP, KD y PWM_CRUCE divididos entre PWM_BASE
// para escalar las ganancias al cambiar de velocidad y mantener el mismo comportamiento.
int32_t velocidadBaja=360, velocidadAlta=480;
bool perfilesVelocidad=false, velocidadRapida=false;
float kpPorPWM=0.6f,kdPorPWM=1.5f,crucePorPWM=1.0f;
/** Vacía el historial de órdenes usado por el retroceso. */
void limpiarRetro() { posRetro=cantRetro=0; }
/**
 * Cambia al perfil de velocidad baja o alta: ajusta PWM_BASE, escala KP y KD y
 * recalcula PWM_CRUCE (limitado entre 180 y PWM_LIMITE_MOTOR). Reinicia el filtro
 * para que el salto de ganancia no produzca una derivada falsa.
 * @param alta true = velocidad alta, false = velocidad baja
 */
void aplicarPerfilVelocidad(bool alta) {
  velocidadRapida=alta; PWM_BASE=alta?velocidadAlta:velocidadBaja;
  KP=kpPorPWM*PWM_BASE; KD=kdPorPWM*PWM_BASE;
  int32_t p=(int32_t)(crucePorPWM*PWM_BASE+0.5f);
  PWM_CRUCE=p>PWM_LIMITE_MOTOR?PWM_LIMITE_MOTOR:(p<180?180:p);
  reiniciarFiltro=true;
}


// --- Estado del sensor de color ---
// avisoRGB (volatile): lo levanta la ISR cuando el APDS-9960 termina una conversión.
// rgbIniciado: el sensor respondió y quedó configurado en setup().
// rgbValido: hay un dato reciente (menos de CADUCIDAD_RGB_MS).
// bloqueoColor: ya se armó una anticipación; no se arma otra hasta ver "sin color".
// clearRGB, rojoRGB, verdeRGB, azulRGB: última lectura cruda de los 4 canales.
// anticipaciones, cruces, ...: contadores de diagnóstico.
volatile bool avisoRGB = false;
bool rgbIniciado = false, rgbValido = false, bloqueoColor = false;
bool rgbHabilitado = true; // OFF solo para diagnostico de pista negra
uint16_t clearRGB = 0, rojoRGB = 0, verdeRGB = 0, azulRGB = 0;
uint8_t repeticionesRGB = 0, muestrasSinColor = 0;
unsigned long ultimoIntentoRGB = 0, ultimoDatoRGB = 0;
unsigned long inicioAnticipacion = 0, inicioCruce = 0;
unsigned long anticipaciones = 0, cruces = 0, crucesCompletos = 0, fallosRGB = 0, interrupcionesRGB = 0;

// Registro circular de lecturas RGB en RAM (solo con el carro en marcha). Se
// vuelca por Serial con "DUMP RGB" para calibrar los umbrales fuera de línea.
// Registro de las ultimas 1024 lecturas validas en marcha, sin Serial.
const uint16_t CAP_RGB = 1024;
struct RegistroRGB {
  uint32_t t_ms;
  uint16_t c,r,g,b;
  uint8_t color, rep, pendiente, est, mascaraIR;
};
RegistroRGB historialRGB[CAP_RGB];
uint16_t posRGB=0, cantRGB=0;
unsigned long inicioRegistroRGB=0, muestrasRGB[4]={0,0,0,0}, totalRGB=0;
uint8_t maxRepRGB[4]={0,0,0,0};
uint32_t maxTiempoRGBus=0, maxDtRealUs=0;
unsigned long intInicioRGB=0, fallosInicioRGB=0;

/** Guarda la última lectura RGB y la máscara IR en el registro circular (solo en marcha). */
void guardarRGB() {
  if (estado==DETENIDO) return;
  ++totalRGB; ++muestrasRGB[colorRGB];
  if (repeticionesRGB>maxRepRGB[colorRGB]) maxRepRGB[colorRGB]=repeticionesRGB;
  RegistroRGB &r=historialRGB[posRGB];
  r.t_ms=(uint32_t)(ultimoDatoRGB-inicioRegistroRGB);
  r.c=clearRGB; r.r=rojoRGB; r.g=verdeRGB; r.b=azulRGB;
  r.color=colorRGB; r.rep=repeticionesRGB; r.pendiente=colorPendiente; r.est=estado;
  // Mascara del ultimo ciclo PD (anterior a la lectura RGB actual).
  r.mascaraIR=0;
  for (int i=0;i<NUM_SENSORES;++i) if (lecturas[i]==LOW) r.mascaraIR|=(1U<<i);
  posRGB=(posRGB+1)%CAP_RGB; if(cantRGB<CAP_RGB) ++cantRGB;
}


// ==========================================================================
// 3. APDS-9960: INTERRUPCIÓN, LECTURA Y CLASIFICACIÓN
// ==========================================================================
/**
 * Rutina de interrupción del pin INT del APDS-9960 (flanco de bajada).
 * Está en IRAM y solo levanta una bandera: la lectura I2C es lenta y no se
 * puede hacer dentro de una interrupción, así que la hace actualizarRGB().
 */
void IRAM_ATTR isrRGB() { avisoRGB = true; }

/** Devuelve el nombre del color en texto (para Serial y comandos locales). */
const char *nombreColorRGB(ColorRGB c) {
  switch (c) {
    case COLOR_ROJO: return "ROJO";
    case COLOR_VERDE: return "VERDE";
    case COLOR_AZUL: return "AZUL";
    default: return "NINGUNO";
  }
}

/** Escribe un registro del APDS-9960 por Wire1. @return true si el sensor respondió (ACK). */
bool escribirRGB(uint8_t reg, uint8_t valor) {
  Wire1.beginTransmission(APDS_DIRECCION);
  Wire1.write(reg); Wire1.write(valor);
  return Wire1.endTransmission() == 0;
}
/**
 * Lee n registros consecutivos del APDS-9960 a partir de reg (repeated start).
 * @param reg   primer registro
 * @param datos arreglo donde se guardan los bytes
 * @param n     cantidad de bytes
 * @return true si llegaron los n bytes
 */
bool leerRGB(uint8_t reg, uint8_t *datos, uint8_t n) {
  Wire1.beginTransmission(APDS_DIRECCION); Wire1.write(reg);
  if (Wire1.endTransmission(false) != 0) return false;
  if (Wire1.requestFrom(APDS_DIRECCION, n) != n) return false;
  for (uint8_t i=0; i<n; ++i) datos[i] = Wire1.read();
  return true;
}
/** Borra la interrupción de color del APDS-9960 (registro CICLEAR); libera el pin INT. */
bool limpiarIntRGB() {
  Wire1.beginTransmission(APDS_DIRECCION); Wire1.write(REG_CICLEAR);
  return Wire1.endTransmission() == 0;
}
/**
 * Inicia el bus Wire1 y configura el APDS-9960 para generar una interrupción
 * por cada conversión de color:
 *  - ENABLE = 0 mientras se configura.
 *  - ATIME = 27.8 ms, ganancia 16x, PERS = 0 (interrumpe en cada ciclo).
 *  - Umbral bajo = 0xFFFF y alto = 0 en 0x84..0x87: cualquier valor queda "fuera"
 *    de la ventana, así que cada conversión dispara la interrupción.
 *  - Asocia isrRGB() al flanco de bajada de GPIO 27 y enciende PON | AEN | AIEN.
 * @return true si todo respondió; false deja el INICIO bloqueado (RES_ERR_RGB).
 */
bool iniciarRGB() {
  if (!Wire1.begin(PIN_SDA_RGB, PIN_SCL_RGB, 100000)) return false;
  Wire1.setTimeOut(5); // limite por transaccion, no garantiza periodo PD de 5 ms
  uint8_t id = 0;
  if (!leerRGB(REG_ID, &id, 1)) return false;
  Serial.printf("APDS ID=0x%02X\n", (unsigned)id);
  if (!escribirRGB(REG_ENABLE, 0) || !escribirRGB(REG_ATIME, ATIME_RGB) ||
      !escribirRGB(REG_CONTROL, GANANCIA_RGB) || !escribirRGB(REG_PERS, 0) ||
      !escribirRGB(0x84, 0xFF) || !escribirRGB(0x85, 0xFF) ||
      !escribirRGB(0x86, 0) || !escribirRGB(0x87, 0) ||
      !limpiarIntRGB() || !escribirRGB(REG_ENABLE, 0x01)) return false;
  delay(10); // solo setup, motores apagados
  pinMode(PIN_INT_RGB, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_INT_RGB), isrRGB, FALLING);
  return escribirRGB(REG_ENABLE, 0x13); // PON | AEN | AIEN
}

/**
 * Clasifica la última lectura en ROJO, VERDE, AZUL o NINGUNO.
 * Trabaja con enteros: "x*100 >= p*suma" equivale a "x/suma >= p %".
 * Orden de las reglas: saturación o poca señal -> rojo -> firma roja (opcional)
 * -> verde -> firma verde (opcional) -> azul -> ninguno.
 */
ColorRGB clasificarRGB() {
  uint32_t suma = (uint32_t)rojoRGB + verdeRGB + azulRGB;
  if (suma < SUMA_MINIMA_RGB || clearRGB >= SATURACION_RGB ||
      rojoRGB >= SATURACION_RGB || verdeRGB >= SATURACION_RGB || azulRGB >= SATURACION_RGB)
    return COLOR_NINGUNO;
  if ((uint32_t)rojoRGB * 100 >= PORCENTAJE_DOMINANTE*suma) return COLOR_ROJO;
  // Firma roja complementaria: dominancia sobre ambos canales.
  if (firmaRoja && (uint32_t)rojoRGB * 100 >= umbralFirmaRoja*suma &&
      (uint32_t)rojoRGB * 100 >= (uint32_t)verdeRGB * 100 + margenRojoVerde*suma &&
      (uint32_t)rojoRGB * 100 >= (uint32_t)azulRGB * 100 + margenRojoAzul*suma)
    return COLOR_ROJO;
  // Verde: umbral y margen configurables, 40% y 4 pp por defecto.
  if ((uint32_t)verdeRGB * 100 >= PORCENTAJE_VERDE*suma &&
      (uint32_t)verdeRGB * 100 >= (uint32_t)rojoRGB * 100 + MARGEN_VERDE*suma &&
      (uint32_t)verdeRGB * 100 >= (uint32_t)azulRGB * 100 + MARGEN_VERDE*suma)
    return COLOR_VERDE;
  // Firma experimental: verde >=37%, G-R >=10 pp y G>=B.
  // Complementa (no sustituye) la regla verde original.
  if (firmaVerde && (uint32_t)verdeRGB * 100 >= 37u*suma &&
      (uint32_t)verdeRGB * 100 >= (uint32_t)rojoRGB * 100 + 10u*suma &&
      verdeRGB >= azulRGB)
    return COLOR_VERDE;
  if ((uint32_t)azulRGB * 100 >= PORCENTAJE_DOMINANTE*suma) return COLOR_AZUL;
  return COLOR_NINGUNO;
}
/** Descarta el dato de color y la confirmación en curso (dato vencido o error de bus). */
void invalidarRGB() {
  rgbValido = false; colorRGB = candidatoRGB = COLOR_NINGUNO;
  repeticionesRGB = muestrasSinColor = 0;
  colorPendiente = COLOR_NINGUNO;
}
/**
 * Lee el sensor de color cuando hay un dato nuevo y actualiza la anticipación.
 * Se llama en cada vuelta de loop(), pero lee como máximo cada 25 ms:
 *  - Si llegó la interrupción (avisoRGB) o el pin INT está en LOW, lee ya.
 *  - Si no, consulta igual cada SONDEO_RGB_MS por si se perdió un flanco.
 * Con la lectura: clasifica, cuenta repeticiones y, si el mismo color se repite
 * MUESTRAS_COLOR veces mientras el carro sigue la línea, lo deja como
 * colorPendiente ("anticipación"). El cruce empieza cuando los IR pierden la línea.
 * Un error de I2C invalida el dato; con el dato inválido no se permite cruzar.
 */
void actualizarRGB() {
  if (!rgbHabilitado || !rgbIniciado) return;
  unsigned long ahora = millis();
  if (rgbValido && ahora - ultimoDatoRGB > CADUCIDAD_RGB_MS) invalidarRGB();
  // Espacio minimo entre lecturas para no confirmar dos veces la misma conversion.
  if (ahora - ultimoIntentoRGB < 25) return;
  bool porInt = avisoRGB;
  if (!porInt && digitalRead(PIN_INT_RGB) != LOW && ahora - ultimoIntentoRGB < SONDEO_RGB_MS) return;
  avisoRGB = false;
  if (porInt) ++interrupcionesRGB;
  ultimoIntentoRGB = ahora;
  uint8_t status = 0, datos[8];
  if (!leerRGB(REG_STATUS, &status, 1)) { ++fallosRGB; invalidarRGB(); return; }
  if (!(status & 1)) { if (!limpiarIntRGB()) { ++fallosRGB; invalidarRGB(); } return; }
  if (!leerRGB(REG_CDATAL, datos, 8) || !limpiarIntRGB()) {
    ++fallosRGB; invalidarRGB(); return;
  }
  clearRGB = ((uint16_t)datos[1]<<8)|datos[0]; rojoRGB = ((uint16_t)datos[3]<<8)|datos[2];
  verdeRGB = ((uint16_t)datos[5]<<8)|datos[4]; azulRGB = ((uint16_t)datos[7]<<8)|datos[6];
  ultimoDatoRGB = millis(); rgbValido = true;
  colorRGB = clasificarRGB();
  if (colorRGB == COLOR_NINGUNO) {
    candidatoRGB = COLOR_NINGUNO; repeticionesRGB = 0;
    if (muestrasSinColor < MUESTRAS_SALIDA) ++muestrasSinColor;
    if (muestrasSinColor >= MUESTRAS_SALIDA && estado != CRUZANDO_COLOR && colorPendiente == COLOR_NINGUNO)
      bloqueoColor = false;
    guardarRGB();
    return;
  }
  muestrasSinColor = 0;
  if (colorRGB != candidatoRGB) { candidatoRGB = colorRGB; repeticionesRGB = 1; }
  else if (repeticionesRGB < MUESTRAS_COLOR) ++repeticionesRGB;
  if (!bloqueoColor && repeticionesRGB >= MUESTRAS_COLOR &&
      (estado == SIGUIENDO || estado == TOLERANCIA || estado == GIRO)) {
    colorPendiente = candidatoRGB; inicioAnticipacion = ultimoDatoRGB;
    velocidadPendienteEjecutada=false;
    bloqueoColor = true; ++anticipaciones;
    if (traza) Serial.printf("ANTICIPACION %s\n", nombreColorRGB(colorPendiente));
  }
  guardarRGB();
}
/** Borra la anticipación y el color en cruce, y rearma la detección. */
void reiniciarAnticipacion() {
  colorPendiente = colorCruce = candidatoRGB = COLOR_NINGUNO;
  bloqueoColor = false; repeticionesRGB = muestrasSinColor = 0;
  velocidadPendienteEjecutada=false;
}
/** Imprime la última lectura RGB y su clasificación (diagnóstico por Serial). */
void imprimirRGB() {
  Serial.printf("RGB C=%u R=%u G=%u B=%u color=%s valido=%u confirmado=%u armado=%s INT=%lu fallos=%lu\n",
    (unsigned)clearRGB,(unsigned)rojoRGB,(unsigned)verdeRGB,(unsigned)azulRGB,
    nombreColorRGB(colorRGB),(unsigned)rgbValido,(unsigned)(repeticionesRGB>=MUESTRAS_COLOR),
    nombreColorRGB(colorPendiente),interrupcionesRGB,fallosRGB);
}


// --- Búsqueda por pulsos y recuperación ---
// direccionBusqueda: -1 izquierda, +1 derecha. tramoBusqueda: tramo actual (0..3).
// pulsosDados / enPulso / inicioFaseMs: avance del pulso o de la pausa en curso.
// --- Búsqueda por pulsos ---
int direccionBusqueda = -1;          // -1 gira a la izquierda, +1 a la derecha
int tramoBusqueda = 0;
int pulsosDados = 0;
bool enPulso = false;
unsigned long inicioFaseMs = 0;
// Verificación de recuperación (V7): durante la búsqueda, ver la línea una vez no
// basta; se frena, se espera ASENTAMIENTO_MS y se exigen MUESTRAS_RECUP lecturas
// útiles seguidas. Toda la búsqueda tiene un máximo de LIMITE_BUSQUEDA_MS.
// V7: no aceptar una deteccion fugaz durante el giro de busqueda.
bool verificarRecuperacion = true, verificandoLinea = false;
const unsigned long ASENTAMIENTO_MS = 25, LIMITE_BUSQUEDA_MS = 4500;
const uint8_t MUESTRAS_RECUP = 3;
unsigned long inicioBarridoMs = 0, inicioVerificacionMs = 0;
uint8_t muestrasRecup = 0;
unsigned long recIntentos = 0, recRechazos = 0, recConfirmadas = 0;
// Giro asistido (V8): si solo un sensor extremo ve la línea (curva cerrada), en vez de
// esperar al PD se gira con la rueda interior detenida (PWM_INTERIOR_GIRO) y la exterior
// a PWM_GIRO, hasta que el sensor central vuelva a ver la línea.
// mascarasIR[]: histograma de las 32 combinaciones posibles de los 5 sensores.
// V8: giro asistido por sensores extremos, independiente del filtro PD.
bool giroHabilitado = true, giroSinLinea = false, giroEnPausa = false;
int ladoGiro = 0;
int32_t PWM_GIRO = 411, PWM_INTERIOR_GIRO = 0;
const unsigned long LIMITE_GIRO_MS = 300, LIMITE_GIRO_SIN_LINEA_MS = 120, PAUSA_REENTRADA_GIRO_MS = 80;
unsigned long inicioGiroMs = 0, inicioGiroSinLineaMs = 0, finGiroMs = 0;
unsigned long giros = 0, girosCentro = 0, girosOpuesto = 0, girosBusqueda = 0, girosLimite = 0, girosColor = 0;
unsigned long mascarasIR[32] = {0};
unsigned long perdidas = 0, recuperadas = 0, busquedas = 0;



// ==========================================================================
// 4. MOTORES
// ==========================================================================
/**
 * Aplica una orden con signo a un canal del TB6612FNG.
 * Positivo = avanzar (después de aplicar "invertir"). La orden se limita a
 * +-PWM_LIMITE_MOTOR (4.5 V). El signo fija IN1/IN2 y el valor absoluto, el PWM.
 */
void moverLado(int pinPwm, int pinIn1, int pinIn2, int32_t velocidad, bool invertir) {
  if (invertir) velocidad = -velocidad;
  if (velocidad > PWM_LIMITE_MOTOR) velocidad = PWM_LIMITE_MOTOR;     // límite de 4.5 V
  if (velocidad < -PWM_LIMITE_MOTOR) velocidad = -PWM_LIMITE_MOTOR;
  if (velocidad >= 0) {
    digitalWrite(pinIn1, HIGH);
    digitalWrite(pinIn2, LOW);
    ledcWrite(pinPwm, (uint32_t)velocidad);
  } else {
    digitalWrite(pinIn1, LOW);
    digitalWrite(pinIn2, HIGH);
    ledcWrite(pinPwm, (uint32_t)(-velocidad));
  }
}

/** Mueve las dos ruedas: izq y der en -548..548 (positivo = adelante). */
void mover(int32_t izq, int32_t der) {
  motorEnFreno=false;
  moverLado(PIN_PWMA, PIN_AIN1, PIN_AIN2, izq, INVERTIR_IZQUIERDA);
  moverLado(PIN_PWMB, PIN_BIN1, PIN_BIN2, der, INVERTIR_DERECHA);
}

/** Freno activo: IN1 = IN2 = HIGH en ambos canales (cortocircuita el motor). */
void frenar() {
  motorEnFreno=true;
  digitalWrite(PIN_AIN1, HIGH);
  digitalWrite(PIN_AIN2, HIGH);
  digitalWrite(PIN_BIN1, HIGH);
  digitalWrite(PIN_BIN2, HIGH);
  ledcWrite(PIN_PWMA, 0);
  ledcWrite(PIN_PWMB, 0);
}

/** Rueda libre: IN1 = IN2 = LOW (el motor queda sin alimentación). */
void soltar() {
  motorEnFreno=true;
  digitalWrite(PIN_AIN1, LOW);
  digitalWrite(PIN_AIN2, LOW);
  digitalWrite(PIN_BIN1, LOW);
  digitalWrite(PIN_BIN2, LOW);
  ledcWrite(PIN_PWMA, 0);
  ledcWrite(PIN_PWMB, 0);
}

// Frena ya; completarFreno() apaga el driver 300 ms después sin bloquear el programa
/**
 * Detiene el carro sin bloquear el programa: cancela cualquier maniobra (Y, acción
 * de color, retroceso), aplica el freno activo y pasa a DETENIDO.
 */
void detenerMotores() {
  if (estado==CRUZANDO_COLOR && !strcmp(resultadoCruce,"EN_CURSO")) resultadoCruce="STOP";
  if (estado==BIFURCACION && !strcmp(yResultado,"EN_CURSO")) yResultado="STOP";
  yFase=Y_INACTIVA; yMarcaRep=0;
  faseAccion=FA_NINGUNA; limpiarRetro();
  frenar();
  frenoPendiente = true;
  inicioFrenoMs = millis();
  estado = DETENIDO;
  reiniciarAnticipacion();
}

/** Pasados 300 ms de freno, deja las ruedas libres y apaga el driver (STBY = LOW). */
void completarFreno() {
  if (frenoPendiente && millis() - inicioFrenoMs >= DURACION_FRENO_MS) {
    soltar();
    digitalWrite(PIN_STBY, LOW);
    frenoPendiente = false;
  }
}

// Paro por seguridad: no vuelve a arrancar solo, solo con INICIO desde la interfaz
/**
 * Paro por seguridad: detiene, guarda el código de motivo (MOTIVO_*) e imprime el texto.
 * El carro no vuelve a arrancar solo; hace falta un INICIO nuevo.
 */
void detenerPorSeguridad(const char *motivo, uint8_t codigo) {
  detenerMotores();
  motivoParo = codigo;
  Serial.print("DETENIDO: ");
  Serial.println(motivo);
}

// LED: fijo = esperando INICIO; parpadeos = motivo del paro; apagado = en marcha
/**
 * LED de estado: apagado = en marcha; encendido fijo = detenido sin falla;
 * parpadeos = detenido por seguridad, tantos como el código de motivo.
 */
void actualizarLed() {
  if (estado != DETENIDO) {
    digitalWrite(PIN_LED, LOW);
    return;
  }
  if (motivoParo == MOTIVO_NINGUNO) {
    digitalWrite(PIN_LED, HIGH);
    return;
  }
  unsigned long duracionParpadeos = motivoParo * 400UL;
  unsigned long t = millis() % (duracionParpadeos + 1000);
  bool encendido = (t < duracionParpadeos) && (t % 400 < 200);
  digitalWrite(PIN_LED, encendido ? HIGH : LOW);
}


// ==========================================================================
// 5. SEGUIMIENTO DE LÍNEA
// ==========================================================================
// Lee los 5 sensores; devuelve cuántos ven negro (LOW)
/** Lee los 5 sensores en lecturas[] y devuelve cuántos ven negro (0..5). */
int leerSensores() {
  int numNegros = 0;
  for (int i = 0; i < NUM_SENSORES; i++) {
    lecturas[i] = digitalRead(PINES_SENSORES[i]);
    if (lecturas[i] == LOW) numNegros++;
  }
  return numNegros;
}

// Más error = menos velocidad base y más freno en la rueda interior
/**
 * Convierte el error y su derivada en las órdenes de las dos ruedas.
 * La velocidad base baja en las curvas: base = PWM_BASE*(1 - RED*|error|/2).
 * La corrección PD frena solo la rueda del lado de la línea; si la corrección es
 * grande, esa rueda puede invertir el giro, hasta -base como máximo.
 * @param error    error filtrado (-2..2; negativo = línea a la izquierda)
 * @param derivada cambio del error filtrado en un ciclo
 */
void calcularComando(float error, float derivada) {
  float correccion = KP * error + KD * derivada;
  float base = PWM_BASE * (1.0 - REDUCCION_EN_CURVA * fabs(error) / 2.0);
  float izq = base;
  float der = base;
  if (correccion < 0) izq = base + correccion;   // línea a la izquierda: frena la rueda izquierda
  else der = base - correccion;                  // línea a la derecha: frena la rueda derecha
  if (izq < -base) izq = -base;
  if (der < -base) der = -base;
  comandoIzq = (int32_t)izq;
  comandoDer = (int32_t)der;
}

// Calcula el error, lo filtra y aplica el control PD
/**
 * Ciclo del control PD:
 *  1. error = promedio de los PESOS de los sensores en negro (-2..2).
 *  2. Actualiza ultimoLado (memoria para la búsqueda).
 *  3. Filtro exponencial del error; al arrancar o recuperar la línea se reinicia.
 *  4. derivada = diferencia entre el error filtrado de este ciclo y el anterior.
 *  5. calcularComando() con el error filtrado y la derivada.
 * @param numNegros sensores en negro (1..4; 0 y 5 no llegan aquí)
 */
void seguirLinea(int numNegros) {
  int sumaPesos = 0;
  for (int i = 0; i < NUM_SENSORES; i++) {
    if (lecturas[i] == LOW) sumaPesos += PESOS[i];
  }
  if (!S1_A_LA_IZQUIERDA) sumaPesos = -sumaPesos;

  float error = (float)sumaPesos / numNegros;
  if (sumaPesos < 0) ultimoLado = -1;
  else if (sumaPesos > 0) ultimoLado = 1;
  else if (!conservarMemoria) ultimoLado = 0;

  if (reiniciarFiltro) {
    // Al arrancar o al recuperar la línea: sin historia, la derivada empieza en 0
    errorFiltrado = error;
    errorFiltradoAnterior = error;
    reiniciarFiltro = false;
  } else {
    errorFiltradoAnterior = errorFiltrado;
    errorFiltrado += ALFA_FILTRO * (error - errorFiltrado);
  }
  float derivada = errorFiltrado - errorFiltradoAnterior;
  calcularComando(errorFiltrado, derivada);
}

// Control exclusivo del cruce: sin marcha inversa ni termino derivativo.
/** Error de línea (-2..2) sin filtrar; se usa en el cruce de color y en la Y. */
float errorIRColor(int n) {
  int suma=0;
  for (int i=0;i<NUM_SENSORES;++i) if (lecturas[i]==LOW) suma+=PESOS[i];
  return (S1_A_LA_IZQUIERDA?1.0f:-1.0f)*suma/n;
}
/**
 * Orden durante el cruce de color: avance recto a PWM_CRUCE con balanceCruce. Si
 * salidaCentradaColor está activa y ya se ve la línea, corrige proporcionalmente
 * (sin derivada ni marcha atrás) para salir centrado.
 */
void ordenCruceColor(int n) {
  int32_t base=PWM_CRUCE;
  bool guiar=salidaCentradaColor && n>0 && n<NUM_SENSORES;
  if (guiar && base>PWM_SALIDA_COLOR) base=PWM_SALIDA_COLOR;
  int32_t diferencia=balanceCruce;
  if (guiar) diferencia+=(int32_t)(KP_SALIDA_COLOR*errorIRColor(n));
  // Limitar la diferencia incluso al combinar balance y correccion.
  if (diferencia>base) diferencia=base;
  if (diferencia<-base) diferencia=-base;
  comandoIzq=base+(diferencia<0?diferencia:0);
  comandoDer=base-(diferencia>0?diferencia:0);
}

/** Pasa a BUSCANDO y empieza el barrido hacia el último lado donde se vio la línea. */
void iniciarBusqueda(unsigned long ahora) {
  estado = BUSCANDO;
  inicioBarridoMs = ahora; verificandoLinea = false; muestrasRecup = 0;
  direccionBusqueda = (ultimoLado != 0) ? ultimoLado : -1;
  tramoBusqueda = 0;
  pulsosDados = 0;
  enPulso = true;
  inicioFaseMs = ahora;
  if (traza) {
    Serial.print("Linea perdida, buscando hacia ");
    Serial.println(direccionBusqueda < 0 ? "la izquierda" : "la derecha");
  }
}

// Avanza el barrido por pulsos; devuelve false si se detuvo por no encontrar la línea
/**
 * Avanza el barrido: pulso de giro sobre el eje (PULSO_MS), pausa con freno (PAUSA_MS)
 * y cambio de sentido al terminar cada tramo de 3, 6, 9 y 12 pulsos.
 * @return false si se acabaron los tramos (el carro ya quedó detenido por seguridad)
 */
bool avanzarBusqueda(unsigned long ahora) {
  if (enPulso) {
    if (ahora - inicioFaseMs >= PULSO_MS) {
      enPulso = false;
      inicioFaseMs = ahora;
      pulsosDados++;
    }
  } else if (ahora - inicioFaseMs >= PAUSA_MS) {
    if (pulsosDados >= PULSOS_POR_TRAMO[tramoBusqueda]) {
      tramoBusqueda++;
      if (tramoBusqueda >= NUM_TRAMOS) {
        detenerPorSeguridad("no se encontro la linea tras el barrido", MOTIVO_BARRIDO);
        return false;
      }
      pulsosDados = 0;
      direccionBusqueda = -direccionBusqueda;
    }
    enPulso = true;
    inicioFaseMs = ahora;
  }
  comandoIzq = direccionBusqueda * PWM_BUSQUEDA;    // giro sobre su eje
  comandoDer = -direccionBusqueda * PWM_BUSQUEDA;
  return true;
}

// true = ciclo atendido aqui; false = permitir recuperar SIG por el bloque original.
/**
 * Verificación de recuperación durante BUSCANDO: cuando un sensor ve negro, frena,
 * espera el asentamiento y exige MUESTRAS_RECUP lecturas útiles seguidas antes de
 * volver a SIGUIENDO. También aplica el límite total de búsqueda y el paro por todo negro.
 * @return true si este ciclo ya quedó atendido (el carro se mantiene frenado);
 *         false si se debe seguir con la lógica normal (recuperación confirmada o no aplica)
 */
bool atenderVerificacion(unsigned long ahora, int n) {
  if (estado != BUSCANDO || !verificarRecuperacion) return false;
  if (ahora - inicioBarridoMs >= LIMITE_BUSQUEDA_MS) {
    detenerPorSeguridad("limite de tiempo de busqueda V7", MOTIVO_BARRIDO);
    return true;
  }
  bool util = n > 0 && n < NUM_SENSORES;
  if (n == NUM_SENSORES) {
    if (!todoNegroActivo) { todoNegroActivo = true; inicioTodoNegroMs = ahora; }
    else if (ahora-inicioTodoNegroMs > TIEMPO_TODO_NEGRO_MS) {
      detenerPorSeguridad("todos los sensores en negro durante busqueda", MOTIVO_TODO_NEGRO);
      return true;
    }
  }
  // 00000 no cuenta como linea valida. Frenar en vez de girar a ciegas.
  if (!verificandoLinea && n > 0) {
    verificandoLinea = true; inicioVerificacionMs = ahora; muestrasRecup = 0;
    ++recIntentos;
    if (enPulso) ++pulsosDados; // contar incluso el pulso interrumpido
    enPulso = false; inicioFaseMs = ahora;
  }
  if (!verificandoLinea) return false;
  if (n == 0) {
    verificandoLinea = false; muestrasRecup = 0; ++recRechazos;
    inicioFaseMs = ahora; // retomar el mismo tramo luego de la pausa
    return true; // mantener freno este ciclo
  }
  if (!util) { muestrasRecup = 0; inicioVerificacionMs = ahora; return true; }
  if (ahora-inicioVerificacionMs < ASENTAMIENTO_MS) return true;
  if (++muestrasRecup < MUESTRAS_RECUP) return true;
  verificandoLinea = false; ++recConfirmadas;
  return false; // el bloque original reinicia el filtro y retoma el PD
}

// Devuelve el lado fisico SOLO si aparece un extremo, sin centro ni sensores del otro lado.
/**
 * Indica si solo se ve la línea en un extremo: S1 sin S4/S5, o S5 sin S1/S2, y con
 * el centro (S3) blanco. Señal de una curva cerrada.
 * @return -1 extremo izquierdo, +1 extremo derecho, 0 ninguno
 */
int extremoVisible() {
  if (lecturas[2] == LOW) return 0;
  int lado = 0;
  if (lecturas[0] == LOW && lecturas[3] == HIGH && lecturas[4] == HIGH) lado = -1;
  else if (lecturas[4] == LOW && lecturas[0] == HIGH && lecturas[1] == HIGH) lado = 1;
  return S1_A_LA_IZQUIERDA ? lado : -lado;
}
/** Lado de la línea según los pesos: -1 izquierda, 0 centrada, +1 derecha. */
int ladoVisible() {
  int suma = 0;
  for (int i=0; i<NUM_SENSORES; ++i) if (lecturas[i]==LOW) suma += PESOS[i];
  if (!S1_A_LA_IZQUIERDA) suma = -suma;
  return (suma>0)-(suma<0);
}
/** Termina el giro asistido: vuelve a SIGUIENDO y deja una pausa antes de otro giro. */
void salirGiro(unsigned long ahora) {
  estado = SIGUIENDO; reiniciarFiltro = true; giroSinLinea = false;
  giroEnPausa = true; finGiroMs = ahora;
}
// true: se calculo la orden del giro; false: seguir con la maquina de estados habitual.
/**
 * Giro asistido (estado GIRO). Entra desde SIGUIENDO cuando extremoVisible() lo indica
 * y no hay un color pendiente. Gira con la rueda interior detenida hasta que:
 *  - el centro ve la línea, o aparece del lado opuesto, o pasa LIMITE_GIRO_MS: sale a SIGUIENDO;
 *  - se pierde la línea más de LIMITE_GIRO_SIN_LINEA_MS: pasa a BUSCANDO.
 * @param inicioBusquedaEsteCiclo se pone en true si se empezó una búsqueda (para el registro)
 * @return true si este ciclo ya tiene orden de motores
 */
bool atenderGiro(unsigned long ahora, int n, bool &inicioBusquedaEsteCiclo) {
  if (!giroHabilitado) return false;
  if (giroEnPausa && (ahora-finGiroMs >= PAUSA_REENTRADA_GIRO_MS ||
                      (lecturas[2]==LOW && n<NUM_SENSORES))) giroEnPausa = false;
  if (estado == SIGUIENDO && !giroEnPausa && n>0 && n<NUM_SENSORES && colorPendiente==COLOR_NINGUNO) {
    int extremo = extremoVisible();
    if (extremo) {
      estado=GIRO; ladoGiro=extremo; ultimoLado=extremo;
      inicioGiroMs=ahora; giroSinLinea=false; ++giros;
    }
  }
  if (estado != GIRO) return false;
  // La condicion de todo negro se atiende sin girar a ciegas.
  if (n==NUM_SENSORES) {
    comandoIzq=comandoDer=0; salirGiro(ahora); return false;
  }
  if (n==0) {
    if (!giroSinLinea) { giroSinLinea=true; inicioGiroSinLineaMs=ahora; ++perdidas; }
    if (ahora-inicioGiroSinLineaMs >= LIMITE_GIRO_SIN_LINEA_MS || ahora-inicioGiroMs >= LIMITE_GIRO_MS) {
      ++girosBusqueda; giroSinLinea=false; giroEnPausa=true; finGiroMs=ahora;
      ++busquedas; colorPendiente=COLOR_NINGUNO; iniciarBusqueda(ahora);
      inicioBusquedaEsteCiclo=true; return false;
    }
  } else {
    if (giroSinLinea) { ++recuperadas; giroSinLinea=false; }
    if (lecturas[2]==LOW) { ++girosCentro; salirGiro(ahora); return false; }
    if (ladoVisible()==-ladoGiro) { ++girosOpuesto; salirGiro(ahora); return false; }
    if (ahora-inicioGiroMs >= LIMITE_GIRO_MS) { ++girosLimite; salirGiro(ahora); return false; }
  }
  // Solo el lado interior se detiene o gira despacio. No invertir ruedas en GIRO.
  int32_t exterior = PWM_GIRO < PWM_BASE ? PWM_GIRO : PWM_BASE;
  int32_t interior = PWM_INTERIOR_GIRO < exterior ? PWM_INTERIOR_GIRO : exterior;
  comandoIzq = ladoGiro<0 ? interior : exterior;
  comandoDer = ladoGiro<0 ? exterior : interior;
  return true;
}

/**
 * Bifurcación en "Y".
 * Detección: estando en SIGUIENDO, sin acción ni color pendiente, los 5 sensores en
 * negro durante Y_MUESTRAS_MARCA lecturas (mientras tanto se avanza despacio a yPWM).
 * Fase Y_MARCA: avance recto hasta Y_MUESTRAS_LIBRE lecturas sin todo negro.
 * Fase Y_ELEGIR: gira hacia yLado (rueda interior a yInterior). Primero exige ver la
 * rama solo del lado elegido (yRamaVista); después, Y_MUESTRAS_CENTRO lecturas con la
 * línea centrada. Entonces vuelve a SIGUIENDO y bloquea otra Y durante Y_BLOQUEO_MS.
 * Paros: tiempo agotado (yLimiteMs o Y_LIMITE_MARCA_MS) o todo negro persistente.
 * @return true si este ciclo lo atendió la bifurcación
 */
// La marca debe cubrir los cinco sensores, incluida su separacion longitudinal.
// Y no se activa desde COLOR, BUS, GIRO ni durante una accion RGB.
bool atenderBifurcacion(unsigned long ahora, int n) {
  if (!yHabilitada || diagnosticoIR) return false;
  if (yEnBloqueo && ahora-yFinMs>=Y_BLOQUEO_MS) yEnBloqueo=false;
  if (estado!=BIFURCACION) {
    if (estado!=SIGUIENDO || yEnBloqueo || faseAccion!=FA_NINGUNA || colorPendiente!=COLOR_NINGUNO || n!=NUM_SENSORES) {
      yMarcaRep=0; return false;
    }
    if (++yMarcaRep<Y_MUESTRAS_MARCA) {
      // Reducir avance sobre la marca, sin iniciar el giro antes de confirmarla.
      comandoIzq=comandoDer=yPWM<PWM_BASE?yPWM:PWM_BASE;
      return true;
    }
    estado=BIFURCACION; yFase=Y_MARCA; yInicioMs=ahora;
    yLibreRep=yCentroRep=yMarcaRep=0; yRamaVista=false;
    yDuracionMs=0; yResultado="EN_CURSO"; ++yDetectadas;
    todoNegroActivo=false; observarFinColor=false;
    reiniciarAnticipacion();
  }
  yDuracionMs=ahora-yInicioMs;
  if (yDuracionMs>=yLimiteMs || (yFase==Y_MARCA && yDuracionMs>=Y_LIMITE_MARCA_MS)) {
    yResultado=yFase==Y_MARCA?"MARCA_AGOTADA":"RAMA_AGOTADA";
    detenerPorSeguridad("Y: no se confirmo la rama elegida",MOTIVO_BIFURCACION);
    return true;
  }
  // Proteccion de negro persistente tambien durante la maniobra de giro.
  if(n==NUM_SENSORES) {
    if(!todoNegroActivo) {todoNegroActivo=true;inicioTodoNegroMs=ahora;}
    else if(ahora-inicioTodoNegroMs>=TIEMPO_TODO_NEGRO_MS) {
      yResultado="TODO_NEGRO";detenerPorSeguridad("Y: todo negro persistente",MOTIVO_TODO_NEGRO);return true;
    }
  }
  int32_t exterior=yPWM<PWM_BASE?yPWM:PWM_BASE;
  int32_t interior=yInterior<exterior?yInterior:exterior;
  if(yFase==Y_MARCA) {
    if(n<NUM_SENSORES) ++yLibreRep; else yLibreRep=0;
    if(yLibreRep<Y_MUESTRAS_LIBRE) {comandoIzq=comandoDer=exterior;return true;}
    yFase=Y_ELEGIR; yInicioGiroMs=ahora;
  }
  // Usar evidencia lateral exclusiva del lado seleccionado, no aceptar solo S3
  // ni una lectura simetrica de las dos ramas como prueba de seleccion.
  int lado=ladoVisible();
  bool util=n>0 && n<NUM_SENSORES;
  bool izqVisible=lecturas[0]==LOW || lecturas[1]==LOW;
  bool derVisible=lecturas[3]==LOW || lecturas[4]==LOW;
  if(!S1_A_LA_IZQUIERDA) {bool tmp=izqVisible;izqVisible=derVisible;derVisible=tmp;}
  if(util && lado==yLado && (yLado<0?izqVisible&&!derVisible:derVisible&&!izqVisible)) yRamaVista=true;
  bool centrada=util && lecturas[2]==LOW && lecturas[0]==HIGH && lecturas[4]==HIGH && fabs(errorIRColor(n))<=0.5f;
  if(yRamaVista && centrada && ahora-yInicioGiroMs>=Y_MIN_GIRO_MS) {
    ++yCentroRep;
    comandoIzq=comandoDer=exterior;
    if(yCentroRep>=Y_MUESTRAS_CENTRO) {
      ++yCompletadas; if(yLado<0) ++yIzquierdas; else ++yDerechas;
      yResultado="COMPLETO"; yFase=Y_INACTIVA; yEnBloqueo=true; yFinMs=ahora;
      estado=SIGUIENDO; reiniciarFiltro=true; ultimoLado=yLado;
      reiniciarAnticipacion(); todoNegroActivo=false;
      giroEnPausa=true; finGiroMs=ahora;
    }
  } else {
    yCentroRep=0;
    comandoIzq=yLado<0?interior:exterior;
    comandoDer=yLado<0?exterior:interior;
  }
  return true;
}
/** Imprime la configuración y las estadísticas de la bifurcación (comando YINFO). */
void imprimirY() {
  Serial.printf("Y=%s RUTA=%s YPWM=%ld YINTERIOR=%ld YTIEMPO=%lu detectadas=%lu completas=%lu izquierda=%lu derecha=%lu ramaVista=%u duracion_ms=%lu resultado=%s\n",yHabilitada?"ON":"OFF",yLado<0?"IZQUIERDA":"DERECHA",(long)yPWM,(long)yInterior,yLimiteMs,yDetectadas,yCompletadas,yIzquierdas,yDerechas,(unsigned)yRamaVista,yDuracionMs,yResultado);
}
/** Envía comandoIzq/comandoDer a los motores; en la pausa del barrido, frena. */
void aplicarMotores() {
  if (!MOTORES_HABILITADOS) return;
  if (estado == BUSCANDO && !enPulso) frenar();     // pausa entre pulsos
  else mover(comandoIzq, comandoDer);
}

/** Línea de traza: estado, sensores (# = negro), error filtrado y órdenes. */
void imprimirEstado(int numNegros) {
  Serial.print(NOMBRES_ESTADO[estado]);
  Serial.print(" ");
  for (int i = 0; i < NUM_SENSORES; i++) {
    Serial.print(lecturas[i] == LOW ? "# " : ". ");
  }
  Serial.print(" negros=");
  Serial.print(numNegros);
  Serial.print(" errorF=");
  Serial.print(errorFiltrado, 2);
  Serial.print(" izq=");
  Serial.print(comandoIzq);
  Serial.print(" der=");
  Serial.println(comandoDer);
}


// ==========================================================================
// 6. INICIO Y FIN
// ==========================================================================
// Arranca solo si hay línea bajo el sensor; si no, la Pi recibe RES_ERR_SIN_LINEA
/**
 * Arranca la marcha si se cumplen las condiciones:
 *  - Hay línea útil bajo el sensor (1 a 4 sensores en negro); si no, RES_ERR_SIN_LINEA.
 *  - El sensor de color tiene un dato válido reciente; si no, RES_ERR_RGB.
 * Al arrancar borra los bloqueos de 15 s, la anticipación y el historial de retroceso,
 * vuelve a la velocidad baja, reinicia el filtro y enciende el driver (STBY = HIGH).
 * Los contadores de segmentos NO se borran (solo con REINICIAR_CONTADORES).
 * @return código RES_* que se devuelve a la Pi
 */
uint8_t iniciarMarcha() {
  if (estado != DETENIDO) return RES_OK;            // ya estaba en marcha
  if (diagnosticoIR && (rgbHabilitado || giroHabilitado || verificarRecuperacion)) {
    Serial.println("DIAG requiere RGB OFF, GIRO OFF, REC OFF."); return RES_ERR_PARAMETRO;
  }
  int numNegros = leerSensores();
  if (numNegros == 0 || numNegros == NUM_SENSORES) {
    Serial.printf("INICIO IR rechazado: S=%d%d%d%d%d N=%d\n",lecturas[0],lecturas[1],lecturas[2],lecturas[3],lecturas[4],numNegros);
    return RES_ERR_SIN_LINEA;
  }
  if (rgbHabilitado && (!rgbIniciado || !rgbValido || millis()-ultimoDatoRGB > CADUCIDAD_RGB_MS)) {
    Serial.println("INICIO rechazado: RGB sin datos validos."); return RES_ERR_RGB;
  }
  for (int i=0;i<4;++i) accionColorReciente[i]=false;   // nueva marcha: sin bloqueos de color
  reiniciarAnticipacion();
  faseAccion=FA_NINGUNA; limpiarRetro();
  if (perfilesVelocidad) aplicarPerfilVelocidad(false);

  frenoPendiente = false;
  soltar();
  comandoIzq = 0;
  comandoDer = 0;
  reiniciarFiltro = true;
  ultimoLado = 0;
  giroSinLinea=false; giroEnPausa=false; ladoGiro=0;
  todoNegroActivo = false;
  motivoParo = MOTIVO_NINGUNO;
  estado = SIGUIENDO;
  if (MOTORES_HABILITADOS) digitalWrite(PIN_STBY, HIGH);
  Serial.println("INICIO: en marcha.");
  return RES_OK;
}

/** FIN: detiene el carro. Si ya estaba detenido por seguridad, conserva el motivo. */
void detenerMarcha() {
  if (estado != DETENIDO) {
    detenerMotores();
    motivoParo = MOTIVO_NINGUNO;
  } // conservar motivo si ya se detuvo por seguridad
  Serial.println("FIN: detenido.");
}


// ==========================================================================
// 7. INTERFAZ LOCAL, REGISTROS Y ACCIONES POR COLOR
// ==========================================================================
// La interfaz local (Monitor Serie y botón BOOT) se usó en V1-V12 para calibrar.
// En la versión final solo queda activo BOOT para detener (COMANDOS_SERIAL = false).
// prearranque: cuenta regresiva de START por Serial. modoLinea/modoRGB: impresión
// continua de los sensores estando detenido. entrada[]: línea de comando recibida.
// ciclos, dtMax, ...: medición del período real del lazo de control.
// --- Interfaz local y diagnostico (no intervienen en las ecuaciones PD) ---
const int PIN_BOOT = 0;
bool prearranque = false, modoLinea = false, modoRGB = false;
unsigned long inicioCuenta = 0, duracionCuenta = 0, ultimaLinea = 0;
int bootCrudo = HIGH, bootEstable = HIGH;
unsigned long cambioBoot = 0;
char entrada[48]; unsigned int longitudEntrada = 0; bool desborde = false;
unsigned long ciclos = 0, dtMax = 0, dtLargos = 0, ultimoCicloMedido = 0;
bool hayCicloPrevio = false;
uint64_t sumaDt = 0;

// Registro de los últimos 400 ciclos (unos 2 s) con sensores, error, derivada y
// órdenes. "captura" es una copia congelada en el momento de una pérdida o paro,
// para analizar qué pasó justo antes ("DUMP PERDIDA").
// Dos buffers en RAM: últimos 400 ciclos y copia al entrar a BUSCANDO.
// A 5 ms, cada uno cubre aproximadamente 2 segundos. No se escribe en flash.
const uint16_t CAP_REG = 400;
struct Registro {
  uint32_t t_ms, dt_us;
  float error, filtrado, derivada;
  int16_t izq, der;
  int8_t lado, dir;
  uint8_t mascara, n, est, modo; // modo: 0=mover, 1=freno, 2=driver off
};
Registro historial[CAP_REG], captura[CAP_REG];
uint16_t posReg=0, cantReg=0, posCap=0, cantCap=0;
uint32_t inicioRegistro=0, previoUs=0, intervaloUs=0;
bool previoUsValido=false;

/**
 * Guarda el ciclo actual en el registro circular de diagnóstico y, si el carro avanza
 * normalmente, también la orden aplicada en el historial de retroceso. Ese historial
 * se vacía si se interrumpe más de 50 ms (por ejemplo, tras un paro).
 */
void registrarCiclo(unsigned long ahora, int n) {
  Registro &r=historial[posReg];
  r.t_ms=(uint32_t)(ahora-inicioRegistro); r.dt_us=intervaloUs;
  int suma=0; r.mascara=0;
  for (int i=0;i<NUM_SENSORES;i++) {
    if (lecturas[i]==LOW) { r.mascara |= (1U<<i); suma+=PESOS[i]; }
  }
  if (!S1_A_LA_IZQUIERDA) suma=-suma;
  bool valido=(n>0 && n<NUM_SENSORES);
  r.error=valido ? (float)suma/n : NAN;
  r.filtrado=errorFiltrado;
  r.derivada=(valido && estado==SIGUIENDO) ? errorFiltrado-errorFiltradoAnterior : NAN;
  r.izq=(int16_t)comandoIzq; r.der=(int16_t)comandoDer;
  r.lado=(int8_t)ultimoLado; r.dir=(estado==BUSCANDO)?(int8_t)direccionBusqueda:0;
  r.n=(uint8_t)n; r.est=(uint8_t)estado;
  r.modo=(estado==DETENIDO || (estado==BUSCANDO && !enPulso) || faseAccion==FA_FRENO || faseAccion==FA_PAUSA_RETRO || faseAccion==FA_PAUSA_ADELANTE) ? 1 : 0;
  if (!MOTORES_HABILITADOS) r.modo=2;
  posReg=(posReg+1)%CAP_REG; if (cantReg<CAP_REG) ++cantReg;
  // Mantener las maniobras del barrido, incluidas sus pausas reales.
  // No sobrescribir el anillo mientras se reproduce una accion.
  if (faseAccion==FA_NINGUNA && MOTORES_HABILITADOS && estado!=DETENIDO) {
    if(cantRetro && (uint32_t)((uint32_t)ahora-historialRetro[(posRetro+CAP_RETRO-1)%CAP_RETRO].t)>50u) limpiarRetro();
    uint8_t flags=(motorEnFreno?RET_FRENO:0)|(estado==BUSCANDO?RET_BUS:0);
    historialRetro[posRetro]={(uint32_t)ahora,(int16_t)(motorEnFreno?0:comandoIzq),(int16_t)(motorEnFreno?0:comandoDer),flags};
    posRetro=(posRetro+1)%CAP_RETRO; if(cantRetro<CAP_RETRO) ++cantRetro;
  } else if(faseAccion==FA_NINGUNA) limpiarRetro();
}
/** Copia el registro actual en "captura" para conservar lo ocurrido antes de una pérdida. */
void congelarPerdida() {
  memcpy(captura,historial,sizeof(historial));
  posCap=posReg; cantCap=cantReg;
}
/** Imprime en CSV el registro de ciclos (o la captura de la pérdida). Solo detenido. */
void volcarRegistro(bool dePerdida) {
  if (estado!=DETENIDO || prearranque || frenoPendiente) {
    Serial.println("DUMP: espere detenido y freno completado."); return;
  }
  modoLinea=false; modoRGB=false;
  const Registro *datos=dePerdida?captura:historial;
  uint16_t cantidad=dePerdida?cantCap:cantReg;
  uint16_t pos=dePerdida?posCap:posReg;
  Serial.printf("DUMP %s, muestras=%u, tolerancia actual=%lu ms, motivo=%u\n",dePerdida?"PERDIDA":"FINAL",(unsigned)cantidad,TIEMPO_TOLERANCIA_MS,(unsigned)motivoParo);
  Serial.println("t_ms,dt_us,S1S2S3S4S5,N,e,ef,de,I,D,lado,busqueda,estado,modo");
  for (uint16_t j=0;j<cantidad;j++) {
    const Registro &r=datos[(pos+CAP_REG-cantidad+j)%CAP_REG];
    Serial.printf("%lu,%lu,%d%d%d%d%d,%u,%.3f,%.3f,%.3f,%d,%d,%d,%d,%s,%s\n",
      (unsigned long)r.t_ms,(unsigned long)r.dt_us,
      !(r.mascara&1),!(r.mascara&2),!(r.mascara&4),!(r.mascara&8),!(r.mascara&16),
      (unsigned)r.n,r.error,r.filtrado,r.derivada,(int)r.izq,(int)r.der,(int)r.lado,(int)r.dir,
      NOMBRES_ESTADO[r.est],r.modo==0?"PWM":r.modo==1?"FRENO":"OFF");
  }
  Serial.println("FIN DUMP");
}

/** Imprime en CSV el registro de lecturas RGB. Solo detenido. */
void volcarRGB() {
  if (estado!=DETENIDO || prearranque || frenoPendiente) {
    Serial.println("DUMP RGB: espere detenido y freno completado."); return;
  }
  modoRGB=false; modoLinea=false;
  Serial.printf("DUMP RGB, muestras=%u total=%lu\n",(unsigned)cantRGB,totalRGB);
  Serial.println("t_ms,C,R,G,B,color,rep,armado,estado_previo,IR_previo");
  for (uint16_t j=0;j<cantRGB;++j) {
    const RegistroRGB &r=historialRGB[(posRGB+CAP_RGB-cantRGB+j)%CAP_RGB];
    Serial.printf("%lu,%u,%u,%u,%u,%s,%u,%s,%s,%d%d%d%d%d\n",
      (unsigned long)r.t_ms,(unsigned)r.c,(unsigned)r.r,(unsigned)r.g,(unsigned)r.b,
      nombreColorRGB((ColorRGB)r.color),(unsigned)r.rep,nombreColorRGB((ColorRGB)r.pendiente),NOMBRES_ESTADO[r.est],
      !(r.mascaraIR&1),!(r.mascaraIR&2),!(r.mascaraIR&4),!(r.mascaraIR&8),!(r.mascaraIR&16));
  }
  Serial.println("FIN DUMP RGB");
}


// --- Acciones por color ---
// Todas son no bloqueantes: avanzan un paso en cada ciclo de 5 ms, así que FIN y el
// watchdog siguen funcionando durante el freno de 10 s y el retroceso.
// Acciones no bloqueantes. El estado permanece COLOR: no se rearma RGB
// durante el freno, retroceso ni retorno. STOP sigue disponible.
/** Frena las dos ruedas (orden 0) durante una acción. */
void frenoAccion() { comandoIzq=comandoDer=0; if(MOTORES_HABILITADOS) frenar(); }
/** Índice anterior y siguiente en el búfer circular del historial de retroceso. */
uint16_t anteriorRetro(uint16_t i) { return (i+CAP_RETRO-1)%CAP_RETRO; }
uint16_t siguienteRetro(uint16_t i) { return (i+1)%CAP_RETRO; }
/**
 * Prepara el retroceso: recorre el historial hacia atrás desde la orden más reciente
 * hasta acumular RETRO_COLOR_MS (3 s). Fija los índices de inicio y fin.
 * @return false si no hay 3 s de historial continuo (por ejemplo, justo después de
 *         INICIO o de otra acción); en ese caso el carro se detiene por seguridad.
 */
bool prepararRetro(unsigned long ahora) {
  histRetroMs=retroEjecutadoMs=retornoEjecutadoMs=0;
  histRetroMuestras=histRetroBarrido=histRetroFreno=0;
  if (!cantRetro || !MOTORES_HABILITADOS) return false;
  anclaRetro=(uint32_t)ahora;
  finRetroIndice=anteriorRetro(posRetro);
  if((uint32_t)(anclaRetro-historialRetro[finRetroIndice].t)>50u) return false;
  uint16_t i=finRetroIndice;
  for(uint16_t j=0;j<cantRetro;++j) {
    const OrdenRetro &orden=historialRetro[i];
    histRetroMs=(uint32_t)(anclaRetro-orden.t);
    ++histRetroMuestras;
    if(orden.flags&RET_BUS) ++histRetroBarrido;
    if(orden.flags&RET_FRENO) ++histRetroFreno;
    if (histRetroMs>=RETRO_COLOR_MS) {
      inicioRetroIndice=i; cursorRetro=finRetroIndice; return true;
    }
    i=anteriorRetro(i);
  }
  return false;
}
/**
 * Reproduce el historial según el tiempo transcurrido de la fase.
 * inverso = true (retroceso): de la orden más reciente a la más antigua, con signo
 * negativo. inverso = false (retorno): de la más antigua a la más reciente, con signo
 * positivo. Los ciclos que estaban frenados se reproducen frenados.
 */
void reproducirRetro(unsigned long elapsed,bool inverso) {
  // Buscar la orden vigente en el instante original; tiempos reales de los ciclos.
  uint32_t edad=inverso?(uint32_t)elapsed:(uint32_t)(RETRO_COLOR_MS-elapsed);
  if (inverso) {
    while(cursorRetro!=inicioRetroIndice && (uint32_t)(anclaRetro-historialRetro[cursorRetro].t)<edad) cursorRetro=anteriorRetro(cursorRetro);
  } else {
    while(cursorRetro!=finRetroIndice && (uint32_t)(anclaRetro-historialRetro[siguienteRetro(cursorRetro)].t)>=edad)
      cursorRetro=siguienteRetro(cursorRetro);
  }
  const OrdenRetro &orden=historialRetro[cursorRetro];
  if(orden.flags&RET_FRENO) {frenoAccion();return;}
  int signo=inverso?-1:1;
  comandoIzq=signo*orden.izq;
  comandoDer=signo*orden.der;
  aplicarMotores();
}
/** Cierra la acción: vuelve a seguir la línea dentro del segmento de color, ya sin acción. */
void terminarAccion(unsigned long ahora, AccionColor a) {
  ++accionesTerminadas[a]; faseAccion=FA_NINGUNA;
  inicioCruce=ahora; muestrasFinColor=0; limpiarRetro();
  reiniciarFiltro=true; bloqueoColor=true;
}
/**
 * Opción VELRGB (apagada por defecto): ejecuta el cambio de velocidad apenas se
 * confirma el color, antes de cruzarlo. Cuenta el segmento una sola vez.
 */
// La velocidad puede activarse por confirmacion RGB, incluso si IR sigue viendo negro.
// La misma anticipacion se consume normalmente al cruzar, sin duplicar accion ni conteo.
void atenderVelocidadRGB() {
  if(!velocidadPorRGB || velocidadPendienteEjecutada || !rgbValido ||
     colorPendiente==COLOR_NINGUNO || accionesColor[colorPendiente]!=ACC_VELOCIDAD ||
     !perfilesVelocidad || faseAccion!=FA_NINGUNA ||
     !(estado==SIGUIENDO || estado==TOLERANCIA || estado==GIRO)) return;
  ++segmentosColor[colorPendiente];
  velocidadPendienteEjecutada=true;   // el cruce de este segmento ya no vuelve a contarlo
  unsigned long ahora=millis();
  if(colorBloqueado(colorPendiente,ahora)) { ++accionesIgnoradas[colorPendiente]; return; }
  registrarAccionColor(colorPendiente,ahora);
  ++accionesIniciadas[ACC_VELOCIDAD];
  aplicarPerfilVelocidad(!velocidadRapida); ++accionesTerminadas[ACC_VELOCIDAD];
}
/**
 * Se llama al empezar a cruzar un color. Suma el segmento al contador y, si el color
 * tiene acción y no está en su bloqueo de 15 s, la empieza:
 *  - VELOCIDAD: alterna el perfil de inmediato.
 *  - FRENO: pasa a FA_FRENO.
 *  - RETROCESO: prepara el historial y pasa a FA_PAUSA_RETRO (o detiene si falta historial).
 */
void iniciarAccionColor(unsigned long ahora) {
  if(velocidadPendienteEjecutada && accionesColor[colorCruce]==ACC_VELOCIDAD) {
    velocidadPendienteEjecutada=false; return;
  }
  velocidadPendienteEjecutada=false;
  ++segmentosColor[colorCruce];
  AccionColor a=accionesColor[colorCruce];
  if(a==ACC_NINGUNA) return;
  if(colorBloqueado(colorCruce,ahora)) { ++accionesIgnoradas[colorCruce]; return; }  // se cruza sin accion
  registrarAccionColor(colorCruce,ahora);
  ++accionesIniciadas[a];
  if(a==ACC_VELOCIDAD) {
    aplicarPerfilVelocidad(!velocidadRapida); ++accionesTerminadas[a]; return;
  }
  inicioFaseAccion=ahora;
  if(a==ACC_FRENO) { faseAccion=FA_FRENO; frenoAccion(); return; }
  if(!prepararRetro(ahora)) {
    resultadoCruce="SIN_HISTORIAL";
    detenerPorSeguridad("retroceso requiere 3 s de historial desde START o ultima accion (incluye barridos)",MOTIVO_RETROCESO); return;
  }
  faseAccion=FA_PAUSA_RETRO; frenoAccion();
}
/**
 * Avanza la acción en curso un ciclo (freno -> pausa -> retroceso -> pausa -> retorno
 * -> reentrada al color). En el retroceso, los IR delanteros no miden la trayectoria,
 * así que solo se conserva el paro por todo negro y se exige un dato RGB válido.
 * @return true si este ciclo lo atendió la acción; false si terminó o no hay acción
 */
bool atenderAccionColor(unsigned long ahora,int n) {
  if(faseAccion==FA_NINGUNA) return false;
  unsigned long dt=ahora-inicioFaseAccion;
  if(faseAccion==FA_FRENO) {
    if(dt>=FRENO_COLOR_MS) { terminarAccion(ahora,ACC_FRENO); return false; }
    frenoAccion(); return true;
  }
  if(!rgbValido) {resultadoCruce="RGB_INVALIDO";detenerPorSeguridad("RGB invalido durante retroceso o retorno",MOTIVO_CRUCE_COLOR);return true;}
  // Sensor delantero no mide la trayectoria en retroceso; conservar paro de todo negro.
  if(n==NUM_SENSORES) {
    if(!todoNegroActivo) {todoNegroActivo=true;inicioTodoNegroMs=ahora;}
    else if(ahora-inicioTodoNegroMs>TIEMPO_TODO_NEGRO_MS) {
      resultadoCruce="TODO_NEGRO"; detenerPorSeguridad("todo negro durante retroceso",MOTIVO_TODO_NEGRO);return true;
    }
  }
  if(faseAccion==FA_PAUSA_RETRO) {
    if(dt<PAUSA_SENTIDO_MS) {frenoAccion();return true;}
    faseAccion=FA_RETRO;inicioFaseAccion=ahora;dt=0;
  }
  if(faseAccion==FA_RETRO) {
    retroEjecutadoMs=dt;
    if(dt<RETRO_COLOR_MS) {reproducirRetro(dt,true);return true;}
    faseAccion=FA_PAUSA_ADELANTE;inicioFaseAccion=ahora;frenoAccion();return true;
  }
  if(faseAccion==FA_PAUSA_ADELANTE) {
    if(dt<PAUSA_SENTIDO_MS) {frenoAccion();return true;}
    faseAccion=FA_RETORNO;inicioFaseAccion=ahora;cursorRetro=inicioRetroIndice;dt=0;
  }
  if(faseAccion==FA_RETORNO) {
    retornoEjecutadoMs=dt;
    if(dt<RETRO_COLOR_MS) {reproducirRetro(dt,false);return true;}
    // No declarar cruzado solo por encontrar negro antes del segmento original.
    faseAccion=FA_REENTRADA;inicioFaseAccion=ahora;dt=0;reiniciarFiltro=true;
  }
  if(faseAccion==FA_REENTRADA) {
    if(n==0 && rgbValido) {terminarAccion(ahora,ACC_RETRO);return false;}
    if(dt>=LIMITE_REENTRADA_MS || !rgbValido) {
      resultadoCruce="RETORNO_FALLIDO";detenerPorSeguridad("no se recupero entrada del color tras retorno",MOTIVO_RETROCESO);return true;
    }
    if(n<NUM_SENSORES) seguirLinea(n); else {frenoAccion();return true;}
    aplicarMotores();return true;
  }
  return true;
}
/** Imprime contadores, acciones asignadas y velocidades (comando CONTADORES). */
void imprimirContadores() {
  Serial.printf("CONTADORES ROJO=%lu VERDE=%lu AZUL=%lu TOTAL=%lu\n",segmentosColor[1],segmentosColor[2],segmentosColor[3],segmentosColor[1]+segmentosColor[2]+segmentosColor[3]);
  Serial.printf("IGNORADAS_15s ROJO=%lu VERDE=%lu AZUL=%lu\n",accionesIgnoradas[1],accionesIgnoradas[2],accionesIgnoradas[3]);
  Serial.printf("ACCIONES ROJO=%s VERDE=%s AZUL=%s FASE=%s\n",NOMBRES_ACCION[accionesColor[1]],NOMBRES_ACCION[accionesColor[2]],NOMBRES_ACCION[accionesColor[3]],NOMBRES_FASE[faseAccion]);
  Serial.printf("ACC_INICIO FRENO=%lu RETROCESO=%lu VELOCIDAD=%lu ACC_FIN FRENO=%lu RETROCESO=%lu VELOCIDAD=%lu\n",accionesIniciadas[1],accionesIniciadas[2],accionesIniciadas[3],accionesTerminadas[1],accionesTerminadas[2],accionesTerminadas[3]);
  Serial.printf("VELOCIDADES=%ld/%ld NIVEL=%s PERFIL=%s\n",(long)velocidadBaja,(long)velocidadAlta,velocidadRapida?"ALTA":"BAJA",perfilesVelocidad?"ON":"OFF");
}
/** Pone en cero las estadísticas y registros de diagnóstico al empezar una marcha. */
void limpiarEstadisticas() {
  yFase=Y_INACTIVA; yMarcaRep=yLibreRep=yCentroRep=0; yRamaVista=yEnBloqueo=false;
  yDetectadas=yCompletadas=yIzquierdas=yDerechas=yDuracionMs=0; yResultado="NINGUNO";
  histRetroMs=retroEjecutadoMs=retornoEjecutadoMs=0;
  histRetroMuestras=histRetroBarrido=histRetroFreno=0;
  velocidadPendienteEjecutada=false;
  // V13: los contadores de segmentos solo se borran con REINICIAR_CONTADORES desde la interfaz.
  memset(accionesIniciadas,0,sizeof(accionesIniciadas)); memset(accionesTerminadas,0,sizeof(accionesTerminadas)); limpiarRetro();
  memset(accionesIgnoradas,0,sizeof(accionesIgnoradas));
  muestrasSinLineaDiag = 0;
  ciclos = dtMax = dtLargos = ultimoCicloMedido = 0;
  perdidas = recuperadas = busquedas = 0;
  recIntentos = recRechazos = recConfirmadas = 0;
  giros=girosCentro=girosOpuesto=girosBusqueda=girosLimite=girosColor=0;
  memset(mascarasIR,0,sizeof(mascarasIR));
  anticipaciones = cruces = crucesCompletos = 0;
  muestrasFinColor=0; rechazosFinColor=recaidasColor=anticipacionesExpiradas=0;
  ultimaLatenciaColor=ultimaDuracionColor=ultimoFinColor=0;
  irUtilCruce=irCentroCruce=irLateralCruce=0; primeraIRCruce=-1;
  resultadoCruce="NINGUNO"; ultimaMascaraUtil=mascaraEntradaCruce=mascaraSalidaCruce=0;
  ultimoIRUtilMs=edadIREntrada=0;
  observarFinColor=ultimoCruceCompleto=false; ultimoColorCruzado=COLOR_NINGUNO;
  sumaDt = 0; hayCicloPrevio = false;
  posReg=cantReg=posCap=cantCap=0;
  inicioRegistro=millis(); previoUsValido=false; intervaloUs=0;
  inicioRegistroRGB=inicioRegistro; posRGB=cantRGB=0; totalRGB=0;
  for(int i=0;i<4;++i) { muestrasRGB[i]=0; maxRepRGB[i]=0; }
  maxTiempoRGBus=maxDtRealUs=0;
  intInicioRGB=interrupcionesRGB; fallosInicioRGB=fallosRGB;
}
/** Imprime toda la configuración y las estadísticas (comando INFO). */
void infoLocal() {
  imprimirContadores();
  imprimirY();
  Serial.printf("VELRGB=%s RETRO_HIST_ms=%lu muestras=%u barrido=%u freno=%u retro_ms=%lu retorno_ms=%lu\n",velocidadPorRGB?"ON":"OFF",histRetroMs,(unsigned)histRetroMuestras,(unsigned)histRetroBarrido,(unsigned)histRetroFreno,retroEjecutadoMs,retornoEjecutadoMs);
  Serial.printf("VENTANA=%lu ms CRUCE=%lu ms PWM_CRUCE=%ld anticipaciones=%lu cruces=%lu completos=%lu\n", VENTANA_COLOR_MS,LIMITE_CRUCE_MS,(long)PWM_CRUCE,anticipaciones,cruces,crucesCompletos);
  Serial.printf("FINCOLOR=%u rechazosFin=%lu recaidas50ms=%lu expiradas=%lu ultimoColor=%s latencia_ms=%lu duracion_ms=%lu ultimoCompleto=%u\n",
    (unsigned)MUESTRAS_FIN_COLOR,rechazosFinColor,recaidasColor,anticipacionesExpiradas,
    nombreColorRGB(ultimoColorCruzado),ultimaLatenciaColor,ultimaDuracionColor,(unsigned)ultimoCruceCompleto);
  Serial.printf("CRUCEBAL=%ld SALIDACOLOR=%s irUtil=%lu irCentro=%lu irLateral=%lu primeraIR_ms=%ld resultado=%s\n",
    (long)balanceCruce,salidaCentradaColor?"ON":"OFF",irUtilCruce,irCentroCruce,irLateralCruce,primeraIRCruce,resultadoCruce);
  Serial.printf("IRentrada=%d%d%d%d%d edadIR_ms=%lu IRsalida=%d%d%d%d%d\n",
    !(mascaraEntradaCruce&1),!(mascaraEntradaCruce&2),!(mascaraEntradaCruce&4),!(mascaraEntradaCruce&8),!(mascaraEntradaCruce&16),edadIREntrada,
    !(mascaraSalidaCruce&1),!(mascaraSalidaCruce&2),!(mascaraSalidaCruce&4),!(mascaraSalidaCruce&8),!(mascaraSalidaCruce&16));
  Serial.printf("RGBVERDE=%lu MARGEN_VERDE=%lu pp\n", (unsigned long)PORCENTAJE_VERDE, (unsigned long)MARGEN_VERDE);
  Serial.printf("RGBFIRMA=%s (G>=37%%, G-R>=10 pp, G>=B)\n",firmaVerde?"ON":"OFF");
  Serial.printf("RGBROJO=%s R>=%lu%% R-G>=%lu pp R-B>=%lu pp\n",firmaRoja?"ON":"OFF",
    (unsigned long)umbralFirmaRoja,(unsigned long)margenRojoVerde,(unsigned long)margenRojoAzul);
  imprimirRGB();
  Serial.printf("RGB_MODO=%s muestras=%lu ninguno=%lu rojo=%lu verde=%lu azul=%lu maxRepR=%u maxRepG=%u maxRepB=%u INT_desde_inicio=%lu fallos_desde_inicio=%lu maxRGB_us=%lu maxDt_us=%lu REG_RGB=%u\n",
    rgbHabilitado?"ON":"OFF",totalRGB,muestrasRGB[0],muestrasRGB[1],muestrasRGB[2],muestrasRGB[3],
    (unsigned)maxRepRGB[1],(unsigned)maxRepRGB[2],(unsigned)maxRepRGB[3],
    interrupcionesRGB-intInicioRGB,fallosRGB-fallosInicioRGB,(unsigned long)maxTiempoRGBus,(unsigned long)maxDtRealUs,(unsigned)cantRGB);
  Serial.printf("TOL=%lu ms MEMORIA=%s TRACE=%s REG=%u CAP=%u\n",TIEMPO_TOLERANCIA_MS,conservarMemoria?"ON":"OFF",traza?"ON":"OFF",(unsigned)cantReg,(unsigned)cantCap);
  Serial.printf("PWM=%ld KP=%.1f KD=%.1f ALFA=%.2f RED=%.2f\n", (long)PWM_BASE, KP, KD, ALFA_FILTRO, REDUCCION_EN_CURVA);
  Serial.printf("BUSPWM=%ld PULSO=%lu ms LIMITE_MOTOR=%ld\n", (long)PWM_BUSQUEDA, PULSO_MS, (long)PWM_LIMITE_MOTOR);
  Serial.printf("REC=%s intentos=%lu rechazos=%lu confirmadas=%lu asentamiento=%lu ms muestras=%u\n",
    verificarRecuperacion?"ON":"OFF",recIntentos,recRechazos,recConfirmadas,ASENTAMIENTO_MS,(unsigned)MUESTRAS_RECUP);
  Serial.printf("GIRO=%s GIROPWM=%ld GIROINT=%ld giros=%lu centro=%lu opuesto=%lu aBusqueda=%lu limite=%lu color=%lu\n",
    giroHabilitado?"ON":"OFF",(long)PWM_GIRO,(long)PWM_INTERIOR_GIRO,giros,girosCentro,girosOpuesto,girosBusqueda,girosLimite,girosColor);
  Serial.printf("DIAG=%s muestras_sin_linea=%u umbral=%u\n", diagnosticoIR?"ON":"OFF", (unsigned)muestrasSinLineaDiag, (unsigned)MUESTRAS_DIAG_IR);
  Serial.print("IR_HIST (mascara:S1..S5, ciclos): ");
  for (int m=0;m<32;++m) if (mascarasIR[m]) Serial.printf("%d%d%d%d%d:%lu ",!(m&1),!(m&2),!(m&4),!(m&8),!(m&16),mascarasIR[m]);
  Serial.println();
  Serial.printf("ESTADO=%s motivo=%u ciclos=%lu dtMedio=%.3f ms dtMax=%lu ms dt>5=%lu perdidas=%lu recuperadas=%lu busquedas=%lu\n",
    NOMBRES_ESTADO[estado], (unsigned)motivoParo, ciclos, ciclos>1 ? (double)sumaDt/(ciclos-1):0.0, dtMax, dtLargos, perdidas, recuperadas, busquedas);
}
/** START local: inicia una cuenta regresiva de "segundos" antes de arrancar. */
void pedirInicio(unsigned long segundos) {
  if (estado != DETENIDO || prearranque || frenoPendiente) { Serial.println("START rechazado: espere detenido."); return; }
  modoLinea = false; modoRGB = false; prearranque = true; inicioCuenta = millis(); duracionCuenta = segundos*1000UL;
  Serial.printf("Inicio en %lu s. STOP o BOOT para cancelar.\n", segundos);
}
/** Detiene la marcha y cancela la cuenta regresiva o la impresión continua. */
void pararLocal() {
  prearranque = false; modoLinea = false; modoRGB = false; detenerMarcha();
}
/**
 * Comandos seriales de sintonización: PWM, BUSPWM, PULSO, KP, KD, ALFA, RED y PD RESET.
 * Valida el rango de cada valor y solo acepta cambios con el carro detenido.
 */
// Devuelve true si el comando corresponde a la sintonizacion (incluso si es invalido).
bool atenderAjustePD(const char *cmd) {
  const bool reset = !strcmp(cmd,"PD RESET");
  const bool pwm = !strncmp(cmd,"PWM ",4), bus = !strncmp(cmd,"BUSPWM ",7);
  const bool pulso = !strncmp(cmd,"PULSO ",6);
  const bool kp = !strncmp(cmd,"KP ",3), kd = !strncmp(cmd,"KD ",3);
  const bool alfa = !strncmp(cmd,"ALFA ",5), red = !strncmp(cmd,"RED ",4);
  if (!(reset || pwm || bus || pulso || kp || kd || alfa || red)) return false;
  if (estado!=DETENIDO || prearranque || frenoPendiente) {
    Serial.println("Primero STOP y espere el freno."); return true;
  }
  if (reset) {
    PWM_BASE=PWM_BASE_ORIGINAL; KP=0.6*PWM_BASE_ORIGINAL; KD=2.0*PWM_BASE_ORIGINAL;
    ALFA_FILTRO=0.2; REDUCCION_EN_CURVA=0.3;
    PWM_BUSQUEDA=(int32_t)(0.75*PWM_BASE_ORIGINAL); PULSO_MS=80; TIEMPO_TOLERANCIA_MS=100;
    Serial.println("PD RESET: valores originales restaurados.");
  } else {
    const char *p = strchr(cmd,' ')+1; char *fin;
    if (pwm || bus || pulso) {
      long v=strtol(p,&fin,10);
      long minimo=pulso?30:180, maximo=pulso?100:PWM_LIMITE_MOTOR;
      if (fin==p || *fin || v<minimo || v>maximo) {
        Serial.printf("Rango entero: %ld..%ld\n",minimo,maximo); return true;
      }
      if (pwm) PWM_BASE=(int32_t)v;
      else if (bus) PWM_BUSQUEDA=(int32_t)v;
      else PULSO_MS=(unsigned long)v;
    } else {
      float v=strtof(p,&fin);
      float minimo=alfa?0.05f:0.0f;
      float maximo=kp?600.0f:kd?1600.0f:alfa?1.0f:0.8f;
      if (fin==p || *fin || !std::isfinite(v) || v<minimo || v>maximo) {
        Serial.printf("Rango decimal: %.2f..%.2f (use punto)\n",minimo,maximo); return true;
      }
      if (kp) KP=v; else if (kd) KD=v; else if (alfa) ALFA_FILTRO=v; else REDUCCION_EN_CURVA=v;
    }
  }
  reiniciarFiltro=true;
  Serial.printf("PWM=%ld KP=%.1f KD=%.1f ALFA=%.2f RED=%.2f BUSPWM=%ld PULSO=%lu TOL=%lu\n",
    (long)PWM_BASE,KP,KD,ALFA_FILTRO,REDUCCION_EN_CURVA,(long)PWM_BUSQUEDA,PULSO_MS,TIEMPO_TOLERANCIA_MS);
  return true;
}

/**
 * Intérprete de los comandos del Monitor Serie (ver HELP al final). Solo se usa si
 * COMANDOS_SERIAL = true (pruebas de banco). Todos los ajustes exigen el carro
 * detenido y el freno completado.
 */
void atenderComandoLocal(const char *cmd) {
  if (!strcmp(cmd,"YINFO")) {imprimirY();return;}
  if (!strcmp(cmd,"Y ON") || !strcmp(cmd,"Y OFF") || !strncmp(cmd,"RUTA ",5) || !strncmp(cmd,"YPWM ",5) || !strncmp(cmd,"YINTERIOR ",10) || !strncmp(cmd,"YTIEMPO ",8)) {
    if(estado!=DETENIDO || prearranque || frenoPendiente) {Serial.println("ERROR: configuracion solo con STOP y freno completo.");return;}
    if(!strcmp(cmd,"Y ON") || !strcmp(cmd,"Y OFF")) yHabilitada=!strcmp(cmd,"Y ON");
    else if(!strncmp(cmd,"RUTA ",5)) {
      if(!strcmp(cmd+5,"IZQUIERDA")) yLado=-1;
      else if(!strcmp(cmd+5,"DERECHA")) yLado=1;
      else {Serial.println("Use RUTA IZQUIERDA|DERECHA");return;}
    } else {
      bool pwm=!strncmp(cmd,"YPWM ",5), interior=!strncmp(cmd,"YINTERIOR ",10);
      const char *arg=cmd+(pwm?5:interior?10:8);char *fin;long v=strtol(arg,&fin,10);
      if(fin==arg || *fin || (pwm && (v<180 || v>400 || v<yInterior)) || (interior && (v<0 || v>yPWM)) || (!pwm && !interior && (v<500 || v>1800))) {
        Serial.println("Use YPWM 180..400, YINTERIOR 0..YPWM, YTIEMPO 500..1800");return;
      }
      if(pwm)yPWM=(int32_t)v;else if(interior)yInterior=(int32_t)v;else yLimiteMs=(unsigned long)v;
    }
    imprimirY();return;
  }
  if (!strcmp(cmd,"CONTADORES")) { imprimirContadores();return; }
  if (!strcmp(cmd,"VELRGB ON") || !strcmp(cmd,"VELRGB OFF")) {
    if(estado!=DETENIDO || prearranque || frenoPendiente) {Serial.println("ERROR: configuracion solo con STOP y freno completo.");return;}
    velocidadPorRGB=!strcmp(cmd,"VELRGB ON");
    Serial.printf("VELRGB=%s\n",velocidadPorRGB?"ON":"OFF");return;
  }
  if (!strncmp(cmd,"ACCION ",7) || !strncmp(cmd,"VELOCIDADES ",12)) {
    if(estado!=DETENIDO || prearranque || frenoPendiente) {Serial.println("ERROR: configuracion solo con STOP y freno completo.");return;}
    if(!strncmp(cmd,"ACCION ",7)) {
      char color[12],accion[14],extra; int c=0,a=-1;
      if(sscanf(cmd+7,"%11s %13s %c",color,accion,&extra)!=2) {Serial.println("Use ACCION ROJO|VERDE|AZUL FRENO|RETROCESO|VELOCIDAD|NINGUNA");return;}
      for(int i=1;i<=3;++i) if(!strcmp(color,nombreColorRGB((ColorRGB)i))) c=i;
      for(int i=0;i<=3;++i) if(!strcmp(accion,NOMBRES_ACCION[i])) a=i;
      if(!c || a<0 || (a==ACC_VELOCIDAD && !perfilesVelocidad)) {Serial.println("ACCION invalida; configure VELOCIDADES primero si corresponde.");return;}
      accionesColor[c]=(AccionColor)a;
    } else {
      long baja,alta;char extra;
      if(sscanf(cmd+12,"%ld %ld %c",&baja,&alta,&extra)!=2 || baja<180 || alta<=baja || alta>PWM_LIMITE_MOTOR) {Serial.println("Use VELOCIDADES baja alta (180..548, baja<alta)");return;}
      // Mantener relaciones de las ganancias y PWM de cruce del ajuste actual.
      kpPorPWM=KP/PWM_BASE;kdPorPWM=KD/PWM_BASE;crucePorPWM=(float)PWM_CRUCE/PWM_BASE;
      velocidadBaja=(int32_t)baja;velocidadAlta=(int32_t)alta;perfilesVelocidad=true;
      aplicarPerfilVelocidad(false);
    }
    imprimirContadores();return;
  }
  if (atenderAjustePD(cmd)) {
    if(perfilesVelocidad && estado==DETENIDO && !prearranque && !frenoPendiente) {kpPorPWM=KP/PWM_BASE;kdPorPWM=KD/PWM_BASE;}
    return;
  }
  if (!strcmp(cmd,"DIAG ON") || !strcmp(cmd,"DIAG OFF")) {
    if (estado!=DETENIDO || prearranque || frenoPendiente) { Serial.println("Primero STOP y espere el freno."); return; }
    diagnosticoIR=!strcmp(cmd,"DIAG ON");
    muestrasSinLineaDiag=0;
    Serial.printf("DIAG=%s (primera perdida IR de 3 ciclos)\n", diagnosticoIR?"ON":"OFF");
    return;
  }
  if (!strcmp(cmd,"GIRO ON") || !strcmp(cmd,"GIRO OFF") || !strncmp(cmd,"GIROPWM ",8) || !strncmp(cmd,"GIROINT ",8)) {
    if (estado!=DETENIDO || prearranque || frenoPendiente) { Serial.println("Primero STOP y espere el freno."); return; }
    if (!strcmp(cmd,"GIRO ON") || !strcmp(cmd,"GIRO OFF")) giroHabilitado=!strcmp(cmd,"GIRO ON");
    else {
      bool interior=!strncmp(cmd,"GIROINT ",8); char *fin; long v=strtol(cmd+8,&fin,10);
      if (fin==cmd+8 || *fin || v<(interior?0:180) || v>(interior?PWM_GIRO:PWM_LIMITE_MOTOR) || (!interior && v<PWM_INTERIOR_GIRO)) {
        Serial.println("GIROPWM 180..548; GIROINT 0..GIROPWM; exterior >= interior."); return;
      }
      if (interior) PWM_INTERIOR_GIRO=(int32_t)v; else PWM_GIRO=(int32_t)v;
    }
    Serial.printf("GIRO=%s GIROPWM=%ld GIROINT=%ld\n",giroHabilitado?"ON":"OFF",(long)PWM_GIRO,(long)PWM_INTERIOR_GIRO); return;
  }
  if (!strcmp(cmd,"REC ON") || !strcmp(cmd,"REC OFF")) {
    if (estado!=DETENIDO || prearranque || frenoPendiente) { Serial.println("Primero STOP y espere el freno."); return; }
    verificarRecuperacion=!strcmp(cmd,"REC ON");
    Serial.printf("REC=%s\n",verificarRecuperacion?"ON":"OFF"); return;
  }
  if (!strcmp(cmd,"STOP")) { pararLocal(); return; }
  if (!strcmp(cmd,"START")) { pedirInicio(10); return; }
  if (!strncmp(cmd,"START ",6)) {
    char *fin; long n = strtol(cmd+6,&fin,10);
    if (fin==cmd+6 || *fin || n<1 || n>60) Serial.println("Use START 1..60");
    else pedirInicio((unsigned long)n);
    return;
  }
  if (!strcmp(cmd,"INFO")) { if (estado==DETENIDO && !prearranque) infoLocal(); else Serial.println("INFO disponible detenido."); return; }
  if (!strcmp(cmd,"RGB ON") || !strcmp(cmd,"RGB OFF")) {
    if (estado!=DETENIDO || prearranque || frenoPendiente) { Serial.println("Primero STOP y espere el freno."); return; }
    modoRGB=false; modoLinea=false;
    bool activar=!strcmp(cmd,"RGB ON");
    if (activar && rgbHabilitado && rgbIniciado) { Serial.println("RGB ON"); return; }
    if (!activar && !rgbHabilitado) { Serial.println("RGB OFF (solo prueba negra)"); return; }
    detachInterrupt(digitalPinToInterrupt(PIN_INT_RGB));
    if (!activar && rgbIniciado && !escribirRGB(REG_ENABLE,0))
      Serial.println("Aviso: no se pudo apagar APDS; lectura e interrupcion locales deshabilitadas.");
    avisoRGB=false; invalidarRGB(); reiniciarAnticipacion();
    rgbHabilitado=activar;
    if (activar) {
      rgbIniciado=iniciarRGB();
      if (!rgbIniciado) { detachInterrupt(digitalPinToInterrupt(PIN_INT_RGB)); Serial.println("ERROR RGB: START bloqueado."); }
      else Serial.println("RGB ON: espere datos validos.");
    } else { rgbIniciado=false; Serial.println("RGB OFF (solo prueba negra)"); }
    return;
  }
  if (!strncmp(cmd,"CRUCEBAL ",9) || !strcmp(cmd,"SALIDACOLOR ON") || !strcmp(cmd,"SALIDACOLOR OFF")) {
    if (estado!=DETENIDO || prearranque || frenoPendiente) { Serial.println("Primero STOP y espere el freno."); return; }
    if (!strncmp(cmd,"CRUCEBAL ",9)) {
      const char *p=cmd+9; char *fin; long v=strtol(p,&fin,10);
      if (fin==p || *fin || v<-80 || v>80) { Serial.println("Use CRUCEBAL -80..80"); return; }
      balanceCruce=(int32_t)v;
    } else salidaCentradaColor=!strcmp(cmd,"SALIDACOLOR ON");
    Serial.printf("CRUCEBAL=%ld SALIDACOLOR=%s\n",(long)balanceCruce,salidaCentradaColor?"ON":"OFF"); return;
  }
  if (!strncmp(cmd,"CRUCEPWM ",9) || !strncmp(cmd,"FINCOLOR ",9)) {
    if (estado!=DETENIDO || prearranque || frenoPendiente) { Serial.println("Primero STOP y espere el freno."); return; }
    bool esPWM=!strncmp(cmd,"CRUCEPWM ",9);
    const char *p=cmd+9; char *fin; long v=strtol(p,&fin,10);
    if (fin==p || *fin || v<(esPWM?180:1) || v>(esPWM?PWM_LIMITE_MOTOR:5)) {
      Serial.println("Use CRUCEPWM 180..548 o FINCOLOR 1..5"); return;
    }
    if(esPWM) {PWM_CRUCE=(int32_t)v; if(perfilesVelocidad) crucePorPWM=(float)PWM_CRUCE/PWM_BASE;} else MUESTRAS_FIN_COLOR=(uint8_t)v;
    Serial.printf("PWM_CRUCE=%ld FINCOLOR=%u\n",(long)PWM_CRUCE,(unsigned)MUESTRAS_FIN_COLOR); return;
  }
  if (!strcmp(cmd,"RGBROJO OFF") || !strncmp(cmd,"RGBROJO ",8)) {
    if (estado!=DETENIDO || prearranque || frenoPendiente) { Serial.println("Primero STOP y espere el freno."); return; }
    if (!strcmp(cmd,"RGBROJO OFF")) firmaRoja=false;
    else {
      const char *p=cmd+8; char *fin;
      long u=strtol(p,&fin,10);
      if (fin==p || *fin!=' ') { Serial.println("Use RGBROJO 35..45 3..20 2..15 u OFF"); return; }
      p=fin; long mg=strtol(p,&fin,10);
      if (fin==p || *fin!=' ') { Serial.println("Use RGBROJO 35..45 3..20 2..15 u OFF"); return; }
      p=fin; long mb=strtol(p,&fin,10);
      if (fin==p || *fin || u<35 || u>45 || mg<3 || mg>20 || mb<2 || mb>15) {
        Serial.println("Use RGBROJO 35..45 3..20 2..15 u OFF"); return;
      }
      umbralFirmaRoja=(uint32_t)u; margenRojoVerde=(uint32_t)mg; margenRojoAzul=(uint32_t)mb;
      firmaRoja=true;
    }
    invalidarRGB(); reiniciarAnticipacion();
    Serial.printf("RGBROJO=%s R>=%lu%% R-G>=%lu pp R-B>=%lu pp\n",firmaRoja?"ON":"OFF",
      (unsigned long)umbralFirmaRoja,(unsigned long)margenRojoVerde,(unsigned long)margenRojoAzul);
    return;
  }
  if (!strcmp(cmd,"RGBFIRMA ON") || !strcmp(cmd,"RGBFIRMA OFF")) {
    if (estado!=DETENIDO || prearranque || frenoPendiente) { Serial.println("Primero STOP y espere el freno."); return; }
    firmaVerde=!strcmp(cmd,"RGBFIRMA ON");
    invalidarRGB(); reiniciarAnticipacion();
    Serial.printf("RGBFIRMA=%s\n",firmaVerde?"ON":"OFF"); return;
  }
  if (!strncmp(cmd,"RGBVERDE ",9)) {
    if (estado!=DETENIDO || prearranque || frenoPendiente) { Serial.println("Primero STOP y espere el freno."); return; }
    const char *p=cmd+9; char *fin;
    long umbral=strtol(p,&fin,10);
    if (fin==p || *fin!=' ') { Serial.println("Use RGBVERDE 38..45 1..8 (porcentaje y margen en pp)"); return; }
    p=fin; long margen=strtol(p,&fin,10);
    if (fin==p || *fin || umbral<38 || umbral>45 || margen<1 || margen>8) {
      Serial.println("Use RGBVERDE 38..45 1..8 (porcentaje y margen en pp)"); return;
    }
    PORCENTAJE_VERDE=(uint32_t)umbral; MARGEN_VERDE=(uint32_t)margen;
    invalidarRGB(); reiniciarAnticipacion();
    Serial.printf("RGBVERDE=%lu MARGEN_VERDE=%lu pp\n",(unsigned long)PORCENTAJE_VERDE,(unsigned long)MARGEN_VERDE);
    return;
  }
  if (!strcmp(cmd,"DUMP RGB")) { volcarRGB(); return; }
  if (!strcmp(cmd,"RGB")) { if (!rgbHabilitado) { Serial.println("RGB OFF; use RGB ON."); return; } if (estado==DETENIDO && !prearranque && !frenoPendiente) { modoRGB=true; modoLinea=false; } else Serial.println("Primero STOP."); return; }
  if (!strncmp(cmd,"CRUCE ",6) || !strncmp(cmd,"VENTANA ",8)) {
    if (estado!=DETENIDO || prearranque || frenoPendiente) { Serial.println("Primero STOP y espere el freno."); return; }
    bool esCruce = !strncmp(cmd,"CRUCE ",6);
    const char *p = cmd+(esCruce?6:8); char *fin; long n=strtol(p,&fin,10);
    if (fin==p || *fin || n<(esCruce?100:50) || n>(esCruce?1500:600)) { Serial.println("Use CRUCE 100..1500 o VENTANA 50..600 (ms)"); return; }
    if (esCruce) LIMITE_CRUCE_MS=n; else VENTANA_COLOR_MS=n;
    Serial.printf("VENTANA=%lu CRUCE=%lu ms\n",VENTANA_COLOR_MS,LIMITE_CRUCE_MS); return;
  }
  if (!strcmp(cmd,"LINEA")) { if (estado==DETENIDO && !prearranque && !frenoPendiente) { modoLinea=true; modoRGB=false; } else Serial.println("Primero STOP."); return; }
  if (!strcmp(cmd,"TRACE ON")) { traza=true; return; }
  if (!strcmp(cmd,"TRACE OFF")) { traza=false; return; }
  if (!strcmp(cmd,"DUMP")) { volcarRegistro(false); return; }
  if (!strcmp(cmd,"DUMP PERDIDA")) { volcarRegistro(true); return; }
  if (!strncmp(cmd,"TOL ",4)) {
    if (estado!=DETENIDO || prearranque || frenoPendiente) { Serial.println("Primero STOP y espere el freno."); return; }
    char *fin; long n=strtol(cmd+4,&fin,10);
    if (fin==cmd+4 || *fin || n<50 || n>200) { Serial.println("Use TOL 50..200 (ms)"); return; }
    TIEMPO_TOLERANCIA_MS=(unsigned long)n;
    Serial.printf("TOL=%lu ms\n",TIEMPO_TOLERANCIA_MS); return;
  }
  if (!strcmp(cmd,"MEMORIA ON") || !strcmp(cmd,"MEMORIA OFF")) {
    if (estado!=DETENIDO || prearranque || frenoPendiente) { Serial.println("Primero STOP y espere el freno."); return; }
    conservarMemoria=!strcmp(cmd,"MEMORIA ON");
    Serial.printf("MEMORIA=%s\n",conservarMemoria?"ON":"OFF"); return;
  }
  if (!strcmp(cmd,"HELP")) { Serial.println("START [1..60], STOP, LINEA, RGB, RGB ON/OFF, RGBVERDE 38..45 1..8, RGBFIRMA ON/OFF, RGBROJO 35..45 3..20 2..15 / OFF, DUMP RGB, INFO, CRUCE 100..1500, VENTANA 50..600, CRUCEPWM 180..548, FINCOLOR 1..5, CRUCEBAL -80..80, SALIDACOLOR ON/OFF, ACCION color accion, VELOCIDADES baja alta, VELRGB ON/OFF, CONTADORES, Y ON/OFF, RUTA IZQUIERDA/DERECHA, YPWM 180..400, YINTERIOR 0..YPWM, YTIEMPO 500..1800, YINFO, TRACE ON/OFF, TOL 50..200, MEMORIA ON/OFF, DUMP, DUMP PERDIDA, PWM 180..548, KP 0..600, KD 0..1600, ALFA 0.05..1, RED 0..0.8, BUSPWM 180..548, PULSO 30..100, PD RESET (valores V2), REC ON/OFF, GIRO ON/OFF, GIROPWM 180..548, GIROINT 0..GIROPWM, DIAG ON/OFF, HELP. BOOT: inicio 3 s / paro."); return; }
  Serial.println("Comando desconocido. HELP");
}
/**
 * Atiende el botón BOOT (antirrebote de 30 ms: presionarlo siempre detiene) y, si
 * COMANDOS_SERIAL está activo, lee hasta 24 caracteres del Serial por vuelta. También
 * maneja la cuenta regresiva de START y la impresión continua de LINEA y RGB.
 */
void revisarInterfazLocal() {
  unsigned long ahora=millis();
  int b=digitalRead(PIN_BOOT);
  if (b!=bootCrudo) { bootCrudo=b; cambioBoot=ahora; }
  if (b!=bootEstable && ahora-cambioBoot>=30) {
    bootEstable=b;
    if (b==LOW) {
      if (estado!=DETENIDO || prearranque) pararLocal();      // BOOT siempre detiene
      else if (COMANDOS_SERIAL) pedirInicio(3);              // el inicio normal viene de la interfaz
    }
  }
  // Limitar los caracteres procesados por vuelta para no monopolizar el loop.
  for (int i=0;i<24 && COMANDOS_SERIAL && Serial.available();++i) {
    int c=Serial.read(); if (c<0) break;
    if (c=='\r') continue;
    if (c=='\n') {
      if (!desborde && longitudEntrada) { entrada[longitudEntrada]=0; atenderComandoLocal(entrada); }
      longitudEntrada=0; desborde=false;
    } else if (!desborde) {
      if (longitudEntrada+1<sizeof(entrada)) entrada[longitudEntrada++]=(char)c;
      else desborde=true;
    }
  }
  ahora=millis();
  if (prearranque && ahora-inicioCuenta>=duracionCuenta) {
    prearranque=false;
    if (iniciarMarcha()==RES_OK) { marchaPorI2C=false; limpiarEstadisticas(); }
    else Serial.println("INICIO rechazado: verifique linea negra y RGB.");
  }
  if (modoRGB && estado==DETENIDO && ahora-ultimaLinea>=200) { ultimaLinea=ahora; imprimirRGB(); }
  if (modoLinea && estado==DETENIDO && ahora-ultimaLinea>=200) {
    ultimaLinea=ahora; int n=leerSensores();
    Serial.printf("S=%d%d%d%d%d N=%d STBY=0\n",lecturas[0],lecturas[1],lecturas[2],lecturas[3],lecturas[4],n);
  }
}


// ==========================================================================
// 8. COMUNICACIÓN I2C CON LA RASPBERRY PI
// ==========================================================================
/**
 * Activa los dos perfiles de velocidad (baja y alta) a partir del ajuste actual,
 * guardando KP, KD y PWM_CRUCE como proporciones de PWM_BASE, y deja la baja.
 * En setup() se llama con 360 y 480.
 */
// Igual al comando serial VELOCIDADES: conserva las relaciones KP, KD y PWM de cruce.
void configurarVelocidades(int32_t baja, int32_t alta) {
  kpPorPWM=KP/PWM_BASE; kdPorPWM=KD/PWM_BASE; crucePorPWM=(float)PWM_CRUCE/PWM_BASE;
  velocidadBaja=baja; velocidadAlta=alta; perfilesVelocidad=true;
  aplicarPerfilVelocidad(false);
}

/** La configuración solo se acepta con el carro detenido, sin cuenta regresiva y con el freno completado. */
bool configuracionPermitida() {
  return estado==DETENIDO && !prearranque && !frenoPendiente;
}

/**
 * Callback de Wire cuando la Pi escribe (contexto de la tarea I2C, no del loop).
 * Copia hasta 6 bytes en bufferComando y levanta hayComandoNuevo. Guarda la cantidad
 * real recibida para descartar después los comandos de largo incorrecto.
 * @param cantidad bytes recibidos (0 en un sondeo vacío, como i2cdetect)
 */
void alRecibirComando(int cantidad) {
  if (cantidad < 1) return;                // escritura vacia (i2cdetect): ignorar
  uint8_t i = 0;
  while (Wire.available()) {
    uint8_t byteLeido = Wire.read();
    if (i < LONGITUD_COMANDO) bufferComando[i] = byteLeido;
    i++;
  }
  longitudComando = i;
  hayComandoNuevo = true;
}

// CRC-8 (polinomio 0x07, valor inicial 0x00) - igual que SMBus
/** CRC-8 SMBus (polinomio x^8+x^2+x+1 = 0x07, inicial 0). "123456789" -> 0xF4. */
uint8_t calcularCrc8(const uint8_t *datos, uint8_t longitud) {
  uint8_t crc = 0x00;
  for (uint8_t i = 0; i < longitud; i++) {
    crc ^= datos[i];
    for (uint8_t bit = 0; bit < 8; bit++) crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x07) : (uint8_t)(crc << 1);
  }
  return crc;
}

/**
 * Traduce el estado interno al código de estado del protocolo (0..6). TOLERANCIA y
 * GIRO se informan como SIGUIENDO; en CRUZANDO_COLOR se distingue si está frenando
 * o retrocediendo.
 */
uint8_t estadoParaInforme() {
  if (estado == DETENIDO) return INFORME_DETENIDO;
  if (estado == BUSCANDO) return INFORME_BUSCANDO;
  if (estado == BIFURCACION) return INFORME_BIFURCACION;
  if (estado == CRUZANDO_COLOR) {
    if (faseAccion == FA_FRENO) return INFORME_FRENANDO;
    if (faseAccion != FA_NINGUNA) return INFORME_RETROCEDIENDO;
    return INFORME_CRUZANDO_COLOR;
  }
  return INFORME_SIGUIENDO;                // SIGUIENDO, TOLERANCIA o GIRO
}

/** Escribe un entero de 16 bits en dos bytes, primero el byte bajo. */
void escribirU16(uint8_t *destino, uint16_t valor) {   // little-endian
  destino[0] = valor & 0xFF;
  destino[1] = valor >> 8;
}
/**
 * Datos de LEER_ESTADO (10 bytes):
 *   D0 estado (INFORME_*)        D1 banderas (bit0 velocidad alta, bit1 ruta derecha)
 *   D2 último color cruzado      D3 motivo del último paro
 *   D4-D5 segmentos rojos        D6-D7 verdes        D8-D9 azules (16 bits, little-endian)
 */

// LEER_ESTADO: estado, banderas, ultimo color, motivo y contadores rojo/verde/azul
void llenarEstado(uint8_t *datos) {
  datos[0] = estadoParaInforme();
  datos[1] = (velocidadRapida ? BANDERA_VELOCIDAD_ALTA : 0) | (yLado > 0 ? BANDERA_RUTA_DERECHA : 0);
  datos[2] = (uint8_t)ultimoColorCruzado;
  datos[3] = motivoParo;
  escribirU16(&datos[4], (uint16_t)segmentosColor[COLOR_ROJO]);
  escribirU16(&datos[6], (uint16_t)segmentosColor[COLOR_VERDE]);
  escribirU16(&datos[8], (uint16_t)segmentosColor[COLOR_AZUL]);
}

/** Satura un contador a 255 para enviarlo en un byte. */
uint8_t hasta255(unsigned long valor) { return valor > 255 ? 255 : (uint8_t)valor; }
/**
 * Datos de LEER_CONFIG (10 bytes):
 *   D0-D2 acción de rojo, verde y azul (0 Ninguna, 1 Frenar, 2 Retroceso, 3 Velocidad)
 *   D3 ruta (0 izquierda, 1 derecha)     D4 sensor de color con datos válidos
 *   D5-D7 acciones ignoradas por el bloqueo de 15 s     D8 bloqueo en segundos (15)
 */

// LEER_CONFIG: acciones de rojo/verde/azul, ruta, sensor de color y acciones ignoradas por los 15 s
void llenarConfig(uint8_t *datos) {
  datos[0] = (uint8_t)accionesColor[COLOR_ROJO];
  datos[1] = (uint8_t)accionesColor[COLOR_VERDE];
  datos[2] = (uint8_t)accionesColor[COLOR_AZUL];
  datos[3] = yLado > 0 ? 1 : 0;
  datos[4] = (rgbIniciado && rgbValido) ? 1 : 0;
  datos[5] = hasta255(accionesIgnoradas[COLOR_ROJO]);
  datos[6] = hasta255(accionesIgnoradas[COLOR_VERDE]);
  datos[7] = hasta255(accionesIgnoradas[COLOR_AZUL]);
  datos[8] = (uint8_t)(BLOQUEO_MISMO_COLOR_MS / 1000);
}

/**
 * CONFIG_ACCIONES: asigna la acción de cada color.
 * @return RES_ERR_EN_MOVIMIENTO si el carro no está detenido; RES_ERR_PARAMETRO si un valor > 3
 */
uint8_t configurarAcciones(uint8_t rojo, uint8_t verde, uint8_t azul) {
  if (!configuracionPermitida()) return RES_ERR_EN_MOVIMIENTO;
  if (rojo > ACC_VELOCIDAD || verde > ACC_VELOCIDAD || azul > ACC_VELOCIDAD) return RES_ERR_PARAMETRO;
  accionesColor[COLOR_ROJO] = (AccionColor)rojo;
  accionesColor[COLOR_VERDE] = (AccionColor)verde;
  accionesColor[COLOR_AZUL] = (AccionColor)azul;
  return RES_OK;
}

/** CONFIG_BIFURCACION: 0 = izquierda, 1 = derecha. Solo con el carro detenido. */
uint8_t configurarRuta(uint8_t derecha) {
  if (!configuracionPermitida()) return RES_ERR_EN_MOVIMIENTO;
  if (derecha > 1) return RES_ERR_PARAMETRO;
  yLado = derecha ? 1 : -1;
  return RES_OK;
}

/** REINICIAR_CONTADORES: pone en cero los segmentos y las acciones ignoradas. Solo detenido. */
uint8_t reiniciarContadores() {
  if (!configuracionPermitida()) return RES_ERR_EN_MOVIMIENTO;
  memset(segmentosColor, 0, sizeof(segmentosColor));
  memset(accionesIgnoradas, 0, sizeof(accionesIgnoradas));
  ultimoColorCruzado = COLOR_NINGUNO;
  return RES_OK;
}

/**
 * Procesa el último comando de la Pi (se llama desde loop()):
 *  1. Copia el búfer y baja la bandera; descarta los comandos que no tienen 6 bytes.
 *  2. Verifica el CRC; si falla, responde RES_ERR_CRC y no actualiza el watchdog.
 *  3. Ejecuta el comando y llena los 10 bytes de datos.
 *  4. Arma la respuesta de 14 bytes con su CRC y la deja lista con Wire.slaveWrite,
 *     para que la Pi la lea en su siguiente lectura (10 ms después).
 */
void procesarComando() {
  uint8_t comando[LONGITUD_COMANDO];
  for (uint8_t i = 0; i < LONGITUD_COMANDO; i++) comando[i] = bufferComando[i];
  uint8_t longitud = longitudComando;
  hayComandoNuevo = false;
  if (longitud != LONGITUD_COMANDO) return;        // largo incorrecto: se ignora

  uint8_t cmd = comando[0], seq = comando[1];
  uint8_t resultado = RES_OK;
  uint8_t datos[LONGITUD_DATOS] = {0};

  if (calcularCrc8(comando, LONGITUD_COMANDO - 1) != comando[LONGITUD_COMANDO - 1]) {
    resultado = RES_ERR_CRC;
  } else {
    ultimoComandoMs = millis();                    // comando valido: la Pi sigue conectada
    switch (cmd) {
      case CMD_PING:
        datos[0] = VERSION_PROTOCOLO; datos[1] = VERSION_FIRMWARE; break;
      case CMD_LEER_ESTADO:
        llenarEstado(datos); break;
      case CMD_LEER_CONFIG:
        llenarConfig(datos); break;
      case CMD_INICIAR:
        if (estado == DETENIDO && prearranque) prearranque = false;
        if (estado == DETENIDO) {
          resultado = iniciarMarcha();
          if (resultado == RES_OK) { marchaPorI2C = true; limpiarEstadisticas(); }
        }
        llenarEstado(datos); break;
      case CMD_DETENER:
        pararLocal(); llenarEstado(datos); break;
      case CMD_CONFIG_ACCIONES:
        resultado = configurarAcciones(comando[2], comando[3], comando[4]); llenarConfig(datos); break;
      case CMD_CONFIG_BIFURCACION:
        resultado = configurarRuta(comando[2]); llenarConfig(datos); break;
      case CMD_REINICIAR_CONTADORES:
        resultado = reiniciarContadores(); llenarEstado(datos); break;
      default:
        resultado = RES_ERR_COMANDO;
    }
  }

  uint8_t respuesta[LONGITUD_RESPUESTA];
  respuesta[0] = cmd; respuesta[1] = resultado; respuesta[2] = seq;
  for (uint8_t i = 0; i < LONGITUD_DATOS; i++) respuesta[3 + i] = datos[i];
  respuesta[LONGITUD_RESPUESTA - 1] = calcularCrc8(respuesta, LONGITUD_RESPUESTA - 1);
  Wire.slaveWrite(respuesta, LONGITUD_RESPUESTA);
}

/** Watchdog de comunicación: detiene el carro si la Pi deja de enviar comandos 1 s. */
// Si la Pi deja de enviar comandos mientras el carro se mueve, se detiene
void revisarWatchdog() {
  if (marchaPorI2C && estado != DETENIDO && millis() - ultimoComandoMs > TIEMPO_WATCHDOG_MS) {
    detenerPorSeguridad("sin comunicacion con la Raspberry Pi", MOTIVO_SIN_COMUNICACION);
  }
}


// ==========================================================================
// 9. SETUP Y LOOP
// ==========================================================================
/** Error fatal de configuración: lo imprime y se queda detenido para siempre. */
void detenerConError(const char *mensaje) {
  Serial.println(mensaje);
  while (true) {
    delay(1000);
  }
}

/**
 * Configuración inicial:
 *  - Pines del driver (STBY en LOW: driver apagado), LED y sensores de línea.
 *  - PWM a 20 kHz y 10 bits en los dos canales.
 *  - Verifica que el límite de PWM no supere el tope de seguridad.
 *  - Inicia el APDS-9960 con su interrupción (si falla, INICIO queda bloqueado).
 *  - Activa los perfiles de velocidad 360/480.
 *  - Prueba el CRC-8 con el vector estándar y arranca el esclavo I2C en 0x42. Si el
 *    bus está en 0 (Pi apagada o mal conectada), reintenta cada segundo.
 */
void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println();
  Serial.println("=== LF6 V12 - acciones RGB y bifurcacion Y, sin Raspberry ===");

  pinMode(PIN_AIN1, OUTPUT);
  pinMode(PIN_AIN2, OUTPUT);
  pinMode(PIN_BIN1, OUTPUT);
  pinMode(PIN_BIN2, OUTPUT);
  pinMode(PIN_STBY, OUTPUT);
  digitalWrite(PIN_STBY, LOW);
  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_LED, LOW);
  for (int i = 0; i < NUM_SENSORES; i++) pinMode(PINES_SENSORES[i], INPUT);

  if (!ledcAttach(PIN_PWMA, FRECUENCIA_PWM, RESOLUCION_PWM) ||
      !ledcAttach(PIN_PWMB, FRECUENCIA_PWM, RESOLUCION_PWM)) {
    detenerConError("ERROR: no se pudo configurar el PWM.");
  }
  soltar();

  pinMode(PIN_BOOT, INPUT_PULLUP);
  bootCrudo=bootEstable=digitalRead(PIN_BOOT); cambioBoot=millis();

  Serial.print("PWM_BASE = ");
  Serial.println(PWM_BASE);
  if (PWM_LIMITE_MOTOR > PWM_TOPE_SEGURIDAD) {
    detenerConError("ERROR: PWM_BASE supera el tope de seguridad. Revise VOLTAJE_MOTOR.");
  }


  rgbIniciado = iniciarRGB();
  if (!rgbIniciado) Serial.println("ERROR RGB: revise conexion; START bloqueado.");

  // V13: dos velocidades listas para la accion VELOCIDAD (antes: comando VELOCIDADES 360 480)
  configurarVelocidades(velocidadBaja, velocidadAlta);

  const uint8_t vectorPrueba[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
  if (calcularCrc8(vectorPrueba, 9) != 0xF4) detenerConError("ERROR: CRC-8 mal implementado.");
  Wire.onReceive(alRecibirComando);
  while (!Wire.begin(DIRECCION_ESCLAVO, PIN_SDA_A, PIN_SCL_A, FRECUENCIA_I2C)) {
    Serial.println("Bus A sin reposo (SDA/SCL en 0). Pi encendida y conectada? Reintento en 1 s...");
    delay(1000);
  }
  Serial.println("Esclavo listo en 0x42. Esperando INICIO desde la interfaz.");
}

/**
 * Lazo principal. En cada vuelta, sin esperar:
 *  - Atiende el comando I2C pendiente, el watchdog, el freno, el botón BOOT y el sensor
 *    de color, y actualiza el LED.
 * Con el carro en marcha, cada PERIODO_CONTROL_MS (5 ms) ejecuta un ciclo de control
 * con este orden de prioridad:
 *  1. Lectura de los sensores IR y estadísticas.
 *  2. Diagnóstico IR (si está activo).
 *  3. Vencimiento de la anticipación de color y cambio de velocidad por RGB.
 *  4. Inicio del cruce de color (los IR pierden la línea con un color confirmado).
 *  5. Cruce de color en curso: acción, límites y detección del fin del segmento.
 *  6. Bifurcación en Y.
 *  7. Giro asistido.
 *  8. Verificación de recuperación durante la búsqueda.
 *  9. Lógica base: tolerancia/búsqueda sin línea, paro por todo negro o control PD.
 * 10. Aplicar motores, registrar el ciclo y trazar.
 */
void loop() {
  if (hayComandoNuevo) procesarComando();   // primero: la Pi espera la respuesta
  revisarWatchdog();
  completarFreno();
  revisarInterfazLocal();
  if (rgbHabilitado) {
    uint32_t tRGB=micros();
    actualizarRGB();
    uint32_t durRGB=(uint32_t)(micros()-tRGB);
    if (estado!=DETENIDO && durRGB>maxTiempoRGBus) maxTiempoRGBus=durRGB;
  }
  actualizarLed();

  if (estado == DETENIDO) return;

  // ---- Ciclo de control cada 5 ms (solo en marcha) ----
  unsigned long ahora = millis();
  if (ahora - ultimoInstanteControlMs < PERIODO_CONTROL_MS) return;
  ultimoInstanteControlMs = ahora;
  if (hayCicloPrevio) {
    unsigned long dt=ahora-ultimoCicloMedido;
    sumaDt+=dt; if (dt>dtMax) dtMax=dt; if (dt>PERIODO_CONTROL_MS) ++dtLargos;
  }
  ultimoCicloMedido=ahora; hayCicloPrevio=true; ++ciclos;
  uint32_t us=micros();
  intervaloUs=previoUsValido?(uint32_t)(us-previoUs):0;
  previoUs=us; previoUsValido=true;
  if (intervaloUs>maxDtRealUs) maxDtRealUs=intervaloUs;
  bool inicioBusquedaEsteCiclo=false;

  // 1. Sensores IR: máscara de 5 bits (bit i = sensor i en negro) para estadísticas.
  int numNegros = leerSensores();
  uint8_t mascaraActual=0;
  for (int i=0;i<NUM_SENSORES;++i) if (lecturas[i]==LOW) mascaraActual|=(1U<<i);
  ++mascarasIR[mascaraActual];
  if (numNegros>0 && numNegros<NUM_SENSORES) {
    ultimaMascaraUtil=mascaraActual; ultimoIRUtilMs=ahora;
  }
  // Medir si reaparece una perdida inmediatamente despues de declarar cruce completo.
  if (observarFinColor) {
    if (ahora-ultimoFinColor>VIGILANCIA_FIN_COLOR_MS) observarFinColor=false;
    else if (numNegros==0) { ++recaidasColor; observarFinColor=false; }
  }

  // Diagnostico: detener antes del barrido y conservar la evidencia original.
  // Solo disponible con RGB, GIRO y REC desactivados (ver iniciarMarcha).
  if (diagnosticoIR) {
    if (numNegros == 0) {
      if (muestrasSinLineaDiag < MUESTRAS_DIAG_IR) ++muestrasSinLineaDiag;
      if (muestrasSinLineaDiag >= MUESTRAS_DIAG_IR) {
        if (estado == SIGUIENDO) ++perdidas;
        comandoIzq = comandoDer = 0;
        detenerPorSeguridad("DIAG: primera perdida IR sostenida", MOTIVO_DIAG_IR);
        registrarCiclo(ahora,numNegros);
        congelarPerdida();
        return;
      }
    } else muestrasSinLineaDiag = 0;
  }
  if (numNegros != NUM_SENSORES) todoNegroActivo = false;

  // 3. Si el color confirmado no se cruzó dentro de VENTANA_COLOR_MS, se descarta.
  if (colorPendiente != COLOR_NINGUNO && ahora - inicioAnticipacion > VENTANA_COLOR_MS) {
    ++anticipacionesExpiradas;
    colorPendiente = COLOR_NINGUNO;
    velocidadPendienteEjecutada=false;
  }
  atenderVelocidadRGB();

  // 4. Empieza el cruce: los IR ya no ven negro y hay un color confirmado y válido.
  // Cruce tiene prioridad sobre GIRO. Nunca entrar desde un barrido.
  if (numNegros == 0 && (estado == SIGUIENDO || estado == TOLERANCIA || estado == GIRO) &&
      colorPendiente != COLOR_NINGUNO && rgbValido) {
    if (estado == SIGUIENDO || (estado==GIRO && !giroSinLinea)) ++perdidas;
    if (estado==GIRO) { ++girosColor; giroSinLinea=false; giroEnPausa=true; finGiroMs=ahora; }
    estado = CRUZANDO_COLOR; inicioCruce = ahora; ++cruces;
    colorCruce = colorPendiente; colorPendiente = COLOR_NINGUNO;
    muestrasFinColor=0; ultimoColorCruzado=colorCruce;
    irUtilCruce=irCentroCruce=irLateralCruce=0; primeraIRCruce=-1;
    resultadoCruce="EN_CURSO"; mascaraEntradaCruce=ultimaMascaraUtil;
    edadIREntrada=ultimaMascaraUtil?ahora-ultimoIRUtilMs:0; mascaraSalidaCruce=0;
    ultimaLatenciaColor=ahora-inicioAnticipacion;
    ultimaDuracionColor=0; ultimoCruceCompleto=false;
    if (traza) Serial.printf("CRUCE %s inicio\n", nombreColorRGB(colorCruce));
    iniciarAccionColor(ahora);
    if(estado==DETENIDO) {registrarCiclo(ahora,numNegros);congelarPerdida();return;}
  }
  // 5. Cruce en curso (y acción, si la hay).
  if (estado == CRUZANDO_COLOR) {
    if(atenderAccionColor(ahora,numNegros)) {registrarCiclo(ahora,numNegros); if(estado==DETENIDO) congelarPerdida(); return;}
    // Mantener tambien la proteccion original de todo negro.
    if (numNegros == NUM_SENSORES) {
      if (!todoNegroActivo) { todoNegroActivo = true; inicioTodoNegroMs = ahora; }
      else if (ahora - inicioTodoNegroMs > TIEMPO_TODO_NEGRO_MS) {
        resultadoCruce="TODO_NEGRO";
        detenerPorSeguridad("todos los sensores en negro durante cruce", MOTIVO_TODO_NEGRO);
        registrarCiclo(ahora,numNegros); congelarPerdida(); return;
      }
    }
    // Solo recuperacion de una linea util (no 00000). Limite tambien ante todo negro.
    if (!rgbValido || ahora - inicioCruce >= LIMITE_CRUCE_MS) {
      resultadoCruce=!rgbValido?"RGB_INVALIDO":"TIEMPO";
      detenerPorSeguridad("cruce de color agotado o RGB sin datos", MOTIVO_CRUCE_COLOR);
      registrarCiclo(ahora,numNegros); congelarPerdida(); return;
    }
    // Exigir lecturas IR utiles consecutivas, sin cambiar las protecciones de arriba.
    bool irUtil=numNegros>0 && numNegros<NUM_SENSORES;
    bool irCentro=irUtil && lecturas[2]==LOW && fabs(errorIRColor(numNegros))<=0.5f;
    if (irUtil) {
      ++irUtilCruce; if (irCentro) ++irCentroCruce; else ++irLateralCruce;
      if (primeraIRCruce<0) primeraIRCruce=(long)(ahora-inicioCruce);
      mascaraSalidaCruce=mascaraActual;
    }
    if (irUtil && (!salidaCentradaColor || irCentro)) {
      if(muestrasFinColor<MUESTRAS_FIN_COLOR) ++muestrasFinColor;
    } else {
      if(muestrasFinColor>0) ++rechazosFinColor;
      muestrasFinColor=0;
    }
    if (muestrasFinColor>=MUESTRAS_FIN_COLOR) {
      ++crucesCompletos; colorCruce = COLOR_NINGUNO; resultadoCruce="COMPLETO";
      ultimaDuracionColor=ahora-inicioCruce; ultimoCruceCompleto=true;
      ultimoFinColor=ahora; observarFinColor=true; muestrasFinColor=0;
      if (traza) Serial.println("CRUCE FIN: linea recuperada");
      // El bloque original de linea valida recupera SIGUIENDO y reinicia el filtro.
    } else {
      ordenCruceColor(numNegros);
      aplicarMotores(); registrarCiclo(ahora,numNegros);
      if (traza && ahora-ultimoInstanteImpresionMs >= PERIODO_IMPRESION_MS) {
        ultimoInstanteImpresionMs=ahora; imprimirEstado(numNegros);
      }
      return;
    }
  }

  // 6-8. Maniobras especiales: Y, giro asistido y verificación de recuperación.
  if (atenderBifurcacion(ahora,numNegros)) {
    if(estado!=DETENIDO) aplicarMotores();
    registrarCiclo(ahora,numNegros);
    if(estado==DETENIDO) congelarPerdida();
    return;
  }
  if (atenderGiro(ahora,numNegros,inicioBusquedaEsteCiclo)) {
    aplicarMotores(); registrarCiclo(ahora,numNegros);
    if (traza && ahora-ultimoInstanteImpresionMs >= PERIODO_IMPRESION_MS) {
      ultimoInstanteImpresionMs=ahora; imprimirEstado(numNegros);
    }
    return;
  }
  if (atenderVerificacion(ahora,numNegros)) {
    comandoIzq = comandoDer = 0;
    if (estado != DETENIDO && MOTORES_HABILITADOS) frenar();
    registrarCiclo(ahora,numNegros);
    return;
  }

  // 9. Lógica base de seguimiento.
  if (numNegros == 0) {
    // --- Sin línea: primero tolerancia, después búsqueda por pulsos ---
    if (estado == SIGUIENDO) {
      ++perdidas;
      estado = TOLERANCIA;
      inicioPerdidaMs = ahora;
    } else if (estado == TOLERANCIA && ahora - inicioPerdidaMs > TIEMPO_TOLERANCIA_MS) {
      ++busquedas;
      colorPendiente = COLOR_NINGUNO;
      iniciarBusqueda(ahora);
      inicioBusquedaEsteCiclo=true;
    }
    if (estado == BUSCANDO && !avanzarBusqueda(ahora)) { registrarCiclo(ahora,numNegros); return; }
    // En TOLERANCIA se mantiene la última orden (comandoIzq y comandoDer no cambian)
  } else {
    // --- Hay línea ---
    if (estado != SIGUIENDO) {
      ++recuperadas;
      if (estado == BUSCANDO && traza) Serial.println("Linea recuperada.");
      estado = SIGUIENDO;
      reiniciarFiltro = true;
    }

    if (numNegros == NUM_SENSORES) {
      // Todo negro: cruce, marca o carro levantado. Se mantiene la última orden.
      if (!todoNegroActivo) {
        todoNegroActivo = true;
        inicioTodoNegroMs = ahora;
      } else if (ahora - inicioTodoNegroMs > TIEMPO_TODO_NEGRO_MS) {
        detenerPorSeguridad("todos los sensores en negro (carro levantado?)", MOTIVO_TODO_NEGRO);
        registrarCiclo(ahora,numNegros);
        return;
      }
    } else {
      seguirLinea(numNegros);
    }
  }

  // 10. Salida a motores y registro.
  aplicarMotores();
  registrarCiclo(ahora,numNegros);
  if (inicioBusquedaEsteCiclo) congelarPerdida();

  if (traza && ahora - ultimoInstanteImpresionMs >= PERIODO_IMPRESION_MS) {
    ultimoInstanteImpresionMs = ahora;
    imprimirEstado(numNegros);
  }
}
