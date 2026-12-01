#include <Arduino.h>
#include <cstring>
#include <cstdlib>

// LF6 referencia: blob Git fec3e9b05ede7229069528f1dedda17ea5350aa3.
// Solo interfaz local, orden S1/S2 corregido y medicion de periodo.
// LF6 referencia v2: memoria lateral, tolerancia ajustable y registro de eventos.
// Sin I2C, APDS ni cambios en las ecuaciones del controlador.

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
const int PINES_SENSORES[NUM_SENSORES] = {39, 36, 34, 35, 19};

// --- Sentido de los motores (calibrado en la prueba D2) ---
const bool INVERTIR_IZQUIERDA = true;
const bool INVERTIR_DERECHA   = true;

// --- Orientación del sensor ---
const bool S1_A_LA_IZQUIERDA = true;

// --- Interruptor general de los motores ---
const bool MOTORES_HABILITADOS = true;

// --- PWM ---
const uint32_t FRECUENCIA_PWM = 20000;
const uint8_t  RESOLUCION_PWM = 10;
const int32_t  PWM_TOPE = 1023;

// --- Velocidad y límite de voltaje ---
const float VOLTAJE_BATERIA = 8.4;   // batería llena
const float VOLTAJE_MOTOR   = 4.5;   // voltaje nominal de los motores
const int32_t PWM_BASE = (int32_t)(VOLTAJE_MOTOR / VOLTAJE_BATERIA * PWM_TOPE);  // = 548
const int32_t PWM_LIMITE_MOTOR = PWM_BASE;   // ninguna orden puede pasar de 4.5 V
const int32_t PWM_TOPE_SEGURIDAD = 716;      // revisión: PWM_BASE nunca debe pasar del 70 %

// --- Control PD ---
const int   PESOS[NUM_SENSORES] = {-2, -1, 0, 1, 2};
const float KP = 0.6 * PWM_BASE;       // corrección por unidad de error
const float KD = 2.0 * PWM_BASE;       // corrección por cambio del error en un ciclo
const float ALFA_FILTRO = 0.2;         // fracción que avanza el error filtrado en cada ciclo
const float REDUCCION_EN_CURVA = 0.3;  // con error 2, la velocidad base baja 30 %

// --- Pérdida de línea ---
unsigned long TIEMPO_TOLERANCIA_MS = 100;               // pérdida breve: mantiene la última orden
const int32_t PWM_BUSQUEDA = (int32_t)(0.75 * PWM_BASE);       // velocidad de los pulsos de búsqueda
const unsigned long PULSO_MS = 80;                            // duración de cada pulso de giro
const unsigned long PAUSA_MS = 40;                            // frenado entre pulsos
const int NUM_TRAMOS = 4;
const int PULSOS_POR_TRAMO[NUM_TRAMOS] = {3, 6, 9, 12};

// --- Seguridad y tiempos ---
const unsigned long TIEMPO_TODO_NEGRO_MS = 500;
const unsigned long DURACION_FRENO_MS    = 300;    // freno activo antes de apagar el driver
const unsigned long PERIODO_CONTROL_MS   = 5;
const unsigned long PERIODO_IMPRESION_MS = 200;

// Motivo del último paro (byte 3 de LEER_ESTADO y número de parpadeos del LED)
const uint8_t MOTIVO_NINGUNO          = 0;   // detenido por FIN o recién encendido
const uint8_t MOTIVO_BARRIDO          = 1;   // terminó el barrido sin encontrar la línea
const uint8_t MOTIVO_TODO_NEGRO       = 2;   // todos los sensores en negro por más de 0.5 s

// --- Estado general ---
enum Estado { SIGUIENDO, TOLERANCIA, BUSCANDO, DETENIDO };
const char *NOMBRES_ESTADO[] = {"SIG", "TOL", "BUS", "DET"};
Estado estado = DETENIDO;            // al encender espera START o BOOT
uint8_t motivoParo = MOTIVO_NINGUNO;
int ultimoLado = 0;                  // -1 izquierda, 0 sin memoria, +1 derecha
bool conservarMemoria = true;
bool traza = false;                  // evitar impresiones durante marcha por defecto
unsigned long inicioPerdidaMs = 0;
bool todoNegroActivo = false;
unsigned long inicioTodoNegroMs = 0;
unsigned long ultimoInstanteControlMs = 0;
unsigned long ultimoInstanteImpresionMs = 0;
bool frenoPendiente = false;
unsigned long inicioFrenoMs = 0;
int lecturas[NUM_SENSORES];

// --- Control PD ---
float errorFiltrado = 0;
float errorFiltradoAnterior = 0;
bool reiniciarFiltro = true;
int32_t comandoIzq = 0;
int32_t comandoDer = 0;

// --- Búsqueda por pulsos ---
int direccionBusqueda = -1;          // -1 gira a la izquierda, +1 a la derecha
int tramoBusqueda = 0;
int pulsosDados = 0;
bool enPulso = false;
unsigned long inicioFaseMs = 0;

// =============================================================
// Motores
// =============================================================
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

void mover(int32_t izq, int32_t der) {
  moverLado(PIN_PWMA, PIN_AIN1, PIN_AIN2, izq, INVERTIR_IZQUIERDA);
  moverLado(PIN_PWMB, PIN_BIN1, PIN_BIN2, der, INVERTIR_DERECHA);
}

void frenar() {
  digitalWrite(PIN_AIN1, HIGH);
  digitalWrite(PIN_AIN2, HIGH);
  digitalWrite(PIN_BIN1, HIGH);
  digitalWrite(PIN_BIN2, HIGH);
  ledcWrite(PIN_PWMA, 0);
  ledcWrite(PIN_PWMB, 0);
}

void soltar() {
  digitalWrite(PIN_AIN1, LOW);
  digitalWrite(PIN_AIN2, LOW);
  digitalWrite(PIN_BIN1, LOW);
  digitalWrite(PIN_BIN2, LOW);
  ledcWrite(PIN_PWMA, 0);
  ledcWrite(PIN_PWMB, 0);
}

// Frena ya; completarFreno() apaga el driver 300 ms después sin bloquear el programa
void detenerMotores() {
  frenar();
  frenoPendiente = true;
  inicioFrenoMs = millis();
  estado = DETENIDO;
}

void completarFreno() {
  if (frenoPendiente && millis() - inicioFrenoMs >= DURACION_FRENO_MS) {
    soltar();
    digitalWrite(PIN_STBY, LOW);
    frenoPendiente = false;
  }
}

// Paro por seguridad: no vuelve a arrancar solo, solo con INICIO desde la interfaz
void detenerPorSeguridad(const char *motivo, uint8_t codigo) {
  detenerMotores();
  motivoParo = codigo;
  Serial.print("DETENIDO: ");
  Serial.println(motivo);
}

// LED: fijo = esperando INICIO; parpadeos = motivo del paro; apagado = en marcha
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

// =============================================================
// Seguimiento de línea (igual que LF5)
// =============================================================
// Lee los 5 sensores; devuelve cuántos ven negro (LOW)
int leerSensores() {
  int numNegros = 0;
  for (int i = 0; i < NUM_SENSORES; i++) {
    lecturas[i] = digitalRead(PINES_SENSORES[i]);
    if (lecturas[i] == LOW) numNegros++;
  }
  return numNegros;
}

// Más error = menos velocidad base y más freno en la rueda interior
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

void iniciarBusqueda(unsigned long ahora) {
  estado = BUSCANDO;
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

void aplicarMotores() {
  if (!MOTORES_HABILITADOS) return;
  if (estado == BUSCANDO && !enPulso) frenar();     // pausa entre pulsos
  else mover(comandoIzq, comandoDer);
}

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

// =============================================================
// INICIO y FIN (los pide la Pi)
// =============================================================
// Arranca solo si hay línea bajo el sensor; si no, la Pi recibe RES_ERR_SIN_LINEA
bool iniciarMarcha() {
  if (estado != DETENIDO) return true;            // ya estaba en marcha
  int numNegros = leerSensores();
  if (numNegros == 0 || numNegros == NUM_SENSORES) return false;

  frenoPendiente = false;
  soltar();
  comandoIzq = 0;
  comandoDer = 0;
  reiniciarFiltro = true;
  ultimoLado = 0;
  todoNegroActivo = false;
  motivoParo = MOTIVO_NINGUNO;
  estado = SIGUIENDO;
  if (MOTORES_HABILITADOS) digitalWrite(PIN_STBY, HIGH);
  Serial.println("INICIO: en marcha.");
  return true;
}

void detenerMarcha() {
  if (estado != DETENIDO) {
    detenerMotores();
    motivoParo = MOTIVO_NINGUNO;
  } // conservar motivo si ya se detuvo por seguridad
  Serial.println("FIN: detenido.");
}

// --- Interfaz local y diagnostico (no intervienen en las ecuaciones PD) ---
const int PIN_BOOT = 0;
bool prearranque = false, modoLinea = false;
unsigned long inicioCuenta = 0, duracionCuenta = 0, ultimaLinea = 0;
int bootCrudo = HIGH, bootEstable = HIGH;
unsigned long cambioBoot = 0;
char entrada[48]; unsigned int longitudEntrada = 0; bool desborde = false;
unsigned long ciclos = 0, dtMax = 0, dtLargos = 0, ultimoCicloMedido = 0;
unsigned long perdidas = 0, recuperadas = 0, busquedas = 0;
bool hayCicloPrevio = false;
uint64_t sumaDt = 0;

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
  r.modo=(estado==DETENIDO || (estado==BUSCANDO && !enPulso)) ? 1 : 0;
  if (!MOTORES_HABILITADOS) r.modo=2;
  posReg=(posReg+1)%CAP_REG; if (cantReg<CAP_REG) ++cantReg;
}
void congelarPerdida() {
  memcpy(captura,historial,sizeof(historial));
  posCap=posReg; cantCap=cantReg;
}
void volcarRegistro(bool dePerdida) {
  if (estado!=DETENIDO || prearranque || frenoPendiente) {
    Serial.println("DUMP: espere detenido y freno completado."); return;
  }
  modoLinea=false;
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

void limpiarEstadisticas() {
  ciclos = dtMax = dtLargos = ultimoCicloMedido = 0;
  perdidas = recuperadas = busquedas = 0;
  sumaDt = 0; hayCicloPrevio = false;
  posReg=cantReg=posCap=cantCap=0;
  inicioRegistro=millis(); previoUsValido=false; intervaloUs=0;
}
void infoLocal() {
  Serial.printf("TOL=%lu ms MEMORIA=%s TRACE=%s REG=%u CAP=%u\n",TIEMPO_TOLERANCIA_MS,conservarMemoria?"ON":"OFF",traza?"ON":"OFF",(unsigned)cantReg,(unsigned)cantCap);
  Serial.printf("PWM=%ld KP=%.1f KD=%.1f ALFA=%.2f RED=%.2f\n", (long)PWM_BASE, KP, KD, ALFA_FILTRO, REDUCCION_EN_CURVA);
  Serial.printf("ESTADO=%s motivo=%u ciclos=%lu dtMedio=%.3f ms dtMax=%lu ms dt>5=%lu perdidas=%lu recuperadas=%lu busquedas=%lu\n",
    NOMBRES_ESTADO[estado], (unsigned)motivoParo, ciclos, ciclos>1 ? (double)sumaDt/(ciclos-1):0.0, dtMax, dtLargos, perdidas, recuperadas, busquedas);
}
void pedirInicio(unsigned long segundos) {
  if (estado != DETENIDO || prearranque || frenoPendiente) { Serial.println("START rechazado: espere detenido."); return; }
  modoLinea = false; prearranque = true; inicioCuenta = millis(); duracionCuenta = segundos*1000UL;
  Serial.printf("Inicio en %lu s. STOP o BOOT para cancelar.\n", segundos);
}
void pararLocal() {
  prearranque = false; modoLinea = false; detenerMarcha();
}
void atenderComandoLocal(const char *cmd) {
  if (!strcmp(cmd,"STOP")) { pararLocal(); return; }
  if (!strcmp(cmd,"START")) { pedirInicio(10); return; }
  if (!strncmp(cmd,"START ",6)) {
    char *fin; long n = strtol(cmd+6,&fin,10);
    if (fin==cmd+6 || *fin || n<1 || n>60) Serial.println("Use START 1..60");
    else pedirInicio((unsigned long)n);
    return;
  }
  if (!strcmp(cmd,"INFO")) { if (estado==DETENIDO && !prearranque) infoLocal(); else Serial.println("INFO disponible detenido."); return; }
  if (!strcmp(cmd,"LINEA")) { if (estado==DETENIDO && !prearranque && !frenoPendiente) modoLinea=true; else Serial.println("Primero STOP."); return; }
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
  if (!strcmp(cmd,"HELP")) { Serial.println("START [1..60], STOP, LINEA, INFO, TRACE ON/OFF, TOL 50..200, MEMORIA ON/OFF, DUMP, DUMP PERDIDA, HELP. BOOT: inicio 3 s / paro."); return; }
  Serial.println("Comando desconocido. HELP");
}
void revisarInterfazLocal() {
  unsigned long ahora=millis();
  int b=digitalRead(PIN_BOOT);
  if (b!=bootCrudo) { bootCrudo=b; cambioBoot=ahora; }
  if (b!=bootEstable && ahora-cambioBoot>=30) {
    bootEstable=b;
    if (b==LOW) {
      if (estado!=DETENIDO || prearranque) pararLocal();
      else pedirInicio(3);
    }
  }
  // Limitar los caracteres procesados por vuelta para no monopolizar el loop.
  for (int i=0;i<24 && Serial.available();++i) {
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
    if (iniciarMarcha()) limpiarEstadisticas();
    else Serial.println("INICIO rechazado: coloque sensor sobre linea negra.");
  }
  if (modoLinea && estado==DETENIDO && ahora-ultimaLinea>=200) {
    ultimaLinea=ahora; int n=leerSensores();
    Serial.printf("S=%d%d%d%d%d N=%d STBY=0\n",lecturas[0],lecturas[1],lecturas[2],lecturas[3],lecturas[4],n);
  }
}

// =============================================================
// setup() y loop()
// =============================================================
void detenerConError(const char *mensaje) {
  Serial.println(mensaje);
  while (true) {
    delay(1000);
  }
}

void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println();
  Serial.println("=== LF6 REFERENCIA V2 - memoria y registro, sin RGB ni Raspberry ===");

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
  if (PWM_BASE > PWM_TOPE_SEGURIDAD) {
    detenerConError("ERROR: PWM_BASE supera el tope de seguridad. Revise VOLTAJE_MOTOR.");
  }


  Serial.println("HELP para comandos. START 3 o BOOT para iniciar.");
}

void loop() {
  completarFreno();
  revisarInterfazLocal();
  actualizarLed();

  if (estado == DETENIDO) return;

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
  bool inicioBusquedaEsteCiclo=false;

  int numNegros = leerSensores();
  if (numNegros != NUM_SENSORES) todoNegroActivo = false;

  if (numNegros == 0) {
    // --- Sin línea: primero tolerancia, después búsqueda por pulsos ---
    if (estado == SIGUIENDO) {
      ++perdidas;
      estado = TOLERANCIA;
      inicioPerdidaMs = ahora;
    } else if (estado == TOLERANCIA && ahora - inicioPerdidaMs > TIEMPO_TOLERANCIA_MS) {
      ++busquedas;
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

  aplicarMotores();
  registrarCiclo(ahora,numNegros);
  if (inicioBusquedaEsteCiclo) congelarPerdida();

  if (traza && ahora - ultimoInstanteImpresionMs >= PERIODO_IMPRESION_MS) {
    ultimoInstanteImpresionMs = ahora;
    imprimirEstado(numNegros);
  }
}
