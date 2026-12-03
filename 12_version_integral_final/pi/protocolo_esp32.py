"""
Protocolo de comunicacion Raspberry Pi (maestro) <-> ESP32 (esclavo 0x42).
Disenado en el paso 9: comando de 6 bytes -> respuesta de 14 bytes, con CRC-8.
Version para el firmware V13 (acciones de color, bifurcacion y contadores).

Proyecto: ProyectoMicrocontrolador - carro seguidor de linea con deteccion de color
Curso:    MT-7003 Microprocesadores y Microcontroladores, TEC, II Semestre 2026
Equipo:   Arguedas Maroto Christopher Andres, Cascante Chinchilla Ignacio Alberto,
          Miranda Granados Dylan Johel, Rodriguez Lopez Brayan Audiel,
          Rodriguez Mora Bryam Samuel

FORMATO DE LAS TRAMAS
    Comando  (Pi -> ESP32), 6 bytes:   [CMD, SEQ, P0, P1, P2, CRC]
    Respuesta(ESP32 -> Pi), 14 bytes:  [CMD, RES, SEQ, D0 ... D9, CRC]
    CMD  codigo del comando (CMD_*); la respuesta lo repite como eco.
    SEQ  numero de secuencia 0-255; la respuesta lo repite para descartar
         respuestas viejas (por ejemplo, de un comando anterior que fallo).
    P0-P2 parametros del comando (0 si no se usan).
    RES  codigo de resultado (RES_*).
    D0-D9 datos de la respuesta; su significado depende del comando.
    CRC  CRC-8 (polinomio 0x07, inicial 0x00) de todos los bytes anteriores.

SECUENCIA DE UNA TRANSACCION
    1. La Pi escribe los 6 bytes del comando (una transaccion I2C).
    2. Espera 10 ms: el ESP32 procesa el comando en su loop() y deja la
       respuesta precargada con Wire.slaveWrite.
    3. La Pi lee los 14 bytes (otra transaccion) y verifica CRC, eco y SEQ.

DATOS DE CADA RESPUESTA
    LEER_ESTADO, INICIAR, DETENER, REINICIAR_CONTADORES:
        D0 estado   D1 banderas   D2 ultimo color   D3 motivo del paro
        D4-D5 rojo  D6-D7 verde   D8-D9 azul (contadores de 16 bits, little-endian)
    LEER_CONFIG, CONFIG_ACCIONES, CONFIG_BIFURCACION:
        D0-D2 accion de rojo, verde y azul   D3 ruta (0 izq., 1 der.)
        D4 sensor de color con datos         D5-D7 acciones ignoradas por color
        D8 tiempo de bloqueo del mismo color en segundos
    PING:
        D0 version del protocolo   D1 version del firmware

Todas las constantes de este archivo deben coincidir con las del firmware
(Version_final_Interfaz_y_funcionalidades.ino, seccion PROTOCOLO I2C).
"""

import time
from smbus2 import i2c_msg

# ---------- Parametros generales ----------
# Direccion I2C del ESP32 y largo de las tramas (deben coincidir con el firmware).
DIRECCION_ESP32 = 0x42
LONGITUD_COMANDO = 6
LONGITUD_RESPUESTA = 14
PAUSA_RESPUESTA_S = 0.01   # 10 ms para que el ESP32 cargue la respuesta

# ---------- Comandos ----------
# Los comandos 0x2X cambian la configuracion: el ESP32 los rechaza con
# RES_ERR_EN_MOVIMIENTO si el carro no esta detenido.
CMD_PING = 0x01
CMD_LEER_ESTADO = 0x02
CMD_LEER_CONFIG = 0x04
CMD_INICIAR = 0x10
CMD_DETENER = 0x11
CMD_CONFIG_ACCIONES = 0x20       # P0, P1, P2 = accion de rojo, verde y azul
CMD_CONFIG_BIFURCACION = 0x21    # P0 = 0 izquierda, 1 derecha
CMD_REINICIAR_CONTADORES = 0x22

# ---------- Codigos de resultado (byte RES de la respuesta) ----------
RES_OK = 0x00
RES_ERR_COMANDO = 0x01
RES_ERR_EN_MOVIMIENTO = 0x02
RES_ERR_PARAMETRO = 0x03
RES_ERR_CRC = 0x04
RES_ERR_SIN_LINEA = 0x05   # INICIO rechazado: no hay linea bajo el sensor
RES_ERR_RGB = 0x06         # INICIO rechazado: el sensor de color no tiene datos validos

NOMBRES_RESULTADO = {
    RES_OK: "OK",
    RES_ERR_COMANDO: "ERR_COMANDO",
    RES_ERR_EN_MOVIMIENTO: "ERR_EN_MOVIMIENTO",
    RES_ERR_PARAMETRO: "ERR_PARAMETRO",
    RES_ERR_CRC: "ERR_CRC",
    RES_ERR_SIN_LINEA: "ERR_SIN_LINEA",
    RES_ERR_RGB: "ERR_RGB",
}

# ---------- Acciones (mismos numeros que AccionColor en el ESP32) ----------
ACCION_NINGUNA = 0
ACCION_FRENAR = 1
ACCION_RETROCEDER = 2
ACCION_CAMBIAR_VELOCIDAD = 3
NOMBRES_ACCION = {ACCION_NINGUNA: "Ninguna", ACCION_FRENAR: "Frenar",
                  ACCION_RETROCEDER: "Retroceso", ACCION_CAMBIAR_VELOCIDAD: "Velocidad"}

# ---------- Estados, colores, motivos y banderas ----------
# NOMBRES_ESTADO: byte D0 de LEER_ESTADO (estado informado por el ESP32).
# NOMBRES_COLOR: byte D2, ultimo color cruzado.
# NOMBRES_MOTIVO: byte D3, motivo del ultimo paro (el LED del ESP32 parpadea ese numero de veces).
# BANDERA_*: bits del byte D1.
NOMBRES_ESTADO = {0: "DETENIDO", 1: "SIGUIENDO", 2: "FRENANDO", 3: "RETROCEDIENDO",
                  4: "BUSCANDO", 5: "CRUZANDO_COLOR", 6: "BIFURCACION"}
NOMBRES_COLOR = {0: "ninguno", 1: "rojo", 2: "verde", 3: "azul"}
NOMBRES_MOTIVO = {0: "ninguno",
                  1: "no encontro la linea tras el barrido",
                  2: "todos los sensores en negro (carro levantado?)",
                  3: "cruce de color agotado o sensor de color sin datos",
                  4: "diagnostico IR",
                  5: "retroceso sin historial suficiente o retorno fallido",
                  6: "bifurcacion: no se confirmo la rama elegida",
                  7: "sin comunicacion con la Raspberry Pi"}

BANDERA_VELOCIDAD_ALTA = 0x01
BANDERA_RUTA_DERECHA = 0x02

_secuencia = 0   # Ultimo numero de secuencia usado


class ErrorProtocolo(Exception):
    """La respuesta del ESP32 no paso las verificaciones (CRC o ecos)."""


def calcular_crc8(datos):
    """CRC-8 con polinomio 0x07 y valor inicial 0x00 (el mismo de SMBus)."""
    crc = 0x00
    for byte in datos:
        crc ^= byte
        for _ in range(8):
            if crc & 0x80:
                crc = ((crc << 1) ^ 0x07) & 0xFF
            else:
                crc = (crc << 1) & 0xFF
    return crc


def _siguiente_secuencia():
    """Devuelve el siguiente numero de secuencia (0-255, vuelve a 0 despues de 255)."""
    global _secuencia
    _secuencia = (_secuencia + 1) % 256
    return _secuencia


def leer_u16(datos, posicion):
    """Combina dos bytes little-endian (bajo, alto) en un numero de 16 bits."""
    return datos[posicion] | (datos[posicion + 1] << 8)


def enviar_comando(bus, cmd, p0=0, p1=0, p2=0):
    """
    Envia un comando de 6 bytes, espera y lee la respuesta de 14 bytes.
    Devuelve (resultado, datos), donde datos son los 10 bytes de datos.
    Lanza ErrorProtocolo si la respuesta no es valida.
    """
    # Trama de 6 bytes: CMD, SEQ, P0, P1, P2 y el CRC de los 5 anteriores.
    seq = _siguiente_secuencia()
    comando = [cmd, seq, p0, p1, p2]
    comando.append(calcular_crc8(comando))

    bus.i2c_rdwr(i2c_msg.write(DIRECCION_ESP32, comando))   # Transaccion 1: escritura
    time.sleep(PAUSA_RESPUESTA_S)
    lectura = i2c_msg.read(DIRECCION_ESP32, LONGITUD_RESPUESTA)
    bus.i2c_rdwr(lectura)                                   # Transaccion 2: lectura
    respuesta = list(lectura)

    # Verificaciones: CRC de los 13 primeros bytes, eco del comando y misma secuencia.
    if calcular_crc8(respuesta[:13]) != respuesta[13]:
        raise ErrorProtocolo(f"CRC incorrecto en la respuesta: {respuesta}")
    if respuesta[0] != cmd:
        raise ErrorProtocolo(f"Eco de CMD incorrecto: enviado 0x{cmd:02X}, "
                             f"recibido 0x{respuesta[0]:02X}")
    if respuesta[2] != seq:
        raise ErrorProtocolo(f"Respuesta vieja: SEQ enviado {seq}, recibido {respuesta[2]}")

    return respuesta[1], respuesta[3:13]   # (RES, D0..D9)


def interpretar_estado(datos):
    """Convierte los 10 bytes de datos de LEER_ESTADO en un diccionario."""
    return {
        "estado": NOMBRES_ESTADO.get(datos[0], "?"),
        "velocidad_alta": bool(datos[1] & BANDERA_VELOCIDAD_ALTA),
        "ruta_derecha": bool(datos[1] & BANDERA_RUTA_DERECHA),
        "ultimo_color": NOMBRES_COLOR.get(datos[2], "?"),
        "motivo": NOMBRES_MOTIVO.get(datos[3], "?"),
        "rojo": leer_u16(datos, 4),
        "verde": leer_u16(datos, 6),
        "azul": leer_u16(datos, 8),
    }


def interpretar_config(datos):
    """Convierte los 10 bytes de datos de LEER_CONFIG en un diccionario."""
    return {
        "acciones": {"rojo": datos[0], "verde": datos[1], "azul": datos[2]},
        "ruta_derecha": datos[3] == 1,
        "rgb_ok": datos[4] == 1,
        "ignoradas": {"rojo": datos[5], "verde": datos[6], "azul": datos[7]},
        "bloqueo_s": datos[8],
    }
