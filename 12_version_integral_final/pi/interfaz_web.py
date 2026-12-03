#!/usr/bin/env python3
"""
Interfaz web del carro (etapa 2), con NiceGUI. Requiere el firmware V13 en el ESP32.
- INICIO y FIN, estado del carro y motivo del ultimo paro.
- Ruta de la bifurcacion (izquierda o derecha).
- Accion de cada color (frenar, retroceso o velocidad).
- Conteo de segmentos rojo, verde y azul en tiempo real.
La configuracion solo se puede cambiar con el carro detenido; si no, se muestra un error.
Corre en la Raspberry Pi; se abre en http://IP_DE_LA_PI:8080

Proyecto: ProyectoMicrocontrolador - carro seguidor de linea con deteccion de color
Curso:    MT-7003 Microprocesadores y Microcontroladores, TEC, II Semestre 2026
Equipo:   Arguedas Maroto Christopher Andres, Cascante Chinchilla Ignacio Alberto,
          Miranda Granados Dylan Johel, Rodriguez Lopez Brayan Audiel,
          Rodriguez Mora Bryam Samuel

COMO SE EJECUTA
    cd ~/proyecto_carrito && source venv/bin/activate
    python interfaz_web.py          (requiere nicegui y smbus2, e I2C habilitado)

FUNCIONAMIENTO
    - Un temporizador global (app.timer) consulta LEER_ESTADO al ESP32 cada
      0.2 s, y LEER_CONFIG cada 5 consultas. Lo que responde se guarda en el
      diccionario "carro". Solo hay una consulta aunque haya varias paginas
      abiertas, para no saturar el bus I2C.
    - Cada pagina abierta tiene su propio temporizador (ui.timer) que copia
      "carro" a sus etiquetas y selectores, y marca "ultimo_latido".
    - Esas consultas periodicas mantienen vivo el watchdog del ESP32 (1 s).
    - Seguridad: si el carro anda y no queda ninguna pagina abierta durante
      1 s, se envia FIN. Al cerrar el programa tambien se envia FIN.
    - La configuracion solo se envia con el carro detenido; si no, aparece
      una ventana de error. El ESP32 vuelve a revisarlo por su cuenta.
"""

import time
from nicegui import app, ui
from smbus2 import SMBus
import protocolo_esp32 as proto

BUS_I2C = 1
PUERTO_WEB = 8080
PERIODO_CONSULTA_S = 0.2     # Bastante menor que el watchdog del ESP32 (1 s)
CONSULTAS_POR_CONFIG = 5     # La configuracion se lee cada 5 consultas (1 s)
PERIODO_PANTALLA_S = 0.2     # Cada cuanto cada pagina actualiza lo que muestra
INTENTOS_FIN = 3             # FIN es la orden de seguridad: se reintenta
TIEMPO_SIN_PAGINA_S = 1.0    # Sin ninguna pagina abierta este tiempo: FIN

TEXTOS_ESTADO = {"---": "Estado desconocido", "DETENIDO": "Detenido",
                 "SIGUIENDO": "Siguiendo la línea", "BUSCANDO": "Buscando la línea",
                 "FRENANDO": "Frenando (10 s)", "RETROCEDIENDO": "Retrocediendo (3 s)",
                 "CRUZANDO_COLOR": "Cruzando un color", "BIFURCACION": "En la bifurcación"}
COLORES_ESTADO = {"DETENIDO": "text-red-700", "SIGUIENDO": "text-green-700",
                  "BUSCANDO": "text-orange-600", "FRENANDO": "text-orange-600",
                  "RETROCEDIENDO": "text-orange-600", "CRUZANDO_COLOR": "text-blue-700",
                  "BIFURCACION": "text-blue-700"}
COLORES_PISTA = [("rojo", "Rojo", "text-red-600"), ("verde", "Verde", "text-green-600"),
                 ("azul", "Azul", "text-blue-600")]
OPCIONES_RUTA = {0: "Izquierda", 1: "Derecha"}

# Bus I2C 1 de la Raspberry Pi: pin 3 (SDA) y pin 5 (SCL), conectados a GPIO 21/22 del ESP32.
bus = SMBus(BUS_I2C)

# Lo ultimo que se sabe del carro. Es uno solo: todas las paginas abiertas muestran lo mismo.
carro = {"estado": "---", "motivo": "ninguno", "conectado": False, "ultimo_latido": 0.0,
         "velocidad_alta": False, "ultimo_color": "ninguno",
         "contadores": {"rojo": 0, "verde": 0, "azul": 0},
         "config": None, "consultas": 0}


def enviar(cmd, p0=0, p1=0, p2=0):
    """Envia un comando. Devuelve (resultado, datos) o (None, None) si fallo la comunicacion."""
    try:
        return proto.enviar_comando(bus, cmd, p0, p1, p2)
    except (OSError, proto.ErrorProtocolo):
        return None, None


def enviar_fin():
    """Envia FIN hasta INTENTOS_FIN veces. Devuelve True si el ESP32 lo confirmo."""
    for _ in range(INTENTOS_FIN):
        resultado, _ = enviar(proto.CMD_DETENER)
        if resultado == proto.RES_OK:
            return True
    return False


def leer_config():
    """Lee LEER_CONFIG y, si el ESP32 responde OK, guarda la configuracion en carro["config"]."""
    resultado, datos = enviar(proto.CMD_LEER_CONFIG)
    if resultado == proto.RES_OK:
        carro["config"] = proto.interpretar_config(datos)


def consultar_estado():
    """Lee el estado del ESP32. Si el carro anda y no hay ninguna pagina abierta, lo detiene."""
    resultado, datos = enviar(proto.CMD_LEER_ESTADO)
    if resultado is None:
        carro["conectado"] = False
        carro["estado"] = "---"     # Sin respuesta no se sabe como esta el carro
        return
    carro["conectado"] = True
    if resultado != proto.RES_OK:
        return

    estado = proto.interpretar_estado(datos)
    carro["estado"] = estado["estado"]
    carro["motivo"] = estado["motivo"]
    carro["velocidad_alta"] = estado["velocidad_alta"]
    carro["ultimo_color"] = estado["ultimo_color"]
    carro["contadores"] = {"rojo": estado["rojo"], "verde": estado["verde"], "azul": estado["azul"]}

    carro["consultas"] += 1
    if carro["config"] is None or carro["consultas"] % CONSULTAS_POR_CONFIG == 0:
        leer_config()

    sin_pagina = time.monotonic() - carro["ultimo_latido"] > TIEMPO_SIN_PAGINA_S
    if carro["estado"] != "DETENIDO" and sin_pagina:
        print("Ninguna pagina abierta: se envia FIN.")
        enviar_fin()


def motivo_para_cambiar():
    """Devuelve el texto del error si ahora no se puede cambiar la configuracion, o None."""
    if not carro["conectado"] or carro["config"] is None:
        return "No hay comunicación con el ESP32."
    if carro["estado"] != "DETENIDO":
        return "No se puede cambiar la configuración con el carro en movimiento. Presione FIN primero."
    return None


@ui.page("/")
def pagina():
    """Dibuja la pagina. Se ejecuta una vez por cada navegador que la abre."""
    ui.query("body").style("background-color: #f8fafc")

    # ---------- Ventana de error ----------
    with ui.dialog() as dialogo, ui.card().classes("rounded-2xl p-6"):
        ui.label("Error").classes("text-xl font-bold text-red-700")
        texto_error = ui.label("")
        ui.button("Entendido", on_click=dialogo.close, color="red-7").classes("rounded-xl")

    def mostrar_error(texto):
        """Abre la ventana de Error con el texto indicado."""
        texto_error.set_text(texto)
        dialogo.open()

    # ---------- Funciones de los botones ----------
    def iniciar():
        """Boton INICIO: envia INICIAR y explica el motivo si el ESP32 lo rechaza."""
        resultado, _ = enviar(proto.CMD_INICIAR)
        if resultado == proto.RES_OK:
            ui.notify("INICIO aceptado.", type="positive")
        elif resultado == proto.RES_ERR_SIN_LINEA:
            mostrar_error("No hay línea bajo el sensor. Coloque el carro sobre el tape.")
        elif resultado == proto.RES_ERR_RGB:
            mostrar_error("El sensor de color no tiene datos válidos. Revise su conexión.")
        elif resultado is None:
            mostrar_error("No se pudo enviar INICIO: no hay comunicación con el ESP32.")
        else:
            mostrar_error(f"INICIO rechazado: {proto.NOMBRES_RESULTADO.get(resultado, resultado)}")

    def detener():
        """Boton FIN: envia DETENER (con reintentos). Si no hay confirmacion, el watchdog detiene el carro."""
        if enviar_fin():
            ui.notify("FIN aceptado.", type="info")
        else:
            mostrar_error("El ESP32 no confirmó el FIN. El watchdog lo detendrá en 1 s.")

    def aplicar_respuesta_config(resultado, datos):
        """Actualiza la configuracion con la respuesta del ESP32 o muestra el error."""
        if resultado == proto.RES_OK:
            carro["config"] = proto.interpretar_config(datos)
            ui.notify("Configuración guardada.", type="positive")
        elif resultado == proto.RES_ERR_EN_MOVIMIENTO:
            mostrar_error("No se puede cambiar la configuración con el carro en movimiento. "
                          "Presione FIN primero.")
        elif resultado is None:
            mostrar_error("No se pudo enviar la configuración: no hay comunicación con el ESP32.")
        else:
            mostrar_error(f"Configuración rechazada: {proto.NOMBRES_RESULTADO.get(resultado, resultado)}")
        actualizar()   # Si se rechazo, los selectores vuelven a la configuracion del ESP32

    def cambiar_accion(color, valor):
        """
        Selector de accion de un color. Envia CONFIG_ACCIONES con las tres acciones
        (las otras dos se mantienen). Si el carro no esta detenido, muestra el error
        y el selector vuelve al valor guardado en el ESP32.
        """
        config = carro["config"]
        if config is None or valor is None or valor == config["acciones"][color]:
            return                     # Cambio hecho por actualizar(), no por el usuario
        error = motivo_para_cambiar()
        if error:
            mostrar_error(error)
            actualizar()
            return
        acciones = dict(config["acciones"])
        acciones[color] = valor
        resultado, datos = enviar(proto.CMD_CONFIG_ACCIONES,
                                  acciones["rojo"], acciones["verde"], acciones["azul"])
        aplicar_respuesta_config(resultado, datos)

    def cambiar_ruta(valor):
        """Selector de la bifurcacion: envia CONFIG_BIFURCACION (0 izquierda, 1 derecha)."""
        config = carro["config"]
        if config is None or valor is None or valor == int(config["ruta_derecha"]):
            return
        error = motivo_para_cambiar()
        if error:
            mostrar_error(error)
            actualizar()
            return
        resultado, datos = enviar(proto.CMD_CONFIG_BIFURCACION, valor)
        aplicar_respuesta_config(resultado, datos)

    def reiniciar_contadores():
        """Boton Reiniciar contadores: pone en cero los segmentos (solo con el carro detenido)."""
        error = motivo_para_cambiar()
        if error:
            mostrar_error(error)
            return
        resultado, _ = enviar(proto.CMD_REINICIAR_CONTADORES)
        if resultado == proto.RES_OK:
            ui.notify("Contadores en cero.", type="positive")
        elif resultado == proto.RES_ERR_EN_MOVIMIENTO:
            mostrar_error("No se pueden reiniciar los contadores con el carro en movimiento.")
        else:
            mostrar_error("No se pudieron reiniciar los contadores.")

    # ---------- Encabezado ----------
    with ui.row().classes("w-full max-w-7xl mx-auto items-center justify-between"):
        with ui.column().classes("gap-0"):
            ui.label("Control del carrito").classes("text-3xl font-bold text-slate-800")
            ui.label("Interfaz de control").classes("text-slate-500")
        conexion = ui.badge("---").props("outline")

    with ui.row().classes("w-full max-w-7xl mx-auto items-stretch"):
        # ---------- Movimiento ----------
        with ui.card().classes("w-60 rounded-2xl p-6 gap-2"):
            ui.label("Movimiento").classes("text-lg font-medium text-slate-800")
            texto_estado = ui.label("---").classes("text-2xl font-bold")
            texto_motivo = ui.label("").classes("text-sm text-slate-600")
            texto_velocidad = ui.label("").classes("text-sm font-medium text-slate-600")
            texto_ultimo_color = ui.label("").classes("text-sm text-slate-600")
            with ui.row().classes("gap-3 mt-2"):
                ui.button("INICIO", icon="play_arrow", on_click=iniciar, color="green-8") \
                    .classes("rounded-xl font-bold")
                ui.button("FIN", icon="stop", on_click=detener, color="red-7") \
                    .classes("rounded-xl font-bold")

        # ---------- Bifurcacion ----------
        with ui.card().classes("w-64 rounded-2xl p-6 gap-2"):
            ui.label("Bifurcación").classes("text-lg font-medium text-slate-800")
            ui.label("Elegir camino").classes("text-sm text-slate-500")
            selector_ruta = ui.toggle(OPCIONES_RUTA, on_change=lambda e: cambiar_ruta(e.value))

        # ---------- Colores y acciones ----------
        with ui.card().classes("w-[30rem] rounded-2xl p-6 gap-3"):
            ui.label("Colores y acciones").classes("text-lg font-medium text-slate-800")
            selectores_accion = {}
            for clave, nombre, color_texto in COLORES_PISTA:
                with ui.card().classes("w-full bg-slate-50 rounded-xl p-3 gap-1").props("flat bordered"):
                    ui.label(nombre).classes(f"font-bold {color_texto}")
                    selectores_accion[clave] = ui.toggle(
                        proto.NOMBRES_ACCION,
                        on_change=lambda e, c=clave: cambiar_accion(c, e.value))

        # ---------- Contadores ----------
        with ui.card().classes("w-52 rounded-2xl p-6 gap-2"):
            ui.label("Segmentos encontrados").classes("text-lg font-medium text-slate-800")
            textos_contador = {}
            for clave, nombre, color_texto in COLORES_PISTA:
                with ui.row().classes("w-full items-center justify-between"):
                    ui.label(nombre).classes(f"font-bold {color_texto}")
                    textos_contador[clave] = ui.label("0").classes("text-2xl font-bold text-slate-800")
            texto_ignoradas = ui.label("").classes("text-xs text-slate-500")
            ui.button("Reiniciar contadores", icon="restart_alt", on_click=reiniciar_contadores) \
                .props("outline").classes("rounded-xl mt-2")

    def actualizar():
        """Copia a esta pagina lo ultimo que se sabe del carro."""
        carro["ultimo_latido"] = time.monotonic()   # Hay al menos una pagina abierta

        if carro["conectado"]:
            conexion.set_text("ESP32 CONECTADO")
            conexion.props("color=green-8")
        else:
            conexion.set_text("SIN COMUNICACIÓN")
            conexion.props("color=red-7")

        nombre = carro["estado"]
        texto_estado.set_text(TEXTOS_ESTADO.get(nombre, nombre))
        texto_estado.classes(replace="text-2xl font-bold " + COLORES_ESTADO.get(nombre, ""))
        if nombre == "DETENIDO" and carro["motivo"] != "ninguno":
            texto_motivo.set_text(f"Motivo del paro: {carro['motivo']}")
        else:
            texto_motivo.set_text("")
        texto_velocidad.set_text("Velocidad: " + ("Rápida" if carro["velocidad_alta"] else "Lenta"))
        texto_ultimo_color.set_text(f"Último color: {carro['ultimo_color']}")

        for clave in textos_contador:
            textos_contador[clave].set_text(str(carro["contadores"][clave]))

        config = carro["config"]
        if config is not None:
            selector_ruta.set_value(int(config["ruta_derecha"]))
            for clave, selector in selectores_accion.items():
                selector.set_value(config["acciones"][clave])
            ign = config["ignoradas"]
            texto_ignoradas.set_text(f"Acciones ignoradas por repetirse antes de "
                                     f"{config['bloqueo_s']} s: rojo {ign['rojo']}, "
                                     f"verde {ign['verde']}, azul {ign['azul']}")

    ui.timer(PERIODO_PANTALLA_S, actualizar)


# ---------- Arranque ----------
app.timer(PERIODO_CONSULTA_S, consultar_estado)   # Una sola consulta, aunque haya varias paginas
app.on_shutdown(enviar_fin)                       # Siempre se detiene el carro al salir

ui.run(host="0.0.0.0", port=PUERTO_WEB, title="Control del carrito", reload=False, show=False)
