"""Caja de carga crítica: lee sensores, activa la alarma y publica eventos."""
from machine import Pin, I2C, PWM
import json
import math
import struct
import time

# ---------- CONFIGURACIÓN ----------
USAR_WIFI = False          # True cuando secretos.py esté completo
RUTA = "Ruta-A"
DEVICE_ID = "caja-01"
TOPIC = b"carga/caja-01/eventos"   # el mismo del simulador

UMBRAL_CAIDA_G = 0.4       # provisionales: ajustar con pruebas
UMBRAL_GOLPE_G = 1.8       # en veces la gravedad de reposo
UMBRAL_VIBRACION_G = 0.15  # cuánto se aleja de 1 g
VENTANA = 15               # lecturas analizadas (unos 0,3 s)
MUESTRAS_VIBRACION = 4     # lecturas agitadas dentro de la ventana
UMBRAL_INCLINACION = 25    # grados (en X o en Y) respecto a la posición inicial
MOSTRAR_PANEL = True       # resumen periódico en consola (tabla)
MOSTRAR_JSON = False       # True: imprime también el mensaje completo
PANEL_MS = 5000            # cada cuánto se imprime la fila normal (evita spam)
FILAS_ENCABEZADO = 20      # cada cuántas filas se repite el encabezado de la tabla
MUESTRAS_CAIDA = 3         # lecturas seguidas para confirmar caída
ESPERA_REPETIR_MS = 3000   # evita repetir el mismo evento sin parar
ENVIO_NORMAL_MS = 10000
ALARMA_MS = 500            # sonido A (nivel alto fijo): cualquier movimiento
ALARMA_FUERTE_MS = 2000    # sonido B (tono PWM): eventos graves
UMBRAL_FUERTE_G = 3.0      # fuerza desde la cual suena el sonido B
# El sonido B también suena, sin parar, mientras la inclinación supere UMBRAL_INCLINACION
SONIDO_FUERTE = "pwm"      # "pwm" = tono de 2 kHz | "pulsos" = pitidos rápidos
FRECUENCIA_HZ = 2000

# ---------- PINES ----------
led = Pin(23, Pin.OUT, value=0)       # enciende junto con el sonido B (alarma fuerte)
buzzer = Pin(18, Pin.OUT, value=0)
i2c = I2C(0, scl=Pin(22), sda=Pin(21), freq=400000)
MPU = 0x68
pwm = None


def sonido_suave():
    """Sonido A: nivel alto fijo."""
    buzzer.on()


def sonido_fuerte():
    """Sonido B: tono PWM (o pitidos rápidos si SONIDO_FUERTE = "pwm" )."""
    global pwm
    led.on()
    if SONIDO_FUERTE == "pwm" and pwm is None:
        pwm = PWM(Pin(18), freq=FRECUENCIA_HZ, duty=512)


def silencio():
    global pwm, buzzer
    led.off()
    if pwm is not None:
        pwm.deinit()
        pwm = None
        buzzer = Pin(18, Pin.OUT, value=0)
    buzzer.off()

def iniciar_mpu():
    i2c.writeto_mem(MPU, 0x6B, b"\x00")   # despertar
    i2c.writeto_mem(MPU, 0x1C, b"\x10")   # acelerómetro ±8 g
    i2c.writeto_mem(MPU, 0x1B, b"\x08")   # giroscopio ±500 °/s
    time.sleep_ms(100)


def leer_mpu():
    datos = i2c.readfrom_mem(MPU, 0x3B, 14)
    ax, ay, az, _, gx, gy, gz = struct.unpack(">7h", datos)
    accel = {"x": round(ax / 4096, 2), "y": round(ay / 4096, 2), "z": round(az / 4096, 2)}
    gyro = {"x": round(gx / 65.5, 2), "y": round(gy / 65.5, 2), "z": round(gz / 65.5, 2)}
    return accel, gyro


def magnitud(a):
    return math.sqrt(sum(a[e] * a[e] for e in "xyz"))


def calibrar():
    """Guarda la posición inicial: la caja debe estar quieta."""
    suma = {"x": 0, "y": 0, "z": 0}
    for _ in range(50):
        a, _g = leer_mpu()
        for e in "xyz":
            suma[e] += a[e]
        time.sleep_ms(20)
    return {e: suma[e] / 50 for e in "xyz"}


def angulo(a, b):
    if magnitud(a) < 0.05:
        return 0          # sin gravedad medible (caída libre)
    punto = sum(a[e] * b[e] for e in "xyz")
    coseno = punto / (magnitud(a) * magnitud(b))
    return math.degrees(math.acos(max(-1, min(1, coseno))))


def inclinaciones(a):
    """Ángulo de inclinación en X y en Y, en grados (respecto a la horizontal)."""
    en_x = math.degrees(math.atan2(a["x"], math.sqrt(a["y"] ** 2 + a["z"] ** 2)))
    en_y = math.degrees(math.atan2(a["y"], math.sqrt(a["x"] ** 2 + a["z"] ** 2)))
    return en_x, en_y


# ---------- RED ----------
# Sin Wi-Fi los eventos se guardan en memoria y se envían solos al volver la conexión.
MAX_PENDIENTES = 100       # eventos que se guardan sin conexión (si se llena, se descartan los más viejos)
ESPERA_REINTENTO_MS = 15000
TIEMPO_WIFI_MS = 15000     # cuánto esperar al Wi-Fi antes de reintentar
ENVIOS_POR_VUELTA = 5      # eventos guardados que se envían en cada vuelta
AVISO_WIFI_MS = 500        # duración de cada encendido/apagado al conectar al Wi-Fi
AVISO_WIFI_VECES = 3

cliente = None
wifi = None
conectando = False
inicio_conexion = 0
ultimo_intento = None
wifi_conectado = False
aviso_wifi_pendiente = False
aviso_wifi_pasos = 0
aviso_wifi_siguiente = 0
hora_ok = False
hora_avisada = False
ref_epoch = 0
ref_ticks = 0
ultimo_error_mqtt = None
ultimo_aviso_wifi_estado = None
inicio_ms = time.ticks_ms()
filas_log = 0
pendientes = []            # lista de (instante, tipo, mensaje)


def estado_red():
    if not USAR_WIFI:
        return "Apagado"
    if cliente is not None:
        return "MQTT OK"
    if wifi_conectado:
        return "WiFi OK"
    if conectando:
        return "Conect..."
    return "Sin WiFi"


def imprimir_encabezado():
    print("Tiempo   | Tipo         | Fuerza | Inc X | Inc Y | Red       | Nota")
    print("---------+--------------+--------+-------+-------+-----------+---------------------------")


def log_tabla(ahora, tipo, fuerza=None, inc_x=None, inc_y=None, nota=""):
    global filas_log
    if filas_log % FILAS_ENCABEZADO == 0:
        imprimir_encabezado()
    filas_log += 1
    seg = time.ticks_diff(ahora, inicio_ms) // 1000
    tiempo = "%02d:%02d:%02d" % (seg // 3600, (seg // 60) % 60, seg % 60)
    f_txt = "%5.2fg" % fuerza if fuerza is not None else "    --"
    x_txt = "%4d°" % inc_x if inc_x is not None else "   --"
    y_txt = "%4d°" % inc_y if inc_y is not None else "   --"
    print("%s | %-12s | %6s | %5s | %5s | %-9s | %s" % (
        tiempo, tipo, f_txt, x_txt, y_txt, estado_red(), nota
    ))


def fecha_de(instante):
    """Fecha y hora en que ocurrió un evento. None si todavía no hay hora de internet."""
    if not hora_ok:
        return None
    segundos = ref_epoch - int(time.ticks_diff(ref_ticks, instante) / 1000)
    t = time.localtime(segundos - 6 * 3600)   # Costa Rica
    return "%04d-%02d-%02dT%02d:%02d:%02d-06:00" % t[:6]


def conectar_red(ahora):
    """Conecta al Wi-Fi y al bróker SIN detener la lectura del sensor. True si hay conexión."""
    global cliente, wifi, conectando, inicio_conexion, ultimo_intento
    global wifi_conectado, aviso_wifi_pendiente, hora_ok, hora_avisada, ref_epoch, ref_ticks
    global ultimo_error_mqtt, ultimo_aviso_wifi_estado
    if cliente is not None:
        if wifi is not None and not wifi.isconnected():
            cliente = None                     # se cayó el Wi-Fi
            wifi_conectado = False
            ultimo_aviso_wifi_estado = "perdido"
            log_tabla(ahora, "RED", nota="Se perdió el Wi-Fi | guardando en cola")
        else:
            return True
    if ultimo_intento is not None and time.ticks_diff(ahora, ultimo_intento) < ESPERA_REINTENTO_MS:
        return False
    import network
    import secretos as s
    if wifi is None:
        wifi = network.WLAN(network.STA_IF)
        wifi.active(True)
    if not wifi.isconnected():
        wifi_conectado = False
        if not conectando:
            wifi.connect(s.WIFI_NOMBRE, s.WIFI_CLAVE)
            conectando = True
            inicio_conexion = ahora
            if ultimo_aviso_wifi_estado != "intentando":
                ultimo_aviso_wifi_estado = "intentando"
                log_tabla(ahora, "RED", nota="Buscando Wi-Fi: %s" % s.WIFI_NOMBRE)
        elif time.ticks_diff(ahora, inicio_conexion) > TIEMPO_WIFI_MS:
            wifi.disconnect()
            conectando = False
            ultimo_intento = ahora
            if ultimo_aviso_wifi_estado != "timeout":
                ultimo_aviso_wifi_estado = "timeout"
                log_tabla(ahora, "RED", nota="Wi-Fi sin respuesta (reintento en %ds)" % (ESPERA_REINTENTO_MS // 1000))
        return False
    conectando = False
    if not wifi_conectado:
        wifi_conectado = True
        aviso_wifi_pendiente = True
        ultimo_aviso_wifi_estado = "conectado"
        log_tabla(ahora, "RED", nota="Wi-Fi conectado (%s)" % s.WIFI_NOMBRE)
    if not hora_ok:
        import ntptime
        for _ in range(3):
            try:
                ntptime.settime()
                ref_epoch = time.time()
                ref_ticks = time.ticks_ms()
                hora_ok = True
                break
            except Exception:
                time.sleep_ms(300)
        if not hora_ok and not hora_avisada:
            hora_avisada = True
            log_tabla(ahora, "RED", nota="Sin hora NTP (timestamp = null)")
    try:
        from umqtt.simple import MQTTClient
        nuevo = MQTTClient(DEVICE_ID, s.MQTT_HOST, port=s.MQTT_PORT,
                           user=s.MQTT_USER, password=s.MQTT_PASSWORD)
        nuevo.connect()
        cliente = nuevo
        ultimo_error_mqtt = None
        log_tabla(ahora, "RED", nota="MQTT conectado | Cola: %d" % len(pendientes))
        return True
    except Exception as error:
        err_txt = str(error)
        if err_txt != ultimo_error_mqtt:
            ultimo_error_mqtt = err_txt
            log_tabla(ahora, "RED", nota="Error MQTT: %s" % err_txt)
        ultimo_intento = ahora
        return False


def publicar(evento, instante):
    """Guarda el evento y lo envía en cuanto haya conexión."""
    if MOSTRAR_JSON:
        print("JSON:", json.dumps(evento))
    if not USAR_WIFI:
        return
    tipo = evento["tipo_evento"]
    evento["timestamp"] = "@@HORA@@"
    if len(pendientes) >= MAX_PENDIENTES:
        for n, p in enumerate(pendientes):     # primero se descartan los eventos normales
            if p[1] == "normal":
                pendientes.pop(n)
                break
        else:
            pendientes.pop(0)
    pendientes.append((instante, tipo, json.dumps(evento)))


def enviar_pendientes(ahora):
    global cliente, ultimo_intento, ultimo_error_mqtt
    if not USAR_WIFI or not conectar_red(ahora):
        return
    enviados = 0
    try:
        while pendientes and enviados < ENVIOS_POR_VUELTA:
            instante, tipo, texto = pendientes[0]
            hora = fecha_de(instante)
            texto = texto.replace('"@@HORA@@"', '"%s"' % hora if hora else "null")
            cliente.publish(TOPIC, texto)
            pendientes.pop(0)
            enviados += 1
    except Exception as error:
        err_txt = str(error)
        if err_txt != ultimo_error_mqtt:
            ultimo_error_mqtt = err_txt
            log_tabla(ahora, "RED", nota="Se perdió MQTT: %s" % err_txt)
        cliente = None
        ultimo_intento = ahora


def actualizar_aviso_wifi(ahora):
    """Enciende LED y buzzer 3 veces (0,5 s c/u) al conectar al Wi-Fi, sin detener el sensor."""
    global aviso_wifi_pendiente, aviso_wifi_pasos, aviso_wifi_siguiente
    if fuerte_activa or incl_activa:
        aviso_wifi_pendiente = False
        aviso_wifi_pasos = 0
        return
    if aviso_wifi_pendiente and fin_alarma is None:
        aviso_wifi_pendiente = False
        aviso_wifi_pasos = AVISO_WIFI_VECES * 2 - 1
        aviso_wifi_siguiente = time.ticks_add(ahora, AVISO_WIFI_MS)
        led.on()
        buzzer.on()
        return
    if aviso_wifi_pasos > 0 and time.ticks_diff(ahora, aviso_wifi_siguiente) >= 0:
        aviso_wifi_pasos -= 1
        if aviso_wifi_pasos == 0:
            led.off()
            buzzer.off()
        else:
            estado = 1 if aviso_wifi_pasos % 2 == 1 else 0
            led.value(estado)
            buzzer.value(estado)
            aviso_wifi_siguiente = time.ticks_add(ahora, AVISO_WIFI_MS)


# ---------- PROGRAMA PRINCIPAL ----------
iniciar_mpu()
print("Calibrando: no mueva la caja...")
referencia = calibrar()
ref_mag = magnitud(referencia)
ref_x, ref_y = inclinaciones(referencia)
inicio_ms = time.ticks_ms()
print("=" * 88)
print("SISTEMA LISTO | Caja: %s | Ruta: %s | Wi-Fi: %s" % (
    DEVICE_ID, RUTA, "ACTIVO" if USAR_WIFI else "INACTIVO (USAR_WIFI=False)"
))
print("Umbrales: Golpe >%.1fg (Fuerte >=%.1fg) | Vibración >%.2fg | Inclinación >%d° | Caída <%.1fg" % (
    UMBRAL_GOLPE_G, UMBRAL_FUERTE_G, UMBRAL_VIBRACION_G, UMBRAL_INCLINACION, UMBRAL_CAIDA_G
))
print("=" * 88)
NOMBRES = {"normal": "normal", "vibracion": "VIBRACIÓN", "golpe": "GOLPE",
           "caida_libre": "CAÍDA LIBRE", "inclinacion": "INCLINACIÓN"}
pico = 0
ultimo_panel = time.ticks_ms()
agitadas = []
bajas = 0
ultimo = {}
ultimo_normal = time.ticks_ms()
fin_alarma = None
fuerte_activa = False
ultima_fuerte = None
incl_activa = False
ejes_activos = ""
sin_incl = 0

while True:
    try:
        accel, gyro = leer_mpu()
        total = magnitud(accel) / ref_mag   # 1.0 = caja en reposo
    except OSError:
        accel = gyro = total = None       # fallo de lectura del giroscopio

    if total is not None:
        ix, iy = inclinaciones(accel)
        inc_x, inc_y = ix - ref_x, iy - ref_y
    else:
        inc_x = inc_y = 0
    if total is not None and total > pico:
        pico = total

    bajas = bajas + 1 if total is not None and total < UMBRAL_CAIDA_G else 0
    golpe = total is not None and total > UMBRAL_GOLPE_G

    # Vibración: varias lecturas agitadas en poco tiempo
    if total is None or bajas or golpe:
        agitadas = []
    else:
        agitadas = (agitadas + [abs(total - 1) > UMBRAL_VIBRACION_G])[-VENTANA:]
    vibrando = sum(agitadas) >= MUESTRAS_VIBRACION

    # Inclinación: solo se calcula con la caja relativamente estable
    inclinado = (total is not None and 0.7 < total < 1.4
                 and (abs(inc_x) > UMBRAL_INCLINACION or abs(inc_y) > UMBRAL_INCLINACION))
    ejes = "X y Y" if abs(inc_x) > UMBRAL_INCLINACION and abs(inc_y) > UMBRAL_INCLINACION else ("X" if abs(inc_x) > UMBRAL_INCLINACION else "Y")

    if bajas >= MUESTRAS_CAIDA:
        tipo = "caida_libre"
    elif golpe:
        tipo = "golpe"
    elif vibrando:
        tipo = "vibracion"
    elif inclinado:
        tipo = "inclinacion"
    else:
        tipo = "normal"

    ahora = time.ticks_ms()

    # Inclinación: el sonido B suena sin parar mientras supere el límite
    if inclinado:
        sin_incl = 0
        if not incl_activa:
            incl_activa = True
            sonido_fuerte()
            ejes_activos = ejes
            log_tabla(ahora, "INCLINACIÓN", total, inc_x, inc_y,
                      "Alarma continua (%s) | Cola: %d" % (ejes, len(pendientes)))
        elif ejes != ejes_activos:
            ejes_activos = ejes       # cambia el eje, pero el sonido NO se interrumpe
            log_tabla(ahora, "INCLINACIÓN", total, inc_x, inc_y, "Cambio de eje: %s" % ejes)
    else:
        sin_incl += 1
        if incl_activa and sin_incl >= 3:      # 3 lecturas seguidas sin inclinación
            incl_activa = False
            log_tabla(ahora, "INCL. FIN", total, inc_x, inc_y, "Caja enderezada, alarma detenida")
            if not fuerte_activa:
                silencio()

    if tipo == "normal":
        enviar = time.ticks_diff(ahora, ultimo_normal) >= ENVIO_NORMAL_MS
        if enviar:
            ultimo_normal = ahora
    else:
        enviar = tipo not in ultimo or time.ticks_diff(ahora, ultimo[tipo]) >= ESPERA_REPETIR_MS
        if enviar:
            ultimo[tipo] = ahora
            if not fuerte_activa and not incl_activa:
                if aviso_wifi_pasos > 0:
                    aviso_wifi_pasos = 0
                    led.off()
                sonido_suave()
                fin_alarma = time.ticks_add(ahora, ALARMA_MS)
            if tipo != "inclinacion" and not (total is not None and total >= UMBRAL_FUERTE_G):
                log_tabla(ahora, NOMBRES[tipo], total, inc_x, inc_y,
                          "Alarma suave (0,5s) | Cola: %d" % len(pendientes))

    # Golpe fuerte: fuerza de 3 g o más (el sonido B dura ALARMA_FUERTE_MS)
    fuerte = total is not None and total >= UMBRAL_FUERTE_G
    if fuerte and (ultima_fuerte is None or time.ticks_diff(ahora, ultima_fuerte) >= ESPERA_REPETIR_MS):
        ultima_fuerte = ahora
        fuerte_activa = True
        sonido_fuerte()
        fin_alarma = time.ticks_add(ahora, ALARMA_FUERTE_MS)
        log_tabla(ahora, "GOLPE FUERTE", total, inc_x, inc_y,
                  "Alarma fuerte (2s) | Cola: %d" % len(pendientes))

    if (fuerte_activa or incl_activa) and SONIDO_FUERTE == "pulsos":
        buzzer.value((ahora // 150) % 2)

    if fin_alarma is not None and time.ticks_diff(ahora, fin_alarma) >= 0:
        fin_alarma = None
        fuerte_activa = False
        if not incl_activa:
            silencio()

    if MOSTRAR_PANEL and time.ticks_diff(ahora, ultimo_panel) >= PANEL_MS:
        ultimo_panel = ahora
        log_tabla(ahora, NOMBRES[tipo], pico, inc_x, inc_y, "Cola: %d" % len(pendientes))
        pico = 0

    if enviar:
        publicar({
            "device_id": DEVICE_ID,
            "ruta": RUTA,
            "timestamp": None,
            "origen": "real",
            "tipo_evento": tipo,
            "accel_g": accel,
            "gyro_dps": gyro,
            "vibracion": int(vibrando),
            "inclinacion": int(inclinado),
        }, ahora)

    enviar_pendientes(ahora)
    actualizar_aviso_wifi(time.ticks_ms())
    time.sleep_ms(20)