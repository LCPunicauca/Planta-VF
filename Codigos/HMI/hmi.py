
import sys
import time
import csv
import traceback
from collections import deque

from PySide6.QtCore import Qt, QTimer, QObject, Signal, QThread, QLocale
from PySide6.QtGui import QFont, QDoubleValidator
from PySide6.QtWidgets import (
    QApplication, QMainWindow, QWidget, QLabel, QPushButton, QVBoxLayout,
    QHBoxLayout, QFrame, QStackedWidget, QMessageBox, QComboBox, QTextEdit,
    QFileDialog, QLineEdit, QSlider, QGridLayout, QDialog
)

import pyqtgraph as pg
import pyqtgraph.exporters
import serial
import serial.tools.list_ports


# ============================================================
# CONFIGURACIÓN GENERAL
# ============================================================
BAUDRATE = 115200
FRECUENCIA_MIN = 0.0
FRECUENCIA_MAX = 60.0
HZ_MAX_GRAFICA = 65.0

RPM_NOMINAL_60HZ = 1670.0
HZ_NOMINAL = 60.0
RPM_POR_HZ_DISPLAY = 30.0

CAL_HZ_SCALE = 1.0
CAL_HZ_OFFSET = -20.0
FILTRO_ALPHA_HZ = 0.18

MAX_SERIAL_LINES_PER_TICK = 20
MAX_LOG_LINES = 300
MAX_PLOT_POINTS = 1500
FAST_TIMER_MS = 30
PLOT_TIMER_MS = 150

PID_SEND_PERIOD_S = 0.25
PID_SEND_DELTA_HZ = 0.10

MODO_NINGUNO = "NINGUNO"
MODO_IDENTIFICACION = "IDENTIFICACION"
MODO_CONTROL = "CONTROL"


def normalizar_numero_texto(texto, defecto="0"):
    """Convierte coma decimal a punto y evita notación/agrupadores problemáticos."""
    txt = str(texto).strip().replace(",", ".")
    txt = txt.replace(" ", "")
    if txt == "" or txt == "." or txt == "-":
        txt = defecto
    return txt


def texto_a_float(texto, defecto=0.0):
    try:
        return float(normalizar_numero_texto(texto, str(defecto)))
    except Exception:
        return defecto


def formatear_float(valor, decimales=4):
    """Formato fijo, sin notación científica."""
    return f"{float(valor):.{decimales}f}"


def crear_validador_double(minimo, maximo, decimales):
    """Validador con locale C para que 0.25 se interprete como 0.25 y no como 25."""
    val = QDoubleValidator(minimo, maximo, decimales)
    val.setLocale(QLocale.c())
    val.setNotation(QDoubleValidator.StandardNotation)
    return val


# ============================================================
# HILO DE CONEXIÓN SERIAL
# ============================================================
class SerialConnectWorker(QObject):
    finished = Signal(bool, str, object)
    log = Signal(str)

    def __init__(self, puerto, baudrate):
        super().__init__()
        self.puerto = puerto
        self.baudrate = baudrate

    def run(self):
        serial_port = None
        try:
            self.log.emit(f"Intentando conexión con {self.puerto} a {self.baudrate} baudios...")
            serial_port = serial.Serial(
                port=self.puerto,
                baudrate=self.baudrate,
                timeout=0.03,
                write_timeout=0.3,
            )
            time.sleep(2.0)
            serial_port.reset_input_buffer()
            serial_port.reset_output_buffer()
            serial_port.write(b"PING\n")

            inicio = time.time()
            ultima = ""
            while time.time() - inicio < 2.5:
                linea = serial_port.readline().decode("utf-8", errors="ignore").strip()
                if linea:
                    ultima = linea
                    self.log.emit(f"RX USB: {linea}")
                    if "PONG" in linea or "READY" in linea:
                        self.finished.emit(True, "Conexión USB verificada correctamente.", serial_port)
                        return
                time.sleep(0.02)

            try:
                serial_port.close()
            except Exception:
                pass

            msg = (
                "El puerto abrió, pero el M-Duino no respondió a PING.\n\n"
                "Revise puerto COM, baudrate 115200 y que el monitor serial esté cerrado."
            )
            if ultima:
                msg += f"\n\nÚltima respuesta recibida: {ultima}"
            self.finished.emit(False, msg, None)

        except Exception as e:
            try:
                if serial_port and serial_port.is_open:
                    serial_port.close()
            except Exception:
                pass
            self.finished.emit(False, f"Error de conexión con {self.puerto}.\n\n{e}", None)


# ============================================================
# WIDGETS
# ============================================================
class PilotLight(QLabel):
    def __init__(self, diameter=22):
        super().__init__()
        self.diameter = diameter
        self.setFixedSize(diameter, diameter)
        self.set_state(False)

    def set_state(self, active=False, color="green"):
        if not active:
            bg = "#d9d9d9"
            border = "#606060"
        else:
            colors = {
                "green": ("#2ca02c", "#145214"),
                "red": ("#c00000", "#650000"),
                "yellow": ("#d8a000", "#7a5a00"),
                "blue": ("#0033cc", "#001b70"),
            }
            bg, border = colors.get(color, (color, "#404040"))
        self.setStyleSheet(f"""
            QLabel {{
                background-color: {bg};
                border: 2px solid {border};
                border-radius: {self.diameter // 2}px;
            }}
        """)


class HMIButton(QPushButton):
    def __init__(self, text):
        super().__init__(text)
        self.setMinimumHeight(40)
        self.setCursor(Qt.PointingHandCursor)
        self.setFont(QFont("Arial", 9, QFont.Bold))
        self.setStyleSheet("""
            QPushButton {
                background-color: #c8c8c8;
                color: #202020;
                border: 2px solid #777777;
                padding: 6px;
            }
            QPushButton:hover { background-color: #dddddd; }
            QPushButton:pressed { background-color: #a8a8a8; }
            QPushButton:disabled { background-color: #9c9c9c; color: #606060; }
        """)


class ValueBox(QLabel):
    def __init__(self, title, value="-----", unit="", dark=False):
        super().__init__()
        self.title = title
        self.unit = unit
        self.dark = dark
        self.setAlignment(Qt.AlignCenter)
        self.setMinimumHeight(62)
        self.setFont(QFont("Consolas", 12, QFont.Bold))
        self.update_value(value, unit)

    def update_value(self, value, unit=None):
        if unit is not None:
            self.unit = unit
        if self.unit:
            self.setText(f"{self.title}\n{value} {self.unit}")
        else:
            self.setText(f"{self.title}\n{value}")
        self.apply_default_style()

    def apply_default_style(self):
        if self.dark:
            self.setStyleSheet("""
                QLabel {
                    background-color: #202020;
                    color: #00ff66;
                    border: 2px solid #555555;
                    padding: 6px;
                }
            """)
        else:
            self.setStyleSheet("""
                QLabel {
                    background-color: #e6e6e6;
                    color: #111111;
                    border: 2px solid #999999;
                    padding: 6px;
                }
            """)


class ClickableValueBox(ValueBox):
    clicked = Signal()

    def __init__(self, title, value="-----", unit="", dark=False):
        super().__init__(title, value, unit, dark)
        self.setCursor(Qt.PointingHandCursor)

    def mousePressEvent(self, event):
        if event.button() == Qt.LeftButton:
            self.clicked.emit()
        super().mousePressEvent(event)


class ClickablePlot(pg.PlotWidget):
    clicked_plot = Signal(str)

    def __init__(self, graph_id):
        super().__init__()
        self.graph_id = graph_id
        self.setCursor(Qt.PointingHandCursor)

    def mousePressEvent(self, event):
        if event.button() == Qt.LeftButton:
            self.clicked_plot.emit(self.graph_id)
        super().mousePressEvent(event)


class PIDDialog(QDialog):
    def __init__(self, kc_text, ti_text, td_text, parent=None):
        super().__init__(parent)
        self.setWindowTitle("Parámetros PID")
        self.setModal(True)
        self.setMinimumWidth(390)

        self.kc_text = normalizar_numero_texto(kc_text, "0.0000")
        self.ti_text = normalizar_numero_texto(ti_text, "0.0000")
        self.td_text = normalizar_numero_texto(td_text, "0.0000")
        self.kc = texto_a_float(self.kc_text)
        self.ti = texto_a_float(self.ti_text)
        self.td = texto_a_float(self.td_text)

        layout = QVBoxLayout(self)
        layout.setContentsMargins(20, 20, 20, 20)
        layout.setSpacing(12)

        titulo = QLabel("MODIFICAR PARÁMETROS PID")
        titulo.setAlignment(Qt.AlignCenter)
        titulo.setFont(QFont("Arial", 12, QFont.Bold))

        nota = QLabel("Use punto decimal. Ejemplo: 0.25 se conserva como 0.25, no como 25.")
        nota.setAlignment(Qt.AlignCenter)

        grid = QGridLayout()
        grid.setSpacing(10)

        self.input_kc = QLineEdit(self.kc_text)
        self.input_ti = QLineEdit(self.ti_text)
        self.input_td = QLineEdit(self.td_text)
        validator = crear_validador_double(0.0, 9999.0, 8)
        for entrada in [self.input_kc, self.input_ti, self.input_td]:
            entrada.setAlignment(Qt.AlignCenter)
            entrada.setValidator(validator)
            entrada.setFont(QFont("Consolas", 12, QFont.Bold))

        grid.addWidget(QLabel("Kc"), 0, 0)
        grid.addWidget(self.input_kc, 0, 1)
        grid.addWidget(QLabel("Ti (s)"), 1, 0)
        grid.addWidget(self.input_ti, 1, 1)
        grid.addWidget(QLabel("Td (s)"), 2, 0)
        grid.addWidget(self.input_td, 2, 1)

        botones = QHBoxLayout()
        btn_cancelar = HMIButton("CANCELAR")
        btn_cancelar.clicked.connect(self.reject)
        btn_aplicar = HMIButton("APLICAR PID")
        btn_aplicar.clicked.connect(self.validar_y_aceptar)
        botones.addWidget(btn_cancelar)
        botones.addWidget(btn_aplicar)

        layout.addWidget(titulo)
        layout.addWidget(nota)
        layout.addLayout(grid)
        layout.addLayout(botones)

    def validar_y_aceptar(self):
        kc_text = normalizar_numero_texto(self.input_kc.text(), "0")
        ti_text = normalizar_numero_texto(self.input_ti.text(), "0")
        td_text = normalizar_numero_texto(self.input_td.text(), "0")
        try:
            kc = float(kc_text)
            ti = float(ti_text)
            td = float(td_text)
        except ValueError:
            QMessageBox.warning(self, "PID inválido", "Ingrese valores numéricos válidos usando punto decimal.")
            return
        if kc < 0 or ti < 0 or td < 0:
            QMessageBox.warning(self, "PID inválido", "Los parámetros PID no deben ser negativos.")
            return
        self.kc_text = kc_text
        self.ti_text = ti_text
        self.td_text = td_text
        self.kc = kc
        self.ti = ti
        self.td = td
        self.accept()


class GraphDialog(QDialog):
    """Subventana de detalle para gráficas de control con sliders y cursor."""

    def __init__(self, parent_hmi, graph_id):
        super().__init__(parent_hmi)
        self.parent_hmi = parent_hmi
        self.graph_id = graph_id
        self.setModal(False)
        self.resize(1050, 650)
        self.setWindowTitle("Detalle de gráfica")

        self.auto_seguir = True

        layout = QVBoxLayout(self)
        layout.setContentsMargins(12, 12, 12, 12)
        layout.setSpacing(8)

        self.lbl_titulo = QLabel("Detalle")
        self.lbl_titulo.setAlignment(Qt.AlignCenter)
        self.lbl_titulo.setFont(QFont("Arial", 13, QFont.Bold))

        zona = QGridLayout()
        self.plot = pg.PlotWidget()
        self.plot.setBackground("#cfcfcf")
        self.plot.showGrid(x=True, y=True, alpha=0.35)
        self.plot.setLabel("left", "Frecuencia", units="Hz")
        self.plot.setLabel("bottom", "Tiempo", units="s")
        self.plot.addLegend(offset=(10, 10))

        self.cursor = pg.InfiniteLine(pos=0, angle=90, movable=True, pen=pg.mkPen(color="#0033cc", width=2))
        self.plot.addItem(self.cursor)
        self.cursor.sigPositionChanged.connect(self.actualizar_cursor)

        self.curvas = []

        self.slider_y = QSlider(Qt.Vertical)
        self.slider_y.setMinimum(10)
        self.slider_y.setMaximum(100)
        self.slider_y.setValue(int(HZ_MAX_GRAFICA))
        self.slider_y.valueChanged.connect(self.actualizar_vista)

        self.slider_t = QSlider(Qt.Horizontal)
        self.slider_t.setMinimum(0)
        self.slider_t.setMaximum(0)
        self.slider_t.setValue(0)
        self.slider_t.valueChanged.connect(self.desactivar_auto_y_actualizar)

        self.slider_x = QSlider(Qt.Horizontal)
        self.slider_x.setMinimum(5)
        self.slider_x.setMaximum(600)
        self.slider_x.setValue(30)
        self.slider_x.valueChanged.connect(self.actualizar_vista)

        self.slider_cursor = QSlider(Qt.Horizontal)
        self.slider_cursor.setMinimum(0)
        self.slider_cursor.setMaximum(0)
        self.slider_cursor.setValue(0)
        self.slider_cursor.valueChanged.connect(self.mover_cursor_desde_slider)

        self.lbl_info = QLabel("Cursor: --")
        self.lbl_info.setAlignment(Qt.AlignCenter)
        self.lbl_info.setFont(QFont("Consolas", 11, QFont.Bold))

        botones = QHBoxLayout()
        self.btn_auto = HMIButton("AUTO SEGUIR ON")
        self.btn_auto.clicked.connect(self.toggle_auto)
        btn_png = HMIButton("CAPTURAR SUBVENTANA PNG")
        btn_png.clicked.connect(self.capturar_subventana)
        botones.addWidget(self.btn_auto)
        botones.addWidget(btn_png)
        botones.addStretch()

        zona.addWidget(self.plot, 0, 0)
        zona.addWidget(self.slider_y, 0, 1)
        zona.addWidget(QLabel("Tiempo / desplazamiento"), 1, 0)
        zona.addWidget(self.slider_t, 2, 0)
        zona.addWidget(QLabel("Ventana X"), 3, 0)
        zona.addWidget(self.slider_x, 4, 0)
        zona.addWidget(QLabel("Cursor"), 5, 0)
        zona.addWidget(self.slider_cursor, 6, 0)

        layout.addWidget(self.lbl_titulo)
        layout.addLayout(zona, 1)
        layout.addWidget(self.lbl_info)
        layout.addLayout(botones)

        self.timer = QTimer(self)
        self.timer.timeout.connect(self.refrescar)
        self.timer.start(PLOT_TIMER_MS)
        self.refrescar()

    def obtener_datos(self):
        return self.parent_hmi.obtener_datos_grafica_control(self.graph_id)

    def desactivar_auto_y_actualizar(self):
        self.auto_seguir = False
        self.btn_auto.setText("AUTO SEGUIR OFF")
        self.actualizar_vista()

    def toggle_auto(self):
        self.auto_seguir = not self.auto_seguir
        self.btn_auto.setText("AUTO SEGUIR ON" if self.auto_seguir else "AUTO SEGUIR OFF")
        self.actualizar_vista()

    def refrescar(self):
        titulo, t, series, nombres, colores = self.obtener_datos()
        self.lbl_titulo.setText(titulo)
        self.plot.clear()
        self.curvas = []
        self.cursor = pg.InfiniteLine(pos=float(self.cursor.value()) if hasattr(self, "cursor") else 0,
                                      angle=90, movable=True, pen=pg.mkPen(color="#0033cc", width=2))
        self.plot.addItem(self.cursor)
        self.cursor.sigPositionChanged.connect(self.actualizar_cursor)

        for y, nombre, color in zip(series, nombres, colores):
            curva = self.plot.plot(t, y, pen=pg.mkPen(color=color, width=2), name=nombre)
            self.curvas.append(curva)

        if len(t) > 0:
            t_max = int(max(t))
            self.slider_t.blockSignals(True)
            self.slider_cursor.blockSignals(True)
            self.slider_t.setMaximum(max(0, t_max))
            self.slider_cursor.setMaximum(max(0, t_max))
            if self.auto_seguir:
                self.slider_t.setValue(t_max)
            self.slider_t.blockSignals(False)
            self.slider_cursor.blockSignals(False)
        self.actualizar_vista()
        self.actualizar_cursor()

    def actualizar_vista(self):
        titulo, t, series, nombres, colores = self.obtener_datos()
        if len(t) < 2:
            return
        ventana_x = self.slider_x.value()
        y_max = self.slider_y.value()
        t_final = t[-1]
        x_max = t_final if self.auto_seguir else min(self.slider_t.value(), t_final)
        x_min = max(0, x_max - ventana_x)
        self.plot.setXRange(x_min, x_max, padding=0.02)
        self.plot.setYRange(0, y_max, padding=0.02)

    def mover_cursor_desde_slider(self):
        self.cursor.setValue(float(self.slider_cursor.value()))
        self.actualizar_cursor()

    def actualizar_cursor(self):
        titulo, t, series, nombres, colores = self.obtener_datos()
        if len(t) < 1:
            self.lbl_info.setText("Cursor: sin datos")
            return
        t_cursor = float(self.cursor.value())
        idx = min(range(len(t)), key=lambda i: abs(t[i] - t_cursor))
        partes = [f"t={t[idx]:.2f} s"]
        for y, nombre in zip(series, nombres):
            if idx < len(y):
                partes.append(f"{nombre}={y[idx]:.3f} Hz")
        if self.graph_id == "sp_vp" and len(series) >= 2:
            err = series[0][idx] - series[1][idx]
            partes.append(f"Error={err:+.3f} Hz")
        self.lbl_info.setText(" | ".join(partes))

    def capturar_subventana(self):
        ruta, _ = QFileDialog.getSaveFileName(self, "Guardar captura", "detalle_grafica.png", "PNG (*.png)")
        if not ruta:
            return
        self.grab().save(ruta)


# ============================================================
# HMI PRINCIPAL
# ============================================================
class HMIPrincipal(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("HMI - M-Duino PowerFlex Encoder")
        self.resize(1320, 780)
        self.setMinimumSize(1120, 700)

        self.serial_port = None
        self.conectado = False
        self.conectando = False
        self.connect_thread = None
        self.connect_worker = None
        self.modo_activo = MODO_NINGUNO
        self.dialogos_graficas = []

        self.id_start_activo = False
        self.id_reversa = False
        self.control_start = False
        self.control_reversa = False
        self.control_estado = "PARADO"
        self.toma_datos = False
        self.visualizacion_pausada = False
        self.auto_escala_id = True

        self.id_esfuerzo_hz = 0.0

        self.control_sp = 0.0
        self.control_vp = 0.0
        self.control_error = 0.0
        self.control_ec = 0.0
        self.control_voltaje = 0.0
        self.control_pwm = 0

        self.pid_kc_text = "0.0000"
        self.pid_ti_text = "0.0000"
        self.pid_td_text = "0.0000"
        self.pid_kc = 0.0
        self.pid_ti = 0.0
        self.pid_td = 0.0
        self.pid_integral = 0.0
        self.pid_last_error = 0.0
        self.pid_last_time = None
        self.pid_last_sent_ec = None
        self.pid_last_send_time = 0.0

        self.encoder_pps = 0.0
        self.encoder_rpm = 0.0
        self.rpm_display = 0.0
        self.encoder_pulsos = 0
        self.encoder_ventana_ms = 0
        self.proceso_hz = 0.0
        self.proceso_hz_raw = 0.0
        self.proceso_hz_filtrado = None

        self.nueva_muestra_control = False
        self.ultimo_tiempo_muestra = 0.0

        self.tiempo_inicio = time.time()
        self.max_muestras = 8000
        self.t_id = deque(maxlen=self.max_muestras)
        self.u_id = deque(maxlen=self.max_muestras)
        self.y_id = deque(maxlen=self.max_muestras)
        self.estado_start_id = deque(maxlen=self.max_muestras)
        self.estado_toma_id = deque(maxlen=self.max_muestras)

        self.t_ctrl = deque(maxlen=self.max_muestras)
        self.sp_ctrl = deque(maxlen=self.max_muestras)
        self.vp_ctrl = deque(maxlen=self.max_muestras)
        self.ec_ctrl = deque(maxlen=self.max_muestras)
        self.err_ctrl = deque(maxlen=self.max_muestras)

        self.stack = QStackedWidget()
        self.setCentralWidget(self.stack)

        self.crear_home()
        self.crear_identificacion()
        self.crear_control()
        self.aplicar_estilo_general()

        self.timer_rapido = QTimer()
        self.timer_rapido.timeout.connect(self.actualizar_sistema_rapido)
        self.timer_rapido.start(FAST_TIMER_MS)

        self.timer_graficas = QTimer()
        self.timer_graficas.timeout.connect(self.actualizar_graficas_control)
        self.timer_graficas.start(PLOT_TIMER_MS)

    # ========================================================
    # ESTILO Y BLOQUEOS
    # ========================================================
    def aplicar_estilo_general(self):
        self.setStyleSheet("""
            QMainWindow, QWidget {
                background-color: #b8b8b8;
                color: #202020;
                font-family: Arial;
            }
            QFrame#panel {
                background-color: #d0d0d0;
                border: 2px solid #8a8a8a;
            }
            QLabel#titulo {
                font-size: 23px;
                font-weight: bold;
            }
            QLabel#seccion {
                font-size: 12px;
                font-weight: bold;
            }
            QComboBox, QLineEdit {
                background-color: #f2f2f2;
                border: 2px solid #777777;
                padding: 6px;
                font-size: 15px;
                font-weight: bold;
            }
            QTextEdit {
                background-color: #e6e6e6;
                color: #202020;
                border: 2px solid #999999;
                font-family: Consolas;
                font-size: 10px;
            }
        """)

    def abrir_identificacion(self):
        if self.modo_activo == MODO_CONTROL:
            QMessageBox.warning(self, "Control activo", "Detenga el control PID antes de entrar a identificación.")
            return
        self.stack.setCurrentIndex(1)

    def abrir_control(self):
        if self.modo_activo == MODO_IDENTIFICACION:
            QMessageBox.warning(self, "Identificación activa", "Detenga identificación antes de entrar a control.")
            return
        self.stack.setCurrentIndex(2)

    def fijar_modo(self, modo):
        self.modo_activo = modo
        self.actualizar_estado_bloqueos()

    def liberar_modo_si_todo_detenido(self):
        if not self.id_start_activo and not self.control_start:
            self.modo_activo = MODO_NINGUNO
        self.actualizar_estado_bloqueos()

    def actualizar_estado_bloqueos(self):
        if hasattr(self, "btn_home_identificacion"):
            self.btn_home_identificacion.setEnabled(self.modo_activo != MODO_CONTROL)
        if hasattr(self, "btn_home_control"):
            self.btn_home_control.setEnabled(self.modo_activo != MODO_IDENTIFICACION)
        for nombre in ["label_modo_global", "label_modo_global_id", "label_modo_global_ctrl"]:
            if hasattr(self, nombre):
                getattr(self, nombre).setText(f"Modo activo: {self.modo_activo}")

    # ========================================================
    # CONVERSIÓN
    # ========================================================
    def calcular_hz_proceso_desde_rpm(self, rpm_cruda):
        hz_raw = (rpm_cruda * HZ_NOMINAL) / RPM_NOMINAL_60HZ
        self.proceso_hz_raw = hz_raw
        hz_corregido = (hz_raw * CAL_HZ_SCALE) + CAL_HZ_OFFSET
        hz_corregido = max(0.0, min(HZ_MAX_GRAFICA, hz_corregido))
        if self.proceso_hz_filtrado is None:
            self.proceso_hz_filtrado = hz_corregido
        else:
            self.proceso_hz_filtrado = FILTRO_ALPHA_HZ * hz_corregido + (1.0 - FILTRO_ALPHA_HZ) * self.proceso_hz_filtrado
        return self.proceso_hz_filtrado

    def actualizar_rpm_display(self):
        self.rpm_display = self.proceso_hz * RPM_POR_HZ_DISPLAY

    # ========================================================
    # CREACIÓN UI
    # ========================================================
    def crear_home(self):
        page = QWidget()
        layout = QVBoxLayout(page)
        layout.setContentsMargins(20, 20, 20, 20)
        layout.setSpacing(14)

        titulo = QLabel("SISTEMA HMI")
        titulo.setObjectName("titulo")
        titulo.setAlignment(Qt.AlignCenter)
        layout.addWidget(titulo)

        self.label_modo_global = QLabel(f"Modo activo: {self.modo_activo}")
        self.label_modo_global.setAlignment(Qt.AlignCenter)
        self.label_modo_global.setFont(QFont("Arial", 11, QFont.Bold))
        layout.addWidget(self.label_modo_global)

        cuerpo = QHBoxLayout()
        cuerpo.setSpacing(18)

        panel_practicas = QFrame()
        panel_practicas.setObjectName("panel")
        panel_practicas.setFixedWidth(390)
        lp = QVBoxLayout(panel_practicas)
        lp.setContentsMargins(30, 30, 30, 30)
        lp.setSpacing(20)

        lbl_practicas = QLabel("SELECCIÓN DE PRÁCTICA")
        lbl_practicas.setObjectName("seccion")
        lbl_practicas.setAlignment(Qt.AlignCenter)

        self.btn_home_identificacion = HMIButton("PRÁCTICA DE IDENTIFICACIÓN")
        self.btn_home_identificacion.setMinimumHeight(80)
        self.btn_home_identificacion.clicked.connect(self.abrir_identificacion)

        self.btn_home_control = HMIButton("PRÁCTICA DE CONTROL")
        self.btn_home_control.setMinimumHeight(80)
        self.btn_home_control.clicked.connect(self.abrir_control)

        lp.addWidget(lbl_practicas)
        lp.addWidget(self.btn_home_identificacion)
        lp.addWidget(self.btn_home_control)
        lp.addStretch()

        panel_conexion = QFrame()
        panel_conexion.setObjectName("panel")
        panel_conexion.setFixedWidth(380)
        lc = QVBoxLayout(panel_conexion)
        lc.setContentsMargins(25, 25, 25, 25)
        lc.setSpacing(14)

        lbl_conexion = QLabel("CONEXIÓN USB M-DUINO")
        lbl_conexion.setObjectName("seccion")
        lbl_conexion.setAlignment(Qt.AlignCenter)

        self.combo_puertos = QComboBox()
        self.actualizar_puertos()

        btn_actualizar = HMIButton("ACTUALIZAR PUERTOS")
        btn_actualizar.clicked.connect(self.actualizar_puertos)

        self.btn_conectar = HMIButton("CONECTAR USB")
        self.btn_conectar.clicked.connect(self.toggle_conexion_usb)

        fila_com = QHBoxLayout()
        self.piloto_com = PilotLight(22)
        fila_com.addWidget(QLabel("Estado comunicación"))
        fila_com.addStretch()
        fila_com.addWidget(self.piloto_com)

        lc.addWidget(lbl_conexion)
        lc.addWidget(self.combo_puertos)
        lc.addWidget(btn_actualizar)
        lc.addWidget(self.btn_conectar)
        lc.addLayout(fila_com)
        lc.addWidget(QLabel(f"Velocidad: {BAUDRATE} baudios"))
        lc.addStretch()

        cuerpo.addWidget(panel_practicas)
        cuerpo.addWidget(panel_conexion)
        cuerpo.addStretch()
        layout.addLayout(cuerpo)

        lbl_log = QLabel("CONSOLA DE EVENTOS")
        lbl_log.setObjectName("seccion")
        self.log_eventos = QTextEdit()
        self.log_eventos.setReadOnly(True)
        self.log_eventos.setMinimumHeight(190)
        self.log_eventos.document().setMaximumBlockCount(MAX_LOG_LINES)
        layout.addWidget(lbl_log)
        layout.addWidget(self.log_eventos)

        self.stack.addWidget(page)

    def crear_identificacion(self):
        page = QWidget()
        main = QVBoxLayout(page)
        main.setContentsMargins(10, 10, 10, 10)
        main.setSpacing(8)
        main.addWidget(self.crear_barra_superior("IDENTIFICACIÓN - Display", "Solo visualización / modelo", 0))

        self.label_modo_global_id = QLabel(f"Modo activo: {self.modo_activo}")
        self.label_modo_global_id.setAlignment(Qt.AlignCenter)
        self.label_modo_global_id.setFont(QFont("Arial", 10, QFont.Bold))
        main.addWidget(self.label_modo_global_id)

        cuerpo = QHBoxLayout()
        cuerpo.setSpacing(12)
        cuerpo.addWidget(self.panel_id_izq(), 0)
        cuerpo.addWidget(self.panel_id_centro(), 1)
        cuerpo.addWidget(self.panel_id_der(), 0)
        main.addLayout(cuerpo, 1)
        self.stack.addWidget(page)

    def panel_id_izq(self):
        panel = QFrame()
        panel.setObjectName("panel")
        panel.setFixedWidth(230)
        layout = QVBoxLayout(panel)
        layout.setContentsMargins(14, 14, 14, 14)
        layout.setSpacing(10)

        lbl = QLabel("OPERACIÓN")
        lbl.setObjectName("seccion")

        self.btn_giro = HMIButton("CAMBIO GIRO\nDE CAMPO")
        self.btn_giro.clicked.connect(self.toggle_giro_campo)
        fila_giro = self.fila_piloto("Giro campo", "giro")

        self.btn_toma = HMIButton("ACTIVAR\nTOMA DE DATOS")
        self.btn_toma.clicked.connect(self.toggle_toma_datos)
        fila_toma = self.fila_piloto("Toma datos", "toma")

        self.btn_start_id = HMIButton("START / STOP\nIDENTIFICACIÓN")
        self.btn_start_id.setMinimumHeight(58)
        self.btn_start_id.clicked.connect(self.toggle_start_stop_id)
        fila_start = self.fila_piloto("Marcha ID", "start")

        btn_limpiar = HMIButton("LIMPIAR GRÁFICA")
        btn_limpiar.clicked.connect(self.limpiar_grafica_id)

        btn_pausar = HMIButton("PAUSAR / REANUDAR\nVISUALIZACIÓN")
        btn_pausar.clicked.connect(self.toggle_pausa_visual)

        btn_guardar = HMIButton("GUARDAR HISTÓRICO\nCSV")
        btn_guardar.clicked.connect(self.guardar_csv_id)

        btn_png = HMIButton("CAPTURAR GRÁFICA\nPNG")
        btn_png.clicked.connect(lambda: self.guardar_png(self.plot_id))

        layout.addWidget(lbl)
        layout.addWidget(self.btn_giro)
        layout.addLayout(fila_giro)
        layout.addWidget(self.btn_toma)
        layout.addLayout(fila_toma)
        layout.addWidget(self.btn_start_id)
        layout.addLayout(fila_start)
        layout.addWidget(self.separador())
        layout.addWidget(btn_limpiar)
        layout.addWidget(btn_pausar)
        layout.addWidget(btn_guardar)
        layout.addWidget(btn_png)
        layout.addStretch()
        return panel

    def panel_id_centro(self):
        panel = QFrame()
        panel.setObjectName("panel")
        layout = QVBoxLayout(panel)
        layout.setContentsMargins(12, 12, 12, 12)

        titulo = QLabel("Tendencia de identificación")
        titulo.setAlignment(Qt.AlignCenter)
        titulo.setFont(QFont("Arial", 12, QFont.Bold))

        self.plot_id = pg.PlotWidget()
        self.plot_id.setBackground("#cfcfcf")
        self.plot_id.showGrid(x=True, y=True, alpha=0.35)
        self.plot_id.setLabel("left", "Frecuencia", units="Hz")
        self.plot_id.setLabel("bottom", "Tiempo", units="s")
        self.plot_id.addLegend(offset=(10, 10))
        self.plot_id.setMouseEnabled(x=True, y=True)
        self.plot_id.setYRange(0, HZ_MAX_GRAFICA)

        self.curva_u_id = self.plot_id.plot([], [], pen=pg.mkPen(color="#202020", width=2), name="Esfuerzo de control (Hz)")
        self.curva_y_id = self.plot_id.plot([], [], pen=pg.mkPen(color="#c00000", width=2), name="Variable proceso (Hz)")

        self.cursor_id = pg.InfiniteLine(pos=0, angle=90, movable=True, pen=pg.mkPen(color="#0033cc", width=2))
        self.plot_id.addItem(self.cursor_id)
        self.cursor_id.sigPositionChanged.connect(self.actualizar_cursor_id)

        self.slider_y_id = QSlider(Qt.Vertical)
        self.slider_y_id.setMinimum(10)
        self.slider_y_id.setMaximum(100)
        self.slider_y_id.setValue(int(HZ_MAX_GRAFICA))
        self.slider_y_id.valueChanged.connect(self.aplicar_sliders_id)

        self.slider_tiempo_id = QSlider(Qt.Horizontal)
        self.slider_tiempo_id.setMinimum(0)
        self.slider_tiempo_id.setMaximum(0)
        self.slider_tiempo_id.valueChanged.connect(self.aplicar_sliders_id)

        self.slider_x_id = QSlider(Qt.Horizontal)
        self.slider_x_id.setMinimum(5)
        self.slider_x_id.setMaximum(300)
        self.slider_x_id.setValue(30)
        self.slider_x_id.valueChanged.connect(self.aplicar_sliders_id)

        self.label_slider_info_id = QLabel("X: 30 s | Y: 65 Hz | Tiempo: actual")
        self.label_slider_info_id.setAlignment(Qt.AlignCenter)

        zona = QGridLayout()
        zona.addWidget(QLabel("Y"), 0, 1)
        zona.addWidget(self.plot_id, 1, 0)
        zona.addWidget(self.slider_y_id, 1, 1)
        zona.addWidget(QLabel("Tiempo / desplazamiento"), 2, 0)
        zona.addWidget(self.slider_tiempo_id, 3, 0)
        zona.addWidget(QLabel("Ventana X"), 4, 0)
        zona.addWidget(self.slider_x_id, 5, 0)
        zona.addWidget(self.label_slider_info_id, 6, 0)

        layout.addWidget(titulo)
        layout.addLayout(zona)
        return panel

    def panel_id_der(self):
        panel = QFrame()
        panel.setObjectName("panel")
        panel.setFixedWidth(330)
        layout = QVBoxLayout(panel)
        layout.setContentsMargins(14, 14, 14, 14)
        layout.setSpacing(8)

        titulo = QLabel("VARIABLES DEL VARIADOR")
        titulo.setObjectName("seccion")
        titulo.setAlignment(Qt.AlignCenter)

        lbl = QLabel("ESFUERZO DE CONTROL")
        lbl.setAlignment(Qt.AlignCenter)
        lbl.setFont(QFont("Arial", 10, QFont.Bold))

        self.input_frecuencia_id = QLineEdit("0.00")
        self.input_frecuencia_id.setAlignment(Qt.AlignCenter)
        self.input_frecuencia_id.setValidator(crear_validador_double(0.0, 60.0, 4))
        self.input_frecuencia_id.returnPressed.connect(self.aplicar_frecuencia_id)

        btn_aplicar = HMIButton("APLICAR FRECUENCIA")
        btn_aplicar.clicked.connect(self.aplicar_frecuencia_id)

        self.box_esfuerzo_id = ValueBox("ESFUERZO", "00.00", "Hz", dark=True)
        self.box_frec_entrada_id = ValueBox("REFERENCIA", "00.00", "Hz")
        self.box_frec_leida_id = ValueBox("FREC. CALC", "00.00", "Hz")
        self.box_error_id = ValueBox("RPM CALC", "00.00", "RPM")
        self.box_modo_id = ValueBox("MODO", "DETENIDO", "")

        self.box_cursor_t = ValueBox("CURSOR T", "00.00", "s")
        self.box_cursor_u = ValueBox("CURSOR ESF.", "00.00", "Hz")
        self.box_cursor_y = ValueBox("CURSOR PROC.", "00.00", "Hz")
        self.box_cursor_rpm = ValueBox("CURSOR RPM", "00.00", "RPM")

        self.btn_auto_id = HMIButton("AUTO ESCALA ON")
        self.btn_auto_id.clicked.connect(self.toggle_auto_escala_id)

        btn_ver_todo = HMIButton("VER TODO X")
        btn_ver_todo.clicked.connect(self.ver_todo_x_id)

        layout.addWidget(titulo)
        layout.addWidget(lbl)
        layout.addWidget(self.input_frecuencia_id)
        layout.addWidget(btn_aplicar)
        layout.addWidget(self.box_esfuerzo_id)
        layout.addWidget(self.box_frec_entrada_id)
        layout.addWidget(self.box_frec_leida_id)
        layout.addWidget(self.box_error_id)
        layout.addWidget(self.box_modo_id)
        layout.addWidget(self.separador())
        layout.addWidget(QLabel("LECTURA EN CURSOR"))
        layout.addWidget(self.box_cursor_t)
        layout.addWidget(self.box_cursor_u)
        layout.addWidget(self.box_cursor_y)
        layout.addWidget(self.box_cursor_rpm)
        layout.addWidget(self.separador())
        layout.addWidget(QLabel("AJUSTES DE GRÁFICA"))
        layout.addWidget(self.btn_auto_id)
        layout.addWidget(btn_ver_todo)
        layout.addStretch()
        return panel

    def crear_control(self):
        page = QWidget()
        main = QVBoxLayout(page)
        main.setContentsMargins(10, 10, 10, 10)
        main.setSpacing(8)
        main.addWidget(self.crear_barra_superior("CONTROL - Display", "Lazo PID: SP, VP y EC", 0))

        self.label_modo_global_ctrl = QLabel(f"Modo activo: {self.modo_activo}")
        self.label_modo_global_ctrl.setAlignment(Qt.AlignCenter)
        self.label_modo_global_ctrl.setFont(QFont("Arial", 10, QFont.Bold))
        main.addWidget(self.label_modo_global_ctrl)

        grid = QGridLayout()
        grid.setSpacing(12)
        grid.addWidget(self.panel_control_graficas(), 0, 0, 1, 2)
        grid.addWidget(self.panel_control_variables(), 0, 2, 2, 1)
        grid.addWidget(self.panel_motor_control(), 1, 0)
        grid.addWidget(self.panel_planta_control(), 1, 1)
        grid.setColumnStretch(0, 1)
        grid.setColumnStretch(1, 1)
        grid.setColumnStretch(2, 0)
        grid.setRowStretch(0, 1)
        grid.setRowStretch(1, 1)
        main.addLayout(grid, 1)
        self.stack.addWidget(page)

    def panel_control_graficas(self):
        panel = QFrame()
        panel.setObjectName("panel")
        layout = QGridLayout(panel)
        layout.setContentsMargins(12, 12, 12, 12)
        layout.setSpacing(10)

        lbl1 = QLabel("SEGUIMIENTO: SP vs VP (Hz) - clic para ampliar")
        lbl1.setAlignment(Qt.AlignCenter)
        lbl1.setFont(QFont("Arial", 10, QFont.Bold))
        self.plot_sp_vp = ClickablePlot("sp_vp")
        self.config_plot(self.plot_sp_vp, "Hz", 0, HZ_MAX_GRAFICA)
        self.plot_sp_vp.addLegend(offset=(10, 10))
        self.plot_sp_vp.clicked_plot.connect(self.abrir_grafica_control)
        self.curva_sp = self.plot_sp_vp.plot([], [], pen=pg.mkPen(color="#202020", width=2), name="SP")
        self.curva_vp = self.plot_sp_vp.plot([], [], pen=pg.mkPen(color="#c00000", width=2), name="VP")

        lbl2 = QLabel("ESFUERZO DE CONTROL EC (Hz) - clic para ampliar")
        lbl2.setAlignment(Qt.AlignCenter)
        lbl2.setFont(QFont("Arial", 10, QFont.Bold))
        self.plot_ec = ClickablePlot("ec")
        self.config_plot(self.plot_ec, "Hz", 0, HZ_MAX_GRAFICA)
        self.plot_ec.clicked_plot.connect(self.abrir_grafica_control)
        self.curva_ec_ctrl = self.plot_ec.plot([], [], pen=pg.mkPen(color="#0033cc", width=2))

        layout.addWidget(lbl1, 0, 0)
        layout.addWidget(lbl2, 0, 1)
        layout.addWidget(self.plot_sp_vp, 1, 0)
        layout.addWidget(self.plot_ec, 1, 1)
        return panel

    def panel_motor_control(self):
        panel = QFrame()
        panel.setObjectName("panel")
        layout = QGridLayout(panel)
        layout.setContentsMargins(14, 14, 14, 14)
        layout.setSpacing(8)

        titulo = QLabel("OPERACIÓN DEL VFD MANIPULADO")
        titulo.setAlignment(Qt.AlignCenter)
        titulo.setFont(QFont("Arial", 11, QFont.Bold))

        motor_visual = QLabel("VFD1\nMANIPULADO")
        motor_visual.setAlignment(Qt.AlignCenter)
        motor_visual.setFont(QFont("Consolas", 16, QFont.Bold))
        motor_visual.setFixedSize(135, 95)
        motor_visual.setStyleSheet("""
            QLabel {
                background-color: #101050;
                color: white;
                border-radius: 20px;
                border: 2px solid #202020;
                padding: 8px;
            }
        """)

        self.btn_control_start = HMIButton("START / STOP PID")
        self.btn_control_start.clicked.connect(self.toggle_control_start)
        self.btn_control_reversa = HMIButton("REVERSA VFD1")
        self.btn_control_reversa.clicked.connect(self.toggle_control_reversa)

        self.piloto_control_start = PilotLight(20)
        self.piloto_control_reversa = PilotLight(20)

        btn_captura_ventana = HMIButton("CAPTURAR TODA\nLA VENTANA PNG")
        btn_captura_ventana.clicked.connect(self.capturar_ventana_completa)

        layout.addWidget(titulo, 0, 0, 1, 4)
        layout.addWidget(motor_visual, 1, 0, 3, 1)
        layout.addWidget(self.btn_control_start, 1, 1)
        layout.addWidget(self.piloto_control_start, 1, 2)
        layout.addWidget(self.btn_control_reversa, 2, 1)
        layout.addWidget(self.piloto_control_reversa, 2, 2)
        layout.addWidget(btn_captura_ventana, 3, 1, 1, 2)
        layout.addWidget(QLabel("El disturbio se aplica manualmente en tablero con VFD2/carga."), 4, 0, 1, 4)
        return panel

    def panel_planta_control(self):
        panel = QFrame()
        panel.setObjectName("panel")
        layout = QGridLayout(panel)
        layout.setContentsMargins(14, 14, 14, 14)
        layout.setSpacing(10)

        titulo = QLabel("PLANTA: VP FRECUENCIA CALCULADA (Hz) - clic para ampliar")
        titulo.setAlignment(Qt.AlignCenter)
        titulo.setFont(QFont("Arial", 12, QFont.Bold))
        self.plot_planta = ClickablePlot("planta")
        self.config_plot(self.plot_planta, "Hz", 0, HZ_MAX_GRAFICA)
        self.plot_planta.clicked_plot.connect(self.abrir_grafica_control)
        self.curva_planta = self.plot_planta.plot([], [], pen=pg.mkPen(color="#202020", width=2))

        layout.addWidget(titulo, 0, 0)
        layout.addWidget(self.plot_planta, 1, 0)
        return panel

    def panel_control_variables(self):
        panel = QFrame()
        panel.setObjectName("panel")
        panel.setFixedWidth(350)
        layout = QVBoxLayout(panel)
        layout.setContentsMargins(14, 14, 14, 14)
        layout.setSpacing(8)

        titulo = QLabel("CONTROL PID")
        titulo.setObjectName("seccion")
        titulo.setAlignment(Qt.AlignCenter)

        self.input_sp_ctrl = QLineEdit("0.00")
        self.input_sp_ctrl.setAlignment(Qt.AlignCenter)
        self.input_sp_ctrl.setValidator(crear_validador_double(0.0, 60.0, 4))
        self.input_sp_ctrl.returnPressed.connect(self.aplicar_setpoint_control)

        btn_sp = HMIButton("APLICAR SETPOINT")
        btn_sp.clicked.connect(self.aplicar_setpoint_control)

        self.box_sp_ctrl = ValueBox("SP", "00.00", "Hz", dark=True)
        self.box_vp_ctrl = ValueBox("VP", "00.00", "Hz")
        self.box_error_ctrl = ValueBox("ERROR", "00.00", "Hz")
        self.box_ec_ctrl = ValueBox("EC SAT", "00.00", "Hz")
        self.box_volt_ctrl = ValueBox("SALIDA 0-10V", "00.00", "V")
        self.box_rpm_ctrl = ValueBox("RPM CALC", "00.00", "RPM")
        self.box_estado_ctrl = ValueBox("ESTADO", "PARADO", "")

        self.box_pid = ClickableValueBox("PID", "Kc=0.0000 | Ti=0.0000 | Td=0.0000", "")
        self.box_pid.clicked.connect(self.abrir_dialogo_pid)

        layout.addWidget(titulo)
        layout.addWidget(QLabel("SETPOINT DEL LAZO"))
        layout.addWidget(self.input_sp_ctrl)
        layout.addWidget(btn_sp)
        layout.addWidget(self.box_sp_ctrl)
        layout.addWidget(self.box_vp_ctrl)
        layout.addWidget(self.box_error_ctrl)
        layout.addWidget(self.box_ec_ctrl)
        layout.addWidget(self.box_volt_ctrl)
        layout.addWidget(self.box_rpm_ctrl)
        layout.addWidget(self.box_estado_ctrl)
        layout.addWidget(self.separador())
        layout.addWidget(QLabel("PARÁMETROS PID"))
        layout.addWidget(self.box_pid)
        layout.addStretch()
        return panel

    # ========================================================
    # UTILIDADES UI
    # ========================================================
    def crear_barra_superior(self, izquierda, derecha, home_index):
        barra = QFrame()
        barra.setFixedHeight(42)
        barra.setStyleSheet("background-color: #909090; border: 1px solid #666666;")
        layout = QHBoxLayout(barra)
        layout.setContentsMargins(12, 2, 12, 2)

        btn_home = HMIButton("HOME")
        btn_home.setFixedWidth(110)
        btn_home.clicked.connect(lambda: self.stack.setCurrentIndex(home_index))

        lbl_izq = QLabel(izquierda)
        lbl_izq.setFont(QFont("Arial", 11, QFont.Bold))
        lbl_der = QLabel(derecha)
        lbl_der.setFont(QFont("Arial", 12))
        lbl_der.setStyleSheet("font-style: italic;")

        layout.addWidget(btn_home)
        layout.addWidget(lbl_izq)
        layout.addStretch()
        layout.addWidget(lbl_der)
        return barra

    def fila_piloto(self, texto, nombre):
        fila = QHBoxLayout()
        label = QLabel(texto)
        label.setFont(QFont("Arial", 9))
        piloto = PilotLight(22)
        if nombre == "giro":
            self.piloto_giro = piloto
        elif nombre == "toma":
            self.piloto_toma = piloto
        elif nombre == "start":
            self.piloto_start = piloto
        fila.addWidget(label)
        fila.addStretch()
        fila.addWidget(piloto)
        return fila

    def separador(self):
        linea = QFrame()
        linea.setFrameShape(QFrame.HLine)
        linea.setFrameShadow(QFrame.Sunken)
        return linea

    def config_plot(self, plot, unidad, ymin, ymax):
        plot.setBackground("#cfcfcf")
        plot.showGrid(x=True, y=True, alpha=0.35)
        plot.setLabel("left", unidad)
        plot.setLabel("bottom", "Tiempo", units="s")
        plot.setMouseEnabled(x=True, y=True)
        plot.setYRange(ymin, ymax)
        plot.setMinimumHeight(190)

    def registrar_evento(self, texto):
        hora = time.strftime("%H:%M:%S")
        if hasattr(self, "log_eventos"):
            self.log_eventos.append(f"[{hora}] {texto}")

    def actualizar_puertos(self):
        if not hasattr(self, "combo_puertos"):
            return
        self.combo_puertos.clear()
        for puerto in serial.tools.list_ports.comports():
            self.combo_puertos.addItem(puerto.device)
        if self.combo_puertos.count() == 0:
            self.combo_puertos.addItem("SIN PUERTO")

    def decimar_datos(self, t, *series):
        n = len(t)
        if n <= MAX_PLOT_POINTS:
            return (t, *series)
        paso = max(1, n // MAX_PLOT_POINTS)
        return (t[::paso], *[s[::paso] for s in series])

    # ========================================================
    # GRÁFICAS DETALLE CONTROL
    # ========================================================
    def abrir_grafica_control(self, graph_id):
        dialogo = GraphDialog(self, graph_id)
        self.dialogos_graficas.append(dialogo)
        dialogo.finished.connect(lambda _: self.dialogos_graficas.remove(dialogo) if dialogo in self.dialogos_graficas else None)
        dialogo.show()

    def obtener_datos_grafica_control(self, graph_id):
        t = list(self.t_ctrl)
        sp = list(self.sp_ctrl)
        vp = list(self.vp_ctrl)
        ec = list(self.ec_ctrl)
        if graph_id == "sp_vp":
            return "SEGUIMIENTO SP vs VP", t, [sp, vp], ["SP", "VP"], ["#202020", "#c00000"]
        if graph_id == "ec":
            return "ESFUERZO DE CONTROL EC", t, [ec], ["EC"], ["#0033cc"]
        return "VARIABLE DE PROCESO VP", t, [vp], ["VP"], ["#202020"]

    def capturar_ventana_completa(self):
        ruta, _ = QFileDialog.getSaveFileName(self, "Guardar captura de ventana", "captura_hmi_control.png", "PNG (*.png)")
        if not ruta:
            return
        self.grab().save(ruta)
        self.registrar_evento(f"Captura de ventana guardada: {ruta}")

    # ========================================================
    # COMUNICACIÓN USB
    # ========================================================
    def toggle_conexion_usb(self):
        if self.conectando:
            return
        if self.conectado:
            self.desconectar_usb()
            return
        puerto = self.combo_puertos.currentText()
        if puerto == "SIN PUERTO":
            QMessageBox.warning(self, "Puerto USB", "No hay puerto serial disponible.")
            return

        self.conectando = True
        self.btn_conectar.setEnabled(False)
        self.btn_conectar.setText("CONECTANDO...")
        self.piloto_com.set_state(False)

        self.connect_thread = QThread()
        self.connect_worker = SerialConnectWorker(puerto, BAUDRATE)
        self.connect_worker.moveToThread(self.connect_thread)
        self.connect_thread.started.connect(self.connect_worker.run)
        self.connect_worker.log.connect(self.registrar_evento)
        self.connect_worker.finished.connect(self.finalizar_conexion_usb)
        self.connect_worker.finished.connect(self.connect_thread.quit)
        self.connect_worker.finished.connect(self.connect_worker.deleteLater)
        self.connect_thread.finished.connect(self.connect_thread.deleteLater)
        self.connect_thread.start()

    def finalizar_conexion_usb(self, ok, mensaje, serial_obj):
        self.conectando = False
        self.btn_conectar.setEnabled(True)
        if ok:
            self.serial_port = serial_obj
            self.conectado = True
            self.piloto_com.set_state(True, "green")
            self.btn_conectar.setText("DESCONECTAR USB")
            self.registrar_evento(mensaje)
        else:
            self.serial_port = None
            self.conectado = False
            self.piloto_com.set_state(False)
            self.btn_conectar.setText("CONECTAR USB")
            self.registrar_evento(f"ERROR conexión USB: {mensaje}")
            QMessageBox.critical(self, "Error de comunicación USB", mensaje)

    def desconectar_usb(self):
        try:
            if self.serial_port and self.serial_port.is_open:
                self.serial_port.close()
        except Exception as e:
            self.registrar_evento(f"Advertencia al cerrar puerto: {e}")
        self.serial_port = None
        self.conectado = False
        self.piloto_com.set_state(False)
        self.btn_conectar.setText("CONECTAR USB")
        self.registrar_evento("Comunicación USB desconectada.")

    def enviar_usb(self, comando, registrar=True):
        if not self.conectado or self.serial_port is None:
            if registrar:
                self.registrar_evento(f"USB no conectado. Comando no enviado: {comando}")
            return False
        try:
            if self.serial_port.is_open:
                self.serial_port.write((comando + "\n").encode("utf-8"))
                if registrar:
                    self.registrar_evento(f"TX USB: {comando}")
                return True
        except Exception as e:
            QMessageBox.critical(self, "Error USB", f"No se pudo enviar el comando.\n\n{e}")
            self.registrar_evento(f"ERROR TX USB: {e}")
        return False

    def leer_serial_usb(self):
        if not self.conectado or self.serial_port is None:
            return
        try:
            lineas_leidas = 0
            while self.serial_port.in_waiting > 0 and lineas_leidas < MAX_SERIAL_LINES_PER_TICK:
                linea = self.serial_port.readline().decode("utf-8", errors="ignore").strip()
                if linea:
                    self.procesar_linea_mduino(linea)
                lineas_leidas += 1
            if self.serial_port.in_waiting > 4096:
                self.serial_port.reset_input_buffer()
                self.registrar_evento("Advertencia: buffer serial limpiado por acumulación de datos.")
        except Exception as e:
            self.registrar_evento(f"ERROR lectura USB: {e}")

    def procesar_linea_mduino(self, linea):
        if linea.startswith("ENC,"):
            partes = linea.split(",")
            if len(partes) >= 5:
                try:
                    pps = float(partes[1])
                    rpm_cruda = float(partes[2])
                    pulsos = int(float(partes[3]))
                    ventana_ms = int(float(partes[4]))
                    self.actualizar_medicion_encoder(pps, rpm_cruda, pulsos, ventana_ms)
                    return
                except Exception as e:
                    self.registrar_evento(f"ERROR procesando ENC: {e}")
                    return

        if linea.startswith("STAT,"):
            partes = linea.split(",")
            if len(partes) >= 13:
                try:
                    ref_hz = float(partes[1])
                    pwm = int(float(partes[2]))
                    voltaje = float(partes[3])
                    estado = partes[4]
                    marcha = int(float(partes[5]))
                    reversa = int(float(partes[6]))
                    kc = float(partes[8])
                    ti = float(partes[9])
                    td = float(partes[10])
                    pps = float(partes[11])
                    rpm_cruda = float(partes[12])

                    if self.modo_activo == MODO_CONTROL:
                        self.control_ec = ref_hz
                        self.control_pwm = pwm
                        self.control_voltaje = voltaje
                        self.control_estado = estado
                        self.control_reversa = bool(reversa)
                        # No sobrescribo texto PID si viene en formato raro; solo actualizo numérico.
                        self.pid_kc = kc
                        self.pid_ti = ti
                        self.pid_td = td
                    elif self.modo_activo == MODO_IDENTIFICACION:
                        self.id_reversa = bool(reversa)
                        self.id_start_activo = bool(marcha)

                    self.actualizar_medicion_encoder(pps, rpm_cruda, self.encoder_pulsos, self.encoder_ventana_ms, agregar_historico=False)
                    self.actualizar_pilotos_control()
                    return
                except Exception as e:
                    self.registrar_evento(f"ERROR procesando STAT: {e}")
                    return

        if linea.startswith(("ACK", "ERR", "READY", "PONG")):
            if not linea.startswith("ACK,FREQ"):
                self.registrar_evento(f"RX USB: {linea}")
        else:
            self.registrar_evento(f"RX USB desconocido: {linea}")

    def actualizar_medicion_encoder(self, pps, rpm_cruda, pulsos, ventana_ms, agregar_historico=True):
        self.encoder_pps = pps
        self.encoder_rpm = rpm_cruda
        self.encoder_pulsos = pulsos
        self.encoder_ventana_ms = ventana_ms
        self.proceso_hz = self.calcular_hz_proceso_desde_rpm(rpm_cruda)
        self.actualizar_rpm_display()
        t = time.time() - self.tiempo_inicio

        if self.modo_activo == MODO_IDENTIFICACION:
            if self.id_start_activo or self.toma_datos:
                self.t_id.append(t)
                self.u_id.append(self.id_esfuerzo_hz)
                self.y_id.append(self.proceso_hz)
                self.estado_start_id.append(1 if self.id_start_activo else 0)
                self.estado_toma_id.append(1 if self.toma_datos else 0)
                self.actualizar_slider_tiempo_id()
                if not self.visualizacion_pausada:
                    self.actualizar_grafica_id()
                self.actualizar_cursor_id()

        elif self.modo_activo == MODO_CONTROL:
            self.control_vp = self.proceso_hz
            self.control_error = self.control_sp - self.control_vp
            self.nueva_muestra_control = True
            self.ultimo_tiempo_muestra = time.time()
            if agregar_historico:
                self.t_ctrl.append(t)
                self.sp_ctrl.append(self.control_sp)
                self.vp_ctrl.append(self.control_vp)
                self.ec_ctrl.append(self.control_ec)
                self.err_ctrl.append(self.control_error)

        self.actualizar_valores_control()

    # ========================================================
    # PID
    # ========================================================
    def calcular_pid(self):
        if self.modo_activo != MODO_CONTROL or not self.control_start:
            return
        ahora = time.time()
        if self.pid_last_time is None:
            self.pid_last_time = ahora
            self.pid_last_error = self.control_error
            self.control_ec = max(FRECUENCIA_MIN, min(FRECUENCIA_MAX, self.control_sp))
            self.control_voltaje = self.control_ec * 10.0 / 60.0
            self.enviar_ec_si_corresponde(force=True)
            return

        dt = ahora - self.pid_last_time
        if dt <= 0.0:
            return
        error = self.control_sp - self.control_vp
        integral_anterior = self.pid_integral
        self.pid_integral += error * dt
        derivada = (error - self.pid_last_error) / dt
        termino_i = (self.pid_integral / self.pid_ti) if self.pid_ti > 0 else 0.0
        termino_d = self.pid_td * derivada if self.pid_td > 0 else 0.0
        ec_sin_saturar = self.control_sp + self.pid_kc * (error + termino_i + termino_d)
        ec_saturado = max(FRECUENCIA_MIN, min(FRECUENCIA_MAX, ec_sin_saturar))
        if ec_saturado != ec_sin_saturar:
            if (ec_sin_saturar > FRECUENCIA_MAX and error > 0) or (ec_sin_saturar < FRECUENCIA_MIN and error < 0):
                self.pid_integral = integral_anterior
        self.control_ec = ec_saturado
        self.control_voltaje = self.control_ec * 10.0 / 60.0
        self.control_pwm = int((self.control_ec / 60.0) * 255.0)
        self.pid_last_error = error
        self.pid_last_time = ahora
        self.enviar_ec_si_corresponde()

    def enviar_ec_si_corresponde(self, force=False):
        ahora = time.time()
        delta = 999.0 if self.pid_last_sent_ec is None else abs(self.control_ec - self.pid_last_sent_ec)
        if force or (ahora - self.pid_last_send_time >= PID_SEND_PERIOD_S and delta >= PID_SEND_DELTA_HZ):
            if self.enviar_usb(f"CTRL_REF,{self.control_ec:.4f}", registrar=False):
                self.pid_last_sent_ec = self.control_ec
                self.pid_last_send_time = ahora

    def reiniciar_pid(self):
        self.pid_integral = 0.0
        self.pid_last_error = self.control_sp - self.control_vp
        self.pid_last_time = None
        self.pid_last_sent_ec = None
        self.pid_last_send_time = 0.0

    # ========================================================
    # ACCIONES
    # ========================================================
    def abrir_dialogo_pid(self):
        if self.modo_activo == MODO_IDENTIFICACION:
            QMessageBox.warning(self, "Identificación activa", "No puede modificar/controlar PID mientras identificación está activa.")
            return
        dialogo = PIDDialog(self.pid_kc_text, self.pid_ti_text, self.pid_td_text, self)
        if dialogo.exec() == QDialog.Accepted:
            self.pid_kc_text = dialogo.kc_text
            self.pid_ti_text = dialogo.ti_text
            self.pid_td_text = dialogo.td_text
            self.pid_kc = dialogo.kc
            self.pid_ti = dialogo.ti
            self.pid_td = dialogo.td
            self.actualizar_valores_control()
            self.reiniciar_pid()
            # Se envía tal como fue escrito, conservando decimales y punto decimal.
            self.enviar_usb(f"PID,{self.pid_kc_text},{self.pid_ti_text},{self.pid_td_text}")

    def toggle_giro_campo(self):
        if self.modo_activo == MODO_CONTROL:
            QMessageBox.warning(self, "Control activo", "Detenga control antes de cambiar giro desde identificación.")
            return
        self.id_reversa = not self.id_reversa
        self.piloto_giro.set_state(self.id_reversa, "yellow")
        self.enviar_usb(f"CTRL_REV,{1 if self.id_reversa else 0}")

    def toggle_toma_datos(self):
        if self.modo_activo == MODO_CONTROL:
            QMessageBox.warning(self, "Control activo", "No puede activar toma de datos de identificación durante control.")
            return
        self.toma_datos = not self.toma_datos
        self.piloto_toma.set_state(self.toma_datos, "red")
        estado = "ACTIVA" if self.toma_datos else "INACTIVA"
        self.registrar_evento(f"Identificación - toma de datos: {estado}")

    def toggle_start_stop_id(self):
        if self.modo_activo == MODO_CONTROL:
            QMessageBox.warning(self, "Control activo", "Detenga control antes de iniciar identificación.")
            return
        self.id_start_activo = not self.id_start_activo
        if self.id_start_activo:
            self.fijar_modo(MODO_IDENTIFICACION)
            self.piloto_start.set_state(True, "green")
            self.box_modo_id.update_value("MARCHA ID")
            self.enviar_usb("CTRL_START,1")
            self.registrar_evento("Identificación iniciada. Control queda bloqueado.")
        else:
            self.piloto_start.set_state(False)
            self.box_modo_id.update_value("DETENIDO")
            self.enviar_usb("CTRL_START,0")
            self.registrar_evento("Identificación detenida. Control queda disponible.")
            self.liberar_modo_si_todo_detenido()
        self.actualizar_valores_control()

    def toggle_pausa_visual(self):
        self.visualizacion_pausada = not self.visualizacion_pausada
        estado = "pausada" if self.visualizacion_pausada else "reanudada"
        self.registrar_evento(f"Identificación - visualización {estado}.")

    def aplicar_frecuencia_id(self):
        if self.modo_activo == MODO_CONTROL:
            QMessageBox.warning(self, "Control activo", "No puede enviar esfuerzo de identificación mientras control está activo.")
            return
        txt = normalizar_numero_texto(self.input_frecuencia_id.text(), "0")
        try:
            valor = float(txt)
        except ValueError:
            QMessageBox.warning(self, "Frecuencia inválida", "Ingrese un número válido entre 0 y 60 Hz.")
            return
        if valor < FRECUENCIA_MIN or valor > FRECUENCIA_MAX:
            QMessageBox.warning(self, "Frecuencia inválida", "La frecuencia debe estar entre 0 y 60 Hz.")
            return
        self.id_esfuerzo_hz = valor
        self.input_frecuencia_id.setText(txt)
        self.enviar_usb(f"CTRL_REF,{txt}")
        self.actualizar_valores_identificacion()

    def aplicar_setpoint_control(self):
        if self.modo_activo == MODO_IDENTIFICACION:
            QMessageBox.warning(self, "Identificación activa", "No puede cambiar SP mientras identificación está activa.")
            return
        txt = normalizar_numero_texto(self.input_sp_ctrl.text(), "0")
        try:
            valor = float(txt)
        except ValueError:
            QMessageBox.warning(self, "Setpoint inválido", "Ingrese un número válido entre 0 y 60 Hz.")
            return
        if valor < FRECUENCIA_MIN or valor > FRECUENCIA_MAX:
            QMessageBox.warning(self, "Setpoint inválido", "El setpoint debe estar entre 0 y 60 Hz.")
            return
        self.control_sp = valor
        self.input_sp_ctrl.setText(txt)
        self.reiniciar_pid()
        self.actualizar_valores_control()
        self.registrar_evento(f"Control - SP ajustado a {txt} Hz.")

    def toggle_control_start(self):
        if self.modo_activo == MODO_IDENTIFICACION:
            QMessageBox.warning(self, "Identificación activa", "Detenga identificación antes de iniciar control.")
            return
        self.control_start = not self.control_start
        self.control_estado = "ADELANTE" if self.control_start and not self.control_reversa else ("REVERSA" if self.control_start else "PARADO")
        if self.control_start:
            self.fijar_modo(MODO_CONTROL)
            self.reiniciar_pid()
            self.control_ec = max(FRECUENCIA_MIN, min(FRECUENCIA_MAX, self.control_sp))
            self.control_voltaje = self.control_ec * 10.0 / 60.0
            self.enviar_usb("CTRL_START,1")
            self.enviar_ec_si_corresponde(force=True)
            self.registrar_evento("Control PID iniciado. Identificación queda bloqueada.")
        else:
            self.enviar_usb("CTRL_START,0")
            self.control_ec = 0.0
            self.control_voltaje = 0.0
            self.reiniciar_pid()
            self.registrar_evento("Control PID detenido. Identificación queda disponible.")
            self.liberar_modo_si_todo_detenido()
        self.actualizar_pilotos_control()
        self.actualizar_valores_control()

    def toggle_control_reversa(self):
        if self.modo_activo == MODO_IDENTIFICACION:
            QMessageBox.warning(self, "Identificación activa", "No puede cambiar reversa de control durante identificación.")
            return
        self.control_reversa = not self.control_reversa
        if self.control_start:
            self.control_estado = "REVERSA" if self.control_reversa else "ADELANTE"
        self.enviar_usb(f"CTRL_REV,{1 if self.control_reversa else 0}")
        self.actualizar_pilotos_control()
        self.actualizar_valores_control()

    # ========================================================
    # ACTUALIZACIÓN
    # ========================================================
    def actualizar_sistema_rapido(self):
        self.leer_serial_usb()
        if self.modo_activo == MODO_CONTROL and self.nueva_muestra_control:
            self.nueva_muestra_control = False
            self.calcular_pid()
            self.actualizar_valores_control()

    def actualizar_valores_identificacion(self):
        self.box_esfuerzo_id.update_value(formatear_float(self.id_esfuerzo_hz, 4), "Hz")
        self.box_frec_entrada_id.update_value(formatear_float(self.id_esfuerzo_hz, 4), "Hz")
        self.box_frec_leida_id.update_value(formatear_float(self.proceso_hz, 4), "Hz")
        self.box_error_id.update_value(f"{self.rpm_display:06.1f}", "RPM")

    def actualizar_valores_control(self):
        self.actualizar_valores_identificacion()
        self.control_vp = self.proceso_hz
        self.control_error = self.control_sp - self.control_vp
        self.control_voltaje = self.control_ec * 10.0 / 60.0
        self.control_pwm = int((self.control_ec / 60.0) * 255.0)
        self.box_sp_ctrl.update_value(formatear_float(self.control_sp, 4), "Hz")
        self.box_vp_ctrl.update_value(formatear_float(self.control_vp, 4), "Hz")
        self.box_error_ctrl.update_value(f"{self.control_error:+.4f}", "Hz")
        self.box_ec_ctrl.update_value(formatear_float(self.control_ec, 4), "Hz")
        self.box_volt_ctrl.update_value(formatear_float(self.control_voltaje, 4), "V")
        self.box_rpm_ctrl.update_value(f"{self.rpm_display:06.1f}", "RPM")
        self.box_estado_ctrl.update_value(self.control_estado)
        self.box_pid.update_value(f"Kc={self.pid_kc_text} | Ti={self.pid_ti_text} | Td={self.pid_td_text}")
        self.actualizar_color_estado()
        self.actualizar_estado_bloqueos()

    def actualizar_color_estado(self):
        estado = str(self.control_estado).upper()
        if estado in ["PARADO", "DETENIDO", "STOP"]:
            estilo = """
                QLabel {
                    background-color: #f2f2f2;
                    color: #111111;
                    border: 2px solid #999999;
                    padding: 6px;
                    font-weight: bold;
                }
            """
        else:
            estilo = """
                QLabel {
                    background-color: #c00000;
                    color: #ffffff;
                    border: 2px solid #650000;
                    padding: 6px;
                    font-weight: bold;
                }
            """
        if hasattr(self, "box_estado_ctrl"):
            self.box_estado_ctrl.setStyleSheet(estilo)
        if hasattr(self, "box_modo_id"):
            self.box_modo_id.setStyleSheet(estilo)

    def actualizar_pilotos_control(self):
        self.piloto_control_start.set_state(self.control_start, "green")
        self.piloto_control_reversa.set_state(self.control_reversa, "yellow")
        if hasattr(self, "piloto_giro"):
            self.piloto_giro.set_state(self.id_reversa, "yellow")
        if hasattr(self, "piloto_start"):
            self.piloto_start.set_state(self.id_start_activo, "green")

    def actualizar_slider_tiempo_id(self):
        if len(self.t_id) < 2:
            return
        t_max = int(list(self.t_id)[-1])
        self.slider_tiempo_id.blockSignals(True)
        self.slider_tiempo_id.setMaximum(max(0, t_max))
        if self.auto_escala_id:
            self.slider_tiempo_id.setValue(t_max)
        self.slider_tiempo_id.blockSignals(False)

    def actualizar_grafica_id(self):
        if len(self.t_id) < 2:
            return
        t = list(self.t_id)
        u = list(self.u_id)
        y = list(self.y_id)
        t, u, y = self.decimar_datos(t, u, y)
        self.curva_u_id.setData(t, u)
        self.curva_y_id.setData(t, y)
        if self.auto_escala_id:
            self.aplicar_sliders_id()

    def aplicar_sliders_id(self):
        if len(self.t_id) < 2:
            return
        ventana_x = self.slider_x_id.value()
        y_max = self.slider_y_id.value()
        tiempo_centro = self.slider_tiempo_id.value()
        t_final = list(self.t_id)[-1]
        if self.auto_escala_id:
            tiempo_centro = t_final
        x_max = tiempo_centro
        x_min = max(0, x_max - ventana_x)
        self.plot_id.setXRange(x_min, x_max, padding=0.02)
        self.plot_id.setYRange(0, y_max, padding=0.02)
        texto_tiempo = "actual" if self.auto_escala_id else f"{tiempo_centro:.0f} s"
        self.label_slider_info_id.setText(f"X: {ventana_x} s | Y: {y_max} Hz | Tiempo: {texto_tiempo}")

    def toggle_auto_escala_id(self):
        self.auto_escala_id = not self.auto_escala_id
        self.btn_auto_id.setText("AUTO ESCALA ON" if self.auto_escala_id else "AUTO ESCALA OFF")
        self.aplicar_sliders_id()

    def ver_todo_x_id(self):
        if len(self.t_id) < 2:
            return
        self.auto_escala_id = False
        self.btn_auto_id.setText("AUTO ESCALA OFF")
        t = list(self.t_id)
        self.plot_id.setXRange(t[0], t[-1], padding=0.02)
        self.plot_id.setYRange(0, self.slider_y_id.value(), padding=0.02)

    def limpiar_grafica_id(self):
        self.t_id.clear()
        self.u_id.clear()
        self.y_id.clear()
        self.estado_start_id.clear()
        self.estado_toma_id.clear()
        self.curva_u_id.setData([], [])
        self.curva_y_id.setData([], [])
        self.proceso_hz_filtrado = None
        self.slider_tiempo_id.setMaximum(0)
        self.slider_tiempo_id.setValue(0)
        if hasattr(self, "cursor_id"):
            self.cursor_id.setValue(0)
        self.actualizar_cursor_id()

    def actualizar_cursor_id(self):
        if len(self.t_id) < 1:
            if hasattr(self, "box_cursor_t"):
                self.box_cursor_t.update_value("00.00", "s")
                self.box_cursor_u.update_value("00.00", "Hz")
                self.box_cursor_y.update_value("00.00", "Hz")
                self.box_cursor_rpm.update_value("00.00", "RPM")
            return
        try:
            t_cursor = float(self.cursor_id.value())
            t_lista = list(self.t_id)
            u_lista = list(self.u_id)
            y_lista = list(self.y_id)
            indice = min(range(len(t_lista)), key=lambda i: abs(t_lista[i] - t_cursor))
            t_val = t_lista[indice]
            u_val = u_lista[indice]
            y_val = y_lista[indice]
            rpm_val = y_val * RPM_POR_HZ_DISPLAY
            self.box_cursor_t.update_value(f"{t_val:06.2f}", "s")
            self.box_cursor_u.update_value(formatear_float(u_val, 4), "Hz")
            self.box_cursor_y.update_value(formatear_float(y_val, 4), "Hz")
            self.box_cursor_rpm.update_value(f"{rpm_val:06.1f}", "RPM")
        except Exception as e:
            self.registrar_evento(f"ERROR cursor identificación: {e}")

    def actualizar_graficas_control(self):
        if len(self.t_ctrl) < 2:
            return
        t = list(self.t_ctrl)
        sp = list(self.sp_ctrl)
        vp = list(self.vp_ctrl)
        ec = list(self.ec_ctrl)
        t, sp, vp, ec = self.decimar_datos(t, sp, vp, ec)
        self.curva_sp.setData(t, sp)
        self.curva_vp.setData(t, vp)
        self.curva_ec_ctrl.setData(t, ec)
        self.curva_planta.setData(t, vp)
        t_max = t[-1]
        t_min = max(0, t_max - 30)
        self.plot_sp_vp.setXRange(t_min, t_max, padding=0.02)
        self.plot_sp_vp.setYRange(0, HZ_MAX_GRAFICA, padding=0.02)
        self.plot_ec.setXRange(t_min, t_max, padding=0.02)
        self.plot_ec.setYRange(0, HZ_MAX_GRAFICA, padding=0.02)
        self.plot_planta.setXRange(t_min, t_max, padding=0.02)
        self.plot_planta.setYRange(0, HZ_MAX_GRAFICA, padding=0.02)

    # ========================================================
    # GUARDADO
    # ========================================================
    def guardar_csv_id(self):
        if len(self.t_id) == 0:
            QMessageBox.information(self, "Histórico", "No hay datos para guardar.")
            return
        ruta, _ = QFileDialog.getSaveFileName(self, "Guardar histórico CSV", "historico_identificacion.csv", "CSV (*.csv)")
        if not ruta:
            return
        try:
            t_lista = list(self.t_id)
            u_lista = list(self.u_id)
            y_lista = list(self.y_id)
            start_lista = list(self.estado_start_id)
            toma_lista = list(self.estado_toma_id)
            with open(ruta, "w", newline="", encoding="utf-8") as archivo:
                writer = csv.writer(archivo)
                writer.writerow(["tiempo_s", "esfuerzo_control_hz", "variable_proceso_hz", "start", "toma_datos"])
                for i in range(len(t_lista)):
                    writer.writerow([
                        f"{t_lista[i]:.4f}", f"{u_lista[i]:.4f}", f"{y_lista[i]:.4f}",
                        start_lista[i], toma_lista[i],
                    ])
            self.registrar_evento(f"Identificación - histórico CSV guardado: {ruta}")
        except Exception as e:
            QMessageBox.critical(self, "Error CSV", f"No se pudo guardar el archivo.\n\n{e}")

    def guardar_csv_control(self):
        if len(self.t_ctrl) == 0:
            QMessageBox.information(self, "Histórico", "No hay datos de control para guardar.")
            return
        ruta, _ = QFileDialog.getSaveFileName(self, "Guardar histórico control CSV", "historico_control.csv", "CSV (*.csv)")
        if not ruta:
            return
        try:
            t_lista = list(self.t_ctrl)
            sp_lista = list(self.sp_ctrl)
            vp_lista = list(self.vp_ctrl)
            ec_lista = list(self.ec_ctrl)
            err_lista = list(self.err_ctrl)
            with open(ruta, "w", newline="", encoding="utf-8") as archivo:
                writer = csv.writer(archivo)
                writer.writerow([
                    "tiempo_s", "sp_hz", "vp_hz", "error_hz", "ec_hz",
                    "encoder_pps", "encoder_rpm_cruda", "rpm_display",
                    "kc", "ti", "td", "estado", "marcha", "reversa",
                ])
                for i in range(len(t_lista)):
                    writer.writerow([
                        f"{t_lista[i]:.4f}", f"{sp_lista[i]:.4f}", f"{vp_lista[i]:.4f}",
                        f"{err_lista[i]:.4f}", f"{ec_lista[i]:.4f}",
                        f"{self.encoder_pps:.4f}", f"{self.encoder_rpm:.4f}",
                        f"{self.rpm_display:.4f}", self.pid_kc_text,
                        self.pid_ti_text, self.pid_td_text,
                        self.control_estado, int(self.control_start), int(self.control_reversa),
                    ])
            self.registrar_evento(f"Control - histórico CSV guardado: {ruta}")
        except Exception as e:
            QMessageBox.critical(self, "Error CSV", f"No se pudo guardar el archivo.\n\n{e}")

    def guardar_png(self, plot_widget):
        ruta, _ = QFileDialog.getSaveFileName(self, "Guardar captura de gráfica", "grafica_hmi.png", "PNG (*.png)")
        if not ruta:
            return
        try:
            exporter = pg.exporters.ImageExporter(plot_widget.plotItem)
            exporter.export(ruta)
            self.registrar_evento(f"Captura de gráfica guardada: {ruta}")
        except Exception as e:
            QMessageBox.critical(self, "Error PNG", f"No se pudo guardar la gráfica.\n\n{e}")

    def closeEvent(self, event):
        try:
            if self.serial_port and self.serial_port.is_open:
                self.serial_port.close()
        except Exception:
            pass
        event.accept()


def main():
    app = QApplication(sys.argv)
    ventana = HMIPrincipal()
    ventana.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    try:
        main()
    except Exception:
        with open("hmi_error.log", "w", encoding="utf-8") as archivo:
            archivo.write(traceback.format_exc())
        print("Ocurrió un error. Revise el archivo hmi_error.log")
        input("Presione ENTER para cerrar...")
