import math

from PySide6.QtCore import Qt
from PySide6.QtWidgets import (
    QWidget, QFrame, QLabel, QPushButton, QDoubleSpinBox,
    QComboBox, QVBoxLayout, QHBoxLayout, QGridLayout
)


class ControlsPanel(QWidget):
    """Rechterpaneel: toont simulatievariabelen en schrijft gewenste instellingen terug."""

    def __init__(self, simulation):
        super().__init__()
        self.simulation = simulation
        self._previous_altitude = None
        self.status = "Gereed"

        # Geen QScrollArea. Constante, ruime marges en onderlinge afstand.
        main = QVBoxLayout(self)
        main.setContentsMargins(8, 8, 8, 8)
        main.setSpacing(11)

        # 2 x 2 meetwaardekaarten.
        metrics = QGridLayout()
        metrics.setHorizontalSpacing(10)
        metrics.setVerticalSpacing(10)
        metrics.setColumnStretch(0, 1)
        metrics.setColumnStretch(1, 1)
        self.altitude_value = self._add_metric(metrics, 0, 0, "HOOGTE")
        self.speed_value = self._add_metric(metrics, 0, 1, "SNELHEID")
        self.heading_value = self._add_metric(metrics, 1, 0, "HEADING")
        self.climb_value = self._add_metric(metrics, 1, 1, "STIJGEN / DALEN")
        main.addLayout(metrics)

        # Compacte tijd- en positie-informatie.
        details = QFrame()
        details.setObjectName("detailBar")
        detail_layout = QHBoxLayout(details)
        detail_layout.setContentsMargins(13, 10, 13, 10)
        detail_layout.setSpacing(8)
        self.time_label = QLabel("Tijd  00:00.000")
        self.x_label = QLabel("X  —")
        self.y_label = QLabel("Y  —")
        for label in (self.time_label, self.x_label, self.y_label):
            label.setObjectName("detailText")
            label.setAlignment(Qt.AlignmentFlag.AlignVCenter)
        self.time_label.setObjectName("timeText")
        detail_layout.addWidget(self.time_label, 2)
        detail_layout.addWidget(self.x_label, 1)
        detail_layout.addWidget(self.y_label, 1)
        main.addWidget(details)

        self._add_separator(main)
        main.addWidget(self._section_title("Vluchtinstellingen"))

        # Instellingen: route breed, overige velden overzichtelijk gegroepeerd.
        self.route_combo = QComboBox()
        self.route_combo.setObjectName("routeCombo")
        self.route_combo.setMinimumHeight(38)
        self._add_labeled_field(main, "Route", self.route_combo)

        self.target_altitude = self._spin(0, 15000, 1000, 0, " m", 100)
        self.target_speed = self._spin(0, 400, 70, 1, " m/s", 5)
        self.target_heading = self._spin(0, 359.9, 90, 1, " °", 5)
        self.wind_speed = self._spin(0, 150, 0, 1, " m/s", 1)
        self.wind_direction = self._spin(0, 359.9, 0, 1, " °", 5)

        fields = (
            (self.target_altitude, "target_altitude"),
            (self.target_speed, "target_speed"),
            (self.target_heading, "target_heading"),
            (self.wind_speed, "wind_speed"),
            (self.wind_direction, "wind_direction"),
        )
        for spin, name in fields:
            value = getattr(self.simulation, name, None)
            if value is not None:
                try:
                    spin.setValue(float(value))
                except (TypeError, ValueError, OverflowError):
                    pass
            spin.valueChanged.connect(
                lambda number, variable=name: setattr(self.simulation, variable, number)
            )

        settings = QGridLayout()
        settings.setHorizontalSpacing(10)
        settings.setVerticalSpacing(10)
        settings.setColumnStretch(0, 1)
        settings.setColumnStretch(1, 1)
        settings.addWidget(self._field("Gewenste hoogte", self.target_altitude), 0, 0)
        settings.addWidget(self._field("Gewenste snelheid", self.target_speed), 0, 1)
        settings.addWidget(self._field("Gewenste heading", self.target_heading), 1, 0, 1, 2)
        settings.addWidget(self._field("Windsnelheid", self.wind_speed), 2, 0)
        settings.addWidget(self._field("Windrichting", self.wind_direction), 2, 1)
        main.addLayout(settings)

        self._add_separator(main)

        buttons = QHBoxLayout()
        buttons.setSpacing(10)
        self.start_button = QPushButton("Start")
        self.start_button.setObjectName("startButton")
        self.pause_button = QPushButton("Pauze")
        self.pause_button.setObjectName("pauseButton")
        self.reset_button = QPushButton("Reset")
        self.reset_button.setObjectName("resetButton")
        for button in (self.start_button, self.pause_button, self.reset_button):
            button.setMinimumHeight(45)
            button.setCursor(Qt.CursorShape.PointingHandCursor)
            buttons.addWidget(button, 1)
        main.addLayout(buttons)
        main.addStretch(1)

        self.setStyleSheet("""
            QWidget {
                color: #f5f5f5;
                font-family: Arial;
                font-size: 14px;
            }
            QLabel { background: transparent; }
            QFrame#metricCard, QFrame#detailBar {
                background-color: #1a1a1a;
                border: 1px solid #373737;
                border-radius: 9px;
            }
            QLabel#metricCaption {
                color: #b8b8b8;
                font-size: 12px;
                font-weight: normal;
            }
            QLabel#metricValue {
                color: #ffffff;
                font-size: 21px;
                font-weight: bold;
            }
            QLabel#timeText {
                color: #eeeeee;
                font-size: 13px;
                font-weight: bold;
            }
            QLabel#detailText {
                color: #c0c0c0;
                font-size: 12px;
            }
            QLabel#sectionTitle {
                color: #eeeeee;
                font-size: 15px;
                font-weight: bold;
            }
            QLabel#fieldLabel {
                color: #d6d6d6;
                font-size: 13px;
                font-weight: normal;
            }
            QFrame#sectionDivider {
                color: #353535;
                background-color: #353535;
                max-height: 1px;
            }

            QDoubleSpinBox {
                background-color: #202020;
                color: #ffffff;
                border: 1px solid #444444;
                border-radius: 7px;
                padding: 0px 8px;
                font-family: Arial;
                font-size: 15px;
            }

            QComboBox {
                background-color: #202020;
                color: #ffffff;
                border: 1px solid #444444;
                border-radius: 7px;
                min-height: 38px;
                padding: 0px 10px;
                font-family: Arial;
                font-size: 15px;
            }


            QDoubleSpinBox:focus, QComboBox:focus {
                border: 1px solid #929292;
            }
            QComboBox:disabled {
                color: #858585;
                background-color: #151515;
                border-color: #303030;
            }
            QComboBox QAbstractItemView {
                background-color: #202020;
                color: #ffffff;
                selection-background-color: #3b3b3b;
            }
            QPushButton {
                border: none;
                border-radius: 8px;
                font-family: Arial;
                font-size: 14px;
                font-weight: bold;
            }
            QPushButton#startButton { background-color: #23854b; color: #ffffff; }
            QPushButton#startButton:hover { background-color: #2d9d5c; }
            QPushButton#pauseButton { background-color: #e0b23c; color: #161616; }
            QPushButton#pauseButton:hover { background-color: #edc35b; }
            QPushButton#resetButton { background-color: #bf4146; color: #ffffff; }
            QPushButton#resetButton:hover { background-color: #d55056; }
        """)
        self._sync_settings()
        self.set_route_editable(True)

    def _section_title(self, caption):
        label = QLabel(caption)
        label.setObjectName("sectionTitle")
        return label

    def _add_metric(self, grid, row, col, caption):
        card = QFrame()
        card.setObjectName("metricCard")
        card.setMinimumHeight(86)
        inner = QVBoxLayout(card)
        inner.setContentsMargins(14, 11, 14, 11)
        inner.setSpacing(6)
        caption_label = QLabel(caption)
        caption_label.setObjectName("metricCaption")
        value_label = QLabel("—")
        value_label.setObjectName("metricValue")
        inner.addWidget(caption_label)
        inner.addWidget(value_label)
        grid.addWidget(card, row, col)
        return value_label



    def _spin(self, minimum, maximum, default, decimals, suffix, step):
        spin = QDoubleSpinBox()

        spin.setRange(minimum, maximum)
        spin.setDecimals(decimals)
        spin.setSingleStep(step)
        spin.setSuffix(suffix)
        spin.setValue(default)

        # Expliciete hoogte zonder afsnijden van de onderrand.
        spin.setFixedHeight(40)
        spin.setAlignment(Qt.AlignmentFlag.AlignLeft)

        # Behoud de standaard pijltjes: op macOS kan het verbergen
        # ervan in combinatie met een stylesheet de tekst maskeren.
        # De waarden blijven daarnaast direct typbaar.

        return spin



    def _field(self, caption, widget):
        group = QWidget()
        inner = QVBoxLayout(group)
        inner.setContentsMargins(0, 0, 0, 0)
        inner.setSpacing(5)
        label = QLabel(caption)
        label.setObjectName("fieldLabel")
        inner.addWidget(label)
        inner.addWidget(widget)
        return group

    def _add_labeled_field(self, layout, caption, widget):
        layout.addWidget(self._field(caption, widget))

    def _add_separator(self, layout):
        line = QFrame()
        line.setFrameShape(QFrame.Shape.HLine)
        line.setObjectName("sectionDivider")
        layout.addWidget(line)

    def _sync_settings(self):
        self.simulation.target_altitude = self.target_altitude.value()
        self.simulation.target_speed = self.target_speed.value()
        self.simulation.target_heading = self.target_heading.value()
        self.simulation.wind_speed = self.wind_speed.value()
        self.simulation.wind_direction = self.wind_direction.value()

    def set_routes(self, names):
        self.route_combo.blockSignals(True)
        self.route_combo.clear()
        self.route_combo.addItems(names)
        self.route_combo.blockSignals(False)

    def set_route_editable(self, editable):
        self.route_combo.setEnabled(editable)
        self.route_combo.setToolTip(
            "" if editable else "Route wijzigen kan alleen vóór Start of na Reset op de beginpositie."
        )

    def set_status(self, status):
        # Bewaar de status voor interface.py, maar toon geen extra statusbalk.
        self.status = status

    def clear_vertical_history(self):
        self._previous_altitude = None

    @staticmethod
    def _number(value):
        try:
            number = float(value)
            return number if math.isfinite(number) else None
        except (TypeError, ValueError, OverflowError):
            return None

    def update_values(self, dt=None):
        sim = self.simulation
        altitude = self._number(getattr(sim, "altitude", None))
        speed = self._number(getattr(sim, "airspeed", None))
        heading = self._number(getattr(sim, "heading", None))
        sim_time = self._number(getattr(sim, "time", None))
        x = self._number(getattr(sim, "x", None))
        y = self._number(getattr(sim, "y", None))

        climb = self._number(getattr(sim, "vertical_speed", None))
        if climb is None and altitude is not None:
            if self._previous_altitude is not None and dt is not None and dt > 0:
                climb = (altitude - self._previous_altitude) / dt
            else:
                climb = 0.0
        self._previous_altitude = altitude

        # Punt is duizendtalscheiding; de komma is decimaalteken.
        def dutch(number, decimals):
            return f"{number:,.{decimals}f}".replace(",", "_").replace(".", ",").replace("_", ".")

        self.altitude_value.setText("—" if altitude is None else f"{dutch(altitude, 0)} m")
        self.speed_value.setText("—" if speed is None else f"{dutch(speed, 1)} m/s")
        self.heading_value.setText("—" if heading is None else f"{dutch(heading % 360, 1)}°")
        self.climb_value.setText("—" if climb is None else f"{climb:+.1f} m/s".replace(".", ","))

        if sim_time is None:
            self.time_label.setText("—")
        else:
            total_ms = max(0, round(sim_time * 1000))
            minutes, remainder = divmod(total_ms, 60_000)
            seconds, milliseconds = divmod(remainder, 1000)
            self.time_label.setText(f"Tijd  {minutes:02d}:{seconds:02d}.{milliseconds:03d}")
        self.x_label.setText("X —" if x is None else f"X {dutch(x / 1000, 2)} km")
        self.y_label.setText("Y —" if y is None else f"Y {dutch(y / 1000, 2)} km")
