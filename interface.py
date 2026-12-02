from pathlib import Path
from PySide6.QtWidgets import (
    QMainWindow, QWidget, QHBoxLayout,
    QVBoxLayout, QLabel, QFrame
)
from PySide6.QtCore import Qt, QTimer
from visualization import RouteVisualization, AltitudeVisualization
from controls import ControlsPanel
from flight_logger import FlightLogger
import simulation
import math
import json

dt = 0.025 # Tijdstap in seconden (25 milliseconden)

class FlightSimulatorWindow(QMainWindow):
    def __init__(self):
        super().__init__()

        self.flight_logger = FlightLogger()

        self.setWindowTitle("PWS Flight Simulator")
        self.resize(1500, 850)
        self.setMinimumSize(1180, 800)

        # Bijhouden of de simulatie gestart is
        self._has_started_since_reset = False

        # Beginpositie van het vliegtuig
        self._start_x = float(getattr(simulation, "x", 0.0))
        self._start_y = float(getattr(simulation, "y", 0.0))

        # Huidige geselecteerde route
        self._selected_route_index = 0

        central = QWidget()
        self.setCentralWidget(central)

        layout = QVBoxLayout(central)
        layout.setContentsMargins(20, 20, 20, 20)
        layout.setSpacing(16)

        title = QLabel("✈  PWS Flight Simulator")
        title.setObjectName("title")
        layout.addWidget(title)

        content = QHBoxLayout()
        content.setSpacing(12)
        layout.addLayout(content, 1)

        self.altitude_panel = self.create_panel(
            "Hoogteprofiel"
        )
        self.route_panel = self.create_panel(
            "Route"
        )
        self.controls_panel = self.create_panel(
            "Bediening en vluchtgegevens"
        )
        self.route_visualization = RouteVisualization()

        self.altitude_visualization = AltitudeVisualization(self.route_visualization.aircraft)
        
        self.routes = load_routes()

        # Timer voor de simulatie
        self.timer = QTimer(self)
        self.timer.setInterval(dt * 1000)  # Interval in milliseconden
        self.timer.timeout.connect(self.update_simulation)
        # Elke 25 ms de simulatie bijwerken

        # Bedieningspaneel aanmaken
        self.controls_widget = ControlsPanel(simulation)

        # Bedieningspaneel in het rechterpaneel plaatsen
        self.controls_panel.layout().insertWidget(
            1,
            self.controls_widget,
            1
        )

        self.controls_widget.start_button.clicked.connect(
             self.start_simulation
        )

        self.controls_widget.pause_button.clicked.connect(
            self.pause_simulation
        )

        self.controls_widget.reset_button.clicked.connect(
            self.reset_simulation
        )

        self.controls_widget.set_routes(
            [name for name, _ in self.routes]
        )

        self.controls_widget.route_combo.currentIndexChanged.connect(
            self.on_route_changed
        )

        self.on_route_changed(0)

        # Routevisualisatie toevoegen
        self.route_panel.layout().insertWidget(
            1,
            self.route_visualization,
            1
        )

        # Hoogtevisualisatie toevoegen
        self.altitude_panel.layout().insertWidget(
            1,
            self.altitude_visualization,
            1
        )

        # Beginwaarden weergeven
        self.altitude_visualization.update_altitude(simulation)
        self.controls_widget.update_values()

        # Panelen toevoegen aan de hoofd-layout
        content.addWidget(self.altitude_panel, 2)
        content.addWidget(self.route_panel, 5)
        content.addWidget(self.controls_panel, 3)

        self.setStyleSheet("""
            QMainWindow, QWidget {
                background-color: #000000;
                color: #ffffff;
                font-family: Arial;
                font-size: 14px;
            }

            QLabel#title {
                font-size: 24px;
                font-weight: bold;
                padding-bottom: 12px;
            }

            QFrame#panel {
                border: 1px solid #383838;
                border-radius: 10px;
            }

            QLabel#panelTitle {
                font-size: 16px;
                font-weight: bold;
                padding: 8px;
                border: none;
            }
        """)

        self.controls_widget.set_status("Gereed")
        self.update_route_availability()

    def create_panel(self, title):
        panel = QFrame()
        panel.setObjectName("panel")

        layout = QVBoxLayout(panel)
        layout.setContentsMargins(12, 12, 12, 12)

        label = QLabel(title)
        label.setObjectName("panelTitle")

        layout.addWidget(label)
        layout.addStretch()

        return panel

    def on_route_changed(self, index):
        if not 0 <= index < len(self.routes):
            return

        # Routewijziging blokkeren tijdens of na een vlucht
        if not self._route_is_editable():
            combo = self.controls_widget.route_combo

            combo.blockSignals(True)
            combo.setCurrentIndex(self._selected_route_index)
            combo.blockSignals(False)

            return

        # Nieuwe route onthouden
        self._selected_route_index = index

        name, points = self.routes[index]

        x_km = [point[0] for point in points]
        y_km = [point[1] for point in points]

        # Groene route bijwerken
        self.route_visualization.route_x = x_km
        self.route_visualization.route_y = y_km

        self.route_visualization.route_line.setData(
            x_km,
            y_km
        )

        # Waypoints beschikbaar maken voor simulation.py
        simulation.selected_route = name

        simulation.route_waypoints = [
            (x * 1000, y * 1000)
            for x, y in points
        ]
        simulation.current_waypoint_index = 0
        simulation.route_following = True
        simulation.route_segment_index = 0

        simulation.initialize_heading()

        self.route_visualization.aircraft.setRotation(
            simulation.heading
        )

        self.controls_widget.update_values()

    def update_simulation(self):
        # Eén tijdstap van 25 milliseconden
        global dt
        
        # Verplaatsing uit de simulatie ophalen
        simulation.step(dt)
        self.flight_logger.record(simulation)

        # Vliegtuig en blauwe route bijwerken
        self.route_visualization.move_aircraft(
            x=simulation.x,
            y=simulation.y,
            heading=simulation.heading
        )
        self.altitude_visualization.update_altitude(simulation)

        self.controls_widget.update_values(dt)
        self.update_route_availability()

    def start_simulation(self):
        if not self._has_started_since_reset:
            self.flight_logger.start()

        self._has_started_since_reset = True

        self.timer.start()
        self.controls_widget.set_status("Actief")

        self.update_route_availability()

    def pause_simulation(self):
        self.timer.stop()
        self.controls_widget.set_status("Gepauzeerd")

        self.update_route_availability()

    def reset_simulation(self):
        self.timer.stop()

        self.flight_logger.stop()
        # Simulatie resetten
        simulation.reset()

        # Visualisatie resetten
        self.route_visualization.reset_flight()
        self.altitude_visualization.reset_flight()
        self.altitude_visualization.update_altitude(simulation)

        # Vluchtgegevens resetten
        self.controls_widget.clear_vertical_history()
        self.controls_widget.update_values()
        self.controls_widget.set_status("Gereed")

        # Route alleen ontgrendelen op de startpositie
        self._has_started_since_reset = (
            not self._at_start_position()
        )

        self.update_route_availability()

        # De gekozen route opnieuw doorgeven aan de simulatie
        if self._route_is_editable():
            self.on_route_changed(
                self._selected_route_index
            )
    
    def _at_start_position(self):
        try:
            x = float(simulation.x)
            y = float(simulation.y)

            return (
                math.isfinite(x)
                and math.isfinite(y)
                and math.isclose(
                    x, self._start_x,
                    rel_tol=0, abs_tol=0.001
                )
                and math.isclose(
                    y, self._start_y,
                    rel_tol=0, abs_tol=0.001
                )
            )

        except (AttributeError, TypeError, ValueError):
            return False

    def _route_is_editable(self):
        return (
            not self.timer.isActive()
            and not self._has_started_since_reset
            and self._at_start_position()
        )

    def update_route_availability(self):
        self.controls_widget.set_route_editable(
            self._route_is_editable()
        )

    def closeEvent(self, event):
        self.flight_logger.stop()
        super().closeEvent(event)

def load_routes():
    path = Path(__file__).resolve().parent / "routes.json"

    with open(path, "r", encoding="utf-8") as file:
        data = json.load(file)

    routes = []

    for route in data["routes"]:
        name = route["name"]
        points = [
            (float(x), float(y))
            for x, y in route["waypoints"]
        ]

        routes.append((name, points))

    return routes