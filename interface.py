
from PySide6.QtWidgets import (
    QMainWindow, QWidget, QHBoxLayout,
    QVBoxLayout, QLabel, QFrame
)
from PySide6.QtCore import Qt, QTimer
from visualization import RouteVisualization
import simulation

class FlightSimulatorWindow(QMainWindow):
    def __init__(self):
        super().__init__()

        self.setWindowTitle("PWS Flight Simulator")
        self.resize(1500, 850)
        self.setMinimumSize(1100, 650)

        central = QWidget()
        self.setCentralWidget(central)

        layout = QVBoxLayout(central)
        layout.setContentsMargins(20, 20, 20, 20)
        layout.setSpacing(20)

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
        self.route_visualization = RouteVisualization()

        # Timer voor de simulatie
        self.timer = QTimer(self)
        self.timer.setInterval(25)

        # Elke 25 ms de simulatie bijwerken
        self.timer.timeout.connect(self.update_simulation)

        # Simulatie starten
        self.timer.start()

        self.route_panel.layout().insertWidget(
            1,
            self.route_visualization,
            1
        )
        self.controls_panel = self.create_panel(
            "Bediening en vluchtgegevens"
        )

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

    def update_simulation(self):
        # Eén tijdstap van 25 milliseconden
        dt = 0.025

        # Verplaatsing uit de simulatie ophalen
        simulation.step(dt)

        # Vliegtuig en blauwe route bijwerken
        self.route_visualization.move_aircraft(
            x=simulation.x,
            y=simulation.y,
            heading=simulation.heading
        )