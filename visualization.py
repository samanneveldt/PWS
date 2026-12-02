
import pyqtgraph as pg
import numpy as np
import math
from collections import deque
import simulation
from PIL import Image
from PySide6.QtCore import Qt 
from PySide6.QtGui import QPainterPath, QPen, QBrush, QColor, QTransform
from PySide6.QtWidgets import QWidget, QVBoxLayout, QHBoxLayout, QPushButton, QGraphicsPathItem, QGraphicsItem
from pathlib import Path

BASE_DIR = Path(__file__).resolve().parent

class RouteVisualization(QWidget):
    def __init__(self):
        super().__init__()

        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(8)

        # De eigenlijke routekaart
        self.plot = pg.PlotWidget()
        self.plot.setBackground("#000000")

        # Dezelfde schaal voor X en Y
        self.plot.setAspectLocked(True)

        # Assen in kilometers
        self.plot.setLabel("bottom", "Oost-West", units="km")
        self.plot.setLabel("left", "Zuid-Noord", units="km")

        # Subtiel raster
        self.plot.showGrid(
            x=True, y=True, alpha=0.15
        )

        # Voorbeeldroute in kilometers
        self.route_x = [0, 2, 4, 6, 8]
        self.route_y = [0, 2, 3, 4, 5]

        self.route_line = self.plot.plot(
            self.route_x,
            self.route_y,
            pen=pg.mkPen(
                "#22c55e",
                width=4,
                style=Qt.PenStyle.DashLine
            )
        )
        self.route_line.setZValue(0)

        # Wit vliegtuigsymbool, met de neus naar boven
        airplane_path = QPainterPath()

        airplane_path.moveTo(0, -14)    # Neus
        airplane_path.lineTo(3, -4)
        airplane_path.lineTo(12, 4)     # Rechtervleugel
        airplane_path.lineTo(12, 7)
        airplane_path.lineTo(3, 4)
        airplane_path.lineTo(2, 11)
        airplane_path.lineTo(6, 15)
        airplane_path.lineTo(6, 17)
        airplane_path.lineTo(0, 14)
        airplane_path.lineTo(-6, 17)
        airplane_path.lineTo(-6, 15)
        airplane_path.lineTo(-2, 11)
        airplane_path.lineTo(-3, 4)
        airplane_path.lineTo(-12, 7)    # Linkervleugel
        airplane_path.lineTo(-12, 4)
        airplane_path.lineTo(-3, -4)
        airplane_path.closeSubpath()

        # Grafisch object maken
        self.aircraft = QGraphicsPathItem(airplane_path)
        self.aircraft.setZValue(10)

        # Witte kleur
        self.aircraft.setBrush(QBrush(QColor("white")))
        self.aircraft.setPen(QPen(QColor("white"), 0))

        # Grootte blijft gelijk bij in- en uitzoomen
        self.aircraft.setFlag(
            QGraphicsPathItem.GraphicsItemFlag.ItemIgnoresTransformations,
            True
        )

        # Vliegtuig toevoegen aan de kaart
        self.plot.addItem(self.aircraft)

        # Beginpositie (kaartcoördinaten in km)
        self.aircraft.setPos(0, 0)

        # Huidige vliegtuigpositie in meters
        self.x = 0.0
        self.y = 0.0

        # Geschiedenis van de gevlogen route in kilometers
        self.flown_x = [0.0]
        self.flown_y = [0.0]

        # Blauwe lijn voor de daadwerkelijke vliegroute
        self.flown_line = self.plot.plot(
            self.flown_x,
            self.flown_y,
            pen=pg.mkPen("#3b82f6", width=4)
        )
        self.flown_line.setZValue(1)

        # Vliegtuig op de beginpositie plaatsen
        self.aircraft.setPos(0, 0)

        # Windroos als tekstoverlay
        windroos = np.array(
        Image.open(
                BASE_DIR / "assets" / "windroos.png"
            ).convert("RGBA")
        )
        self.compass = pg.ImageItem(windroos, axisOrder="row-major")
        self.plot.addItem(self.compass, ignoreBounds=True)
        self.plot.getViewBox().sigRangeChanged.connect(
            self.update_compass_position
        )

        # Eerste zichtbare gebied
        self.plot.setXRange(-2, 12, padding=0)
        self.plot.setYRange(-2, 12, padding=0)
        self.update_compass_position()

        layout.addWidget(self.plot, 1)

    def reset_view(self):
        self.plot.setXRange(-2, 12, padding=0)
        self.plot.setYRange(-2, 12, padding=0)

    
    def update_compass_position(self, *args):
        view = self.plot.getViewBox()

        # Zichtbare kaartgrenzen
        (xmin, xmax), (ymin, ymax) = view.viewRange()

        # Afmetingen van het zichtbare kaartgebied
        width = xmax - xmin
        height = ymax - ymin

        # Afmetingen van de kaart in schermpixels
        pixel_width = view.width()
        pixel_height = view.height()

        if pixel_width <= 0 or pixel_height <= 0:
            return

        # Gewenste afbeeldingsgrootte in schermpixels
        image_size = 90
        margin = 15

        # Omrekenen van pixels naar kaartcoördinaten
        image_width = image_size * width / pixel_width
        image_height = image_size * height / pixel_height

        margin_x = margin * width / pixel_width
        margin_y = margin * height / pixel_height

        # Afbeelding schalen en rechtsboven plaatsen
        self.compass.setRect(
            xmax - margin_x - image_width,
            ymax - margin_y - image_height,
            image_width,
            image_height
        )

    def move_aircraft(self, x, y, heading):

        # Omrekenen naar kilometers voor de routekaart
        x_km = simulation.x / 1000
        y_km = simulation.y / 1000

        # Vliegtuig verplaatsen
        self.aircraft.setPos(x_km, y_km)
        self.aircraft.setRotation(simulation.heading)

        # Nieuwe positie toevoegen aan de gevlogen route
        self.flown_x.append(x_km)
        self.flown_y.append(y_km)

        # Blauwe lijn bijwerken
        self.flown_line.setData(
            self.flown_x, 
            self.flown_y
        )

    def reset_flight(self):
        self.aircraft.setPos(0, 0)

        self.flown_x = [0.0]
        self.flown_y = [0.0]

        self.flown_line.setData(
            self.flown_x,
            self.flown_y
        )

class AltitudeVisualization(pg.PlotWidget):

    def __init__(self, aircraft_item):
        super().__init__()

        self.setBackground("#000000")
        self.setLabel("left", "Hoogte", units="km")
        self.showGrid(x=False, y=True, alpha=0.15)
        self.hideAxis("bottom")
        self.setMouseEnabled(x=False, y=False)
        self.setMenuEnabled(False)
        self.getPlotItem().hideButtons()

        # Gewenste hoogte
        self.target_line = pg.InfiniteLine(
            pos=1, angle=0,
            pen=pg.mkPen("#22c55e", width=4,
                         style=Qt.PenStyle.DashLine)
        )
        self.addItem(self.target_line, ignoreBounds=True)
        self.target_line.setZValue(0)

        # Hoogtegeschiedenis: één kilometer links van het vliegtuig
        self.history = deque()
        self.total_distance = 0.0  # km
        self.previous_position = None
        self.flown_line = pg.PlotDataItem(
            [], [], pen=pg.mkPen("#3b82f6", width=4)
        )
        self.addItem(self.flown_line, ignoreBounds=True)
        self.flown_line.setZValue(1)

        # Kopieer het bestaande vliegtuigsymbool en normaliseer het
        # voor ScatterPlotItem (symboolgrootte in schermpixels).
        aircraft_path = QPainterPath(aircraft_item.path())
        bounds = aircraft_path.boundingRect()
        center = bounds.center()
        aircraft_path.translate(-center.x(), -center.y())
        scale = 1.0 / max(bounds.width(), bounds.height())
        aircraft_path = QTransform.fromScale(scale, scale).map(aircraft_path)
        rotation = QTransform()
        rotation.rotate(90)
        aircraft_path = rotation.map(aircraft_path)

        self.aircraft = pg.ScatterPlotItem(
            x=[1.0], y=[1.0], symbol=aircraft_path,
            size=31, pxMode=True,
            pen=pg.mkPen("white", width=1),
            brush=pg.mkBrush("white")
        )
        self.addItem(self.aircraft, ignoreBounds=True)
        self.aircraft.setZValue(10)

        # Stel het bereik pas in nadat alle elementen zijn toegevoegd.
        # x=0: een kilometer geleden; x=1: nu; 0.15 km marge rechts.
        view = self.getViewBox()
        view.disableAutoRange()
        view.setRange(xRange=(0.0, 1.15), yRange=(0.0, 5.0),
                      padding=0, disableAutoRange=True)

    def update_altitude(self, simulation):
        altitude = simulation.altitude / 1000
        target_altitude = simulation.target_altitude / 1000
        x, y = simulation.x, simulation.y

        if self.previous_position is not None:
            old_x, old_y = self.previous_position
            self.total_distance += math.hypot(x - old_x, y - old_y) / 1000
        self.previous_position = (x, y)

        sample = (self.total_distance, altitude)
        if self.history and self.history[-1][0] == self.total_distance:
            self.history[-1] = sample
        else:
            self.history.append(sample)

        # Bewaar een extra punt voor interpolatie op exact 1 km geleden.
        cutoff = self.total_distance - 1.0
        while len(self.history) > 1 and self.history[1][0] <= cutoff:
            self.history.popleft()

        distances = [s - self.total_distance for s, h in self.history]
        altitudes = [h for s, h in self.history]
        if len(distances) > 1 and distances[0] < -1.0:
            fraction = (-1.0 - distances[0]) / (distances[1] - distances[0])
            altitudes[0] += fraction * (altitudes[1] - altitudes[0])
            distances[0] = -1.0

        # Gebruik dezelfde x-coördinaat voor de lijn en het vliegtuig.
        self.flown_line.setData([d + 1.0 for d in distances], altitudes)
        self.aircraft.setData(x=[1.0], y=[altitude])
        self.target_line.setValue(target_altitude)

    def reset_flight(self):
        self.history.clear()
        self.total_distance = 0.0
        self.previous_position = None
        self.flown_line.setData([], [])
