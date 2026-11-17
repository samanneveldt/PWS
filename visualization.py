
import pyqtgraph as pg
import numpy as np
import math
import simulation
from PIL import Image
from PySide6.QtCore import Qt 
from PySide6.QtGui import QPainterPath, QPen, QBrush, QColor
from PySide6.QtWidgets import (
    QWidget, QVBoxLayout, QHBoxLayout,
    QPushButton, QGraphicsPathItem
)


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
        windroos = np.array(Image.open("assets/windroos.png").convert("RGBA"))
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
        self.aircraft.setRotation(90 - simulation.heading)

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
