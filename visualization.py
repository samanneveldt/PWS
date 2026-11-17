
import pyqtgraph as pg

from PySide6.QtCore import Qt
from PySide6.QtWidgets import (
    QWidget, QVBoxLayout, QHBoxLayout,
    QPushButton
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

        # Vliegtuig als eigen grafisch symbool
        airplane_path = pg.QtGui.QPainterPath()
        airplane_path.moveTo(0, -12)
        airplane_path.lineTo(3, -3)
        airplane_path.lineTo(10, 3)
        airplane_path.lineTo(10, 5)
        airplane_path.lineTo(2, 3)
        airplane_path.lineTo(2, 10)
        airplane_path.lineTo(5, 12)
        airplane_path.lineTo(5, 14)
        airplane_path.lineTo(0, 12)
        airplane_path.lineTo(-5, 14)
        airplane_path.lineTo(-5, 12)
        airplane_path.lineTo(-2, 10)
        airplane_path.lineTo(-2, 3)
        airplane_path.lineTo(-10, 5)
        airplane_path.lineTo(-10, 3)
        airplane_path.lineTo(-3, -3)
        airplane_path.closeSubpath()

        self.aircraft = pg.ScatterPlotItem(
            x=[5],
            y=[5],
            symbol=airplane_path,
            size=24,
            brush=pg.mkBrush("white"),
            pen=pg.mkPen("white")
        )
        self.plot.addItem(self.aircraft)

        # Windroos als tekstoverlay
        self.compass = pg.TextItem(
            text="N\n↑\nW  +  E\nS",
            color="#aaaaaa",
            anchor=(1, 0)
        )
        self.compass.setPos(10, 10)
        self.plot.addItem(self.compass)

        # Eerste zichtbare gebied
        self.plot.setXRange(-2, 12, padding=0)
        self.plot.setYRange(-2, 12, padding=0)

        layout.addWidget(self.plot, 1)

        # Zoombediening
        buttons = QHBoxLayout()

        zoom_in = QPushButton("+")
        zoom_out = QPushButton("−")
        reset_zoom = QPushButton("Herstel weergave")

        zoom_in.clicked.connect(
            lambda: self.plot.getViewBox().scaleBy((0.8, 0.8))
        )
        zoom_out.clicked.connect(
            lambda: self.plot.getViewBox().scaleBy((1.25, 1.25))
        )
        reset_zoom.clicked.connect(self.reset_view)

        buttons.addStretch()
        buttons.addWidget(zoom_in)
        buttons.addWidget(zoom_out)
        buttons.addWidget(reset_zoom)

        layout.addLayout(buttons)

    def reset_view(self):
        self.plot.setXRange(-2, 12, padding=0)
        self.plot.setYRange(-2, 12, padding=0)
