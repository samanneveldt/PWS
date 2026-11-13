
import sys

from PySide6.QtWidgets import (
    QApplication,
    QMainWindow,
    QLabel,
)
from PySide6.QtCore import Qt


class FlightSimulator(QMainWindow):
    def __init__(self):
        super().__init__()

        self.setWindowTitle("PWS Flight Simulator")
        self.resize(1100, 700)

        label = QLabel("PWS Flight Simulator")
        label.setAlignment(Qt.AlignCenter)
        label.setStyleSheet(
            "font-size: 28px; font-weight: bold;"
        )

        self.setCentralWidget(label)


if __name__ == "__main__":
    app = QApplication(sys.argv)

    window = FlightSimulator()
    window.show()

    sys.exit(app.exec())
