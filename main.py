import sys
from PySide6.QtWidgets import QApplication
from interface import FlightSimulatorWindow

app = QApplication(sys.argv)

window = FlightSimulatorWindow()
window.show()

sys.exit(app.exec())