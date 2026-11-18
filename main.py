import sys
from PIL import Image, ImageDraw
from pathlib import Path
from PySide6.QtWidgets import QApplication
from PySide6.QtGui import QIcon, QPixmap, QImage
from interface import FlightSimulatorWindow

def create_rounded_icon(image_path, radius=55):
    # Afbeelding openen en vierkant maken
    image = Image.open(image_path).convert("RGBA")
    image = image.resize((256, 256), Image.Resampling.LANCZOS)

    # Transparant masker maken
    mask = Image.new("L", (256, 256), 0)
    draw = ImageDraw.Draw(mask)

    # Wit = zichtbaar, zwart = transparant
    draw.rounded_rectangle(
        (0, 0, 255, 255),
        radius=radius,
        fill=255
    )

    # Masker toepassen
    image.putalpha(mask)

    # Icoon verkleinen naar 90% van de oorspronkelijke grootte
    icon_size = 220
    image = image.resize(
        (icon_size, icon_size),
        Image.Resampling.LANCZOS
    )

    # Transparante achtergrond van 256 × 256
    canvas = Image.new("RGBA", (256, 256), (0, 0, 0, 0))

    # Icoon centreren
    offset = (256 - icon_size) // 2
    canvas.paste(image, (offset, offset), image)

    image = canvas

    # Pillow-afbeelding omzetten naar Qt
    data = image.tobytes("raw", "RGBA")

    qimage = QImage(
        data,
        image.width,
        image.height,
        image.width * 4,
        QImage.Format.Format_RGBA8888
    ).copy()

    return QIcon(QPixmap.fromImage(qimage))

app = QApplication(sys.argv)

icon_path = Path(__file__).resolve().parent / "assets" / "windroos.png"

if sys.platform == "darwin":
    icon = create_rounded_icon(icon_path, radius=55)
elif sys.platform == "win32":
    import ctypes

    set_app_id = ctypes.windll.shell32.SetCurrentProcessExplicitAppUserModelID
    set_app_id.argtypes = [ctypes.c_wchar_p]
    set_app_id.restype = ctypes.c_long
    result = set_app_id("PWS.FlightSimulator")
    icon = QIcon(str(icon_path))

app.setWindowIcon(icon)

window = FlightSimulatorWindow()
window.setWindowIcon(icon)
window.show()

sys.exit(app.exec())