
import csv
from pathlib import Path
from datetime import datetime

DATA_FOLDER = Path(__file__).resolve().parent / "flight_data"


class FlightLogger:
    def __init__(self):
        self.file = None
        self.writer = None

    def start(self):
        # Sluit een eventueel vorig meetbestand
        self.stop()

        DATA_FOLDER.mkdir(exist_ok=True)

        timestamp = datetime.now().strftime(
            "%Y%m%d_%H%M%S_%f"
        )

        path = DATA_FOLDER / f"vlucht_{timestamp}.csv"

        self.file = open(
            path, "w", newline="", encoding="utf-8"
        )

        self.writer = csv.writer(self.file)

        # Kolomnamen
        self.writer.writerow([
            "time",
            "xte",
            "heading_kp",
            "heading_ki",
            "heading_kd",
            "lookahead",
            "airspeed",
            "route"
        ])

        return path

    def record(self, simulation):
        if self.writer is None:
            return

        self.writer.writerow([
            simulation.time,
            simulation.cross_track_error,
            simulation.heading_pid.Kp,
            simulation.heading_pid.Ki,
            simulation.heading_pid.Kd,
            simulation.lookahead_distance,
            simulation.airspeed,
            getattr(simulation, "selected_route", "")
        ])

    def stop(self):
        if self.file is not None:
            self.file.close()

        self.file = None
        self.writer = None
