
import csv
import math
from pathlib import Path

import matplotlib.pyplot as plt

DATA_FOLDER = Path(__file__).resolve().parent / "flight_data"


def load_flight(path):
    times = []
    errors = []

    with open(path, "r", encoding="utf-8") as file:
        reader = csv.DictReader(file)

        rows = list(reader)

    if not rows:
        return None

    for row in rows:
        times.append(float(row["time"]))
        errors.append(float(row["xte"]))

    first = rows[0]

    label = (
        f"{path.stem}\n"
        f"Kp={first['heading_kp']} "
        f"Ki={first['heading_ki']} "
        f"Kd={first['heading_kd']} "
        f"LA={float(first['lookahead']):.0f}m"
    )

    return times, errors, label


def main():
    files = sorted(DATA_FOLDER.glob("vlucht_*.csv"))

    if not files:
        print("Er zijn nog geen vluchten opgeslagen.")
        return

    plt.figure(figsize=(12, 6))

    for path in files:
        result = load_flight(path)

        if result is None:
            continue

        times, errors, label = result
        average_xte = sum(abs(e) for e in errors) / len(errors)
        maximum_xte = max(abs(e) for e in errors)

        rms_xte = math.sqrt(
            sum(e**2 for e in errors) / len(errors)
        )

        print(f"\n{path.name}")
        print(f"Gemiddelde XTE: {average_xte:.2f} m")
        print(f"Maximale XTE: {maximum_xte:.2f} m")
        print(f"RMS-XTE: {rms_xte:.2f} m")

        plt.plot(times, errors, label=label)

    plt.xlabel("Vliegtijd (seconden)")
    plt.ylabel("Cross-track error (meters)")
    plt.title("Vergelijking van routeafwijkingen")
    plt.grid(True, alpha=0.3)
    plt.legend(fontsize=8)
    plt.tight_layout()
    plt.show()


if __name__ == "__main__":
    main()
