"""Write a synthetic recording with the same data fields as Hexa."""
import argparse
import csv
import math
from pathlib import Path


FIELDS = (
    "callback_time", "back_ax", "back_ay", "back_az", "back_gx", "back_gy", "back_gz",
    "SMCmr_pos", "SMCmr_vel", "SMCmr_trq", "SMCml_pos", "SMCml_vel", "SMCml_trq",
    "sampeling_Rate",
)
RATE_HZ = 200
STRIDE_SECONDS = 1.2
DURATION_SECONDS = 8


def samples():
    angular_rate = math.tau / STRIDE_SECONDS
    for sample in range(DURATION_SECONDS * RATE_HZ):
        time = sample / RATE_HZ
        phase = time * angular_rate
        right = 18 * math.sin(phase)
        left = 18 * math.sin(phase + math.pi)
        right_velocity = 18 * angular_rate * math.cos(phase)
        left_velocity = 18 * angular_rate * math.cos(phase + math.pi)
        yield (
            time, 0.02 * math.sin(phase), 0.0, 9.81, 0.0, 0.0, 0.0,
            right, right_velocity, 0.5 * math.sin(phase),
            -left, -left_velocity, -0.5 * math.sin(phase + math.pi), RATE_HZ,
        )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    rows = list(samples())
    peaks = [
        rows[i][0] for i in range(1, len(rows) - 1)
        if rows[i - 1][7] < rows[i][7] and rows[i][7] >= rows[i + 1][7]
    ]
    duration = (peaks[-1] - peaks[0]) / (len(peaks) - 1)
    cadence = 120 / duration
    assert len(rows) == DURATION_SECONDS * RATE_HZ
    assert all(len(row) == len(FIELDS) for row in rows)
    assert math.isclose(cadence, 100, rel_tol=0.005)

    with args.output.open("x", encoding="utf-8", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(FIELDS)
        writer.writerows(rows)
    print(f"Wrote {len(rows)} synthetic rows at {RATE_HZ} Hz and {cadence:.1f} steps/min")


if __name__ == "__main__":
    main()
