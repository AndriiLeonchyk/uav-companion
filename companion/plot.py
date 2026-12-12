"""Plot a flight CSV:  python -m companion.plot logs/flight_X.csv [-o out.png]"""

from __future__ import annotations

import argparse
import csv
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.ticker import MaxNLocator  # noqa: E402


def _num(v: str):
    return float(v) if v not in ("", None) else float("nan")


def load(path: str | Path) -> dict[str, list]:
    with open(path, newline="") as f:
        rows = list(csv.DictReader(f))
    if not rows:
        raise ValueError(f"{path} has no data rows")
    t0 = float(rows[0]["timestamp"])
    cols: dict[str, list] = {"t": [float(r["timestamp"]) - t0 for r in rows],
                             "mode": [r["mode"] for r in rows]}
    for k in ("lat", "lon", "alt_rel", "groundspeed", "battery_voltage",
              "battery_remaining", "gps_sats"):
        cols[k] = [_num(r[k]) for r in rows]
    return cols


def plot(path: str | Path, out: str | Path | None = None) -> Path:
    d = load(path)
    out = Path(out) if out else Path(path).with_suffix(".png")
    fig, ax = plt.subplots(2, 2, figsize=(12, 8))
    fig.suptitle(Path(path).name)

    ax[0, 0].plot(d["t"], d["alt_rel"])
    ax[0, 0].set(title="Altitude (rel. home)", xlabel="s", ylabel="m")

    ax[0, 1].plot(d["t"], d["battery_remaining"], label="%")
    ax[0, 1].set(title="Battery", xlabel="s", ylabel="%")
    v = ax[0, 1].twinx()
    v.plot(d["t"], d["battery_voltage"], color="tab:orange", label="V")
    v.set_ylabel("V")

    ax[1, 0].plot(d["t"], d["groundspeed"], label="groundspeed, m/s")
    ax[1, 0].plot(d["t"], d["gps_sats"], label="GPS sats")
    ax[1, 0].set(title="Speed / GPS", xlabel="s")
    ax[1, 0].legend()

    ax[1, 1].plot(d["lon"], d["lat"])
    ax[1, 1].set(title="Track", xlabel="lon", ylabel="lat")
    ax[1, 1].set_aspect("equal", adjustable="datalim")
    ax[1, 1].ticklabel_format(useOffset=False, style="plain")  # show real coordinates
    ax[1, 1].xaxis.set_major_locator(MaxNLocator(4))  # long lon labels would overlap

    # Mark flight mode changes on the time plots
    prev = None
    for t, m in zip(d["t"], d["mode"]):
        if m != prev and m:
            for a in (ax[0, 0], ax[0, 1], ax[1, 0]):
                a.axvline(t, color="grey", lw=0.6, ls="--")
            ax[0, 0].annotate(m, (t, 0), xycoords=("data", "axes fraction"),
                              rotation=90, fontsize=7, va="bottom")
        prev = m

    for a in ax.flat:
        a.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(out, dpi=120)
    plt.close(fig)
    return out


def main() -> None:
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("csv")
    p.add_argument("-o", "--out")
    a = p.parse_args()
    print(plot(a.csv, a.out))


if __name__ == "__main__":
    main()
