#!/usr/bin/env python3
"""Regenerate the 31 encoder-delay experiments and chart with Python 3.9+."""

import argparse
import csv
from pathlib import Path

import fusion_demo as model


VISUALIZER = "https://thomasthelliez.com/blog/resources/sensor-fusion-visualizer/"
DELAYS_MS = range(0, 301, 10)
HIGHLIGHT_MS = 200
CSV_NAME = "delay-comparison.csv"
SVG_NAME = "delay-comparison.svg"


def run_sweep():
    """Vary arrival times only. Preserve every capture and the 12 s horizon."""
    imu, packets, truth = model.generate()
    rows = []
    for delay_ms in DELAYS_MS:
        delayed = [
            dict(p, arrival_s=round(p["capture_s"] + delay_ms / 1000, 8))
            for p in packets
        ]
        _, scores = model.evaluate(imu, delayed, truth)
        rows.append({
            "encoder_delay_ms": delay_ms,
            "aligned_fusion_rmse_deg": scores["aligned_fusion"]["rmse_deg"],
            "stale_fusion_rmse_deg": scores["wrong_time_fusion"]["rmse_deg"],
            "gyro_only_rmse_deg": scores["gyro_only"]["rmse_deg"],
            "gyro_bias_deg_s": 0.8,
            "gain_per_update": model.GAIN,
            "imu_hz": 100,
            "encoders_hz": 20,
            "duration_s": int(model.DURATION),
            "author": "Thomas Thelliez",
            "scenario_url": f"{VISUALIZER}#v=1&delay={delay_ms}&bias=0.8&gain={model.GAIN}",
        })
    return rows


def draw_chart(rows):
    """Plot all three estimates and mark the default 200 ms experiment."""
    focus = next(r for r in rows if r["encoder_delay_ms"] == HIGHLIGHT_MS)
    lines = [
        '<svg xmlns="http://www.w3.org/2000/svg" width="912" height="600" viewBox="0 0 912 600" role="img" aria-labelledby="title desc">',
        '<title id="title">How encoder delay changes heading error</title>',
        '<desc id="desc">Thomas Thelliez, Sensor Fusion Visualizer, model v1. '
        f'After {HIGHLIGHT_MS} milliseconds of encoder delay, simulated yaw RMSE is '
        f'{focus["stale_fusion_rmse_deg"]:.3f} degrees for stale fusion, '
        f'{focus["gyro_only_rmse_deg"]:.3f} for gyro alone and '
        f'{focus["aligned_fusion_rmse_deg"]:.3f} for aligned fusion. '
        'Each point covers 12 seconds of synthetic data, with a 100 Hz gyro, 20 Hz encoders, '
        'gyro bias of +0.8 degrees per second, gain 0.15 and no wheel slip.</desc>',
        '<rect width="912" height="600" rx="14" fill="#f5f8fa"/>',
        '<g font-family="Arial, Helvetica, sans-serif" fill="#122e43">',
        '<text x="34" y="46" font-size="32" font-weight="bold">How encoder delay changes heading error</text>',
        '<text x="34" y="80" font-size="21">Yaw RMSE (degrees) over 12 s of simulated motion</text>',
        '<rect x="72" y="110" width="600" height="336" fill="#fff"/>',
        '<rect x="692" y="110" width="192" height="336" rx="12" fill="#e5edf2"/>',
        f'<text x="788" y="147" font-size="24" font-weight="bold" text-anchor="middle">At {HIGHLIGHT_MS} ms</text>',
    ]

    def x(ms):
        return 72 + 2 * ms

    def y(rmse):
        return 446 - 28 * rmse

    for degrees in range(0, 13, 2):
        lines.extend([
            f'<path d="M72 {y(degrees)}H672" stroke="#cfdae2" stroke-width="1.5"/>',
            f'<text x="56" y="{y(degrees)+7}" text-anchor="end" font-size="20">{degrees}</text>',
        ])
    for ms in range(0, 301, 50):
        highlight = ms == HIGHLIGHT_MS
        style = ('stroke="#53657d" stroke-width="2" stroke-dasharray="5 6"'
                 if highlight else 'stroke="#d7e4eb" stroke-width="1"')
        weight = "bold" if highlight else "normal"
        lines.extend([
            f'<path d="M{x(ms)} 110V446" {style}/>',
            f'<text x="{x(ms)}" y="474" font-size="20" text-anchor="middle" font-weight="{weight}">{ms}</text>',
        ])

    series = [
        ("stale_fusion_rmse_deg", "Stale fusion", "#ac3b24", "12 7"),
        ("gyro_only_rmse_deg", "Gyro only", "#59677a", "2 8"),
        ("aligned_fusion_rmse_deg", "Aligned fusion", "#0b629c", ""),
    ]
    for index, (field, label, color, dash) in enumerate(series):
        points = " ".join(f'{x(r["encoder_delay_ms"])},{y(r[field]):.3f}' for r in rows)
        dashed = f' stroke-dasharray="{dash}"' if dash else ""
        label_y = 187 + 89 * index
        lines.extend([
            f'<polyline points="{points}" fill="none" stroke="{color}" stroke-width="4" stroke-linecap="round"{dashed}/>',
            f'<circle cx="{x(HIGHLIGHT_MS)}" cy="{y(focus[field]):.3f}" r="7" stroke="#fff" stroke-width="2.5" fill="{color}"/>',
            f'<g fill="{color}"><text x="709" y="{label_y}" font-size="21">{label}</text>'
            f'<text x="709" y="{label_y+36}" font-size="29" font-weight="bold">{focus[field]:.3f}°</text></g>',
            f'<path d="M828 {label_y+26}h38" stroke-width="4" stroke-linecap="round" stroke="{color}"{dashed}/>',
        ])

    lines.extend([
        '<text x="372" y="506" font-size="22" text-anchor="middle">Encoder delay (ms)</text>',
        '<text x="34" y="545" font-size="19">100 Hz gyro · +0.8°/s bias · 20 Hz encoders · 0.15 gain · No wheel slip</text>',
        f'<a href="{VISUALIZER}"><text x="34" y="578" fill="#225c73" font-size="17">'
        'Thomas Thelliez · Model v1 · thomasthelliez.com/blog/resources/sensor-fusion-visualizer/</text></a>',
        '</g></svg>',
    ])
    return "\n".join(lines) + "\n"


def write_comparison(rows, directory):
    directory.mkdir(parents=True, exist_ok=True)
    with (directory / CSV_NAME).open("w", encoding="utf-8", newline="") as out:
        writer = csv.DictWriter(out, fieldnames=list(rows[0]), lineterminator="\n")
        writer.writeheader()
        for row in rows:
            writer.writerow({k: format(v, ".9f") if k.endswith("_rmse_deg") else v
                             for k, v in row.items()})
    (directory / SVG_NAME).write_bytes(draw_chart(rows).encode("utf-8"))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path, default=Path("build/sensor-fusion"),
                        help="Directory for the CSV and SVG (default: build/sensor-fusion)")
    output = parser.parse_args().output_dir
    rows = run_sweep()
    write_comparison(rows, output)
    print(f"{len(rows)} simulated runs saved to {output / CSV_NAME} and {output / SVG_NAME}")


if __name__ == "__main__":
    main()
