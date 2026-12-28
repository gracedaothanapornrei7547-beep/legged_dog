#!/usr/bin/env python3
"""Parse and summarize MTTL v5 binary telemetry logs (32 B header + N * 256 B records)."""

import argparse
import io
import math
import struct
import sys
from typing import Dict, List, Tuple

HEADER_FMT = "<4sIIId2I"
HEADER_SIZE = struct.calcsize(HEADER_FMT)
RECORD_FMT = "<d7f4f20ff4B4B4f12f12f"
RECORD_SIZE = struct.calcsize(RECORD_FMT)

assert HEADER_SIZE == 32, f"Expected 32 B header, got {HEADER_SIZE}"
assert RECORD_SIZE == 256, f"Expected 256 B record, got {RECORD_SIZE}"

LEG_NAMES = ("FL", "FR", "BL", "BR")


def parse_stream(stream) -> Tuple[Dict, List[Dict]]:
    raw_hdr = stream.read(HEADER_SIZE)
    if len(raw_hdr) != HEADER_SIZE:
        raise ValueError("Truncated MTTL header")
    magic, version, rec_size, rate_x100, t0_unix, _, _ = struct.unpack(HEADER_FMT, raw_hdr)
    if magic != b"MTTL":
        raise ValueError(f"Invalid magic: {magic!r}")
    if version != 5 or rec_size != RECORD_SIZE:
        raise ValueError(f"Unsupported MTTL version={version}, record_size={rec_size}")

    hdr = {
        "version": version,
        "record_size": rec_size,
        "rate_hz": rate_x100 / 100.0,
        "t0_unix": t0_unix,
    }
    records: List[Dict] = []
    while True:
        chunk = stream.read(RECORD_SIZE)
        if not chunk:
            break
        if len(chunk) < RECORD_SIZE:
            break
        vals = struct.unpack(RECORD_FMT, chunk)
        idx = 0
        rec = {
            "t": vals[idx],
            "est_z": vals[idx + 1],
            "est_vz_world": vals[idx + 2],
            "est_vx_body": vals[idx + 3],
            "est_vy_body": vals[idx + 4],
            "est_roll": vals[idx + 5],
            "est_pitch": vals[idx + 6],
            "est_yaw": vals[idx + 7],
            "wrench_fz": vals[idx + 8],
            "wrench_mx": vals[idx + 9],
            "wrench_my": vals[idx + 10],
            "wrench_mz": vals[idx + 11],
            "support_w": vals[idx + 12:idx + 16],
            "fbody_z": vals[idx + 16:idx + 20],
            "confidence": vals[idx + 20:idx + 24],
            "body_tgt_z": vals[idx + 24:idx + 28],
            "foot_meas_z": vals[idx + 28:idx + 32],
            "max_tau_ff": vals[idx + 32],
            "n_contacts": vals[idx + 33],
            "valid": vals[idx + 34],
            "phase": vals[idx + 35],
            "contact_bits": vals[idx + 36],
            "bus_state": vals[idx + 37:idx + 41],
            "foot_body_vel": vals[idx + 41:idx + 45],
            "tau_leg": [vals[idx + 45 + 3 * i:idx + 48 + 3 * i] for i in range(4)],
            "tau_meas": [vals[idx + 57 + 3 * i:idx + 60 + 3 * i] for i in range(4)],
        }
        records.append(rec)
    return hdr, records


def print_stats(hdr: Dict, records: List[Dict]) -> None:
    if not records:
        print("No records found.")
        return
    n = len(records)
    dur = records[-1]["t"] - records[0]["t"]
    rolls_deg = [math.degrees(r["est_roll"]) for r in records]
    pitches_deg = [math.degrees(r["est_pitch"]) for r in records]
    roll_rms = math.sqrt(sum(x * x for x in rolls_deg) / n)
    pitch_rms = math.sqrt(sum(x * x for x in pitches_deg) / n)
    roll_max = max(abs(x) for x in rolls_deg)
    pitch_max = max(abs(x) for x in pitches_deg)

    max_tau_ff = max(abs(x) for r in records for leg in r["tau_leg"] for x in leg)
    max_tau_meas = max(abs(x) for r in records for leg in r["tau_meas"] for x in leg)
    sat_frames = sum(
        1 for r in records
        if any(abs(x) >= 17.0 - 1e-3 for leg in r["tau_leg"] for x in leg)
    )
    can_degraded = sum(1 for r in records if any(bs != 0 for bs in r["bus_state"]))

    print(f"MTTL v{hdr['version']} | frames={n} | duration={dur:.3f} s | rate={hdr['rate_hz']:.1f} Hz")
    print(f"Roll  RMS/Max: {roll_rms:.2f} / {roll_max:.2f} deg")
    print(f"Pitch RMS/Max: {pitch_rms:.2f} / {pitch_max:.2f} deg")
    print(f"Max |tau_ff| : {max_tau_ff:.2f} Nm | Max |tau_meas|: {max_tau_meas:.2f} Nm")
    print(f"Saturation (>=17 Nm) frames: {sat_frames}/{n} | CAN non-Active frames: {can_degraded}/{n}")


def save_plot(records: List[Dict], out_path: str) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    t = [r["t"] for r in records]
    fig, axes = plt.subplots(2, 2, figsize=(12, 7), sharex=True)

    ax = axes[0, 0]
    ax.plot(t, [math.degrees(r["est_roll"]) for r in records], label="roll (deg)")
    ax.plot(t, [math.degrees(r["est_pitch"]) for r in records], label="pitch (deg)")
    ax.plot(t, [r["est_vx_body"] * 10.0 for r in records], "--", label="vx*10 (dm/s)")
    ax.set_title("Attitude & Body Velocity")
    ax.set_ylabel("deg / dm/s")
    ax.grid(True, alpha=0.3)
    ax.legend(loc="best", fontsize=8)

    ax = axes[0, 1]
    for i, name in enumerate(LEG_NAMES):
        ax.plot(t, [r["fbody_z"][i] for r in records], label=f"{name} fz")
    ax.set_title("Vertical Ground Reaction Force (body frame)")
    ax.set_ylabel("N")
    ax.grid(True, alpha=0.3)
    ax.legend(loc="best", fontsize=8)

    ax = axes[1, 0]
    ax.plot(t, [r["max_tau_ff"] for r in records], label="max |tau_ff|")
    ax.plot(
        t,
        [max(abs(x) for leg in r["tau_meas"] for x in leg) for r in records],
        alpha=0.8,
        label="max |tau_meas|",
    )
    ax.axhline(17.0, color="r", linestyle="--", linewidth=1.0, label="17 Nm limit")
    ax.set_title("Peak Actuator Torque (Cmd vs Meas)")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Nm")
    ax.grid(True, alpha=0.3)
    ax.legend(loc="best", fontsize=8)

    ax = axes[1, 1]
    ax.plot(t, [r["body_tgt_z"][0] for r in records], label="FL tgt z")
    ax.plot(t, [r["foot_meas_z"][0] for r in records], label="FL meas z")
    ax2 = ax.twinx()
    ax2.step(t, [r["n_contacts"] for r in records], where="post", color="gray", alpha=0.5, label="n_contacts")
    ax2.set_ylabel("contacts")
    ax2.set_ylim(-0.5, 4.5)
    ax.set_title("Foot Z Tracking (FL) & Contact Count")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("m")
    ax.grid(True, alpha=0.3)
    ax.legend(loc="upper left", fontsize=8)

    fig.tight_layout()
    fig.savefig(out_path, dpi=150)
    plt.close(fig)
    print(f"Saved plot to {out_path}")


def run_self_test() -> int:
    buf = io.BytesIO()
    buf.write(struct.pack(HEADER_FMT, b"MTTL", 5, RECORD_SIZE, 50000, 1700000000.0, 0, 0))
    n_frames = 50
    for k in range(n_frames):
        t = k * 0.002
        vals = [
            t,
            0.23, 0.01, 0.35, -0.02, 0.03 * math.sin(t), -0.02 * math.cos(t), 0.1,
            113.0, 0.5, -0.4, 0.1,
            1.0, 0.0, 0.0, 1.0,
            56.5, 0.0, 0.0, 56.5,
            0.95, 0.05, 0.05, 0.95,
            -0.23, -0.18, -0.18, -0.23,
            -0.23, -0.181, -0.179, -0.23,
            8.5,
            2, 1, 1, 0b1001,
            0, 0, 0, 0,
            0.01, 0.35, 0.34, 0.02,
            1.1, 4.2, -8.5, 0.1, 0.2, 0.3, 0.1, 0.2, 0.3, -1.0, 4.1, 8.2,
            1.0, 4.0, -8.3, 0.1, 0.2, 0.25, 0.1, 0.15, 0.25, -0.95, 4.0, 8.0,
        ]
        buf.write(struct.pack(RECORD_FMT, *vals))

    buf.seek(0)
    hdr, recs = parse_stream(buf)
    assert hdr["version"] == 5 and abs(hdr["rate_hz"] - 500.0) < 1e-6
    assert len(recs) == n_frames
    assert abs(recs[10]["t"] - 0.02) < 1e-9
    assert abs(recs[10]["est_vx_body"] - 0.35) < 1e-6
    assert abs(recs[10]["tau_leg"][0][2] - (-8.5)) < 1e-6
    assert abs(recs[10]["tau_meas"][3][2] - 8.0) < 1e-6
    assert recs[10]["n_contacts"] == 2 and recs[10]["contact_bits"] == 0b1001
    print_stats(hdr, recs)
    print("SELF-TEST PASS")
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description="Parse and plot MTTL v5 telemetry binary logs.")
    parser.add_argument("bin_file", nargs="?", help="Path to legged_*.bin file")
    parser.add_argument("--stats-only", action="store_true", help="Print stats without plotting")
    parser.add_argument("--save", metavar="PNG", help="Save 2x2 summary figure to PNG path")
    parser.add_argument("--self-test", action="store_true", help="Run synthetic round-trip self-test")
    args = parser.parse_args()

    if args.self_test:
        return run_self_test()
    if not args.bin_file:
        parser.error("bin_file is required unless --self-test is specified")

    with open(args.bin_file, "rb") as f:
        hdr, recs = parse_stream(f)
    print_stats(hdr, recs)
    if args.save and not args.stats_only:
        save_plot(recs, args.save)
    return 0


if __name__ == "__main__":
    sys.exit(main())
