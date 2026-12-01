#!/usr/bin/env python3
"""Rebuild obstacle images from recorded depth and display settings into a new .rrd."""
from __future__ import annotations

import argparse
import struct
import subprocess
import sys

import numpy as np
import rerun as rr
from rerun.experimental import RrdReader

SPEC_KEYS = ("fx_px", "cy_px", "cam_z_body_m", "tilt_sin", "tilt_cos",
             "z_band_min_body_m", "z_band_max_body_m", "depth_no_hit_m",
             "color_far_m")


def read_spec(reader: RrdReader, spec_keys) -> dict[str, float]:
    """Read the recording's static depth-display parameters."""
    spec: dict[str, float] = {}
    for ch in reader.stream():
        ep = str(ch.entity_path).lstrip("/")
        if not ep.startswith("meta/depth_view_spec/"):
            continue
        key = ep.split("/")[-1]
        b = ch.to_record_batch()
        if b.num_rows and "Scalars:scalars" in b.schema.names:
            spec[key] = float(b.column("Scalars:scalars")[-1].as_py()[0])
    return spec


def depth_frames(reader: RrdReader):
    """Yield camera, dimensions, uint16 depth in mm, and simulation time per frame."""
    for ch in reader.stream():
        ep = str(ch.entity_path).lstrip("/")
        if not ep.startswith("depth_camera/"):
            continue
        cam = ep.split("/")[-1]
        b = ch.to_record_batch()
        buf_col = b.column("DepthImage:buffer")
        fmt_col = b.column("DepthImage:format")
        st_col = b.column("sim_time")
        for i in range(b.num_rows):
            fmt = fmt_col[i].as_py()[0]
            w, h = int(fmt["width"]), int(fmt["height"])
            raw = np.asarray(buf_col[i].as_py()[0], dtype=np.uint8)
            u16 = raw.view("<u2")  # w*h uint16 millimetres
            if u16.size != w * h:  # guard malformed frame
                continue
            yield cam, w, h, u16, st_col[i].as_py()  # as_py() -> timedelta


def run_filter(bin_path: str, u16: np.ndarray, w: int, h: int,
               spec: dict[str, float]) -> np.ndarray:
    """Pipe one w*h uint16-mm frame through expand_obstacle_view -> (h,w,3) RGB."""
    header = struct.pack("<II", w, h) + struct.pack(
        "<9d", *[spec[k] for k in SPEC_KEYS])
    payload = header + u16.astype("<u2").tobytes()
    out = subprocess.run([bin_path], input=payload, stdout=subprocess.PIPE,
                          check=True).stdout
    return np.frombuffer(out, dtype=np.uint8).reshape(h, w, 3)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("input")
    ap.add_argument("-o", "--output", required=True)
    ap.add_argument("--filter-bin", default="build/expand_obstacle_view")
    args = ap.parse_args()

    # Reuse the source recording_id so the expanded output is the SAME
    # logical recording as the lean input (rather than a brand-new one) --
    # this is how replay.sh --expand can open both files and have the
    # viewer merge them into one blueprint instead of the obstacle_view
    # file standing alone with empty map/CBF/depth/telemetry panels.
    src_recordings = RrdReader(args.input).recordings()
    if src_recordings:
        src_id = src_recordings[0].recording_id
    else:
        src_id = None  # rr.init falls back to a fresh id -- won't merge
        print(f"expand_rrd: WARNING {args.input} has no recordings; "
              f"writing {args.output} with a fresh recording_id (it will "
              f"NOT merge with the source in the viewer).", file=sys.stderr)

    spec = read_spec(RrdReader(args.input), SPEC_KEYS)
    missing = [k for k in SPEC_KEYS if k not in spec]
    if missing:
        print(f"expand_rrd: WARNING meta/depth_view_spec missing {missing}; "
              f"cannot re-derive faithfully. Re-record with the provenance "
              f"entity (this build logs it).", file=sys.stderr)
        return 2

    rr.init("omninav", recording_id=src_id, spawn=False)
    rr.save(args.output)

    n = 0
    for cam, w, h, u16, t in depth_frames(RrdReader(args.input)):
        rgb = run_filter(args.filter_bin, u16, w, h, spec)
        rr.set_time("sim_time", duration=t)
        rr.log(f"obstacle_view/{cam}", rr.Image(rgb))
        n += 1

    print(f"expand_rrd: wrote {args.output} ({n} obstacle_view frames)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
