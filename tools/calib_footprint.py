#!/usr/bin/env python3
"""Measure the swept footprint from the chassis AABB and the four wheel sweep discs."""
import re
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
MODEL_XML = ROOT / "robot" / "mpo_700.xml"
CALIBRATION_MD = ROOT / "docs" / "CALIBRATION.md"
MODULES = ["front_left", "front_right", "back_left", "back_right"]

SECTION_BEGIN = "<!-- calib_footprint:begin -->"
SECTION_END = "<!-- calib_footprint:end -->"


def world_aabb_reach(model, data, geom_id):
    """Return the world-frame center and half-extents of a geom's bounding box."""
    c_local = model.geom_aabb[geom_id, 0:3]
    h_local = model.geom_aabb[geom_id, 3:6]
    r_mat = data.geom_xmat[geom_id].reshape(3, 3)
    c_world = data.geom_xpos[geom_id] + r_mat @ c_local
    h_world = np.abs(r_mat) @ h_local
    return c_world, h_world


def compute_envelope(model, data, verbose=True):
    """Return dimensions and source measurements after mj_forward at qpos0."""
    base_id = model.body("base_link").id
    # World x/y equals body x/y only at the unrotated reference pose.
    assert np.allclose(data.xquat[base_id], [1.0, 0.0, 0.0, 0.0]), (
        "base_link is not upright (identity quat) at qpos0 -- the world-frame "
        "shortcut below would silently mix in a rotation; fix this check "
        "before trusting the numbers.")
    assert np.allclose(data.xpos[base_id][:2], [0.0, 0.0]), (
        "base_link has a nonzero x/y offset at qpos0 -- world x/y would then "
        "differ from body-frame x/y.")

    # --- 1. Chassis collision AABB: base_link's own group-3 geom(s) --------
    chassis_lo = np.full(3, np.inf)
    chassis_hi = np.full(3, -np.inf)
    chassis_geoms = [g for g in range(model.ngeom)
                      if model.geom_bodyid[g] == base_id and model.geom_group[g] == 3]
    assert chassis_geoms, "base_link has no group-3 (collision) geoms"
    for g in chassis_geoms:
        c, h = world_aabb_reach(model, data, g)
        chassis_lo = np.minimum(chassis_lo, c - h)
        chassis_hi = np.maximum(chassis_hi, c + h)
    # Per-axis reach from the origin (body frame): the AABB need not be
    # centered at 0, so the binding side can be either corner.
    chassis_reach = np.maximum(np.abs(chassis_lo), np.abs(chassis_hi))
    if verbose:
        print(f"\nchassis AABB ({len(chassis_geoms)} group-3 geom(s) on base_link):")
        print(f"  lo={chassis_lo}")
        print(f"  hi={chassis_hi}")
        print(f"  reach from origin: x={chassis_reach[0]:.6f} y={chassis_reach[1]:.6f} "
              f"z={chassis_reach[2]:.6f} m")

    # --- 2. Per-module swept disc ------------------------------------------
    half_x = chassis_reach[0]
    half_y = chassis_reach[1]
    modules = []
    for m in MODULES:
        joint_name = f"mpo_700_caster_{m}_joint"
        wheel_body_name = f"mpo_700_wheel_{m}_link"
        jid = model.joint(joint_name).id
        wbid = model.body(wheel_body_name).id

        axis_pos = data.xanchor[jid].copy()  # world-frame steer-axis point
        axis_dir = data.xaxis[jid].copy()    # world-frame steer-axis direction (unit)
        wheel_pos = data.xpos[wbid].copy()   # world-frame wheel-center position

        offset = wheel_pos - axis_pos
        # Remove the along-axis component so only the in-steer-plane part of
        # the offset remains (general projection -- not just "drop z" --
        # though axis_dir happens to be +/-z here, verified below).
        offset_perp = offset - np.dot(offset, axis_dir) * axis_dir
        offset_perp_mag = float(np.linalg.norm(offset_perp))

        wheel_coll = [g for g in range(model.ngeom)
                      if model.geom_bodyid[g] == wbid and model.geom_group[g] == 3]
        assert len(wheel_coll) == 1, (
            f"{wheel_body_name}: expected exactly 1 group-3 geom, got {len(wheel_coll)}")
        wg = wheel_coll[0]
        assert model.geom_type[wg] == mujoco.mjtGeom.mjGEOM_SPHERE, (
            f"{wheel_body_name}'s collision geom is not a sphere -- "
            "the |offset|+radius disc formula assumes a spherical wheel hull.")
        wheel_radius = float(model.geom_size[wg, 0])

        disc_radius = offset_perp_mag + wheel_radius
        half_x = max(half_x, abs(axis_pos[0]) + disc_radius)
        half_y = max(half_y, abs(axis_pos[1]) + disc_radius)

        # Diagnostic only (not fed into the envelope): confirm the caster
        # housing hull itself stays inside the wheel-swept disc, so omitting
        # it from the formula (per design spec §3.1, which defines the
        # module term purely from the wheel offset + wheel radius) costs
        # nothing. Uses the same rotated-AABB helper as the chassis term.
        caster_geoms = [g for g in range(model.ngeom)
                        if model.geom_bodyid[g] == model.body(
                            f"mpo_700_caster_{m}_link").id and model.geom_group[g] == 3]
        caster_reach_from_axis = 0.0
        for cg in caster_geoms:
            c, h = world_aabb_reach(model, data, cg)
            # Farthest AABB corner from the steer axis, in the steer plane.
            for sx in (-1.0, 1.0):
                for sy in (-1.0, 1.0):
                    corner_xy = np.array([c[0] + sx * h[0], c[1] + sy * h[1]])
                    caster_reach_from_axis = max(
                        caster_reach_from_axis,
                        float(np.linalg.norm(corner_xy - axis_pos[:2])))

        modules.append(dict(
            name=m, axis_x=float(axis_pos[0]), axis_y=float(axis_pos[1]),
            offset_perp_mag=offset_perp_mag, wheel_radius=wheel_radius,
            disc_radius=disc_radius, caster_reach_from_axis=caster_reach_from_axis))
        if verbose:
            print(f"\nmodule {m}:")
            print(f"  steer axis (world/body xy) = ({axis_pos[0]:.6f}, {axis_pos[1]:.6f}) m, "
                  f"axis_dir={axis_dir}")
            print(f"  wheel offset from steer axis, in-plane magnitude = {offset_perp_mag:.6f} m")
            print(f"  wheel collision-sphere radius = {wheel_radius:.6f} m")
            print(f"  swept-disc radius = {disc_radius:.6f} m")
            print(f"  [diagnostic] caster housing farthest reach from steer axis "
                  f"= {caster_reach_from_axis:.6f} m (<= swept-disc radius: "
                  f"{caster_reach_from_axis <= disc_radius})")

    robot_half_x_m = half_x
    robot_half_y_m = half_y
    r_robot_m = float(np.hypot(robot_half_x_m, robot_half_y_m))

    if verbose:
        print(f"\n{'=' * 60}")
        print(f"robot_half_x_m = {robot_half_x_m:.6f}")
        print(f"robot_half_y_m = {robot_half_y_m:.6f}")
        print(f"r_robot_m      = {r_robot_m:.6f}")

    return dict(chassis_geoms=chassis_geoms, chassis_lo=chassis_lo, chassis_hi=chassis_hi,
                chassis_reach=chassis_reach, modules=modules,
                robot_half_x_m=robot_half_x_m, robot_half_y_m=robot_half_y_m,
                r_robot_m=r_robot_m)


def load_reference_model(model_xml=MODEL_XML):
    """Load `model_xml`, step MjData to the reference config (qpos0), and
    return (model, data) ready for compute_envelope()."""
    model = mujoco.MjModel.from_xml_path(str(model_xml))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)  # reference config (qpos0) -- no steps taken
    return model, data


def main():
    model, data = load_reference_model()
    print(f"Loaded {MODEL_XML.relative_to(ROOT)}: nbody={model.nbody} "
          f"ngeom={model.ngeom} njnt={model.njnt}")
    result = compute_envelope(model, data, verbose=True)
    write_calibration_md(result)
    return 0


def write_calibration_md(result):
    chassis_geoms, chassis_lo, chassis_hi, chassis_reach, modules = (
        result["chassis_geoms"], result["chassis_lo"], result["chassis_hi"],
        result["chassis_reach"], result["modules"])
    robot_half_x_m, robot_half_y_m, r_robot_m = (
        result["robot_half_x_m"], result["robot_half_y_m"], result["r_robot_m"])

    lines = []
    lines.append(SECTION_BEGIN)
    lines.append("## Footprint (`calib_footprint`)")
    lines.append("")
    lines.append(f"Run: `.venv/bin/python tools/calib_footprint.py`, reading "
                  f"`robot/mpo_700.xml` (design spec §3.1). Every number below "
                  f"comes from the compiled model — none is hand-entered.")
    lines.append("")
    lines.append("**Method:** for each axis, "
                  "`envelope_half = max(chassis AABB reach, max over 4 modules of "
                  "|steer_axis| + swept_disc_radius)`, where "
                  "`swept_disc_radius = |wheel-center offset from its steer axis, "
                  "projected onto the steer plane| + wheel collision-sphere radius`. "
                  "`r_robot_m = hypot(robot_half_x_m, robot_half_y_m)` (box-corner "
                  "distance — the smallest origin-centered circle containing the box).")
    lines.append("")
    lines.append("The swept disc models a full 360° sweep even though the real steer "
                  "range is ±100°. This costs nothing for the half-extents specifically: "
                  "a disc of radius r centered at (a, b) has axis reach `|a| + r` "
                  "(x) / `|b| + r` (y), and that maximum is realized at steer angle 0° "
                  "(wheel pointing straight out, y-extreme) or ±90° (x-extreme) — both "
                  "inside ±100° — so the ±100°-limited sweep reaches the identical "
                  "outward extreme the full disc does; the simplification only discards "
                  "unreachable INWARD slack, which the envelope never used anyway.")
    lines.append("")
    lines.append("**Raw ingredients (read from the model):**")
    lines.append("")
    lines.append("| Quantity | Value |")
    lines.append("|---|---|")
    lines.append(f"| Chassis group-3 geoms on `base_link` | {len(chassis_geoms)} |")
    lines.append(f"| Chassis AABB, world/body frame | lo=({chassis_lo[0]:.6f}, "
                  f"{chassis_lo[1]:.6f}, {chassis_lo[2]:.6f}), "
                  f"hi=({chassis_hi[0]:.6f}, {chassis_hi[1]:.6f}, {chassis_hi[2]:.6f}) m |")
    lines.append(f"| Chassis reach from origin (x, y, z) | ({chassis_reach[0]:.6f}, "
                  f"{chassis_reach[1]:.6f}, {chassis_reach[2]:.6f}) m |")
    for m in modules:
        lines.append(f"| `{m['name']}` steer axis (x, y) | "
                      f"({m['axis_x']:.6f}, {m['axis_y']:.6f}) m |")
        lines.append(f"| `{m['name']}` wheel offset (in steer plane) | "
                      f"{m['offset_perp_mag']:.6f} m |")
        lines.append(f"| `{m['name']}` wheel collision-sphere radius | "
                      f"{m['wheel_radius']:.6f} m |")
        lines.append(f"| `{m['name']}` swept-disc radius | {m['disc_radius']:.6f} m |")
        lines.append(f"| `{m['name']}` caster-housing reach from steer axis "
                      f"[diagnostic, confirms the housing sits inside the wheel's "
                      f"swept disc so omitting it from the formula is safe] | "
                      f"{m['caster_reach_from_axis']:.6f} m "
                      f"(<= {m['disc_radius']:.6f}: "
                      f"{m['caster_reach_from_axis'] <= m['disc_radius']}) |")
    lines.append("")
    lines.append("**Derived (written into `src/core/params.h`, 4 decimals):**")
    lines.append("")
    lines.append("| Param | Value |")
    lines.append("|---|---|")
    lines.append(f"| `robot_half_x_m` | {robot_half_x_m:.6f} m |")
    lines.append(f"| `robot_half_y_m` | {robot_half_y_m:.6f} m |")
    lines.append(f"| `r_robot_m` | {r_robot_m:.6f} m |")
    lines.append("")
    lines.append("The former automated model/Params regeneration guard was removed "
                  "with the project test suite. Review these measurements against "
                  "`src/core/params.h` explicitly before changing safety constants.")
    lines.append("")
    lines.append(SECTION_END)
    section = "\n".join(lines) + "\n"

    if CALIBRATION_MD.exists():
        text = CALIBRATION_MD.read_text()
    else:
        text = ("# Calibration\n\n"
                "Measured provenance for `src/core/params.h`'s `[measured: ...]`-tagged "
                "fields (design spec §4/§5). Each section below is written by its "
                "calibration script/runner; re-run the listed command to regenerate.\n\n")

    if SECTION_BEGIN in text and SECTION_END in text:
        pattern = re.compile(
            re.escape(SECTION_BEGIN) + r".*?" + re.escape(SECTION_END) + r"\n?",
            re.DOTALL)
        text = pattern.sub(section, text)
    else:
        if not text.endswith("\n\n"):
            text += "\n" if text.endswith("\n") else "\n\n"
        text += section

    CALIBRATION_MD.write_text(text)
    print(f"\nWrote {CALIBRATION_MD.relative_to(ROOT)}")


if __name__ == "__main__":
    raise SystemExit(main())
