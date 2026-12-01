#!/usr/bin/env python3
"""Convert the vendored MPO-700 Xacro and meshes to MJCF using a staged copy."""

import re
import shutil
import subprocess
import sys
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np

ROOT = Path(__file__).resolve().parent.parent

# ── injected model constants ──────────────────────────────────────────────────
TIMESTEP_S = 0.005
STEER_RANGE_RAD = 1.7453292519943295  # +-100 deg: 200 deg total travel
STEER_DAMPING, STEER_ARMATURE = 2.0, 0.05
DRIVE_DAMPING, DRIVE_ARMATURE = 0.1, 0.02
CAM_H_M, CAM_TILT_SIN, CAM_TILT_COS = 0.28, 0.208, 0.978  # 12 deg down-tilt
CAMERAS = [  # name, pos (BODY), xyaxes (right, up) — looks along -z
    ("cam_front", f"0.30 0 {CAM_H_M}",  f"0 -1 0  {CAM_TILT_SIN} 0 {CAM_TILT_COS}"),
    ("cam_left",  f"0 0.25 {CAM_H_M}",  f"1 0 0  0 {CAM_TILT_SIN} {CAM_TILT_COS}"),
    ("cam_back",  f"-0.28 0 {CAM_H_M}", f"0 1 0  -{CAM_TILT_SIN} 0 {CAM_TILT_COS}"),
    ("cam_right", f"0 -0.25 {CAM_H_M}", f"-1 0 0  0 -{CAM_TILT_SIN} {CAM_TILT_COS}"),
]
CAM_FOVY_DEG = 58.0
SRC = ROOT / "third_party" / "neobotix_mpo700"
BUILD = ROOT / "build-conv"
STAGED = BUILD / "staged"
OUT_DIR = ROOT / "robot"
MESH_DIR = OUT_DIR / "meshes"
XACRO_BIN = ROOT / ".venv" / "bin" / "xacro"

EXPECT_STEER = [f"mpo_700_caster_{p}_joint"
                for p in ("front_left", "front_right", "back_left", "back_right")]
EXPECT_DRIVE = [f"mpo_700_wheel_{p}_joint"
                for p in ("front_left", "front_right", "back_left", "back_right")]

checks: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    checks.append((name, ok, detail))
    print(f"  {'PASS' if ok else 'FAIL'}  {name}" + (f"  ({detail})" if detail else ""))


def stage() -> None:
    print("[1/6] staging + property rewrite")
    if BUILD.exists():
        shutil.rmtree(BUILD)
    shutil.copytree(SRC, STAGED)
    n_find = n_odm = 0
    for f in STAGED.rglob("*.xacro"):
        text = f.read_text()
        text, k = re.subn(r"\$\(find neo_simulation2\)", str(STAGED), text)
        n_find += k
        if f.name == "mpo_700.urdf.xacro":
            text, k = re.subn(
                r'(<xacro:property name="ODM_joint_type" value=")fixed("/>)',
                r"\1continuous\2", text)
            n_odm = k
        f.write_text(text)
    check("staged: $(find) refs resolved", n_find > 0, f"{n_find} refs")
    check("staged: ODM_joint_type fixed->continuous", n_odm == 1, f"{n_odm} rewrite")


def expand() -> Path:
    print("[2/6] xacro expansion (use_gazebo:=false)")
    urdf_path = BUILD / "mpo_700_raw.urdf"
    top = STAGED / "robots" / "mpo_700" / "mpo_700.urdf.xacro"
    res = subprocess.run(
        [str(XACRO_BIN), str(top), "use_gazebo:=false", "-o", str(urdf_path)],
        capture_output=True, text=True)
    if res.returncode != 0:
        print(res.stderr)
    check("xacro expanded", res.returncode == 0 and urdf_path.exists())
    text = urdf_path.read_text()
    check("no <gazebo> tags in output", "<gazebo" not in text)
    check("no 'fixed' module joints in output",
          'type="fixed"' not in text or
          all(j not in text.split(f'type="fixed"')[0][-200:] for j in ("caster", "wheel")),
          "module joints should be continuous")
    return urdf_path


def rewrite_urdf(urdf_path: Path) -> tuple[Path, list[Path]]:
    print("[3/6] URDF rewrite (drop lidars, mesh refs -> .obj, <mujoco> extension)")
    tree = ET.parse(urdf_path)
    robot = tree.getroot()
    # Drop upstream's two SICK lidar links: their URDF mount origins place the
    # scanners floating OFF the chassis corners (geom centers x=+-0.337,
    # y=+-0.287 vs body outline x<=0.325, y<=0.253 -- measured 2026-07-04).
    # Our robot carries depth cameras instead; repositioning the towers would
    # be guessing the real mounts. Mesh stays vendored upstream for reference.
    dropped = 0
    for el in list(robot):
        name = el.get("name") or ""
        if el.tag in ("link", "joint") and name.startswith("lidar_"):
            robot.remove(el)
            dropped += 1
    check("upstream lidar links dropped (floating mounts)", dropped == 4,
          f"{dropped} elements (2 links + 2 joints)")
    dae_files: dict[str, Path] = {}
    for mesh in robot.iter("mesh"):
        fn = mesh.get("filename", "")
        m = re.match(r"package://neo_simulation2/(.+\.dae)$", fn, re.IGNORECASE)
        if not m:
            continue
        rel = m.group(1)
        dae = SRC / rel
        base = Path(rel).stem
        dae_files[base] = dae
        mesh.set("filename", base + ".obj")
    # MuJoCo URDF extension: meshdir + robust inertia + keep visual geoms.
    mj = ET.Element("mujoco")
    ET.SubElement(mj, "compiler", {
        "meshdir": str(MESH_DIR),
        "balanceinertia": "true",
        "discardvisual": "false",
        # URDF default fusestatic=true fuses the welded root (base_link) INTO
        # the world, silently dropping its 140 kg and leaving the casters as
        # first-level bodies. Keep the real body tree.
        "fusestatic": "false",
    })
    robot.insert(0, mj)
    out = BUILD / "mpo_700.urdf"
    tree.write(out)
    missing = [str(p) for p in dae_files.values() if not p.exists()]
    check("all referenced DAEs exist in third_party",
          not missing, f"{len(dae_files)} meshes" + (f"; MISSING {missing}" if missing else ""))
    return out, sorted(set(dae_files.values()))


def convert_meshes(daes: list[Path]) -> None:
    print("[4/6] DAE -> OBJ (trimesh, raw coordinates preserved)")
    import trimesh
    if MESH_DIR.exists():
        shutil.rmtree(MESH_DIR)  # no orphaned OBJs from earlier runs
    MESH_DIR.mkdir(parents=True, exist_ok=True)
    for dae in daes:
        mesh = trimesh.load(str(dae), force="mesh")
        obj = MESH_DIR / (dae.stem + ".obj")
        mesh.export(str(obj), header="Exported by Trimesh")
        ext = mesh.bounds[1] - mesh.bounds[0]
        print(f"    {dae.name:28s} -> {obj.name:28s} "
              f"v={len(mesh.vertices):6d} extent(raw)=[{ext[0]:.0f} {ext[1]:.0f} {ext[2]:.0f}]")
    check("meshes converted", all((MESH_DIR / (d.stem + '.obj')).exists() for d in daes))


def inject_robot_extras(tree: ET.ElementTree) -> None:
    """Body-level additions MJCF <include> cannot inject (plan deviation #1)."""
    root = tree.getroot()
    opt = root.find("option")
    if opt is None:
        opt = ET.Element("option")
        root.insert(1, opt)
    opt.set("timestep", str(TIMESTEP_S))
    base = root.find("worldbody").find("body")     # base_link
    if base.find("freejoint") is None:
        base.insert(0, ET.Element("freejoint", {"name": "base_free"}))
    # Set initial freejoint position so wheels rest exactly on the default floor (z=0):
    # wheel_center_z = caster_z(0.22) + wheel_offset_z(-0.12) = 0.10 m above base_link;
    # wheel_radius ≈ 0.09 m → base_link rests at z = -(0.10 - 0.09) = -0.01 m.
    # This avoids a 10 mm drop-and-bounce that would spin unactuated casters.
    base.set("pos", "0 0 -0.01")
    for name, pos, xyaxes in CAMERAS:
        ET.SubElement(base, "camera", {"name": name, "pos": pos,
                                       "xyaxes": xyaxes, "fovy": str(CAM_FOVY_DEG)})
    for joint in root.iter("joint"):
        n = joint.get("name") or ""
        if "caster" in n:
            joint.set("damping", str(STEER_DAMPING))
            joint.set("armature", str(STEER_ARMATURE))
            joint.set("limited", "true")
            joint.set("range", f"-{STEER_RANGE_RAD} {STEER_RANGE_RAD}")
        elif "wheel" in n:
            joint.set("damping", str(DRIVE_DAMPING))
            joint.set("armature", str(DRIVE_ARMATURE))
    # Self-collision excludes (root-level <contact> section). The wheel spheres
    # nest inside the chassis/caster hulls by design; without excludes the
    # settle impulse wedges a sphere against the body hull (observed: ~31 mm
    # penetration locking casters at -83 deg against 216 N*m of servo torque).
    # Exclude exactly the 12 internal pairs — robot-vs-world collision (walls,
    # obstacles, floor) stays fully active on every hull.
    contact = root.find("contact")
    if contact is None:
        contact = ET.SubElement(root, "contact")
    for p in ("front_left", "front_right", "back_left", "back_right"):
        caster = f"mpo_700_caster_{p}_link"
        wheel = f"mpo_700_wheel_{p}_link"
        for b1, b2 in (("base_link", caster), ("base_link", wheel), (caster, wheel)):
            ET.SubElement(contact, "exclude", {"body1": b1, "body2": b2})


def build_mjcf(urdf: Path) -> Path:
    print("[5/6] URDF -> MJCF via MuJoCo compiler")
    import mujoco
    model = mujoco.MjModel.from_xml_path(str(urdf))
    out = OUT_DIR / "mpo_700.xml"
    mujoco.mj_saveLastXML(str(out), model)
    # Portability: the saved MJCF bakes the absolute meshdir; relativize it
    # (meshdir resolves relative to the MJCF's own directory).
    out.write_text(out.read_text().replace(str(MESH_DIR), "meshes"))
    check("URDF loads + MJCF saved (relative meshdir)",
          out.exists() and str(MESH_DIR) not in out.read_text())
    # Cosmetics: collision geoms -> group 3 (hidden in MuJoCo viewers by
    # default: geomgroup mask enables 0-2), so the default view is the visual
    # robot (real wheel discs), not the contact spheres. Physics unchanged.
    # Rule: the URDF importer tags visual geoms group="1"; collision geoms
    # carry no group attribute.
    tree = ET.parse(out)
    n_coll = 0
    for geom in tree.getroot().iter("geom"):
        if geom.get("group") is None:
            geom.set("group", "3")
            n_coll += 1
    check("collision geoms hidden by default (group 3)", n_coll > 0,
          f"{n_coll} geoms")
    inject_robot_extras(tree)
    tree.write(out)
    return out


def verify(mjcf: Path) -> None:
    print("[6/6] verification")
    import mujoco
    model = mujoco.MjModel.from_xml_path(str(mjcf))
    check("saved MJCF reloads standalone", True)

    names = [model.joint(i).name for i in range(model.njnt)]
    hinges = [n for i, n in enumerate(names)
              if model.jnt_type[i] == mujoco.mjtJoint.mjJNT_HINGE]
    steer_ok = all(j in hinges for j in EXPECT_STEER)
    drive_ok = all(j in hinges for j in EXPECT_DRIVE)
    check("4 steer joints (hinge, was 'fixed' upstream)", steer_ok, ", ".join(EXPECT_STEER))
    check("4 drive joints (hinge)", drive_ok, ", ".join(EXPECT_DRIVE))
    steer_idxs = [i for i, n in enumerate(names) if n in EXPECT_STEER]
    steer_limited_ok = all(model.jnt_limited[i] == 1 for i in steer_idxs)
    steer_range_ok = all(
        abs(model.jnt_range[i, 0] - (-1.74533)) < 1e-4 and
        abs(model.jnt_range[i, 1] -   1.74533)  < 1e-4
        for i in steer_idxs
    )
    check("steer joints limited +-100 deg (+-1.74533 rad +-1e-4)",
          steer_limited_ok and steer_range_ok,
          f"limited={[int(model.jnt_limited[i]) for i in steer_idxs]}, "
          f"ranges={[list(model.jnt_range[i]) for i in steer_idxs]}")
    check("DOF count nv == 14 (freejoint 6 + 8 module hinges)", model.nv == 14,
          f"nv={model.nv} njnt={model.njnt} nbody={model.nbody} ngeom={model.ngeom}")
    cam_names = sorted(model.camera(i).name for i in range(model.ncam))
    check("4 cameras injected",
          cam_names == ["cam_back", "cam_front", "cam_left", "cam_right"],
          str(cam_names))
    check("12 self-collision excludes (base x modules, caster x own wheel)",
          model.nexclude == 12, f"nexclude={model.nexclude}")
    ghost = [model.body(b).name for b in range(1, model.nbody)
             if model.body_geomnum[b] > 0 and not any(
                 model.geom_contype[g] or model.geom_conaffinity[g]
                 for g in range(model.body_geomadr[b],
                                model.body_geomadr[b] + model.body_geomnum[b]))]
    check("every geom-bearing body collides with the world", not ghost,
          f"ghost bodies: {ghost}" if ghost else "all hulls active")
    mass = float(model.body_mass.sum())
    check("total mass plausible (140 kg body + modules)", 150.0 < mass < 260.0,
          f"{mass:.1f} kg")

    # --- settle test: freejoint + floor, 3 s under gravity -------------------
    tree = ET.parse(mjcf)
    root = tree.getroot()
    # The settle scene is written under build-conv/, so the MJCF's relative
    # meshdir would resolve wrong there — point this copy at the absolute dir.
    root.find("compiler").set("meshdir", str(MESH_DIR))
    wb = root.find("worldbody")
    base = wb.find("body")
    # freejoint is already injected by inject_robot_extras — do NOT add a second one.
    pos = [float(v) for v in (base.get("pos") or "0 0 0").split()]
    pos[2] += 0.05
    base.set("pos", " ".join(str(v) for v in pos))
    ET.SubElement(wb, "geom", {"name": "floor", "type": "plane", "size": "5 5 0.1"})
    ET.SubElement(wb, "light", {"pos": "0 0 3", "dir": "0 0 -1"})
    scene = BUILD / "settle_scene.xml"
    tree.write(scene)

    m2 = mujoco.MjModel.from_xml_path(str(scene))
    d2 = mujoco.MjData(m2)
    steps = int(3.0 / m2.opt.timestep)
    for _ in range(steps):
        mujoco.mj_step(m2, d2)
    finite = bool(np.isfinite(d2.qpos).all() and np.isfinite(d2.qvel).all())
    z = float(d2.qpos[2])
    quat_w = abs(float(d2.qpos[3]))
    speed = float(np.linalg.norm(d2.qvel[:3]))
    check("settle: state finite after 3 s", finite)
    check("settle: upright (|quat_w| > 0.99)", quat_w > 0.99, f"quat_w={quat_w:.4f}")
    check("settle: resting height sane (-0.05 < z < 0.30 m)", -0.05 < z < 0.30,
          f"z={z:.4f} m")
    check("settle: at rest (|v| < 0.05 m/s)", speed < 0.05, f"|v|={speed:.4f} m/s")


def main() -> int:
    stage()
    raw = expand()
    urdf, daes = rewrite_urdf(raw)
    convert_meshes(daes)
    mjcf = build_mjcf(urdf)
    verify(mjcf)
    n_fail = sum(1 for _, ok, _ in checks if not ok)
    print(f"\n{'=' * 60}\nRESULT: {len(checks) - n_fail}/{len(checks)} checks passed"
          + (f"  -- {n_fail} FAILED" if n_fail else "  -- conversion PASSED"))
    return 1 if n_fail else 0


if __name__ == "__main__":
    sys.exit(main())
