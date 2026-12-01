"""Build a display-only URDF from the MJCF and vendored meshes; the bridge owns camera TF."""
import math
from pathlib import Path
import xml.etree.ElementTree as ET


def quaternion_to_rpy(quat):
    w, x, y, z = map(float, quat.split())
    n = math.sqrt(w*w + x*x + y*y + z*z)
    w, x, y, z = w/n, x/n, y/n, z/n
    return " ".join(str(v) for v in (
        math.atan2(2*(w*x + y*z), 1 - 2*(x*x + y*y)),
        math.asin(max(-1.0, min(1.0, 2*(w*y - z*x)))),
        math.atan2(2*(w*z + x*y), 1 - 2*(y*y + z*z)),
    ))


def build_robot_urdf(root):
    root = Path(root).resolve()
    model = ET.parse(root / "robot/mpo_700.xml").getroot()
    meshes = {m.attrib["name"]: m for m in model.findall("asset/mesh")}
    mesh_dir = root / "third_party/neobotix_mpo700/robots/mpo_700/meshes"
    robot = ET.Element("robot", name="mpo_700_visualization")

    def append_body_link(body, parent=None):
        name = body.attrib["name"]
        link = ET.SubElement(robot, "link", name=name)
        for geom in body.findall("geom"):
            if geom.get("group") != "1" or geom.get("type") != "mesh":
                continue
            mesh = meshes[geom.attrib["mesh"]]
            dae = mesh_dir / (Path(mesh.attrib["file"]).stem + ".dae")
            if not dae.is_file():
                raise FileNotFoundError(dae)
            visual = ET.SubElement(link, "visual")
            ET.SubElement(visual, "origin", xyz=geom.get("pos", "0 0 0"),
                          rpy=quaternion_to_rpy(geom.get("quat", "1 0 0 0")))
            geometry = ET.SubElement(visual, "geometry")
            ET.SubElement(geometry, "mesh", filename=dae.as_uri(),
                          scale=mesh.get("scale", "1 1 1"))
        if parent is not None:
            hinge = body.find("joint")
            if hinge is not None and hinge.get("pos", "0 0 0") != "0 0 0":
                raise ValueError("Nonzero hinge offset needs an explicit intermediate link")
            joint = ET.SubElement(robot, "joint",
                                  name=hinge.attrib["name"] if hinge is not None else name + "_fixed",
                                  type="continuous" if hinge is not None else "fixed")
            # A read-only model follows measured angles, never enforces limits;
            # both limited steer hinges and unlimited wheels are continuous here.
            ET.SubElement(joint, "parent", link=parent)
            ET.SubElement(joint, "child", link=name)
            ET.SubElement(joint, "origin", xyz=body.get("pos", "0 0 0"),
                          rpy=quaternion_to_rpy(body.get("quat", "1 0 0 0")))
            if hinge is not None:
                ET.SubElement(joint, "axis", xyz=hinge.attrib["axis"])
        for child in body.findall("body"):
            append_body_link(child, name)

    append_body_link(model.find("worldbody/body"))
    return ET.tostring(robot, encoding="unicode")


if __name__ == "__main__":
    print(build_robot_urdf(Path(__file__).resolve().parents[1]))