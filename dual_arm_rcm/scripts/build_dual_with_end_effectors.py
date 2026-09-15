#!/usr/bin/env python3
"""Build a dual-AUBO MJCF with one fixed surgical end-effector per arm."""

from __future__ import annotations

from pathlib import Path
import tempfile
import xml.etree.ElementTree as ET

import mujoco
import numpy as np


RCM_ROOT = Path(__file__).resolve().parents[1]
WORKSPACE_ROOT = RCM_ROOT.parent
AUBO_ROOT = WORKSPACE_ROOT / "aubo-dual-arm-sim"
AUBO_MODEL = AUBO_ROOT / "models" / "mujoco" / "dual_i5h_side_mount.xml"
END_EFFECTOR_MODEL = (
    WORKSPACE_ROOT
    / "urdf1"
    / "nasal_rcm_experiment"
    / "models"
    / "end_effector_only.xml"
)
END_EFFECTOR_MESH_DIR = WORKSPACE_ROOT / "urdf1" / "meshes"
CORRECTED_END_MODEL = WORKSPACE_ROOT / "end" / "urdf" / "mjmodel.xml"
CORRECTED_END_MESH_DIR = WORKSPACE_ROOT / "end" / "meshes"
OUTPUT_MODEL = (
    RCM_ROOT
    / "models"
    / "dual_i5h_with_surgical_end_effectors.xml"
)

# The generated MJCF is stored in dual_arm_rcm/models.  All mesh paths
# are made relative to that directory, without a global compiler meshdir.
AUBO_MESH_PREFIX = "../../aubo-dual-arm-sim/models/aubo_i5_mjcf/meshes"
SURGICAL_MESH_PREFIX = "../../urdf1/meshes"
CORRECTED_MESH_PREFIX = "../../end/meshes"
SIDES = ("left", "right")
END_EFFECTOR_GRAY = (0.58, 0.60, 0.62, 1.0)


def endpoint_spec() -> mujoco.MjSpec:
    """Return an endpoint whose uR6_Link is a fixed mounting flange."""
    spec = mujoco.MjSpec.from_file(str(END_EFFECTOR_MODEL))

    # uR6 is a flange in the AUBO assembly, not an independent joint.
    spec.delete(spec.actuator("u6"))
    spec.delete(spec.joint("uR6"))
    flange = spec.body("uR6_Link")
    flange.pos[:] = (0.0, 0.0, 0.0)
    flange.quat[:] = (1.0, 0.0, 0.0, 0.0)

    # Keep the flange and insertion stage, replace the complete xz subtree.
    old_shaft = spec.body("xz_Link")
    mount = spec.body("line_Link").add_site(
        name="shaft_mount", pos=old_shaft.pos.copy(), quat=old_shaft.quat.copy(),
        group=3,
    )
    for actuator in list(spec.actuators):
        if actuator.name != "line":
            spec.delete(actuator)
    for equality in list(spec.equalities):
        spec.delete(equality)
    for tendon in list(spec.tendons):
        spec.delete(tendon)
    spec.delete(old_shaft)
    for mesh in list(spec.meshes):
        if mesh.name not in ("uR6_Link", "line_Link"):
            spec.delete(mesh)

    for mesh in spec.meshes:
        mesh.file = str(END_EFFECTOR_MESH_DIR / Path(mesh.file).name)
    corrected = mujoco.MjSpec.from_file(str(CORRECTED_END_MODEL))
    # An empty attachment prefix would otherwise serialize a nested unnamed
    # default, which MuJoCo cannot reload. Give the child's defaults a name.
    corrected.default.name = "corrected_end"
    for mesh in corrected.meshes:
        mesh.file = str(CORRECTED_END_MESH_DIR / Path(mesh.file).name)
    for light in list(corrected.lights):
        corrected.delete(light)
    for texture in list(corrected.textures):
        corrected.delete(texture)
    spec.attach(corrected, prefix="", site=mount)

    # Lighting belongs to the parent AUBO scene.  Only endpoint assets and
    # mechanics are transferred into the combined model.
    for light in list(spec.lights):
        spec.delete(light)
    for texture in list(spec.textures):
        spec.delete(texture)

    # Give the complete surgical mechanism one explicit neutral-gray material.
    # This avoids its appearance depending on whichever scene light happens to
    # illuminate unmaterialed white geoms after attachment.
    gray = spec.add_material(
        name="surgical_gray",
        rgba=END_EFFECTOR_GRAY,
        specular=0.35,
        shininess=0.4,
    )
    for geom in spec.geoms:
        geom.material = gray.name
        geom.rgba[:] = END_EFFECTOR_GRAY

    return spec


def require(condition: bool, message: str) -> None:
    if not condition:
        raise RuntimeError(message)


def validate_spec(spec: mujoco.MjSpec) -> mujoco.MjModel:
    model = spec.compile()
    require(model.njnt == 48, f"期望48个关节，实际为{model.njnt}")
    require(model.nu == 24, f"期望24个执行器，实际为{model.nu}")
    require(model.ntendon == 8, f"期望8条tendon，实际为{model.ntendon}")
    require(model.neq == 24, f"期望24条耦合约束，实际为{model.neq}")

    for side in SIDES:
        flange_name = f"{side}_ee_uR6_Link"
        flange_id = mujoco.mj_name2id(
            model, mujoco.mjtObj.mjOBJ_BODY, flange_name
        )
        tool_id = mujoco.mj_name2id(
            model, mujoco.mjtObj.mjOBJ_BODY, f"{side}_tool0_link"
        )
        require(flange_id >= 0, f"模型缺少法兰刚体: {flange_name}")
        require(tool_id >= 0, f"模型缺少AUBO工具刚体: {side}_tool0_link")
        require(
            model.body_parentid[flange_id] == tool_id,
            f"{flange_name} 未直接固定到 {side}_tool0_link",
        )
        require(
            model.body_jntnum[flange_id] == 0,
            f"{flange_name} 不应拥有独立关节",
        )
        require(
            mujoco.mj_name2id(
                model, mujoco.mjtObj.mjOBJ_JOINT, f"{side}_ee_uR6"
            ) == -1,
            f"{side} 末端仍残留uR6关节",
        )
        require(
            mujoco.mj_name2id(
                model, mujoco.mjtObj.mjOBJ_JOINT, f"{side}_j6"
            ) >= 0,
            f"模型缺少AUBO末端旋转关节: {side}_j6",
        )
        for index in range(1, 17):
            model.joint(f"{side}_ee_sg{index}")
        for name in ("seg1_odd", "seg1_even", "seg2_odd", "seg2_even"):
            model.actuator(f"{side}_ee_{name}")
            model.tendon(f"{side}_ee_tendon_{name}")

    # Check that composition preserves the corrected kinematics and dynamics.
    source = mujoco.MjModel.from_xml_path(str(CORRECTED_END_MODEL))
    source_data, data = mujoco.MjData(source), mujoco.MjData(model)
    for index in range(source.njnt):
        value = 0.025 * (index % 4 - 1)
        source_data.qpos[index] = value
        for side in SIDES:
            joint = model.joint(f"{side}_ee_{source.joint(index).name}")
            data.qpos[joint.qposadr] = value
    mujoco.mj_forward(source, source_data)
    mujoco.mj_forward(model, data)
    for side in SIDES:
        shaft = model.body(f"{side}_ee_xz_Link").id
        rotation = data.xmat[shaft].reshape(3, 3)
        source_rotation = source_data.body("xz_Link").xmat.reshape(3, 3)
        for name in ("xz_Link", *(f"sg{i}_Link" for i in range(1, 17)), "fix_Link"):
            body, original = model.body(f"{side}_ee_{name}"), source.body(name)
            local = rotation.T @ (data.xpos[body.id] - data.xpos[shaft])
            expected = source_rotation.T @ (source_data.xpos[original.id] - source_data.body("xz_Link").xpos)
            np.testing.assert_allclose(local, expected, atol=2e-6)
            np.testing.assert_allclose(body.mass, original.mass, rtol=1e-5)
        for index in range(1, 17):
            joint = model.joint(f"{side}_ee_sg{index}")
            original = source.joint(f"sg{index}")
            np.testing.assert_allclose(model.dof_damping[joint.dofadr], source.dof_damping[original.dofadr])
            np.testing.assert_allclose(model.dof_armature[joint.dofadr], source.dof_armature[original.dofadr])
    return model


def main() -> None:
    OUTPUT_MODEL.parent.mkdir(parents=True, exist_ok=True)
    combined = mujoco.MjSpec.from_file(str(AUBO_MODEL))
    combined.modelname = "dual_aubo_i5h_with_surgical_end_effectors"
    endpoint = endpoint_spec()

    for side in SIDES:
        attachment_site = combined.site(f"{side}_attachment_site")
        combined.attach(
            endpoint.copy(),
            prefix=f"{side}_ee_",
            site=attachment_site,
        )
        # These rigidly nested flange/shaft meshes overlap at their mechanical
        # interface and must not generate a permanent internal contact.
        combined.add_exclude(
            name=f"{side}_ee_flange_shaft_interface",
            bodyname1=f"{side}_ee_uR6_Link",
            bodyname2=f"{side}_ee_xz_Link",
        )

    # First validate while every attached surgical mesh still has the absolute
    # path used during composition.  Attached assets retain their source-path
    # context until serialized.
    validate_spec(combined)

    # First serialize with the AUBO meshdir and absolute surgical paths.  This
    # removes the per-child source contexts retained internally by MjSpec.
    with tempfile.TemporaryDirectory(dir=OUTPUT_MODEL.parent) as temporary:
        intermediate = Path(temporary) / "composed.xml"
        combined.to_file(str(intermediate))
        # Reload in one common file context; resolve all assets absolutely
        # before compiling because the intermediate has a different directory.
        saved = mujoco.MjSpec.from_file(str(intermediate))
        saved.meshdir = ""
        portable_paths = {}
        for mesh in saved.meshes:
            if mesh.name.startswith(("left_ee_", "right_ee_")):
                prefix = CORRECTED_MESH_PREFIX if Path(mesh.file).name.startswith("Empty_Link") else SURGICAL_MESH_PREFIX
                relative = f"{prefix}/{Path(mesh.file).name}"
            else:
                relative = f"{AUBO_MESH_PREFIX}/{mesh.file}"
            portable_paths[mesh.name] = relative
            mesh.file = str((OUTPUT_MODEL.parent / relative).resolve())
        validate_spec(saved)
        document = ET.fromstring(saved.to_xml())
        for mesh in document.findall("asset/mesh"):
            mesh.set("file", portable_paths[mesh.get("name")])
        # MjSpec writes six significant digits (1/3 becomes 0.333333).
        # Restore source coefficients so commands remain mean hinge angles.
        source_tendons = ET.parse(CORRECTED_END_MODEL).getroot().find("tendon")
        for side in SIDES:
            for source_tendon in source_tendons:
                tendon = document.find(f"tendon/fixed[@name='{side}_ee_{source_tendon.get('name')}']")
                for joint, original in zip(tendon, source_tendon):
                    joint.set("coef", original.get("coef"))
        ET.indent(document, space="  ")
        xml = ET.tostring(document, encoding="unicode") + "\n"
        candidate = OUTPUT_MODEL.with_suffix(".candidate.xml")
        candidate.write_text(xml)
        validate_spec(mujoco.MjSpec.from_file(str(candidate)))
        candidate.replace(OUTPUT_MODEL)

    # Final reload validates the exact portable file delivered to the user.
    final_spec = mujoco.MjSpec.from_file(str(OUTPUT_MODEL))
    model = validate_spec(final_spec)
    print(f"已生成: {OUTPUT_MODEL}")
    print(
        f"组合模型: {model.nbody - 1} 个刚体, {model.njnt} 个关节, "
        f"{model.nu} 个执行器"
    )


if __name__ == "__main__":
    main()
