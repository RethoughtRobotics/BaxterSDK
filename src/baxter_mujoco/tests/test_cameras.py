import os

import mujoco
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from baxter_mujoco import scenes

os.environ.setdefault('MUJOCO_GL', 'egl')
from baxter_mujoco.cameras import Rig  # noqa: E402  (after MUJOCO_GL: the renderer reads it on import)


@pytest.mark.parametrize('name', sorted(scenes.THIRD_EYES))
def test_third_eye_renders_on_its_pinhole_projection(name):
    """A marker at a base-frame point on the table appears where camera_info's K and the calibrated pose put it."""
    rig = Rig('cup', third_eye=name)
    scenes.place(rig.env, [5, 5], [5, -5])
    rig.pose(rig.d.qpos.copy())
    eye = scenes.THIRD_EYES[name]
    (w, h), (fx, fy), (cx, cy) = eye['size'], eye['focal'], eye['principal']
    optical = Rotation.from_quat(eye['quat'], scalar_first=True).as_matrix() @ np.diag([1, -1, -1])
    pb, Rb = scenes.base_pose(rig.env)
    renderer = mujoco.Renderer(rig.m, h, w)
    renderer.update_scene(rig.d, camera='third_eye', scene_option=rig.option)
    empty = renderer.render().astype(int)
    point = np.array([*scenes.TABLE_CENTER, scenes.TABLE_TOP])
    c = optical.T @ (point - np.array(eye['pos']))
    expected = np.array([fx * c[0] / c[2] + cx, fy * c[1] / c[2] + cy])
    renderer.update_scene(rig.d, camera='third_eye', scene_option=rig.option)
    scene = renderer.scene
    mujoco.mjv_initGeom(
        scene.geoms[scene.ngeom], mujoco.mjtGeom.mjGEOM_SPHERE, np.array([0.01, 0, 0]), pb + Rb @ point,
        np.eye(3).flatten(), np.array([0, 0, 0, 1.0]),
    )  # fmt: skip
    scene.ngeom += 1
    ys, xs = np.nonzero(np.abs(renderer.render().astype(int) - empty).sum(2) > 60)
    assert np.allclose([xs.mean(), ys.mean()], expected, atol=1.5)
