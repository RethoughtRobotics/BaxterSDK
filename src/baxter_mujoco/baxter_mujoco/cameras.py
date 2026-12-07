"""The simulated Baxter's cameras, rendered in their own process (launch_sim.sh --ros --cameras).

  subscribes  /sim/state (the sim's MuJoCo qpos, stamped, 25 Hz), /sim/lighting
  publishes   /cameras/{arm}_hand_camera/image (640 x 400 bgra8, as the robot), the same image on
              its image/processed (on the robot, camera_correction_node.py's output; a render needs no
              correction, and recorder and policies read that topic) and, in the cup
              scene, the lab's third_eye (lab.toml, --third-eye picks which), each with its camera_info;
              and the JPEG copy recordings store (quality 90) on .../image/processed/compressed and the
              third_eye's .../compressed, as the robot's correction node and ZED driver publish them

The sim (baxter_ros) only streams its state: rendering three cameras inside it starved its physics
loop of Python's GIL, so the arms ran at 83 % of real time. This process builds the same scene,
poses it from each state message and renders the cameras someone subscribes to, through EGL, so it
also runs beside the sim's viewer (GLX offscreen contexts beside a viewer crash Xorg on driver 535).
"""

import argparse
import os

import cv2
import mujoco
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, CompressedImage, Image, JointState
from std_msgs.msg import Float64MultiArray

from baxter_mujoco import scenes
from baxter_mujoco.sim import make_env

ARMS = ('left', 'right')
# The hand cameras as mounted on the robot (baxter.urdf {arm}_hand_camera, in {arm}_hand): looking out
# along the fingers, which are at the image top; field of view from their camera_info (fy 403.9 px of
# 800 rows).
HAND_CAMERA_POS = (0.03825, 0.012, 0.015355)  # m
HAND_CAMERA_AXES = np.array([[0, -1, 0], [-1, 0, 0], [0, 0, -1]]).T  # columns: image right, up, back
HAND_CAMERA_FOVY = 89.4  # deg
HAND_CAMERA_SIZE = (640, 400)  # px
JPEG_QUALITY = 90


class Camera:
    """A camera's image and camera_info publishers, as the robot and its RealSense name them."""

    def __init__(self, node, name, topic, frame_id, size, focal, principal, encoding, hidden):
        self.name, self.encoding = name, encoding
        self.pubs = [node.create_publisher(Image, topic, 5)]
        recorded = topic
        if name.endswith('_hand'):
            self.pubs.append(node.create_publisher(Image, f'{topic}/processed', 5))
            recorded = f'{topic}/processed'
        self.jpeg_pub = node.create_publisher(CompressedImage, f'{recorded}/compressed', 5)
        self.info_pub = node.create_publisher(CameraInfo, topic.rsplit('/', 1)[0] + '/camera_info', 5)
        (w, h), (fx, fy), (cx, cy) = size, focal, principal
        self.info = CameraInfo(width=int(w), height=int(h), distortion_model='plumb_bob', d=[0.0] * 5)
        self.info.k = [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0]
        self.info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        self.info.p = [fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
        self.info.header.frame_id = frame_id

    def publish(self, rig, stamp):
        """Publish camera_info and, while someone subscribes, the rig's image."""
        self.info.header.stamp = stamp
        self.info_pub.publish(self.info)
        pubs = [pub for pub in self.pubs if pub.get_subscription_count()]
        jpeg = self.jpeg_pub.get_subscription_count() > 0
        if not pubs and not jpeg:
            return
        w, h = self.info.width, self.info.height
        rgb = rig.render(self.name)
        data = np.dstack([rgb[..., ::-1], np.full((h, w), 255, np.uint8)]) if self.encoding == 'bgra8' else rgb
        msg = Image(height=h, width=w, encoding=self.encoding, step=w * data.shape[2], data=data.tobytes())
        msg.header.stamp, msg.header.frame_id = stamp, self.info.header.frame_id
        for pub in pubs:
            pub.publish(msg)
        if jpeg:
            ok, data = cv2.imencode(
                '.jpg', np.ascontiguousarray(rgb[..., ::-1]), [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY]
            )
            if ok:
                out = CompressedImage(format=f'{self.encoding}; jpeg compressed bgr8', data=data.tobytes())
                out.header = msg.header
                self.jpeg_pub.publish(out)


class Rig:
    """The sim's scene with the robot's hand cameras and, in the cup scene, the lab's third_eye, posed
    from a qpos and rendered to arrays, with no ROS: SimCameras publishes from it, and recorded attempts
    (their /sim/state) can be rendered again from it with a scene factor changed."""

    def __init__(self, scene='lift', table=True, third_eye=scenes.THIRD_EYE):
        self.env = make_env(render=False)
        self.env.reset()
        if scene == 'cup':
            self.env = scenes.build_cup_scene(self.env, third_eye)
        m = self.m = self.env.sim.model._model
        self.d = self.env.sim.data._data
        if not table:  # as the sim: the table in geom group 5, which cameras do not draw
            body = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, 'table')
            m.geom_group[np.flatnonzero(m.geom_bodyid == body)] = 5
        self.option = mujoco.MjvOption()
        self.option.geomgroup[0] = 0  # robosuite's collision geoms, which its viewer hides too
        # name: (MuJoCo camera, topic, frame_id, size, focal, principal, encoding, hidden geoms)
        self.specs = {}
        w, h = HAND_CAMERA_SIZE
        f = h / 2 / np.tan(np.radians(HAND_CAMERA_FOVY) / 2)
        for side in ARMS:
            cam = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_CAMERA, f'robot0_{side}_eye_in_hand')
            m.cam_pos[cam] = HAND_CAMERA_POS
            m.cam_quat[cam] = Rotation.from_matrix(HAND_CAMERA_AXES).as_quat(scalar_first=True)
            m.cam_fovy[cam] = HAND_CAMERA_FOVY
            # robosuite's gripper housing is wider than the real one, which the camera sees past
            housing = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, f'gripper0_{side}_gripper_base')
            self.specs[f'{side}_hand'] = (
                f'robot0_{side}_eye_in_hand', f'/cameras/{side}_hand_camera/image', f'{side}_hand_camera',
                (w, h), (f, f), (w / 2, h / 2), 'bgra8', np.flatnonzero(m.geom_bodyid == housing),
            )  # fmt: skip
        if scene == 'cup':
            eye = scenes.THIRD_EYES[third_eye]
            self.specs['third_eye'] = (
                'third_eye', eye['topic'], eye['frame_id'], eye['size'], eye['focal'], eye['principal'],
                eye['encoding'], [],
            )  # fmt: skip
        self.renderers = {}

    def pose(self, qpos):
        """Body, camera and light poses from a full qpos."""
        m, d = self.m, self.d
        d.qpos[:] = qpos
        mujoco.mj_kinematics(m, d)
        mujoco.mj_comPos(m, d)
        mujoco.mj_camlight(m, d)

    def render(self, name):
        """(H, W, 3) uint8 RGB of camera `name` (a key of specs) at the last pose."""
        camera, _, _, (w, h), _, _, _, hidden = self.specs[name]
        if name not in self.renderers:
            self.renderers[name] = mujoco.Renderer(self.m, h, w)
        renderer = self.renderers[name]
        alpha = self.m.geom_rgba[hidden, 3].copy()
        self.m.geom_rgba[hidden, 3] = 0.0
        renderer.update_scene(self.d, camera=camera, scene_option=self.option)
        self.m.geom_rgba[hidden, 3] = alpha
        return renderer.render()


class SimCameras:
    """The rig's cameras as the robot publishes them, posed from /sim/state."""

    def __init__(self, node, scene='lift', table=True, third_eye=scenes.THIRD_EYE):
        self.rig = Rig(scene, table, third_eye)
        self.cameras = [Camera(node, name, *spec[1:]) for name, spec in self.rig.specs.items()]
        if scene == 'cup':
            node.create_subscription(
                Float64MultiArray, '/sim/lighting', lambda msg: scenes.apply_lighting(self.rig.env, list(msg.data)), 10
            )
            node.create_subscription(
                Float64MultiArray,
                '/sim/cup_color',
                lambda msg: scenes.apply_cup_color(self.rig.env, list(msg.data)),
                10,
            )
        node.create_subscription(JointState, '/sim/state', self.on_state, 1)

    def on_state(self, msg):
        self.rig.pose(msg.position)
        for camera in self.cameras:
            camera.publish(self.rig, msg.header.stamp)


def main():
    parser = argparse.ArgumentParser(description="The simulated Baxter's cameras")
    parser.add_argument('--scene', choices=('lift', 'cup'), default='lift')
    parser.add_argument('--no-table', action='store_true')
    parser.add_argument('--third-eye', choices=sorted(scenes.THIRD_EYES), default=scenes.THIRD_EYE)
    args, ros_args = parser.parse_known_args()
    if os.environ.get('MUJOCO_GL') != 'egl':
        parser.error('render through EGL: set MUJOCO_GL=egl (launch_sim.sh does)')
    rclpy.init(args=['sim_cameras', *ros_args])
    node = rclpy.create_node('sim_cameras')
    SimCameras(node, args.scene, table=not args.no_table, third_eye=args.third_eye)
    print('Simulated cameras up.', flush=True)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
