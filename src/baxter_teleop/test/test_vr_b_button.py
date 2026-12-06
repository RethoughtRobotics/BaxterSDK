"""B on either controller sends an arm home when its teleop listens to both controllers' B buttons."""

from baxter_teleop.inputs.vr import VRController


class Node:
    """Records subscriptions by topic."""

    def __init__(self):
        self.callbacks = {}

    def create_subscription(self, msg_type, topic, callback, qos):
        self.callbacks[topic] = callback


def test_one_topic_is_still_accepted():
    node = Node()
    controller = VRController(node, '/vive/left/trigger', '/vive/left/b_button')
    assert set(node.callbacks) == {'/vive/left/trigger', '/vive/left/b_button'}
    node.callbacks['/vive/left/b_button'](None)
    assert controller.take_b_press()
    assert not controller.take_b_press()


def test_a_press_on_either_controller_counts():
    node = Node()
    controller = VRController(node, '/vive/right/trigger', ['/vive/left/b_button', '/vive/right/b_button'])
    node.callbacks['/vive/left/b_button'](None)
    assert controller.take_b_press()
    node.callbacks['/vive/right/b_button'](None)
    assert controller.take_b_press()


def test_no_topic_subscribes_to_the_trigger_only():
    node = Node()
    VRController(node, '/vive/left/trigger', None)
    assert set(node.callbacks) == {'/vive/left/trigger'}
