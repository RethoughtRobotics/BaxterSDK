Python SDK (``baxter_interface``)
=================================

Core Classes
------------

- ``baxter_interface.Limb(node, limb)``: joint states, endpoint pose, position/velocity/torque commands.
- ``baxter_interface.Gripper(node, gripper)``: calibration, open/close, command position, force/holding status.
- ``baxter_interface.Head(node)``: head pan and nod commands.
- ``baxter_interface.RobotEnable(node)``: enable, disable, reset, stop, and assembly state.
- ``baxter_interface.CameraController(node, name)``: open/close cameras and set resolution/exposure.
- ``baxter_interface.DigitalIO(node, component_id)`` and ``AnalogIO(node, component_id)``: cuff and torso I/O.
- ``baxter_interface.Navigator(node, location)``: navigator wheel and button callbacks.

.. note::

   **Placeholder:** Wire ``sphinx.ext.autodoc`` once ``sys.path`` / mock imports for
   ``rclpy`` and ``baxter_core_msgs`` are configured in ``docs/conf.py``.
