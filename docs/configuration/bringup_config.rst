Bringup Configuration (``robot.yaml``)
======================================

``baxter_bringup/config/robot.yaml`` defines default stack composition for
``ros2 launch baxter_bringup robot.launch.py``.

Default ``robot.yaml``
----------------------

.. code-block:: yaml

   mode: vr
   arm: both
   camera: auto
   camera_type: zed
   wrist_cameras: auto
   session: ''
   sim: false

Overriding Settings
-------------------

Override individual arguments on the command line:

.. code-block:: bash

   ros2 launch baxter_bringup robot.launch.py mode:=policy arm:=both camera:=false

Or pass a custom YAML overlay (any omitted key falls back to ``robot.yaml`` and ``vr.yaml``):

.. code-block:: bash

   ros2 launch baxter_bringup robot.launch.py config:=/path/to/my_robot.yaml

.. note::

   **Placeholder:** Add full parameter table with allowed values and node-launch conditions.
