Installation
============

Dependencies
------------

- ROS 2 Jazzy, Kilted, or Lyrical
- ``rmw_zenoh_cpp``
- ``uv`` (for Python extras such as ``ruckig``)

Build
-----

.. code-block:: bash

   git clone https://github.com/RethoughtRobotics/BaxterSDK.git
   cd BaxterSDK
   vcs import src < baxter.repos
   rosdep install --from-paths src --ignore-src -r -y
   bash scripts/setup_uv.sh
   colcon build --base-paths src --symlink-install
