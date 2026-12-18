Keyboard Cartesian Teleop
=========================

``baxter_teleop`` can drive either arm in cartesian space directly from a terminal.
Because keyboard teleop reads raw keystrokes from stdin, run it standalone with
``ros2 run`` rather than ``ros2 launch``.

Launch
------

.. code-block:: bash

   source install/setup.bash
   ros2 run baxter_teleop baxter_teleop --arm right --input keyboard

Use ``--arm left`` for the left arm.

Controls
--------

- **Translation and Rotation:** Keys move the TCP in the active frame (``--frame base``
  default, or ``--frame tool``).
- **Gripper:** ``[`` decreases opening, ``]`` increases opening (adjust with ``--gripper-step``),
  ``G`` calibrates the gripper.
- **Home / Untuck:** ``H`` moves the arm to the untuck pose.
- **Quit:** ``ESC`` exits cleanly.

Useful Options
--------------

.. code-block:: bash

   # Slower speeds for close-up work
   ros2 run baxter_teleop baxter_teleop \
     --arm left \
     --input keyboard \
     --linear-speed 0.15 \
     --angular-speed 0.5 \
     --frame base

.. note::

   **Placeholder:** Add full keyboard keymap table and frame orientation diagram.
