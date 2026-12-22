^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package crx_kinematics_py
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

1.1.0 (2026-12-22)
------------------
* Fixup pluginlib dependency export, appease colcon lint (`#4 <https://github.com/danielcranston/crx_kinematics/issues/4>`_)
* Contributors: Daniel Cranston

1.0.0 (2026-02-21)
------------------
* Implement FK/IK for the Fanuc CRX series cobots, following closely `Geometric Approach for Inverse Kinematics of the FANUC CRX Collaborative Robot by Abbes and Poisson (2024) <https://hal.science/hal-04915402v1/file/IFToMM2024-02-20.pdf>`_.
* Add tests for FK/IK
* Add CI that builds and tests for Humble, Jazzy, Kilted and Rolling
* Contributors: Daniel Cranston
