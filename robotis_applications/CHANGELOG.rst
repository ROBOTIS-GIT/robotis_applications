^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package robotis_applications
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

1.3.0 (2026-12-31)
------------------
* Added the robotis_rokoko package for SH5 arm teleoperation with Rokoko gloves and a Coil Pro
* Contributors: Dayeon Woo

1.2.0 (2026-12-15)
------------------
* Add a VR watchdog for SH5, SG2, and W2 to stop teleoperation on input loss or publisher exit.
* Keep the HX5 launch and model-specific controls.
* Contributors: Yeonguk Kim

1.1.1 (2026-11-16)
------------------
* Renamed F2 VR teleoperation to W2
* Contributors: Yeonguk Kim

1.1.0 (2026-10-22)
------------------
* Added F2 support for VR teleoperation
* Contributors: Yeonguk Kim

1.0.1 (2026-08-20)
------------------
* Routed SG2 gripper commands to the raw joint trajectory topics
* Contributors: Yeonguk Kim

1.0.0 (2026-06-17)
------------------
* Set rmw_zenoh_cpp as the default RMW in Docker images
* Modified hx5 publisher reactivation topic name
* Contributors: Yeonguk Kim

0.1.2 (2026-05-22)
------------------
* Modified dockerfile to install updated vuer package
* Contributors: Yeonguk Kim

0.1.1 (2026-05-15)
------------------
* Added override topic for enabling/disabling VR publishers
* Contributors: Yeonguk Kim

0.1.0 (2026-05-04)
------------------
* Applied lift joystick deadzone and base joystick scaling
* Updated VR publishers to publish shoulder pose
* Modified VR publishers to synchronize timestamps of pose topics
* Fixed initial pose resetting logic for VR publishers
* Enable/disable sh5 VR publisher based on hand gestures
* Contributors: Yeonguk Kim

0.0.4 (2026-04-17)
------------------
* Updated VR z offsets
* Contributors: Hyunwoo Nam

0.0.3 (2026-04-13)
------------------
* Add VR support for HX5
* Contributors: Hyunwoo Nam

0.0.2 (2026-04-06)
------------------
* Add third-party notice to README
* Add CONTRIBUTING.md file
* Add topic-based VR reactivation handling for SH5 and SG2
* Add A/B button and squeeze-based `/reactivate` Bool publishing
* Add raw gripper joint trajectory publishers for SG2 triggers
* Contributors: Wonho Yun, Hyunwoo Nam

0.0.1 (2026-03-10)
------------------
* Initial release of robotis_applications package
* Add robotis_vuer package
* Contributors: Wonho Yun
