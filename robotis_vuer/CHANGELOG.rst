^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package robotis_vuer
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

1.3.0 (2026-12-31)
------------------
* None

1.2.0 (2026-12-15)
------------------
* Stop teleoperation when tracking or joint feedback is lost or the VR publisher exits.
* Require a fresh start after recovery. Keep SH5 gestures and the /vr/reactivate override, and retain SG2/W2 controller buttons and squeeze-to-stop.
* Contributors: Yeonguk Kim

1.1.1 (2026-11-16)
------------------
* Renamed the F2 VR publisher and launch model selection to W2
* Kept existing command topics and gripper limits unchanged
* Contributors: Yeonguk Kim

1.1.0 (2026-10-22)
------------------
* Added F2 VR publisher with HX2-D1 gripper limits
* Added F2 model selection and launch dependencies
* Contributors: Yeonguk Kim

1.0.1 (2026-08-20)
------------------
* Routed SG2 gripper commands to the raw joint trajectory topics
* Contributors: Yeonguk Kim

1.0.0 (2026-06-17)
------------------
* Modified hx5 publisher reactivation topic name
* Contributors: Yeonguk Kim

0.1.2 (2026-05-22)
------------------
* None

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
* Add topic-based VR reactivation handling for SH5 and SG2
* Add A/B button and squeeze-based `/reactivate` Bool publishing
* Add raw gripper joint trajectory publishers for SG2 triggers
* Contributors: Wonho Yun, Hyunwoo Nam

0.0.1 (2026-03-10)
------------------
* Add robotis_vuer package
* Contributors: Wonho Yun
