^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package pylon_ros2_camera
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

4.1.0 (2026-12-14)
-------------------
* Add the ``enable_chunk_counters`` parameter. When true, the frame counter and the trigger input counter of each frame are published on the new ``frame_counters`` topic (``FrameCounters`` message), with the same stamp as the ``image_raw`` message (issue #300).
* Document the frame counters, including their behaviour after ``load_user_set`` and a restart of the node.

4.0.7 (2026-12-10)
-------------------
* Fix segfault when the camera fails to open.
* Fix ``set_brightness`` on cameras using the float ``AutoTargetBrightness`` node (GigE ace 2, USB): the target is now scaled to [0..1] (issue #140).
* Document the ``grab_strategy`` parameter and recommend ``LatestImageOnly`` for hardware trigger.
* Document the GigE netmask mismatch in the Docker troubleshooting section (issue #222).
* SBOM: dependencies now list the exact ROS package version and distribution (``pkg:deb`` purls), with the .deb link and SHA-256 per architecture.

4.0.2 (2026-10-22)
-------------------
* Fix stereo ace ``camera_info_3d`` (disparity grid size correction).
* Fix ``pylon_ros2_camera_wrapper`` build with ``BUILD_TESTING=OFF`` (cv_bridge/image_geometry headers).
* Installation in Docker of the Stereo ace, Stereo mini and blaze supplementary packages via build args.
* Documentation in Docker of the Stereo ace compute resources.

4.0.1 (2026-09-29)
-------------------
* Documentation adjustments.

4.0.0 (2026-09-09)
-------------------
* Integration of Basler's stereo ace and the stereo mini within the ROS2 pylon driver.

3.3.10 (2026-10-01)
-------------------
* Automate SBOM file generation.

3.3.9 (2026-08-12)
------------------
* Fix scheduled action command on ace 2 (SFNC 2.x TimestampLatch node names) (issue #299).

3.3.8 (2026-07-23)
------------------
* Fix auto-brightness startup parameters ignored when both ``exposure`` and ``gain`` are also set (issue #265).

3.3.7 (2026-06-25)
------------------
* Fix image header timestamp for external trigger cameras: use a post-grab timestamp instead of pre-grab when no hardware chunk timestamp is available, avoiding the large timing error caused by ``RetrieveResult()`` blocking until the trigger fires (issue #275).
* Clarify ``grab_timeout`` vs ``trigger_timeout`` parameter documentation: ``grab_timeout`` (default 500 ms) is the timeout for ``RetrieveResult()`` and must be increased for external trigger cameras whose trigger rate is below 2 Hz; ``trigger_timeout`` (default 5000 ms) is the timeout for ``WaitForFrameTriggerReady()`` and is only relevant in software trigger mode (issue #275).
* Fix Ctrl-C hang when using external trigger: call ``StopGrabbing()`` from the shutdown callback so any ``RetrieveResult()`` blocked waiting for a trigger pulse is immediately unblocked, allowing the node to exit without waiting for the next trigger (issue #275).

3.3.6 (2026-06-03)
------------------
* Fix build problem with Pylon SDK 26.05
* Remove gige namespace for mtu_size parameter in launch file (#PR293)

3.3.5 (2026-05-21)
------------------
* Ready-to-use Docker images are available for Humble, Jazzy, and Kilted

3.3.4 (2026-05-04)
------------------
* Make blaze camera support conditional on pylon Supplementary Package for blaze availability: blaze support is now automatically enabled or disabled at build time depending on whether pylon/BlazeInstantCamera.h is found. All other camera types (GigE, USB, DART) are unaffected when the blaze package is not installed.
* Disable status and current-params publishers by default: ``enable_status_publisher`` and ``enable_current_params_publisher`` launch arguments now default to ``false`` to reduce unnecessary CPU and network overhead when those topics are not needed.
* Cache per-frame grab flags to reduce CPU overhead: ``chunk_mode_active_`` and ``bit_shift_active_`` are evaluated once after grabbing starts and after each encoding change, replacing repeated string comparisons and GenICam register reads on every grabbed frame.
* Extend ``test_set_image_encoding`` integration test: the test now performs a full encoding round-trip (switch encoding, grab a frame, verify the image header encoding matches, restore), providing a regression check for the cached flag logic.
* Fix ``camera_info.roi`` to follow the ROS convention: the ``roi`` field is now populated only when the sensor is actually cropped; at full resolution it is left as all-zeros (the ROS-standard way to signal "full frame"), matching the behaviour expected by ``image_proc``, ``camera_calibration``, and similar consumers.
* Extend ``test_set_roi`` integration test: in addition to verifying the reached ROI dimensions, the test now checks ``camera_info.roi`` is all-zeros at full resolution, reflects the crop after ``set_roi``, and returns to all-zeros after restoring full resolution, providing a regression check for the camera_info ROI fix.

3.3.3 (2026-04-28)
------------------
* Fix SIGSEGV on SIGINT with Blaze camera: detach shared IPylonDevice from base class before destroying blaze_cam_ to prevent double DestroyDevice().
* Fix SIGABRT on SIGINT while in camera reconnect retry loop: add missing PylonTerminate() calls and guard rclcpp API calls with rclcpp::ok() checks.

3.3.0 (2026-04-28)
-------------------
* Add pylon_ros2_camera_test integration test package for 2D and 3D cameras

3.2.1 (2026-04-22)
------------------
* Optimizing compilation of driver: compilation file adjustments, warning fixes, and code cleaning relatively to adjusted compilation process

3.2.0 (2025-10-23)
------------------
* The pylon driver is now compatible with ROS 2 Kilted Kaiju. Dedicated branch has been created.

3.1.1 (2025-09-30)
-------------------
* Few fixes and additional displayed information related to the ROI setting

3.1.0 (2025-09-01)
-------------------
* Enabling both free run and software triggering
* New way for the driver to spin
* API stays unchanged but some default parameters have been changed, which may result in driver and system behaviors different from the expected ones

3.0.4 (2025-07-08)
-------------------
* Include Boost (date_time component) as required when building
* Switch from int32 to int64 in SetIntegerValue.srv
* Adjust documentation specifying that rviz is not able to visualize images encoded in Bayer

3.0.3 (2025-04-23)
-------------------
* Use generic "GenICam" alias globally

3.0.2 (2024-12-12)
-------------------
* Fixing bug related to ExposureTime/ExposureTimeAbs variable ID problem
* Fixing compatibility problem with camera temperature value

3.0.1 (2024-11-27)
-------------------
* Fixing bug related to ExposureTime variable name for USB/Dart camera

3.0.0 (2024-10-25)
-------------------
* Removing image_common as a submodule.

2.3.0 (2024-10-25)
-------------------
* Taking into account auto exposure upper limit when user set is set to current setting.
* Adding service to get ptp status.
* Changing cmake minimum version.

2.2.0 (2024-10-01)
-------------------
* The pylon driver is now compatible with ROS2 Jazzy Jalisco. Dedicated branch has been created.

2.1.0 (2024-09-19)
-------------------
* Easier driver installation procedure with image_common as submodule. Documented in README file.

2.0.11 (2024-08-23)
-------------------
* Fixing issue related to the use of WaitForFrameTriggerReady() in the base. This function is not supported by all camera devices. The function CanWaitForFrameTriggerReady() is now used beforehand.

2.0.10 (2024-07-22)
-------------------
* Many minor changes, bug fixes, and code update with respect to newest c++ standards
* The ROS2 driver / Humble branch has been successfully tested with pylon 7.5.0 and the supplementary package for blaze 1.6.0. If with pylon 7.5.0, the pylon viewer does not start, refer to the Troubleshooting section of the RO2 driver documentation.

2.0.9 (2024-06-18)
-------------------
* Fix memory leak with blaze images.
* Changing blaze depth map encoding and not using radial distance anymore when computing it.

2.0.8 (2024-05-11)
-------------------
* Fix issues and adjustment related to line selector, mode, and source setting. Beware that the line selector and source setting services' inputs have slightly changed. Refer to the documentation for more information.

2.0.7 (2024-05-27)
-------------------
* Fix issue related to demosaicing and rectification of images. Demosaic images before rectify them.
* Fix ros parameter initializing by declaring them if there're not set beforehand.

2.0.6 (2024-05-06)
-------------------
* Improving the setLineMode function to handle easily other modes

2.0.5 (2024-05-02)
-------------------
* Use acquisition timestamp if corresponding chunk is enabled.
* Minor fix: warn on unsupported startup profile.

2.0.4 (2024-02-12)
-------------------
* Fix access to chunk data: line status all, counter value, frame counter, exposure, timestamp. Adding dedicated test script.

2.0.3 (2023-12-01)
-------------------
* Fix PylonROS2CameraNode plugin-component mismatch 

2.0.2 (2023-11-01)
-------------------
* All streamable parameters are set, regardless of the loaded user set
* New streamable parameter set: frame transmission delay

2.0.1 (2023-10-26)
-------------------
* Blaze functionalities are now included in the official galactic and humble branches. Beware that it is now requiring the installation of the pylon Supplementary Package for blaze to be able to compile the driver.
* Readme file updated with new Basler website links.

1.3.0 (2023-02-07)
-------------------
* Official humble version integrating the blaze.

1.2.1 (2023-01-30)
-------------------
* Using tf2 for better point cloud visualization.
* Minor changes in documentation, especially about the installation procedure.

1.2.0 (2023-01-20)
-------------------
* Official galactic version integrating the blaze.

1.2.0.beta (2022-12-20)
-------------------
* Beta version of the galactic version integrating the blaze.

1.1.2 (2022-11-15)
-------------------
* Adding test program implementing an action client sending the goal to trigger the image grabbing through the action `/my_camera/pylon_ros2_camera_node/grab_images_raw`.
* Adding in documentation a small chapter about this test program.

1.1.1 (2022-11-11)
-------------------
* Adding documentation and info displays when starting the driver about the startup user set parameter file and the upper exposure time limit.
* Adding in documentation a small chapter about the priority of the launch file regarding the parameters.

1.1.0 (2022-07-12)
-------------------
* All the PTP-related parameters and commands are now implemented withiin the driver.
* Documentation is updated as well with a dedicated chapter on PTP parameters and commands.

1.0.2 (2022-04-21)
-------------------
* New chapters in the documentation about the device user id, the manual IP configuration of the camera and the packet size parameter modification
* Typo fix in the pylon node base implementation

1.0.1 (2022-03-18)
-------------------
* Making sure that the ROS2 parameters are declared and are existing whether the node is started through or not through the launch files.
* Minor bug fixes

1.0.0 (2022-03-18)
-------------------
* Porting of the existing ROS 1 pylon driver under ROS2. Functionalities are the same as the ROS 1 pylon driver.
