cmake_minimum_required(VERSION 3.16)
project(bringup)

find_package(ament_cmake REQUIRED)

# The SDK entry has no colcon target of its own. Install its notices with bringup.
set(application_root "${CMAKE_CURRENT_LIST_DIR}/../..")
if(EXISTS "${application_root}/modules/go2_navigation/install_notices.cmake")
    set(notice_dir "share/licenses/spacemit-vslam")
    install(FILES "${application_root}/LICENSE" "${application_root}/NOTICE"
        DESTINATION "${notice_dir}")
    install(FILES "${application_root}/modules/camera/LICENSE"
        DESTINATION "${notice_dir}/modules/camera")
    include("${application_root}/modules/go2_navigation/install_notices.cmake")
    spacemit_install_go2_notices("${notice_dir}/modules/go2_navigation")
endif()

install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(FILES scripts/stereo_layout.py scripts/rtsp_backend.py scripts/mpp_runtime.py
  scripts/offline_pgo_map.py
  DESTINATION share/${PROJECT_NAME}/scripts)
install(
  FILES scripts/calibration_bundle.py scripts/run_detached_launch.py scripts/stereo_layout.py
    scripts/sdk_paths.sh scripts/mpp_runtime.py scripts/terminal_ui.py
  DESTINATION lib/${PROJECT_NAME})

install(
  DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config)

install(
  PROGRAMS
    scripts/replay_session_config.py
    scripts/replay_command.py
    scripts/check_vio_runtime.py
    scripts/replay_imu_receipt.py
    scripts/run_vio_session.sh
    scripts/vio_session_config.py
    scripts/run_reconstruction_video_transmission.sh
    scripts/reconstruction_video_config.py
    scripts/run_checked_launch.py
    scripts/run_vio_replay.sh
    scripts/run_offline_pgo_mapping.sh
    scripts/replay_keyboard.py
    scripts/check_vio_replay.py
    scripts/go2_irq_affinity.py
    scripts/run_vio_record.sh
    scripts/check_vio_recording.py
    scripts/run_stereo_las2_rtsp.sh
    scripts/run_headless_mapping_rtsp.sh
    scripts/run_live_vio_foxglove.sh
    scripts/run_vio_las2_mapping.sh
    scripts/run_mapping_desktop.sh
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest QUIET)
  if(ament_cmake_pytest_FOUND)
    ament_add_pytest_test(bringup_launch_test test TIMEOUT 120)
  endif()
endif()

ament_package()
