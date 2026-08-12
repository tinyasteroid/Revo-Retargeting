cmake_minimum_required(VERSION 3.8)
project(mediapipe_revo3_input)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})

install(PROGRAMS
  mediapipe_revo3_input/mediapipe_revo3_input_node.py
  mediapipe_revo3_input/canonical_replay.py
  mediapipe_revo3_input/generate_fixture.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config launch fixtures
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_hand_geometry test/test_hand_geometry.py)
  ament_add_pytest_test(test_tracking_policy test/test_tracking_policy.py)
  ament_add_pytest_test(test_fixture_jsonl test/test_fixture_jsonl.py)
  set_tests_properties(
    test_hand_geometry
    test_tracking_policy
    test_fixture_jsonl
    PROPERTIES ENVIRONMENT "PYTEST_DISABLE_PLUGIN_AUTOLOAD=1"
  )
endif()

ament_package()
