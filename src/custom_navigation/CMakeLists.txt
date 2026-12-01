cmake_minimum_required(VERSION 3.8)
project(custom_navigation)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})

install(DIRECTORY
  config
  launch
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  custom_navigation/planner_node.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME planner_node
)

install(PROGRAMS
  custom_navigation/smoother_node.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME smoother_node
)

install(PROGRAMS
  custom_navigation/tb3_mpc_controller.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME tb3_mpc_controller
)

install(PROGRAMS
  custom_navigation/localization_gate.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME bringup_gate_node
)

install(PROGRAMS
  custom_navigation/frontier_explorer.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME frontier_explorer_node
)

install(PROGRAMS
  custom_navigation/auto_map_orchestrator.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME auto_map_manager
)

ament_package()
