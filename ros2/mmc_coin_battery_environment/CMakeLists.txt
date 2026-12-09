cmake_minimum_required(VERSION 3.16)
project(mmc_coin_battery_environment)
find_package(ament_cmake REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)

get_filename_component(STATION_SOURCE_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)
file(RELATIVE_PATH STATION_SOURCE_RELATIVE "${CMAKE_INSTALL_PREFIX}" "${STATION_SOURCE_ROOT}")
file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/workspace_path.txt" "${STATION_SOURCE_RELATIVE}\n")
execute_process(
  COMMAND "${Python3_EXECUTABLE}" "${STATION_SOURCE_ROOT}/scripts/runtime_projects.py" --piper-config
  OUTPUT_VARIABLE PIPER_CONFIG_SOURCE OUTPUT_STRIP_TRAILING_WHITESPACE
  RESULT_VARIABLE PIPER_CONFIG_RESULT)
if(NOT PIPER_CONFIG_RESULT EQUAL 0 OR NOT EXISTS "${PIPER_CONFIG_SOURCE}/piper.yaml")
  message(FATAL_ERROR "Piper config must resolve through config/dependencies.json")
endif()

install(FILES configure_environment.py "${CMAKE_CURRENT_BINARY_DIR}/workspace_path.txt"
  DESTINATION share/${PROJECT_NAME})
install(FILES "${STATION_SOURCE_ROOT}/config/workstation.json" DESTINATION share/${PROJECT_NAME}/config)
install(DIRECTORY "${PIPER_CONFIG_SOURCE}/" DESTINATION share/${PROJECT_NAME}/piper_config
  PATTERN "local" EXCLUDE
  PATTERN "*.lock" EXCLUDE
  PATTERN "*.tmp" EXCLUDE)
ament_environment_hooks(environment/station.sh)
ament_package()
