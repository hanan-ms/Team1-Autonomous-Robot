cmake_minimum_required(VERSION 3.8)
project(autonomous_final_description)
find_package(ament_cmake REQUIRED)
install(DIRECTORY urdf meshes config launch worlds
  DESTINATION share/${PROJECT_NAME})
install(FILES THIRD_PARTY_NOTICES.txt
  DESTINATION share/${PROJECT_NAME})
ament_package()
