cmake_minimum_required(VERSION 3.8)
project(go1_description)
find_package(ament_cmake REQUIRED)
# 官方 URDF 与资源分开保存，安装后通过 package URI 引用。
install(DIRECTORY urdf meshes DESTINATION share/${PROJECT_NAME})
install(FILES LICENSE upstream_manifest.json DESTINATION share/${PROJECT_NAME})
ament_package()
