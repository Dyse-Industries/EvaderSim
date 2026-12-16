cmake_minimum_required(VERSION 3.8)
project(evader_description)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_program(XACRO xacro REQUIRED)

set(rover_macro ${CMAKE_CURRENT_SOURCE_DIR}/urdf/rover.urdf.xacro)
set(quad_macro ${CMAKE_CURRENT_SOURCE_DIR}/urdf/quad.urdf.xacro)

function(evader_urdf model)
  cmake_parse_arguments(ARG "" "" "DEPS" ${ARGN})
  set(src ${CMAKE_CURRENT_SOURCE_DIR}/urdf/${model}.urdf.xacro)
  set(out ${CMAKE_CURRENT_SOURCE_DIR}/models/${model}/model.urdf)
  add_custom_command(
    OUTPUT ${out}
    COMMAND ${XACRO} ${src} -o ${out}
    DEPENDS ${src} ${ARG_DEPS}
    COMMENT "Generating ${model} model.urdf"
    VERBATIM
  )
  add_custom_target(${model}_urdf ALL DEPENDS ${out})
endfunction()

evader_urdf(evadersim_rover DEPS ${rover_macro})
evader_urdf(evadersim_rover_heavy DEPS ${rover_macro})
evader_urdf(evadersim_quad DEPS ${quad_macro})

ament_python_install_package(${PROJECT_NAME})
install(PROGRAMS scripts/description_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY assets models urdf DESTINATION share/${PROJECT_NAME})
ament_package()