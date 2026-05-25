file(GLOB_RECURSE COMMON ./ *.h *.cpp *.hpp)

add_library(common ${COMMON})

target_link_libraries(common PRIVATE Eigen3::Eigen)

set_target_properties(common PROPERTIES LINKER_LANGUAGE CXX)