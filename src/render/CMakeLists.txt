file(GLOB_RECURSE RENDER ./ *.cpp *.hpp)

add_library(render ${RENDER})

target_link_libraries(render PRIVATE Eigen3::Eigen)
