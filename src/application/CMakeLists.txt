file(GLOB_RECURSE APPLICATION ./ *.cpp)

add_library(application ${APPLICATION})

target_link_libraries(application PRIVATE Eigen3::Eigen)