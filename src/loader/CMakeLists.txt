file(GLOB_RECURSE LOADER ./ *.cpp *.h)

add_library(loader ${LOADER})

target_link_libraries(loader PRIVATE Eigen3::Eigen)