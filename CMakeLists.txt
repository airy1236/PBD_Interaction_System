cmake_minimum_required(VERSION 3.8)

project(Position_Based_Dynamics)

# C++ standard
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

file(GLOB NO_GROUP_FILES "*.cpp")
file(GLOB HPP "*.hpp")
file(GLOB HEARDER "*.h")

# -o2
if(CMAKE_BUILD_TYPE STREQUAL "Release")
    # release mode: -o2, no debug information
    set(CMAKE_CXX_FLAGS_RELEASE "${CMAKE_CXX_FLAGS_RELEASE} -O2")
    set(CMAKE_C_FLAGS_RELEASE "${CMAKE_C_FLAGS_RELEASE} -O2")
    
    # MSVC release options
    if(MSVC)
        set(CMAKE_CXX_FLAGS_RELEASE "${CMAKE_CXX_FLAGS_RELEASE} /O2 /DNDEBUG")
        set(CMAKE_C_FLAGS_RELEASE "${CMAKE_C_FLAGS_RELEASE} /O2 /DNDEBUG")
    else()
        # GCC / Clang realse options
        set(CMAKE_CXX_FLAGS_RELEASE "${CMAKE_CXX_FLAGS_RELEASE} -DNDEBUG")
        set(CMAKE_C_FLAGS_RELEASE "${CMAKE_C_FLAGS_RELEASE} -DNDEBUG")
    endif()
elseif(CMAKE_BUILD_TYPE STREQUAL "Debug")
    # debug mode: debug information, on -o2
    set(CMAKE_CXX_FLAGS_DEBUG "${CMAKE_CXX_FLAGS_DEBUG} -g -O0")
    set(CMAKE_C_FLAGS_DEBUG "${CMAKE_C_FLAGS_DEBUG} -g -O0")
    
    # MSVC debug options
    if(MSVC)
        set(CMAKE_CXX_FLAGS_DEBUG "${CMAKE_CXX_FLAGS_DEBUG} /Od /DEBUG")
        set(CMAKE_C_FLAGS_DEBUG "${CMAKE_C_FLAGS_DEBUG} /Od /DEBUG")
    endif()
    
    add_compile_definitions(DEBUG_MODE)
endif()

# openmp flag
if(MSVC)
    # MSVC
    set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} /openmp:llvm")
    set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} /openmp:llvm")
else()
    # GCC/Clang
    set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -fopenmp")
    set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -fopenmp")
endif()

# scene files (.obj and .tet assets)
file(GLOB ASSETS ${CMAKE_CURRENT_SOURCE_DIR}/assets)
file(COPY ${ASSETS} DESTINATION ${CMAKE_BINARY_DIR})

# shader code files
file(GLOB SHADER ${CMAKE_CURRENT_SOURCE_DIR}/src/glsl)
file(COPY ${SHADER} DESTINATION ${CMAKE_BINARY_DIR})

find_package (OpenMP REQUIRED)
find_package (Eigen3 REQUIRED)

include_directories(
	SYSTEM ${CMAKE_CURRENT_SOURCE_DIR}/external/include
	SYSTEM ${EIGEN3_INCLUDE_DIR}
)
link_directories(SYSTEM ${CMAKE_CURRENT_SOURCE_DIR}/external/lib)

add_subdirectory(external/include/imgui) # gui library
add_subdirectory(src/common)
add_subdirectory(src/loader)
add_subdirectory(src/simulator)
add_subdirectory(src/render)
add_subdirectory(src/application)
# target program
add_executable(Position_Based_Dynamics
src/main.cpp 
${CMAKE_CURRENT_SOURCE_DIR}/external/include/glad/glad.c
)
# link libraries
target_link_libraries(Position_Based_Dynamics 
glfw3.lib            # window and render
Eigen3::Eigen        # math
imgui				 # GUI
OpenMP::OpenMP_CXX   # parallel 
openvr_api           # openvr

common               # common
loader               # .obj and .tet loader
simulator            # PBD simulator
render               # render (mesh, shader, camera, GUI encapsulation)
application          # application
)

if(WIN32)
    add_custom_command(TARGET Position_Based_Dynamics POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
            "${CMAKE_CURRENT_SOURCE_DIR}/external/dll/openvr_api.dll"
            $<TARGET_FILE_DIR:Position_Based_Dynamics>)
endif()







# target program
add_executable(Position_Based_Dynamics_VR
src/vr_test.cpp 
${CMAKE_CURRENT_SOURCE_DIR}/external/include/glad/glad.c
)
# link libraries
target_link_libraries(Position_Based_Dynamics_VR 
glfw3.lib            # window and render
Eigen3::Eigen        # math
imgui				 # GUI
OpenMP::OpenMP_CXX   # parallel 
openvr_api           # openvr

common               # common
loader               # .obj and .tet loader
simulator            # PBD simulator
render               # render (mesh, shader, camera, GUI encapsulation)
application          # application
)

if(WIN32)
    add_custom_command(TARGET Position_Based_Dynamics_VR POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
            "${CMAKE_CURRENT_SOURCE_DIR}/external/dll/openvr_api.dll"
            $<TARGET_FILE_DIR:Position_Based_Dynamics_VR>)
endif()



