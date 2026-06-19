# PBD Interaction System

This repository contains the code for my graduation thesis project. The system provides physically-based deformation and interactive editing capabilities for 3D objects, supporting various interaction modes, and is equipped with VR support.

## Overview

This project implements a physics-based interaction system with the following main features:

- Multiple object interaction modes: grasping, pressing, and cutting.
- User-friendly graphical interface and real-time editing.
- VR support for immersive manipulation.
- Mesh repair pipeline.

## Main Libraries and Dependencies

The project makes use of several libraries:

- [GLFW](https://www.glfw.org/) – window and input handling
- [GLAD](https://glad.dav1d.de/) – OpenGL function loader
- [OpenMP](https://www.openmp.org/) – parallel computing
- [ImGui](https://github.com/ocornut/imgui) – graphical user interface
- [tetgen](http://wias-berlin.de/software/tetgen/) – tetrahedral mesh generation
- [vcglib](https://github.com/cnr-isti-vclab/vcglib) – mesh processing and repair
- [tinyobjloader](https://github.com/tinyobjloader/tinyobjloader) – OBJ model loading
- [nlohmann JSON](https://github.com/nlohmann/json) – JSON parsing
- [stb_image](https://github.com/nothings/stb) – image loading
- [Eigen](https://eigen.tuxfamily.org/) – linear algebra
- [openvr](https://github.com/ValveSoftware/openvr) – VR hardware interface

## Directory Structure

- `external/include/` – Third-party library headers ([view on GitHub](https://github.com/airy1236/PBD_Interaction_System/tree/main/external/include))
- `src/` – Main application source code  
  - `src/core/` – Core algorithms and physics simulation logic  
  - `src/gui/` – GUI components (ImGui, interaction handling)  
  - `src/render/` – Rendering and OpenGL context setup  
  - `src/vr/` – VR integration and input  
  - `src/mesh/` – Mesh loading, processing, and repair modules  
  - `src/utils/` – Helper utilities, data structures, and tools  
  - `src/main.cpp` – Program entry point
- `mesh_repair/` – Mesh repair tools (using vcglib and obj2tet)
- `resources/` – Models, textures, and other assets
- `CMakeLists.txt` – Build configuration file


## Functional Modules

- **Deformation & Dynamics:** Physically-based simulation and interaction with meshes.
- **Interaction Modes:** Grasp, Press, and Cut objects using keyboard controls.
- **Cutting Plane:** Generate and move a cutting plane interactively for mesh editing.
- **VR Mode:** Manipulate objects in virtual reality (requires Pico VR and SteamVR setup).
- **Mesh Repair Tools:** Fix mesh quality and prepare tetrahedral meshes.

## Interaction Controls

- Press `1`: Enter Grasping Mode
- Press `2`: Enter Pressing Mode
- Press `3`: Enter Cutting Mode

  - After `3`, press `C` to create a cutting plane, drag it with the left mouse button

## Build & Run

### Requirements

- [Visual Studio 2022](https://visualstudio.microsoft.com/vs/)
- [CMake](https://cmake.org/)
- Windows OS

### Steps

1. Clone the repository with submodules (if any).
2. Use CMake to generate Visual Studio solution.
3. Build and launch the application from Visual Studio.

### VR Mode

- Requires a Pico VR headset.
- Install the [Pico Connect](https://www.picoxr.com/cn/software/pico-link) and [SteamVR](https://store.steampowered.com/steamvr).
- Connect your VR headset and ensure SteamVR is running.

## Tools

**Mesh Repair (`mesh_repair/`):**

- Utilizes vcglib to repair and clean 3D models.
- After repair, use `obj2tet` to generate tetrahedral meshes (`.tet` files) from OBJ models.

## License

This project is for academic research and demonstration purposes.

---

Feel free to adjust this README to better reflect additional project details or updates.
