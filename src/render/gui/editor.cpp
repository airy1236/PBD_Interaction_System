#include "editor.h"

#include "../../render/camera.h"
#include "../../render/mesh.h"
#include "../../simulator/deformation.h"


namespace GUI {

	void Editor::Initialize(GLFWwindow* window) {
        this->window = window;

        IMGUI_CHECKVERSION();
        ImGui::CreateContext();
        ImGuiIO& io = ImGui::GetIO(); (void)io;
        io.IniFilename = "assets/configs/imgui.ini";
        io.FontGlobalScale = 2.0f;
        //io.ConfigFlags |= ImGuiConfigFlags_DockingEnable;
        //io.ConfigFlags |= ImGuiConfigFlags_ViewportsEnable;
        //io.ConfigFlags |= ImGuiViewportFlags_NoDecoration;
        //io.ConfigFlags |= ImGuiCol_DockingEmptyBg;

        ImGui::StyleColorsDark();
        ImGui_ImplGlfw_InitForOpenGL(window, true);
        ImGui_ImplOpenGL3_Init("#version 330");

        ImGui::StyleColorsDark();
        ImGuiStyle& style = ImGui::GetStyle();
        style.Colors[ImGuiCol_WindowBg] = ImVec4(1.0, 0.713, 0.757, 0.9);
        style.Colors[ImGuiCol_FrameBg] = ImVec4(0.29, 0.49, 0.95, 0.4);
        style.Colors[ImGuiCol_TitleBg] = ImVec4(0.29, 0.49, 0.95, 0.4);
        style.Colors[ImGuiCol_TitleBgActive] = ImVec4(0.278, 0.611, 0.952, 0.869);
        style.WindowRounding = 12;
        style.FrameRounding = 12;
        style.ScrollbarRounding = 12;
        style.GrabRounding = 12;
        style.ChildRounding = 12;
        style.PopupRounding = 12;
        style.TabRounding = 12;

	}

	void Editor::Draw(GLuint viewport_ColorAttachment, ObjMesh& obj_mesh, TetMesh& tet_mesh, Deformation& deformation, Camera& camera) {
        ImGui_ImplOpenGL3_NewFrame();
        ImGui_ImplGlfw_NewFrame();

        ImGui::NewFrame();

        ImGui::DockSpaceOverViewport();

        DrawViewport(viewport_ColorAttachment);

        ImGui::SetNextWindowPos(ImVec2(VIEWPORT_WIDTH, 0), ImGuiCond_Always);
        ImGui::SetNextWindowSize(ImVec2(WINDOW_WIDTH - VIEWPORT_WIDTH, VIEWPORT_HEIGHT), ImGuiCond_Always);
        ImGui::Begin("Properties", nullptr,
            ImGuiWindowFlags_NoResize |
            ImGuiWindowFlags_NoMove |
            ImGuiWindowFlags_NoCollapse |
            ImGuiWindowFlags_AlwaysVerticalScrollbar |
            ImGuiWindowFlags_AlwaysHorizontalScrollbar |
            ImGuiWindowFlags_NoTitleBar);

        // drag and scroll with the mouse
        // drag begin
        // detection condition: Window hovering + Left button pressed
        if (ImGui::IsWindowHovered(ImGuiHoveredFlags_AllowWhenBlockedByActiveItem) && ImGui::IsMouseDown(ImGuiMouseButton_Left))
        {
            // get the Y-axis offset of the mouse drag (positive for dragging downwards, negative for dragging upwards)
            ImVec2 dragDelta = ImGui::GetMouseDragDelta(ImGuiMouseButton_Left);

            // rolling sensitivity coefficient
            const float scrollSensitivity = 1.0f;
            // calculate scrolling offset
            float scrollOffset = -dragDelta.y * scrollSensitivity;

            // get the current scroll position and maximum scroll height
            float currentScrollY = ImGui::GetScrollY();
            float maxScrollY = ImGui::GetScrollMaxY();

            // calculate the new rolling position
            float newScrollY = std::clamp(currentScrollY + scrollOffset, 0.0f, maxScrollY);

            // apply the new scroll position
            ImGui::SetScrollY(newScrollY);

            // reset mouse drag delta
            ImGui::ResetMouseDragDelta(ImGuiMouseButton_Left);
        }
        // drag end

        if (ImGui::BeginTabBar("PropertiesTabBar")) {
            DrawInspectorPlane(deformation, camera);
            DrawMeshInformationPlane(obj_mesh, tet_mesh);
            ImGui::EndTabBar();
        }
        ImGui::End();

        ImGui::EndFrame();
        ImGui::Render();
        ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());

        GLFWwindow* backup_current_context = glfwGetCurrentContext();
        ImGui::UpdatePlatformWindows();
        ImGui::RenderPlatformWindowsDefault();
        glfwMakeContextCurrent(backup_current_context);
	}

    void Editor::DrawPropertiesPanelOnly(Deformation& deformation, Camera& camera,
        ObjMesh& obj_mesh, TetMesh& tet_mesh) {

        ImVec2 displaySize = ImGui::GetIO().DisplaySize;
        float notificationHeight = 160.0f;  // height of the prompt panel


        // prompt panel
        ImGui::SetNextWindowPos(ImVec2(0, 0), ImGuiCond_Always);
        ImGui::SetNextWindowSize(ImVec2(displaySize.x, notificationHeight), ImGuiCond_Always);
        ImGui::Begin("Notification", nullptr,
            ImGuiWindowFlags_NoResize |
            ImGuiWindowFlags_NoMove |
            ImGuiWindowFlags_NoCollapse |
            ImGuiWindowFlags_NoTitleBar);

        ImGui::TextWrapped("Operation:");
        ImGui::Text("Right controller: A -> Grasping");
        ImGui::Text("Right controller: B -> Pressing");
        ImGui::Text("Left controller: X -> Cutting (pulling the left trigger is used to create a cutting plane, while pulling the right trigger is used to drag the cutting plane.)");
        ImGui::Text("Left controller: Y -> None");
        ImGui::End();


        // controll panel
        ImGui::SetNextWindowPos(ImVec2(0, notificationHeight), ImGuiCond_Always);
        ImGui::SetNextWindowSize(ImVec2(displaySize.x, displaySize.y - notificationHeight), ImGuiCond_Always);
        ImGui::Begin("Properties", nullptr,
            ImGuiWindowFlags_NoResize |
            ImGuiWindowFlags_NoMove |
            ImGuiWindowFlags_NoCollapse |
            ImGuiWindowFlags_AlwaysVerticalScrollbar |
            ImGuiWindowFlags_AlwaysHorizontalScrollbar |
            ImGuiWindowFlags_NoTitleBar);

        if (ImGui::IsWindowHovered(ImGuiHoveredFlags_AllowWhenBlockedByActiveItem) && ImGui::IsMouseDown(ImGuiMouseButton_Left)) {
            ImVec2 dragDelta = ImGui::GetMouseDragDelta(ImGuiMouseButton_Left);
            float scrollOffset = -dragDelta.y * 1.0f;
            float newScrollY = std::clamp(ImGui::GetScrollY() + scrollOffset, 0.0f, ImGui::GetScrollMaxY());
            ImGui::SetScrollY(newScrollY);
            ImGui::ResetMouseDragDelta(ImGuiMouseButton_Left);
        }

        if (ImGui::BeginTabBar("PropertiesTabBar")) {
            DrawInspectorPlane(deformation, camera);
            DrawMeshInformationPlane(obj_mesh, tet_mesh);

            ImGui::EndTabBar();
        }
        ImGui::End();
    }

	void Editor::Destroy() {
        ImGui_ImplOpenGL3_Shutdown();
        ImGui_ImplGlfw_Shutdown();
        ImGui::DestroyContext();

	}

	void Editor::DrawViewport(GLuint viewport_ColorAttachment) {
        ImGui::SetNextWindowPos(ImVec2(0, 0), ImGuiCond_Always);
        ImGui::SetNextWindowSize(ImVec2(VIEWPORT_WIDTH, VIEWPORT_HEIGHT), ImGuiCond_Always);
        ImGui::Begin("Viewport", nullptr, 
            ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoTitleBar);
        ImTextureID image_id = (void*)(intptr_t)viewport_ColorAttachment;
        ImGui::Image(image_id, ImGui::GetContentRegionAvail(), ImVec2(0.0, 1.0), ImVec2(1.0, 0.0), ImVec4(255, 255, 255, 1), ImVec4(0, 0, 0, 1));
        ImGui::End();
	}

	void Editor::DrawInspectorPlane(Deformation& deformation, Camera& camera) {
        if (ImGui::BeginTabItem("Inspector")) {
            GUI::DrawInspector(deformation, "Physics Settings");
            ImGui::Separator();
            GUI::DrawInspector(camera, "Main Camera");
            ImGui::EndTabItem();
        }
	}

    void Editor::DrawMeshInformationPlane(ObjMesh& obj_mesh, TetMesh& tet_mesh) {
        //ImGui::SetNextWindowPos(ImVec2(1920, 0), ImGuiCond_Always);
        //ImGui::SetNextWindowSize(ImVec2(WINDOW_WIDTH - VIEWPORT_WIDTH, VIEWPORT_HEIGHT), ImGuiCond_Always);
        if (ImGui::BeginTabItem("Mesh Information")) {
            GUI::DrawInspector(obj_mesh, "Surface Mesh");
            ImGui::Separator();
            GUI::DrawInspector(tet_mesh, "Tetrahedron Mesh");
            ImGui::EndTabItem();
        }
        //ImGui::End();
    }

};