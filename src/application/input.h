#ifndef __INPUT_H__
#define __INPUT_H__

#include <functional>
#include <unordered_map>
#include <string>

#include <glad/glad.h>
#include <GLFW/glfw3.h>

#include <openvr/headers/openvr.h>

#include "../common/common.h"

class Camera;
class OperationManager;

class Window;

// define input event callback types
using KeyCallback = std::function<void(int key, int scancode, int action, int mods)>;
using MousePosCallback = std::function<void(double xpos, double ypos)>;
using MouseButtonCallback = std::function<void(int button, int action, int mods)>;
using ScrollCallback = std::function<void(double xoffset, double yoffset)>;



namespace vr {
    class IVRSystem;
    enum EVRButtonId;
}
enum class VRButton {
    LeftTrigger,
    RightTrigger,
    LeftGrip,
    RightGrip,
    LeftMenu,
    RightMenu
};

// Input mapping class
class Input {
public:
    // Constructor: accepts GLFW window handle (obtained from Window::GetWindow())
    explicit Input(GLFWwindow* window_handle);
    ~Input();

    // Register/Unregister key callback
    void RegisterKeyCallback(const KeyCallback& callback);
    void UnregisterKeyCallback();

    // Register/Unregister mouse position callback
    void RegisterMousePosCallback(const MousePosCallback& callback);
    void UnregisterMousePosCallback();

    // Register/Unregister mouse button callback
    void RegisterMouseButtonCallback(const MouseButtonCallback& callback);
    void UnregisterMouseButtonCallback();

    // Register/Unregister scroll callback
    void RegisterScrollCallback(const ScrollCallback& callback);
    void UnregisterScrollCallback();

    // Real-time query: check if key is pressed (active query within frame)
    bool IsKeyPressed(int key) const;

    // Real-time query: check if mouse button is pressed
    bool IsMouseButtonPressed(int button) const;

    // Real-time query: get current mouse position
    void GetMousePosition(double& xpos, double& ypos, double& zpos) const;

    // Input mapping: bind "action name" to a key (supports custom input mapping logic)
    void BindKey(const std::string& action_name, int key);
    // Check if specified action is triggered (key pressed)
    bool IsActionTriggered(const std::string& action_name) const;


    // VR
    void EnableVR(vr::IVRSystem* vrSystem);
    bool IsUseVR() const { return is_use_vr; }

    bool IsRightTriggerPressed() const {
        if (is_use_vr) {
            // get the device index of right controller
            vr::TrackedDeviceIndex_t rightIdx = vr_system->GetTrackedDeviceIndexForControllerRole(vr::TrackedControllerRole_RightHand);
            if (rightIdx == vr::k_unTrackedDeviceIndexInvalid)
                return false;

            // get controller state
            vr::VRControllerState_t state;
            if (!vr_system->GetControllerState(rightIdx, &state, sizeof(state)))
                return false;

            // check trigger
            uint64_t triggerMask = vr::ButtonMaskFromId(vr::k_EButton_SteamVR_Trigger);
            return (state.ulButtonPressed & triggerMask) != 0;
        }
        else return false;
    }
    bool IsLeftTriggerPressed() const {
        if (is_use_vr) {
            // get the device index of left controller
            vr::TrackedDeviceIndex_t leftIdx = vr_system->GetTrackedDeviceIndexForControllerRole(vr::TrackedControllerRole_LeftHand);
            if (leftIdx == vr::k_unTrackedDeviceIndexInvalid)
                return false;

            // get controller state
            vr::VRControllerState_t state;
            if (!vr_system->GetControllerState(leftIdx, &state, sizeof(state)))
                return false;

            // check trigger
            uint64_t triggerMask = vr::ButtonMaskFromId(vr::k_EButton_SteamVR_Trigger);
            return (state.ulButtonPressed & triggerMask) != 0;
        }
        else return false;
    }

    // 获取右手柄的世界位置和方向 get position and direction(world space) of right/left controller 
    bool GetRightHandWorldPos(Eigen::Vector3f& outPos) const;
    bool GetRightHandWorldMatrix(Eigen::Matrix4f& outMat) const;
    bool GetRightHandWorldDir(Eigen::Vector3f& outDir) const;

    bool GetLeftHandWorldPos(Eigen::Vector3f& outPos) const;
    bool GetLeftHandWorldMatrix(Eigen::Matrix4f& outMat) const;
    bool GetLeftHandWorldDir(Eigen::Vector3f& outPos) const;

    void Input::UpdateVRContext(Camera* camera, const mat4f& projMatrix, int screenWidth, int screenHeight) {
        vr_camera = camera;
        vr_proj = projMatrix;
        vr_screen_width = screenWidth;
        vr_screen_height = screenHeight;
    }

    void VRButtonEvent(OperationManager& om);

private:
    GLFWwindow* window_handle_; // Only holds GLFW window handle, does not depend on Window class

    // Store user-registered callback functions
    KeyCallback key_callback_;
    MousePosCallback mouse_pos_callback_;
    MouseButtonCallback mouse_button_callback_;
    ScrollCallback scroll_callback_;

    // Input mapping table: action name -> key value
    std::unordered_map<std::string, std::vector<int>> key_mappings_;

    // GLFW static callback forwarding functions (GLFW requires callbacks to be static)
    static void GLFWKeyCallbackForwarder(GLFWwindow* window, int key, int scancode, int action, int mods);
    static void GLFWMousePosCallbackForwarder(GLFWwindow* window, double xpos, double ypos);
    static void GLFWMouseButtonCallbackForwarder(GLFWwindow* window, int button, int action, int mods);
    static void GLFWScrollCallbackForwarder(GLFWwindow* window, double xoffset, double yoffset);





    // VR related members
    bool is_use_vr = false;
    vr::IVRSystem* vr_system = nullptr;
    Camera* vr_camera = nullptr;
    mat4f vr_proj = mat4f::Identity();
    int vr_screen_width = 0;
    int vr_screen_height = 0;

    vr::VREvent_t event;

    void HandleButtonEvent(OperationManager& om, vr::ETrackedControllerRole role, vr::EVRButtonId buttonId, bool isPressed);
};

#endif