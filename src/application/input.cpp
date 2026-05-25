#include "input.h"

#include "../render/camera.h"
#include "../simulator/operations/operation_manager.h"

// Constructor: Initialize GLFW callbacks
Input::Input(GLFWwindow* window_handle)
    : window_handle_(window_handle)
    , key_callback_(nullptr)
    , mouse_pos_callback_(nullptr)
    , mouse_button_callback_(nullptr)
    , scroll_callback_(nullptr) {
    if (!window_handle_) {
        LOG_FATAL("Input initialization failed: GLFW window handle is null!");
        return;
    }

    // Bind Input instance to GLFW window's user pointer for static callback forwarding
    glfwSetWindowUserPointer(window_handle_, this);

    // Set GLFW callbacks, forward to Input's static methods
    glfwSetKeyCallback(window_handle_, GLFWKeyCallbackForwarder);
    glfwSetCursorPosCallback(window_handle_, GLFWMousePosCallbackForwarder);
    glfwSetMouseButtonCallback(window_handle_, GLFWMouseButtonCallbackForwarder);
    glfwSetScrollCallback(window_handle_, GLFWScrollCallbackForwarder);

    LOG_SUCCESS("Input module initialized successfully!");
}

// Destructor: Unregister callbacks
Input::~Input() {
    if (!window_handle_) return;

    // Unregister GLFW callbacks (restore to default)
    glfwSetKeyCallback(window_handle_, nullptr);
    glfwSetCursorPosCallback(window_handle_, nullptr);
    glfwSetMouseButtonCallback(window_handle_, nullptr);
    glfwSetScrollCallback(window_handle_, nullptr);

    // Clear callbacks and mapping table
    UnregisterKeyCallback();
    UnregisterMousePosCallback();
    UnregisterMouseButtonCallback();
    UnregisterScrollCallback();
    key_mappings_.clear();
}

// Key callback registration/unregistration
void Input::RegisterKeyCallback(const KeyCallback& callback) {
    key_callback_ = callback;
}
void Input::UnregisterKeyCallback() {
    key_callback_ = nullptr;
}

// Mouse position callback registration/unregistration
void Input::RegisterMousePosCallback(const MousePosCallback& callback) {
    mouse_pos_callback_ = callback;
}
void Input::UnregisterMousePosCallback() {
    mouse_pos_callback_ = nullptr;
}

// Mouse button callback registration/unregistration
void Input::RegisterMouseButtonCallback(const MouseButtonCallback& callback) {
    mouse_button_callback_ = callback;
}
void Input::UnregisterMouseButtonCallback() {
    mouse_button_callback_ = nullptr;
}

// Scroll callback registration/unregistration
void Input::RegisterScrollCallback(const ScrollCallback& callback) {
    scroll_callback_ = callback;
}
void Input::UnregisterScrollCallback() {
    scroll_callback_ = nullptr;
}

// Real-time key state query
bool Input::IsKeyPressed(int key) const {
    if (!window_handle_) return false;
    double xpos, ypos, zpos;
    GetMousePosition(xpos, ypos, zpos);
    if (xpos > 0 && xpos < VIEWPORT_WIDTH && ypos > 0 && ypos < VIEWPORT_HEIGHT) {
        return glfwGetKey(window_handle_, key) == GLFW_PRESS;
    }
    return false;
}

// Real-time mouse button state query
bool Input::IsMouseButtonPressed(int button) const {
    if (!window_handle_) return false;
    
    double xpos, ypos, zpos;
    GetMousePosition(xpos, ypos, zpos);
    if (xpos > 0 && xpos < VIEWPORT_WIDTH && ypos > 0 && ypos < VIEWPORT_HEIGHT) {
        return glfwGetMouseButton(window_handle_, button) == GLFW_PRESS;
    }
    return false;
}

// Get mouse position
void Input::GetMousePosition(double& xpos, double& ypos, double& zpos) const {
    if (!is_use_vr) {
        if (!window_handle_) {
            xpos = 0.0;
            ypos = 0.0;
            return;
        }
        glfwGetCursorPos(window_handle_, &xpos, &ypos);
        zpos = 0;
    }
    else {
        // VR mode: based on right controller
        if (!vr_system || !vr_camera || vr_screen_width == 0 || vr_screen_height == 0) {
            xpos = 0.0;
            ypos = 0.0;
            zpos = 0.0;
            return;
        }

        // get the position and direction (world space) of right controller
        Eigen::Vector3f handWorldPos, handForwardDir;
        if (!GetRightHandWorldPos(handWorldPos) || !GetRightHandWorldDir(handForwardDir)) {
            xpos = 0.0;
            ypos = 0.0;
            zpos = 0.0;
            return;
        }

        // get camera pose
        vec3f camWorldPos = vr_camera->GetPosition();
        vec3f camForwardDir = vr_camera->GetDirection().normalized();
        vec3f camRightDir = camForwardDir.cross(vr_camera->GetUp()).normalized();
        vec3f camUpDir = vr_camera->GetUp().normalized();

        // define virtual interaction panel
        const float planeDistance = 1.5f;
        Eigen::Vector3f planeCenter = camWorldPos.cast<float>() + camForwardDir.cast<float>() * planeDistance;
        Eigen::Vector3f planeNormal = -camForwardDir.cast<float>();

        // calculate the intersection point of controller ray and interaction panel
        float denom = handForwardDir.dot(planeNormal);
        if (std::abs(denom) < 1e-6f) {
            xpos = 0.0;
            ypos = 0.0;
            zpos = 0.0;
            return;
        }
        float t = (planeCenter - handWorldPos).dot(planeNormal) / denom;
        if (t < 0.0f) {
            xpos = 0.0;
            ypos = 0.0;
            zpos = 0.0;
            return;
        }
        Eigen::Vector3f hitPoint = handWorldPos + handForwardDir * t;

        // transform the intersection point to local space 
        float localX = (hitPoint - planeCenter).dot(camRightDir.cast<float>());
        float localY = (hitPoint - planeCenter).dot(camUpDir.cast<float>());

        // map to the range of [0, 1]
        const float planeWidth = 2.0f;
        const float planeHeight = 2.0f;
        float u = 0.5f + (localX / planeWidth);
        float v = 0.5f - (localY / planeHeight);
        u = std::clamp(u, 0.0f, 1.0f);
        v = std::clamp(v, 0.0f, 1.0f);

        // convert to the picel coordination of screen space 
        xpos = u * static_cast<double>(vr_screen_width);
        ypos = v * static_cast<double>(vr_screen_height);
        zpos = 0.0;
    }
}

// Bind action name to key (core input mapping logic)
void Input::BindKey(const std::string& action_name, int key) {
    auto& keys = key_mappings_[action_name];
    for (int k : keys) {
        if (k == key) {
            LOG_WARNING("Key(%d) already bound to action: %s", key, action_name.c_str());
            return;
        }
    }
    keys.push_back(key);
    LOG_INFO("Input mapping bound: %s -> Key(%d) (total keys: %zu)",
        action_name.c_str(), key, keys.size());
}

// Check if action is triggered
bool Input::IsActionTriggered(const std::string& action_name) const {
    auto it = key_mappings_.find(action_name);
    if (it == key_mappings_.end()) {
        LOG_DEBUG("Action %s has no bound keys", action_name.c_str());
        return false;
    }

    const auto& keys = it->second;
    for (int key : keys) {
        if (IsKeyPressed(key)) {
            return true;
        }
    }

    return false;
}

// ---------------- GLFW Callback Forwarding Implementation ----------------
void Input::GLFWKeyCallbackForwarder(GLFWwindow* window, int key, int scancode, int action, int mods) {
    // Get Input instance from GLFW window's user pointer
    Input* input = static_cast<Input*>(glfwGetWindowUserPointer(window));
    if (input && input->key_callback_) {
        input->key_callback_(key, scancode, action, mods);
    }
}

void Input::GLFWMousePosCallbackForwarder(GLFWwindow* window, double xpos, double ypos) {
    Input* input = static_cast<Input*>(glfwGetWindowUserPointer(window));
    if (input && input->mouse_pos_callback_) {
        input->mouse_pos_callback_(xpos, ypos);
    }
}

void Input::GLFWMouseButtonCallbackForwarder(GLFWwindow* window, int button, int action, int mods) {
    Input* input = static_cast<Input*>(glfwGetWindowUserPointer(window));
    if (input && input->mouse_button_callback_) {
        input->mouse_button_callback_(button, action, mods);
    }
}

void Input::GLFWScrollCallbackForwarder(GLFWwindow* window, double xoffset, double yoffset) {
    Input* input = static_cast<Input*>(glfwGetWindowUserPointer(window));
    if (input && input->scroll_callback_) {
        input->scroll_callback_(xoffset, yoffset);
    }
}

void Input::EnableVR(vr::IVRSystem* vrSystem) {
    if (!vrSystem) return;
    vr_system = vrSystem;
    is_use_vr = true;
}

bool Input::GetRightHandWorldPos(Eigen::Vector3f& outPos) const {
    if (!is_use_vr || !vr_system) return false;
    vr::TrackedDeviceIndex_t rightIdx = vr_system->GetTrackedDeviceIndexForControllerRole(vr::TrackedControllerRole_RightHand);
    if (rightIdx == vr::k_unTrackedDeviceIndexInvalid) return false;

    vr::TrackedDevicePose_t poses[vr::k_unMaxTrackedDeviceCount];
    vr_system->GetDeviceToAbsoluteTrackingPose(vr::TrackingUniverseStanding, 0, poses, vr::k_unMaxTrackedDeviceCount);
    if (!poses[rightIdx].bPoseIsValid) return false;

    const vr::HmdMatrix34_t& mat = poses[rightIdx].mDeviceToAbsoluteTracking;
    outPos = Eigen::Vector3f(mat.m[0][3], mat.m[1][3], mat.m[2][3]);
    return true;
}



bool Input::GetLeftHandWorldPos(Eigen::Vector3f& outPos) const {
    if (!is_use_vr || !vr_system) return false;
    vr::TrackedDeviceIndex_t leftIdx = vr_system->GetTrackedDeviceIndexForControllerRole(vr::TrackedControllerRole_LeftHand);
    if (leftIdx == vr::k_unTrackedDeviceIndexInvalid) return false;

    vr::TrackedDevicePose_t poses[vr::k_unMaxTrackedDeviceCount];
    vr_system->GetDeviceToAbsoluteTrackingPose(vr::TrackingUniverseStanding, 0, poses, vr::k_unMaxTrackedDeviceCount);
    if (!poses[leftIdx].bPoseIsValid) return false;

    const vr::HmdMatrix34_t& mat = poses[leftIdx].mDeviceToAbsoluteTracking;
    outPos = Eigen::Vector3f(mat.m[0][3], mat.m[1][3], mat.m[2][3]);
    return true;
}

bool Input::GetRightHandWorldDir(Eigen::Vector3f& outDir) const {
    if (!is_use_vr || !vr_system) return false;
    vr::TrackedDeviceIndex_t rightIdx = vr_system->GetTrackedDeviceIndexForControllerRole(vr::TrackedControllerRole_RightHand);
    if (rightIdx == vr::k_unTrackedDeviceIndexInvalid) return false;

    vr::TrackedDevicePose_t poses[vr::k_unMaxTrackedDeviceCount];
    vr_system->GetDeviceToAbsoluteTrackingPose(vr::TrackingUniverseStanding, 0, poses, vr::k_unMaxTrackedDeviceCount);
    if (!poses[rightIdx].bPoseIsValid) return false;

    const vr::HmdMatrix34_t& mat = poses[rightIdx].mDeviceToAbsoluteTracking;

    // OpenVR matrix layout：
    // m[0][0..3] = right vector (X axis)
    // m[1][0..3] = up vector (Y axis)
    // m[2][0..3] = -forward vector (Z axis: backward)
    
    // -z
    Eigen::Vector3f forward(
        -mat.m[0][2],
        -mat.m[1][2],
        -mat.m[2][2]
    );

    outDir = forward.normalized();
    return true;
}

bool Input::GetRightHandWorldMatrix(Eigen::Matrix4f& outMat) const {
    if (!is_use_vr || !vr_system) return false;
    vr::TrackedDeviceIndex_t rightIdx = vr_system->GetTrackedDeviceIndexForControllerRole(vr::TrackedControllerRole_RightHand);
    if (rightIdx == vr::k_unTrackedDeviceIndexInvalid) return false;

    vr::TrackedDevicePose_t poses[vr::k_unMaxTrackedDeviceCount];
    vr_system->GetDeviceToAbsoluteTrackingPose(vr::TrackingUniverseStanding, 0, poses, vr::k_unMaxTrackedDeviceCount);
    if (!poses[rightIdx].bPoseIsValid) return false;

    const vr::HmdMatrix34_t& mat = poses[rightIdx].mDeviceToAbsoluteTracking;
    outMat = Eigen::Matrix4f::Identity();
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 4; ++j) {
            outMat(i, j) = mat.m[i][j];
        }
    }
    return true;
}

bool Input::GetLeftHandWorldDir(Eigen::Vector3f& outDir) const {
    if (!is_use_vr || !vr_system) return false;
    vr::TrackedDeviceIndex_t leftIdx = vr_system->GetTrackedDeviceIndexForControllerRole(vr::TrackedControllerRole_LeftHand);
    if (leftIdx == vr::k_unTrackedDeviceIndexInvalid) return false;

    vr::TrackedDevicePose_t poses[vr::k_unMaxTrackedDeviceCount];
    vr_system->GetDeviceToAbsoluteTrackingPose(vr::TrackingUniverseStanding, 0, poses, vr::k_unMaxTrackedDeviceCount);
    if (!poses[leftIdx].bPoseIsValid) return false;

    const vr::HmdMatrix34_t& mat = poses[leftIdx].mDeviceToAbsoluteTracking;

    // -z 
    Eigen::Vector3f forward(
        -mat.m[0][2],
        -mat.m[1][2],
        -mat.m[2][2]
    );

    outDir = forward.normalized();
    return true;
}

bool Input::GetLeftHandWorldMatrix(Eigen::Matrix4f& outMat) const {
    if (!is_use_vr || !vr_system) return false;
    vr::TrackedDeviceIndex_t leftIdx = vr_system->GetTrackedDeviceIndexForControllerRole(vr::TrackedControllerRole_LeftHand);
    if (leftIdx == vr::k_unTrackedDeviceIndexInvalid) return false;

    vr::TrackedDevicePose_t poses[vr::k_unMaxTrackedDeviceCount];
    vr_system->GetDeviceToAbsoluteTrackingPose(vr::TrackingUniverseStanding, 0, poses, vr::k_unMaxTrackedDeviceCount);
    if (!poses[leftIdx].bPoseIsValid) return false;

    const vr::HmdMatrix34_t& mat = poses[leftIdx].mDeviceToAbsoluteTracking;
    outMat = Eigen::Matrix4f::Identity();
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 4; ++j) {
            outMat(i, j) = mat.m[i][j];
        }
    }
    return true;
}

void Input::VRButtonEvent(OperationManager& om) {
    if (is_use_vr) {

        while (vr::VRSystem()->PollNextEvent(&event, sizeof(event))) {
            vr::TrackedDeviceIndex_t controllerIndex = event.trackedDeviceIndex;
            // get left/right controller
            vr::ETrackedControllerRole controllerRole = vr::VRSystem()->GetControllerRoleForTrackedDeviceIndex(controllerIndex);

            switch (event.eventType) {
            case vr::VREvent_ButtonPress:
                HandleButtonEvent(om, controllerRole, (vr::EVRButtonId)event.data.controller.button, true);
                break;
            case vr::VREvent_ButtonUnpress:
                //HandleButtonEvent(om, controllerRole, (vr::EVRButtonId)event.data.controller.button, false);
                break;
            }
        }


    }
}

void Input::HandleButtonEvent(OperationManager& om, vr::ETrackedControllerRole role, vr::EVRButtonId buttonId, bool isPressed) {
    std::string action = isPressed ? "pressed" : "released";

    if (role == vr::TrackedControllerRole_RightHand) {
        if (buttonId == vr::k_EButton_A) { // A
            om.SetOperationMode(OperationManager::OPERATION_ACTION_GRASPING);
            // std::cout << "Right Hand - Button A " << action << "!" << std::endl;
        }
        else if (buttonId == vr::k_EButton_ApplicationMenu) { // B
            om.SetOperationMode(OperationManager::OPERATION_ACTION_PRESSING);
            // std::cout << "Right Hand - Button B " << action << "!" << std::endl;
        }
    }
    else if (role == vr::TrackedControllerRole_LeftHand) { // X
        if (buttonId == vr::k_EButton_A) {
            om.SetOperationMode(OperationManager::OPERATION_ACTION_CUTTING);
            // std::cout << "Left Hand - Button X " << action << "!" << std::endl;
        }
        else if (buttonId == vr::k_EButton_ApplicationMenu) { // Y
            om.SetOperationMode(OperationManager::OPERATION_ACTION_NONE);
            // std::cout << "Left Hand - Button Y " << action << "!" << std::endl;
        }
    }
}