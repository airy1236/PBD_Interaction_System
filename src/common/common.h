#ifndef __COMMON_H__
#define __COMMON_H__

#define USE_DOUBLE


/// stl
#include <iostream>
#include <float.h>
#include <cmath>
#include <string>
#include <vector>
#include <filesystem>
#include <ctime>
#include <chrono>
#include <sstream>
#include <iomanip>
#include <cstdarg>
#include <memory>
#include <algorithm>

/// external
#include <glad/glad.h>

#include <Eigen/Core>
#include <Eigen/Geometry>


#ifdef USE_DOUBLE
using real = double;
#define GLREAL GL_DOUBLE
#define EPSILON 1e-12
#define REALMAX DBL_MAX
#define REALMIN DBL_MIN

using vec2 = Eigen::Vector2d;
using vec3 = Eigen::Vector3d;
using vec4 = Eigen::Vector4d;
using mat2 = Eigen::Matrix2d;
using mat3 = Eigen::Matrix3d;
using mat4 = Eigen::Matrix4d;
using quat = Eigen::Quaterniond;
#else
using real = float;
#define GLREAL GL_FLOAT
#define EPSILON 1e-6
#define REALMAX FLT_MAX
#define REALMIN FLT_MIN

using vec2 = Eigen::Vector2f;
using vec3 = Eigen::Vector3f;
using vec4 = Eigen::Vector4f;
using mat2 = Eigen::Matrix2f;
using mat3 = Eigen::Matrix3f;
using mat4 = Eigen::Matrix4f;
using quat = Eigen::Quaternionf;
#endif

using vec2d = Eigen::Vector2d;
using vec3d = Eigen::Vector3d;
using vec4d = Eigen::Vector4d;
using mat2d = Eigen::Matrix2d;
using mat3d = Eigen::Matrix3d;
using mat4d = Eigen::Matrix4d;

using vec2f = Eigen::Vector2f;
using vec3f = Eigen::Vector3f;
using vec4f = Eigen::Vector4f;
using mat2f = Eigen::Matrix2f;
using mat3f = Eigen::Matrix3f;
using mat4f = Eigen::Matrix4f;

using int2 = Eigen::Vector2i;
using int3 = Eigen::Vector3i;
using int4 = Eigen::Vector4i;

// PI
#define PI 3.14159265358979323846

/// <summary>
/// global log tools
/// </summary>
// command color
#define RED     "\x1B[31m" // error
#define GREEN   "\x1B[32m" // right
#define YELLOW  "\x1B[33m" // warning
#define BLUE    "\x1B[34m" 
#define MAGENTA "\x1B[35m" 
#define CYAN    "\x1B[36m" 
#define WHITE   "\x1B[37m" // common
#define RESET   "\x1B[0m"  // reset color
// eg: std::cerr << RED << output content << RESET << std::endl;

// sigleton
class Log {
public:
    enum class LogLevel {
        FATAL,   // fatal (e.g., PBD initialization failure, out of memory) 
        ERROR,   // errors (e.g., constraint solving failure, particle mass is 0)
        WARNING, // warnings (e.g., step size too large, stiffness value out of reasonable range)
        INFO,    // regular information (e.g., PBD system started, iteration completed)
        SUCCESS, // success (e.g., constraint solving converged, collision detection completed)
        DEBUG,   // debug data (e.g., particle positions/velocities, constraint error values)
        VERBOSE  // detailed debugging (e.g., particle displacement per iteration, matrix calculation results)
    };

    static Log& GetInstance() {
        static Log instance; 
        return instance;
    }

    void LogFatal(const char* format, ...) {
        va_list args;
        va_start(args, format);
        log(LogLevel::FATAL, format, args);
        va_end(args);
    }

    void LogError(const char* format, ...) {
        va_list args;
        va_start(args, format);
        log(LogLevel::ERROR, format, args);
        va_end(args);
    }

    void LogWarning(const char* format, ...) {
        va_list args;
        va_start(args, format);
        log(LogLevel::WARNING, format, args);
        va_end(args);
    }

    void LogInfo(const char* format, ...) {
        va_list args;
        va_start(args, format);
        log(LogLevel::INFO, format, args);
        va_end(args);
    }

    void LogSuccess(const char* format, ...) {
        va_list args;
        va_start(args, format);
        log(LogLevel::SUCCESS, format, args);
        va_end(args);
    }

    void LogDebug(const char* format, ...) {
#if DEBUG_MODE
        va_list args;
        va_start(args, format);
        log(LogLevel::DEBUG, format, args);
        va_end(args);
#endif
    }

    void LogVerbose(const char* format, ...) {
#ifdef DEBUG_MODE
        va_list args;
        va_start(args, format);
        log(LogLevel::VERBOSE, format, args);
        va_end(args);
#endif
    }

    void StartTimer(const std::string& timerName = "DefaultTimer") {
#ifndef DEBUG_MODE

        auto startTime = std::chrono::high_resolution_clock::now();

        if (m_timerMap.find(timerName) != m_timerMap.end()) {
            LogWarning("Timer [%s] already exists, overriding the previous start time.", timerName.c_str());
        }
        m_timerMap[timerName] = startTime;

        LogInfo("Timer [%s] started successfully.", timerName.c_str());
#endif
    }

    void EndTimer(const std::string& timerName = "DefaultTimer") {
#ifndef DEBUG_MODE
        auto it = m_timerMap.find(timerName);
        if (it == m_timerMap.end()) {
            LogWarning("Timer [%s] not found, please call StartTimer first.", timerName.c_str());
            return;
        }

        std::chrono::high_resolution_clock::time_point endTime = std::chrono::high_resolution_clock::now();
        std::chrono::duration<double, std::nano> duration = endTime - it->second;

        long long microseconds = std::chrono::duration_cast<std::chrono::microseconds>(duration).count();

        std::ostringstream oss;
        if (microseconds < 1000) {
            oss << "Timer [" << timerName << "] finished. Elapsed time: "
                << std::fixed << std::setprecision(2) << microseconds << " ¦Ìs (microseconds)";
        }
        else if (microseconds < 1000000) {
            double milliseconds = microseconds / 1000.0;
            oss << "Timer [" << timerName << "] finished. Elapsed time: "
                << std::fixed << std::setprecision(3) << milliseconds << " ms (milliseconds)";
        }
        else {
            double seconds = microseconds / 1000000.0;
            oss << "Timer [" << timerName << "] finished. Elapsed time: "
                << std::fixed << std::setprecision(3) << seconds << " s (seconds)";
        }

        LogSuccess(oss.str().c_str());

        m_timerMap.erase(it);
#endif
    }

    Log(const Log&) = delete;
    Log& operator=(const Log&) = delete;

private:

    Log() = default;

    std::string GetTimestamp() {
        std::time_t now = std::time(nullptr);
        std::tm tm_now = *std::localtime(&now);
        std::ostringstream oss;
        oss << "[" << std::put_time(&tm_now, "%Y-%m-%d %H:%M:%S") << "]";
        return oss.str();
    }

    void getLogLevelInfo(LogLevel level, std::string& color, std::string& levelName) {
        switch (level) {
        case LogLevel::FATAL:
            color = RED;
            levelName = "[FATAL]";
            break;
        case LogLevel::ERROR:
            color = MAGENTA;
            levelName = "[ERROR]";
            break;
        case LogLevel::WARNING:
            color = YELLOW;
            levelName = "[WARNING]";
            break;
        case LogLevel::INFO:
            color = WHITE;
            levelName = "[INFO]";
            break;
        case LogLevel::SUCCESS:
            color = GREEN;
            levelName = "[SUCCESS]";
            break;
        case LogLevel::DEBUG:
            color = BLUE;
            levelName = "[DEBUG]";
            break;
        case LogLevel::VERBOSE:
            color = CYAN;
            levelName = "[VERBOSE]";
            break;
        default:
            color = WHITE;
            levelName = "[UNKNOWN]";
            break;
        }
    }

    void log(LogLevel level, const char* format, va_list args) {
        std::string timestamp = GetTimestamp();
        std::string color, levelName;
        getLogLevelInfo(level, color, levelName);

        char buffer[1024];
        vsnprintf(buffer, sizeof(buffer), format, args);

        if (level == LogLevel::FATAL || level == LogLevel::ERROR) {
            std::cerr << color << timestamp << " " << levelName << " " << buffer << RESET << std::endl;
        }
        else {
            std::cout << color << timestamp << " " << levelName << " " << buffer << RESET << std::endl;
        }
    }

    using TimePoint = std::chrono::high_resolution_clock::time_point;
    std::unordered_map<std::string, TimePoint> m_timerMap;
};
// macro definition interface
#define LOG_FATAL(...)   Log::GetInstance().LogFatal(__VA_ARGS__)
#define LOG_ERROR(...)   Log::GetInstance().LogError(__VA_ARGS__)
#define LOG_WARNING(...) Log::GetInstance().LogWarning(__VA_ARGS__)
#define LOG_INFO(...)    Log::GetInstance().LogInfo(__VA_ARGS__)
#define LOG_SUCCESS(...) Log::GetInstance().LogSuccess(__VA_ARGS__)
#define LOG_DEBUG(...)   Log::GetInstance().LogDebug(__VA_ARGS__)
#define LOG_VERBOSE(...) Log::GetInstance().LogVerbose(__VA_ARGS__)

#define LOG_START_TIMER(...)  Log::GetInstance().StartTimer(__VA_ARGS__)
#define LOG_END_TIMER(...)    Log::GetInstance().EndTimer(__VA_ARGS__)


// global OpenGL debugg tools
class GLDebugCMD {
public:
    static GLDebugCMD& GetInstance() {
        static GLDebugCMD instance;
        return instance;
    }

    // check and output OpenGL errors
    // location: Custom location identifier (e.g., function name, file line) for error tracing
    void CheckError(const char* location) {
        GLenum errorCode;
        // loop to retrieve all errors (OpenGL may buffer multiple errors)
        while ((errorCode = glGetError()) != GL_NO_ERROR) {
            std::string errorMsg = GetErrorString(errorCode);
            // map OpenGL errors to Log levels: All errors are ERROR level
            LOG_ERROR("[OpenGL Error] %s | Location: %s", errorMsg.c_str(), location);
        }
    }

    // register OpenGL debug callback
    // capture detailed debug info (shader compilation errors, framebuffer incompleteness, invalid textures, etc.)
    bool RegisterDebugCallback() {
        // Check if OpenGL version supports debug callback
        const char* glVersion = (const char*)glGetString(GL_VERSION);
        if (!glVersion || atof(glVersion) < 4.3) {
            LOG_WARNING("[OpenGL Debug] Debug callback requires OpenGL 4.3+, current version: %s", glVersion);
            return false;
        }

        // enable OpenGL debug output
        glEnable(GL_DEBUG_OUTPUT);
        // synchronous debug output (no buffering)
        glEnable(GL_DEBUG_OUTPUT_SYNCHRONOUS);
        // register callback function (forward to Log class)
        glDebugMessageCallback(OpenGLDebugMessageCallback, nullptr);

        // configure debug message filtering: Output all types of debug messages
        glDebugMessageControl(
            GL_DONT_CARE,    // Message source (all)
            GL_DONT_CARE,    // Message type (all)
            GL_DONT_CARE,    // Message severity (all)
            0,               // No ignored IDs
            nullptr,         // Ignored ID list
            GL_TRUE          // Enable output
        );

        LOG_SUCCESS("[OpenGL Debug] Debug callback registered successfully!");
        return true;
    }

    // disable copy/assignment
    GLDebugCMD(const GLDebugCMD&) = delete;
    GLDebugCMD& operator=(const GLDebugCMD&) = delete;

private:
    // private constructor
    GLDebugCMD() = default;

    // convert OpenGL error code to readable string
    std::string GetErrorString(GLenum errorCode) {
        switch (errorCode) {
        case GL_INVALID_ENUM:          return "GL_INVALID_ENUM (Invalid enum value)";
        case GL_INVALID_VALUE:         return "GL_INVALID_VALUE (Invalid numeric parameter)";
        case GL_INVALID_OPERATION:     return "GL_INVALID_OPERATION (Invalid operation in current state)";
        case GL_STACK_OVERFLOW:        return "GL_STACK_OVERFLOW (Stack overflow)";
        case GL_STACK_UNDERFLOW:       return "GL_STACK_UNDERFLOW (Stack underflow)";
        case GL_OUT_OF_MEMORY:         return "GL_OUT_OF_MEMORY (Out of memory)";
        case GL_INVALID_FRAMEBUFFER_OPERATION: return "GL_INVALID_FRAMEBUFFER_OPERATION (Invalid framebuffer operation)";
        case GL_CONTEXT_LOST:          return "GL_CONTEXT_LOST (OpenGL context lost)";
        default:                       return "Unknown OpenGL Error (Error code: " + std::to_string(errorCode) + ")";
        }
    }

    // OpenGL debug callback function (static, forwards to Log class)
    static void APIENTRY OpenGLDebugMessageCallback(
        GLenum source,
        GLenum type,
        GLuint id,
        GLenum severity,
        GLsizei length,
        const GLchar* message,
        const void* userParam
    ) {
        // parse message source
        std::string sourceStr;
        switch (source) {
        case GL_DEBUG_SOURCE_API:             sourceStr = "API";
        case GL_DEBUG_SOURCE_WINDOW_SYSTEM:   sourceStr = "Window System";
        case GL_DEBUG_SOURCE_SHADER_COMPILER: sourceStr = "Shader Compiler";
        case GL_DEBUG_SOURCE_THIRD_PARTY:     sourceStr = "Third Party";
        case GL_DEBUG_SOURCE_APPLICATION:     sourceStr = "Application";
        case GL_DEBUG_SOURCE_OTHER:           sourceStr = "Other";
        default:                              sourceStr = "Unknown";
        }

        // parse message type
        std::string typeStr;
        switch (type) {
        case GL_DEBUG_TYPE_ERROR:               typeStr = "Error";
        case GL_DEBUG_TYPE_DEPRECATED_BEHAVIOR: typeStr = "Deprecated Behavior";
        case GL_DEBUG_TYPE_UNDEFINED_BEHAVIOR:  typeStr = "Undefined Behavior";
        case GL_DEBUG_TYPE_PORTABILITY:         typeStr = "Portability";
        case GL_DEBUG_TYPE_PERFORMANCE:         typeStr = "Performance";
        case GL_DEBUG_TYPE_MARKER:              typeStr = "Marker";
        case GL_DEBUG_TYPE_PUSH_GROUP:          typeStr = "Push Group";
        case GL_DEBUG_TYPE_POP_GROUP:           typeStr = "Pop Group";
        case GL_DEBUG_TYPE_OTHER:               typeStr = "Other";
        default:                                typeStr = "Unknown";
        }

        // map severity to Log level
        std::string severityStr;
        switch (severity) {
        case GL_DEBUG_SEVERITY_HIGH:
            severityStr = "High";
            LOG_ERROR("[OpenGL Debug] [Source: %s] [Type: %s] [Severity: %s] [ID: %d] %s",
                sourceStr.c_str(), typeStr.c_str(), severityStr.c_str(), id, message);
            break;
        case GL_DEBUG_SEVERITY_MEDIUM:
            severityStr = "Medium";
            LOG_WARNING("[OpenGL Debug] [Source: %s] [Type: %s] [Severity: %s] [ID: %d] %s",
                sourceStr.c_str(), typeStr.c_str(), severityStr.c_str(), id, message);
            break;
        case GL_DEBUG_SEVERITY_LOW:
            severityStr = "Low";
            LOG_DEBUG("[OpenGL Debug] [Source: %s] [Type: %s] [Severity: %s] [ID: %d] %s",
                sourceStr.c_str(), typeStr.c_str(), severityStr.c_str(), id, message);
            break;
        case GL_DEBUG_SEVERITY_NOTIFICATION:
            severityStr = "Notification";
            LOG_VERBOSE("[OpenGL Debug] [Source: %s] [Type: %s] [Severity: %s] [ID: %d] %s",
                sourceStr.c_str(), typeStr.c_str(), severityStr.c_str(), id, message);
            break;
        default:
            severityStr = "Unknown";
            LOG_INFO("[OpenGL Debug] [Source: %s] [Type: %s] [Severity: %s] [ID: %d] %s",
                sourceStr.c_str(), typeStr.c_str(), severityStr.c_str(), id, message);
            break;
        }
    }
};

// check OpenGL errors (automatically includes current file + line, most commonly used)
#define GL_CHECK_ERROR() \
    GLDebugCMD::GetInstance().CheckError(__FILE__ ":" STRINGIFY(__LINE__))
// custom location error check (e.g., specify function name)
#define GL_CHECK_ERROR_AT(location) \
    GLDebugCMD::GetInstance().CheckError(location)
// register OpenGL debug callback (only enabled in Debug mode)
#ifdef DEBUG_MODE
#define GL_REGISTER_DEBUG_CALLBACK() \
    GLDebugCMD::GetInstance().RegisterDebugCallback()
#else
#define GL_REGISTER_DEBUG_CALLBACK()  /* Empty macro in Release mode, no execution */
#endif
// helper macros: Convert line number to string (solve __LINE__ being numeric issue)
#define STRINGIFY(x) #x
#define TO_STRING(x) STRINGIFY(x)





/// log system example
//int main() {
//    // 1. info
//    LOG_INFO("PBD Engine v1.0 started, particle count: %d", 1000);
//    LOG_INFO("Render module initialized, window size: %dx%d", 1280, 720);
//
//    // 2. success
//    LOG_SUCCESS("Model loaded successfully, vertex count: %d", 2560);
//    LOG_SUCCESS("Constraint solve converged, iterations: %d", 15);
//
//    // 3. warning
//    LOG_WARNING("Time step too large: %.6f (recommended < 0.01s)", 0.015);
//    LOG_WARNING("Stiffness value %.2f out of range [0,1]", 1.2);
//
//    // 4. debug
//    double particle_pos_x = 1.2345, particle_pos_y = -0.6789, particle_pos_z = 2.3456;
//    double constraint_error = 0.0012;
//    LOG_DEBUG("Particle #%d position: (%.4f, %.4f, %.4f), constraint error: %.6f",
//        512, particle_pos_x, particle_pos_y, particle_pos_z, constraint_error);
//
//    // 5. verbose
//    double delta_x = 0.0005, delta_v = 0.023;
//    LOG_VERBOSE("Implicit Euler step: delta_x=%.6f, delta_v=%.6f, stiffness matrix det: %.4f",
//        delta_x, delta_v, 0.9876);
//
//    // 6. error and fatal
//    LOG_ERROR("Constraint solve failed for particle #%d, inverse mass is zero", 10);
//    LOG_FATAL("PBD Engine shutdown: no particles in system!");
//
//
//    return 0;
//}


#define WINDOW_WIDTH    2560
#define WINDOW_HEIGHT   1440
#define VIEWPORT_WIDTH  1920
#define VIEWPORT_HEIGHT 1440


#include "reflection.h"
#include "serialization.h"



// scene data structure
struct SceneData {
    // mesh file path
    std::string obj_path = "";
    std::string tet_path = "";
    
    // deformation parameters
    vec3 gravity = vec3::Zero();
    float time_step = 0.0;
    float damping_factor = 0.0;
    int iterations = 0;
    float stretch_stiffness = 0.0;
    float volume_stiffness = 0.0;
    float energy_stiffness = 0.0;

    // collision parameters
    float bound_size = 0.0;
    float rebound_coefficient = 0.0;
    float collision_radius = 0.0;
    float is_friction = true;
    float static_friction_coeffiecient = 0.9;
    float dynamic_friction_coeffient = 0.9;
    float ground_friction_intensity = 0.9;

};

const real cut_offset = 0.003; // position offset

#endif
