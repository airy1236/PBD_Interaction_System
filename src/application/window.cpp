#include "window.h"

#include <sstream>

Window* Window::instance = nullptr;

Window* Window::GetInstance() {
	if (instance == nullptr) instance = new Window();
	return instance;
}

GLFWwindow* Window::GetWindow() {
	return window;
}

int Window::GetWidth() {
	return width;
}

int Window::GetHeight() {
	return height;
}

std::string Window::GetTitle() {
	return title;
}

bool Window::Initialize(const int& w, const int& h) {
	width = w;
	height = h;

	if (!glfwInit()) {
		LOG_FATAL("GLFW initialization failed!");
	}
	glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 4);
	glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 6);
	glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
#ifdef __APPLE__
	glfwWindowHint(GLFW_OPENGL_FORWARD_COMPAT, GL_TRUE); // MacOS
#endif
	glfwWindowHint(GLFW_RESIZABLE, GL_FALSE);
	glfwWindowHint(GLFW_OPENGL_FORWARD_COMPAT, GLFW_TRUE);
	glfwWindowHint(GLFW_SAMPLES, 4);

	window = glfwCreateWindow(width, height, title.c_str(), NULL, NULL);
	if (window == nullptr) {
		LOG_FATAL("GLFW window creation failed!");
		glfwTerminate();
		return false;
	}

	glfwMakeContextCurrent(window);
	glfwSetInputMode(window, GLFW_CURSOR, GLFW_CURSOR_NORMAL);
	glfwSetWindowUserPointer(window, this);

	if (!gladLoadGLLoader((GLADloadproc)glfwGetProcAddress)) {
		LOG_FATAL("Fail to initialize GLAD!");
		return false;
	}
	// GL_REGISTER_DEBUG_CALLBACK(); // only enabled in Debug mode
	GL_CHECK_ERROR();

	// optput info to command
	const char* glVersion = (const char*)glGetString(GL_VERSION);
	const char* glRenderer = (const char*)glGetString(GL_RENDERER);
	const char* glVendor = (const char*)glGetString(GL_VENDOR);
	const char* glslVersion = (const char*)glGetString(GL_SHADING_LANGUAGE_VERSION);
	LOG_INFO("========== OpenGL Hardware Info ==========");
	LOG_INFO("OpenGL Version: %s", glVersion ? glVersion : "Unknown");
	LOG_INFO("GPU Renderer: %s", glRenderer ? glRenderer : "Unknown");
	LOG_INFO("GPU Vendor: %s", glVendor ? glVendor : "Unknown");
	LOG_INFO("GLSL Version: %s", glslVersion ? glslVersion : "Unknown");
	LOG_SUCCESS("OpenGL hardware info retrieved successfully!");
	
	return true;
}

bool Window::Update() {
	if (glfwWindowShouldClose(window)) return false;

	glfwPollEvents();

	glfwSwapBuffers(window);

	TitleFPS();

	return true;
}

bool Window::Destroy() {
	glfwTerminate();

	return true;
}

void Window::TitleFPS() {
	static double time0 = glfwGetTime();
	double time1 = glfwGetTime();
	static int dframe = 0;
	double dt = time1 - time0;
	++dframe;
	if (dt >= 1.0) {
		std::stringstream info;
		info.precision(1);
		info << title << "     " << std::fixed << dframe / dt << "FPS";
		glfwSetWindowTitle(window, info.str().c_str());

		time0 = time1;
		dframe = 0;
	}
}

Window::Window() {}
Window::~Window() {}