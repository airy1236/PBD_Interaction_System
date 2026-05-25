#ifndef __WINDOW_H__
#define __WINDOW_H__

#include <glad/glad.h>
#include <GLFW/glfw3.h>

#include "../common/common.h"

// singletion 
class Window {
public:
	static Window* GetInstance();

	GLFWwindow* GetWindow();

	int GetWidth();
	int GetHeight();

	std::string GetTitle();

	bool Initialize(const int& w = 800, const int& h = 600);

	bool Update();

	bool Destroy();

	~Window();

private:

	Window();
	
	static Window* instance;

	GLFWwindow* window = nullptr;

	void TitleFPS();
	std::string title = "Position_Based_Dynamics";

	GLuint width = 0;
	GLuint height = 0;

};

#endif