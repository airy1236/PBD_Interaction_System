#ifndef __EDITOR_H__
#define __EDITOR_H__

#include <glad/glad.h>
#include <glfw/glfw3.h>

#include "../../common/common.h"
#include "property_editor.h"

class ObjMesh;
class TetMesh;
class Deformation;
class Camera;

namespace GUI {
	class Editor {
	public:
		Editor() {}
		~Editor() {}

		void Initialize(GLFWwindow* window);

		void Draw(GLuint viewport_ColorAttachment, ObjMesh& obj_mesh, TetMesh& tet_mesh, Deformation& deformation, Camera& camera);

		void DrawPropertiesPanelOnly(Deformation& deformation, Camera& camera,
			ObjMesh& obj_mesh, TetMesh& tet_mesh);

		void Destroy();

	private:
		GLFWwindow* window = nullptr;
		
		// viewport
		void DrawViewport(GLuint viewport_ColorAttachment);

		// inspector
		void DrawInspectorPlane(Deformation& deformation, Camera& camera);

		void DrawMeshInformationPlane(ObjMesh& obj_mesh, TetMesh& tet_mesh);
	};

};

#endif