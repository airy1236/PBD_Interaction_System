#ifndef __PROPERTY_EDITOR_H__
#define __PROPERTY_EDITOR_H__

#include <array>
#include <type_traits>

#include <Eigen/Dense>
#include <imgui/imgui.h>
#include <imgui/imgui_impl_glfw.h>
#include <imgui/imgui_impl_opengl3.h>
#define IMGUI_IMPL_OPENGL_LOADER_GLAD

#include "../../common/common.h"
#include "../../common/reflection.h"

namespace GUI {
    using namespace Reflection;

    // SFINAE Traits
    template <typename T> struct is_eigen : std::false_type {};
    template <typename D> struct is_eigen<Eigen::DenseBase<D>> : std::true_type {};
    template <typename D> struct is_eigen<Eigen::QuaternionBase<D>> : std::true_type {};
    template <typename T> inline constexpr bool is_eigen_v = std::is_base_of_v<Eigen::DenseBase<T>, T> || is_eigen<T>::value;

    template<typename T> struct is_vector : std::false_type {};
    template<typename T, typename A> struct is_vector<std::vector<T, A>> : std::true_type {};
    template<typename T> inline constexpr bool is_vector_v = is_vector<T>::value;

    template<typename T> struct is_string : std::false_type {};
    template<> struct is_string<std::string> : std::true_type {};
    template<typename T> inline constexpr bool is_string_v = is_string<T>::value;

    template<typename T> inline constexpr bool is_reflected_enum_v = EnumInfo<T>::IsReflected;
    template<typename T> inline constexpr bool is_reflected_class_v = TypeInfo<T>::IsReflected;

    // Trait to detect Reflection::Property (which has static constexpr bool IsProperty = true)
    template <typename T, typename = void> struct is_property_accessor : std::false_type {};
    template <typename T> struct is_property_accessor<T, std::enable_if_t<T::IsProperty>> : std::true_type {};

    // forward statement
    template <typename T> void DrawInspector(T& obj, const char* label = nullptr);

    // PropertyDrawer (general drawer)

    // 0. Fallback
    template <typename T, typename Enable = void>
    struct PropertyDrawer {
        static void Draw(const char* label, T& val) { ImGui::TextDisabled("%s: [Unknown]", label); }
    };

    // 1. Basic Types
    template <> struct PropertyDrawer<double> {
        static void Draw(const char* l, double& v) {
            float v_ = static_cast<float>(v);
            if (ImGui::DragFloat(l, &v_, 0.01f)) v = static_cast<double>(v_);
        }
    };
    template <> struct PropertyDrawer<float> { static void Draw(const char* l, float& v) { ImGui::DragFloat(l, &v, 0.01f); } };
    template <> struct PropertyDrawer<int> { static void Draw(const char* l, int& v) { ImGui::DragInt(l, &v); } };
    template <> struct PropertyDrawer<bool> { static void Draw(const char* l, bool& v) { ImGui::Checkbox(l, &v); } };
    template <> struct PropertyDrawer<std::string> {
        static void Draw(const char* l, std::string& v) {
            if (v.capacity() < 128) v.reserve(128);
            char* buf = const_cast<char*>(v.data());
            v.resize(128);
            if (ImGui::InputText(l, buf, v.size())) v.resize(strlen(buf));
            else v.resize(strlen(buf));
        }
    };

    // 2. Eigen Types
    template <typename T>
    struct PropertyDrawer<T, std::enable_if_t<is_eigen_v<T>>> {
        static void Draw(const char* label, T& val) {
            if constexpr (std::is_same_v<T, Eigen::Quaternionf> || std::is_same_v<T, Eigen::Quaterniond>) {
                ImGui::DragFloat4(label, val.coeffs().data(), 0.01f);
                return;
            }
            constexpr int rows = T::RowsAtCompileTime;
            constexpr int cols = T::ColsAtCompileTime;
            ImGui::PushID(label);
            float v[rows] = { 0 };
            for (int i = 0; i < rows; ++i) {
                v[i] = val[i];
            }
            if constexpr (cols == 1 && rows >= 2 && rows <= 4) {
                if constexpr (rows == 2) {
                    if (ImGui::DragFloat2(label, v, 0.01f)) {
                        for (int i = 0; i < 2; ++i) val[i] = v[i];
                    }
                }
                else if constexpr (rows == 3) {
                    if (ImGui::DragFloat3(label, v, 0.01f)) {
                        for (int i = 0; i < 3; ++i) val[i] = v[i];
                    }
                }
                else if constexpr (rows == 4) {
                    if (ImGui::DragFloat4(label, v, 0.01f)) {
                        for (int i = 0; i < 4; ++i) val[i] = v[i];
                    }
                }
            }
            else {
                if (ImGui::TreeNode(label)) {
                    for (int r = 0; r < val.rows(); ++r) {
                        ImGui::PushID(r);
                        for (int c = 0; c < val.cols(); ++c) {
                            ImGui::PushID(c);
                            ImGui::SetNextItemWidth(60.0f);
                            ImGui::DragFloat("##c", &val(r, c), 0.01f);
                            ImGui::SameLine();
                            ImGui::PopID();
                        }
                        ImGui::NewLine();
                        ImGui::PopID();
                    }
                    ImGui::TreePop();
                }
            }
            ImGui::PopID();
        }
    };

    // 3. Enum (ComboBox)
    template <typename T>
    struct PropertyDrawer<T, std::enable_if_t<is_reflected_enum_v<T>>> {
        static void Draw(const char* label, T& val) {
            auto values = EnumInfo<T>::GetValues();
            const char* preview = "Unknown";
            std::apply([&](auto&&... args) { ((args.value == val ? preview = args.name : nullptr), ...); }, values);
            if (ImGui::BeginCombo(label, preview)) {
                std::apply([&](auto&&... args) {
                    ([&]() {
                        if (ImGui::Selectable(args.name, val == args.value)) val = args.value;
                        }(), ...);
                    }, values);
                ImGui::EndCombo();
            }
        }
    };

    // 4. STL Vector (Recursive)
    template <typename T>
    struct PropertyDrawer<T, std::enable_if_t<is_vector_v<T>>> {
        static void Draw(const char* label, T& val) {
            if (ImGui::TreeNode(label)) {
                ImGui::TextDisabled("Size: %d", (int)val.size());
                ImGui::SameLine();
                if (ImGui::Button("+")) val.resize(val.size() + 1);
                ImGui::SameLine();
                if (ImGui::Button("-") && !val.empty()) val.pop_back();

                for (size_t i = 0; i < val.size(); ++i) {
                    ImGui::PushID((int)i);
                    std::string itemLabel = "[" + std::to_string(i) + "]";
                    PropertyDrawer<typename T::value_type>::Draw(itemLabel.c_str(), val[i]);
                    ImGui::PopID();
                }
                ImGui::TreePop();
            }
        }
    };

    // 5. Reflected Class (Recursive)
    template <typename T>
    struct PropertyDrawer<T, std::enable_if_t<is_reflected_class_v<T>>> {
        static void Draw(const char* label, T& val) {
            DrawInspector(val, label);
        }
    };

    // InspectorVisitor (logical bridge)
    struct InspectorVisitor {

        template <typename Info, typename Class>
        void operator()(const Info& info, Class& obj) {
            if constexpr (std::is_same_v<Info, Reflection::NullMember>) {
                return;
            }
            // 1. Property (Getter only) - Must come before Instance Function check
            else if constexpr (is_property_accessor<Info>::value) {
                DrawProperty(info, obj);
            }
            // 2. Instance Field
            else if constexpr (std::is_member_object_pointer_v<decltype(info.ptr)>) {
                DrawField(info, info.GetValue(obj));
            }
            // 3. Static Field (Pointer but not Function)
            else if constexpr (std::is_pointer_v<decltype(info.ptr)> && !std::is_function_v<std::remove_pointer_t<decltype(info.ptr)>>) {
                ImGui::TextColored(ImVec4(0.5, 1, 0.5, 1), "[S]"); ImGui::SameLine();
                DrawField(info, info.GetValue());
            }
            // 4. Instance Method
            else if constexpr (std::is_member_function_pointer_v<decltype(info.ptr)>) {
                DrawMethod(info, obj);
            }
            // 5. Static Method
            else {
                ImGui::TextColored(ImVec4(0.5, 1, 0.5, 1), "[S]"); ImGui::SameLine();
                DrawStaticMethod(info);
            }
        }

    private:
        // --- Property Logic (Read Only) ---
        template <typename Info, typename Class>
        void DrawProperty(const Info& info, const Class& obj) {
            if (info.template Get<Meta::Hidden>()) return;

            // Get value and decay to non-const/non-ref type for the Drawer
            using ValType = std::decay_t<decltype(info.GetValue(obj))>;
            ValType val = info.GetValue(obj);

            ImGui::BeginDisabled(); // Read-only visual style
            PropertyDrawer<ValType>::Draw(info.name, val);
            ImGui::EndDisabled();

            // Tooltip
            if (auto t = info.template Get<Meta::Tooltip>()) {
                if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", t->text);
            }
        }

        // --- Field Logic ---
        template <typename Info, typename T>
        void DrawField(const Info& info, T& val) {
            if (info.template Get<Meta::Hidden>()) return;
            bool ro = info.template Get<Meta::ReadOnly>();
            if (ro) ImGui::BeginDisabled();

            // Color Editor
            if (auto colorAttr = info.template Get<Meta::Color>()) {
                if constexpr (std::is_same_v<T, Eigen::Vector3f>) ImGui::ColorEdit3(info.name, val.data());
                else if constexpr (std::is_same_v<T, Eigen::Vector4f>) ImGui::ColorEdit4(info.name, val.data(), colorAttr->showAlpha ? 0 : ImGuiColorEditFlags_NoAlpha);
                else PropertyDrawer<T>::Draw(info.name, val);
            }
            // Range Slider
            else if (auto r = info.template Get<Meta::Range>()) {
                if constexpr (std::is_same_v<T, float>) ImGui::SliderFloat(info.name, &val, r->min, r->max);
                else if constexpr (std::is_same_v<T, int>) ImGui::SliderInt(info.name, &val, (int)r->min, (int)r->max);
                else PropertyDrawer<T>::Draw(info.name, val);
            }
            // Default
            else {
                PropertyDrawer<T>::Draw(info.name, val);
            }

            if (ro) ImGui::EndDisabled();

            // Right-click Reset
            if (!ro) HandleDefaultValue(info, val);

            // Tooltip
            if (auto t = info.template Get<Meta::Tooltip>()) {
                if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", t->text);
            }
        }

        template <typename Info, typename T>
        void HandleDefaultValue(const Info& info, T& val) {
            if constexpr (!std::is_const_v<T>) {
                auto defAttr = info.template Get<Meta::DefaultValue<T>>();
                if (defAttr) {
                    if (ImGui::BeginPopupContextItem(info.name)) {
                        if (ImGui::MenuItem("Reset")) val = defAttr->value;
                        ImGui::EndPopup();
                    }
                    if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenBlockedByPopup)) {
                        ImGui::BeginTooltip(); ImGui::Text("Right-click to reset"); ImGui::EndTooltip();
                    }
                }
            }
        }
        // --- Method Logic ---
        struct ArgDrawer {
            int id = 0;
            template<typename T>
            void operator()(T& v) {
                ImGui::PushID(id++);
                PropertyDrawer<T>::Draw("##", v);
                ImGui::SameLine();
                ImGui::TextDisabled("Arg");
                ImGui::PopID();
            }
        };

        template <typename Info, typename Class>
        void DrawMethod(const Info& info, Class& obj) {
            using ArgsTuple = typename Info::ArgsTuple;
            static ArgsTuple argsCache;
            bool invoke = false;

            if constexpr (std::tuple_size_v<ArgsTuple> == 0) {
                if (ImGui::Button(info.name)) invoke = true;
            }
            else {
                if (ImGui::TreeNode(info.name)) {
                    ArgDrawer drawer;
                    std::apply([&](auto&... args) { (drawer(args), ...); }, argsCache);
                    if (ImGui::Button("Invoke")) invoke = true;
                    ImGui::TreePop();
                }
            }
            if (invoke) std::apply([&](auto&... args) { info.Invoke(obj, args...); }, argsCache);
        }

        template <typename Info>
        void DrawStaticMethod(const Info& info) {
            using ArgsTuple = typename Info::ArgsTuple;
            static ArgsTuple argsCache;
            bool invoke = false;

            if (ImGui::Button(info.name)) invoke = true;

            if (invoke) std::apply([&](auto&... args) { info.Invoke(args...); }, argsCache);
        }
    };

    // Main Entry
    template <typename T>
    void DrawInspector(T& obj, const char* label) {
        std::string finalLabel = label ? label : TypeInfo<std::decay_t<T>>::GetName();
        // Check for NoHeader meta attribute on the type itself (if supported by reflection.h later)
        // For now, standard behavior

        bool open = true;
        // Use the object's address as a unique ID scope
        ImGui::PushID(&obj);

        if (label) open = ImGui::CollapsingHeader(finalLabel.c_str(), ImGuiTreeNodeFlags_DefaultOpen);

        if (open) {
            ImGui::Indent();
            VisitMembers(obj, InspectorVisitor{});
            ImGui::Unindent();
        }

        ImGui::PopID();
    }
}

#endif