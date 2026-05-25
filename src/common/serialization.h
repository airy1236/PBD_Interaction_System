#ifndef __SERIALIZER_H__
#define __SERIALIZER_H__

#include <iostream>
#include <vector>
#include <string>
#include <type_traits>
#include <iomanip>

#include <Eigen/Dense>

#include "reflection.h"

namespace Serialization {

	// type detection 
	// Traits (SFINAE)

	// eigen
	template <typename T> struct is_eigen : std::false_type {};
	template <typename D> struct is_eigen<Eigen::DenseBase<D>> : std::true_type {};
	template <typename D> struct is_eigen<Eigen::QuaternionBase<D>> : std::true_type {};
	template <typename T> inline constexpr bool is_eigen_v = std::is_base_of_v<Eigen::DenseBase<T>, T> || is_eigen<T>::value;

	// STL Vector
	template<typename T> struct is_vector : std::false_type {};
	template<typename T, typename A> struct is_vector<std::vector<T, A>> : std::true_type {};
	template<typename T> inline constexpr bool is_vector_v = is_vector<T>::value;


	template<typename T> inline constexpr bool is_reflected_class_v = Reflection::TypeInfo<std::decay_t<T>>::IsReflected;
	template<typename T> inline constexpr bool is_reflected_enum_v = Reflection::EnumInfo<std::decay_t<T>>::IsReflected;



	template <typename T>
	void Write(std::ostream& os, const T& val, int indentLevel = 0);



	inline void WriteIndent(std::ostream& os, int level) {
		for (int i = 0; i < level; ++i) os << "  ";
	}



	// [base type] (int, float, double, string...)
	template <typename T>
	typename std::enable_if_t<
		!is_reflected_class_v<T> &&
		!is_reflected_enum_v<T> &&
		!is_eigen_v<T> &&
		!is_vector_v<T>
	>
		WriteImpl(std::ostream& os, const T& val, int indent) {
		os << val;
	}

	// [specialization] bool
	inline void WriteImpl(std::ostream& os, bool val, int indent) {
		os << (val ? "true" : "false");
	}

	// [specialization] string
	inline void WriteImpl(std::ostream& os, const std::string& val, int indent) {
		os << "\"" << val << "\"";
	}

	// [Eigen] matrix / vector
	template <typename T>
	typename std::enable_if_t<is_eigen_v<T>>
		WriteImpl(std::ostream& os, const T& val, int indent) {
		os << "[";
		for (int i = 0; i < val.size(); ++i) {
			os << val.reshaped()[i];
			if (i < val.size() - 1) os << ", ";
		}
		os << "]";
	}

	// [STL Vector]
	template <typename T>
	typename std::enable_if_t<is_vector_v<T>>
		WriteImpl(std::ostream& os, const T& vec, int indent) {
		if (vec.empty()) {
			os << "[]";
			return;
		}
		os << "[\n";
		for (size_t i = 0; i < vec.size(); ++i) {
			WriteIndent(os, indent + 1);
			Write(os, vec[i], indent + 1);
			if (i < vec.size() - 1) os << ",";
			os << "\n";
		}
		WriteIndent(os, indent);
		os << "]";
	}

	// [reflection enumeration]
	template <typename T>
	typename std::enable_if_t<is_reflected_enum_v<T>>
		WriteImpl(std::ostream& os, const T& val, int indent) {
		auto values = Reflection::EnumInfo<T>::GetValues();
		const char* name = nullptr;

		// find enumeration name
		std::apply([&](auto&&... args) {
			((args.value == val ? name = args.name : nullptr), ...);
			}, values);

		if (name) os << name;
		else os << static_cast<int>(val); // Fallback to int
	}

	// [pointer types]
	template <typename T>
	typename std::enable_if_t<std::is_pointer_v<T> && !std::is_function_v<std::remove_pointer_t<T>>>
		WriteImpl(std::ostream& os, T ptr, int indent) {
		if (ptr) {
			os << "Pointer(";
			Write(os, *ptr, indent);
			os << ")";
		}
		else {
			os << "nullptr";
		}
	}

	// [reflection class / structure]
	template <typename T>
	typename std::enable_if_t<is_reflected_class_v<T>>
		WriteImpl(std::ostream& os, const T& obj, int indent) {
		os << Reflection::TypeInfo<std::decay_t<T>>::GetName() << " {\n";

		Reflection::VisitMembers(const_cast<T&>(obj), [&](const auto& info, auto& instance) {
			using InfoType = std::decay_t<decltype(info)>;

			if constexpr (std::is_same_v<InfoType, Reflection::NullMember>) return;
			else if constexpr (std::is_member_function_pointer_v<decltype(info.ptr)>) {
				if constexpr (requires { InfoType::IsProperty; }) {
					WriteIndent(os, indent + 1);
					os << info.name << ": ";
					Write(os, info.GetValue(instance), indent + 1);
					os << "\n";
				}
				else {
					return; // common method
				}
			}
			else if constexpr (std::is_pointer_v<decltype(info.ptr)> && std::is_function_v<std::remove_pointer_t<decltype(info.ptr)>>) return;
			else {
				WriteIndent(os, indent + 1);
				os << info.name << ": ";
				if constexpr (std::is_member_object_pointer_v<decltype(info.ptr)>) {
					Write(os, info.GetValue(instance), indent + 1);
				}
				else {
					Write(os, info.GetValue(), indent + 1);
				}
				os << "\n";
			}
		});

		WriteIndent(os, indent);
		os << "}";
	}

	// unified interface
	template <typename T>
	void Write(std::ostream& os, const T& val, int indentLevel) {
		WriteImpl(os, val, indentLevel);
	}

};

// global operator<< override
// std::cout << XX << std::endl;
template <typename T>
typename std::enable_if_t<
	Serialization::is_reflected_class_v<T> ||
	Serialization::is_reflected_enum_v<T>,
	std::ostream&
>
operator<<(std::ostream& os, const T& obj) {
	Serialization::Write(os, obj, 0);
	return os;
}

#endif