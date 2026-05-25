#ifndef __REFLECTION_H__
#define __REFLECTION_H__

#include <tuple>
#include <string>
#include <type_traits>
#include <functional>
#include <typeinfo>

namespace Reflection {

    struct NullType {};
    struct NullMember {};


    namespace Meta {
        struct Range { 
            float min; float max; 
            constexpr Range(float _min, float _max) : min(_min), max(_max) {}
        };
        struct Step { 
            float val; 
            constexpr Step(float _val) : val(_val) {}
        };
        struct Tooltip { 
            const char* text; 
            constexpr Tooltip(const char* t) : text(t) {}
        };
        struct ReadOnly {};
        struct Hidden {};
        struct NoHeader {};
        struct Color { 
            bool showAlpha = false; 
            constexpr Color(bool sa = false) : showAlpha(sa) {}
        };
        template <typename T> struct DefaultValue { 
            T value; 
            constexpr DefaultValue(T v) : value(v) {}
        };
    }


    template <typename TargetAttr, typename Tuple>
    const TargetAttr* GetAttr(const Tuple& tp) {
        
        if constexpr (std::tuple_size_v<Tuple> == 0) {
            return nullptr;
        }
        else {
            const TargetAttr* result = nullptr;

            std::apply([&](auto&&... args) {

                ([&](auto&& arg) {

                    using ArgType = std::decay_t<decltype(arg)>;
                    if constexpr (std::is_same_v<ArgType, TargetAttr>) {
                        result = &arg;
                    }

                    }(args), ...);

                }, tp);

            return result;
        }
    }


    template <typename Class, typename T, typename... Attrs>
    struct Field {
        using Type = T;
        const char* name;
        T Class::* ptr;
        std::tuple<Attrs...> attrs;

        constexpr Field(const char* n, T Class::* p, std::tuple<Attrs...> a) : name(n), ptr(p), attrs(a) {}

        template <typename AttrType> const AttrType* Get() const { return GetAttr<AttrType>(attrs); }
        template <typename AttrType> bool Has() const { return Get<AttrType>() != nullptr; }

        template <typename Instance>
        decltype(auto) GetValue(Instance& obj) const { return std::invoke(ptr, obj); }

        template <typename Instance, typename ValueType>
        void SetValue(Instance& obj, ValueType&& val) const { std::invoke(ptr, obj) = std::forward<ValueType>(val); }
    };

    template <typename T, typename... Attrs>
    struct StaticField {
        using Type = T;
        const char* name;
        T* ptr;
        std::tuple<Attrs...> attrs;

        constexpr StaticField(const char* n, T* p, std::tuple<Attrs...> a) : name(n), ptr(p), attrs(a) {}

        template <typename AttrType> const AttrType* Get() const { return GetAttr<AttrType>(attrs); }
        template <typename AttrType> bool Has() const { return Get<AttrType>() != nullptr; }

        T& GetValue() const { return *ptr; }
        template <typename ValueType> void SetValue(ValueType&& val) const { *ptr = std::forward<ValueType>(val); }
    };


    template <typename Func, typename... Attrs>
    struct Method;

    template <typename Class, typename Ret, typename... Args, typename... Attrs>
    struct Method<Ret(Class::*)(Args...), Attrs...> {
        using ArgsTuple = std::tuple<std::decay_t<Args>...>;

        const char* name;
        Ret(Class::* ptr)(Args...);
        std::tuple<Attrs...> attrs;

        template <typename AttrType> const AttrType* Get() const { return GetAttr<AttrType>(attrs); }

        template <typename Instance, typename... CallArgs>
        decltype(auto) Invoke(Instance& obj, CallArgs&&... args) const {
            return std::invoke(ptr, obj, std::forward<CallArgs>(args)...);
        }
    };

    // const
    template <typename Class, typename Ret, typename... Args, typename... Attrs>
    struct Method<Ret(Class::*)(Args...) const, Attrs...> {
        using ArgsTuple = std::tuple<std::decay_t<Args>...>;

        const char* name;
        Ret(Class::* ptr)(Args...) const;
        std::tuple<Attrs...> attrs;

        template <typename AttrType> const AttrType* Get() const { return GetAttr<AttrType>(attrs); }

        template <typename Instance, typename... CallArgs>
        decltype(auto) Invoke(Instance& obj, CallArgs&&... args) const {
            return std::invoke(ptr, obj, std::forward<CallArgs>(args)...);
        }
    };


    template <typename Func, typename... Attrs>
    struct StaticMethod;

    template <typename Ret, typename... Args, typename... Attrs>
    struct StaticMethod<Ret(*)(Args...), Attrs...> {
        using ArgsTuple = std::tuple<std::decay_t<Args>...>;

        const char* name;
        Ret(*ptr)(Args...);
        std::tuple<Attrs...> attrs;

        template <typename AttrType> const AttrType* Get() const { return GetAttr<AttrType>(attrs); }

        template <typename... CallArgs>
        decltype(auto) Invoke(CallArgs&&... args) const {
            return std::invoke(ptr, std::forward<CallArgs>(args)...);
        }
    };

    template <typename Class, typename Ret, typename... Attrs>
    struct Property {
        static constexpr bool IsProperty = true;
        using Type = Ret;
        const char* name;
        Ret(Class::* ptr)() const; // storage member function pointer
        std::tuple<Attrs...> attrs;

        constexpr Property(const char* n, Ret(Class::* p)() const, std::tuple<Attrs...> a)
            : name(n), ptr(p), attrs(a) {
        }

        template <typename AttrType> const AttrType* Get() const { return GetAttr<AttrType>(attrs); }

        template <typename Instance>
        decltype(auto) GetValue(const Instance& obj) const { return std::invoke(ptr, obj); }
    };

    template <typename E>
    struct EnumValue {
        const char* name;
        E value;
    };

    template <typename E> struct EnumInfo {
        static constexpr bool IsReflected = false;
        static constexpr auto GetValues() { return std::make_tuple(); }
    };

    template <typename T> struct TypeInfo {
        static constexpr bool IsReflected = false;
        using Base = NullType;
        static const char* GetName() { return typeid(T).name(); }
        inline static constexpr std::tuple<> members{};
    };


    template <typename Class, typename T, typename... Attrs>
    constexpr auto MakeField(const char* name, T Class::* ptr, Attrs&&... attrs) {
        return Field<Class, T, std::decay_t<Attrs>...>(name, ptr, std::make_tuple(std::forward<Attrs>(attrs)...));
    }

    template <typename T, typename... Attrs>
    constexpr auto MakeStaticField(const char* name, T* ptr, Attrs&&... attrs) {
        return StaticField<T, std::decay_t<Attrs>...>(name, ptr, std::make_tuple(std::forward<Attrs>(attrs)...));
    }

    template <typename Class, typename Ret, typename... Args, typename... Attrs>
    constexpr auto MakeMethod(const char* name, Ret(Class::* ptr)(Args...), Attrs... attrs) {
        return Method<Ret(Class::*)(Args...), Attrs...>{name, ptr, std::make_tuple(attrs...)};
    }

    template <typename Class, typename Ret, typename... Args, typename... Attrs>
    constexpr auto MakeMethod(const char* name, Ret(Class::* ptr)(Args...) const, Attrs... attrs) {
        return Method<Ret(Class::*)(Args...) const, Attrs...>{name, ptr, std::make_tuple(attrs...)};
    }

    template <typename Ret, typename... Args, typename... Attrs>
    constexpr auto MakeStaticMethod(const char* name, Ret(*ptr)(Args...), Attrs... attrs) {
        return StaticMethod<Ret(*)(Args...), Attrs...>{name, ptr, std::make_tuple(attrs...)};
    }

    template <typename Class, typename Ret, typename... Attrs>
    constexpr auto MakeProperty(const char* name, Ret(Class::* ptr)() const, Attrs&&... attrs) {
        return Property<Class, Ret, std::decay_t<Attrs>...>(name, ptr, std::make_tuple(std::forward<Attrs>(attrs)...));
    }


#define REFLECT_ENUM_BEGIN(EnumType) \
        template <> struct Reflection::EnumInfo<EnumType> { \
            static constexpr bool IsReflected = true; \
            using Type = EnumType; \
            static constexpr auto GetValues() { return std::make_tuple(

#define REFLECT_ENUM_VALUE(Value) \
        Reflection::EnumValue<Type>{ #Value, Type::Value },

#define REFLECT_ENUM_END() \
        Reflection::EnumValue<Type>{ nullptr, {} } \
            ); } \
        };

#define REFLECT_BEGIN(ClassType) \
        template <> struct Reflection::TypeInfo<ClassType> { \
            static constexpr bool IsReflected = true; \
            using Type = ClassType; \
            using Base = Reflection::NullType; \
            static const char* GetName() { return #ClassType; } \
            inline static constexpr auto members = std::make_tuple(

#define REFLECT_DERIVED(ClassType, BaseType) \
        template <> struct Reflection::TypeInfo<ClassType> { \
            static constexpr bool IsReflected = true; \
            using Type = ClassType; \
            using Base = BaseType; \
            static const char* GetName() { return #ClassType; } \
            inline static constexpr auto members = std::make_tuple(

#define REFLECT_TEMPLATE_BEGIN(TemplateArgs, ClassType) \
        TemplateArgs struct Reflection::TypeInfo<ClassType> { \
            static constexpr bool IsReflected = true; \
            using Type = ClassType; \
            using Base = Reflection::NullType; \
            static const char* GetName() { return typeid(Type).name(); } \
            inline static constexpr auto members = std::make_tuple(

#define REFLECT_FIELD(Name, ...) \
        Reflection::MakeField(#Name, &Type::Name, ##__VA_ARGS__),

#define REFLECT_STATIC_FIELD(Name, ...) \
        Reflection::MakeStaticField(#Name, &Type::Name, ##__VA_ARGS__),

#define REFLECT_METHOD(Name, ...) \
        Reflection::MakeMethod(#Name, &Type::Name, ##__VA_ARGS__),

#define REFLECT_STATIC_METHOD(Name, ...) \
        Reflection::MakeStaticMethod(#Name, &Type::Name, ##__VA_ARGS__),

// for const getter method
#define REFLECT_PROPERTY(Name, GetterFunc, ...) \
        Reflection::MakeProperty(#Name, &Type::GetterFunc, ##__VA_ARGS__),

#define REFLECT_END() \
        Reflection::NullMember{} \
            ); \
        };

    template <typename T, typename Func>
    void VisitMembers(T& instance, Func&& func) {
        using Info = TypeInfo<std::decay_t<T>>;
        if constexpr (!std::is_same_v<typename Info::Base, NullType>) {
            VisitMembers<typename Info::Base>(instance, func);
        }
        std::apply([&](auto&&... args) {
            (func(args, instance), ...);
            }, Info::members);
    }


// friend interface
#define REFLECT_FRIEND \
        template<typename T> friend struct Reflection::TypeInfo;

};

#endif