#include <iostream>
#include <vector>
#include <string>

#include <Eigen/Dense>

#include "../src/common/reflection.h"
#include "../src/common/serialization.h"

// ==========================================
// 1. Define and register enum
// ==========================================

enum class GameMode {
    Survival,
    Creative,
    Hardcore
};

// Register enum
REFLECT_ENUM_BEGIN(GameMode)
REFLECT_ENUM_VALUE(Survival)
REFLECT_ENUM_VALUE(Creative)
REFLECT_ENUM_VALUE(Hardcore)
REFLECT_ENUM_END()

// ==========================================
// 2. Define and register nested struct
// ==========================================

struct Transform {
    Eigen::Vector3f position;
    Eigen::Vector3f rotation;
    Eigen::Vector3f scale;

    // Allow reflection system to access private members (default public in struct, but good practice)
    template<typename T> friend struct Reflection::TypeInfo;
};

// Register Transform
REFLECT_BEGIN(Transform)
REFLECT_FIELD(position)
REFLECT_FIELD(rotation)
REFLECT_FIELD(scale)
REFLECT_END()

// ==========================================
// 3. Define and register main class
// ==========================================

class Player {
private: // Demonstrate reflection accessing private members
    std::string name;
    int health;
    float speed;
    bool isAlive;

public:
    // Nested reflection object
    Transform transform;

    // Enum type
    GameMode mode;

    // STL containers
    std::vector<std::string> inventory;
    std::vector<int> scores;

    // Static member variable
    static inline int MaxPlayers = 100;

    // Constructor
    Player() : health(100), speed(5.0f), isAlive(true), mode(GameMode::Survival) {
        transform.position = Eigen::Vector3f::Zero();
        transform.rotation = Eigen::Vector3f::Zero();
        transform.scale = Eigen::Vector3f::Ones();
    }

    // Helper function to set demo data
    void SetupDemoData(const std::string& playerName) {
        name = playerName;
        health = 85;
        speed = 12.5f;
        isAlive = true;
        mode = GameMode::Hardcore;

        transform.position = Eigen::Vector3f(10.0f, 0.0f, 5.0f);
        transform.rotation = Eigen::Vector3f(0.0f, 90.0f, 0.0f);

        inventory = { "Sword", "Shield", "Potion" };
        scores = { 100, 250, 500 };
    }

    // Must declare friend to allow reflection access to private members (name, health, etc.)
    template<typename T> friend struct Reflection::TypeInfo;
};

// Register Player class
REFLECT_BEGIN(Player)
// Basic type fields
REFLECT_FIELD(name)
REFLECT_FIELD(health)
REFLECT_FIELD(speed)
REFLECT_FIELD(isAlive)

// Nested objects
REFLECT_FIELD(transform)

// Enum fields
REFLECT_FIELD(mode)

// Container fields
REFLECT_FIELD(inventory)
REFLECT_FIELD(scores)

// Static fields
REFLECT_STATIC_FIELD(MaxPlayers)
REFLECT_END()


// ==========================================
// Main function: Test serialization
// ==========================================

int main() {
    // 1. Create object instance
    Player player1;

    // 2. Populate data
    player1.SetupDemoData("Hero_01");

    // Modify static variable (Note: affects all instances, reflection reads current value during serialization)
    Player::MaxPlayers = 64;

    // 3. Perform serialization
    // Using overloaded operator<< in serialization.h to output
    std::cout << "========== Serialization Output ==========" << std::endl;
    std::cout << player1 << std::endl;
    std::cout << "==========================================" << std::endl;

    return 0;
}