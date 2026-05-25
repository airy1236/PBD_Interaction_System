#ifndef __RENDER_QUEUE_H__
#define __RENDER_QUEUE_H_

#include <functional>
#include <vector>
#include <mutex>
#include <Eigen/Core>
#include <glad/glad.h>

struct RenderContext {
    GLuint fbo;
    int width;
    int height;
    Eigen::Matrix4f view;
    Eigen::Matrix4f proj;
};

using RenderCmd = std::function<void(const RenderContext&)>;

class RenderQueue {
public:
    static RenderQueue& Get() {
        static RenderQueue instance;
        return instance;
    }

    void Push(RenderCmd cmd) {
        std::lock_guard<std::mutex> lk(mutex_);
        cmds_.push_back(std::move(cmd));
    }

    // replay in the rendering thread (the caller is responsible for binding FBO/viewport/GL state at the appropriate time)
    void ExecuteAll(const RenderContext& ctx) {
        std::lock_guard<std::mutex> lk(mutex_);
        for (auto& c : cmds_) {
            c(ctx);
        }
    }

    void Clear() {
        std::lock_guard<std::mutex> lk(mutex_);
        cmds_.clear();
    }

private:
    std::vector<RenderCmd> cmds_;
    std::mutex mutex_;
};

#endif