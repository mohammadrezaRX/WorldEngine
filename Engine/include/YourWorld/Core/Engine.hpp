#pragma once
#include <memory>
#include <string>

namespace yw {
class Application;

struct EngineConfig final {
    std::string windowTitle = "WorldEngine Application";
    int windowWidth = 1280;
    int windowHeight = 720;
};

class Engine final {
public:
    Engine();
    ~Engine();
    Engine(const Engine&) = delete;
    Engine& operator=(const Engine&) = delete;
    Engine(Engine&&) = delete;
    Engine& operator=(Engine&&) = delete;
    [[nodiscard]] bool initialize(const EngineConfig& config = {});
    [[nodiscard]] int run(Application& application);
    void requestStop() noexcept;
    void shutdown() noexcept;
private:
    class Impl;
    std::unique_ptr<Impl> impl_;
};
} // namespace yw
