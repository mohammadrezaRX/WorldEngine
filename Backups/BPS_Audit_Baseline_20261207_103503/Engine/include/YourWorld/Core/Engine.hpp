#pragma once

#include <memory>

namespace yw {

class Application;

class Engine final {
public:
    int run();
    Engine();
    ~Engine();

    Engine(const Engine&) = delete;
    Engine& operator=(const Engine&) = delete;

    Engine(Engine&&) = delete;
    Engine& operator=(Engine&&) = delete;

    [[nodiscard]] bool initialize();
    [[nodiscard]] int run(Application& application);
    void shutdown() noexcept;

private:
    class Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace yw