#pragma once

#include <cstdint>

namespace GekkoPhysics {
// Runs batches of tasks on threads that live as long as the pool. A copy starts without threads.
class WorkerPool {
  public:
    using Task = void (*)(void* context, uint32_t index);

    WorkerPool() = default;
    WorkerPool(const WorkerPool& other);
    WorkerPool& operator=(const WorkerPool& other);
    WorkerPool(WorkerPool&& other) noexcept;
    WorkerPool& operator=(WorkerPool&& other) noexcept;
    ~WorkerPool();

    // Calls task for every index below task_count on up to thread_count threads, the caller
    // included, and returns once all calls are done. Thread t runs the indices t, t +
    // thread_count, and so on.
    void Run(uint32_t thread_count, uint32_t task_count, Task task, void* context);

  private:
    struct Shared;

    Shared* _shared = nullptr;

    void Stop();
};
} // namespace GekkoPhysics
