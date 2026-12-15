#include "gekko_workers.h"

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <mutex>
#include <thread>
#include <vector>

#if defined(__x86_64__) || defined(_M_X64) || defined(__i386__) || defined(_M_IX86)
#include <immintrin.h>
#endif

namespace GekkoPhysics {
namespace {
using Clock = std::chrono::steady_clock;

const auto SPIN_TIME = std::chrono::microseconds(200);

void Relax() {
#if defined(__x86_64__) || defined(_M_X64) || defined(__i386__) || defined(_M_IX86)
    _mm_pause();
#else
    std::this_thread::yield();
#endif
}
} // namespace

struct WorkerPool::Shared {
    std::vector<std::thread> threads;
    std::mutex mutex;
    std::condition_variable wake;
    std::atomic<uint64_t> generation{0};
    std::atomic<uint32_t> finished{0};
    bool stop = false;
    Task task = nullptr;
    void* context = nullptr;
    uint32_t task_count = 0;
    uint32_t thread_count = 0;

    uint64_t AwaitGeneration(uint64_t seen) {
        const Clock::time_point start = Clock::now();
        for (uint32_t spin = 1;; spin++) {
            const uint64_t current = generation.load(std::memory_order_acquire);
            if (current != seen) {
                return current;
            }
            if (spin % 256 == 0 && Clock::now() - start > SPIN_TIME) {
                break;
            }
            Relax();
        }
        std::unique_lock<std::mutex> lock(mutex);
        wake.wait(lock, [&] { return stop || generation.load() != seen; });
        return stop ? seen : generation.load(std::memory_order_acquire);
    }

    void Work(uint32_t thread) {
        uint64_t seen = 0;
        for (;;) {
            const uint64_t current = AwaitGeneration(seen);
            if (current == seen) {
                return;
            }
            seen = current;
            for (uint32_t index = thread; thread < thread_count && index < task_count;
                 index += thread_count) {
                task(context, index);
            }
            finished.fetch_add(1, std::memory_order_release);
        }
    }
};

WorkerPool::WorkerPool(const WorkerPool&) {}

WorkerPool& WorkerPool::operator=(const WorkerPool&) {
    return *this;
}

WorkerPool::WorkerPool(WorkerPool&& other) noexcept : _shared(other._shared) {
    other._shared = nullptr;
}

WorkerPool& WorkerPool::operator=(WorkerPool&& other) noexcept {
    if (this != &other) {
        Stop();
        _shared = other._shared;
        other._shared = nullptr;
    }
    return *this;
}

WorkerPool::~WorkerPool() {
    Stop();
}

void WorkerPool::Stop() {
    if (!_shared) {
        return;
    }
    {
        std::lock_guard<std::mutex> lock(_shared->mutex);
        _shared->stop = true;
    }
    _shared->wake.notify_all();
    for (std::thread& thread : _shared->threads) {
        thread.join();
    }
    delete _shared;
    _shared = nullptr;
}

void WorkerPool::Run(uint32_t thread_count, uint32_t task_count, Task task, void* context) {
    if (thread_count > task_count) {
        thread_count = task_count;
    }
    if (thread_count <= 1) {
        for (uint32_t index = 0; index < task_count; index++) {
            task(context, index);
        }
        return;
    }
    if (_shared && _shared->threads.size() + 1 < thread_count) {
        Stop();
    }
    if (!_shared) {
        _shared = new Shared();
        for (uint32_t thread = 1; thread < thread_count; thread++) {
            _shared->threads.emplace_back([shared = _shared, thread] { shared->Work(thread); });
        }
    }
    Shared& shared = *_shared;
    const uint32_t workers = uint32_t(shared.threads.size());
    shared.task = task;
    shared.context = context;
    shared.task_count = task_count;
    shared.thread_count = thread_count;
    shared.finished.store(0, std::memory_order_relaxed);
    {
        std::lock_guard<std::mutex> lock(shared.mutex);
        shared.generation.fetch_add(1, std::memory_order_release);
    }
    shared.wake.notify_all();
    for (uint32_t index = 0; index < task_count; index += thread_count) {
        task(context, index);
    }
    for (uint32_t spin = 1; shared.finished.load(std::memory_order_acquire) != workers; spin++) {
        if (spin % 1024 == 0) {
            std::this_thread::yield();
        } else {
            Relax();
        }
    }
}
} // namespace GekkoPhysics
