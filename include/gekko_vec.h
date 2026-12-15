#pragma once

#include <cstdint>
#include <cstring>
#include <type_traits>
#include <utility>

#if defined(_MSC_VER) && !defined(__clang__)
#define GEKKO_FORCE_INLINE __forceinline
#define GEKKO_NO_INLINE __declspec(noinline)
#else
#define GEKKO_FORCE_INLINE inline __attribute__((always_inline))
#define GEKKO_NO_INLINE __attribute__((noinline))
#endif

namespace GekkoDS {
// fw declare types
class MemStream;

// A simple dynamic array for trivially copyable types.
template <typename T> class Vec {
    static_assert(std::is_trivially_copyable_v<T>,
                  "DS::Vec<T> only supports trivially copyable types");
    static_assert(!std::is_pointer_v<T>, "DS::Vec<T> does not support pointer types");

    T* _data = nullptr;
    uint32_t _size = 0, _capacity = 0;

    void ensure_capacity(uint32_t min_capacity) {
        if (min_capacity > _capacity) {
            grow(min_capacity);
        }
    }

    void grow(uint32_t min_capacity) {
        uint32_t new_capacity = _capacity ? _capacity : 8;
        while (new_capacity < min_capacity) {
            new_capacity *= 2;
        }

        T* new_data = new T[new_capacity];

        if (_data) {
            std::memcpy(new_data, _data, _size * sizeof(T));
            delete[] _data;
        }

        _data = new_data;
        _capacity = new_capacity;
    }

    template <typename U> friend void load_vec(Vec<U>& vec, MemStream& stream);

    template <typename U> friend void save_vec(Vec<U>& vec, MemStream& stream);

  public:
    Vec() = default;

    Vec(const Vec& other) : _size(other._size), _capacity(other._capacity) {
        if (_capacity) {
            _data = new T[_capacity];
            std::memcpy(_data, other._data, _size * sizeof(T));
        }
    }

    Vec& operator=(const Vec& other) {
        if (this == &other)
            return *this;
        T* new_data = nullptr;
        if (other._capacity) {
            new_data = new T[other._capacity];
            std::memcpy(new_data, other._data, other._size * sizeof(T));
        }
        delete[] _data;
        _data = new_data;
        _size = other._size;
        _capacity = other._capacity;
        return *this;
    }

    Vec(Vec&& other) noexcept : _data(other._data), _size(other._size), _capacity(other._capacity) {
        other._data = nullptr;
        other._size = 0;
        other._capacity = 0;
    }

    Vec& operator=(Vec&& other) noexcept {
        if (this == &other)
            return *this;
        delete[] _data;
        _data = other._data;
        _size = other._size;
        _capacity = other._capacity;
        other._data = nullptr;
        other._size = 0;
        other._capacity = 0;
        return *this;
    }

    ~Vec() {
        delete[] _data;
    }

    void push_back(const T& value) {
        ensure_capacity(_size + 1);
        _data[_size++] = value;
    }

    void push_back_range(const Vec<T>& other) {
        ensure_capacity(_size + other._size);
        std::memcpy(_data + _size, other._data, other._size * sizeof(T));
        _size += other._size;
    }

    void push_back_range(const T* values, uint32_t count) {
        ensure_capacity(_size + count);
        std::memcpy(_data + _size, values, count * sizeof(T));
        _size += count;
    }

    // New elements are left uninitialized.
    void resize(uint32_t size) {
        ensure_capacity(size);
        _size = size;
    }

    void pop_back() {
        if (_size > 0) {
            _size--;
        }
    }

    void remove_at(uint32_t index) {
        if (index >= _size) {
            return;
        }
        if (index != _size - 1) {
            std::swap(_data[index], _data[_size - 1]);
        }
        pop_back();
    }

    void remove_first(const T& value) {
        for (uint32_t i = 0; i < _size; ++i) {
            if (_data[i] == value) {
                remove_at(i);
                return;
            }
        }
    }

    bool contains(const T& value) const {
        for (uint32_t i = 0; i < _size; ++i) {
            if (_data[i] == value) {
                return true;
            }
        }
        return false;
    }

    T& back() {
        return _data[_size - 1];
    }
    const T& back() const {
        return _data[_size - 1];
    }

    T& operator[](uint32_t i) {
        return _data[i];
    }
    const T& operator[](uint32_t i) const {
        return _data[i];
    }

    T& get(uint32_t index) {
        return _data[index];
    }
    const T& get(uint32_t index) const {
        return _data[index];
    }

    uint32_t size() const {
        return _size;
    }
    uint32_t capacity() const {
        return _capacity;
    }

    bool empty() const {
        return _size == 0;
    }

    void clear() {
        _size = 0;
    }

    T* data() {
        return _data;
    }
    const T* data() const {
        return _data;
    }

    T* begin() {
        return _data;
    }
    T* end() {
        return _data + _size;
    }

    const T* begin() const {
        return _data;
    }
    const T* end() const {
        return _data + _size;
    }
};
} // namespace GekkoDS
