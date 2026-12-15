#pragma once

#include "gekko_vec.h"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace GekkoDS {
// Simple memory stream. Mostly used for saving and loading state of a component.
class MemStream {
    bool _own_buffer;
    size_t _offset = 0;
    Vec<uint8_t>* _buffer;

  public:
    // gives you the option top pass your own buffer
    MemStream(Vec<uint8_t>* out_buffer = nullptr) {
        if (!out_buffer) {
            _buffer = new Vec<uint8_t>();
            _own_buffer = true;
        } else {
            _buffer = out_buffer;
            _own_buffer = false;
        }
    }

    ~MemStream() {
        if (_own_buffer) {
            delete _buffer;
        }
    }

    void write_chunk(const void* data, uint32_t size) {
        _buffer->push_back_range(reinterpret_cast<const uint8_t*>(&size), sizeof(size));
        _offset += sizeof(size);
        _buffer->push_back_range(reinterpret_cast<const uint8_t*>(data), size);
        _offset += size;
    }

    // Read size-prefixed chunk and advance offset past size+data automatically
    // Returns nullptr if not enough data
    const uint8_t* read_chunk(uint32_t& out_size) {
        if (_offset + sizeof(uint32_t) > _buffer->size())
            return nullptr;

        uint32_t size;
        std::memcpy(&size, _buffer->data() + _offset, sizeof(uint32_t));

        if (_offset + sizeof(uint32_t) + size > _buffer->size())
            return nullptr;

        _offset += sizeof(uint32_t); // move past size prefix

        const uint8_t* ptr = _buffer->data() + _offset;

        _offset += size; // move past the chunk data

        out_size = size;
        return ptr;
    }

    void rewind() {
        _offset = 0;
    }
    void seek(size_t offset) {
        _offset = (offset <= _buffer->size()) ? offset : _buffer->size();
    }
    size_t tell() const {
        return _offset;
    }

    const uint8_t* data() {
        return _buffer->data();
    }
    size_t size() const {
        return _buffer->size();
    }
};

// Writes integers as variable-length bytes so small and zero values take one byte. The output is
// complete once the writer is destroyed.
class StateWriter {
    static constexpr uint32_t MAX_VALUE_BYTES = 10;

    Vec<uint8_t>& _out;
    uint8_t* _cursor;
    uint8_t* _limit;

    GEKKO_NO_INLINE void Grow(uint32_t extra = 0) {
        const uint32_t used = uint32_t(_cursor - _out.data());
        _out.resize(std::max(used * 2 + 64, used + extra + MAX_VALUE_BYTES));
        _cursor = _out.data() + used;
        _limit = _out.data() + _out.size() - MAX_VALUE_BYTES;
    }

  public:
    explicit StateWriter(Vec<uint8_t>& out)
        : _out(out), _cursor(out.data() + out.size()), _limit(_cursor) {}

    StateWriter(const StateWriter&) = delete;
    StateWriter& operator=(const StateWriter&) = delete;

    ~StateWriter() {
        _out.resize(uint32_t(_cursor - _out.data()));
    }

    GEKKO_FORCE_INLINE void Write(uint64_t value) {
        if (_cursor >= _limit) {
            Grow();
        }
        while (value >= 0x80) {
            *_cursor++ = uint8_t(value) | 0x80;
            value >>= 7;
        }
        *_cursor++ = uint8_t(value);
    }

    GEKKO_FORCE_INLINE void WriteSigned(int64_t value) {
        Write((uint64_t(value) << 1) ^ uint64_t(value >> 63));
    }

    void WriteBytes(const Vec<uint8_t>& bytes) {
        if (_cursor + bytes.size() > _limit) {
            Grow(bytes.size());
        }
        if (bytes.size() != 0) {
            std::memcpy(_cursor, bytes.data(), bytes.size());
        }
        _cursor += bytes.size();
    }
};

// Reads what StateWriter wrote. Running past the end or reading a malformed value sets failed.
class StateReader {
    const uint8_t* _data;
    size_t _size;
    size_t _offset = 0;
    bool _failed = false;

    GEKKO_NO_INLINE uint64_t Fail() {
        _failed = true;
        return 0;
    }

  public:
    StateReader(const uint8_t* data, size_t size) : _data(data), _size(size) {}

    GEKKO_FORCE_INLINE uint64_t Read() {
        uint64_t value = 0;
        for (uint32_t shift = 0; shift < 64; shift += 7) {
            if (_offset >= _size) {
                return Fail();
            }
            const uint8_t byte = _data[_offset++];
            value |= uint64_t(byte & 0x7f) << shift;
            if (!(byte & 0x80)) {
                return value;
            }
        }
        return Fail();
    }

    GEKKO_FORCE_INLINE int64_t ReadSigned() {
        uint64_t value = Read();
        return int64_t(value >> 1) ^ -int64_t(value & 1);
    }

    // Reads a count and fails when it is above limit, so corrupt data cannot allocate without
    // bound.
    GEKKO_FORCE_INLINE uint32_t ReadCount(uint32_t limit) {
        uint64_t count = Read();
        if (count > limit) {
            _failed = true;
            return 0;
        }
        return uint32_t(count);
    }

    bool Failed() const {
        return _failed;
    }

    bool AtEnd() const {
        return _offset == _size;
    }
};

template <typename T> void save_vec(Vec<T>& vec, MemStream& stream) {
    static_assert(std::has_unique_object_representations_v<T>,
                  "saved types must not contain padding, or identical worlds save different bytes");
    stream.write_chunk(&vec._size, sizeof(uint32_t));
    stream.write_chunk(vec._data, vec._size * sizeof(T));
}

template <typename T> void load_vec(Vec<T>& vec, MemStream& stream) {
    uint32_t out_size = 0;
    // load _size
    auto data = stream.read_chunk(out_size);
    std::memcpy(&vec._size, data, out_size);
    // load _data and _capacity
    data = stream.read_chunk(out_size);
    vec.ensure_capacity(out_size / sizeof(T));
    std::memcpy(vec._data, data, out_size);
}
} // namespace GekkoDS
