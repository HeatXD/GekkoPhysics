#pragma once

#include "gekko_stream.h"
#include "gekko_vec.h"

#include <algorithm>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <type_traits>
#include <utility>

namespace GekkoDS {
// SparseSet manages a collection of entities and their associated data.
// It uses a signed integer type for IDs, with -1 representing an invalid ID.
// Active entities are stored contiguously at the beginning of the dense vector.
// Removed IDs are stored in free_ids for reuse.
template <typename Q, typename T> class SparseSet {
    static_assert(std::is_integral_v<Q>, "DS::SparseSet<Q, T> requires Q to be an integral type");
    static_assert(std::is_signed_v<Q>,
                  "DS::SparseSet<Q, T> requires Q to be signed because -1 is used as INVALID_ID");
    static_assert(std::is_trivially_copyable_v<T>,
                  "DS::SparseSet<Q, T> requires T to be trivially copyable");

    Vec<T> _dense; // Stores the actual data.

    Vec<Q> _sparse;   // Maps entity ID to its index in the dense vector.
    Vec<Q> _entities; // Maps dense index back to its entity ID.
    Vec<Q> _free_ids; // List of IDs available for reuse.

    Q _next_id = 0;      // Next new ID to assign.
    Q _active_count = 0; // Number of active (enabled) entities.

    // Swap the entries at two indices in the _dense vector (and update the mapping).
    void swap_dense(Q index1, Q index2) {
        std::swap(_dense[index1], _dense[index2]);
        std::swap(_entities[index1], _entities[index2]);
        _sparse[_entities[index1]] = index1;
        _sparse[_entities[index2]] = index2;
    }

  public:
    static constexpr Q INVALID_ID = -1;

    // Checks if the given id is valid (allocated and not removed).
    bool is_valid(Q id) const {
        if (id < 0)
            return false;
        uint32_t index = static_cast<uint32_t>(id);
        return index < _sparse.size() && _sparse[index] != INVALID_ID;
    }

    bool is_enabled(Q id) const {
        return is_valid(id) && (_sparse[id] < _active_count);
    }

    // Returns true if the set contains the given entity (i.e. if it is valid).
    bool contains(Q id) const {
        return is_valid(id);
    }

    // Inserts a new element; new elements start as active.
    Q insert(const T& value) {
        Q id;
        if (!_free_ids.empty()) {
            id = _free_ids.back();
            _free_ids.pop_back();
        } else {
            id = _next_id;
            if (_next_id == std::numeric_limits<Q>::max()) {
                return INVALID_ID; // No more IDs available.
            }
            _next_id++;
        }

        // Ensure the sparse vector is large enough.
        while (static_cast<uint32_t>(id) >= _sparse.size()) {
            _sparse.push_back(INVALID_ID);
        }

        // Map the new entity to its dense index.
        _sparse[id] = _dense.size();
        _dense.push_back(value);
        _entities.push_back(id);

        // Swap the new element into the active region.
        if (_sparse[id] != _active_count) {
            swap_dense(_sparse[id], _active_count);
        }
        _active_count++;
        return id;
    }

    // Removes an entity from the set.
    void remove(Q id) {
        if (!is_valid(id)) {
            return;
        }

        // If active, move to the disabled region first to keep the partition intact.
        if (is_enabled(id)) {
            Q index = _sparse[id];
            Q last_active = _active_count - 1;
            if (index != last_active) {
                swap_dense(index, last_active);
            }
            _active_count--;
        }

        // Now the element is in the disabled region. Swap with last and pop.
        Q index = _sparse[id];
        Q last_index = _dense.size() - 1;

        if (index != last_index) {
            swap_dense(index, last_index);
        }

        _dense.pop_back();
        _entities.pop_back();

        _sparse[id] = INVALID_ID;

        _free_ids.push_back(id);
    }

    // Disables an active entity
    void disable(Q id) {
        if (is_valid(id) && is_enabled(id)) {
            Q index = _sparse[id];
            Q last_active = _active_count - 1;
            swap_dense(index, last_active);
            _active_count--;
        }
    }

    // Enables a disabled entity
    void enable(Q id) {
        if (is_valid(id) && !is_enabled(id)) {
            Q index = _sparse[id];
            swap_dense(index, _active_count);
            _active_count++;
        }
    }

    // Retrieves an entity by its ID.
    T& get(Q id) {
        if (!is_valid(id)) {
            throw std::out_of_range("Invalid ID");
        }
        return _dense[_sparse[id]];
    }

    const T& get(Q id) const {
        if (!is_valid(id)) {
            throw std::out_of_range("Invalid ID");
        }
        return _dense[_sparse[id]];
    }

    // Clears all entities.
    void clear() {
        _dense.clear();
        _entities.clear();
        _sparse.clear();
        _free_ids.clear();
        _next_id = 0;
        _active_count = 0;
    }

    void save(MemStream& stream) {
        stream.write_chunk(&_active_count, sizeof(Q));
        stream.write_chunk(&_next_id, sizeof(Q));
        save_vec(_free_ids, stream);
        save_vec(_sparse, stream);
        save_vec(_entities, stream);
        save_vec(_dense, stream);
    }

    void load(MemStream& stream) {
        uint32_t out_size = 0;
        // load _active_count
        auto data = stream.read_chunk(out_size);
        std::memcpy(&_active_count, data, out_size);
        // load _next_id
        data = stream.read_chunk(out_size);
        std::memcpy(&_next_id, data, out_size);
        // load the vecs
        load_vec(_free_ids, stream);
        load_vec(_sparse, stream);
        load_vec(_entities, stream);
        load_vec(_dense, stream);
    }

    void write_header(StateWriter& writer) const {
        writer.Write(uint64_t(_next_id));
        writer.Write(uint64_t(_active_count));
        writer.Write(_free_ids.size());
        for (Q id : _free_ids) {
            writer.Write(uint64_t(id));
        }
        writer.Write(_dense.size());
    }

    template <typename Encode>
    GEKKO_FORCE_INLINE void
    write_entries(StateWriter& writer, Encode encode, uint32_t first, uint32_t end) const {
        for (uint32_t i = first; i < end; i++) {
            writer.Write(uint64_t(_entities[i]));
            encode(writer, _dense[i]);
        }
    }

    template <typename Encode>
    GEKKO_FORCE_INLINE void write(StateWriter& writer, Encode encode) const {
        write_header(writer);
        write_entries(writer, encode, 0, _dense.size());
    }

    template <typename Decode> bool read(StateReader& reader, Decode decode) {
        clear();
        const uint32_t limit = uint32_t(std::numeric_limits<Q>::max());
        _next_id = Q(reader.ReadCount(limit));
        const uint32_t active = reader.ReadCount(limit);
        const uint32_t free_count = reader.ReadCount(uint32_t(_next_id));
        for (uint32_t i = 0; i < free_count && !reader.Failed(); i++) {
            _free_ids.push_back(Q(reader.ReadCount(uint32_t(_next_id) - 1)));
        }
        const uint32_t count = reader.ReadCount(uint32_t(_next_id));
        if (reader.Failed() || active > count) {
            return false;
        }
        _sparse.resize(uint32_t(_next_id));
        std::fill(_sparse.begin(), _sparse.end(), INVALID_ID);
        _entities.resize(count);
        _dense.resize(count);
        for (uint32_t i = 0; i < count; i++) {
            const uint64_t id = reader.Read();
            T& value = _dense[i];
            value = T{};
            decode(reader, value);
            if (reader.Failed() || id >= uint64_t(_next_id) || _sparse[Q(id)] != INVALID_ID) {
                return false;
            }
            _sparse[Q(id)] = Q(i);
            _entities[i] = Q(id);
        }
        for (Q id : _free_ids) {
            if (_sparse[id] != INVALID_ID) {
                return false;
            }
        }
        _active_count = Q(active);
        return true;
    }

    void print_kv() const {
        for (uint32_t i = 0; i < size(); ++i) {
            Q id = _entities[i];
            const T& value = _dense[i];
            std::cout << "ID: " << id << ", Value: " << value << "\n";
        }
    }

    // Returns the total number of entities (active(enabled) + active(disabled)).
    uint32_t size() const {
        return static_cast<Q>(_dense.size());
    }

    // Returns the number of active (enabled) entities.
    uint32_t active_size() const {
        return _active_count;
    }

    // Returns the number of active (disabled) entities.
    uint32_t disabled_size() const {
        return static_cast<Q>(_dense.size()) - _active_count;
    }

    // Iterators over active entities.
    T* begin() {
        return _dense.begin();
    }
    T* end() {
        return _dense.begin() + _active_count;
    }

    const T* begin() const {
        return _dense.begin();
    }
    const T* end() const {
        return _dense.begin() + _active_count;
    }

    const T* end_set() const {
        return _dense.begin() + size();
    }

    // Returns the dense index of a valid id.
    uint32_t dense_index(Q id) const {
        return uint32_t(_sparse[id]);
    }

    // Returns the entity ID for a given dense index.
    Q entity_id(uint32_t dense_index) const {
        return _entities[dense_index];
    }
};
} // namespace GekkoDS
