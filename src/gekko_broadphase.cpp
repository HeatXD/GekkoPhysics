#include "gekko_world_internal.h"

#include <algorithm>
#include <bit>

namespace GekkoPhysics {
namespace {
const int MIN_CELL_SHIFT = 8;
const int32_t MAX_CELL_SPAN = 4;

// Only spreads cells over buckets, so xxHash is overkill here and measurably slower.
uint32_t CellHash(int32_t x, int32_t y, int32_t z) {
    uint64_t hash = (uint64_t(uint32_t(x)) | uint64_t(uint32_t(y)) << 32) * 0x9e3779b97f4a7c15ull;
    hash ^= uint64_t(uint32_t(z)) * 0xc2b2ae3d27d4eb4full;
    hash ^= hash >> 29;
    return uint32_t((hash * 0xbf58476d1ce4e5b9ull) >> 32);
}

bool Touching(const AABB& a, const AABB& b) {
    return (a.min.x <= b.max.x) & (b.min.x <= a.max.x) & (a.min.y <= b.max.y) &
           (b.min.y <= a.max.y) & (a.min.z <= b.max.z) & (b.min.z <= a.max.z);
}

int32_t Cell(Unit value, int shift) {
    return int32_t(value.raw_value() >> shift);
}
} // namespace

void World::BuildProxies() {
    _proxies.clear();
    _shape_slots.clear();
    const uint32_t group_count = _groups.active_size();
    const ShapeGroup* groups = _groups.begin();
    for (uint32_t i = 0; i < group_count; i++) {
        const ShapeGroup& group = groups[i];
        if (!group.enabled || group.first_shape == INVALID_ID) {
            continue;
        }
        const uint32_t body_index = _bodies.dense_index(group.body);
        const Body& body = _bodies.begin()[body_index];
        Proxy proxy;
        proxy.body = group.body;
        proxy.group = _groups.entity_id(i);
        proxy.layer = group.layer;
        proxy.mask = group.mask;
        proxy.first_shape = _shape_slots.size();
        proxy.body_index = body_index;
        proxy.body_type = body.type;
        proxy.is_awake = body.IsAwakeDynamic() || body.type == BodyType::Kinematic;
        proxy.is_trigger = group.is_trigger;
        for (ShapeId id = group.first_shape; id != INVALID_ID; id = _shapes.get(id).next_shape) {
            _shape_slots.push_back(_shapes.dense_index(id));
            proxy.shape_count++;
        }
        _proxies.push_back(proxy);
    }

    const uint32_t slot_count = _shape_slots.size();
    _world_shapes.resize(slot_count);
    _shape_bounds.resize(slot_count);
    _shape_proxies.resize(slot_count);
    const Body* bodies = _bodies.begin();
    const Shape* shapes = _shapes.begin();
    const uint32_t chunks = TaskCount();
    Parallel(chunks, [&](uint32_t chunk) {
        const uint32_t end = ChunkStart(_proxies.size(), chunks, chunk + 1);
        for (uint32_t p = ChunkStart(_proxies.size(), chunks, chunk); p < end; p++) {
            Proxy& proxy = _proxies[p];
            const Body& body = bodies[proxy.body_index];
            for (uint32_t slot = proxy.first_shape; slot < proxy.first_shape + proxy.shape_count;
                 slot++) {
                const uint32_t index = _shape_slots[slot];
                WorldShape& world = _world_shapes[slot];
                world = MakeWorldShape(shapes[index], body);
                world.id = _shapes.entity_id(index);
                _shape_bounds[slot] = ComputeAABB(world);
                _shape_proxies[slot] = p;
                proxy.bounds = slot == proxy.first_shape
                                   ? _shape_bounds[slot]
                                   : Algo::UnionAABB(proxy.bounds, _shape_bounds[slot]);
            }
        }
    });
}

void World::SortSweepOrder() {
    const uint32_t count = _proxies.size();
    auto before = [this](uint32_t a, uint32_t b) {
        Unit min_a = _proxies[a].bounds.min.x;
        Unit min_b = _proxies[b].bounds.min.x;
        return min_a < min_b || (min_a == min_b && a < b);
    };

    if (_sweep_order.size() != count) {
        _sweep_order.clear();
        for (uint32_t i = 0; i < count; i++) {
            _sweep_order.push_back(i);
        }
        std::sort(_sweep_order.begin(), _sweep_order.end(), before);
        return;
    }

    for (uint32_t i = 1; i < count; i++) {
        uint32_t index = _sweep_order[i];
        uint32_t j = i;
        while (j > 0 && before(index, _sweep_order[j - 1])) {
            _sweep_order[j] = _sweep_order[j - 1];
            j--;
        }
        _sweep_order[j] = index;
    }
}

void World::FindPairs() {
    const int shift = CellShift();
    FillGrid(shift);
    SortSweepOrder();
    const uint32_t chunks = TaskCount();
    _pair_batches.resize(chunks);
    const uint32_t bucket_count = _bucket_starts.size() - 1;
    const uint32_t large_count = _large_proxies.size();
    Parallel(chunks, [&](uint32_t chunk) {
        PairBatch& batch = _pair_batches[chunk];
        batch.pairs.clear();
        FindGridPairs(shift,
                      ChunkStart(bucket_count, chunks, chunk),
                      ChunkStart(bucket_count, chunks, chunk + 1),
                      batch);
        FindLargePairs(shift,
                       ChunkStart(large_count, chunks, chunk),
                       ChunkStart(large_count, chunks, chunk + 1),
                       batch);
        std::sort(batch.pairs.begin(), batch.pairs.end(), [](const Pair& x, const Pair& y) {
            return x.key < y.key;
        });
    });
    SortPairs();
}

void World::SortPairs() {
    _pairs.clear();
    _pair_runs.clear();
    for (const PairBatch& batch : _pair_batches) {
        _pair_runs.push_back(_pairs.size());
        _pairs.insert(_pairs.end(), batch.pairs.begin(), batch.pairs.end());
    }
    _pair_runs.push_back(_pairs.size());
    _merged_pairs.resize(_pairs.size());
    while (_pair_runs.size() > 2) {
        const uint32_t run_count = _pair_runs.size() - 1;
        Parallel((run_count + 1) / 2, [&](uint32_t merge) {
            const uint32_t first = _pair_runs[2 * merge];
            const uint32_t middle = _pair_runs[std::min(2 * merge + 1, run_count)];
            const uint32_t end = _pair_runs[std::min(2 * merge + 2, run_count)];
            std::merge(_pairs.begin() + first,
                       _pairs.begin() + middle,
                       _pairs.begin() + middle,
                       _pairs.begin() + end,
                       _merged_pairs.begin() + first,
                       [](const Pair& x, const Pair& y) { return x.key < y.key; });
        });
        for (uint32_t run = 1; 2 * run < run_count; run++) {
            _pair_runs[run] = _pair_runs[2 * run];
        }
        _pair_runs[(run_count + 1) / 2] = _pair_runs[run_count];
        _pair_runs.resize((run_count + 1) / 2 + 1);
        std::swap(_pairs, _merged_pairs);
    }
}

int World::CellShift() {
    _proxy_sizes.clear();
    for (const Proxy& proxy : _proxies) {
        const Vec3 size = proxy.bounds.max - proxy.bounds.min;
        int64_t largest = std::max(size.x.raw_value(), size.y.raw_value());
        if (!IsPlanar()) {
            largest = std::max(largest, size.z.raw_value());
        }
        _proxy_sizes.push_back(largest);
    }
    if (_proxy_sizes.empty()) {
        return MIN_CELL_SHIFT;
    }
    int64_t* middle = _proxy_sizes.begin() + _proxy_sizes.size() / 2;
    std::nth_element(_proxy_sizes.begin(), middle, _proxy_sizes.end());
    return std::max(MIN_CELL_SHIFT, int(std::bit_width(uint64_t(*middle))));
}

void World::FillGrid(int shift) {
    _grid_entries.clear();
    _large_proxies.clear();
    const bool planar = IsPlanar();
    for (uint32_t i = 0; i < _proxies.size(); i++) {
        Proxy& proxy = _proxies[i];
        const AABB& bounds = proxy.bounds;
        const int32_t low_x = Cell(bounds.min.x, shift);
        const int32_t low_y = Cell(bounds.min.y, shift);
        const int32_t low_z = planar ? 0 : Cell(bounds.min.z, shift);
        const int32_t high_x = Cell(bounds.max.x, shift);
        const int32_t high_y = Cell(bounds.max.y, shift);
        const int32_t high_z = planar ? 0 : Cell(bounds.max.z, shift);
        proxy.is_large = high_x - low_x >= MAX_CELL_SPAN || high_y - low_y >= MAX_CELL_SPAN ||
                         high_z - low_z >= MAX_CELL_SPAN;
        if (proxy.is_large) {
            _large_proxies.push_back(i);
            continue;
        }
        for (int32_t z = low_z; z <= high_z; z++) {
            for (int32_t y = low_y; y <= high_y; y++) {
                for (int32_t x = low_x; x <= high_x; x++) {
                    _grid_entries.push_back(GridEntry{bounds, x, y, z, i});
                }
            }
        }
    }

    const uint32_t bucket_count = std::bit_ceil(std::max<uint32_t>(_grid_entries.size(), 1));
    const uint32_t mask = bucket_count - 1;
    _bucket_starts.assign(bucket_count + 1, 0);
    for (const GridEntry& entry : _grid_entries) {
        _bucket_starts[(CellHash(entry.x, entry.y, entry.z) & mask) + 1]++;
    }
    for (uint32_t bucket = 0; bucket < bucket_count; bucket++) {
        _bucket_starts[bucket + 1] += _bucket_starts[bucket];
    }
    _grid_cells.resize(_grid_entries.size());
    for (const GridEntry& entry : _grid_entries) {
        _grid_cells[_bucket_starts[CellHash(entry.x, entry.y, entry.z) & mask]++] = entry;
    }
    for (uint32_t bucket = bucket_count; bucket > 0; bucket--) {
        _bucket_starts[bucket] = _bucket_starts[bucket - 1];
    }
    _bucket_starts[0] = 0;
}

void World::FindGridPairs(int shift, uint32_t first_bucket, uint32_t end_bucket, PairBatch& batch) {
    const bool planar = IsPlanar();
    for (uint32_t bucket = first_bucket; bucket < end_bucket; bucket++) {
        const uint32_t end = _bucket_starts[bucket + 1];
        for (uint32_t i = _bucket_starts[bucket]; i < end; i++) {
            const GridEntry& first = _grid_cells[i];
            const AABB& a = first.bounds;
            for (uint32_t j = i + 1; j < end; j++) {
                const GridEntry& second = _grid_cells[j];
                const AABB& b = second.bounds;
                const bool same_cell =
                    (second.x == first.x) & (second.y == first.y) & (second.z == first.z);
                if (!(same_cell & Touching(a, b))) {
                    continue;
                }
                if (Cell(std::max(a.min.x, b.min.x), shift) != first.x ||
                    Cell(std::max(a.min.y, b.min.y), shift) != first.y ||
                    (!planar && Cell(std::max(a.min.z, b.min.z), shift) != first.z)) {
                    continue;
                }
                TestProxies(first.proxy, second.proxy, batch);
            }
        }
    }
}

void World::FindLargePairs(int shift, uint32_t first_large, uint32_t end_large, PairBatch& batch) {
    const int64_t reach = int64_t(MAX_CELL_SPAN) << shift;
    auto min_x = [this](uint32_t index) { return _proxies[index].bounds.min.x.raw_value(); };
    for (uint32_t index = first_large; index < end_large; index++) {
        const uint32_t large = _large_proxies[index];
        const AABB& bounds = _proxies[large].bounds;
        const int64_t low = min_x(large);
        const int64_t high = bounds.max.x.raw_value();
        const uint32_t* from = std::lower_bound(
            _sweep_order.begin(), _sweep_order.end(), low - reach, [&](uint32_t index, int64_t x) {
                return min_x(index) < x;
            });
        for (const uint32_t* it = from; it != _sweep_order.end() && min_x(*it) <= high; ++it) {
            const uint32_t other = *it;
            const Proxy& candidate = _proxies[other];
            if (candidate.is_large &&
                (min_x(other) < low || (min_x(other) == low && other <= large))) {
                continue;
            }
            if (Algo::OverlapAABB(bounds, candidate.bounds)) {
                TestProxies(large, other, batch);
            }
        }
    }
}

void World::TestProxies(uint32_t first, uint32_t second, PairBatch& batch) {
    const Proxy& a = _proxies[first];
    const Proxy& b = _proxies[second];
    const bool can_respond = a.body_type == BodyType::Dynamic || b.body_type == BodyType::Dynamic ||
                             a.is_trigger || b.is_trigger;
    const bool layers_match = (a.mask & b.layer) != 0 || (b.mask & a.layer) != 0;
    if (a.body != b.body && can_respond && layers_match) {
        FindShapePairs(first, second, batch);
    }
}

void World::FindShapePairs(uint32_t first, uint32_t second, PairBatch& batch) {
    const Proxy& a = _proxies[first];
    const Proxy& b = _proxies[second];
    if (a.shape_count == 1 && b.shape_count == 1) {
        AddPair(a.first_shape, b.first_shape, batch);
        return;
    }
    batch.candidates.clear();
    for (uint32_t k = b.first_shape; k < b.first_shape + b.shape_count; k++) {
        if (Algo::OverlapAABB(_shape_bounds[k], a.bounds)) {
            batch.candidates.push_back(k);
        }
    }
    for (uint32_t k = a.first_shape; k < a.first_shape + a.shape_count; k++) {
        if (!Algo::OverlapAABB(_shape_bounds[k], b.bounds)) {
            continue;
        }
        for (uint32_t other : batch.candidates) {
            if (Algo::OverlapAABB(_shape_bounds[k], _shape_bounds[other])) {
                AddPair(k, other, batch);
            }
        }
    }
}

void World::AddPair(uint32_t a, uint32_t b, PairBatch& batch) {
    const ShapeId shape_a = _world_shapes[a].id;
    const ShapeId shape_b = _world_shapes[b].id;
    batch.pairs.push_back(shape_a < shape_b ? Pair{PairKey(shape_a, shape_b), a, b}
                                            : Pair{PairKey(shape_a, shape_b), b, a});
}
} // namespace GekkoPhysics
