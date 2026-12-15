#include "doctest/doctest.h"
#include "gekko_ds.h"

#include <stdexcept>

using namespace GekkoDS;

TEST_SUITE("Vec") {
    TEST_CASE("push_back and size") {
        Vec<int> v;
        CHECK(v.size() == 0);
        CHECK(v.empty());

        v.push_back(10);
        CHECK(v.size() == 1);
        CHECK(!v.empty());
        CHECK(v[0] == 10);

        v.push_back(20);
        v.push_back(30);
        CHECK(v.size() == 3);
        CHECK(v[1] == 20);
        CHECK(v[2] == 30);
    }

    TEST_CASE("pop_back") {
        Vec<int> v;
        v.push_back(1);
        v.push_back(2);
        v.push_back(3);

        v.pop_back();
        CHECK(v.size() == 2);

        v.pop_back();
        v.pop_back();
        CHECK(v.size() == 0);

        v.pop_back();
        CHECK(v.size() == 0);
    }

    TEST_CASE("back") {
        Vec<int> v;
        v.push_back(5);
        CHECK(v.back() == 5);

        v.push_back(99);
        CHECK(v.back() == 99);
    }

    TEST_CASE("remove_at swaps with last") {
        Vec<int> v;
        v.push_back(10);
        v.push_back(20);
        v.push_back(30);

        v.remove_at(0);
        CHECK(v.size() == 2);
        CHECK(v[0] == 30);
        CHECK(v[1] == 20);
    }

    TEST_CASE("remove_at last element") {
        Vec<int> v;
        v.push_back(10);
        v.push_back(20);

        v.remove_at(1);
        CHECK(v.size() == 1);
        CHECK(v[0] == 10);
    }

    TEST_CASE("remove_at out of bounds is safe") {
        Vec<int> v;
        v.push_back(1);
        v.remove_at(5);
        CHECK(v.size() == 1);
    }

    TEST_CASE("remove_first") {
        Vec<int> v;
        v.push_back(1);
        v.push_back(2);
        v.push_back(3);

        v.remove_first(2);
        CHECK(v.size() == 2);
        CHECK(v.contains(1));
        CHECK(v.contains(3));
        CHECK(!v.contains(2));
    }

    TEST_CASE("remove_first nonexistent value is safe") {
        Vec<int> v;
        v.push_back(1);
        v.remove_first(99);
        CHECK(v.size() == 1);
    }

    TEST_CASE("contains") {
        Vec<int> v;
        CHECK(!v.contains(0));

        v.push_back(42);
        CHECK(v.contains(42));
        CHECK(!v.contains(43));
    }

    TEST_CASE("clear") {
        Vec<int> v;
        v.push_back(1);
        v.push_back(2);
        v.clear();
        CHECK(v.size() == 0);
        CHECK(v.empty());
    }

    TEST_CASE("push_back_range from another Vec") {
        Vec<int> a;
        a.push_back(1);
        a.push_back(2);

        Vec<int> b;
        b.push_back(3);
        b.push_back(4);

        a.push_back_range(b);
        CHECK(a.size() == 4);
        CHECK(a[0] == 1);
        CHECK(a[1] == 2);
        CHECK(a[2] == 3);
        CHECK(a[3] == 4);
    }

    TEST_CASE("push_back_range from raw pointer") {
        Vec<int> v;
        int data[] = {10, 20, 30};
        v.push_back_range(data, 3);
        CHECK(v.size() == 3);
        CHECK(v[0] == 10);
        CHECK(v[1] == 20);
        CHECK(v[2] == 30);
    }

    TEST_CASE("iterator") {
        Vec<int> v;
        v.push_back(1);
        v.push_back(2);
        v.push_back(3);

        int sum = 0;
        for (int val : v) {
            sum += val;
        }
        CHECK(sum == 6);
    }

    TEST_CASE("capacity grows") {
        Vec<int> v;
        for (int i = 0; i < 100; i++) {
            v.push_back(i);
        }
        CHECK(v.size() == 100);
        CHECK(v.capacity() >= 100);
        CHECK(v[0] == 0);
        CHECK(v[99] == 99);
    }

    TEST_CASE("push_back after clear reuses capacity") {
        Vec<int> v;
        for (int i = 0; i < 20; i++)
            v.push_back(i);
        uint32_t cap = v.capacity();
        v.clear();
        CHECK(v.capacity() == cap);

        for (int i = 100; i < 110; i++)
            v.push_back(i);
        CHECK(v.size() == 10);
        CHECK(v[0] == 100);
        CHECK(v[9] == 109);
    }
}

TEST_SUITE("MemStream") {
    TEST_CASE("write and read multiple chunks") {
        MemStream stream;
        int a = 111, b = 222;
        stream.write_chunk(&a, sizeof(a));
        stream.write_chunk(&b, sizeof(b));

        stream.rewind();

        uint32_t out_size = 0;
        auto data = stream.read_chunk(out_size);
        REQUIRE(data != nullptr);
        CHECK(out_size == sizeof(int));
        int ra;
        std::memcpy(&ra, data, sizeof(int));
        CHECK(ra == 111);

        data = stream.read_chunk(out_size);
        REQUIRE(data != nullptr);
        int rb;
        std::memcpy(&rb, data, sizeof(int));
        CHECK(rb == 222);
    }

    TEST_CASE("read past end returns nullptr") {
        MemStream stream;
        int val = 1;
        stream.write_chunk(&val, sizeof(val));
        stream.rewind();

        uint32_t out_size = 0;
        stream.read_chunk(out_size);
        auto data = stream.read_chunk(out_size);
        CHECK(data == nullptr);
    }

    TEST_CASE("rewind and tell") {
        MemStream stream;
        CHECK(stream.tell() == 0);

        int val = 42;
        stream.write_chunk(&val, sizeof(val));
        CHECK(stream.tell() > 0);

        stream.rewind();
        CHECK(stream.tell() == 0);
    }

    TEST_CASE("seek") {
        MemStream stream;
        int val = 42;
        stream.write_chunk(&val, sizeof(val));

        size_t after_write = stream.tell();
        stream.rewind();
        CHECK(stream.tell() == 0);

        stream.seek(after_write);
        CHECK(stream.tell() == after_write);
    }

    TEST_CASE("external buffer") {
        Vec<uint8_t> buffer;
        MemStream stream(&buffer);

        int val = 999;
        stream.write_chunk(&val, sizeof(val));
        CHECK(buffer.size() > 0);

        stream.rewind();
        uint32_t out_size = 0;
        auto data = stream.read_chunk(out_size);
        REQUIRE(data != nullptr);
        int result;
        std::memcpy(&result, data, sizeof(int));
        CHECK(result == 999);
    }

    TEST_CASE("read from empty stream returns nullptr") {
        MemStream stream;
        uint32_t out_size = 0;
        auto data = stream.read_chunk(out_size);
        CHECK(data == nullptr);
    }

    TEST_CASE("write zero-size chunk") {
        MemStream stream;
        int dummy = 0;
        stream.write_chunk(&dummy, 0);

        stream.rewind();
        uint32_t out_size = 99;
        auto data = stream.read_chunk(out_size);
        REQUIRE(data != nullptr);
        CHECK(out_size == 0);
    }

    TEST_CASE("seek beyond size clamps to end") {
        MemStream stream;
        int val = 1;
        stream.write_chunk(&val, sizeof(val));

        stream.seek(999999);
        CHECK(stream.tell() == stream.size());
    }
}

TEST_SUITE("SparseSet") {
    TEST_CASE("insert and get") {
        SparseSet<int16_t, int> set;
        auto id = set.insert(42);
        CHECK(id != SparseSet<int16_t, int>::INVALID_ID);
        CHECK(set.get(id) == 42);
        CHECK(set.size() == 1);
        CHECK(set.active_size() == 1);
    }

    TEST_CASE("multiple inserts get sequential ids") {
        SparseSet<int16_t, int> set;
        auto id0 = set.insert(10);
        auto id1 = set.insert(20);
        auto id2 = set.insert(30);
        CHECK(id0 == 0);
        CHECK(id1 == 1);
        CHECK(id2 == 2);
        CHECK(set.get(id0) == 10);
        CHECK(set.get(id1) == 20);
        CHECK(set.get(id2) == 30);
    }

    TEST_CASE("contains and is_valid") {
        SparseSet<int16_t, int> set;
        auto id = set.insert(1);
        CHECK(set.contains(id));
        CHECK(set.is_valid(id));
        CHECK(!set.contains(99));
        CHECK(!set.is_valid(-1));
    }

    TEST_CASE("remove") {
        SparseSet<int16_t, int> set;
        auto id0 = set.insert(10);
        auto id1 = set.insert(20);

        set.remove(id0);
        CHECK(!set.contains(id0));
        CHECK(set.contains(id1));
        CHECK(set.size() == 1);
        CHECK(set.get(id1) == 20);
    }

    TEST_CASE("remove invalid id is safe") {
        SparseSet<int16_t, int> set;
        set.remove(-1);
        set.remove(0);
        CHECK(set.size() == 0);
    }

    TEST_CASE("enable and disable") {
        SparseSet<int16_t, int> set;
        auto id = set.insert(42);
        CHECK(set.is_enabled(id));
        CHECK(set.active_size() == 1);
        CHECK(set.disabled_size() == 0);

        set.disable(id);
        CHECK(!set.is_enabled(id));
        CHECK(set.is_valid(id));
        CHECK(set.active_size() == 0);
        CHECK(set.disabled_size() == 1);

        set.enable(id);
        CHECK(set.is_enabled(id));
        CHECK(set.active_size() == 1);
    }

    TEST_CASE("iterators only cover active elements") {
        SparseSet<int16_t, int> set;
        set.insert(10);
        auto id1 = set.insert(20);
        set.insert(30);

        set.disable(id1);

        int sum = 0;
        for (auto it = set.begin(); it != set.end(); ++it) {
            sum += *it;
        }
        CHECK(set.active_size() == 2);
        CHECK(sum == 40);
    }

    TEST_CASE("clear") {
        SparseSet<int16_t, int> set;
        set.insert(1);
        set.insert(2);
        set.insert(3);

        set.clear();
        CHECK(set.size() == 0);
        CHECK(set.active_size() == 0);
    }

    TEST_CASE("get invalid id throws") {
        SparseSet<int16_t, int> set;
        CHECK_THROWS_AS(set.get(0), std::out_of_range);
        CHECK_THROWS_AS(set.get(-1), std::out_of_range);
    }

    TEST_CASE("save and load roundtrip") {
        SparseSet<int16_t, int> original;
        auto id0 = original.insert(100);
        auto id1 = original.insert(200);
        auto id2 = original.insert(300);
        original.disable(id1);

        MemStream stream;
        original.save(stream);
        stream.rewind();

        SparseSet<int16_t, int> loaded;
        loaded.load(stream);

        CHECK(loaded.size() == 3);
        CHECK(loaded.active_size() == 2);
        CHECK(loaded.get(id0) == 100);
        CHECK(loaded.get(id1) == 200);
        CHECK(loaded.get(id2) == 300);
        CHECK(loaded.is_enabled(id0));
        CHECK(!loaded.is_enabled(id1));
        CHECK(loaded.is_enabled(id2));
    }

    TEST_CASE("remove a disabled entity") {
        SparseSet<int16_t, int> set;
        auto id0 = set.insert(10);
        auto id1 = set.insert(20);
        auto id2 = set.insert(30);

        set.disable(id1);
        CHECK(set.active_size() == 2);
        CHECK(set.disabled_size() == 1);

        set.remove(id1);
        CHECK(set.size() == 2);
        CHECK(set.active_size() == 2);
        CHECK(set.disabled_size() == 0);
        CHECK(!set.contains(id1));
        CHECK(set.contains(id0));
        CHECK(set.contains(id2));
    }

    TEST_CASE("disable already disabled is a no-op") {
        SparseSet<int16_t, int> set;
        auto id = set.insert(42);
        set.disable(id);
        CHECK(set.active_size() == 0);

        set.disable(id);
        CHECK(set.active_size() == 0);
        CHECK(set.disabled_size() == 1);
        CHECK(set.is_valid(id));
    }

    TEST_CASE("enable already enabled is a no-op") {
        SparseSet<int16_t, int> set;
        auto id = set.insert(42);
        CHECK(set.active_size() == 1);

        set.enable(id);
        CHECK(set.active_size() == 1);
        CHECK(set.disabled_size() == 0);
    }

    TEST_CASE("interleaved insert remove enable disable") {
        SparseSet<int16_t, int> set;
        auto a = set.insert(1);
        auto b = set.insert(2);
        auto c = set.insert(3);
        auto d = set.insert(4);

        set.disable(b);
        set.disable(d);
        CHECK(set.active_size() == 2);
        CHECK(set.disabled_size() == 2);

        set.remove(a);
        CHECK(set.active_size() == 1);
        CHECK(set.size() == 3);

        set.enable(b);
        CHECK(set.active_size() == 2);

        auto e = set.insert(5);
        CHECK(e == a);
        CHECK(set.get(e) == 5);
        CHECK(set.active_size() == 3);
        CHECK(set.size() == 4);

        CHECK(set.get(b) == 2);
        CHECK(set.get(c) == 3);
        CHECK(set.get(d) == 4);
        CHECK(set.get(e) == 5);
    }

    TEST_CASE("multiple removes then inserts reuse ids") {
        SparseSet<int16_t, int> set;
        auto id0 = set.insert(10);
        auto id1 = set.insert(20);
        auto id2 = set.insert(30);

        set.remove(id0);
        set.remove(id2);
        CHECK(set.size() == 1);

        auto new1 = set.insert(40);
        CHECK(new1 == id2);
        auto new2 = set.insert(50);
        CHECK(new2 == id0);

        CHECK(set.get(new1) == 40);
        CHECK(set.get(new2) == 50);
        CHECK(set.get(id1) == 20);
    }

    TEST_CASE("remove all then reinsert") {
        SparseSet<int16_t, int> set;
        auto a = set.insert(1);
        auto b = set.insert(2);
        auto c = set.insert(3);

        set.remove(a);
        set.remove(b);
        set.remove(c);
        CHECK(set.size() == 0);
        CHECK(set.active_size() == 0);

        auto d = set.insert(99);
        CHECK(set.size() == 1);
        CHECK(set.active_size() == 1);
        CHECK(set.get(d) == 99);
    }
}
