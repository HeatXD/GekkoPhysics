#include "gekko_algo.h"

namespace GekkoPhysics {
namespace {
struct ApproachedRay {
    Vec3 origin;
    Vec3 direction;
    Unit start{0};
};

RayCastResult StartInside(const Vec3& from, const Vec3& delta, Unit distance) {
    RayCastResult result;
    result.hit = true;
    result.point = from;
    if (distance > Unit{0}) {
        result.normal = Vec3() - delta / distance;
    }
    return result;
}

bool Approach(const Vec3& from,
              const Vec3& delta,
              Unit distance,
              const Vec3& center,
              Unit reach,
              ApproachedRay& ray) {
    if (distance == Unit{0}) {
        return false;
    }
    Vec3 offset = from - center;
    Vec3 perpendicular = offset.Cross(delta) / distance;
    Unit squared = reach * reach - perpendicular.Dot(perpendicular);
    if (squared < Unit{0}) {
        return false;
    }
    Unit closest = (Unit{0} - offset.Dot(delta)) / distance;
    Unit half = sqrt(squared);
    if (closest + half < Unit{0} || closest - half > distance) {
        return false;
    }
    Unit start = (closest - half - Unit{1}) / distance - Unit::from_raw_value(1);
    ray.start = start < Unit{0} ? Unit{0} : start;
    ray.origin = from + delta * ray.start;
    ray.direction = delta / distance;
    return true;
}

bool EnterSphere(
    const Vec3& origin, const Vec3& direction, const Vec3& center, Unit radius, Unit& t) {
    Vec3 offset = origin - center;
    Unit along = offset.Dot(direction);
    Unit outside = offset.Dot(offset) - radius * radius;
    if (outside > Unit{0} && along > Unit{0}) {
        return false;
    }
    Unit squared = along * along - outside;
    if (squared < Unit{0}) {
        return false;
    }
    t = Unit{0} - along - sqrt(squared);
    if (t < Unit{0}) {
        t = Unit{0};
    }
    return true;
}

RayCastResult Finish(const ApproachedRay& ray, Unit distance, Unit t, const Vec3& normal) {
    RayCastResult result;
    Unit fraction = ray.start + t / distance;
    if (fraction > Unit{1}) {
        return result;
    }
    result.hit = true;
    result.fraction = fraction;
    result.point = ray.origin + ray.direction * t;
    result.normal = normal;
    return result;
}
} // namespace

RayCastResult Algo::RayCastSphere(const Vec3& from, const Vec3& to, const Sphere& sphere) {
    Vec3 delta = to - from;
    Unit distance = length(delta);
    Vec3 offset = from - sphere.center;
    if (offset.Dot(offset) <= sphere.radius * sphere.radius) {
        return StartInside(from, delta, distance);
    }
    ApproachedRay ray;
    Unit t;
    if (!Approach(from, delta, distance, sphere.center, sphere.radius, ray) ||
        !EnterSphere(ray.origin, ray.direction, sphere.center, sphere.radius, t)) {
        return RayCastResult();
    }
    Vec3 point = ray.origin + ray.direction * t;
    return Finish(ray, distance, t, normalize(point - sphere.center));
}

RayCastResult Algo::RayCastOBB(const Vec3& from, const Vec3& to, const OBB& obb) {
    Vec3 delta = to - from;
    Unit distance = length(delta);
    const Vec3* axes = obb.rotation.cols;
    const Unit extents[3] = {obb.half_extents.x, obb.half_extents.y, obb.half_extents.z};

    Vec3 offset = from - obb.center;
    bool inside = true;
    for (int i = 0; i < 3; i++) {
        inside = inside && GekkoMath::abs(offset.Dot(axes[i])) <= extents[i];
    }
    if (inside) {
        return StartInside(from, delta, distance);
    }

    ApproachedRay ray;
    if (!Approach(from, delta, distance, obb.center, length(obb.half_extents), ray)) {
        return RayCastResult();
    }
    Vec3 origin = ray.origin - obb.center;
    int entry_axis = -1;
    Unit entry_speed{0};
    Unit enter{0};
    Unit exit{1 << 30};
    for (int i = 0; i < 3; i++) {
        Unit position = origin.Dot(axes[i]);
        Unit speed = ray.direction.Dot(axes[i]);
        if (speed == Unit{0}) {
            if (GekkoMath::abs(position) > extents[i]) {
                return RayCastResult();
            }
            continue;
        }
        Unit low = (Unit{0} - extents[i] - position) / speed;
        Unit high = (extents[i] - position) / speed;
        Unit near = speed > Unit{0} ? low : high;
        Unit far = speed > Unit{0} ? high : low;
        if (entry_axis < 0 || near > enter) {
            enter = near;
            entry_axis = i;
            entry_speed = speed;
        }
        if (far < exit) {
            exit = far;
        }
    }
    if (enter < Unit{0}) {
        enter = Unit{0};
    }
    if (entry_axis < 0 || enter > exit) {
        return RayCastResult();
    }
    Vec3 normal = entry_speed > Unit{0} ? Vec3() - axes[entry_axis] : axes[entry_axis];
    return Finish(ray, distance, enter, normal);
}

RayCastResult Algo::RayCastCapsule(const Vec3& from, const Vec3& to, const Capsule& capsule) {
    Vec3 delta = to - from;
    Unit distance = length(delta);
    const Unit radius = capsule.radius;
    Vec3 offset = from - ClosestPointOnSegment(from, capsule.start, capsule.end);
    if (offset.Dot(offset) <= radius * radius) {
        return StartInside(from, delta, distance);
    }

    Vec3 axis = capsule.end - capsule.start;
    Unit height = length(axis);
    Vec3 center = Half(capsule.start + capsule.end);
    ApproachedRay ray;
    if (!Approach(from, delta, distance, center, Half(height) + radius, ray)) {
        return RayCastResult();
    }

    bool found = false;
    Unit best{0};
    Vec3 normal;
    if (height > Unit{0}) {
        Vec3 up = axis / height;
        Vec3 origin = ray.origin - capsule.start;
        Unit up_speed = up.Dot(ray.direction);
        Unit up_origin = up.Dot(origin);
        Unit a = Unit{1} - up_speed * up_speed;
        Unit b = ray.direction.Dot(origin) - up_origin * up_speed;
        Unit c = origin.Dot(origin) - up_origin * up_origin - radius * radius;
        Unit squared = b * b - a * c;
        if (a > Unit{0} && squared >= Unit{0}) {
            Unit t = (Unit{0} - b - sqrt(squared)) / a;
            Unit along = up_origin + up_speed * t;
            if (t >= Unit{0} && along >= Unit{0} && along <= height) {
                found = true;
                best = t;
                normal = normalize(origin + ray.direction * t - up * along);
            }
        }
    }
    for (const Vec3& cap : {capsule.start, capsule.end}) {
        Unit t;
        if (EnterSphere(ray.origin, ray.direction, cap, radius, t) && (!found || t < best)) {
            found = true;
            best = t;
            normal = normalize(ray.origin + ray.direction * t - cap);
        }
    }
    if (!found) {
        return RayCastResult();
    }
    return Finish(ray, distance, best, normal);
}

bool Algo::SweepAABB(
    const AABB& moving, const Vec3& delta, const AABB& target, Unit& enter, Unit& exit) {
    enter = Unit{0};
    exit = Unit{1};
    auto axis =
        [&](Unit moving_min, Unit moving_max, Unit target_min, Unit target_max, Unit speed) {
            if (speed == Unit{0}) {
                return moving_max >= target_min && moving_min <= target_max;
            }
            Unit low = (target_min - moving_max) / speed;
            Unit high = (target_max - moving_min) / speed;
            Unit near = speed > Unit{0} ? low : high;
            Unit far = speed > Unit{0} ? high : low;
            if (near > enter) {
                enter = near;
            }
            if (far < exit) {
                exit = far;
            }
            return enter <= exit;
        };
    return axis(moving.min.x, moving.max.x, target.min.x, target.max.x, delta.x) &&
           axis(moving.min.y, moving.max.y, target.min.y, target.max.y, delta.y) &&
           axis(moving.min.z, moving.max.z, target.min.z, target.max.z, delta.z);
}
} // namespace GekkoPhysics
