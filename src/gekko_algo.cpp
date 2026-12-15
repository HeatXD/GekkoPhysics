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

Vec3 Algo::ClosestPointOnSegment(const Vec3& point, const Vec3& seg_start, const Vec3& seg_end) {
    Vec3 segment_dir = seg_end - seg_start;
    Unit segment_len_sq = segment_dir.Dot(segment_dir);
    if (segment_len_sq == Unit{0})
        return seg_start;

    Unit t = (point - seg_start).Dot(segment_dir) / segment_len_sq;
    t = clamp(t, Unit{0}, Unit{1});
    return seg_start + segment_dir * t;
}

void Algo::ClosestPointsBetweenSegments(const Vec3& s1_start,
                                        const Vec3& s1_end,
                                        const Vec3& s2_start,
                                        const Vec3& s2_end,
                                        Vec3& out1,
                                        Vec3& out2) {
    Vec3 dir1 = s1_end - s1_start;
    Vec3 dir2 = s2_end - s2_start;
    Vec3 offset = s1_start - s2_start;

    Unit len_sq1 = dir1.Dot(dir1);
    Unit len_sq2 = dir2.Dot(dir2);
    Unit dot_dir2_offset = dir2.Dot(offset);

    if (len_sq1 == Unit{0} && len_sq2 == Unit{0}) {
        out1 = s1_start;
        out2 = s2_start;
        return;
    }

    Unit param1, param2;

    if (len_sq1 == Unit{0}) {
        param1 = Unit{0};
        param2 = clamp(dot_dir2_offset / len_sq2, Unit{0}, Unit{1});
    } else {
        Unit dot_dir1_offset = dir1.Dot(offset);
        if (len_sq2 == Unit{0}) {
            param2 = Unit{0};
            param1 = clamp(-dot_dir1_offset / len_sq1, Unit{0}, Unit{1});
        } else {
            Unit dot_dirs = dir1.Dot(dir2);
            Unit denom = len_sq1 * len_sq2 - dot_dirs * dot_dirs;

            if (denom != Unit{0}) {
                param1 = clamp((dot_dirs * dot_dir2_offset - dot_dir1_offset * len_sq2) / denom,
                               Unit{0},
                               Unit{1});
            } else {
                param1 = Unit{0};
            }

            param2 = (dot_dirs * param1 + dot_dir2_offset) / len_sq2;

            if (param2 < Unit{0}) {
                param2 = Unit{0};
                param1 = clamp(-dot_dir1_offset / len_sq1, Unit{0}, Unit{1});
            } else if (param2 > Unit{1}) {
                param2 = Unit{1};
                param1 = clamp((dot_dirs - dot_dir1_offset) / len_sq1, Unit{0}, Unit{1});
            }
        }
    }

    out1 = s1_start + dir1 * param1;
    out2 = s2_start + dir2 * param2;
}

Vec3 Algo::ClosestPointOnOBB(const Vec3& point, const OBB& obb) {
    Vec3 offset = point - obb.center;
    Vec3 result = obb.center;

    for (int i = 0; i < 3; i++) {
        Unit projection = offset.Dot(obb.rotation.cols[i]);
        Unit half_extent = (i == 0)   ? obb.half_extents.x
                           : (i == 1) ? obb.half_extents.y
                                      : obb.half_extents.z;
        projection = clamp(projection, Unit{0} - half_extent, half_extent);
        result += obb.rotation.cols[i] * projection;
    }

    return result;
}

CollisionResult Algo::CollideSpheres(const Sphere& a, const Sphere& b) {
    CollisionResult result;
    Vec3 between_centers = b.center - a.center;
    Unit distance = length(between_centers);
    Unit sum_radii = a.radius + b.radius;

    result.depth = sum_radii - distance;
    if (result.depth < Unit{0})
        return result;

    result.hit = true;
    if (distance == Unit{0}) {
        result.normal = Vec3(Unit{0}, Unit{1}, Unit{0});
        result.point = a.center;
    } else {
        result.normal = DivideByLength(between_centers, distance);
        // midpoint between the two surface points
        Vec3 surface_a = a.center + result.normal * a.radius;
        Vec3 surface_b = b.center - result.normal * b.radius;
        result.point = (surface_a + surface_b) / Unit{2};
    }
    return result;
}

CollisionResult Algo::CollideSphereCapsule(const Sphere& a, const Capsule& b) {
    Vec3 closest = ClosestPointOnSegment(a.center, b.start, b.end);
    Sphere capsule_sphere;
    capsule_sphere.center = closest;
    capsule_sphere.radius = b.radius;
    return CollideSpheres(a, capsule_sphere);
}

CollisionResult Algo::CollideCapsules(const Capsule& a, const Capsule& b) {
    Vec3 closest_a, closest_b;
    ClosestPointsBetweenSegments(a.start, a.end, b.start, b.end, closest_a, closest_b);
    Sphere sphere_a;
    sphere_a.center = closest_a;
    sphere_a.radius = a.radius;
    Sphere sphere_b;
    sphere_b.center = closest_b;
    sphere_b.radius = b.radius;
    return CollideSpheres(sphere_a, sphere_b);
}

CollisionResult Algo::CollideSphereOBB(const Sphere& a, const OBB& b) {
    CollisionResult result;
    Vec3 closest = ClosestPointOnOBB(a.center, b);
    Vec3 sphere_to_closest = closest - a.center;
    Unit distance_sq = sphere_to_closest.Dot(sphere_to_closest);
    Unit radius_sq = a.radius * a.radius;

    // check if sphere center is inside OBB
    Vec3 local_center = a.center - b.center;
    Unit local_x = GekkoMath::abs(local_center.Dot(b.rotation.cols[0]));
    Unit local_y = GekkoMath::abs(local_center.Dot(b.rotation.cols[1]));
    Unit local_z = GekkoMath::abs(local_center.Dot(b.rotation.cols[2]));
    bool inside = (local_x <= b.half_extents.x) && (local_y <= b.half_extents.y) &&
                  (local_z <= b.half_extents.z);

    if (inside) {
        result.hit = true;
        Unit penetration_x = b.half_extents.x - local_x;
        Unit penetration_y = b.half_extents.y - local_y;
        Unit penetration_z = b.half_extents.z - local_z;

        Unit min_penetration = penetration_x;
        int min_axis = 0;
        if (penetration_y < min_penetration) {
            min_penetration = penetration_y;
            min_axis = 1;
        }
        if (penetration_z < min_penetration) {
            min_penetration = penetration_z;
            min_axis = 2;
        }

        Unit axis_sign = local_center.Dot(b.rotation.cols[min_axis]) < Unit{0} ? Unit{-1} : Unit{1};
        result.normal = b.rotation.cols[min_axis] * (Unit{0} - axis_sign);
        result.depth = min_penetration + a.radius;
        // contact point on OBB surface along push-out direction
        result.point = a.center - result.normal * min_penetration;
        return result;
    }

    if (distance_sq > radius_sq)
        return result;

    Unit distance = sqrt(distance_sq);
    result.hit = true;
    result.depth = a.radius - distance;

    if (distance == Unit{0}) {
        result.normal = Vec3(Unit{0}, Unit{1}, Unit{0});
        result.point = closest;
    } else {
        result.normal = DivideByLength(sphere_to_closest, distance);
        // midpoint between sphere surface and closest point on OBB
        Vec3 surface_a = a.center + result.normal * a.radius;
        result.point = (surface_a + closest) / Unit{2};
    }
    return result;
}

CollisionResult Algo::CollideCapsuleOBB(const Capsule& a, const OBB& b) {
    Sphere sphere;
    sphere.radius = a.radius;

    // Test both endpoints — catches contacts when OBB center is far from segment
    sphere.center = a.start;
    CollisionResult best = CollideSphereOBB(sphere, b);

    sphere.center = a.end;
    CollisionResult r2 = CollideSphereOBB(sphere, b);
    if (r2.hit && (!best.hit || r2.depth > best.depth))
        best = r2;

    // Also test the heuristic midpoint for oblique/middle contacts
    Vec3 closest_on_seg = ClosestPointOnSegment(b.center, a.start, a.end);
    Vec3 closest_on_obb = ClosestPointOnOBB(closest_on_seg, b);
    closest_on_seg = ClosestPointOnSegment(closest_on_obb, a.start, a.end);

    sphere.center = closest_on_seg;
    CollisionResult r3 = CollideSphereOBB(sphere, b);
    if (r3.hit && (!best.hit || r3.depth > best.depth))
        best = r3;

    return best;
}

CollisionResult Algo::CollideOBBs(const OBB& a, const OBB& b, bool planar) {
    CollisionResult result;

    const Vec3* axes_a = a.rotation.cols;
    const Vec3* axes_b = b.rotation.cols;
    const Vec3 center_offset = b.center - a.center;

    Unit min_overlap = Unit{32000};
    Vec3 min_overlap_axis;

    auto test_axis = [&](const Vec3& normalized) -> bool {
        Unit projection_a = GekkoMath::abs(axes_a[0].Dot(normalized)) * a.half_extents.x +
                            GekkoMath::abs(axes_a[1].Dot(normalized)) * a.half_extents.y +
                            GekkoMath::abs(axes_a[2].Dot(normalized)) * a.half_extents.z;
        Unit projection_b = GekkoMath::abs(axes_b[0].Dot(normalized)) * b.half_extents.x +
                            GekkoMath::abs(axes_b[1].Dot(normalized)) * b.half_extents.y +
                            GekkoMath::abs(axes_b[2].Dot(normalized)) * b.half_extents.z;

        Unit offset = center_offset.Dot(normalized);
        Unit overlap = projection_a + projection_b - GekkoMath::abs(offset);
        if (overlap < Unit{0})
            return false;

        if (overlap < min_overlap) {
            min_overlap = overlap;
            min_overlap_axis = offset < Unit{0} ? Vec3() - normalized : normalized;
        }
        return true;
    };

    const int face_axes = planar ? 2 : 3;
    for (int i = 0; i < face_axes; i++) {
        if (!test_axis(axes_a[i]) || !test_axis(axes_b[i]))
            return result;
    }

    if (!planar) {
        const Unit min_length = Unit{1} / Unit{1000};
        for (int i = 0; i < 3; i++) {
            for (int j = 0; j < 3; j++) {
                Vec3 cross = axes_a[i].Cross(axes_b[j]);
                Unit cross_length = length(cross);
                if (cross_length < min_length)
                    continue;
                if (!test_axis(DivideByLength(cross, cross_length)))
                    return result;
            }
        }
    }

    result.hit = true;
    result.depth = min_overlap;
    result.normal = min_overlap_axis;

    // contact point: closest points between the two OBBs
    Vec3 p1 = ClosestPointOnOBB(b.center, a);
    Vec3 p2 = ClosestPointOnOBB(p1, b);
    result.point = (p1 + p2) / Unit{2};
    return result;
}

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
    Vec3 center = (capsule.start + capsule.end) / Unit{2};
    ApproachedRay ray;
    if (!Approach(from, delta, distance, center, height / Unit{2} + radius, ray)) {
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

AABB Algo::ComputeAABB(const Sphere& sphere) {
    AABB aabb;
    aabb.min = sphere.center - sphere.radius;
    aabb.max = sphere.center + sphere.radius;
    return aabb;
}

AABB Algo::ComputeAABB(const OBB& obb) {
    // extent[i] = sum_j |cols[j].component_i| * half_extents[j]
    Unit extent_x = GekkoMath::abs(obb.rotation.cols[0].x) * obb.half_extents.x +
                    GekkoMath::abs(obb.rotation.cols[1].x) * obb.half_extents.y +
                    GekkoMath::abs(obb.rotation.cols[2].x) * obb.half_extents.z;
    Unit extent_y = GekkoMath::abs(obb.rotation.cols[0].y) * obb.half_extents.x +
                    GekkoMath::abs(obb.rotation.cols[1].y) * obb.half_extents.y +
                    GekkoMath::abs(obb.rotation.cols[2].y) * obb.half_extents.z;
    Unit extent_z = GekkoMath::abs(obb.rotation.cols[0].z) * obb.half_extents.x +
                    GekkoMath::abs(obb.rotation.cols[1].z) * obb.half_extents.y +
                    GekkoMath::abs(obb.rotation.cols[2].z) * obb.half_extents.z;

    Vec3 extent(extent_x, extent_y, extent_z);
    AABB aabb;
    aabb.min = obb.center - extent;
    aabb.max = obb.center + extent;
    return aabb;
}

AABB Algo::ComputeAABB(const Capsule& capsule) {
    Unit min_x =
        (capsule.start.x < capsule.end.x ? capsule.start.x : capsule.end.x) - capsule.radius;
    Unit min_y =
        (capsule.start.y < capsule.end.y ? capsule.start.y : capsule.end.y) - capsule.radius;
    Unit min_z =
        (capsule.start.z < capsule.end.z ? capsule.start.z : capsule.end.z) - capsule.radius;
    Unit max_x =
        (capsule.start.x > capsule.end.x ? capsule.start.x : capsule.end.x) + capsule.radius;
    Unit max_y =
        (capsule.start.y > capsule.end.y ? capsule.start.y : capsule.end.y) + capsule.radius;
    Unit max_z =
        (capsule.start.z > capsule.end.z ? capsule.start.z : capsule.end.z) + capsule.radius;

    AABB aabb;
    aabb.min = Vec3(min_x, min_y, min_z);
    aabb.max = Vec3(max_x, max_y, max_z);
    return aabb;
}

bool Algo::OverlapAABB(const AABB& a, const AABB& b) {
    if (a.max.x < b.min.x || b.max.x < a.min.x)
        return false;
    if (a.max.y < b.min.y || b.max.y < a.min.y)
        return false;
    if (a.max.z < b.min.z || b.max.z < a.min.z)
        return false;
    return true;
}

AABB Algo::UnionAABB(const AABB& a, const AABB& b) {
    AABB result;
    result.min = Vec3(a.min.x < b.min.x ? a.min.x : b.min.x,
                      a.min.y < b.min.y ? a.min.y : b.min.y,
                      a.min.z < b.min.z ? a.min.z : b.min.z);
    result.max = Vec3(a.max.x > b.max.x ? a.max.x : b.max.x,
                      a.max.y > b.max.y ? a.max.y : b.max.y,
                      a.max.z > b.max.z ? a.max.z : b.max.z);
    return result;
}
} // namespace GekkoPhysics
