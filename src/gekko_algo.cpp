#include "gekko_algo.h"

namespace GekkoPhysics {
namespace {
const Unit MIN_AXIS_LENGTH = Unit{1} / Unit{1000};

// Dot product keeping all 32 fraction bits; Dot rounds to 16, too coarse for short segments.
Wide WideDot(const Vec3& a, const Vec3& b) {
    return Wide(a.x.raw_value()) * Wide(b.x.raw_value()) +
           Wide(a.y.raw_value()) * Wide(b.y.raw_value()) +
           Wide(a.z.raw_value()) * Wide(b.z.raw_value());
}

// num / den clamped to [0, 1] and rounded to the nearest unit; den must be positive.
Unit ClampedRatio(Wide num, Wide den) {
    if (num <= Wide(0)) {
        return Unit{0};
    }
    if (num >= den) {
        return Unit{1};
    }
    return Unit::from_raw_value(int64_t(((num << 16) + den / Wide(2)) / den));
}
} // namespace

Vec3 Algo::ClosestPointOnSegment(const Vec3& point, const Vec3& seg_start, const Vec3& seg_end) {
    Vec3 segment_dir = seg_end - seg_start;
    if (segment_dir == Vec3())
        return seg_start;

    Unit t =
        ClampedRatio(WideDot(point - seg_start, segment_dir), WideDot(segment_dir, segment_dir));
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

    const Wide zero(0);
    Wide len_sq1 = WideDot(dir1, dir1);
    Wide len_sq2 = WideDot(dir2, dir2);
    Wide dot_dir2_offset = WideDot(dir2, offset);

    if (len_sq1 == zero && len_sq2 == zero) {
        out1 = s1_start;
        out2 = s2_start;
        return;
    }

    Unit param1, param2;

    if (len_sq1 == zero) {
        param1 = Unit{0};
        param2 = ClampedRatio(dot_dir2_offset, len_sq2);
    } else {
        Wide dot_dir1_offset = WideDot(dir1, offset);
        if (len_sq2 == zero) {
            param2 = Unit{0};
            param1 = ClampedRatio(-dot_dir1_offset, len_sq1);
        } else {
            Wide dot_dirs = WideDot(dir1, dir2);
            Wide denom = len_sq1 * len_sq2 - dot_dirs * dot_dirs;

            if (denom != zero) {
                param1 =
                    ClampedRatio(dot_dirs * dot_dir2_offset - dot_dir1_offset * len_sq2, denom);
            } else {
                param1 = Unit{0};
            }

            Wide num2 = dot_dirs * Wide(param1.raw_value()) + (dot_dir2_offset << 16);
            Wide den2 = len_sq2 << 16;
            param2 = ClampedRatio(num2, den2);

            if (num2 < zero) {
                param1 = ClampedRatio(-dot_dir1_offset, len_sq1);
            } else if (num2 > den2) {
                param1 = ClampedRatio(dot_dirs - dot_dir1_offset, len_sq1);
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
        result.point = Half(surface_a + surface_b);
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
        result.point = Half(surface_a + closest);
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
        for (int i = 0; i < 3; i++) {
            for (int j = 0; j < 3; j++) {
                Vec3 cross = axes_a[i].Cross(axes_b[j]);
                Unit cross_length = length(cross);
                if (cross_length < MIN_AXIS_LENGTH)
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
    result.point = Half(p1 + p2);
    return result;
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
