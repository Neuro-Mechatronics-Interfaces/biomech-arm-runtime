// test_interpolate -- generalized qpos interpolation (scalar linear + quaternion
// slerp) and the interpolation-fraction planner. MuJoCo-free; runs in the
// MuJoCo-free CI gate. Returns nonzero on first failure.
#include "render/interpolate.hpp"
#include "render/joint_layout.hpp"

#include <cmath>
#include <cstdio>
#include <vector>

using namespace biomech::render;

namespace {
constexpr double kPi = 3.14159265358979323846;
int g_failures = 0;
void check(bool cond, const char* msg) {
    if (!cond) {
        std::fprintf(stderr, "FAIL: %s\n", msg);
        ++g_failures;
    }
}
bool approx(double a, double b, double tol = 1e-9) { return std::fabs(a - b) <= tol; }

// Unit quaternion (w,x,y,z) for a rotation of `angle` rad about +Z.
void quat_z(double angle, double* q) {
    q[0] = std::cos(angle / 2);
    q[1] = 0.0;
    q[2] = 0.0;
    q[3] = std::sin(angle / 2);
}
} // namespace

static void test_scalar_lerp() {
    JointLayout layout;
    layout.add(JointType::Hinge, 0, 0);
    layout.add(JointType::Slide, 1, 1);
    layout.nq = 2;
    layout.nv = 2;
    double a[2] = {0.0, 10.0};
    double b[2] = {2.0, 20.0};
    double out[2] = {0, 0};

    interpolate_qpos(layout, a, b, 0.0, out);
    check(approx(out[0], 0.0) && approx(out[1], 10.0), "t=0 gives A");
    interpolate_qpos(layout, a, b, 1.0, out);
    check(approx(out[0], 2.0) && approx(out[1], 20.0), "t=1 gives B");
    interpolate_qpos(layout, a, b, 0.25, out);
    check(approx(out[0], 0.5) && approx(out[1], 12.5), "t=0.25 linear");
}

static void test_scalar_clamp() {
    JointLayout layout;
    layout.add(JointType::Hinge, 0, 0);
    layout.nq = 1;
    layout.nv = 1;
    double a[1] = {0.0}, b[1] = {2.0}, out[1] = {0};
    interpolate_qpos(layout, a, b, 2.0, out); // beyond 1 -> clamped to B
    check(approx(out[0], 2.0), "fraction >1 clamps to B");
    interpolate_qpos(layout, a, b, -1.0, out); // below 0 -> clamped to A
    check(approx(out[0], 0.0), "fraction <0 clamps to A");
}

static void test_quat_slerp_midpoint() {
    // Slerp halfway between 0 and 90 deg about Z should be 45 deg about Z.
    double a[4], b[4], mid[4], expect[4];
    quat_z(0.0, a);
    quat_z(kPi / 2, b);
    quat_z(kPi / 4, expect);
    slerp_wxyz(a, b, 0.5, mid);
    check(approx(mid[0], expect[0], 1e-9) && approx(mid[3], expect[3], 1e-9),
          "slerp midpoint of 0..90deg is 45deg");
    // Result stays unit-norm.
    const double n = std::sqrt(mid[0] * mid[0] + mid[1] * mid[1] + mid[2] * mid[2] + mid[3] * mid[3]);
    check(approx(n, 1.0, 1e-12), "slerp result is unit norm");
}

static void test_quat_shortest_arc() {
    // a = identity; b = -identity (same rotation, opposite hemisphere). Shortest
    // arc must treat them as identical, so any interpolation stays at identity.
    double a[4] = {1, 0, 0, 0};
    double b[4] = {-1, 0, 0, 0};
    double out[4];
    slerp_wxyz(a, b, 0.5, out);
    check(approx(std::fabs(out[0]), 1.0, 1e-9) && approx(out[1], 0.0) && approx(out[2], 0.0) &&
              approx(out[3], 0.0),
          "shortest-arc slerp of q and -q stays at that rotation");
}

static void test_free_joint() {
    JointLayout layout;
    layout.add(JointType::Free, 0, 0); // qpos 0..6, qvel 0..5
    layout.nq = 7;
    layout.nv = 6;
    double a[7], b[7], out[7];
    // Translation 0..(2,4,6); rotation 0..90deg about Z.
    a[0] = 0; a[1] = 0; a[2] = 0;
    b[0] = 2; b[1] = 4; b[2] = 6;
    quat_z(0.0, &a[3]);
    quat_z(kPi / 2, &b[3]);
    interpolate_qpos(layout, a, b, 0.5, out);
    check(approx(out[0], 1.0) && approx(out[1], 2.0) && approx(out[2], 3.0),
          "free-joint translation is linear");
    double expect[4];
    quat_z(kPi / 4, expect);
    check(approx(out[3], expect[0], 1e-9) && approx(out[6], expect[3], 1e-9),
          "free-joint rotation is spherical");
    // Not the component-wise-linear (wrong) answer: linear w of cos0 and cos45
    // would be (1+0.7071)/2 = 0.8536 before renorm; slerp gives cos(22.5)=0.9239.
    check(!approx(out[3], 0.8536, 1e-3), "free-joint rotation is NOT component-wise linear");
}

static void test_ball_joint() {
    JointLayout layout;
    layout.add(JointType::Ball, 0, 0);
    layout.nq = 4;
    layout.nv = 3;
    double a[4], b[4], out[4], expect[4];
    quat_z(0.0, a);
    quat_z(kPi, b);          // 180 deg
    quat_z(kPi / 2, expect); // halfway = 90 deg
    interpolate_qpos(layout, a, b, 0.5, out);
    check(approx(std::fabs(out[3]), std::fabs(expect[3]), 1e-9), "ball-joint slerp midpoint");
}

static void test_plan_interpolation() {
    // Normal case: render exactly between two snapshots.
    InterpPlan p = plan_interpolation(1.00, 1.01, 1.005);
    check(p.active && approx(p.fraction, 0.5) && !p.clamped, "midpoint plan");

    // Render before A: clamp to 0.
    p = plan_interpolation(1.00, 1.01, 0.99);
    check(p.active && approx(p.fraction, 0.0) && p.clamped, "before A clamps to 0");

    // Render past B with no extrapolation allowed: clamp to 1.
    p = plan_interpolation(1.00, 1.01, 1.05);
    check(p.active && approx(p.fraction, 1.0) && p.clamped, "past B clamps to 1");

    // Stale / non-increasing snapshots: not active, render newest.
    p = plan_interpolation(1.01, 1.01, 1.02);
    check(!p.active && p.clamped, "equal timestamps -> inactive");
    p = plan_interpolation(1.02, 1.00, 1.01);
    check(!p.active, "out-of-order timestamps -> inactive");
}

int main() {
    test_scalar_lerp();
    test_scalar_clamp();
    test_quat_slerp_midpoint();
    test_quat_shortest_arc();
    test_free_joint();
    test_ball_joint();
    test_plan_interpolation();

    if (g_failures == 0) {
        std::printf("all interpolation tests passed\n");
        return 0;
    }
    std::fprintf(stderr, "%d interpolation test(s) failed\n", g_failures);
    return 1;
}
