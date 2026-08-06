// joint_layout.hpp -- a MuJoCo-free description of a model's generalized-
// coordinate layout, sufficient to interpolate qpos correctly without hard-
// coding "all joints are scalar". The viewer builds one of these from mjModel
// once at load; the interpolation routine (interpolate.hpp) consumes it. Keeping
// it MuJoCo-free lets the interpolation math be unit-tested in isolation.
//
// MuJoCo joint types and their qpos / qvel widths:
//   Free  : qpos 7 (px,py,pz, qw,qx,qy,qz), qvel 6
//   Ball  : qpos 4 (qw,qx,qy,qz),           qvel 3
//   Slide : qpos 1,                          qvel 1
//   Hinge : qpos 1,                          qvel 1
//
// Only the quaternion blocks (the free joint's rotation part and ball joints)
// need spherical interpolation; everything else is linear.
#ifndef BIOMECH_RENDER_JOINT_LAYOUT_HPP
#define BIOMECH_RENDER_JOINT_LAYOUT_HPP

#include <cstdint>
#include <vector>

namespace biomech::render {

enum class JointType { Free, Ball, Slide, Hinge };

// One joint's placement within the dense qpos/qvel arrays.
struct JointSpan {
    JointType type = JointType::Hinge;
    int qpos_adr = 0;  // start index into qpos
    int qpos_dim = 1;  // 7 / 4 / 1
    int qvel_adr = 0;  // start index into qvel
    int qvel_dim = 1;  // 6 / 3 / 1
};

// The full layout: joints in MuJoCo id order plus the total qpos/qvel sizes.
struct JointLayout {
    std::vector<JointSpan> joints;
    int nq = 0;
    int nv = 0;

    void add(JointType t, int qadr, int vadr) {
        JointSpan s;
        s.type = t;
        s.qpos_adr = qadr;
        s.qvel_adr = vadr;
        switch (t) {
            case JointType::Free:  s.qpos_dim = 7; s.qvel_dim = 6; break;
            case JointType::Ball:  s.qpos_dim = 4; s.qvel_dim = 3; break;
            case JointType::Slide:
            case JointType::Hinge: s.qpos_dim = 1; s.qvel_dim = 1; break;
        }
        joints.push_back(s);
    }
};

} // namespace biomech::render

#endif // BIOMECH_RENDER_JOINT_LAYOUT_HPP
