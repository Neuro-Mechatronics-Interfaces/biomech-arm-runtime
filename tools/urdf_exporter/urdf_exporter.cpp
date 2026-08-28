// biomech_urdf_exporter -- export the rigid-body portion of a compiled MuJoCo
// model as a deterministic, MATLAB-friendly URDF package.
//
// This intentionally uses mjModel rather than parsing MJCF.  URDF is a
// rigid-body description; muscle/tendon/sensor/solver semantics remain in the
// source MuJoCo model and are listed in report.json.

#include <mujoco/mujoco.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cctype>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace fs = std::filesystem;

namespace {

struct Vec3 {
    double x = 0.0, y = 0.0, z = 0.0;
};

struct Quat {
    double w = 1.0, x = 0.0, y = 0.0, z = 0.0;
};

struct Mat3 {
    double v[3][3]{};
};

struct Mapping {
    std::string source;
    std::string exported;
};

struct MeshResolution {
    int source_index = -1;
    int vertices = 0;
    int faces = 0;
};

struct ExportContext {
    const mjModel* model = nullptr;
    fs::path input;
    fs::path output;
    std::string model_id;
    std::string profile;
    std::set<std::string> used_names;
    std::vector<Mapping> body_names;
    std::vector<Mapping> joint_names;
    std::vector<MeshResolution> mesh_resolutions;
    std::vector<std::string> warnings;
    std::vector<std::string> omitted_features;
    int source_collision_geoms = 0;
    int exported_collision_geoms = 0;
    int exported_visual_geoms = 0;
    int exported_meshes = 0;
    int exported_links = 0;
    int exported_joints = 0;
};

std::string xml_escape(const std::string& s) {
    std::string out;
    for (char c : s) {
        switch (c) {
            case '&': out += "&amp;"; break;
            case '<': out += "&lt;"; break;
            case '>': out += "&gt;"; break;
            case '\"': out += "&quot;"; break;
            case '\'': out += "&apos;"; break;
            default: out += c; break;
        }
    }
    return out;
}

std::string json_escape(const std::string& s) {
    std::string out;
    for (unsigned char c : s) {
        switch (c) {
            case '\"': out += "\\\""; break;
            case '\\': out += "\\\\"; break;
            case '\n': out += "\\n"; break;
            case '\r': out += "\\r"; break;
            case '\t': out += "\\t"; break;
            default:
                if (c < 0x20) {
                    std::ostringstream h;
                    h << "\\u" << std::hex << std::setw(4) << std::setfill('0')
                      << static_cast<int>(c);
                    out += h.str();
                } else {
                    out += static_cast<char>(c);
                }
        }
    }
    return out;
}

std::string number(double value) {
    if (!std::isfinite(value)) throw std::runtime_error("non-finite numeric value");
    if (std::abs(value) < 5e-15) value = 0.0;
    std::ostringstream out;
    out.setf(std::ios::fmtflags(0), std::ios::floatfield);
    out << std::setprecision(17) << value;
    return out.str();
}

Vec3 vec3(const mjtNum* p) { return {p[0], p[1], p[2]}; }
Quat quat(const mjtNum* p) { return {p[0], p[1], p[2], p[3]}; }

Mat3 rotation(Quat q) {
    const double n = std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
    if (!(n > 0.0) || !std::isfinite(n)) throw std::runtime_error("invalid quaternion");
    q.w /= n; q.x /= n; q.y /= n; q.z /= n;
    Mat3 r;
    r.v[0][0] = 1 - 2 * (q.y * q.y + q.z * q.z);
    r.v[0][1] = 2 * (q.x * q.y - q.z * q.w);
    r.v[0][2] = 2 * (q.x * q.z + q.y * q.w);
    r.v[1][0] = 2 * (q.x * q.y + q.z * q.w);
    r.v[1][1] = 1 - 2 * (q.x * q.x + q.z * q.z);
    r.v[1][2] = 2 * (q.y * q.z - q.x * q.w);
    r.v[2][0] = 2 * (q.x * q.z - q.y * q.w);
    r.v[2][1] = 2 * (q.y * q.z + q.x * q.w);
    r.v[2][2] = 1 - 2 * (q.x * q.x + q.y * q.y);
    return r;
}

Vec3 rotate(Quat q, Vec3 p) {
    const Mat3 r = rotation(q);
    return {r.v[0][0] * p.x + r.v[0][1] * p.y + r.v[0][2] * p.z,
            r.v[1][0] * p.x + r.v[1][1] * p.y + r.v[1][2] * p.z,
            r.v[2][0] * p.x + r.v[2][1] * p.y + r.v[2][2] * p.z};
}

Vec3 sub(Vec3 a, Vec3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
Vec3 neg(Vec3 a) { return {-a.x, -a.y, -a.z}; }

std::array<double, 3> rpy(Quat q) {
    const Mat3 r = rotation(q);
    const double pitch = std::asin(std::clamp(-r.v[2][0], -1.0, 1.0));
    const double cp = std::cos(pitch);
    if (std::abs(cp) > 1e-12) {
        return {std::atan2(r.v[2][1], r.v[2][2]), pitch,
                std::atan2(r.v[1][0], r.v[0][0])};
    }
    return {0.0, pitch, std::atan2(-r.v[0][1], r.v[1][1])};
}

std::string xyz(Vec3 p) { return number(p.x) + " " + number(p.y) + " " + number(p.z); }

std::string rpy_text(Quat q) {
    const auto v = rpy(q);
    return number(v[0]) + " " + number(v[1]) + " " + number(v[2]);
}

std::string source_name(const mjModel* m, int kind, int id) {
    int adr = -1;
    switch (kind) {
        case 0: adr = m->name_bodyadr[id]; break;
        case 1: adr = m->name_jntadr[id]; break;
        case 2: adr = m->name_geomadr[id]; break;
        case 3: adr = m->name_meshadr[id]; break;
        default: break;
    }
    if (adr < 0) return {};
    return m->names + adr;
}

std::string display_name(const mjModel* m, int kind, int id, const std::string& fallback) {
    const std::string name = source_name(m, kind, id);
    return name.empty() ? fallback : name;
}

std::string safe_name(ExportContext& c, std::string raw, const std::string& fallback) {
    if (raw.empty()) raw = fallback;
    std::string out;
    for (unsigned char ch : raw) {
        if ((ch >= 'a' && ch <= 'z') || (ch >= 'A' && ch <= 'Z') ||
            (ch >= '0' && ch <= '9') || ch == '_' || ch == '-') {
            out += static_cast<char>(ch);
        } else {
            out += '_';
        }
    }
    if (out.empty()) out = fallback;
    if (out.front() >= '0' && out.front() <= '9') out = "n_" + out;
    std::string base = out;
    int suffix = 2;
    while (!c.used_names.insert(out).second) out = base + "_" + std::to_string(suffix++);
    return out;
}

bool finite_vec(const mjtNum* p, int n) {
    for (int i = 0; i < n; ++i) if (!std::isfinite(p[i])) return false;
    return true;
}

bool collision_geom(const mjModel* m, int i) {
    return m->geom_contype[i] != 0 || m->geom_conaffinity[i] != 0;
}

std::string geom_type_name(int type) {
    switch (type) {
        case mjGEOM_PLANE: return "plane";
        case mjGEOM_HFIELD: return "hfield";
        case mjGEOM_SPHERE: return "sphere";
        case mjGEOM_CAPSULE: return "capsule";
        case mjGEOM_ELLIPSOID: return "ellipsoid";
        case mjGEOM_CYLINDER: return "cylinder";
        case mjGEOM_BOX: return "box";
        case mjGEOM_MESH: return "mesh";
        default: return "unknown";
    }
}

bool supported_collision(int type) {
    return type == mjGEOM_SPHERE || type == mjGEOM_CAPSULE ||
           type == mjGEOM_CYLINDER || type == mjGEOM_BOX || type == mjGEOM_MESH ||
           type == mjGEOM_ELLIPSOID;
}

void validate_model(ExportContext& c) {
    const mjModel* m = c.model;
    if (m->nbody <= 1) throw std::runtime_error("model has no non-world bodies");
    for (int i = 1; i < m->nbody; ++i) {
        const std::string body = display_name(m, 0, i, "body_" + std::to_string(i));
        if (!finite_vec(m->body_pos + 3 * i, 3) || !finite_vec(m->body_quat + 4 * i, 4) ||
            !finite_vec(m->body_ipos + 3 * i, 3) || !finite_vec(m->body_iquat + 4 * i, 4) ||
            !std::isfinite(m->body_mass[i]) || m->body_mass[i] <= 0.0 ||
            !finite_vec(m->body_inertia + 3 * i, 3) ||
            m->body_inertia[3 * i] <= 0.0 || m->body_inertia[3 * i + 1] <= 0.0 ||
            m->body_inertia[3 * i + 2] <= 0.0) {
            throw std::runtime_error("body '" + body + "' has invalid mass, inertia, or transform");
        }
        const int nj = m->body_jntnum[i];
        for (int j = 0; j < nj; ++j) {
            const int jid = m->body_jntadr[i] + j;
            if (m->jnt_type[jid] != mjJNT_HINGE && m->jnt_type[jid] != mjJNT_SLIDE) {
                throw std::runtime_error("body '" + body + "' joint '" + display_name(m, 1, jid, "joint_" + std::to_string(jid)) +
                                         "' uses unsupported MuJoCo joint type");
            }
            if (!finite_vec(m->jnt_pos + 3 * jid, 3) || !finite_vec(m->jnt_axis + 3 * jid, 3) ||
                !finite_vec(m->jnt_range + 2 * jid, 2)) {
                throw std::runtime_error("joint '" + display_name(m, 1, jid, "joint_" + std::to_string(jid)) + "' has non-finite data");
            }
        }
    }
    for (int i = 0; i < m->ngeom; ++i) {
        if (!collision_geom(m, i)) continue;
        ++c.source_collision_geoms;
        const int body = m->geom_bodyid[i];
        if (body == 0) continue;  // Static world scene is outside the robot tree.
        if (!supported_collision(m->geom_type[i])) {
            throw std::runtime_error("collision geom '" + display_name(m, 2, i, "geom_" + std::to_string(i)) + "' on body '" +
                                     display_name(m, 0, body, "body_" + std::to_string(body)) + "' uses unsupported type " +
                                     geom_type_name(m->geom_type[i]));
        }
        if (m->geom_type[i] == mjGEOM_MESH && m->geom_dataid[i] < 0) {
            throw std::runtime_error("collision mesh geom '" + display_name(m, 2, i, "geom_" + std::to_string(i)) +
                                     "' has no compiled mesh data");
        }
    }
}

void xml_origin(std::ostream& out, Vec3 p, Quat q) {
    out << "<origin xyz=\"" << xyz(p) << "\" rpy=\"" << rpy_text(q) << "\"/>\n";
}

void xml_geometry(std::ostream& out, const mjModel* m, int gid, const fs::path& mesh_dir,
                  bool collision, ExportContext& c) {
    const int type = m->geom_type[gid];
    const Vec3 pos = vec3(m->geom_pos + 3 * gid);
    const Quat q = quat(m->geom_quat + 4 * gid);
    out << "<" << (collision ? "collision" : "visual") << ">\n";
    xml_origin(out, pos, q);
    out << "<geometry>\n";
    const mjtNum* size = m->geom_size + 3 * gid;
    if (type == mjGEOM_BOX) {
        out << "<box size=\"" << number(2 * size[0]) << " " << number(2 * size[1]) << " "
            << number(2 * size[2]) << "\"/>\n";
    } else if (type == mjGEOM_SPHERE) {
        out << "<sphere radius=\"" << number(size[0]) << "\"/>\n";
    } else if (type == mjGEOM_CYLINDER) {
        out << "<cylinder radius=\"" << number(size[0]) << "\" length=\""
            << number(2 * size[1]) << "\"/>\n";
    } else if (type == mjGEOM_CAPSULE) {
        // URDF has no capsule primitive. A cylinder plus endpoint spheres is
        // geometrically equivalent for collision and accepted by MATLAB.
        if (size[1] <= 1e-15) {
            out << "<sphere radius=\"" << number(size[0]) << "\"/>\n";
        } else {
            out << "<cylinder radius=\"" << number(size[0]) << "\" length=\""
                << number(2 * size[1]) << "\"/>\n";
        }
    } else if (type == mjGEOM_MESH) {
        const int mesh = m->geom_dataid[gid];
        out << "<mesh filename=\"meshes/mesh_" << mesh << ".obj\"/>\n";
    } else if (type == mjGEOM_ELLIPSOID && collision) {
        // URDF has no ellipsoid primitive. write_meshes() emits a deterministic
        // triangulated mesh with the same body-local frame and dimensions.
        out << "<mesh filename=\"meshes/collision_geom_" << gid << ".obj\"/>\n";
    } else {
        throw std::runtime_error("internal error: unsupported geometry reached URDF writer");
    }
    out << "</geometry>\n";
    if (!collision) {
        const float* rgba = m->geom_rgba + 4 * gid;
        out << "<material name=\"geom_" << gid << "\"><color rgba=\""
            << number(rgba[0]) << " " << number(rgba[1]) << " " << number(rgba[2]) << " "
            << number(rgba[3]) << "\"/></material>\n";
    }
    out << "</" << (collision ? "collision" : "visual") << ">\n";
    if (collision) ++c.exported_collision_geoms;
    else ++c.exported_visual_geoms;
    (void)mesh_dir;
}

void xml_capsule_endpoints(std::ostream& out, const mjModel* m, int gid, ExportContext& c) {
    const mjtNum* size = m->geom_size + 3 * gid;
    if (m->geom_type[gid] != mjGEOM_CAPSULE || size[1] <= 1e-15) return;
    const Vec3 pos = vec3(m->geom_pos + 3 * gid);
    const Quat q = quat(m->geom_quat + 4 * gid);
    const std::array<Vec3, 2> endpoints = {{{pos.x, pos.y, pos.z + size[1]},
                                             {pos.x, pos.y, pos.z - size[1]}}};
    for (Vec3 p : endpoints) {
        out << "<" << (collision_geom(m, gid) ? "collision" : "visual") << ">\n";
        xml_origin(out, p, q);
        out << "<geometry><sphere radius=\"" << number(size[0]) << "\"/></geometry>\n";
        if (!collision_geom(m, gid)) {
            const float* rgba = m->geom_rgba + 4 * gid;
            out << "<material name=\"geom_" << gid << "_cap\"><color rgba=\""
                << number(rgba[0]) << " " << number(rgba[1]) << " " << number(rgba[2]) << " "
                << number(rgba[3]) << "\"/></material>\n";
        }
        out << "</" << (collision_geom(m, gid) ? "collision" : "visual") << ">\n";
        if (collision_geom(m, gid)) ++c.exported_collision_geoms;
        else ++c.exported_visual_geoms;
    }
}

void write_ellipsoid_mesh(const ExportContext& c, int gid) {
    const mjModel* m = c.model;
    std::ofstream out(c.output / "meshes" / ("collision_geom_" + std::to_string(gid) + ".obj"),
                      std::ios::binary);
    if (!out) throw std::runtime_error("cannot write generated ellipsoid collision mesh");
    constexpr int segments = 32;
    constexpr int rings = 16;
    constexpr double pi = 3.141592653589793238462643383279502884;
    const mjtNum* size = m->geom_size + 3 * gid;
    out << "# Deterministic triangulated MuJoCo ellipsoid collision approximation\n";
    out << std::setprecision(17);
    out << "v 0 0 " << size[2] << "\n";
    for (int ring = 1; ring < rings; ++ring) {
        const double phi = pi * static_cast<double>(ring) / rings;
        for (int seg = 0; seg < segments; ++seg) {
            const double theta = 2.0 * pi * static_cast<double>(seg) / segments;
            out << "v " << size[0] * std::sin(phi) * std::cos(theta) << " "
                << size[1] * std::sin(phi) * std::sin(theta) << " "
                << size[2] * std::cos(phi) << "\n";
        }
    }
    const int bottom = 1 + (rings - 1) * segments + 1;
    out << "v 0 0 " << -size[2] << "\n";
    const auto ring_vertex = [&](int ring, int seg) {
        return 2 + (ring - 1) * segments + (seg % segments);
    };
    for (int seg = 0; seg < segments; ++seg)
        out << "f 1 " << ring_vertex(1, seg + 1) << " " << ring_vertex(1, seg) << "\n";
    for (int ring = 1; ring < rings - 1; ++ring) {
        for (int seg = 0; seg < segments; ++seg) {
            const int a = ring_vertex(ring, seg);
            const int b = ring_vertex(ring, seg + 1);
            const int c0 = ring_vertex(ring + 1, seg);
            const int d = ring_vertex(ring + 1, seg + 1);
            out << "f " << a << " " << b << " " << d << "\n";
            out << "f " << a << " " << d << " " << c0 << "\n";
        }
    }
    for (int seg = 0; seg < segments; ++seg)
        out << "f " << ring_vertex(rings - 1, seg) << " " << ring_vertex(rings - 1, seg + 1)
            << " " << bottom << "\n";
    if (!out) throw std::runtime_error("failed writing generated ellipsoid collision mesh");
}

void write_meshes(ExportContext& c) {
    const mjModel* m = c.model;
    fs::create_directories(c.output / "meshes");
    std::set<int> used;
    for (int i = 0; i < m->ngeom; ++i) {
        if (m->geom_bodyid[i] == 0) continue;
        if (m->geom_type[i] == mjGEOM_MESH && (collision_geom(m, i) || m->geom_rgba[4 * i + 3] > 0.0))
            used.insert(m->geom_dataid[i]);
    }
    for (int mesh : used) {
        std::ofstream out(c.output / "meshes" / ("mesh_" + std::to_string(mesh) + ".obj"),
                          std::ios::binary);
        if (!out) throw std::runtime_error("cannot write compiled mesh output");
        out << "# Compiled MuJoCo mesh " << mesh << "\n";
        const int va = m->mesh_vertadr[mesh], vn = m->mesh_vertnum[mesh];
        const int fa = m->mesh_faceadr[mesh], fn = m->mesh_facenum[mesh];
        for (int v = 0; v < vn; ++v) {
            out << "v " << number(m->mesh_vert[3 * (va + v)]) << " "
                << number(m->mesh_vert[3 * (va + v) + 1]) << " "
                << number(m->mesh_vert[3 * (va + v) + 2]) << "\n";
        }
        for (int f = 0; f < fn; ++f) {
            out << "f " << (m->mesh_face[3 * (fa + f)] + 1) << " "
                << (m->mesh_face[3 * (fa + f) + 1] + 1) << " "
                << (m->mesh_face[3 * (fa + f) + 2] + 1) << "\n";
        }
        if (!out) throw std::runtime_error("failed writing compiled mesh output");
        c.mesh_resolutions.push_back({mesh, vn, fn});
    }
    for (int i = 0; i < m->ngeom; ++i) {
        if (m->geom_bodyid[i] != 0 && collision_geom(m, i) && m->geom_type[i] == mjGEOM_ELLIPSOID)
            write_ellipsoid_mesh(c, i);
    }
}

void write_link(std::ostream& out, ExportContext& c, int body, const std::string& link_name) {
    const mjModel* m = c.model;
    out << "  <link name=\"" << xml_escape(link_name) << "\">\n";
    const Vec3 ipos = vec3(m->body_ipos + 3 * body);
    const Quat iquat = quat(m->body_iquat + 4 * body);
    out << "    <inertial>\n      <origin xyz=\"" << xyz(ipos) << "\" rpy=\""
        << rpy_text(iquat) << "\"/>\n      <mass value=\"" << number(m->body_mass[body])
        << "\"/>\n      <inertia ixx=\"" << number(m->body_inertia[3 * body])
        << "\" ixy=\"0\" ixz=\"0\" iyy=\"" << number(m->body_inertia[3 * body + 1])
        << "\" iyz=\"0\" izz=\"" << number(m->body_inertia[3 * body + 2]) << "\"/>\n"
        << "    </inertial>\n";
    for (int k = 0; k < m->body_geomnum[body]; ++k) {
        const int gid = m->body_geomadr[body] + k;
        const bool collides = collision_geom(m, gid);
        const bool visible = m->geom_rgba[4 * gid + 3] > 0.0;
        if (collides) {
            xml_geometry(out, m, gid, c.output / "meshes", true, c);
            xml_capsule_endpoints(out, m, gid, c);
            if (m->geom_type[gid] == mjGEOM_ELLIPSOID)
                c.warnings.push_back("collision geom '" + display_name(m, 2, gid, "geom_" + std::to_string(gid)) +
                                     "' exported as a deterministic triangulated mesh approximation");
        }
        if (visible && m->geom_type[gid] != mjGEOM_ELLIPSOID &&
            m->geom_type[gid] != mjGEOM_HFIELD && m->geom_type[gid] != mjGEOM_PLANE) {
            xml_geometry(out, m, gid, c.output / "meshes", false, c);
            xml_capsule_endpoints(out, m, gid, c);
        } else if (visible && !collides) {
            c.warnings.push_back("omitted visual geom '" + display_name(m, 2, gid, "geom_" + std::to_string(gid)) + "' of type " +
                                 geom_type_name(m->geom_type[gid]) + " (no exact URDF primitive)");
        }
    }
    out << "  </link>\n";
    ++c.exported_links;
}

void write_fixed_joint(std::ostream& out, ExportContext& c, const std::string& name,
                       const std::string& parent, const std::string& child, Vec3 pos, Quat q) {
    out << "  <joint name=\"" << xml_escape(name) << "\" type=\"fixed\">\n"
        << "    <parent link=\"" << xml_escape(parent) << "\"/>\n"
        << "    <child link=\"" << xml_escape(child) << "\"/>\n    ";
    xml_origin(out, pos, q);
    out << "  </joint>\n";
    ++c.exported_joints;
}

void write_moving_joint(std::ostream& out, ExportContext& c, int jid, const std::string& name,
                        const std::string& parent, const std::string& child, Vec3 pos, Quat q) {
    const mjModel* m = c.model;
    const bool hinge = m->jnt_type[jid] == mjJNT_HINGE;
    const Vec3 axis = vec3(m->jnt_axis + 3 * jid);
    const double axis_norm = std::sqrt(axis.x * axis.x + axis.y * axis.y + axis.z * axis.z);
    if (!(axis_norm > 0.0)) throw std::runtime_error("joint '" + source_name(m, 1, jid) + "' has zero axis");
    out << "  <joint name=\"" << xml_escape(name) << "\" type=\""
        << (hinge ? "revolute" : "prismatic") << "\">\n"
        << "    <parent link=\"" << xml_escape(parent) << "\"/>\n"
        << "    <child link=\"" << xml_escape(child) << "\"/>\n    ";
    xml_origin(out, pos, q);
    out << "    <axis xyz=\"" << number(axis.x / axis_norm) << " " << number(axis.y / axis_norm)
        << " " << number(axis.z / axis_norm) << "\"/>\n";
    if (m->jnt_limited[jid]) {
        out << "    <limit lower=\"" << number(m->jnt_range[2 * jid]) << "\" upper=\""
            << number(m->jnt_range[2 * jid + 1]) << "\" effort=\"1e9\" velocity=\"1e9\"/>\n";
    } else {
        out << "    <limit effort=\"1e9\" velocity=\"1e9\"/>\n";
    }
    const int dof = m->jnt_dofadr[jid];
    out << "    <dynamics damping=\"" << number(m->dof_damping[dof]) << "\" friction=\""
        << number(m->dof_frictionloss[dof]) << "\"/>\n  </joint>\n";
    ++c.exported_joints;
}

void write_urdf(ExportContext& c) {
    const mjModel* m = c.model;
    fs::create_directories(c.output);
    write_meshes(c);
    std::ofstream out(c.output / (c.model_id + ".urdf"), std::ios::binary);
    if (!out) throw std::runtime_error("cannot write URDF output");
    out << "<?xml version=\"1.0\"?>\n<!-- Generated from compiled MuJoCo model; rigid-body approximation only. -->\n"
        << "<robot name=\"" << xml_escape(c.model_id) << "\">\n"
        << "  <link name=\"world\"/>\n";
    ++c.exported_links;
    c.used_names.insert("world");

    std::vector<std::string> links(static_cast<size_t>(m->nbody));
    links[0] = "world";
    for (int body = 1; body < m->nbody; ++body) {
        links[body] = safe_name(c, source_name(m, 0, body), "body_" + std::to_string(body));
        c.body_names.push_back({source_name(m, 0, body), links[body]});
        write_link(out, c, body, links[body]);
    }

    for (int body = 1; body < m->nbody; ++body) {
        const int parent = m->body_parentid[body];
        const std::string parent_link = links[parent];
        const Vec3 body_pos = vec3(m->body_pos + 3 * body);
        const Quat body_quat = quat(m->body_quat + 4 * body);
        const int nj = m->body_jntnum[body];
        if (nj == 0) {
            const std::string jname = safe_name(c, source_name(m, 0, body) + "__fixed", "fixed");
            write_fixed_joint(out, c, jname, parent_link, links[body], body_pos, body_quat);
            continue;
        }

        std::string previous = parent_link;
        Vec3 previous_pos{};
        for (int k = 0; k < nj; ++k) {
            const int jid = m->body_jntadr[body] + k;
            const Vec3 joint_pos = vec3(m->jnt_pos + 3 * jid);
            const std::string frame = safe_name(c, source_name(m, 0, body) + "__joint_frame_" +
                                                    std::to_string(k), "joint_frame");
            out << "  <link name=\"" << xml_escape(frame) << "\"/>\n";
            ++c.exported_links;
            Vec3 origin_pos;
            Quat origin_quat;
            if (k == 0) {
                const Vec3 rotated = rotate(body_quat, joint_pos);
                origin_pos = {body_pos.x + rotated.x, body_pos.y + rotated.y, body_pos.z + rotated.z};
                origin_quat = body_quat;
            } else {
                origin_pos = sub(joint_pos, previous_pos);
                origin_quat = {};
            }
            const std::string jname = safe_name(c, source_name(m, 1, jid), "joint_" + std::to_string(jid));
            c.joint_names.push_back({source_name(m, 1, jid), jname});
            write_moving_joint(out, c, jid, jname, previous, frame, origin_pos, origin_quat);
            previous = frame;
            previous_pos = joint_pos;
        }
        const Vec3 last_pos = vec3(m->jnt_pos + 3 * (m->body_jntadr[body] + nj - 1));
        const std::string jname = safe_name(c, source_name(m, 0, body) + "__body_frame_fixed", "body_fixed");
        write_fixed_joint(out, c, jname, previous, links[body], neg(last_pos), {});
    }
    out << "</robot>\n";
    if (!out) throw std::runtime_error("failed writing URDF output");
}

void copy_licenses(const ExportContext& c) {
    const fs::path src = c.input / "metadata" / "licenses";
    if (!fs::is_directory(src)) return;
    fs::create_directories(c.output / "metadata");
    fs::copy(src, c.output / "metadata" / "licenses", fs::copy_options::recursive |
             fs::copy_options::overwrite_existing);
}

void write_json_array(std::ostream& out, const std::vector<std::string>& values) {
    out << "[";
    for (size_t i = 0; i < values.size(); ++i) {
        if (i) out << ",";
        out << "\"" << json_escape(values[i]) << "\"";
    }
    out << "]";
}

void write_report(const ExportContext& c) {
    std::ofstream out(c.output / "report.json", std::ios::binary);
    if (!out) throw std::runtime_error("cannot write conversion report");
    const mjModel* m = c.model;
    double source_total_mass = 0.0;
    for (int body = 1; body < m->nbody; ++body) source_total_mass += m->body_mass[body];
    out << "{\n  \"schema_version\": 2,\n  \"model_id\": \"" << json_escape(c.model_id)
        << "\",\n  \"profile\": \"" << json_escape(c.profile) << "\",\n  \"input\": \""
        << json_escape(c.input.generic_string()) << "\",\n  \"mujoco_version\": \""
        << json_escape(mj_versionString()) << "\",\n  \"source_counts\": {\"nbody\": " << m->nbody
        << ", \"njnt\": " << m->njnt << ", \"ngeom\": " << m->ngeom << ", \"nmesh\": "
        << m->nmesh << ", \"ntendon\": " << m->ntendon << ", \"nu\": " << m->nu << "},\n"
        << "  \"export_counts\": {\"links\": " << c.exported_links << ", \"joints\": "
        << c.exported_joints << ", \"visual_geometries\": " << c.exported_visual_geoms
        << ", \"collision_geometries\": " << c.exported_collision_geoms
        << ", \"source_collision_geometries\": " << c.source_collision_geoms
        << ", \"meshes\": " << c.exported_meshes << "},\n"
        << "  \"source_total_mass_kg\": " << number(source_total_mass) << ",\n"
        << "  \"body_dynamics\": {\n";
    for (int body = 1; body < m->nbody; ++body) {
        if (body > 1) out << ",\n";
        const Mapping& mapping = c.body_names.at(static_cast<size_t>(body - 1));
        out << "    \"" << json_escape(mapping.source) << "\": {\"urdf_link\": \""
            << json_escape(mapping.exported) << "\", \"mass_kg\": " << number(m->body_mass[body])
            << ", \"principal_inertia_kg_m2\": [" << number(m->body_inertia[3 * body]) << ", "
            << number(m->body_inertia[3 * body + 1]) << ", "
            << number(m->body_inertia[3 * body + 2]) << "]}";
    }
    out << "\n  },\n  \"joint_limits\": {\n";
    for (int joint = 0; joint < m->njnt; ++joint) {
        if (joint) out << ",\n";
        const Mapping& mapping = c.joint_names.at(static_cast<size_t>(joint));
        out << "    \"" << json_escape(mapping.source) << "\": {\"urdf_joint\": \""
            << json_escape(mapping.exported) << "\", \"type\": \""
            << (m->jnt_type[joint] == mjJNT_HINGE ? "revolute" : "prismatic")
            << "\", \"limited\": " << (m->jnt_limited[joint] ? "true" : "false")
            << ", \"range\": ";
        if (m->jnt_limited[joint])
            out << "[" << number(m->jnt_range[2 * joint]) << ", "
                << number(m->jnt_range[2 * joint + 1]) << "]";
        else
            out << "null";
        out << "}";
    }
    out << "\n  },\n  \"mesh_resolution\": {\"source_mesh_count\": " << m->nmesh
        << ", \"source_mesh_asset_count\": " << c.mesh_resolutions.size()
        << ", \"all_exported_obj_count\": " << c.exported_meshes << ", \"assets\": [";
    for (size_t i = 0; i < c.mesh_resolutions.size(); ++i) {
        if (i) out << ", ";
        const MeshResolution& mesh = c.mesh_resolutions[i];
        out << "{\"source_mesh_index\": " << mesh.source_index << ", \"filename\": \"meshes/mesh_"
            << mesh.source_index << ".obj\", \"vertices\": " << mesh.vertices
            << ", \"faces\": " << mesh.faces << "}";
    }
    out << "]},\n"
        << "  \"omitted_features\": ";
    write_json_array(out, c.omitted_features);
    out << ",\n  \"warnings\": ";
    write_json_array(out, c.warnings);
    out << ",\n  \"body_name_map\": {\n";
    for (size_t i = 0; i < c.body_names.size(); ++i) {
        if (i) out << ",\n";
        out << "    \"" << json_escape(c.body_names[i].source) << "\": \""
            << json_escape(c.body_names[i].exported) << "\"";
    }
    out << "\n  },\n  \"joint_name_map\": {\n";
    for (size_t i = 0; i < c.joint_names.size(); ++i) {
        if (i) out << ",\n";
        out << "    \"" << json_escape(c.joint_names[i].source) << "\": \""
            << json_escape(c.joint_names[i].exported) << "\"";
    }
    out << "\n  },\n  \"notes\": [\n"
        << "    \"URDF represents rigid-body kinematics and approximate rigid-body dynamics only.\",\n"
        << "    \"Muscle actuators, activation dynamics, tendons, wrapping, sensors, sites, contacts, and MuJoCo solver settings remain outside URDF.\",\n"
        << "    \"Joint effort and velocity limits are conservative interface placeholders; MuJoCo actuator force semantics are not exported.\"\n"
        << "  ]\n}\n";
}

struct Options {
    fs::path model;
    fs::path output;
    std::string model_id;
    std::string profile = "matlab-rigid";
    bool force = false;
};

void usage() {
    std::cerr << "usage: biomech_urdf_exporter --model-package <dir|model.xml|model.mjb> "
                 "--output <dir> [--model-id ID] [--profile matlab-rigid|structural] [--force]\n";
}

Options parse(int argc, char** argv) {
    Options o;
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        auto next = [&](const char* what) -> std::string {
            if (i + 1 >= argc) throw std::runtime_error(std::string("missing value for ") + what);
            return argv[++i];
        };
        if (a == "--model-package" || a == "--model") o.model = next(a.c_str());
        else if (a == "--output") o.output = next("--output");
        else if (a == "--model-id") o.model_id = next("--model-id");
        else if (a == "--profile") o.profile = next("--profile");
        else if (a == "--force") o.force = true;
        else if (a == "--help" || a == "-h") { usage(); std::exit(0); }
        else throw std::runtime_error("unknown argument: " + a);
    }
    if (o.model.empty() || o.output.empty()) throw std::runtime_error("model and output are required");
    if (o.profile != "matlab-rigid" && o.profile != "structural")
        throw std::runtime_error("profile must be matlab-rigid or structural");
    return o;
}

fs::path resolve_model(const fs::path& argument) {
    if (!fs::is_directory(argument)) return argument;
    const fs::path xml = argument / "model" / "model.xml";
    if (fs::is_regular_file(xml)) return xml;
    const fs::path mjb = argument / "model" / "model.mjb";
    if (fs::is_regular_file(mjb)) return mjb;
    throw std::runtime_error("model package has neither model/model.xml nor model/model.mjb");
}

}  // namespace

int main(int argc, char** argv) {
    try {
        const Options options = parse(argc, argv);
        const fs::path model_path = resolve_model(options.model);
        const fs::path output = options.output;
        if (fs::exists(output)) {
            if (!options.force) throw std::runtime_error("output exists; pass --force to replace it");
            fs::remove_all(output);
        }
        fs::path input_package = fs::is_directory(options.model) ? options.model : model_path.parent_path().parent_path();
        std::string model_id = options.model_id.empty() ? input_package.filename().string() : options.model_id;
        if (model_id.empty()) model_id = model_path.stem().string();
        for (char& ch : model_id) if (!(std::isalnum(static_cast<unsigned char>(ch)) || ch == '_' || ch == '-')) ch = '_';

        char error[1024] = {};
        mjModel* model = nullptr;
        const std::string path = model_path.string();
        if (model_path.extension() == ".mjb") model = mj_loadModel(path.c_str(), nullptr);
        else model = mj_loadXML(path.c_str(), nullptr, error, sizeof(error));
        if (!model) throw std::runtime_error(error[0] ? error : "MuJoCo failed to load model");

        ExportContext context;
        context.model = model;
        context.input = input_package;
        context.output = output;
        context.model_id = model_id;
        context.profile = options.profile;
        context.omitted_features = {
            "muscle actuators and activation dynamics", "tendons and spatial wrapping",
            "sites and sensors", "equality constraints", "MuJoCo contacts and solver settings",
            "keyframes, mocap, plugins, and scene world-body geometry", "actuator force limits"
        };
        validate_model(context);
        write_urdf(context);
        context.exported_meshes = 0;
        for (const auto& e : fs::directory_iterator(output / "meshes"))
            if (e.path().extension() == ".obj") ++context.exported_meshes;
        copy_licenses(context);
        write_report(context);
        std::cout << "exported " << context.model_id << " -> " << output.string() << "\n"
                  << "  links=" << context.exported_links << " joints=" << context.exported_joints
                  << " visual_geometries=" << context.exported_visual_geoms
                  << " collision_geometries=" << context.exported_collision_geoms
                  << " meshes=" << context.exported_meshes << "\n";
        for (const std::string& warning : context.warnings) std::cerr << "warning: " << warning << "\n";
        mj_deleteModel(model);
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "error: " << e.what() << "\n";
        return 1;
    }
}
