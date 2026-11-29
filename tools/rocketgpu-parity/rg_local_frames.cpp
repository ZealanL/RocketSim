// Exact goal-component local-frame exporter for the RocketGPU parity harness.
//
// This program uses the pinned RocketGPU loader, which already applies the
// recovered goal local frame. It maps each local triangle corner back to the
// original .cmf vertex index. It writes the simple RSLOCAL text contract used
// by the Rust candidate worker.
//
// The program writes no asset data to the repository. The caller chooses the
// output path under the run directory.

#include <rocketgpu/detail/arena/mesh_bvh.hpp>
#include <rocketgpu/detail/arena/mesh_loader.hpp>
#include <rocketgpu/detail/arena/mesh_path.hpp>

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

using rocketgpu::Vec3;
using rocketgpu::detail::ArenaMeshSource;
using rocketgpu::detail::ArenaMeshTriangle;
using rocketgpu::detail::kGoalMeshOriginYBt;
using rocketgpu::detail::LoadArenaMeshTriangles;
using rocketgpu::detail::ReadArenaMeshFile;

constexpr int kExpectedGoalComponents = 4;

uint32_t FloatBits(float value) {
    uint32_t bits = 0;
    std::memcpy(&bits, &value, sizeof(bits));
    return bits;
}

bool SameBits(const Vec3& a, const Vec3& b) {
    return FloatBits(a.x) == FloatBits(b.x) && FloatBits(a.y) == FloatBits(b.y) &&
           FloatBits(a.z) == FloatBits(b.z);
}

struct Args {
    std::filesystem::path mesh_dir;
    std::filesystem::path out;
};

Args ParseArgs(int argc, char** argv) {
    Args args;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--mesh-dir" && i + 1 < argc) {
            args.mesh_dir = argv[++i];
        } else if (arg == "--out" && i + 1 < argc) {
            args.out = argv[++i];
        } else {
            throw std::runtime_error("unknown or incomplete argument: " + arg);
        }
    }
    if (args.mesh_dir.empty() || args.out.empty()) {
        throw std::runtime_error(
            "usage: rg_local_frames --mesh-dir DIR --out FILE");
    }
    return args;
}

void AssignVertex(std::vector<Vec3>& local, std::vector<uint8_t>& assigned,
                  int32_t index, const Vec3& value, int mesh_index,
                  int32_t triangle_index) {
    if (index < 0 || static_cast<size_t>(index) >= local.size()) {
        throw std::runtime_error("mesh " + std::to_string(mesh_index) +
                                 " triangle " + std::to_string(triangle_index) +
                                 " has an out-of-range vertex index");
    }
    const size_t at = static_cast<size_t>(index);
    if (assigned[at] != 0) {
        if (!SameBits(local[at], value)) {
            throw std::runtime_error(
                "mesh " + std::to_string(mesh_index) + " vertex " +
                std::to_string(index) + " has two different local values");
        }
        return;
    }
    local[at] = value;
    assigned[at] = 1;
}

}  // namespace

int main(int argc, char** argv) {
    try {
        const Args args = ParseArgs(argc, argv);
        const std::filesystem::path soccar_dir = args.mesh_dir / "soccar";
        if (!std::filesystem::is_directory(soccar_dir)) {
            throw std::runtime_error("missing soccar mesh directory: " +
                                     soccar_dir.string());
        }
        setenv("ROCKETGPU_COLLISION_MESH_DIR", args.mesh_dir.c_str(), 1);

        std::vector<rocketgpu::detail::ArenaMeshBvhQuantization> quantization;
        std::vector<rocketgpu::detail::ArenaMeshBvhMeshInfo> mesh_infos;
        std::vector<rocketgpu::detail::ArenaMeshBvhNode> nodes;
        std::vector<rocketgpu::detail::ArenaMeshBvhSubtreeInfo> subtrees;
        std::vector<ArenaMeshTriangle> local_triangles;
        int local_goal_meshes = 0;

        const std::vector<ArenaMeshTriangle> world_triangles = LoadArenaMeshTriangles(
            &quantization, &mesh_infos, &nodes, &subtrees, &local_triangles,
            &local_goal_meshes);

        if (local_goal_meshes != kExpectedGoalComponents) {
            throw std::runtime_error("expected four local goal components, found " +
                                     std::to_string(local_goal_meshes));
        }
        if (local_triangles.size() != world_triangles.size()) {
            throw std::runtime_error("local and world triangle counts differ");
        }

        std::ofstream out(args.out);
        if (!out) {
            throw std::runtime_error("cannot open output: " + args.out.string());
        }
        out << "RSLOCAL 1\n";

        size_t triangle_base = 0;
        int exported_components = 0;
        std::set<std::string> component_names;

        for (int mesh_index = 0; mesh_index < 16; ++mesh_index) {
            const std::filesystem::path mesh_path =
                soccar_dir / ("mesh_" + std::to_string(mesh_index) + ".cmf");
            const ArenaMeshSource mesh = ReadArenaMeshFile(mesh_path);
            const int32_t triangle_count = static_cast<int32_t>(mesh.indices.size() / 3u);
            if (triangle_count <= 0) {
                throw std::runtime_error("bad triangle count: " + mesh_path.string());
            }
            if (triangle_base + static_cast<size_t>(triangle_count) >
                local_triangles.size()) {
                throw std::runtime_error("local triangle stream is too short");
            }

            int8_t origin_sign = 0;
            for (int32_t t = 0; t < triangle_count; ++t) {
                const ArenaMeshTriangle& tri =
                    local_triangles[triangle_base + static_cast<size_t>(t)];
                if (static_cast<int>(tri.mesh_index) != mesh_index) {
                    throw std::runtime_error("unexpected mesh index in " +
                                             mesh_path.string());
                }
                if (t == 0) {
                    origin_sign = tri.cal_origin_sign;
                } else if (tri.cal_origin_sign != origin_sign) {
                    throw std::runtime_error("mixed origin signs in " +
                                             mesh_path.string());
                }
            }

            if (origin_sign != 0) {
                std::vector<Vec3> local_vertices(mesh.vertices.size());
                std::vector<uint8_t> assigned(mesh.vertices.size(), 0);
                for (int32_t t = 0; t < triangle_count; ++t) {
                    const ArenaMeshTriangle& tri =
                        local_triangles[triangle_base + static_cast<size_t>(t)];
                    const size_t index_base = static_cast<size_t>(t) * 3u;
                    AssignVertex(local_vertices, assigned,
                                 mesh.indices[index_base + 0u], tri.a, mesh_index, t);
                    AssignVertex(local_vertices, assigned,
                                 mesh.indices[index_base + 1u], tri.b, mesh_index, t);
                    AssignVertex(local_vertices, assigned,
                                 mesh.indices[index_base + 2u], tri.c, mesh_index, t);
                }
                for (size_t i = 0; i < assigned.size(); ++i) {
                    if (assigned[i] == 0) {
                        throw std::runtime_error(
                            "mesh " + std::to_string(mesh_index) + " vertex " +
                            std::to_string(i) + " is not in any triangle");
                    }
                }

                const std::string filename = mesh_path.filename().string();
                if (!component_names.insert(filename).second) {
                    throw std::runtime_error("duplicate component name: " + filename);
                }

                const float origin = static_cast<float>(origin_sign) * kGoalMeshOriginYBt;
                out << "component " << filename << " " << triangle_count << " "
                    << mesh.vertices.size() << " " << FloatBits(0.0f) << " "
                    << FloatBits(origin) << " " << FloatBits(0.0f) << "\n";
                for (const Vec3& vertex : local_vertices) {
                    out << FloatBits(vertex.x) << " " << FloatBits(vertex.y) << " "
                        << FloatBits(vertex.z) << "\n";
                }
                ++exported_components;
            }

            triangle_base += static_cast<size_t>(triangle_count);
        }

        if (triangle_base != local_triangles.size()) {
            throw std::runtime_error("local triangle stream has trailing triangles");
        }
        if (exported_components != kExpectedGoalComponents) {
            throw std::runtime_error("exported component count is not four");
        }
        out << "end\n";
        if (!out) {
            throw std::runtime_error("failed to write output");
        }

        std::printf("exported %d goal components to %s\n", exported_components,
                    args.out.string().c_str());
        return 0;
    } catch (const std::exception& error) {
        std::fprintf(stderr, "rg_local_frames error: %s\n", error.what());
        return 1;
    }
}
