#define CGLTF_IMPLEMENTATION
#include "cgltf.h"
#include "GlbModelLoader.hpp"

#include <meshoptimizer.h>
#include <SDL3/SDL.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <utility>

namespace pishtaz {
namespace {

struct CgltfDeleter final {
    void operator()(cgltf_data* value) const noexcept { cgltf_free(value); }
};

using CgltfPtr = std::unique_ptr<cgltf_data, CgltfDeleter>;

[[nodiscard]] bool decodeMeshoptViews(cgltf_data& data, std::string& error) {
    std::vector<std::vector<std::uint8_t>> decoded;
    decoded.reserve(data.buffer_views_count);

    for (cgltf_size i = 0; i < data.buffer_views_count; ++i) {
        cgltf_buffer_view& view = data.buffer_views[i];
        if (!view.has_meshopt_compression) continue;

        const cgltf_meshopt_compression& source = view.meshopt_compression;
        if (source.buffer == nullptr || source.buffer->data == nullptr ||
            source.stride == 0 || source.count == 0 ||
            source.count > std::numeric_limits<std::size_t>::max() / source.stride ||
            source.offset > source.buffer->size ||
            source.size > source.buffer->size - source.offset) {
            error = "Invalid EXT_meshopt_compression buffer range.";
            return false;
        }

        const std::size_t outputSize = source.count * source.stride;
        decoded.emplace_back(outputSize);
        auto& destination = decoded.back();
        const auto* compressed = static_cast<const unsigned char*>(source.buffer->data) +
            source.offset;
        int result = -1;

        if (source.mode == cgltf_meshopt_compression_mode_attributes) {
            result = meshopt_decodeVertexBuffer(destination.data(), source.count,
                source.stride, compressed, source.size);
        } else if (source.mode == cgltf_meshopt_compression_mode_triangles) {
            result = meshopt_decodeIndexBuffer(destination.data(), source.count,
                source.stride, compressed, source.size);
        } else if (source.mode == cgltf_meshopt_compression_mode_indices) {
            result = meshopt_decodeIndexSequence(destination.data(), source.count,
                source.stride, compressed, source.size);
        }

        if (result != 0) {
            error = "Could not decode an EXT_meshopt_compression buffer.";
            return false;
        }

        switch (source.filter) {
        case cgltf_meshopt_compression_filter_none:
            break;
        case cgltf_meshopt_compression_filter_octahedral:
            meshopt_decodeFilterOct(destination.data(), source.count, source.stride);
            break;
        case cgltf_meshopt_compression_filter_quaternion:
            meshopt_decodeFilterQuat(destination.data(), source.count, source.stride);
            break;
        case cgltf_meshopt_compression_filter_exponential:
            meshopt_decodeFilterExp(destination.data(), source.count, source.stride);
            break;
        default:
            error = "Unsupported meshopt filter.";
            return false;
        }
        view.data = destination.data();
    }
    return true;
}

[[nodiscard]] yw::Vec3 transformPosition(const cgltf_float matrix[16], const yw::Vec3& p) {
    return {
        matrix[0] * p.x + matrix[4] * p.y + matrix[8] * p.z + matrix[12],
        matrix[1] * p.x + matrix[5] * p.y + matrix[9] * p.z + matrix[13],
        matrix[2] * p.x + matrix[6] * p.y + matrix[10] * p.z + matrix[14]
    };
}

[[nodiscard]] yw::Vec3 transformNormal(const cgltf_float matrix[16], const yw::Vec3& n) {
    const yw::Vec3 transformed{
        matrix[0] * n.x + matrix[4] * n.y + matrix[8] * n.z,
        matrix[1] * n.x + matrix[5] * n.y + matrix[9] * n.z,
        matrix[2] * n.x + matrix[6] * n.y + matrix[10] * n.z
    };
    return transformed.normalized();
}

[[nodiscard]] yw::renderer::Material3D readMaterial(const cgltf_material* source) {
    yw::renderer::Material3D material;
    if (source == nullptr || !source->has_pbr_metallic_roughness) return material;

    const auto& pbr = source->pbr_metallic_roughness;
    material.baseColor = {
        pbr.base_color_factor[0],
        pbr.base_color_factor[1],
        pbr.base_color_factor[2]
    };
    material.roughness = std::clamp(pbr.roughness_factor, 0.04f, 1.0f);
    material.metallic = std::clamp(pbr.metallic_factor, 0.0f, 1.0f);
    return material;
}

[[nodiscard]] bool appendPrimitive(
    const cgltf_primitive& primitive,
    const cgltf_float world[16],
    std::vector<ImportedGlbPrimitive>& output,
    std::string& error) {
    if (primitive.type != cgltf_primitive_type_triangles) return true;

    const cgltf_accessor* positions = nullptr;
    const cgltf_accessor* normals = nullptr;
    const cgltf_accessor* texcoords = nullptr;
    for (cgltf_size i = 0; i < primitive.attributes_count; ++i) {
        const cgltf_attribute& attribute = primitive.attributes[i];
        if (attribute.type == cgltf_attribute_type_position) positions = attribute.data;
        else if (attribute.type == cgltf_attribute_type_normal) normals = attribute.data;
        else if (attribute.type == cgltf_attribute_type_texcoord && attribute.index == 0)
            texcoords = attribute.data;
    }

    if (positions == nullptr || positions->count < 3) return true;
    if (positions->count > std::numeric_limits<std::uint32_t>::max()) {
        error = "GLB primitive exceeds the supported vertex count.";
        return false;
    }

    ImportedGlbPrimitive imported;
    imported.material = readMaterial(primitive.material);
    imported.mesh.vertices.resize(positions->count);

    for (cgltf_size i = 0; i < positions->count; ++i) {
        cgltf_float position[3]{};
        if (!cgltf_accessor_read_float(positions, i, position, 3)) {
            error = "Could not read a GLB position accessor.";
            return false;
        }
        auto& vertex = imported.mesh.vertices[i];
        vertex.position = transformPosition(world, {position[0], position[1], position[2]});

        if (normals != nullptr && i < normals->count) {
            cgltf_float normal[3]{};
            if (cgltf_accessor_read_float(normals, i, normal, 3)) {
                vertex.normal = transformNormal(world, {normal[0], normal[1], normal[2]});
            }
        }
        if (texcoords != nullptr && i < texcoords->count) {
            cgltf_float uv[2]{};
            if (cgltf_accessor_read_float(texcoords, i, uv, 2))
                vertex.uv = {uv[0], uv[1]};
        }
    }

    if (primitive.indices != nullptr) {
        if (primitive.indices->count < 3 ||
            primitive.indices->count > std::numeric_limits<std::uint32_t>::max()) {
            error = "GLB primitive has an invalid index count.";
            return false;
        }
        imported.mesh.indices.reserve(primitive.indices->count);
        for (cgltf_size i = 0; i < primitive.indices->count; ++i) {
            const cgltf_size index = cgltf_accessor_read_index(primitive.indices, i);
            if (index >= positions->count) {
                error = "GLB primitive contains an out-of-range index.";
                return false;
            }
            imported.mesh.indices.push_back(static_cast<std::uint32_t>(index));
        }
    } else {
        imported.mesh.indices.reserve(positions->count);
        for (cgltf_size i = 0; i < positions->count; ++i)
            imported.mesh.indices.push_back(static_cast<std::uint32_t>(i));
    }

    if (imported.mesh.indices.size() % 3 != 0) {
        error = "GLB triangle primitive has a non-triangle index count.";
        return false;
    }

    if (normals == nullptr) {
        std::vector<yw::Vec3> accumulated(imported.mesh.vertices.size());
        for (std::size_t i = 0; i + 2 < imported.mesh.indices.size(); i += 3) {
            const auto a = imported.mesh.indices[i];
            const auto b = imported.mesh.indices[i + 1];
            const auto c = imported.mesh.indices[i + 2];
            const yw::Vec3 edgeA = imported.mesh.vertices[b].position -
                imported.mesh.vertices[a].position;
            const yw::Vec3 edgeB = imported.mesh.vertices[c].position -
                imported.mesh.vertices[a].position;
            const yw::Vec3 face = edgeA.cross(edgeB);
            accumulated[a] += face;
            accumulated[b] += face;
            accumulated[c] += face;
        }
        for (std::size_t i = 0; i < accumulated.size(); ++i)
            imported.mesh.vertices[i].normal = accumulated[i].normalized();
    }

    if (!imported.mesh.isValid()) return true;
    output.push_back(std::move(imported));
    return true;
}

[[nodiscard]] bool appendNode(
    const cgltf_node* node,
    std::vector<ImportedGlbPrimitive>& output,
    std::string& error) {
    cgltf_float world[16]{};
    cgltf_node_transform_world(node, world);
    if (node->mesh != nullptr) {
        for (cgltf_size i = 0; i < node->mesh->primitives_count; ++i) {
            if (!appendPrimitive(node->mesh->primitives[i], world, output, error))
                return false;
        }
    }
    for (cgltf_size i = 0; i < node->children_count; ++i) {
        if (!appendNode(node->children[i], output, error)) return false;
    }
    return true;
}

} // namespace

bool loadGlbModel(
    const std::string& path,
    std::vector<ImportedGlbPrimitive>& output,
    std::string& error) {
    output.clear();
    error.clear();

    std::size_t fileSize = 0;
    void* fileData = SDL_LoadFile(path.c_str(), &fileSize);
    if (fileData == nullptr || fileSize < 20) {
        if (fileData != nullptr) SDL_free(fileData);
        error = "Could not read GLB file: " + path;
        return false;
    }

    cgltf_options options{};
    cgltf_data* rawData = nullptr;
    const cgltf_result parsed = cgltf_parse(&options, fileData, fileSize, &rawData);
    CgltfPtr data(rawData);
    if (parsed != cgltf_result_success || data == nullptr ||
        data->file_type != cgltf_file_type_glb) {
        SDL_free(fileData);
        error = "File is not a valid binary glTF 2.0 model: " + path;
        return false;
    }

    const cgltf_result buffers = cgltf_load_buffers(&options, data.get(), path.c_str());
    if (buffers != cgltf_result_success) {
        SDL_free(fileData);
        error = "Could not load GLB binary buffers: " + path;
        return false;
    }

    if (!decodeMeshoptViews(*data, error)) {
        SDL_free(fileData);
        return false;
    }

    bool foundSceneNode = false;
    if (data->scene != nullptr) {
        for (cgltf_size i = 0; i < data->scene->nodes_count; ++i) {
            foundSceneNode = true;
            if (!appendNode(data->scene->nodes[i], output, error)) {
                SDL_free(fileData);
                output.clear();
                return false;
            }
        }
    } else {
        for (cgltf_size i = 0; i < data->nodes_count; ++i) {
            if (data->nodes[i].parent == nullptr) {
                foundSceneNode = true;
                if (!appendNode(&data->nodes[i], output, error)) {
                    SDL_free(fileData);
                    output.clear();
                    return false;
                }
            }
        }
    }

    if (!foundSceneNode) {
        const cgltf_float identity[16] = {
            1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1
        };
        for (cgltf_size i = 0; i < data->meshes_count; ++i) {
            for (cgltf_size p = 0; p < data->meshes[i].primitives_count; ++p) {
                if (!appendPrimitive(data->meshes[i].primitives[p], identity, output, error)) {
                    SDL_free(fileData);
                    output.clear();
                    return false;
                }
            }
        }
    }

    SDL_free(fileData);
    if (output.empty()) {
        error = "GLB contains no supported triangle meshes: " + path;
        return false;
    }
    return true;
}

} // namespace pishtaz
