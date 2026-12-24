#define CGLTF_IMPLEMENTATION
#include "cgltf.h"
#include "YourWorld/Assets/Model3D.hpp"

#include <meshoptimizer.h>
#include <SDL3/SDL.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <iterator>
#include <memory>
#include <utility>

namespace yw::assets {
namespace {

struct CgltfDeleter final {
    void operator()(cgltf_data* value) const noexcept { cgltf_free(value); }
};

using CgltfPtr = std::unique_ptr<cgltf_data, CgltfDeleter>;

[[nodiscard]] bool decodeMeshoptViews(cgltf_data& data, std::string& error) {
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
        void* decoded = data.memory.alloc_func(data.memory.user_data, outputSize);
        if (decoded == nullptr) {
            error = "Could not allocate a decompressed meshopt buffer.";
            return false;
        }
        const auto* compressed = static_cast<const unsigned char*>(source.buffer->data) +
            source.offset;
        int result = -1;

        if (source.mode == cgltf_meshopt_compression_mode_attributes) {
            result = meshopt_decodeVertexBuffer(decoded, source.count,
                source.stride, compressed, source.size);
        } else if (source.mode == cgltf_meshopt_compression_mode_triangles) {
            result = meshopt_decodeIndexBuffer(decoded, source.count,
                source.stride, compressed, source.size);
        } else if (source.mode == cgltf_meshopt_compression_mode_indices) {
            result = meshopt_decodeIndexSequence(decoded, source.count,
                source.stride, compressed, source.size);
        }

        if (result != 0) {
            data.memory.free_func(data.memory.user_data, decoded);
            error = "Could not decode an EXT_meshopt_compression buffer.";
            return false;
        }

        switch (source.filter) {
        case cgltf_meshopt_compression_filter_none:
            break;
        case cgltf_meshopt_compression_filter_octahedral:
            meshopt_decodeFilterOct(decoded, source.count, source.stride);
            break;
        case cgltf_meshopt_compression_filter_quaternion:
            meshopt_decodeFilterQuat(decoded, source.count, source.stride);
            break;
        case cgltf_meshopt_compression_filter_exponential:
            meshopt_decodeFilterExp(decoded, source.count, source.stride);
            break;
        default:
            data.memory.free_func(data.memory.user_data, decoded);
            error = "Unsupported meshopt filter.";
            return false;
        }
        // cgltf_free owns buffer_view.data; allocate it with cgltf's allocator.
        view.data = decoded;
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
    // Normals use the inverse-transpose of the node's linear transform.
    // Multiplying by the position matrix directly distorts lighting whenever
    // a glTF node contains non-uniform scale.
    const float a00 = matrix[0],  a01 = matrix[4],  a02 = matrix[8];
    const float a10 = matrix[1],  a11 = matrix[5],  a12 = matrix[9];
    const float a20 = matrix[2],  a21 = matrix[6],  a22 = matrix[10];

    const float c00 = a11 * a22 - a12 * a21;
    const float c01 = a12 * a20 - a10 * a22;
    const float c02 = a10 * a21 - a11 * a20;
    const float c10 = a02 * a21 - a01 * a22;
    const float c11 = a00 * a22 - a02 * a20;
    const float c12 = a01 * a20 - a00 * a21;
    const float c20 = a01 * a12 - a02 * a11;
    const float c21 = a02 * a10 - a00 * a12;
    const float c22 = a00 * a11 - a01 * a10;
    const float determinant = a00 * c00 + a01 * c01 + a02 * c02;
    if (std::abs(determinant) < 1.0e-8f) return n.normalized();

    const float inverseDeterminant = 1.0f / determinant;
    const yw::Vec3 transformed{
        (c00 * n.x + c01 * n.y + c02 * n.z) * inverseDeterminant,
        (c10 * n.x + c11 * n.y + c12 * n.z) * inverseDeterminant,
        (c20 * n.x + c21 * n.y + c22 * n.z) * inverseDeterminant
    };
    return transformed.normalized();
}

[[nodiscard]] std::int32_t textureImageIndex(
    const cgltf_texture_view& view, const cgltf_data& data) {
    const cgltf_texture* texture = view.texture;
    if (texture == nullptr) return -1;
    const cgltf_image* image = texture->image != nullptr ? texture->image :
        (texture->basisu_image != nullptr ? texture->basisu_image : texture->webp_image);
    if (image == nullptr || image < data.images ||
        image >= data.images + data.images_count) return -2;
    return static_cast<std::int32_t>(image - data.images);
}

[[nodiscard]] yw::renderer::Material3D readMaterial(
    const cgltf_material* source, const cgltf_data& data,
    ModelPrimitive3D& imported) {
    yw::renderer::Material3D material;
    imported.baseColorImage = -1;
    imported.normalImage = -1;
    imported.metallicRoughnessImage = -1;
    imported.occlusionImage = -1;
    imported.emissiveImage = -1;
    imported.clearcoatImage = -1;
    imported.clearcoatRoughnessImage = -1;
    imported.clearcoatNormalImage = -1;
    if (source == nullptr) return material;

    material.normalScale = std::clamp(source->normal_texture.scale, 0.0f, 2.0f);
    material.occlusionStrength = std::clamp(source->occlusion_texture.scale, 0.0f, 1.0f);
    material.emissive = {
        source->emissive_factor[0],
        source->emissive_factor[1],
        source->emissive_factor[2]
    };
    imported.emissiveImage = textureImageIndex(source->emissive_texture, data);

    if (source->has_pbr_metallic_roughness) {
        const auto& pbr = source->pbr_metallic_roughness;
        material.baseColor = {
            pbr.base_color_factor[0],
            pbr.base_color_factor[1],
            pbr.base_color_factor[2]
        };
        material.roughness = std::clamp(pbr.roughness_factor, 0.04f, 1.0f);
        material.metallic = std::clamp(pbr.metallic_factor, 0.0f, 1.0f);
        imported.baseColorImage = textureImageIndex(pbr.base_color_texture, data);
        imported.metallicRoughnessImage =
            textureImageIndex(pbr.metallic_roughness_texture, data);
    }
    imported.normalImage = textureImageIndex(source->normal_texture, data);
    imported.occlusionImage = textureImageIndex(source->occlusion_texture, data);
    if (source->has_clearcoat) {
        material.clearcoat = std::clamp(source->clearcoat.clearcoat_factor, 0.0f, 1.0f);
        material.clearcoatRoughness = std::clamp(
            source->clearcoat.clearcoat_roughness_factor, 0.04f, 1.0f);
        material.clearcoatNormalScale = std::clamp(
            source->clearcoat.clearcoat_normal_texture.scale, 0.0f, 2.0f);
        imported.clearcoatImage = textureImageIndex(source->clearcoat.clearcoat_texture, data);
        imported.clearcoatRoughnessImage = textureImageIndex(
            source->clearcoat.clearcoat_roughness_texture, data);
        imported.clearcoatNormalImage = textureImageIndex(
            source->clearcoat.clearcoat_normal_texture, data);
    }
    return material;
}

[[nodiscard]] bool decodeBase64(
    const std::string& encoded, std::vector<std::uint8_t>& output) {
    constexpr char alphabet[] =
        "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    output.clear();
    std::uint32_t accumulator = 0;
    int bitCount = 0;
    for (const unsigned char character : encoded) {
        if (character == '=') break;
        if (character == ' ' || character == '\n' ||
            character == '\r' || character == '\t') continue;
        const char* found = std::find(std::begin(alphabet), std::end(alphabet) - 1,
            static_cast<char>(character));
        if (found == std::end(alphabet) - 1) return false;
        accumulator = (accumulator << 6U) |
            static_cast<std::uint32_t>(found - alphabet);
        bitCount += 6;
        if (bitCount >= 8) {
            bitCount -= 8;
            output.push_back(static_cast<std::uint8_t>(
                (accumulator >> bitCount) & 0xFFU));
        }
    }
    return !output.empty();
}

[[nodiscard]] bool copyEmbeddedImages(
    const cgltf_data& data, const std::string& modelPath,
    std::vector<ModelImage3D>& output, std::string& error) {
    output.clear();
    output.resize(data.images_count);
    for (cgltf_size i = 0; i < data.images_count; ++i) {
        const cgltf_image& image = data.images[i];
        ModelImage3D& imported = output[i];
        if (image.mime_type != nullptr) imported.mimeType = image.mime_type;

        if (image.buffer_view != nullptr) {
            const cgltf_buffer_view& view = *image.buffer_view;
            const void* bytes = view.data;
            if (bytes == nullptr && view.buffer != nullptr && view.buffer->data != nullptr) {
                const auto* base = static_cast<const std::uint8_t*>(view.buffer->data);
                if (view.offset > view.buffer->size ||
                    view.size > view.buffer->size - view.offset) {
                    error = "Embedded GLB image references an invalid buffer range.";
                    return false;
                }
                bytes = base + view.offset;
            }
            if (bytes == nullptr || view.size == 0) {
                error = "Embedded GLB image has no readable bytes.";
                return false;
            }
            const auto* begin = static_cast<const std::uint8_t*>(bytes);
            imported.encodedBytes.assign(begin, begin + view.size);
            continue;
        }

        if (image.uri == nullptr || image.uri[0] == '\0') {
            error = "GLB image has neither embedded bytes nor a URI.";
            return false;
        }
        const std::string uri(image.uri);
        if (uri.rfind("data:", 0) == 0) {
            const std::size_t comma = uri.find(',');
            if (comma == std::string::npos ||
                uri.substr(0, comma).find(";base64") == std::string::npos ||
                !decodeBase64(uri.substr(comma + 1), imported.encodedBytes)) {
                error = "GLB data-URI image is not valid base64.";
                return false;
            }
            continue;
        }

        const std::size_t separator = modelPath.find_last_of("/\\");
        const std::string directory = separator == std::string::npos
            ? std::string{} : modelPath.substr(0, separator + 1);
        const std::string imagePath = directory + uri;
        std::size_t imageSize = 0;
        std::unique_ptr<void, decltype(&SDL_free)> imageData(
            SDL_LoadFile(imagePath.c_str(), &imageSize), &SDL_free);
        if (imageData == nullptr || imageSize == 0) {
            error = "Could not load referenced GLB image: " + imagePath;
            return false;
        }
        const auto* begin = static_cast<const std::uint8_t*>(imageData.get());
        imported.encodedBytes.assign(begin, begin + imageSize);
    }
    return true;
}

[[nodiscard]] bool appendPrimitive(
    const cgltf_primitive& primitive,
    const cgltf_float world[16],
    const std::string& primitiveName,
    const cgltf_data& data,
    std::vector<ModelPrimitive3D>& output,
    std::string& error) {
    if (primitive.type != cgltf_primitive_type_triangles) return true;

    const cgltf_accessor* positions = nullptr;
    const cgltf_accessor* normals = nullptr;
    const cgltf_accessor* texcoords = nullptr;
    cgltf_int texcoordSet = 0;
    const cgltf_texture_view* baseColorView = nullptr;
    if (primitive.material != nullptr &&
        primitive.material->has_pbr_metallic_roughness) {
        baseColorView = &primitive.material->pbr_metallic_roughness.base_color_texture;
        texcoordSet = baseColorView->texcoord;
        if (baseColorView->has_transform && baseColorView->transform.has_texcoord)
            texcoordSet = baseColorView->transform.texcoord;
    }
    for (cgltf_size i = 0; i < primitive.attributes_count; ++i) {
        const cgltf_attribute& attribute = primitive.attributes[i];
        if (attribute.type == cgltf_attribute_type_position) positions = attribute.data;
        else if (attribute.type == cgltf_attribute_type_normal) normals = attribute.data;
        else if (attribute.type == cgltf_attribute_type_texcoord &&
            attribute.index == static_cast<cgltf_size>(std::max(texcoordSet, 0))) {
            texcoords = attribute.data;
        }
    }

    if (positions == nullptr || positions->count < 3) return true;
    if (positions->count > std::numeric_limits<std::uint32_t>::max()) {
        error = "GLB primitive exceeds the supported vertex count.";
        return false;
    }

    ModelPrimitive3D imported;
    imported.name = primitiveName;
    if (primitive.material != nullptr && primitive.material->name != nullptr)
        imported.materialName = primitive.material->name;
    imported.material = readMaterial(primitive.material, data, imported);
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
            if (cgltf_accessor_read_float(texcoords, i, uv, 2)) {
                if (baseColorView != nullptr && baseColorView->has_transform) {
                    const auto& transform = baseColorView->transform;
                    const float scaledU = uv[0] * transform.scale[0];
                    const float scaledV = uv[1] * transform.scale[1];
                    const float cosine = std::cos(transform.rotation);
                    const float sine = std::sin(transform.rotation);
                    vertex.uv = {
                        cosine * scaledU - sine * scaledV + transform.offset[0],
                        sine * scaledU + cosine * scaledV + transform.offset[1]
                    };
                } else {
                    vertex.uv = {uv[0], uv[1]};
                }
            }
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
            const yw::Vec3 face = yw::cross(edgeA, edgeB);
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
    const cgltf_data& data,
    std::vector<ModelPrimitive3D>& output,
    std::string& error) {
    cgltf_float world[16]{};
    cgltf_node_transform_world(node, world);
    if (node->mesh != nullptr) {
        for (cgltf_size i = 0; i < node->mesh->primitives_count; ++i) {
            const char* nodeName = node->name != nullptr && node->name[0] != '\0'
                ? node->name : node->mesh->name;
            const std::string baseName = nodeName != nullptr ? nodeName : "Node";
            const std::string primitiveName = baseName + "/Primitive_" + std::to_string(i);
            if (!appendPrimitive(node->mesh->primitives[i], world, primitiveName,
                    data, output, error))
                return false;
        }
    }
    for (cgltf_size i = 0; i < node->children_count; ++i) {
        if (!appendNode(node->children[i], data, output, error)) return false;
    }
    return true;
}

} // namespace

static bool loadGLBModelData(
    const std::string& path,
    std::vector<ModelPrimitive3D>& output,
    std::vector<ModelImage3D>& images,
    std::string& error) {
    output.clear();
    images.clear();
    error.clear();

    std::size_t fileSize = 0;
    std::unique_ptr<void, decltype(&SDL_free)> fileData(
        SDL_LoadFile(path.c_str(), &fileSize), &SDL_free);
    if (fileData == nullptr || fileSize < 20) {
        error = "Could not read GLB file: " + path;
        return false;
    }

    cgltf_options options{};
    cgltf_data* rawData = nullptr;
    const cgltf_result parsed = cgltf_parse(&options, fileData.get(), fileSize, &rawData);
    CgltfPtr data(rawData);
    if (parsed != cgltf_result_success || data == nullptr ||
        data->file_type != cgltf_file_type_glb) {
        error = "File is not a valid binary glTF 2.0 model: " + path;
        return false;
    }

    const cgltf_result buffers = cgltf_load_buffers(&options, data.get(), path.c_str());
    if (buffers != cgltf_result_success) {
        error = "Could not load GLB binary buffers: " + path;
        return false;
    }

    if (!decodeMeshoptViews(*data, error)) return false;
    if (!copyEmbeddedImages(*data, path, images, error)) return false;

    bool foundSceneNode = false;
    if (data->scene != nullptr) {
        for (cgltf_size i = 0; i < data->scene->nodes_count; ++i) {
            foundSceneNode = true;
            if (!appendNode(data->scene->nodes[i], *data, output, error)) {
                output.clear();
                return false;
            }
        }
    } else {
        for (cgltf_size i = 0; i < data->nodes_count; ++i) {
            if (data->nodes[i].parent == nullptr) {
                foundSceneNode = true;
                if (!appendNode(&data->nodes[i], *data, output, error)) {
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
                const std::string meshName = data->meshes[i].name != nullptr
                    ? data->meshes[i].name : "Mesh_" + std::to_string(i);
                const std::string primitiveName = meshName + "/Primitive_" + std::to_string(p);
                if (!appendPrimitive(data->meshes[i].primitives[p], identity,
                        primitiveName, *data, output, error)) {
                    output.clear();
                    return false;
                }
            }
        }
    }

    if (output.empty()) {
        error = "GLB contains no supported triangle meshes: " + path;
        images.clear();
        return false;
    }
    return true;
}

bool loadGLBModel(const std::string& path, Model3D& model, std::string& error) {
    Model3D loaded;
    if (!loadGLBModelData(path, loaded.primitives, loaded.images, error)) {
        model = {};
        return false;
    }
    model = std::move(loaded);
    return true;
}

bool fitModelToBounds(Model3D& model, const Vec3& targetBounds) noexcept {
    if (targetBounds.x <= 0.0f || targetBounds.y <= 0.0f ||
        targetBounds.z <= 0.0f || model.primitives.empty()) return false;
    Vec3 minimum{std::numeric_limits<float>::max(),
        std::numeric_limits<float>::max(), std::numeric_limits<float>::max()};
    Vec3 maximum{std::numeric_limits<float>::lowest(),
        std::numeric_limits<float>::lowest(), std::numeric_limits<float>::lowest()};
    bool foundVertex = false;
    for (const ModelPrimitive3D& primitive : model.primitives) {
        for (const auto& vertex : primitive.mesh.vertices) {
            minimum.x = std::min(minimum.x, vertex.position.x);
            minimum.y = std::min(minimum.y, vertex.position.y);
            minimum.z = std::min(minimum.z, vertex.position.z);
            maximum.x = std::max(maximum.x, vertex.position.x);
            maximum.y = std::max(maximum.y, vertex.position.y);
            maximum.z = std::max(maximum.z, vertex.position.z);
            foundVertex = true;
        }
    }
    if (!foundVertex) return false;
    const Vec3 extent = maximum - minimum;
    if (extent.x <= 1.0e-6f || extent.y <= 1.0e-6f || extent.z <= 1.0e-6f)
        return false;
    const float scale = std::min({targetBounds.x / extent.x,
        targetBounds.y / extent.y, targetBounds.z / extent.z});
    const Vec3 center = (minimum + maximum) * 0.5f;
    for (ModelPrimitive3D& primitive : model.primitives) {
        for (auto& vertex : primitive.mesh.vertices)
            vertex.position = (vertex.position - center) * scale;
    }
    return true;
}

} // namespace yw::assets
