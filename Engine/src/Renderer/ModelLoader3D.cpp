#define CGLTF_IMPLEMENTATION
#include <cgltf.h>
#include <SDL3/SDL.h>
#include <meshoptimizer.h>
#include "mikktspace.h"

#include "YourWorld/Renderer/ModelLoader3D.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <limits>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace yw::renderer {
namespace {

struct MikkMeshContext final {
    std::vector<MeshVertex3D>* corners = nullptr;
};

int mikkGetFaceCount(const SMikkTSpaceContext* context) {
    const auto* mesh = static_cast<const MikkMeshContext*>(context->m_pUserData);
    return mesh != nullptr && mesh->corners != nullptr
        ? static_cast<int>(mesh->corners->size() / 3U) : 0;
}

int mikkGetVerticesOfFace(const SMikkTSpaceContext*, int) {
    return 3;
}

void mikkGetPosition(
    const SMikkTSpaceContext* context, float output[], int face, int vertex) {
    const auto* mesh = static_cast<const MikkMeshContext*>(context->m_pUserData);
    const Vec3& value = (*mesh->corners)[static_cast<std::size_t>(face) * 3U +
                                         static_cast<std::size_t>(vertex)].position;
    output[0] = value.x; output[1] = value.y; output[2] = value.z;
}

void mikkGetNormal(
    const SMikkTSpaceContext* context, float output[], int face, int vertex) {
    const auto* mesh = static_cast<const MikkMeshContext*>(context->m_pUserData);
    const Vec3& value = (*mesh->corners)[static_cast<std::size_t>(face) * 3U +
                                         static_cast<std::size_t>(vertex)].normal;
    output[0] = value.x; output[1] = value.y; output[2] = value.z;
}

void mikkGetTexCoord(
    const SMikkTSpaceContext* context, float output[], int face, int vertex) {
    const auto* mesh = static_cast<const MikkMeshContext*>(context->m_pUserData);
    const Vec2& value = (*mesh->corners)[static_cast<std::size_t>(face) * 3U +
                                         static_cast<std::size_t>(vertex)].uv;
    output[0] = value.x; output[1] = value.y;
}

void mikkSetTangent(
    const SMikkTSpaceContext* context, const float tangent[], float sign,
    int face, int vertex) {
    auto* mesh = static_cast<MikkMeshContext*>(context->m_pUserData);
    MeshVertex3D& output = (*mesh->corners)[static_cast<std::size_t>(face) * 3U +
                                            static_cast<std::size_t>(vertex)];
    output.tangent = Vec3{tangent[0], tangent[1], tangent[2]}.normalized();
    output.tangentSign = sign < 0.0f ? -1.0f : 1.0f;
}

[[nodiscard]] bool generateMikkTangents(
    const std::vector<MeshVertex3D>& sourceCorners,
    std::vector<MeshVertex3D>& outputCorners) {
    if (sourceCorners.empty() || sourceCorners.size() % 3U != 0U ||
        sourceCorners.size() / 3U >
            static_cast<std::size_t>(std::numeric_limits<int>::max())) {
        return false;
    }

    outputCorners = sourceCorners;
    MikkMeshContext mesh{&outputCorners};
    SMikkTSpaceInterface interface{};
    interface.m_getNumFaces = mikkGetFaceCount;
    interface.m_getNumVerticesOfFace = mikkGetVerticesOfFace;
    interface.m_getPosition = mikkGetPosition;
    interface.m_getNormal = mikkGetNormal;
    interface.m_getTexCoord = mikkGetTexCoord;
    interface.m_setTSpaceBasic = mikkSetTangent;
    SMikkTSpaceContext context{};
    context.m_pInterface = &interface;
    context.m_pUserData = &mesh;
    return genTangSpaceDefault(&context) != 0;
}

[[nodiscard]] cgltf_result readSDLFile(
    const cgltf_memory_options*,
    const cgltf_file_options*,
    const char* path,
    cgltf_size* size,
    void** data) {
    if (path == nullptr || size == nullptr || data == nullptr) {
        return cgltf_result_invalid_options;
    }
    *size = 0;
    *data = nullptr;
    std::size_t byteCount = 0;
    void* fileData = SDL_LoadFile(path, &byteCount);
    if (fileData == nullptr) return cgltf_result_file_not_found;
    if (byteCount > std::numeric_limits<cgltf_size>::max()) {
        SDL_free(fileData);
        return cgltf_result_io_error;
    }
    *size = static_cast<cgltf_size>(byteCount);
    *data = fileData;
    return cgltf_result_success;
}

void releaseSDLFile(
    const cgltf_memory_options*,
    const cgltf_file_options*,
    void* data) {
    SDL_free(data);
}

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
        const auto* compressed =
            static_cast<const unsigned char*>(source.buffer->data) + source.offset;
        int result = -1;
        switch (source.mode) {
        case cgltf_meshopt_compression_mode_attributes:
            result = meshopt_decodeVertexBuffer(
                decoded, source.count, source.stride, compressed, source.size);
            break;
        case cgltf_meshopt_compression_mode_triangles:
            result = meshopt_decodeIndexBuffer(
                decoded, source.count, source.stride, compressed, source.size);
            break;
        case cgltf_meshopt_compression_mode_indices:
            result = meshopt_decodeIndexSequence(
                decoded, source.count, source.stride, compressed, source.size);
            break;
        default:
            break;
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
            error = "Unsupported EXT_meshopt_compression filter.";
            return false;
        }
        // cgltf_free owns buffer_view.data; use cgltf's allocator.
        view.data = decoded;
    }
    return true;
}

float linearDeterminant(const float* m) noexcept {
    const float a = m[0], b = m[4], c = m[8];
    const float d = m[1], e = m[5], f = m[9];
    const float g = m[2], h = m[6], i = m[10];
    return a * (e * i - f * h) - b * (d * i - f * g) +
           c * (d * h - e * g);
}

Vec3 transformPoint(const float* m, const Vec3& p) noexcept {
    return {m[0]*p.x + m[4]*p.y + m[8]*p.z + m[12],
            m[1]*p.x + m[5]*p.y + m[9]*p.z + m[13],
            m[2]*p.x + m[6]*p.y + m[10]*p.z + m[14]};
}

Vec3 transformNormal(const float* m, const Vec3& n) noexcept {
    const float a=m[0], b=m[4], c=m[8], d=m[1], e=m[5], f=m[9],
                g=m[2], h=m[6], i=m[10];
    const float c00=e*i-f*h, c01=f*g-d*i, c02=d*h-e*g;
    const float c10=c*h-b*i, c11=a*i-c*g, c12=b*g-a*h;
    const float c20=b*f-c*e, c21=c*d-a*f, c22=a*e-b*d;
    const float determinant=a*c00+b*c01+c*c02;
    if (std::abs(determinant)<1.0e-8f) {
        return Vec3{m[0]*n.x+m[4]*n.y+m[8]*n.z,
                    m[1]*n.x+m[5]*n.y+m[9]*n.z,
                    m[2]*n.x+m[6]*n.y+m[10]*n.z}.normalized();
    }
    const float inv=1.0f/determinant;
    return Vec3{c00*n.x+c01*n.y+c02*n.z,
                c10*n.x+c11*n.y+c12*n.z,
                c20*n.x+c21*n.y+c22*n.z}.operator*(inv).normalized();
}

bool unpackAccessor(
    const cgltf_accessor* accessor,
    cgltf_size requiredComponents,
    std::vector<float>& values) {
    values.clear();
    if (accessor == nullptr) return true;
    if (cgltf_num_components(accessor->type) != requiredComponents ||
        accessor->count > std::numeric_limits<cgltf_size>::max() / requiredComponents) {
        return false;
    }
    const cgltf_size floatCount = accessor->count * requiredComponents;
    if (floatCount > std::numeric_limits<std::size_t>::max() / sizeof(float)) return false;
    values.resize(static_cast<std::size_t>(floatCount));
    return cgltf_accessor_unpack_floats(
        accessor, values.data(), floatCount) == floatCount;
}

[[nodiscard]] Vec3 readVec3(
    const std::vector<float>& values, std::size_t index, Vec3 fallback = {}) noexcept {
    const std::size_t offset = index * 3U;
    if (offset + 2U >= values.size()) return fallback;
    return {values[offset], values[offset + 1U], values[offset + 2U]};
}

[[nodiscard]] Vec2 readVec2(
    const std::vector<float>& values, std::size_t index) noexcept {
    const std::size_t offset = index * 2U;
    if (offset + 1U >= values.size()) return {};
    return {values[offset], values[offset + 1U]};
}

[[nodiscard]] bool readVec4(
    const std::vector<float>& values, std::size_t index, float output[4]) noexcept {
    const std::size_t offset = index * 4U;
    if (offset + 3U >= values.size()) return false;
    for (std::size_t i = 0; i < 4U; ++i) output[i] = values[offset + i];
    return true;
}

std::shared_ptr<const std::vector<std::uint8_t>> decodeDataUri(const std::string& uri) {
    const std::size_t marker=uri.find(";base64,");
    if (uri.rfind("data:",0)!=0 || marker==std::string::npos) return {};
    const std::string alphabet=
        "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    std::array<int,256> table{}; table.fill(-1);
    for (std::size_t i=0;i<alphabet.size();++i)
        table[static_cast<unsigned char>(alphabet[i])]=static_cast<int>(i);
    auto bytes=std::make_shared<std::vector<std::uint8_t>>();
    const std::string payload=uri.substr(marker+8);
    bytes->reserve(payload.size()*3/4);
    std::uint32_t buffer=0; int bits=0;
    for (unsigned char ch:payload) {
        if (ch=='=') break;
        const int value=table[ch];
        if (value<0) {
            if (ch==' ' || ch=='\r' || ch=='\n' || ch=='\t') continue;
            return {};
        }
        buffer=(buffer<<6U)|static_cast<std::uint32_t>(value); bits+=6;
        if (bits>=8) { bits-=8; bytes->push_back(
            static_cast<std::uint8_t>((buffer>>bits)&0xffU)); }
    }
    return bytes->empty()?nullptr:bytes;
}

TextureSource3D makeTextureSource(
    const cgltf_texture_view& view, const std::filesystem::path& directory) {
    TextureSource3D result;
    if (!view.texture) return result;
    // Prefer the standard glTF fallback; use EXT_texture_webp only when no
    // baseline image is supplied. BasisU/KTX2 remains an explicit unsupported format.
    const cgltf_image* imageSource = view.texture->image != nullptr
        ? view.texture->image : view.texture->webp_image;
    if (imageSource == nullptr) return result;
    const cgltf_image& image = *imageSource;
    if (image.buffer_view && image.buffer_view->buffer &&
        image.buffer_view->buffer->data) {
        const auto* begin=static_cast<const std::uint8_t*>(
            image.buffer_view->buffer->data)+image.buffer_view->offset;
        result.encodedBytes=std::make_shared<const std::vector<std::uint8_t>>(
            begin,begin+image.buffer_view->size);
    } else if (image.uri) {
        const std::string uri(image.uri);
        if (uri.rfind("data:",0)==0) {
            result.encodedBytes=decodeDataUri(uri);
        } else {
            // glTF stores URI-escaped paths; decode percent escapes before
            // resolving the path against the model's directory.
            std::string decoded;
            decoded.reserve(uri.size());
            const auto hex=[](char ch) noexcept -> int {
                if (ch>='0' && ch<='9') return ch-'0';
                if (ch>='a' && ch<='f') return ch-'a'+10;
                if (ch>='A' && ch<='F') return ch-'A'+10;
                return -1;
            };
            for (std::size_t i=0;i<uri.size();++i) {
                if (uri[i]=='%' && i+2<uri.size()) {
                    const int high=hex(uri[i+1]), low=hex(uri[i+2]);
                    if (high>=0 && low>=0) {
                        decoded.push_back(static_cast<char>((high<<4)|low));
                        i+=2;
                        continue;
                    }
                }
                decoded.push_back(uri[i]);
            }
            result.path=(directory/std::filesystem::path(decoded)).lexically_normal().string();
        }
    }
    return result;
}

[[nodiscard]] TextureTransform3D readTextureTransform(
    const cgltf_texture_view& view) noexcept {
    TextureTransform3D result;
    if (!view.has_transform) return result;
    result.offset = {view.transform.offset[0], view.transform.offset[1]};
    result.scale = {view.transform.scale[0], view.transform.scale[1]};
    result.rotation = view.transform.rotation;
    return result;
}

[[nodiscard]] bool supportsTextureView(const cgltf_texture_view& view) noexcept {
    const cgltf_int texcoord = view.has_transform && view.transform.has_texcoord
        ? view.transform.texcoord : view.texcoord;
    const bool hasSupportedImage = view.texture == nullptr ||
        view.texture->image != nullptr || view.texture->webp_image != nullptr;
    return texcoord == 0 && hasSupportedImage;
}

[[nodiscard]] const char* unsupportedGLTFFeature(const cgltf_data* data) noexcept {
    for (cgltf_size meshIndex = 0; meshIndex < data->meshes_count; ++meshIndex) {
        const cgltf_mesh& mesh = data->meshes[meshIndex];
        for (cgltf_size primitiveIndex = 0; primitiveIndex < mesh.primitives_count; ++primitiveIndex) {
            const cgltf_primitive& primitive = mesh.primitives[primitiveIndex];
            if (primitive.has_draco_mesh_compression) {
                return "KHR_draco_mesh_compression is not supported by the current glTF importer.";
            }
            if (primitive.mappings_count != 0) {
                return "KHR_materials_variants is not supported by the current glTF importer.";
            }
        }
    }
    for (cgltf_size i = 0; i < data->materials_count; ++i) {
        const cgltf_material& material = data->materials[i];
        if (material.has_pbr_specular_glossiness || material.has_clearcoat ||
            material.has_specular || material.has_sheen || material.has_volume ||
            material.has_iridescence || material.has_diffuse_transmission ||
            material.has_anisotropy || material.has_dispersion) {
            return "The glTF material uses a KHR_materials extension not supported by the current PBR renderer.";
        }
    }
    for (cgltf_size i = 0; i < data->nodes_count; ++i) {
        if (data->nodes[i].skin != nullptr) {
            return "glTF skinning is not supported by the current model renderer.";
        }
        if (data->nodes[i].has_mesh_gpu_instancing) {
            return "EXT_mesh_gpu_instancing is not supported by the current model renderer.";
        }
    }
    for (cgltf_size meshIndex = 0; meshIndex < data->meshes_count; ++meshIndex) {
        const cgltf_mesh& mesh = data->meshes[meshIndex];
        for (cgltf_size primitiveIndex = 0; primitiveIndex < mesh.primitives_count; ++primitiveIndex) {
            if (mesh.primitives[primitiveIndex].targets_count != 0) {
                return "glTF morph targets are not supported by the current model renderer.";
            }
        }
    }
    if (data->animations_count != 0) {
        return "glTF animations are not supported by the current model renderer.";
    }
    const auto isSupportedRequiredExtension = [](const char* extension) {
        return extension != nullptr &&
            (std::strcmp(extension, "KHR_texture_transform") == 0 ||
             std::strcmp(extension, "KHR_materials_transmission") == 0 ||
             std::strcmp(extension, "KHR_materials_ior") == 0 ||
             std::strcmp(extension, "KHR_materials_emissive_strength") == 0 ||
             std::strcmp(extension, "KHR_materials_unlit") == 0 ||
             std::strcmp(extension, "EXT_meshopt_compression") == 0 ||
             std::strcmp(extension, "EXT_texture_webp") == 0);
    };
    for (cgltf_size i = 0; i < data->extensions_required_count; ++i) {
        if (!isSupportedRequiredExtension(data->extensions_required[i])) {
            return "The glTF file requires an extension not supported by the current importer.";
        }
    }
    return nullptr;
}

std::uint32_t materialIndexFor(
    const cgltf_data* data, const cgltf_material* material) noexcept {
    // Slot zero is the glTF default material used by primitives without an
    // explicit material reference. Authored glTF materials are offset by one.
    if (!material) return 0;
    for (cgltf_size i=0;i<data->materials_count;++i)
        if (&data->materials[i]==material)
            return static_cast<std::uint32_t>(i + 1);
    return 0;
}

bool appendMaterials(const cgltf_data* data,const std::filesystem::path& directory,
                     Mesh3D& mesh) {
    Material3D defaultMaterial;
    defaultMaterial.baseColor={1,1,1};
    defaultMaterial.baseColorAlpha=1.0f;
    defaultMaterial.roughness=1.0f;
    defaultMaterial.metallic=1.0f;
    mesh.materials.push_back(std::move(defaultMaterial));
    mesh.materials.reserve(data->materials_count + 1);
    for (cgltf_size i=0;i<data->materials_count;++i) {
        const cgltf_material& src=data->materials[i];
        Material3D dst;
        dst.baseColor={1,1,1}; dst.roughness=1; dst.metallic=1;
        if (src.has_pbr_metallic_roughness) {
            const auto& p=src.pbr_metallic_roughness;
            if (!supportsTextureView(p.base_color_texture) ||
                !supportsTextureView(p.metallic_roughness_texture)) return false;
            dst.baseColor={p.base_color_factor[0],p.base_color_factor[1],p.base_color_factor[2]};
            dst.baseColorAlpha=p.base_color_factor[3];
            dst.roughness=p.roughness_factor; dst.metallic=p.metallic_factor;
            dst.baseColorTexture=makeTextureSource(p.base_color_texture,directory);
            dst.baseColorTextureTransform=readTextureTransform(p.base_color_texture);
            dst.metallicRoughnessTexture=makeTextureSource(p.metallic_roughness_texture,directory);
            dst.metallicRoughnessTextureTransform=readTextureTransform(p.metallic_roughness_texture);
        }
        if (!supportsTextureView(src.normal_texture) ||
            !supportsTextureView(src.occlusion_texture) ||
            !supportsTextureView(src.emissive_texture)) return false;
        dst.normalTexture=makeTextureSource(src.normal_texture,directory);
        dst.normalTextureTransform=readTextureTransform(src.normal_texture);
        if (!dst.normalTexture.empty()) dst.normalScale=src.normal_texture.scale;
        dst.occlusionTexture=makeTextureSource(src.occlusion_texture,directory);
        dst.occlusionTextureTransform=readTextureTransform(src.occlusion_texture);
        if (!dst.occlusionTexture.empty()) dst.occlusionStrength=src.occlusion_texture.scale;
        dst.emissiveTexture=makeTextureSource(src.emissive_texture,directory);
        dst.emissiveTextureTransform=readTextureTransform(src.emissive_texture);
        dst.emissiveFactor={src.emissive_factor[0],src.emissive_factor[1],src.emissive_factor[2]};
        if (src.has_emissive_strength) dst.emissiveStrength=src.emissive_strength.emissive_strength;
        dst.alphaCutoff=src.alpha_cutoff; dst.doubleSided=src.double_sided; dst.unlit=src.unlit;
        if (src.has_transmission) dst.transmission=src.transmission.transmission_factor;
        if (src.has_ior) dst.ior=src.ior.ior;
        if (src.alpha_mode==cgltf_alpha_mode_mask) dst.alphaMode=MaterialAlphaMode3D::Mask;
        else if (src.alpha_mode==cgltf_alpha_mode_blend) dst.alphaMode=MaterialAlphaMode3D::Blend;
        // KHR_materials_transmission uses an opaque alpha mode by default.
        // Route transmitted surfaces through the transparent PBR pipeline.
        if (dst.transmission > 0.0f && dst.alphaMode == MaterialAlphaMode3D::Opaque) {
            dst.alphaMode = MaterialAlphaMode3D::Blend;
        }
        mesh.materials.push_back(std::move(dst));
    }
    return true;
}

bool appendPrimitive(const cgltf_data* data,const cgltf_primitive& primitive,
                     const float* world,Mesh3D& output) {
    if (primitive.has_draco_mesh_compression) return false;
    if (primitive.type!=cgltf_primitive_type_triangles &&
        primitive.type!=cgltf_primitive_type_triangle_strip &&
        primitive.type!=cgltf_primitive_type_triangle_fan) return true;

    const cgltf_accessor *positions=nullptr,*normals=nullptr,*uvs=nullptr,*tangents=nullptr;
    for (cgltf_size i=0;i<primitive.attributes_count;++i) {
        const auto& attr=primitive.attributes[i];
        if (attr.index!=0) continue;
        switch(attr.type) {
            case cgltf_attribute_type_position: positions=attr.data; break;
            case cgltf_attribute_type_normal: normals=attr.data; break;
            case cgltf_attribute_type_texcoord: uvs=attr.data; break;
            case cgltf_attribute_type_tangent: tangents=attr.data; break;
            default: break;
        }
    }
    constexpr cgltf_size maxVertexIndex =
        static_cast<cgltf_size>(std::numeric_limits<std::uint32_t>::max());
    if (!positions || positions->count < 3 || positions->count > maxVertexIndex ||
        output.vertices.size() > static_cast<std::size_t>(
            maxVertexIndex - positions->count)) {
        return false;
    }
    if ((normals && normals->count != positions->count) ||
        (uvs && uvs->count != positions->count) ||
        (tangents && tangents->count != positions->count)) {
        return false;
    }

    // cgltf_accessor_read_float does not expand sparse accessors. Unpack each
    // attribute once so sparse, interleaved and normalized accessors all work.
    std::vector<float> positionValues, normalValues, uvValues, tangentValues;
    if (!unpackAccessor(positions, 3, positionValues) ||
        !unpackAccessor(normals, 3, normalValues) ||
        !unpackAccessor(uvs, 2, uvValues) ||
        !unpackAccessor(tangents, 4, tangentValues)) {
        return false;
    }

    const std::uint32_t base=static_cast<std::uint32_t>(output.vertices.size());
    const std::size_t firstVertex=output.vertices.size();
    // Tangent handedness flips under a mirrored glTF node transform.
    const float nodeHandedness = linearDeterminant(world) < 0.0f ? -1.0f : 1.0f;
    output.vertices.reserve(firstVertex+positions->count);
    for (cgltf_size i=0;i<positions->count;++i) {
        MeshVertex3D v;
        v.position=transformPoint(world,readVec3(positionValues,i));
        v.normal=normals?transformNormal(world,readVec3(normalValues,i)):Vec3{};
        v.uv=readVec2(uvValues,i);
        v.tangent={};
        if (tangents) {
            float t[4]{1,0,0,1};
            if (readVec4(tangentValues, i, t)) {
                v.tangent=Vec3{world[0]*t[0]+world[4]*t[1]+world[8]*t[2],
                               world[1]*t[0]+world[5]*t[1]+world[9]*t[2],
                               world[2]*t[0]+world[6]*t[1]+world[10]*t[2]}.normalized();
                v.tangentSign=t[3] * nodeHandedness;
            }
        }
        output.vertices.push_back(v);
    }

    const cgltf_size count=primitive.indices?primitive.indices->count:positions->count;
    if (count > maxVertexIndex) return false;
    const std::uint64_t maximumNewIndices =
        primitive.type == cgltf_primitive_type_triangles
            ? static_cast<std::uint64_t>(count)
            : (count > 2 ? static_cast<std::uint64_t>(count - 2) * 3ULL : 0ULL);
    const std::uint64_t currentIndexCount =
        static_cast<std::uint64_t>(output.indices.size());
    if (currentIndexCount + maximumNewIndices >
        std::numeric_limits<std::uint32_t>::max()) {
        return false;
    }
    std::vector<std::uint32_t> indices; indices.reserve(count);
    std::vector<float> sparseIndexValues;
    if (primitive.indices != nullptr && primitive.indices->is_sparse) {
        // Sparse index accessors are uncommon but valid in glTF. cgltf's float
        // unpacker expands sparse values; reject values outside exact float
        // integer precision rather than silently corrupting a large index.
        if (!unpackAccessor(primitive.indices, 1, sparseIndexValues)) return false;
    }
    for (cgltf_size i=0;i<count;++i) {
        cgltf_size index = i;
        if (primitive.indices != nullptr) {
            if (primitive.indices->is_sparse) {
                const float value = sparseIndexValues[static_cast<std::size_t>(i)];
                if (!std::isfinite(value) || value < 0.0f ||
                    value > 16777216.0f || std::floor(value) != value) {
                    return false;
                }
                index = static_cast<cgltf_size>(value);
            } else {
                index = cgltf_accessor_read_index(primitive.indices, i);
            }
        }
        if (index>=positions->count) return false;
        indices.push_back(static_cast<std::uint32_t>(index));
    }

    MeshSubmesh3D sub;
    sub.firstIndex=static_cast<std::uint32_t>(output.indices.size());
    sub.materialIndex=materialIndexFor(data,primitive.material);
    auto tri=[&](std::uint32_t a,std::uint32_t b,std::uint32_t c) {
        if (a==b || b==c || a==c) return;
        output.indices.push_back(base+a); output.indices.push_back(base+b);
        output.indices.push_back(base+c);
    };
    if (primitive.type==cgltf_primitive_type_triangles) {
        if (indices.size()%3!=0) return false;
        for (std::size_t i=0;i+2<indices.size();i+=3) tri(indices[i],indices[i+1],indices[i+2]);
    } else if (primitive.type==cgltf_primitive_type_triangle_strip) {
        for (std::size_t i=2;i<indices.size();++i)
            if ((i&1U)==0) tri(indices[i-2],indices[i-1],indices[i]);
            else tri(indices[i-1],indices[i-2],indices[i]);
    } else {
        for (std::size_t i=2;i<indices.size();++i) tri(indices[0],indices[i-1],indices[i]);
    }
    sub.indexCount=static_cast<std::uint32_t>(output.indices.size())-sub.firstIndex;
    if (sub.indexCount==0) return true;
    output.submeshes.push_back(sub);

    if (!normals) {
        std::vector<Vec3> normalSum(positions->count);
        for (std::size_t index = sub.firstIndex;
             index < static_cast<std::size_t>(sub.firstIndex) + sub.indexCount;
             index += 3U) {
            const std::uint32_t ia = output.indices[index] - base;
            const std::uint32_t ib = output.indices[index + 1U] - base;
            const std::uint32_t ic = output.indices[index + 2U] - base;
            const Vec3 edge1 = output.vertices[firstVertex + ib].position -
                               output.vertices[firstVertex + ia].position;
            const Vec3 edge2 = output.vertices[firstVertex + ic].position -
                               output.vertices[firstVertex + ia].position;
            const Vec3 faceNormal = cross(edge1, edge2);
            normalSum[ia] += faceNormal;
            normalSum[ib] += faceNormal;
            normalSum[ic] += faceNormal;
        }
        for (std::size_t index = 0; index < positions->count; ++index) {
            Vec3 normal = normalSum[index].normalized();
            if (normal.lengthSquared() <= 1.0e-8f) normal = {0.0f, 1.0f, 0.0f};
            output.vertices[firstVertex + index].normal = normal;
        }
    }

    if (!tangents) {
        // MikkTSpace returns one tangent for every triangle corner. Preserve that
        // unindexed result by expanding this primitive's corners rather than
        // averaging tangent frames back into the old shared vertex indices.
        std::vector<MeshVertex3D> sourceCorners;
        sourceCorners.reserve(sub.indexCount);
        for (std::size_t index = sub.firstIndex;
             index < static_cast<std::size_t>(sub.firstIndex) + sub.indexCount;
             ++index) {
            sourceCorners.push_back(output.vertices[output.indices[index]]);
        }

        std::vector<MeshVertex3D> generatedCorners;
        const bool generated = generateMikkTangents(sourceCorners, generatedCorners);
        if (!generated) {
            generatedCorners = sourceCorners;
            // Degenerate UV sets have no mathematically valid tangent frame.
            // Keep the mesh renderable with a deterministic orthogonal fallback.
            for (MeshVertex3D& vertex : generatedCorners) {
                const Vec3 normal = vertex.normal.normalized();
                const Vec3 helper = std::abs(normal.y) < 0.999f
                    ? Vec3{0.0f, 1.0f, 0.0f} : Vec3{1.0f, 0.0f, 0.0f};
                vertex.tangent = cross(helper, normal).normalized();
                if (vertex.tangent.lengthSquared() <= 1.0e-8f) {
                    vertex.tangent = {1.0f, 0.0f, 0.0f};
                }
                vertex.tangentSign = 1.0f;
            }
        }

        // The current primitive's original vertices were appended immediately
        // before this stage and are not shared with earlier primitives. Replace
        // that range instead of keeping unused duplicates in the final mesh.
        // Tangent discontinuities remain split because each corner has its own
        // vertex, while simple one-triangle primitives still contain 3 vertices.
        if (firstVertex > output.vertices.size() ||
            output.vertices.size() - firstVertex != positions->count) {
            return false;
        }
        const std::uint64_t firstExpandedVertex = firstVertex;
        if (firstExpandedVertex + generatedCorners.size() >
            std::numeric_limits<std::uint32_t>::max()) {
            return false;
        }
        output.vertices.resize(firstVertex);
        output.vertices.insert(
            output.vertices.end(), generatedCorners.begin(), generatedCorners.end());
        for (std::size_t corner = 0; corner < generatedCorners.size(); ++corner) {
            output.indices[static_cast<std::size_t>(sub.firstIndex) + corner] =
                static_cast<std::uint32_t>(firstExpandedVertex + corner);
        }
    }
    return true;
}

bool appendNode(const cgltf_data* data,const cgltf_node* node,Mesh3D& output) {
    if (!node) return true;
    float world[16]{};
    cgltf_node_transform_world(node, world);
    if (node->mesh) {
        const std::string partName = node->name != nullptr && node->name[0] != '\0'
            ? node->name
            : (node->mesh->name != nullptr ? node->mesh->name : "");
        for (cgltf_size i = 0; i < node->mesh->primitives_count; ++i) {
            const cgltf_primitive& primitive = node->mesh->primitives[i];
            const std::size_t previousSubmeshCount = output.submeshes.size();
            if (!appendPrimitive(data, primitive, world, output)) return false;
            if (output.submeshes.size() > previousSubmeshCount) {
                MeshSubmesh3D& submesh = output.submeshes.back();
                submesh.name = partName;
                if (primitive.material != nullptr && primitive.material->name != nullptr) {
                    submesh.materialName = primitive.material->name;
                }
            }
        }
    }
    for (cgltf_size i = 0; i < node->children_count; ++i) {
        if (!appendNode(data, node->children[i], output)) return false;
    }
    return true;
}

} // namespace

bool loadGLTF3D(const std::string& path,Mesh3D& output,std::string* errorMessage) noexcept {
    auto fail=[&](const char* message) {
        if (errorMessage) *errorMessage=message;
        output={}; return false;
    };
    try {
        cgltf_options options{};
        // SDL_LoadFile uses SDL's platform asset I/O, including Android APK assets.
        // cgltf reuses these callbacks for the source document and external buffers.
        options.file.read = &readSDLFile;
        options.file.release = &releaseSDLFile;
        cgltf_data* data=nullptr;
        if (cgltf_parse_file(&options,path.c_str(),&data)!=cgltf_result_success || !data) {
            if (data) cgltf_free(data);
            return fail("Could not parse glTF/GLB file.");
        }
        struct Guard { cgltf_data* p; ~Guard(){ if(p) cgltf_free(p); } } guard{data};
        if (const char* unsupported = unsupportedGLTFFeature(data)) return fail(unsupported);
        if (cgltf_load_buffers(&options,data,path.c_str())!=cgltf_result_success)
            return fail("Could not load glTF buffer data.");
        std::string meshoptError;
        if (!decodeMeshoptViews(*data, meshoptError)) return fail(meshoptError.c_str());
        if (cgltf_validate(data)!=cgltf_result_success)
            return fail("glTF validation failed.");

        Mesh3D loaded;
        if (!appendMaterials(data, std::filesystem::path(path).parent_path(), loaded)) {
            return fail("glTF material uses an unsupported texture source or UV set; standard images with TEXCOORD_0 are required.");
        }
        const cgltf_scene* scene=data->scene;
        if (!scene && data->scenes_count) scene=&data->scenes[0];
        bool ok=true;
        if (scene) {
            for (cgltf_size i=0;i<scene->nodes_count;++i)
                if (!appendNode(data,scene->nodes[i],loaded)) { ok=false; break; }
        } else {
            for (cgltf_size i=0;i<data->nodes_count;++i)
                if (!data->nodes[i].parent && !appendNode(data,&data->nodes[i],loaded)) {
                    ok=false; break;
                }
        }
        if (!ok || !loaded.isValid())
            return fail("The glTF scene contains unsupported or invalid geometry.");
        output=std::move(loaded);
        if (errorMessage) errorMessage->clear();
        return true;
    } catch (...) {
        return fail("Unexpected error while loading glTF/GLB file.");
    }
}

} // namespace yw::renderer
