#include "YourWorld/Renderer/ModelLoader3D.hpp"

#include <meshoptimizer.h>

#include <array>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

namespace {

[[nodiscard]] std::string base64Encode(const std::vector<std::uint8_t>& bytes) {
    constexpr char alphabet[] =
        "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    std::string output;
    output.reserve((bytes.size() + 2U) / 3U * 4U);
    for (std::size_t i = 0; i < bytes.size(); i += 3U) {
        const std::uint32_t a = bytes[i];
        const std::uint32_t b = i + 1U < bytes.size() ? bytes[i + 1U] : 0U;
        const std::uint32_t c = i + 2U < bytes.size() ? bytes[i + 2U] : 0U;
        const std::uint32_t value = (a << 16U) | (b << 8U) | c;
        output.push_back(alphabet[(value >> 18U) & 0x3FU]);
        output.push_back(alphabet[(value >> 12U) & 0x3FU]);
        output.push_back(i + 1U < bytes.size() ? alphabet[(value >> 6U) & 0x3FU] : '=');
        output.push_back(i + 2U < bytes.size() ? alphabet[value & 0x3FU] : '=');
    }
    return output;
}

template <typename T>
void appendBytes(std::vector<std::uint8_t>& output, const T& values) {
    const auto* begin = reinterpret_cast<const std::uint8_t*>(values.data());
    output.insert(output.end(), begin, begin + sizeof(typename T::value_type) * values.size());
}

[[nodiscard]] bool near(float lhs, float rhs, float epsilon = 1.0e-4f) {
    return std::abs(lhs - rhs) <= epsilon;
}

} // namespace

int main() {
    using namespace yw::renderer;

    // Exercise sparse POSITION and sparse index accessors alongside regular
    // normal/UV buffers. Sparse values are embedded in the same data URI.
    std::vector<std::uint8_t> binary;
    const std::array<std::uint8_t, 1> sparsePositionIndex{1};
    const std::array<std::uint8_t, 3> paddingA{0, 0, 0};
    const std::array<float, 3> sparsePositionValue{1.0f, 0.0f, 0.0f};
    const std::array<float, 9> normals{
        0.0f, 0.0f, 1.0f,
        0.0f, 0.0f, 1.0f,
        0.0f, 0.0f, 1.0f
    };
    const std::array<float, 6> uvs{0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 1.0f};
    const std::array<std::uint8_t, 3> sparseIndexOffsets{0, 1, 2};
    const std::array<std::uint8_t, 1> paddingB{0};
    const std::array<std::uint16_t, 3> sparseTriangleValues{0, 1, 2};
    appendBytes(binary, sparsePositionIndex);
    appendBytes(binary, paddingA);
    appendBytes(binary, sparsePositionValue);
    appendBytes(binary, normals);
    appendBytes(binary, uvs);
    appendBytes(binary, sparseIndexOffsets);
    appendBytes(binary, paddingB);
    appendBytes(binary, sparseTriangleValues);

    const std::filesystem::path path =
        std::filesystem::temp_directory_path() / "WorldEngineModelLoader3DTest.gltf";
    const std::string json =
        std::string("{")
        + "\"asset\":{\"version\":\"2.0\"},"
        + "\"extensionsUsed\":[\"KHR_materials_transmission\",\"KHR_materials_ior\",\"KHR_texture_transform\"],"
        + "\"buffers\":[{\"byteLength\":86,\"uri\":\"data:application/octet-stream;base64,"
        + base64Encode(binary) + "\"}],"
        + "\"bufferViews\":["
        + "{\"buffer\":0,\"byteOffset\":0,\"byteLength\":1},"
        + "{\"buffer\":0,\"byteOffset\":4,\"byteLength\":12},"
        + "{\"buffer\":0,\"byteOffset\":16,\"byteLength\":36},"
        + "{\"buffer\":0,\"byteOffset\":52,\"byteLength\":24},"
        + "{\"buffer\":0,\"byteOffset\":76,\"byteLength\":3},"
        + "{\"buffer\":0,\"byteOffset\":80,\"byteLength\":6}],"
        + "\"accessors\":["
        + "{\"componentType\":5126,\"count\":3,\"type\":\"VEC3\","
        + "\"sparse\":{\"count\":1,\"indices\":{\"bufferView\":0,\"componentType\":5121},"
        + "\"values\":{\"bufferView\":1}}},"
        + "{\"bufferView\":2,\"componentType\":5126,\"count\":3,\"type\":\"VEC3\"},"
        + "{\"bufferView\":3,\"componentType\":5126,\"count\":3,\"type\":\"VEC2\"},"
        + "{\"componentType\":5123,\"count\":3,\"type\":\"SCALAR\","
        + "\"sparse\":{\"count\":3,\"indices\":{\"bufferView\":4,\"componentType\":5121},"
        + "\"values\":{\"bufferView\":5}}}],"
        + "\"images\":[{\"uri\":\"test-texture.png\"}],"
        + "\"textures\":[{\"source\":0}],"
        + "\"materials\":[{\"name\":\"TestMaterial\",\"pbrMetallicRoughness\":{"
        + "\"baseColorTexture\":{\"index\":0,\"extensions\":{\"KHR_texture_transform\":{"
        + "\"offset\":[0.25,0.5],\"rotation\":1.57079632679,\"scale\":[2.0,3.0],\"texCoord\":0}}},"
        + "\"baseColorFactor\":[0.8,0.2,0.1,0.65],"
        + "\"metallicFactor\":0.25,\"roughnessFactor\":0.5},"
        + "\"emissiveFactor\":[0.1,0.2,0.3],\"alphaMode\":\"OPAQUE\","
        + "\"extensions\":{\"KHR_materials_transmission\":{\"transmissionFactor\":0.8},"
        + "\"KHR_materials_ior\":{\"ior\":1.33}},"
        + "\"doubleSided\":true}],"
        + "\"meshes\":[{\"name\":\"TestMesh\",\"primitives\":[{\"attributes\":{"
        + "\"POSITION\":0,\"NORMAL\":1,\"TEXCOORD_0\":2},"
        + "\"indices\":3,\"material\":0}]}],"
        + "\"nodes\":[{\"mesh\":0,\"translation\":[2,3,4]}],"
        + "\"scenes\":[{\"nodes\":[0]}],\"scene\":0"
        + "}";

    {
        std::ofstream file(path, std::ios::binary);
        if (!file || !file.write(json.data(), static_cast<std::streamsize>(json.size()))) {
            std::cerr << "Could not create glTF loader test fixture.\n";
            return 1;
        }
    }

    Mesh3D mesh;
    std::string error;
    const bool loaded = loadGLTF3D(path.string(), mesh, &error);
    std::error_code removeError;
    std::filesystem::remove(path, removeError);

    if (!loaded) {
        std::cerr << "glTF import failed: " << error << '\n';
        return 1;
    }
    if (!mesh.isValid() || mesh.vertices.size() != 3 || mesh.indices.size() != 3 ||
        mesh.submeshes.size() != 1 || mesh.materials.size() != 2) {
        std::cerr << "glTF geometry, submesh or default material layout is invalid.\n";
        return 1;
    }

    const MeshSubmesh3D& submesh = mesh.submeshes.front();
    const Material3D& material = mesh.materials[submesh.materialIndex];
    if (submesh.materialIndex != 1 || submesh.indexCount != 3 ||
        submesh.name != "TestMesh" || submesh.materialName != "TestMaterial" ||
        material.alphaMode != MaterialAlphaMode3D::Blend ||
        !material.doubleSided ||
        !near(material.baseColor.x, 0.8f) ||
        !near(material.baseColor.y, 0.2f) ||
        !near(material.baseColorAlpha, 0.65f) ||
        !near(material.metallic, 0.25f) ||
        !near(material.roughness, 0.5f) ||
        !near(material.emissiveFactor.z, 0.3f) ||
        !near(material.transmission, 0.8f) ||
        !near(material.ior, 1.33f) ||
        !near(material.baseColorTextureTransform.offset.x, 0.25f) ||
        !near(material.baseColorTextureTransform.offset.y, 0.5f) ||
        !near(material.baseColorTextureTransform.scale.x, 2.0f) ||
        !near(material.baseColorTextureTransform.scale.y, 3.0f) ||
        !near(material.baseColorTextureTransform.rotation, 1.57079632679f)) {
        std::cerr << "glTF material properties were not imported correctly.\n";
        return 1;
    }

    const MeshVertex3D& first = mesh.vertices.front();
    if (!near(first.position.x, 2.0f) ||
        !near(first.position.y, 3.0f) ||
        !near(first.position.z, 4.0f) ||
        !near(first.normal.z, 1.0f) ||
        !near(mesh.vertices[1].position.x, 3.0f)) {
        std::cerr << "glTF node transform or normal import failed.\n";
        return 1;
    }

    Mesh3D invalidMaterial = mesh;
    invalidMaterial.submeshes[0].materialIndex = 99;
    Mesh3D incompleteRanges = mesh;
    incompleteRanges.submeshes[0].firstIndex = 1;
    if (invalidMaterial.isValid() || incompleteRanges.isValid()) {
        std::cerr << "Mesh3D accepted an invalid submesh or material range.\n";
        return 1;
    }

    // Selecting a UV channel not stored in MeshVertex3D must fail explicitly.
    std::string unsupportedUvJson = json;
    const std::string texCoordZero = "\"texCoord\":0";
    const std::size_t texCoordPosition = unsupportedUvJson.find(texCoordZero);
    if (texCoordPosition == std::string::npos) {
        std::cerr << "Could not locate texture transform UV set in fixture.\n";
        return 1;
    }
    unsupportedUvJson.replace(texCoordPosition, texCoordZero.size(), "\"texCoord\":1");
    {
        std::ofstream file(path, std::ios::binary);
        if (!file || !file.write(unsupportedUvJson.data(),
            static_cast<std::streamsize>(unsupportedUvJson.size()))) {
            std::cerr << "Could not write unsupported UV fixture.\n";
            return 1;
        }
    }
    Mesh3D unsupportedUvMesh;
    if (loadGLTF3D(path.string(), unsupportedUvMesh, &error) ||
        error.find("TEXCOORD_0") == std::string::npos) {
        std::cerr << "glTF importer accepted an unsupported texture UV set.\n";
        return 1;
    }
    std::filesystem::remove(path, removeError);

    // Unsupported compressed geometry must fail before attempting to decode buffers.
    const std::string dracoJson =
        "{\"asset\":{\"version\":\"2.0\"},"
        "\"extensionsUsed\":[\"KHR_draco_mesh_compression\"],"
        "\"buffers\":[{\"byteLength\":1,\"uri\":\"data:application/octet-stream;base64,AA==\"}],"
        "\"bufferViews\":[{\"buffer\":0,\"byteLength\":1}],"
        "\"accessors\":[{\"bufferView\":0,\"componentType\":5126,\"count\":1,\"type\":\"VEC3\"}],"
        "\"meshes\":[{\"primitives\":[{\"attributes\":{\"POSITION\":0},"
        "\"extensions\":{\"KHR_draco_mesh_compression\":{\"bufferView\":0,"
        "\"attributes\":{\"POSITION\":0}}}}]}]}";
    {
        std::ofstream file(path, std::ios::binary);
        if (!file || !file.write(dracoJson.data(),
            static_cast<std::streamsize>(dracoJson.size()))) {
            std::cerr << "Could not write Draco rejection fixture.\n";
            return 1;
        }
    }
    Mesh3D dracoMesh;
    if (loadGLTF3D(path.string(), dracoMesh, &error) ||
        error.find("KHR_draco_mesh_compression") == std::string::npos) {
        std::cerr << "glTF importer did not report unsupported Draco compression.\n";
        return 1;
    }
    std::filesystem::remove(path, removeError);


    // WebP-only textures selected through EXT_texture_webp must remain usable
    // by the renderer's WebP fallback decoder.
    std::string webpJson = json;
    const auto replaceOnce = [](std::string& value, const std::string& from,
        const std::string& to) {
        const std::size_t position = value.find(from);
        if (position == std::string::npos) return false;
        value.replace(position, from.size(), to);
        return true;
    };
    if (!replaceOnce(webpJson, "\"test-texture.png\"", "\"test-texture.webp\"") ||
        !replaceOnce(webpJson, "\"textures\":[{\"source\":0}]",
            "\"textures\":[{\"extensions\":{\"EXT_texture_webp\":{\"source\":0}}}]") ||
        !replaceOnce(webpJson, "\"KHR_texture_transform\"],",
            "\"KHR_texture_transform\",\"EXT_texture_webp\"],") ||
        !replaceOnce(webpJson, "\"extensionsUsed\":[",
            "\"extensionsRequired\":[\"EXT_texture_webp\"],\"extensionsUsed\":[") ) {
        std::cerr << "Could not create WebP texture fixture.\\n";
        return 1;
    }
    {
        std::ofstream file(path, std::ios::binary);
        if (!file || !file.write(webpJson.data(),
            static_cast<std::streamsize>(webpJson.size()))) {
            std::cerr << "Could not write WebP texture fixture.\\n";
            return 1;
        }
    }
    Mesh3D webpMesh;
    if (!loadGLTF3D(path.string(), webpMesh, &error) ||
        webpMesh.materials.size() != 2 ||
        webpMesh.materials[1].baseColorTexture.path.find("test-texture.webp") == std::string::npos) {
        std::cerr << "EXT_texture_webp texture source was not imported. "
                  << error << '\\n';
        return 1;
    }

    // Encode a minimal vertex buffer and verify EXT_meshopt_compression is
    // decoded before the ordinary cgltf accessor unpacking stage.
    const std::array<float, 9> meshoptPositions{
        0.0f, 0.0f, 0.0f,
        1.0f, 0.0f, 0.0f,
        0.0f, 1.0f, 0.0f
    };
    const std::size_t meshoptBound = meshopt_encodeVertexBufferBound(3, 12);
    std::vector<std::uint8_t> meshoptBuffer(meshoptBound);
    const std::size_t meshoptSize = meshopt_encodeVertexBuffer(
        meshoptBuffer.data(), meshoptBuffer.size(),
        meshoptPositions.data(), 3, 12);
    if (meshoptSize == 0) {
        std::cerr << "Could not encode meshopt regression fixture.\\n";
        return 1;
    }
    meshoptBuffer.resize(meshoptSize);
    const std::size_t compressedOffset = meshoptBuffer.size();
    appendBytes(meshoptBuffer, meshoptPositions);
    const std::string meshoptJson =
        std::string("{")
        + "\"asset\":{\"version\":\"2.0\"},"
        + "\"extensionsUsed\":[\"EXT_meshopt_compression\"],"
        + "\"extensionsRequired\":[\"EXT_meshopt_compression\"],"
        + "\"buffers\":[{\"byteLength\":" + std::to_string(meshoptBuffer.size())
        + ",\"uri\":\"data:application/octet-stream;base64,"
        + base64Encode(meshoptBuffer) + "\"}],"
        + "\"bufferViews\":[{\"buffer\":0,\"byteOffset\":"
        + std::to_string(compressedOffset) + ",\"byteLength\":36,"
        + "\"extensions\":{\"EXT_meshopt_compression\":{\"buffer\":0,"
        + "\"byteOffset\":0,\"byteLength\":" + std::to_string(meshoptSize)
        + ",\"byteStride\":12,\"count\":3,\"mode\":\"ATTRIBUTES\"}}}],"
        + "\"accessors\":[{\"bufferView\":0,\"componentType\":5126,"
        + "\"count\":3,\"type\":\"VEC3\"}],"
        + "\"meshes\":[{\"primitives\":[{\"attributes\":{\"POSITION\":0}}]}],"
        + "\"nodes\":[{\"mesh\":0}],\"scenes\":[{\"nodes\":[0]}],\"scene\":0"
        + "}";
    {
        std::ofstream file(path, std::ios::binary);
        if (!file || !file.write(meshoptJson.data(),
            static_cast<std::streamsize>(meshoptJson.size()))) {
            std::cerr << "Could not write meshopt regression fixture.\\n";
            return 1;
        }
    }
    Mesh3D meshoptMesh;
    if (!loadGLTF3D(path.string(), meshoptMesh, &error) ||
        meshoptMesh.vertices.size() != 3 ||
        !near(meshoptMesh.vertices[1].position.x, 1.0f) ||
        !near(meshoptMesh.vertices[2].position.y, 1.0f)) {
        std::cerr << "EXT_meshopt_compression vertex data was not decoded. "
                  << error << '\\n';
        return 1;
    }
    // Mirrored glTF node transforms must invert authored tangent-frame handedness.
    const std::array<float, 9> mirroredPositions{
        0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f
    };
    const std::array<float, 9> mirroredNormals{
        0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 1.0f
    };
    const std::array<float, 6> mirroredUvs{0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 1.0f};
    const std::array<float, 12> mirroredTangents{
        1.0f, 0.0f, 0.0f, 1.0f, 1.0f, 0.0f, 0.0f, 1.0f,
        1.0f, 0.0f, 0.0f, 1.0f
    };
    const std::array<std::uint16_t, 3> mirroredIndices{0, 1, 2};
    std::vector<std::uint8_t> mirroredBuffer;
    appendBytes(mirroredBuffer, mirroredPositions);
    appendBytes(mirroredBuffer, mirroredNormals);
    appendBytes(mirroredBuffer, mirroredUvs);
    appendBytes(mirroredBuffer, mirroredTangents);
    appendBytes(mirroredBuffer, mirroredIndices);
    const std::string mirroredJson =
        R"GLTF({"asset":{"version":"2.0"},"buffers":[{"byteLength":)GLTF" +
        std::to_string(mirroredBuffer.size()) +
        R"GLTF(,"uri":"data:application/octet-stream;base64,)GLTF" +
        base64Encode(mirroredBuffer) +
        R"GLTF("}],"bufferViews":[{"buffer":0,"byteOffset":0,"byteLength":36},{"buffer":0,"byteOffset":36,"byteLength":36},{"buffer":0,"byteOffset":72,"byteLength":24},{"buffer":0,"byteOffset":96,"byteLength":48},{"buffer":0,"byteOffset":144,"byteLength":6}],"accessors":[{"bufferView":0,"componentType":5126,"count":3,"type":"VEC3"},{"bufferView":1,"componentType":5126,"count":3,"type":"VEC3"},{"bufferView":2,"componentType":5126,"count":3,"type":"VEC2"},{"bufferView":3,"componentType":5126,"count":3,"type":"VEC4"},{"bufferView":4,"componentType":5123,"count":3,"type":"SCALAR"}],"meshes":[{"primitives":[{"attributes":{"POSITION":0,"NORMAL":1,"TEXCOORD_0":2,"TANGENT":3},"indices":4}]}],"nodes":[{"mesh":0,"scale":[-1,1,1]}],"scenes":[{"nodes":[0]}],"scene":0})GLTF";
    {
        std::ofstream file(path, std::ios::binary);
        if (!file || !file.write(mirroredJson.data(),
            static_cast<std::streamsize>(mirroredJson.size()))) {
            std::cerr << "Could not write mirrored tangent regression fixture.\\n";
            return 1;
        }
    }
    Mesh3D mirroredMesh;
    if (!loadGLTF3D(path.string(), mirroredMesh, &error) ||
        mirroredMesh.vertices.size() != 3 ||
        !near(mirroredMesh.vertices[0].tangent.x, -1.0f) ||
        !near(mirroredMesh.vertices[0].tangentSign, -1.0f)) {
        std::cerr << "Mirrored node tangent handedness was not corrected. "
                  << error << '\\n';
        return 1;
    }

    // When the source omits TANGENT, MikkTSpace must create correct
    // per-corner frames rather than averaging across potentially mirrored seams.
    std::string generatedTangentJson = mirroredJson;
    const std::string tangentAttribute = R"GLTF("TANGENT":3,)GLTF";
    const std::size_t tangentAttributePosition =
        generatedTangentJson.find(tangentAttribute);
    const std::string mirroredScale = R"GLTF("scale":[-1,1,1])GLTF";
    if (tangentAttributePosition == std::string::npos) {
        std::cerr << "Could not locate TANGENT in generated-tangent fixture.\n";
        return 1;
    }
    generatedTangentJson.erase(tangentAttributePosition, tangentAttribute.size());
    const std::size_t mirroredScalePosition =
        generatedTangentJson.find(mirroredScale);
    if (mirroredScalePosition == std::string::npos) {
        std::cerr << "Could not locate mirrored node scale in fixture.\n";
        return 1;
    }
    generatedTangentJson.replace(mirroredScalePosition, mirroredScale.size(),
                                  R"GLTF("scale":[1,1,1])GLTF");
    {
        std::ofstream file(path, std::ios::binary);
        if (!file || !file.write(generatedTangentJson.data(),
            static_cast<std::streamsize>(generatedTangentJson.size()))) {
            std::cerr << "Could not write generated-tangent regression fixture.\n";
            return 1;
        }
    }
    Mesh3D generatedTangentMesh;
    if (!loadGLTF3D(path.string(), generatedTangentMesh, &error) ||
        generatedTangentMesh.indices.size() != 3 ||
        generatedTangentMesh.vertices.size() != 3) {
        std::cerr << "MikkTSpace failed to generate per-corner tangent vertices. "
                  << error << '\n';
        return 1;
    }
    const MeshVertex3D& generatedTangent =
        generatedTangentMesh.vertices[generatedTangentMesh.indices[0]];
    if (!near(generatedTangent.tangent.x, 1.0f) ||
        !near(generatedTangent.tangent.y, 0.0f) ||
        !near(generatedTangent.tangentSign, 1.0f)) {
        std::cerr << "MikkTSpace generated an unexpected tangent frame.\n";
        return 1;
    }

    std::filesystem::remove(path, removeError);

    std::cout << "glTF import, WebP, meshopt, mirrored authored tangents and MikkTSpace generated tangents passed.\n";
    return 0;
}
