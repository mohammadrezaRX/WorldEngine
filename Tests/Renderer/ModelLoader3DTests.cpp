#include "YourWorld/Renderer/ModelLoader3D.hpp"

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

    // Three positions, three normals, UV0 and three 16-bit triangle indices.
    std::vector<std::uint8_t> binary;
    const std::array<float, 9> positions{
        0.0f, 0.0f, 0.0f,
        1.0f, 0.0f, 0.0f,
        0.0f, 1.0f, 0.0f
    };
    const std::array<float, 9> normals{
        0.0f, 0.0f, 1.0f,
        0.0f, 0.0f, 1.0f,
        0.0f, 0.0f, 1.0f
    };
    const std::array<float, 6> uvs{0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 1.0f};
    const std::array<std::uint16_t, 3> indices{0, 1, 2};
    appendBytes(binary, positions);
    appendBytes(binary, normals);
    appendBytes(binary, uvs);
    appendBytes(binary, indices);

    const std::filesystem::path path =
        std::filesystem::temp_directory_path() / "WorldEngineModelLoader3DTest.gltf";
    const std::string json =
        std::string("{")
        + "\"asset\":{\"version\":\"2.0\"},"
        + "\"buffers\":[{\"byteLength\":102,\"uri\":\"data:application/octet-stream;base64,"
        + base64Encode(binary) + "\"}],"
        + "\"bufferViews\":["
        + "{\"buffer\":0,\"byteOffset\":0,\"byteLength\":36},"
        + "{\"buffer\":0,\"byteOffset\":36,\"byteLength\":36},"
        + "{\"buffer\":0,\"byteOffset\":72,\"byteLength\":24},"
        + "{\"buffer\":0,\"byteOffset\":96,\"byteLength\":6}],"
        + "\"accessors\":["
        + "{\"bufferView\":0,\"componentType\":5126,\"count\":3,\"type\":\"VEC3\"},"
        + "{\"bufferView\":1,\"componentType\":5126,\"count\":3,\"type\":\"VEC3\"},"
        + "{\"bufferView\":2,\"componentType\":5126,\"count\":3,\"type\":\"VEC2\"},"
        + "{\"bufferView\":3,\"componentType\":5123,\"count\":3,\"type\":\"SCALAR\"}],"
        + "\"materials\":[{\"pbrMetallicRoughness\":{"
        + "\"baseColorFactor\":[0.8,0.2,0.1,0.65],"
        + "\"metallicFactor\":0.25,\"roughnessFactor\":0.5},"
        + "\"emissiveFactor\":[0.1,0.2,0.3],\"alphaMode\":\"BLEND\","
        + "\"doubleSided\":true}],"
        + "\"meshes\":[{\"primitives\":[{\"attributes\":{"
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
        material.alphaMode != MaterialAlphaMode3D::Blend ||
        !material.doubleSided ||
        !near(material.baseColor.x, 0.8f) ||
        !near(material.baseColor.y, 0.2f) ||
        !near(material.baseColorAlpha, 0.65f) ||
        !near(material.metallic, 0.25f) ||
        !near(material.roughness, 0.5f) ||
        !near(material.emissiveFactor.z, 0.3f)) {
        std::cerr << "glTF material properties were not imported correctly.\n";
        return 1;
    }

    const MeshVertex3D& first = mesh.vertices.front();
    if (!near(first.position.x, 2.0f) ||
        !near(first.position.y, 3.0f) ||
        !near(first.position.z, 4.0f) ||
        !near(first.normal.z, 1.0f)) {
        std::cerr << "glTF node transform or normal import failed.\n";
        return 1;
    }

    Mesh3D invalidMaterial = mesh;
    invalidMaterial.submeshes[0].materialIndex = 99;
    Mesh3D incompleteRanges = mesh;
    incompleteRanges.submeshes[0].firstIndex = 1;
    if (invalidMaterial.isValid() || incompleteRanges.isValid()) {
        std::cerr << "Mesh3D accepted an invalid submesh or material range.\\n";
        return 1;
    }

    std::cout << "glTF 2.0 import, embedded buffer, node transform, submesh and material tests passed.\n";
    return 0;
}
