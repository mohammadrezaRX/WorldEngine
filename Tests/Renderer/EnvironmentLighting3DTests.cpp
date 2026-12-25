#include "Renderer/EnvironmentLighting3D.hpp"

#include <cmath>
#include <cstdint>
#include <iostream>
#include <vector>

int main() {
    using namespace yw::renderer::detail;
    EnvironmentLightingData3D data;

    if (buildEnvironmentLighting3D(nullptr,2,1,data)) {
        std::cerr << "Null source must be rejected.\\n";
        return 1;
    }
    const float invalid[] = {
        1,1,1,1, 1,1,1,1
    };
    if (buildEnvironmentLighting3D(invalid,0,1,data)) {
        std::cerr << "Zero width must be rejected.\\n";
        return 1;
    }

    constexpr std::uint32_t width=8,height=4;
    std::vector<float> constant(static_cast<std::size_t>(width)*height*4U);
    for(std::size_t i=0;i<constant.size();i+=4U) {
        constant[i]=0.5f;
        constant[i+1U]=0.25f;
        constant[i+2U]=0.125f;
        constant[i+3U]=1.0f;
    }
    if(!buildEnvironmentLighting3D(constant.data(),width,height,data)) {
        std::cerr << "Constant HDR environment build failed.\\n";
        return 1;
    }
    if(data.specularMips.size()!=4U ||
       data.specularMips[0].width!=width ||
       data.specularMips[0].height!=height ||
       data.specularMips.back().width!=1U ||
       data.specularMips.back().height!=1U ||
       data.specularMips[0].rgba!=constant) {
        std::cerr << "Environment mip chain structure or source preservation is incorrect.\\n";
        return 1;
    }

    for(const auto& mip:data.specularMips) {
        for(std::size_t i=0;i<mip.rgba.size();i+=4U) {
            if(std::abs(mip.rgba[i]-0.5f)>0.015f ||
               std::abs(mip.rgba[i+1U]-0.25f)>0.015f ||
               std::abs(mip.rgba[i+2U]-0.125f)>0.015f) {
                std::cerr << "GGX filtering must preserve a constant environment.\\n";
                return 1;
            }
        }
    }
    for(const auto& coefficient:data.diffuseIrradianceSH)
        for(float channel:coefficient)
            if(!std::isfinite(channel)) {
                std::cerr << "Diffuse SH coefficients must remain finite.\\n";
                return 1;
            }
    if(data.diffuseIrradianceSH[0][0] <= 0.0f ||
       data.diffuseIrradianceSH[0][1] <= 0.0f ||
       data.diffuseIrradianceSH[0][2] <= 0.0f) {
        std::cerr << "Diffuse SH projection of constant environment is invalid.\\n";
        return 1;
    }
    std::cout << "Environment HDR prefilter and diffuse SH tests passed.\\n";
    return 0;
}
