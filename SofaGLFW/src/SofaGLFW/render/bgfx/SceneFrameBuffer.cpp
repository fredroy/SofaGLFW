/******************************************************************************
*                 SOFA, Simulation Open-Framework Architecture                *
*                    (c) 2006 INRIA, USTL, UJF, CNRS, MGH                     *
*                                                                             *
* This program is free software; you can redistribute it and/or modify it     *
* under the terms of the GNU General Public License as published by the Free  *
* Software Foundation; either version 2 of the License, or (at your option)   *
* any later version.                                                          *
*                                                                             *
* This program is distributed in the hope that it will be useful, but WITHOUT *
* ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or       *
* FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for    *
* more details.                                                               *
*                                                                             *
* You should have received a copy of the GNU General Public License along     *
* with this program. If not, see <http://www.gnu.org/licenses/>.              *
*******************************************************************************
* Authors: The SOFA Team and external contributors (see Authors.txt)          *
*                                                                             *
* Contact information: contact@sofa-framework.org                             *
******************************************************************************/
#include <SofaGLFW/render/bgfx/SceneFrameBuffer.h>

#include <initializer_list>

namespace sofaglfw::render
{

SceneFrameBuffer createSceneFrameBuffer(uint16_t width, uint16_t height, int msaa)
{
    // Depth format: D24S8 is not a render target everywhere (Apple GPUs through
    // MoltenVK, AMD on Vulkan); take the first one the renderer can render into.
    const bgfx_caps_t* caps = bgfx_get_caps();
    bgfx_texture_format_t depthFormat = BGFX_TEXTURE_FORMAT_D24S8;
    for (const bgfx_texture_format_t candidate : { BGFX_TEXTURE_FORMAT_D24S8, BGFX_TEXTURE_FORMAT_D32F,
                                                   BGFX_TEXTURE_FORMAT_D24, BGFX_TEXTURE_FORMAT_D16 })
    {
        if (caps->formats[candidate] & BGFX_CAPS_FORMAT_TEXTURE_FRAMEBUFFER)
        {
            depthFormat = candidate;
            break;
        }
    }

    // Multisampling: the color target is resolved by bgfx before it is sampled or read
    // back. Only when both formats can be multisampled targets.
    uint64_t rtFlag = BGFX_TEXTURE_RT;
    const bool canMultisample = (caps->formats[BGFX_TEXTURE_FORMAT_RGBA8] & BGFX_CAPS_FORMAT_TEXTURE_FRAMEBUFFER_MSAA)
                             && (caps->formats[depthFormat] & BGFX_CAPS_FORMAT_TEXTURE_FRAMEBUFFER_MSAA);
    if (canMultisample)
    {
        switch (msaa)
        {
        case 2:  rtFlag = BGFX_TEXTURE_RT_MSAA_X2;  break;
        case 4:  rtFlag = BGFX_TEXTURE_RT_MSAA_X4;  break;
        case 8:  rtFlag = BGFX_TEXTURE_RT_MSAA_X8;  break;
        case 16: rtFlag = BGFX_TEXTURE_RT_MSAA_X16; break;
        default: break;
        }
    }

    bgfx_texture_handle_t textures[2];
    textures[0] = bgfx_create_texture_2d(width, height, false, 1,
        BGFX_TEXTURE_FORMAT_RGBA8, rtFlag | BGFX_SAMPLER_U_CLAMP | BGFX_SAMPLER_V_CLAMP, nullptr, 0);
    textures[1] = bgfx_create_texture_2d(width, height, false, 1,
        depthFormat, rtFlag | BGFX_TEXTURE_RT_WRITE_ONLY, nullptr, 0);

    SceneFrameBuffer result;
    result.frameBuffer = bgfx_create_frame_buffer_from_handles(2, textures, true);
    if (!result.isValid())
    {
        // The frame buffer did not take the textures over: release them.
        for (const bgfx_texture_handle_t& texture : textures)
            if (texture.idx != UINT16_MAX)
                bgfx_destroy_texture(texture);
        return result;
    }
    result.color = textures[0];
    return result;
}

} // namespace sofaglfw::render
