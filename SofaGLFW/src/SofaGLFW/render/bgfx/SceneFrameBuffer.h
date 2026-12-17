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
#pragma once

#include <SofaGLFW/config.h>
#include <bgfx/c99/bgfx.h>

#include <cstdint>

namespace sofaglfw::render
{

/// Frame buffer the scene is rendered into when it is not drawn straight into a window:
/// the viewport of SofaImGui, and the offscreen mode of RenderBackendBGFX.
struct SceneFrameBuffer
{
    bgfx_frame_buffer_handle_t frameBuffer{UINT16_MAX}; ///< owns its textures
    bgfx_texture_handle_t color{UINT16_MAX};            ///< RGBA8, resolved when multisampled

    bool isValid() const { return frameBuffer.idx != UINT16_MAX; }
};

/// Create a (width, height) pixels color and depth frame buffer, multisampled when the
/// renderer can. @return invalid handles on failure.
SOFAGLFW_API SceneFrameBuffer createSceneFrameBuffer(uint16_t width, uint16_t height, int msaa);

} // namespace sofaglfw::render
