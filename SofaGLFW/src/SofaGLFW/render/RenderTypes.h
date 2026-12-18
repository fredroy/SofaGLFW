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

namespace sofaglfw::render
{

/// What a rendering style (IRenderBackend::renderStyles) applies to.
enum class RenderStyleScope
{
    Debug,  ///< the debug drawing: collision models, force fields, behavior models...
    Visual, ///< the visual models
};

/// A rectangle in framebuffer pixels. Backend-agnostic (no GL/bgfx types).
struct ViewportRect
{
    int x{0};
    int y{0};
    int width{0};
    int height{0};
};

} // namespace sofaglfw::render
