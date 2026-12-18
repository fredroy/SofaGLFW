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

#include <sofa/type/Vec.h>

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

struct GLFWwindow;

namespace sofa::helper::visual
{
    class DrawTool;
}

namespace sofaglfw::render
{

/// Backend-agnostic interface owning the rendering engine lifetime and frame
/// presentation. Concrete implementations (OpenGL, bgfx) live in their own
/// translation units and are the *only* place their respective graphics API
/// headers are included. Shared GUI code talks exclusively to this interface,
/// which is how the plugins avoid #ifdef in their logic.
class SOFAGLFW_API IRenderBackend
{
public:
    virtual ~IRenderBackend() = default;

    /// Initialize the graphics engine on the given window. @return success.
    virtual bool initEngine(GLFWwindow* window, uint32_t width, uint32_t height) = 0;

    /// React to a framebuffer/window resize (in framebuffer pixels).
    virtual void resize(uint32_t width, uint32_t height) = 0;

    /// Present the current frame (bgfx_frame / glfwSwapBuffers).
    /// @return a monotonically increasing frame number (bgfx frame counter). GL
    /// returns its own counter; the value is only meaningful for matching an
    /// asynchronous readback request against a completed frame.
    virtual uint32_t present(GLFWwindow* window) = 0;

    /// Shut the engine down. Safe to call multiple times.
    virtual void terminate() = 0;

    /// Request a screenshot of the default backbuffer, saved to @p path. Used by
    /// the headless/Null engine which has no offscreen viewport target. May be
    /// asynchronous; the backend completes it on the next present().
    /// @param compressionLevel image quality/compression, <0 for the default
    /// @return true if the request was accepted.
    virtual bool requestBackbufferScreenshot(GLFWwindow* window, const std::string& path,
                                             int compressionLevel = -1) = 0;

    /// Size of the VisualParams viewport this backend's scene renderer expects when
    /// drawing straight into @p window's backbuffer (no GUI offscreen target):
    /// framebuffer pixels for OpenGL, window units for bgfx, whose scene renderer
    /// applies the framebuffer scale itself (SceneRendererBGFX::framebufferScale).
    virtual sofa::type::Vec2i backbufferViewportSize(GLFWwindow* window) const = 0;

    /// Synchronous read-back of the backbuffer (RGBA8, bottom row first), for video
    /// recording. @return its size, or {0, 0} (and no pixels) when unsupported.
    virtual sofa::type::Vec2i readBackbufferPixels(GLFWwindow* window, std::vector<uint8_t>& pixels) = 0;

    /// Create the DrawTool matching this backend (DrawToolGL / DrawToolBGFX).
    virtual std::unique_ptr<sofa::helper::visual::DrawTool> makeDrawTool() = 0;

    /// Configure VisualParams for this backend (e.g. setSupported(API_OpenGL)).
    virtual void configureVisualParams() = 0;

    /// Register the ObjectFactory aliases mapping VisualModel/OglModel to the
    /// concrete visual model of this backend.
    virtual void registerVisualModelAliases() = 0;

    // --- capabilities -------------------------------------------------------

    /// GLFW client-API hint: true if the window needs an OpenGL context created
    /// by GLFW; false if the backend manages the surface itself (bgfx).
    virtual bool needsGlfwContext() const = 0;

    /// True if the frames of this backend can be read back synchronously, as video
    /// recording needs (IVideoRecorder receives one frame per rendered frame).
    virtual bool supportsVideoCapture() const = 0;

    // --- runtime knobs ------------------------------------------------------

    virtual void setVsync(bool enabled) = 0;
    virtual bool isVsync() const = 0;
    virtual void setMsaa(int level) = 0;
    virtual int  getMsaa() const = 0;

    /// Looks the DrawTool of this backend (makeDrawTool) offers for the debug drawing
    /// (collision models, force fields, behavior models...), its default first; empty
    /// when it has a single one.
    virtual std::vector<std::string> debugDrawStyles() const { return {}; }
    /// Draw the debug geometry of @p drawTool, made by makeDrawTool, in @p style, one
    /// of debugDrawStyles(); another name is ignored.
    virtual void setDebugDrawStyle(sofa::helper::visual::DrawTool& drawTool, const std::string& style)
    {
        (void)drawTool;
        (void)style;
    }
    /// The look of @p drawTool's debug drawing, one of debugDrawStyles() (empty if none).
    virtual std::string getDebugDrawStyle(const sofa::helper::visual::DrawTool& drawTool) const
    {
        (void)drawTool;
        return {};
    }
};

} // namespace sofaglfw::render
