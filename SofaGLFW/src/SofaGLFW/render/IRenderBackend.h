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
#include <SofaGLFW/render/RenderTypes.h>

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

    /// Draw in @p window from now on: called before each window draws its frame, as each window
    /// has its own OpenGL context. Nothing to do for a backend with a single window (bgfx).
    virtual void makeCurrent(GLFWwindow* window) { (void)window; }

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

    /// True if a scene set after the first one (GUIManager::SetScene) opens a second window;
    /// false if the backend has a single window, which shows the new scene instead (bgfx).
    virtual bool supportsSeveralWindows() const = 0;

    /// True if the frames of this backend can be read back synchronously, as video
    /// recording needs (IVideoRecorder receives one frame per rendered frame).
    virtual bool supportsVideoCapture() const = 0;

    // --- runtime knobs ------------------------------------------------------

    virtual void setVsync(bool enabled) = 0;
    virtual bool isVsync() const = 0;
    virtual void setMsaa(int level) = 0;
    virtual int  getMsaa() const = 0;

    /// Rendering styles this backend offers for what @p scope covers (the debug drawing or
    /// the visual models), its default first; empty when it has a single one.
    virtual std::vector<std::string> renderStyles(RenderStyleScope scope) const
    {
        (void)scope;
        return {};
    }
    /// Draw what @p scope covers with @p drawTool, made by makeDrawTool, in @p style, one
    /// of renderStyles(scope); another name is ignored.
    virtual void setRenderStyle(sofa::helper::visual::DrawTool& drawTool, RenderStyleScope scope,
                                const std::string& style)
    {
        (void)drawTool;
        (void)scope;
        (void)style;
    }
    /// The style of what @p scope covers in @p drawTool, one of renderStyles(scope) (empty if none).
    virtual std::string getRenderStyle(const sofa::helper::visual::DrawTool& drawTool, RenderStyleScope scope) const
    {
        (void)drawTool;
        (void)scope;
        return {};
    }

    /// Styles of the visual models (renderStyles(RenderStyleScope::Visual)) in which this
    /// backend darkens their creases and contacts with an ambient occlusion; empty when it
    /// has none.
    virtual std::vector<std::string> ambientOcclusionStyles() const { return {}; }
    /// Ambient occlusion of the visual models drawn with @p drawTool, made by makeDrawTool,
    /// in the styles of ambientOcclusionStyles().
    virtual void setAmbientOcclusionEnabled(sofa::helper::visual::DrawTool& drawTool, bool enabled)
    {
        (void)drawTool;
        (void)enabled;
    }
    virtual bool isAmbientOcclusionEnabled(const sofa::helper::visual::DrawTool& drawTool) const
    {
        (void)drawTool;
        return false;
    }

    /// Styles of the visual models (renderStyles(RenderStyleScope::Visual)) in which this
    /// backend casts their soft shadows on each other from the key light; empty when it has
    /// none.
    virtual std::vector<std::string> shadowStyles() const { return {}; }
    /// Shadows of the visual models drawn with @p drawTool, made by makeDrawTool, in the
    /// styles of shadowStyles().
    virtual void setShadowsEnabled(sofa::helper::visual::DrawTool& drawTool, bool enabled)
    {
        (void)drawTool;
        (void)enabled;
    }
    virtual bool areShadowsEnabled(const sofa::helper::visual::DrawTool& drawTool) const
    {
        (void)drawTool;
        return false;
    }

    /// Styles of the visual models (renderStyles(RenderStyleScope::Visual)) in which this
    /// backend makes their glossy surfaces reflect a photo studio; empty when it has none.
    virtual std::vector<std::string> reflectionStyles() const { return {}; }
    /// Reflections of the visual models drawn with @p drawTool, made by makeDrawTool, in the
    /// styles of reflectionStyles().
    virtual void setReflectionsEnabled(sofa::helper::visual::DrawTool& drawTool, bool enabled)
    {
        (void)drawTool;
        (void)enabled;
    }
    virtual bool areReflectionsEnabled(const sofa::helper::visual::DrawTool& drawTool) const
    {
        (void)drawTool;
        return false;
    }

    /// Styles, of the debug drawing and of the visual models (renderStyles), in which this
    /// backend fades lines toward the background with their depth (the visual models' in
    /// wireframe only); empty when it has none.
    virtual std::vector<std::string> lineFadeStyles() const { return {}; }
    /// Fade of the lines drawn with @p drawTool, made by makeDrawTool, in the styles of
    /// lineFadeStyles().
    virtual void setLineFadeEnabled(sofa::helper::visual::DrawTool& drawTool, bool enabled)
    {
        (void)drawTool;
        (void)enabled;
    }
    virtual bool isLineFadeEnabled(const sofa::helper::visual::DrawTool& drawTool) const
    {
        (void)drawTool;
        return false;
    }

    /// Styles of the debug drawing (renderStyles) in which this backend shows it, faintly, through
    /// the opaque visual models it is inside of; empty when it has none.
    virtual std::vector<std::string> seeThroughStyles() const { return {}; }
    /// See-through of what is drawn with @p drawTool, made by makeDrawTool, in the styles of
    /// seeThroughStyles().
    virtual void setSeeThroughEnabled(sofa::helper::visual::DrawTool& drawTool, bool enabled)
    {
        (void)drawTool;
        (void)enabled;
    }
    virtual bool isSeeThroughEnabled(const sofa::helper::visual::DrawTool& drawTool) const
    {
        (void)drawTool;
        return false;
    }
};

} // namespace sofaglfw::render
