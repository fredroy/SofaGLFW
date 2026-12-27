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

#include <SofaGLFW/render/IRenderBackend.h>

#include <SofaGLFW/render/bgfx/SceneFrameBuffer.h>

#include <bgfx/c99/bgfx.h>

#include <memory>
#include <string>
#include <vector>

namespace sofaglfw::render
{

/// bgfx implementation of IRenderBackend. This is the only place, together with
/// the other files under render/bgfx/, where <bgfx/*> is included on the
/// SofaGLFW side.
///
/// On a window of GLFW's null platform (offscreen mode), bgfx runs headless, without any
/// display: the scene is rendered into a frame buffer, which stands for the back buffer,
/// and its screenshots are read back asynchronously.
class RenderBackendBGFX : public IRenderBackend
{
public:
    RenderBackendBGFX();
    ~RenderBackendBGFX() override;

    bool initEngine(GLFWwindow* window, uint32_t width, uint32_t height) override;
    void resize(uint32_t width, uint32_t height) override;
    uint32_t present(GLFWwindow* window) override;
    void terminate() override;
    bool requestBackbufferScreenshot(GLFWwindow* window, const std::string& path, int compressionLevel = -1) override;
    sofa::type::Vec2i backbufferViewportSize(GLFWwindow* window) const override;
    sofa::type::Vec2i readBackbufferPixels(GLFWwindow* window, std::vector<uint8_t>& pixels) override;

    std::unique_ptr<sofa::helper::visual::DrawTool> makeDrawTool() override;
    void configureVisualParams() override;
    void registerVisualModelAliases() override;

    bool needsGlfwContext() const override { return false; }
    /// The swap chain of bgfx_init is the only one created.
    bool supportsSeveralWindows() const override { return false; }
    /// bgfx reads textures back asynchronously (a few frames later): not yet wired to video.
    bool supportsVideoCapture() const override { return false; }

    void setVsync(bool enabled) override;
    bool isVsync() const override { return (m_reset & BGFX_RESET_VSYNC) != 0; }
    void setMsaa(int level) override;
    int  getMsaa() const override;

    /// "Studio" (the default) and "Classic" (bgfxplugin::DrawToolBGFX::Style), for the debug
    /// drawing (DrawToolBGFX::setStyle) and for the visual models (setVisualModelStyle).
    std::vector<std::string> renderStyles(RenderStyleScope scope) const override;
    void setRenderStyle(sofa::helper::visual::DrawTool& drawTool, RenderStyleScope scope,
                        const std::string& style) override;
    std::string getRenderStyle(const sofa::helper::visual::DrawTool& drawTool, RenderStyleScope scope) const override;
    /// "Studio": DrawToolBGFX::setAmbientOcclusionEnabled, computed by SceneRendererBGFX.
    std::vector<std::string> ambientOcclusionStyles() const override;
    void setAmbientOcclusionEnabled(sofa::helper::visual::DrawTool& drawTool, bool enabled) override;
    bool isAmbientOcclusionEnabled(const sofa::helper::visual::DrawTool& drawTool) const override;
    /// "Studio": DrawToolBGFX::setShadowsEnabled, the shadow map of SceneRendererBGFX.
    std::vector<std::string> shadowStyles() const override;
    void setShadowsEnabled(sofa::helper::visual::DrawTool& drawTool, bool enabled) override;
    bool areShadowsEnabled(const sofa::helper::visual::DrawTool& drawTool) const override;
    /// "Studio": DrawToolBGFX::setReflectionsEnabled, the studio its Studio PBR reflects.
    std::vector<std::string> reflectionStyles() const override;
    void setReflectionsEnabled(sofa::helper::visual::DrawTool& drawTool, bool enabled) override;
    bool areReflectionsEnabled(const sofa::helper::visual::DrawTool& drawTool) const override;
    /// "Studio": DrawToolBGFX::setLineFadeEnabled, for the lines and wireframes of its style.
    std::vector<std::string> lineFadeStyles() const override;
    void setLineFadeEnabled(sofa::helper::visual::DrawTool& drawTool, bool enabled) override;
    bool isLineFadeEnabled(const sofa::helper::visual::DrawTool& drawTool) const override;
    /// Every style of the debug drawing: DrawToolBGFX::setSeeThroughEnabled.
    std::vector<std::string> seeThroughStyles() const override;
    void setSeeThroughEnabled(sofa::helper::visual::DrawTool& drawTool, bool enabled) override;
    bool isSeeThroughEnabled(const sofa::helper::visual::DrawTool& drawTool) const override;

private:
    /// Apply m_reset to the window's current framebuffer size, or to a new size.
    void applyReset();
    void resetSwapChain(uint32_t width, uint32_t height);

    /// Headless: (re)create the frame buffer standing for the back buffer, and render the
    /// scene views into it. @return success.
    bool createOffscreenTarget(uint32_t width, uint32_t height);
    /// Headless: queue the copy of the frame buffer, saved to @p path once read back.
    bool requestOffscreenScreenshot(const std::string& path);
    /// Headless: save the screenshots read back by @p presentedFrame.
    void saveCompletedReadbacks(uint32_t presentedFrame);
    /// Headless: wait for the pending screenshots, then release the bgfx resources.
    void releaseOffscreenTarget();

    /// A screenshot being read back. Saving every frame needs several of them in flight;
    /// they are reused once saved.
    struct Readback
    {
        bgfx_texture_handle_t texture{UINT16_MAX};
        uint16_t width{0};
        uint16_t height{0};
        uint32_t frame{0}; ///< the pixels are available once this frame is presented
        std::vector<uint8_t> pixels; ///< written by bgfx until then
        std::string path; ///< empty when idle
    };

    GLFWwindow* m_window{nullptr};

    bool m_headless{false};
    SceneFrameBuffer m_offscreenTarget;
    uint16_t m_offscreenWidth{0};
    uint16_t m_offscreenHeight{0};
    std::vector<std::unique_ptr<Readback>> m_readbacks;

#if WIN32
    bgfx_renderer_type m_type = bgfx_renderer_type::BGFX_RENDERER_TYPE_DIRECT3D11;
#elif __APPLE__
    bgfx_renderer_type m_type = bgfx_renderer_type::BGFX_RENDERER_TYPE_METAL;
#else
    bgfx_renderer_type m_type = bgfx_renderer_type::BGFX_RENDERER_TYPE_COUNT; // auto
#endif

    /// Reset flags: vsync and MSAA follow the settings (setVsync/setMsaa, before
    /// initEngine), HiDPI back buffers always.
    uint32_t m_reset = BGFX_RESET_HIDPI;
    /// Main window swap chain description (bgfx API >= 160); kept so resets only touch size/flags.
    bgfx_swap_chain_t m_swapChain{};
    bool m_initialized{false};
};

} // namespace sofaglfw::render
