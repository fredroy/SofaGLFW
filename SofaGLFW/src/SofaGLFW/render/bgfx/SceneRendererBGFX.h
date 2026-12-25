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

#include <SofaGLFW/render/ISceneRenderer.h>

#include <bgfx/c99/bgfx.h>
#include <BGFXPlugin/AmbientOcclusion.h>
#include <BGFXPlugin/ShadowMap.h>
#include <BGFXPlugin/Context.h>
#include <BGFXPlugin/Texture.h>

#include <map>
#include <memory>
#include <optional>
#include <string>

namespace sofaglfw::render
{

/// bgfx implementation of ISceneRenderer: the background (color, image quad, or gradient
/// quad with an image watermark), the scene, its transparent models and DrawToolBGFX's overlays in their own
/// views (below), with the camera matrices and the depth-range remap of non-GL
/// renderers.
class SOFAGLFW_API SceneRendererBGFX : public ISceneRenderer, public bgfxplugin::GpuResourceOwner
{
public:
    /// bgfx views of the scene, all rendered into the scene target, in this order:
    /// background, scene, debug drawing seen through the opaque models (then the text and all
    /// that is drawn over the scene), transparent models, then the overlays of DrawToolBGFX
    /// (OglSceneFrame, color map legends...).
    static constexpr uint16_t kViewBackground = 0;
    static constexpr uint16_t kViewScene = 1;
    static constexpr uint16_t kViewSeeThrough = 2;
    static constexpr uint16_t kViewTransparent = 3;
    static constexpr uint16_t kFirstOverlayView = 4;
    static constexpr uint16_t kOverlayViewCount = 8;
    static constexpr uint16_t kSceneViewCount = kFirstOverlayView + kOverlayViewCount;
    /// Views in targets of their own: after the scene views, which render into the scene target,
    /// and the view the offscreen mode blits in (kSceneViewCount); ordered before the
    /// background and the scene, which then draw the scene target in one go.
    ///
    /// The shadow map of the visual models (bgfxplugin::ShadowMap): its views, from this one on.
    static constexpr uint16_t kViewShadowMap = kSceneViewCount + 1;
    /// Their ambient occlusion and the shadows, which it filters (bgfxplugin::AmbientOcclusion).
    static constexpr uint16_t kViewOcclusionPrepass = kViewShadowMap + bgfxplugin::ShadowMap::kViews;
    static constexpr uint16_t kViewOcclusionDepths = kViewOcclusionPrepass + 1;
    static constexpr uint16_t kViewOcclusion = kViewOcclusionPrepass + 2;
    static constexpr uint16_t kViewShadows = kViewOcclusionPrepass + 3;
    static constexpr uint16_t kViewOcclusionBlur = kViewOcclusionPrepass + 4;
    /// The see-through debug drawing (bgfxplugin::SeeThrough): its layer, and the visual models
    /// around it.
    static constexpr uint16_t kViewSeeThroughLayer = kViewOcclusionBlur + 1;
    static constexpr uint16_t kViewSeeThroughFront = kViewSeeThroughLayer + 1;
    static constexpr uint16_t kViewSeeThroughBehind = kViewSeeThroughLayer + 2;
    static constexpr uint16_t kViewCount = kViewSeeThroughBehind + 1;

    /// Framebuffer pixels per window unit (ImGui's FramebufferScale): the factor from
    /// GLFW/ImGui sizes to render target pixels. 2 on a Retina Mac, but 1 on Windows
    /// and X11, where window sizes are already pixels whatever the content scale.
    static void framebufferScale(GLFWwindow* window, float& xscale, float& yscale);

    SceneRendererBGFX() = default;
    ~SceneRendererBGFX() override;

    void drawScene(sofa::simulation::Node* groot,
                   sofa::core::visual::VisualParams* vparams,
                   sofa::component::visual::BaseCamera* camera,
                   GLFWwindow* glfwWindow,
                   const ViewportRect& viewport,
                   const sofa::type::RGBAColor& background) override;

    void setBackgroundImage(const std::string& filename) override;
    void setBackgroundGradient(const sofa::type::RGBAColor& top, const sofa::type::RGBAColor& bottom,
                               const std::string& watermark) override;
    void clearBackgroundImage() override;
    void releaseResources() override;
    void releaseGpuResources() override { releaseResources(); }

private:
    /// The background quad (image, or gradient with its watermark) over a (width, height)
    /// render target, in the background view; false when there is none (or no program)
    /// to draw. The size is in framebuffer pixels; the scale converts it back to logical
    /// pixels, so that images tile at one texel per logical pixel.
    bool drawBackground(uint16_t width, uint16_t height, float xscale, float yscale);
    /// Load (once) the image @p filename into m_backgrounds; nothing for an empty name.
    void loadBackground(const std::string& filename);
    /// Load (once per context) the background programs and their uniforms.
    void loadBackgroundPrograms();

    struct Background
    {
        std::unique_ptr<bgfxplugin::Texture> texture;
        sofa::type::RGBAColor meanColor; ///< of the image: lines fade toward it with their depth
    };
    struct Gradient
    {
        sofa::type::RGBAColor top, bottom;
        std::string watermark; ///< a key of m_backgrounds, or empty
    };

    /// Ambient occlusion of the visual models, in the Studio visual model style, when the
    /// DrawTool has it on (bgfxplugin::DrawToolBGFX::setAmbientOcclusionEnabled).
    bgfxplugin::AmbientOcclusion m_ambientOcclusion;
    /// Shadows of the visual models from the key light, in the Studio visual model style, when
    /// the DrawTool has them on (bgfxplugin::DrawToolBGFX::setShadowsEnabled).
    bgfxplugin::ShadowMap m_shadowMap;

    std::map<std::string, Background> m_backgrounds;
    std::string m_currentBackgroundFilename{};
    std::optional<Gradient> m_gradient; ///< drawn instead of the image when set
    bgfx_program_handle_t m_bgProgram{UINT16_MAX};
    bgfx_program_handle_t m_gradientProgram{UINT16_MAX};
    bgfx_uniform_handle_t m_bgTexUniform{UINT16_MAX};
    bgfx_uniform_handle_t m_watermarkUniform{UINT16_MAX};
    bgfx_texture_handle_t m_blankTexture{UINT16_MAX}; ///< a black texel: a gradient without watermark
    bool m_bgProgramTried{false}; ///< loaded once per context: a missing shader is not retried every frame
};

} // namespace sofaglfw::render
