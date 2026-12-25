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
#include <SofaGLFW/render/bgfx/SceneRendererBGFX.h>

#define GLFW_INCLUDE_NONE
#include <GLFW/glfw3.h>

#include <bgfx/c99/bgfx.h>
#include <bx/math.h>
#include <BGFXPlugin/DrawToolBGFX.h>
#include <BGFXPlugin/BGFXShaderUtils.h>

#include <sofa/core/visual/VisualParams.h>
#include <sofa/component/visual/BaseCamera.h>
#include <sofa/simulation/Node.h>
#include <sofa/simulation/Simulation.h> // sofa::simulation::node::draw
#include <sofa/helper/io/Image.h>
#include <sofa/helper/system/FileRepository.h>
#include <sofa/helper/system/SetDirectory.h>
#include <sofa/helper/logging/Messaging.h>

#include <algorithm>
#include <cstdlib>
#include <cstring>
#include <vector>

using namespace sofa;

namespace sofaglfw::render
{

void SceneRendererBGFX::framebufferScale(GLFWwindow* window, float& xscale, float& yscale)
{
    xscale = yscale = 1.0f;
    if (!window)
        return;
    int windowW = 0, windowH = 0, fbW = 0, fbH = 0;
    glfwGetWindowSize(window, &windowW, &windowH);
    glfwGetFramebufferSize(window, &fbW, &fbH);
    if (windowW > 0 && windowH > 0 && fbW > 0 && fbH > 0) // minimized: keep 1
    {
        xscale = float(fbW) / float(windowW);
        yscale = float(fbH) / float(windowH);
    }
}

SceneRendererBGFX::~SceneRendererBGFX()
{
    if (bgfxplugin::context::isAlive())
        releaseResources();
}

void SceneRendererBGFX::drawScene(sofa::simulation::Node* groot,
                                  sofa::core::visual::VisualParams* vparams,
                                  sofa::component::visual::BaseCamera* camera,
                                  GLFWwindow* glfwWindow,
                                  const ViewportRect& viewport,
                                  const sofa::type::RGBAColor& background)
{

    // ImGui viewport rect is in window units; bgfx needs framebuffer pixels
    float xscale = 1.0f, yscale = 1.0f;
    framebufferScale(glfwWindow, xscale, yscale);

    const uint16_t vpX = static_cast<uint16_t>(viewport.x * xscale);
    const uint16_t vpY = static_cast<uint16_t>(viewport.y * yscale);
    const uint16_t width = static_cast<uint16_t>(viewport.width * xscale);
    const uint16_t height = static_cast<uint16_t>(viewport.height * yscale);

    const uint32_t clearColor =
        (uint32_t(background[0] * 255.0f) << 24) |
        (uint32_t(background[1] * 255.0f) << 16) |
        (uint32_t(background[2] * 255.0f) <<  8) |
        (uint32_t(background[3] * 255.0f));


    // View 0: clear entire render target + optional background texture
    bgfx_set_view_rect(kViewBackground, 0, 0, width, height, 0.0f, 1.0f);
    bgfx_set_view_clear(kViewBackground, BGFX_CLEAR_COLOR | BGFX_CLEAR_DEPTH, clearColor, 1.0f, 0);

    if (!drawBackground(width, height, xscale, yscale))
        bgfx_touch(kViewBackground);

    // draw the scene
    if (!camera)
    {
        msg_error("SceneRendererBGFX") << "No camera defined.";
        return;
    }

    if (groot->f_bbox.getValue().isValid())
    {
        vparams->sceneBBox() = groot->f_bbox.getValue();
        camera->setBoundingBox(vparams->sceneBBox().minBBox(), vparams->sceneBBox().maxBBox());
    }
    camera->computeZ();
    camera->d_widthViewport.setValue(viewport.width);
    camera->d_heightViewport.setValue(viewport.height);

    // View 1: 3D scene with camera (viewport subset)
    bgfx_set_view_rect(kViewScene, vpX, vpY, width, height, 0.0f, 1.0f);
    bgfx_set_view_clear(kViewScene, BGFX_CLEAR_DEPTH, 0, 1.0f, 0);
    // Keep submission order, like OpenGL: SOFA draws debug overlays after the models
    // they annotate and relies on that order (e.g. geometry drawn on the same surface
    // with LEQUAL). bgfx's default mode sorts by shader program instead, so the result
    // changed with whichever program a component happened to use.
    bgfx_set_view_mode(kViewScene, BGFX_VIEW_MODE_SEQUENTIAL);
    bgfx_set_view_rect(kViewTransparent, vpX, vpY, width, height, 0.0f, 1.0f);
    bgfx_set_view_clear(kViewTransparent, BGFX_CLEAR_NONE, 0, 1.0f, 0);
    bgfx_set_view_mode(kViewTransparent, BGFX_VIEW_MODE_DEPTH_DESCENDING);
    float projY5 = 1.0f;
    sofa::type::Vec3 viewDirection(0, 0, -1);
    double viewd[16]{};
    double projd[16]{};
    float view[16]{};
    float proj[16]{};
    {
        camera->getOpenGLModelViewMatrix(viewd);
        camera->getOpenGLProjectionMatrix(projd);

        for (unsigned int i = 0; i < 16; i++)
        {
            view[i] = static_cast<float>(viewd[i]);
            proj[i] = static_cast<float>(projd[i]);
        }

        // OpenGL projection maps depth to [-1,1]; remap to [0,1] for non-GL backends (Metal/D3D)
        if (!bgfx_get_caps()->homogeneousDepth)
        {
            proj[2]  = proj[2]  * 0.5f + proj[3]  * 0.5f;
            proj[6]  = proj[6]  * 0.5f + proj[7]  * 0.5f;
            proj[10] = proj[10] * 0.5f + proj[11] * 0.5f;
            proj[14] = proj[14] * 0.5f + proj[15] * 0.5f;
        }

        bgfx_set_view_transform(kViewScene, view, proj);
        bgfx_set_view_transform(kViewTransparent, view, proj);

        // Update the visual params
        vparams->zNear() = camera->getZNear();
        vparams->zFar() = camera->getZFar();
        vparams->setModelViewMatrix(viewd);
        vparams->setProjectionMatrix(projd);

        projY5 = proj[5];
        // The camera looks along -z of the eye space: minus the third row of the
        // model-view rotation (column-major), in world space.
        viewDirection = sofa::type::Vec3(-viewd[2], -viewd[6], -viewd[10]);
        if (viewDirection.norm2() > 0.0)
            viewDirection.normalize();
    }

    bgfx_touch(kViewScene);

    auto* drawTool = dynamic_cast<bgfxplugin::DrawToolBGFX*>(vparams->drawTool());

    // Ambient occlusion and shadows of the visual models in the Studio style: the shadow map,
    // pre-pass, occlusion and blur views run before the scene, which samples the result, and
    // before the background too, so that the scene target is drawn in one go; so do the views of
    // the see-through debug drawing that have targets of their own. Run between those of the
    // scene target, they left the window's drawable holding the background alone for the time of
    // these passes: with vsync off and a few hundred frames per second, the display may still
    // show a drawable that is drawn again, and the visual models flickered.
    const bool studio = drawTool && drawTool->getVisualModelStyle() == bgfxplugin::DrawToolBGFX::Style::Studio;
    const bool occlusionWanted = studio && drawTool->isAmbientOcclusionEnabled();
    const auto& bbox = vparams->sceneBBox();
    const bool shadowsWanted = studio && drawTool->areShadowsEnabled() && bbox.isValid();
    const bool occlusion = (occlusionWanted || shadowsWanted)
                           && m_ambientOcclusion.begin({ kViewOcclusionPrepass, kViewOcclusionDepths, kViewOcclusion,
                                                         kViewShadows, kViewOcclusionBlur },
                                                       width, height, view, proj);
    bool shadows = false;
    if (occlusion && shadowsWanted)
    {
        const float boxMin[3] = { float(bbox.minBBox()[0]), float(bbox.minBBox()[1]), float(bbox.minBBox()[2]) };
        const float boxMax[3] = { float(bbox.maxBBox()[0]), float(bbox.maxBBox()[1]), float(bbox.maxBBox()[2]) };
        shadows = m_shadowMap.begin(kViewShadowMap, view, proj, boxMin, boxMax);
    }
    if (drawTool)
    {
        drawTool->bindAmbientOcclusion(occlusion ? kViewOcclusionPrepass : UINT16_MAX,
                                       occlusion ? m_ambientOcclusion.texture() : bgfx_texture_handle_t{ UINT16_MAX });
        drawTool->bindShadowMap(shadows ? m_shadowMap.sliceView() : UINT16_MAX);
    }
    uint16_t viewOrder[kViewCount];
    uint16_t n = 0;
    for (uint16_t v = kSceneViewCount + 1; v < kViewCount; ++v) // those in targets of their own
        viewOrder[n++] = v;
    for (uint16_t v = kViewBackground; v <= kSceneViewCount; ++v) // the scene views, then the blit
        viewOrder[n++] = v;
    bgfx_set_view_order(0, n, viewOrder);
    if (drawTool)
    {
        // Identity matrix and empty stacks: SOFA may leave them unbalanced, which GL
        // forgets by reloading its modelview every frame.
        drawTool->beginFrame();
        drawTool->setViewId(kViewScene);
        drawTool->setTransparentViewId(kViewTransparent);
        drawTool->setCameraPosition(camera->getPosition());
        drawTool->setViewDirection(viewDirection);
        bool isOrtho = (camera->getCameraType() == sofa::core::visual::VisualParams::ORTHOGRAPHIC_TYPE);
        drawTool->setScreenParams(static_cast<float>(width), static_cast<float>(height), projY5, isOrtho);
        drawTool->setContentScale(yscale);
        drawTool->setViewportOrigin(vpX, vpY);
        // What overlays read to contrast their text with (BGFXColorMap): under a gradient,
        // its top, where they are drawn.
        drawTool->setBackgroundColor(m_gradient ? m_gradient->top : background);
        // Lines fade toward the background with their depth, in the Studio styles.
        const auto image = m_backgrounds.find(m_currentBackgroundFilename);
        const sofa::type::RGBAColor plain = !m_gradient && image != m_backgrounds.end() ? image->second.meanColor : background;
        drawTool->setLineFadeColors(m_gradient ? m_gradient->top : plain, m_gradient ? m_gradient->bottom : plain);
        drawTool->setCameraMatrices(viewd, projd);
        // The debug drawing inside the visual models shows through them.
        drawTool->beginSeeThrough({ kViewSeeThroughLayer, kViewSeeThroughFront, kViewSeeThroughBehind, kViewSeeThrough },
                                  view, proj, *vparams);
        drawTool->setOverlayViews(kFirstOverlayView, kOverlayViewCount);
    }

    sofa::simulation::node::draw(vparams, groot);

    // Single-primitive DrawTool calls (drawLine, drawTriangle, ...) are batched until a
    // state change; submit what is still pending so it is drawn in this frame, with
    // this frame's camera, instead of leaking into the next one.
    if (drawTool)
    {
        drawTool->flush();
        drawTool->endSeeThrough();
    }

    // Not when no model drew in the pre-pass (none in the Studio style, all translucent...).
    if (occlusion && drawTool->getAmbientOcclusionDraws() > 0)
        m_ambientOcclusion.resolve(occlusionWanted, shadows && drawTool->getShadowMapDraws() > 0 ? &m_shadowMap : nullptr);
}

namespace
{
/// The watermark of the background gradient (setBackgroundGradient): how much the brightest
/// parts of its image lighten the gradient, and the image luminances between which the
/// watermark fades in. Tuned for the SOFA logo tiles, the GUI's watermark: their
/// checkerboard stays under 0.07, their logo reaches 99/255.
constexpr float kWatermarkStrength = 0.18f;
constexpr float kWatermarkFrom = 0.08f;
constexpr float kWatermarkTo = 99.0f / 255.0f;

/// The mean color of an image of 8-bit texels; black for the other formats.
sofa::type::RGBAColor meanColorOf(helper::io::Image& image)
{
    using helper::io::Image;
    const auto channels = image.getChannelFormat();
    const std::size_t count = std::size_t(image.getWidth()) * image.getHeight();
    if (image.getDataType() != Image::UNORM8 || channels == Image::R || channels == Image::RG
        || count == 0 || !image.getPixels())
        return sofa::type::RGBAColor::black();
    const std::vector<uint8_t> texels = bgfxplugin::Texture::toRGBA8(image.getPixels(), count, channels);
    double sum[3]{};
    for (std::size_t i = 0; i < texels.size(); ++i)
        if (i % 4 < 3)
            sum[i % 4] += texels[i];
    const double scale = 1.0 / (255.0 * double(count));
    return sofa::type::RGBAColor(float(sum[0] * scale), float(sum[1] * scale), float(sum[2] * scale), 1.0f);
}
} // namespace

void SceneRendererBGFX::loadBackground(const std::string& filename)
{
    if (filename.empty() || m_backgrounds.contains(filename))
        return;

    std::string tempFilename = filename;
    if (!sofa::helper::system::DataRepository.findFile(tempFilename))
        return;
    const auto backgroundImageFilename = sofa::helper::system::DataRepository.getFile(tempFilename);

    std::string extension = sofa::helper::system::SetDirectory::GetExtension(filename.c_str());
    std::transform(extension.begin(), extension.end(), extension.begin(), ::tolower);

    auto* backgroundImage = helper::io::Image::FactoryImage::getInstance()->createObject(extension, backgroundImageFilename);
    if (!backgroundImage)
    {
        msg_warning("SceneRendererBGFX") << "Could not load the file " << filename;
        return;
    }

    auto tex = std::make_unique<bgfxplugin::Texture>(backgroundImage, true, true, false);
    tex->init();
    if (tex->isValid())
        m_backgrounds[filename] = Background{ std::move(tex), meanColorOf(*backgroundImage) };
}

void SceneRendererBGFX::setBackgroundImage(const std::string& filename)
{
    loadBackground(filename);
    m_currentBackgroundFilename = filename;
    m_gradient.reset();
}

void SceneRendererBGFX::setBackgroundGradient(const sofa::type::RGBAColor& top, const sofa::type::RGBAColor& bottom,
                                              const std::string& watermark)
{
    loadBackground(watermark);
    m_currentBackgroundFilename.clear();
    m_gradient = Gradient{ top, bottom, watermark };
}

void SceneRendererBGFX::clearBackgroundImage()
{
    m_currentBackgroundFilename.clear();
    m_gradient.reset();
}

void SceneRendererBGFX::loadBackgroundPrograms()
{
    if (m_bgProgramTried)
        return;
    m_bgProgramTried = true;

    // Installed next to this library, else in the build tree.
    static const int anchor = 0;
    static const std::string shadersDir = bgfxplugin::findDataDirectory(
        &anchor, "share/sofa/SofaGLFW/shaders", SOFAGLFW_SHADERS_DIR);
    m_bgProgram = bgfxplugin::loadProgram("vs_background", "fs_background", shadersDir);
    m_gradientProgram = bgfxplugin::loadProgram("vs_background", "fs_background_gradient", shadersDir);
    m_bgTexUniform = bgfx_create_uniform("s_texColor", BGFX_UNIFORM_TYPE_SAMPLER, 1);
    m_watermarkUniform = bgfx_create_uniform("u_watermark", BGFX_UNIFORM_TYPE_VEC4, 1);

    static constexpr uint32_t kBlack = 0xFF000000;
    m_blankTexture = bgfx_create_texture_2d(1, 1, false, 1, BGFX_TEXTURE_FORMAT_RGBA8, BGFX_TEXTURE_NONE,
                                            bgfx_copy(&kBlack, sizeof(kBlack)), 0);
}

bool SceneRendererBGFX::drawBackground(uint16_t width, uint16_t height, float xscale, float yscale)
{
    // The image, or the gradient's watermark.
    const std::string& filename = m_gradient ? m_gradient->watermark : m_currentBackgroundFilename;
    const bgfxplugin::Texture* texture = nullptr;
    if (const auto it = m_backgrounds.find(filename); it != m_backgrounds.end() && it->second.texture
                                                      && it->second.texture->isValid())
        texture = it->second.texture.get();
    if (!texture && !m_gradient)
        return false; // the clear color

    loadBackgroundPrograms();
    const bgfx_program_handle_t program = m_gradient ? m_gradientProgram : m_bgProgram;
    if (program.idx == UINT16_MAX || (!texture && m_blankTexture.idx == UINT16_MAX))
        return false;

    struct PosTexColorVertex
    {
        float x, y;
        float u, v;
        uint32_t col;
    };

    const float x0 = 0.0f;
    const float y0 = 0.0f;
    const float x1 = static_cast<float>(width);
    const float y1 = static_cast<float>(height);

    float uMax = 1.0f;
    float vMax = 1.0f;
    if (auto* img = texture ? texture->getImage() : nullptr)
    {
        const float texW = static_cast<float>(img->getWidth());
        const float texH = static_cast<float>(img->getHeight());
        if (texW > 0.0f && texH > 0.0f)
        {
            // One texel per window point, whatever the content scale, as the rest of
            // the bgfx rendering is sized in points. This matches the GL backend in
            // SofaImGui (scene target in window units); with the plain GLFW GUI, GL
            // works in framebuffer pixels, so its tiles are smaller on HiDPI screens.
            uMax = static_cast<float>(width) / (texW * xscale);
            vMax = static_cast<float>(height) / (texH * yscale);
        }
    }

    // The image as it is (white vertices), or the gradient from the top to the bottom.
    auto pack = [](const sofa::type::RGBAColor& c)
    { return bgfxplugin::packColorRGBA8(float(c[0]), float(c[1]), float(c[2]), 1.0f); };
    constexpr uint32_t white = 0xFFFFFFFF;
    const uint32_t top = m_gradient ? pack(m_gradient->top) : white;
    const uint32_t bottom = m_gradient ? pack(m_gradient->bottom) : white;
    const PosTexColorVertex vertices[] = {
        { x0, y0, 0.0f, vMax, top },
        { x1, y0, uMax, vMax, top },
        { x1, y1, uMax, 0.0f, bottom },
        { x0, y1, 0.0f, 0.0f, bottom },
    };
    const uint16_t indices[] = { 0, 1, 2, 0, 2, 3 };

    bgfx_vertex_layout_t layout;
    bgfx_vertex_layout_begin(&layout, bgfx_get_renderer_type());
    bgfx_vertex_layout_add(&layout, BGFX_ATTRIB_POSITION, 2, BGFX_ATTRIB_TYPE_FLOAT, false, false);
    bgfx_vertex_layout_add(&layout, BGFX_ATTRIB_TEXCOORD0, 2, BGFX_ATTRIB_TYPE_FLOAT, false, false);
    bgfx_vertex_layout_add(&layout, BGFX_ATTRIB_COLOR0, 4, BGFX_ATTRIB_TYPE_UINT8, true, false);
    bgfx_vertex_layout_end(&layout);

    bgfx_transient_vertex_buffer_t tvb;
    bgfx_transient_index_buffer_t tib;
    bgfx_alloc_transient_vertex_buffer(&tvb, 4, &layout);
    bgfx_alloc_transient_index_buffer(&tib, 6, false);

    memcpy(tvb.data, vertices, sizeof(vertices));
    memcpy(tib.data, indices, sizeof(indices));

    float view[16];
    bx::mtxIdentity(view);
    float proj[16];
    const bool homogeneousDepth = bgfx_get_caps()->homogeneousDepth;
    bx::mtxOrtho(proj, 0.0f, x1, y1, 0.0f, 0.0f, 1.0f, 0.0f, homogeneousDepth);
    bgfx_set_view_transform(kViewBackground, view, proj);

    bgfx_set_transient_vertex_buffer(0, &tvb, 0, 4);
    bgfx_set_transient_index_buffer(&tib, 0, 6);

    if (texture)
        texture->bind(0, m_bgTexUniform);
    else
        bgfx_set_texture(0, m_bgTexUniform, m_blankTexture, UINT32_MAX);
    if (m_gradient)
    {
        const float watermark[4] = { kWatermarkStrength, kWatermarkFrom, kWatermarkTo, 0.0f };
        bgfx_set_uniform(m_watermarkUniform, watermark, 1);
    }

    bgfx_set_state(BGFX_STATE_WRITE_RGB | BGFX_STATE_WRITE_A, 0);
    bgfx_submit(kViewBackground, program, 0, BGFX_DISCARD_ALL);
    return true;
}

void SceneRendererBGFX::releaseResources()
{
    // The background textures release their own handle (GpuResourceOwner).
    m_backgrounds.clear();
    m_bgProgramTried = false;
    // After a shutdown, bgfx already freed every handle: just forget them.
    const bool alive = bgfxplugin::context::isAlive();
    auto release = [alive](auto& handle, auto destroy)
    {
        if (alive && handle.idx != UINT16_MAX)
            destroy(handle);
        handle.idx = UINT16_MAX;
    };
    release(m_bgProgram, bgfx_destroy_program);
    release(m_gradientProgram, bgfx_destroy_program);
    release(m_bgTexUniform, bgfx_destroy_uniform);
    release(m_watermarkUniform, bgfx_destroy_uniform);
    release(m_blankTexture, bgfx_destroy_texture);
}

} // namespace sofaglfw::render
