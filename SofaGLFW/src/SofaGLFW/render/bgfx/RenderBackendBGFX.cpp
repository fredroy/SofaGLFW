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
#include <SofaGLFW/render/bgfx/RenderBackendBGFX.h>
#include <SofaGLFW/render/bgfx/BgfxCallback.h>
#include <SofaGLFW/render/bgfx/BgfxNativeWindow.h>
#include <SofaGLFW/render/RenderBackendFactory.h>
#include <SofaGLFW/render/bgfx/SceneRendererBGFX.h>

#define GLFW_INCLUDE_NONE
#include <GLFW/glfw3.h>

#include <sofa/helper/logging/Messaging.h>

#include <algorithm>
#include <cctype>
#include <cstdlib>
#include <string>
#include <utility>


#include <sofa/core/ObjectFactory.h>
#include <sofa/core/visual/VisualParams.h>
#include <sofa/helper/system/PluginManager.h>

#include <sstream>

#include <BGFXPlugin/BGFXIgnoredComponent.h>
#include <BGFXPlugin/Context.h>
#include <BGFXPlugin/DrawToolBGFX.h>
#include <BGFXPlugin/init.h>

namespace sofaglfw::render
{

namespace
{
// Since bgfx API 160 these options describe the swap chain instead of being reset flags
// (their bit values are shared, so the same mask can be split both ways).
constexpr uint32_t kSwapChainFlags = 0
    | BGFX_SWAP_CHAIN_FULLSCREEN_MASK
    | BGFX_SWAP_CHAIN_MSAA_MASK
    | BGFX_SWAP_CHAIN_SRGB_BACKBUFFER
    | BGFX_SWAP_CHAIN_HDR10
    | BGFX_SWAP_CHAIN_HIDPI
    | BGFX_SWAP_CHAIN_TRANSPARENT_BACKBUFFER
    ;
} // namespace

RenderBackendBGFX::RenderBackendBGFX() = default;

RenderBackendBGFX::~RenderBackendBGFX()
{
    terminate();
}

namespace
{

/// Renderer requested with SOFA_BGFX_RENDERER (e.g. vulkan to run the Linux/Windows
/// path on macOS through MoltenVK), or @p fallback when unset or unavailable.
bgfx_renderer_type rendererFromEnvironment(bgfx_renderer_type fallback)
{
    const char* env = std::getenv("SOFA_BGFX_RENDERER");
    if (!env || !*env)
        return fallback;

    std::string name(env);
    std::transform(name.begin(), name.end(), name.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    static const std::pair<const char*, bgfx_renderer_type> kNames[] = {
        { "noop", BGFX_RENDERER_TYPE_NOOP },
        { "d3d11", BGFX_RENDERER_TYPE_DIRECT3D11 },
        { "d3d12", BGFX_RENDERER_TYPE_DIRECT3D12 },
        { "metal", BGFX_RENDERER_TYPE_METAL },
        { "opengl", BGFX_RENDERER_TYPE_OPENGL },
        { "gl", BGFX_RENDERER_TYPE_OPENGL },
        { "opengles", BGFX_RENDERER_TYPE_OPENGLES },
        { "vulkan", BGFX_RENDERER_TYPE_VULKAN },
    };
    for (const auto& [key, type] : kNames)
    {
        if (name != key)
            continue;
        bgfx_renderer_type supported[BGFX_RENDERER_TYPE_COUNT];
        const uint8_t count = bgfx_get_supported_renderers(BGFX_RENDERER_TYPE_COUNT, supported);
        if (std::find(supported, supported + count, type) != supported + count)
            return type;
        msg_warning("RenderBackendBGFX") << "SOFA_BGFX_RENDERER=" << env
                                         << ": this renderer is not compiled in bgfx. Using the default.";
        return fallback;
    }
    msg_warning("RenderBackendBGFX") << "SOFA_BGFX_RENDERER=" << env
        << " is not a known renderer (noop, d3d11, d3d12, metal, opengl, opengles, vulkan). Using the default.";
    return fallback;
}

} // namespace

bool RenderBackendBGFX::initEngine(GLFWwindow* window, uint32_t width, uint32_t height)
{
    SOFA_UNUSED(width);
    SOFA_UNUSED(height);

    m_window = window;


    bgfx_init_t init;
    bgfx_init_ctor(&init);

    m_type = rendererFromEnvironment(m_type);
    init.type = m_type;
    // The renderer's debug/validation layers (Vulkan validation, D3D debug layer...)
    // cost CPU and GPU time every frame: only in Debug builds, or when asked for.
#ifdef NDEBUG
    const char* debugEnv = std::getenv("SOFA_BGFX_DEBUG");
    init.debug = debugEnv && *debugEnv && std::string(debugEnv) != "0";
#else
    init.debug = true;
#endif

    int fbWidth, fbHeight;
    glfwGetFramebufferSize(window, &fbWidth, &fbHeight);

    m_headless = glfwGetPlatform() == GLFW_PLATFORM_NULL;
    if (m_headless)
    {
        // No window handle and an empty swap chain: bgfx creates no back buffer.
        init.swapChain.nwh = nullptr;
        init.swapChain.ndt = nullptr;
        init.swapChain.width = 0;
        init.swapChain.height = 0;
    }
    else
    {
        // The window and its back buffer are described by a swap chain (bgfx API >= 160).
        // Sizes are in framebuffer pixels: bgfx no longer applies the content scale itself.
        init.platformData.type = bgfxNativeWindowHandleType();
        init.swapChain.nwh = bgfxNativeWindowHandle(window);
        init.swapChain.ndt = bgfxNativeDisplayHandle();
        init.swapChain.width = static_cast<uint32_t>(fbWidth);
        init.swapChain.height = static_cast<uint32_t>(fbHeight);
        init.swapChain.flags = m_reset & kSwapChainFlags;
    }
    init.reset = m_reset & ~kSwapChainFlags;
    init.callback = bgfxCallback();

    // No transient buffer sizes: DrawToolBGFX streams all debug geometry (collision models,
    // force fields, many spheres...) through them with the GUI, and bgfx grows them on
    // demand (bgfx API 171), from 6 MB of vertices and 2 MB of indices.
    m_swapChain = init.swapChain;

    m_initialized = bgfx_init(&init);
    if (!m_initialized)
    {
        // bgfx has no context now: no bgfx call is valid.
        msg_error("RenderBackendBGFX") << "Could not initialize bgfx"
            << (m_type == BGFX_RENDERER_TYPE_COUNT ? std::string() : std::string(" with the ") + bgfx_get_renderer_name(m_type) + " renderer")
            << " (native window handle " << init.swapChain.nwh << ").";
        return false;
    }

    bgfxplugin::context::markInitialized();
    msg_info("RenderBackendBGFX") << "bgfx renderer: " << bgfx_get_renderer_name(bgfx_get_renderer_type())
                                  << (m_headless ? " (headless)" : "");

    if (m_headless && !createOffscreenTarget(static_cast<uint32_t>(fbWidth), static_cast<uint32_t>(fbHeight)))
    {
        terminate();
        return false;
    }

    bgfx_set_debug(BGFX_DEBUG_TEXT, BGFX_INVALID_HANDLE, 0);
    bgfx_set_view_clear(0, BGFX_CLEAR_COLOR | BGFX_CLEAR_DEPTH, 0x303030ff, 1.0f, 0);
    return true;
}

void RenderBackendBGFX::resize(uint32_t width, uint32_t height)
{
    resetSwapChain(width, height);
}

uint32_t RenderBackendBGFX::present(GLFWwindow* window)
{
    SOFA_UNUSED(window);
    const uint32_t frame = bgfx_frame(false);
    saveCompletedReadbacks(frame);
    return frame;
}

void RenderBackendBGFX::terminate()
{
    if (!m_initialized)
        return;

    releaseOffscreenTarget();

    // The scene graph still owns BGFXModel components (and their textures), which
    // are destroyed after the GUI: shutdown() makes every such owner free its bgfx
    // handles first, so they are not destroyed later against a dead context.
    bgfxplugin::context::shutdown();
    m_initialized = false;
}

bool RenderBackendBGFX::requestBackbufferScreenshot(GLFWwindow* window, const std::string& path, int compressionLevel)
{
    SOFA_UNUSED(compressionLevel); // the bgfx callback writes PNG
    SOFA_UNUSED(window);
    if (m_headless)
        return requestOffscreenScreenshot(path);

    // Screenshot of the default backbuffer; serviced by the bgfx callback on the
    // next frame.
    bgfx_frame_buffer_handle_t handle = BGFX_INVALID_HANDLE;
    bgfx_request_screen_shot(handle, path.c_str());
    return true;
}

sofa::type::Vec2i RenderBackendBGFX::backbufferViewportSize(GLFWwindow* window) const
{
    // Window units: SceneRendererBGFX applies the framebuffer scale.
    int width = 0, height = 0;
    glfwGetWindowSize(window, &width, &height);
    return { width, height };
}

sofa::type::Vec2i RenderBackendBGFX::readBackbufferPixels(GLFWwindow* window, std::vector<uint8_t>& pixels)
{
    // bgfx reads back asynchronously (screenshots): no synchronous read for video.
    SOFA_UNUSED(window);
    pixels.clear();
    return { 0, 0 };
}

bool RenderBackendBGFX::createOffscreenTarget(uint32_t width, uint32_t height)
{
    const uint32_t maxSize = bgfx_get_caps()->limits.maxTextureSize;
    const auto targetWidth = static_cast<uint16_t>(std::clamp(width, 1u, maxSize));
    const auto targetHeight = static_cast<uint16_t>(std::clamp(height, 1u, maxSize));

    if (m_offscreenTarget.isValid())
        bgfx_destroy_frame_buffer(m_offscreenTarget.frameBuffer); // and its textures
    m_offscreenTarget = createSceneFrameBuffer(targetWidth, targetHeight, getMsaa());
    m_offscreenWidth = targetWidth;
    m_offscreenHeight = targetHeight;

    // Even when invalid: the views must not keep the destroyed handle.
    for (uint16_t view = 0; view < SceneRendererBGFX::kSceneViewCount; ++view)
        bgfx_set_view_frame_buffer(view, m_offscreenTarget.frameBuffer);

    if (!m_offscreenTarget.isValid())
    {
        msg_error("RenderBackendBGFX") << "Could not create the " << targetWidth << "x" << targetHeight
                                       << " offscreen frame buffer.";
        return false;
    }
    return true;
}

bool RenderBackendBGFX::requestOffscreenScreenshot(const std::string& path)
{
    if (!m_initialized || path.empty() || !m_offscreenTarget.isValid())
        return false;

    // An idle read-back of the right size, else a new one: bgfx's frame latency bounds
    // how many are needed.
    Readback* readback = nullptr;
    for (const auto& candidate : m_readbacks)
    {
        if (candidate->path.empty() && candidate->width == m_offscreenWidth && candidate->height == m_offscreenHeight)
        {
            readback = candidate.get();
            break;
        }
    }
    if (!readback)
    {
        auto created = std::make_unique<Readback>();
        created->width = m_offscreenWidth;
        created->height = m_offscreenHeight;
        created->texture = bgfx_create_texture_2d(m_offscreenWidth, m_offscreenHeight, false, 1,
            BGFX_TEXTURE_FORMAT_RGBA8, BGFX_TEXTURE_BLIT_DST | BGFX_TEXTURE_READ_BACK, nullptr, 0);
        if (created->texture.idx == UINT16_MAX)
            return false;
        created->pixels.resize(static_cast<std::size_t>(m_offscreenWidth) * m_offscreenHeight * 4);
        readback = created.get();
        m_readbacks.push_back(std::move(created));
    }

    bgfx_texture_region_t dst{};
    dst.handle = readback->texture;
    dst.width = m_offscreenWidth;
    dst.height = m_offscreenHeight;
    bgfx_texture_region_t src{};
    src.handle = m_offscreenTarget.color;
    src.width = m_offscreenWidth;
    src.height = m_offscreenHeight;
    // In the view following those of the scene: copies the frame being drawn.
    bgfx_blit(SceneRendererBGFX::kSceneViewCount, &dst, &src);
    readback->frame = bgfx_read_texture(&dst, readback->pixels.data());
    readback->path = path;
    return true;
}

void RenderBackendBGFX::saveCompletedReadbacks(uint32_t presentedFrame)
{
    for (const auto& readback : m_readbacks)
    {
        if (readback->path.empty() || presentedFrame < readback->frame)
            continue;
        saveRgba8Screenshot(readback->path.c_str(), readback->width, readback->height, readback->width * 4u,
                            readback->pixels.data(), /*bgra*/ false,
                            /*bottomUp*/ bgfx_get_caps()->originBottomLeft);
        readback->path.clear();
    }
}

void RenderBackendBGFX::releaseOffscreenTarget()
{
    // The last frames are still being read back, into memory released below.
    const auto isPending = [](const auto& readback) { return !readback->path.empty(); };
    while (std::any_of(m_readbacks.begin(), m_readbacks.end(), isPending))
        saveCompletedReadbacks(bgfx_frame(false));

    for (const auto& readback : m_readbacks)
        bgfx_destroy_texture(readback->texture);
    m_readbacks.clear();

    if (m_offscreenTarget.isValid())
        bgfx_destroy_frame_buffer(m_offscreenTarget.frameBuffer);
    m_offscreenTarget = {};
}

std::unique_ptr<sofa::helper::visual::DrawTool> RenderBackendBGFX::makeDrawTool()
{
    return std::make_unique<bgfxplugin::DrawToolBGFX>();
}

void RenderBackendBGFX::configureVisualParams()
{
    // bgfx manages its own render state; nothing to advertise via API_OpenGL.
}

void RenderBackendBGFX::registerVisualModelAliases()
{
    // The modules defining the names aliased below. Registered after the aliases (by a
    // scene's RequiredPlugin: runSofaGLFW loads no plugin list), they would log that these
    // names already exist. Register them first, as runSofa's plugin list does: the aliases
    // then replace their classes silently, and their later registration is skipped.
    // Modules missing from the build (Sofa.GL without OpenGL) are skipped quietly.
    using sofa::helper::system::PluginManager;
    auto& pluginManager = PluginManager::getInstance();
    for (const char* module : { "Sofa.Component.Visual",
                                "Sofa.GL.Component.Rendering3D",
                                "Sofa.GL.Component.Rendering2D",
                                "Sofa.GL.Component.Engine" })
    {
        if (!pluginManager.pluginIsLoaded(module))
        {
            if (pluginManager.findPlugin(module).empty())
                continue;
            std::ostringstream errlog;
            const auto status = pluginManager.loadPlugin(module, PluginManager::getDefaultSuffix(), true, true, &errlog);
            if (status != PluginManager::PluginLoadStatus::SUCCESS
                && status != PluginManager::PluginLoadStatus::ALREADY_LOADED)
            {
                continue;
            }
            pluginManager.init(pluginManager.isPluginLoaded(module).first);
        }
        sofa::core::ObjectFactory::getInstance()->registerObjectsFromPlugin(module);
    }

    bgfxplugin::registerComponents(sofa::core::ObjectFactory::getInstance());

    sofa::core::ObjectFactory::ClassEntry::SPtr classVisualModel;
    sofa::core::ObjectFactory::AddAlias("VisualModel", "BGFXModel", true, &classVisualModel);
    sofa::core::ObjectFactory::AddAlias("OglModel", "BGFXModel", true, &classVisualModel);

    // The bgfx counterparts of Sofa.GL components, under their GL names.
    for (const auto& [glName, bgfxName] : { std::pair{ "OglLabel", "BGFXLabel" },
                                            std::pair{ "OglSceneFrame", "BGFXSceneFrame" },
                                            std::pair{ "OglColorMap", "BGFXColorMap" },
                                            std::pair{ "DataDisplay", "BGFXDataDisplay" },
                                            std::pair{ "MergeVisualModels", "BGFXMergeVisualModels" } })
    {
        sofa::core::ObjectFactory::ClassEntry::SPtr entry;
        sofa::core::ObjectFactory::AddAlias(glName, bgfxName, true, &entry);
    }

    // The other Sofa.GL components (lights, shaders...) would call GL without a context.
    bgfxplugin::ignoreGLOnlyComponents(sofa::core::ObjectFactory::getInstance());

    // Replaced by the line above, unless its module is missing. As an alias, it would leave this
    // module without any component, which RequiredPlugin reports.
    if (!sofa::core::ObjectFactory::HasCreator("TextureInterpolation"))
        sofa::core::ObjectFactory::AddAlias("TextureInterpolation", "BGFXTextureInterpolation");
}

void RenderBackendBGFX::applyReset()
{
    if (!m_initialized || !m_window)
        return;
    int w, h;
    glfwGetFramebufferSize(m_window, &w, &h); // pixels, as initEngine
    resetSwapChain(static_cast<uint32_t>(w), static_cast<uint32_t>(h));
}

void RenderBackendBGFX::resetSwapChain(uint32_t width, uint32_t height)
{
    if (!m_initialized)
        return;
    if (m_headless) // no swap chain
    {
        createOffscreenTarget(width, height);
        return;
    }
    m_swapChain.width = width;
    m_swapChain.height = height;
    m_swapChain.flags = m_reset & kSwapChainFlags;
    bgfx_reset(m_reset & ~kSwapChainFlags, &m_swapChain);
}

void RenderBackendBGFX::setVsync(bool enabled)
{
    if (enabled)
        m_reset |= BGFX_RESET_VSYNC;
    else
        m_reset &= ~BGFX_RESET_VSYNC;
    applyReset();
}

void RenderBackendBGFX::setMsaa(int level)
{
    // The highest level of bgfx up to the one asked for (any number, with --msaa_samples).
    m_reset &= ~BGFX_RESET_MSAA_MASK;
    m_reset |= level >= 16 ? BGFX_RESET_MSAA_X16
             : level >= 8  ? BGFX_RESET_MSAA_X8
             : level >= 4  ? BGFX_RESET_MSAA_X4
             : level >= 2  ? BGFX_RESET_MSAA_X2
                           : BGFX_RESET_NONE;
    applyReset();
}

int RenderBackendBGFX::getMsaa() const
{
    const uint32_t msaa = m_reset & BGFX_RESET_MSAA_MASK;
    if (msaa == BGFX_RESET_MSAA_X16) return 16;
    if (msaa == BGFX_RESET_MSAA_X8)  return 8;
    if (msaa == BGFX_RESET_MSAA_X4)  return 4;
    if (msaa == BGFX_RESET_MSAA_X2)  return 2;
    return 0;
}

namespace
{
using Style = bgfxplugin::DrawToolBGFX::Style;
constexpr std::pair<Style, const char*> kStyles[] = {
    { Style::Studio, "Studio" },
    { Style::Classic, "Classic" },
};
} // namespace

std::vector<std::string> RenderBackendBGFX::renderStyles(RenderStyleScope /*scope*/) const
{
    std::vector<std::string> names;
    for (const auto& [style, name] : kStyles)
        names.emplace_back(name);
    return names;
}

void RenderBackendBGFX::setRenderStyle(sofa::helper::visual::DrawTool& drawTool, RenderStyleScope scope,
                                       const std::string& style)
{
    auto* tool = dynamic_cast<bgfxplugin::DrawToolBGFX*>(&drawTool);
    for (const auto& [value, name] : kStyles)
    {
        if (!tool || style != name)
            continue;
        if (scope == RenderStyleScope::Debug)
            tool->setStyle(value);
        else
            tool->setVisualModelStyle(value);
    }
}

std::vector<std::string> RenderBackendBGFX::ambientOcclusionStyles() const
{
    for (const auto& [style, name] : kStyles)
        if (style == Style::Studio)
            return { name };
    return {};
}

void RenderBackendBGFX::setAmbientOcclusionEnabled(sofa::helper::visual::DrawTool& drawTool, bool enabled)
{
    if (auto* tool = dynamic_cast<bgfxplugin::DrawToolBGFX*>(&drawTool))
        tool->setAmbientOcclusionEnabled(enabled);
}

bool RenderBackendBGFX::isAmbientOcclusionEnabled(const sofa::helper::visual::DrawTool& drawTool) const
{
    const auto* tool = dynamic_cast<const bgfxplugin::DrawToolBGFX*>(&drawTool);
    return tool && tool->isAmbientOcclusionEnabled();
}

std::vector<std::string> RenderBackendBGFX::shadowStyles() const
{
    return ambientOcclusionStyles(); // the same passes: the Studio style's
}

void RenderBackendBGFX::setShadowsEnabled(sofa::helper::visual::DrawTool& drawTool, bool enabled)
{
    if (auto* tool = dynamic_cast<bgfxplugin::DrawToolBGFX*>(&drawTool))
        tool->setShadowsEnabled(enabled);
}

bool RenderBackendBGFX::areShadowsEnabled(const sofa::helper::visual::DrawTool& drawTool) const
{
    const auto* tool = dynamic_cast<const bgfxplugin::DrawToolBGFX*>(&drawTool);
    return tool && tool->areShadowsEnabled();
}

std::vector<std::string> RenderBackendBGFX::reflectionStyles() const
{
    return ambientOcclusionStyles(); // the Studio style's PBR
}

void RenderBackendBGFX::setReflectionsEnabled(sofa::helper::visual::DrawTool& drawTool, bool enabled)
{
    if (auto* tool = dynamic_cast<bgfxplugin::DrawToolBGFX*>(&drawTool))
        tool->setReflectionsEnabled(enabled);
}

bool RenderBackendBGFX::areReflectionsEnabled(const sofa::helper::visual::DrawTool& drawTool) const
{
    const auto* tool = dynamic_cast<const bgfxplugin::DrawToolBGFX*>(&drawTool);
    return tool && tool->areReflectionsEnabled();
}

std::vector<std::string> RenderBackendBGFX::lineFadeStyles() const
{
    return ambientOcclusionStyles(); // the Studio style, of the debug drawing and of the visual models
}

void RenderBackendBGFX::setLineFadeEnabled(sofa::helper::visual::DrawTool& drawTool, bool enabled)
{
    if (auto* tool = dynamic_cast<bgfxplugin::DrawToolBGFX*>(&drawTool))
        tool->setLineFadeEnabled(enabled);
}

bool RenderBackendBGFX::isLineFadeEnabled(const sofa::helper::visual::DrawTool& drawTool) const
{
    const auto* tool = dynamic_cast<const bgfxplugin::DrawToolBGFX*>(&drawTool);
    return tool && tool->isLineFadeEnabled();
}

std::vector<std::string> RenderBackendBGFX::seeThroughStyles() const
{
    return renderStyles(RenderStyleScope::Debug);
}

void RenderBackendBGFX::setSeeThroughEnabled(sofa::helper::visual::DrawTool& drawTool, bool enabled)
{
    if (auto* tool = dynamic_cast<bgfxplugin::DrawToolBGFX*>(&drawTool))
        tool->setSeeThroughEnabled(enabled);
}

bool RenderBackendBGFX::isSeeThroughEnabled(const sofa::helper::visual::DrawTool& drawTool) const
{
    const auto* tool = dynamic_cast<const bgfxplugin::DrawToolBGFX*>(&drawTool);
    return tool && tool->isSeeThroughEnabled();
}

std::string RenderBackendBGFX::getRenderStyle(const sofa::helper::visual::DrawTool& drawTool, RenderStyleScope scope) const
{
    if (const auto* tool = dynamic_cast<const bgfxplugin::DrawToolBGFX*>(&drawTool))
    {
        const auto current = scope == RenderStyleScope::Debug ? tool->getStyle() : tool->getVisualModelStyle();
        for (const auto& [value, name] : kStyles)
            if (current == value)
                return name;
    }
    return {};
}

// Self-register this backend at static-init time.
static const RenderBackendRegistrar s_registrar(
    RenderAPI::BGFX,
    [] { return std::unique_ptr<IRenderBackend>(new RenderBackendBGFX()); },
    [] { return std::unique_ptr<ISceneRenderer>(new SceneRendererBGFX()); });

} // namespace sofaglfw::render
