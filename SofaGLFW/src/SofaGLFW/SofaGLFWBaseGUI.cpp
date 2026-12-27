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
#include <SofaGLFW/SofaGLFWBaseGUI.h>

#define GLFW_INCLUDE_NONE
#include <GLFW/glfw3.h>

#include <SofaGLFW/SofaGLFWWindow.h>
#include <SofaGLFW/config.h>

#include <SofaGLFW/SofaGLFWMouseManager.h>

#include <SofaGLFW/render/IRenderBackend.h>
#include <SofaGLFW/render/IVideoRecorder.h>
#include <SofaGLFW/render/RenderBackendFactory.h>

#include <sofa/helper/logging/Messaging.h>
#include <sofa/helper/AdvancedTimer.h>
#include <sofa/helper/io/STBImage.h>
#include <sofa/helper/system/FileRepository.h>
#include <sofa/helper/system/FileSystem.h>
#include <sofa/core/visual/VisualParams.h>
#include <sofa/core/objectmodel/BaseClassNameHelper.h>
#include <sofa/core/objectmodel/KeypressedEvent.h>
#include <sofa/core/objectmodel/KeyreleasedEvent.h>
#include <sofa/simulation/Node.h>
#include <sofa/simulation/Simulation.h>
#include <sofa/simulation/SimulationLoop.h>
#include <sofa/component/visual/VisualStyle.h>
#include <sofa/component/visual/LineAxis.h>
#include <sofa/component/setting/BackgroundSetting.h>
#include <sofa/gui/common/BaseViewer.h>
#include <sofa/gui/common/BaseGUI.h>
#include <sofa/gui/common/PickHandler.h>

#include <sofa/helper/system/SetDirectory.h>
#include <sofa/helper/Utils.h>

#if SOFAGLFW_HAVE_SOFA_GUI_BATCH
#include <sofa/gui/batch/ProgressBar.h>
#endif

#include <algorithm>
#include <chrono>
#include <filesystem>
#include <iomanip>
#include <map>
#include <system_error>

using namespace sofa;
using namespace sofa::gui::common;

using std::endl;
using namespace sofa::type;
using namespace sofa::defaulttype;
using namespace sofa::simulation;
using namespace sofa::gui::common;
using namespace  core::visual;
using namespace component::visual;
using namespace core::objectmodel;

namespace
{
    /// gluUnProject: @p modelview and @p projection are OpenGL (column-major) arrays,
    /// as VisualParams stores them.
    template<class Real>
    bool glhUnProjectf(Real winx, Real winy, Real winz, Real* modelview, Real* projection, const core::visual::VisualParams::Viewport& viewport, Real* objectCoordinate)
    {
        // sofa::type::Mat reads an array row by row: transpose the column-major ones.
        const sofa::type::Mat<4, 4, Real> matModelview = sofa::type::Mat<4, 4, Real>(modelview).transposed();
        const sofa::type::Mat<4, 4, Real> matProjection = sofa::type::Mat<4, 4, Real>(projection).transposed();

        sofa::type::Mat<4, 4, Real> m, A;
        sofa::type::Vec<4, Real> in, out;

        A = matProjection * matModelview;
        const bool canInvert = sofa::type::invertMatrix(m, A);
        assert(canInvert);
        SOFA_UNUSED(canInvert);

        //Transformation of normalized coordinates between -1 and 1
        in[0] = (winx - (Real)viewport[0]) / (Real)viewport[2] * 2.0 - 1.0;
        in[1] = (winy - (Real)viewport[1]) / (Real)viewport[3] * 2.0 - 1.0;
        in[2] = 2.0 * winz - 1.0;
        in[3] = 1.0;
        //Objects coordinates
        out = m * in;

        if (sofa::helper::isEqual(out[3], 0.0))
            return false;
        out[3] = 1.0 / out[3];
        objectCoordinate[0] = out[0] * out[3];
        objectCoordinate[1] = out[1] * out[3];
        objectCoordinate[2] = out[2] * out[3];
        return true;
    }
}

namespace sofaglfw
{

SofaGLFWBaseGUI::SofaGLFWBaseGUI()
{
    m_guiEngine = std::make_shared<NullGUIEngine>();
}

SofaGLFWBaseGUI::~SofaGLFWBaseGUI()
{
    terminate();
}

core::sptr<Node> SofaGLFWBaseGUI::getRootNode() const
{
    return this->groot;
}

bool SofaGLFWBaseGUI::init(int nbMSAASamples)
{
    if (m_bGlfwIsInitialized)
        return true;

    setErrorCallback();

    // on macOS, glfwInit change the current working directory...
    // giving this hint avoids doing the change
#if defined(__APPLE__)
    glfwInitHint(GLFW_COCOA_CHDIR_RESOURCES, GLFW_FALSE);
#endif

    // Wayland is not fully supported in GLFW
    // this will force using X11 on wayland (XWayland)
#if defined(SOFAGLFW_USEX11_INTERNAL)
    int platform = GLFW_PLATFORM_X11;
#else
    int platform = GLFW_ANY_PLATFORM;
#endif

    // Resolve the rendering backend at runtime.
    auto& factory = render::RenderBackendFactory::getInstance();
    m_renderAPI = factory.resolve(m_preferredRenderAPI);

    // Offscreen, bgfx needs no window: GLFW's null platform provides one without any
    // display, and RenderBackendBGFX renders into a frame buffer. OpenGL needs the
    // context of a real window, created hidden.
    if (m_bOffscreen && m_renderAPI == render::RenderAPI::BGFX)
        platform = GLFW_PLATFORM_NULL;

    // the hint is sticky, hence always set explicitly
    glfwInitHint(GLFW_PLATFORM, platform);

    if (glfwInit() == GLFW_TRUE)
    {
        m_backend = factory.createBackend(m_renderAPI);

        if (!m_backend)
        {
            msg_error("SofaGLFWBaseGUI") << "No rendering backend available (need Sofa.GL or BGFXPlugin).";
            return false;
        }
        msg_info("SofaGLFWBaseGUI") << "Using " << render::toString(m_renderAPI) << " rendering backend.";

        // defined samples for MSAA (min = 0, max = 32)
        m_nbMSAASamples = std::clamp(nbMSAASamples, 0, 32);

        // GLFW window/context hints depend on the backend: bgfx manages the
        // surface itself (GLFW_NO_API), OpenGL needs a GLFW-created context.
        if (m_backend->needsGlfwContext())
        {
            glfwWindowHint(GLFW_SAMPLES, m_nbMSAASamples);
        }
        else
        {
            glfwWindowHint(GLFW_CLIENT_API, GLFW_NO_API);
        }

        m_drawTool = m_backend->makeDrawTool();
        m_backend->configureVisualParams();
        m_backend->registerVisualModelAliases();

        // A concrete video recorder is registered by the OpenGL code (VideoRecorderGL),
        // but it can only be fed by a backend reading its frames back synchronously:
        // on bgfx, recording would start ffmpeg and never deliver a frame.
        if (m_backend->supportsVideoCapture())
            m_videoRecorder = render::createVideoRecorder();

        m_bGlfwIsInitialized = true;
        return true;
    }
    else
    {
        msg_error("SofaGLFWBaseGUI") << "Cannot initialize GLFW";
        return false;
    }
}

void SofaGLFWBaseGUI::setErrorCallback() const
{
    glfwSetErrorCallback(error_callback);
}

void SofaGLFWBaseGUI::setSimulation(NodeSPtr groot, const std::string& filename)
{
    this->groot = groot;
    this->sceneFileName = filename;

    sofa::core::visual::VisualParams::defaultInstance()->drawTool() = m_drawTool.get();

    if (this->groot)
    {
        // Initialize the pick handler
        this->pick->init(this->groot.get());
        m_sofaGLFWMouseManager.setPickHandler(getPickHandler());
    }

    m_guiEngine->setSimulation(groot, filename);
}

void SofaGLFWBaseGUI::setSimulationIsRunning(bool running)
{
    if (this->groot)
    {
        this->groot->setAnimate(running);
    }
}


bool SofaGLFWBaseGUI::simulationIsRunning() const
{
    if (this->groot)
    {
        return this->groot->getAnimate();
    }

    return false;
}

void SofaGLFWBaseGUI::setSizeW(int width)
{
    m_windowWidth = width;
}

void SofaGLFWBaseGUI::setSizeH(int height)
{
    m_windowHeight = height;
}

int SofaGLFWBaseGUI::getWidth()
{
    return m_windowWidth;
}

int SofaGLFWBaseGUI::getHeight()
{
    return m_windowHeight;
}

void SofaGLFWBaseGUI::redraw()
{
}

void SofaGLFWBaseGUI::drawScene()
{
}

void SofaGLFWBaseGUI::viewAll()
{
}

void SofaGLFWBaseGUI::saveView()
{
}

void SofaGLFWBaseGUI::changeCamera(BaseCamera::SPtr newCamera)
{
    for (auto& w : s_mapWindows)
    {
        w.second->setCamera(newCamera);
    }
}

void SofaGLFWBaseGUI::restoreCamera(BaseCamera::SPtr camera)
{
    if (camera)
    {
        const std::string viewFileName = this->getSceneFileName() + std::string(this->getCameraFileExtension());
        if (helper::system::FileSystem::isFile(viewFileName))
        {
            if (camera->importParametersFromFile(viewFileName))
            {
                msg_info("GUI") << "Current camera parameters have been imported from " << viewFileName << " .";
            }
            else
            {
                msg_error("GUI") << "Could not import camera parameters from " << viewFileName << " .";
            }
        }
    }
}

void SofaGLFWBaseGUI::setWindowIcon(GLFWwindow* glfwWindow)
{
    //STBImage relies on DataRepository to find files: it must be extended with the resource files from this plugin
    helper::system::DataRepository.addFirstPath(SOFAGLFW_RESOURCES_DIR);

    helper::io::STBImage img;
    if (img.load("SOFA.png"))
    {
        GLFWimage images[1];
        images[0].height = img.getHeight();
        images[0].width = img.getWidth();
        images[0].pixels = img.getPixels();
        glfwSetWindowIcon(glfwWindow, 1, images);
    }
    helper::system::DataRepository.removePath(SOFAGLFW_RESOURCES_DIR);
}

bool SofaGLFWBaseGUI::createWindow(int width, int height, const char* title, bool fullscreenAtStartup)
{
    // The window of a backend that has only one shows the scenes set after the first one too: its
    // renderer and its GUI engine go on.
    const bool reuseWindow = s_mapWindows.contains(m_firstWindow) && !m_backend->supportsSeveralWindows();
    if (!reuseWindow)
        m_guiEngine->init();

    if (this->groot == nullptr)
    {
        msg_error("SofaGLFWBaseGUI") << "No simulation root has been defined. Quitting.";
        return false;
    }

    // Sofa.GL components created before init() (a scene built, then the GUI created, as
    // SofaPython3 scripts do) were not replaced by bgfx's: they would call OpenGL without
    // an OpenGL context. SofaGLFWGUI::CreateGUI picks the OpenGL backend for such a scene
    // when it can; otherwise refuse it.
    if (m_renderAPI == render::RenderAPI::BGFX && hasOpenGLComponents(this->groot.get()))
    {
        msg_error("SofaGLFWBaseGUI") << "The scene holds OpenGL components (Sofa.GL) created before the GUI, "
                                        "which the bgfx rendering backend cannot run: no window is opened. "
                                        "Create the GUI before loading the scene, or use the OpenGL backend "
                                        "(SOFA_RENDER_API=opengl).";
        if (reuseWindow)
            this->groot = nullptr; // nor drawn in the window of the previous scene
        return false;
    }

    if (reuseWindow)
    {
        msg_info("SofaGLFWBaseGUI") << "The " << render::toString(m_renderAPI)
                                    << " rendering backend has a single window: it shows the new scene.";
        changeCamera(this->currentCamera);
        setWindowTitle(m_firstWindow, title);
        return true;
    }

    // the hint is sticky, hence always set explicitly
    glfwWindowHint(GLFW_VISIBLE, m_bOffscreen ? GLFW_FALSE : GLFW_TRUE);

    if (m_bOffscreen && fullscreenAtStartup)
    {
        msg_warning("SofaGLFWBaseGUI") << "Fullscreen is ignored in offscreen mode.";
        fullscreenAtStartup = false;
    }

    GLFWwindow* glfwWindow = nullptr;
    if (fullscreenAtStartup)
    {
        GLFWmonitor* primaryMonitor = glfwGetPrimaryMonitor();
        const GLFWvidmode* mode = glfwGetVideoMode(primaryMonitor);

        m_lastWindowWidth = width;
        m_lastWindowHeight = height;
        m_lastWindowPositionX = 100;
        m_lastWindowPositionY = 100;

        setWindowHeight(height);
        setWindowWidth(width);

        glfwWindow = glfwCreateWindow(mode->width, mode->height, title, primaryMonitor, m_firstWindow);
    }
    else
    {
        glfwWindow = glfwCreateWindow(width > 0 ? width : 100, height > 0 ? height : 100, title, nullptr, m_firstWindow);
    }
    if (!glfwWindow)
    {
        msg_error("SofaGLFWBaseGUI") << "Could not create the window.";
        return false;
    }
    s_numberOfActiveWindows++;

#ifndef __APPLE__ // Apple implies Cocoa and Cocoa does not support icon for the window
    if (!m_bOffscreen)
    {
        setWindowIcon(glfwWindow);
    }
#endif

    if (!m_firstWindow)
        m_firstWindow = glfwWindow;

    if (glfwWindow)
    {

        glfwSetKeyCallback(glfwWindow, key_callback);
        glfwSetCursorPosCallback(glfwWindow, cursor_position_callback);
        glfwSetMouseButtonCallback(glfwWindow, mouse_button_callback);
        glfwSetScrollCallback(glfwWindow, scroll_callback);
        glfwSetWindowCloseCallback(glfwWindow, close_callback);
        // this set empty callbacks
        // solve a crash when glfw is quitting and tries to use nullptr callbacks
        // could be potentially useful in the future anyway
        glfwSetWindowFocusCallback(glfwWindow, window_focus_callback);
        glfwSetCursorEnterCallback(glfwWindow, cursor_enter_callback);
        glfwSetMonitorCallback(monitor_callback);
        glfwSetCharCallback(glfwWindow, character_callback);
        glfwSetWindowContentScaleCallback(glfwWindow, content_scale_callback);
        glfwSetFramebufferSizeCallback(glfwWindow, framebuffer_size_callback);

        glfwSetWindowUserPointer(glfwWindow, this);

        makeCurrentContext(glfwWindow);

        s_mapGUIs[glfwWindow] = this;

        // Apply the persisted rendering preferences (vsync/MSAA) BEFORE initializing
        // the engine: some backends (bgfx/Metal) bake these into the swapchain at
        // init time, so toggling them afterwards would leave the window in the wrong
        // state for a while. Before init, setVsync/setMsaa only update the reset
        // flags (applyReset() early-returns until initialized), so initEngine picks
        // up the correct state from frame 0.
        const auto renderCfg = m_guiEngine->getInitialRenderConfig();
        m_backend->setMsaa(renderCfg.msaa.value_or(m_nbMSAASamples));
        m_backend->setVsync(renderCfg.vsync);
        if (!renderCfg.debugDrawStyle.empty())
            setRenderStyle(render::RenderStyleScope::Debug, renderCfg.debugDrawStyle);
        if (!renderCfg.visualStyle.empty())
            setRenderStyle(render::RenderStyleScope::Visual, renderCfg.visualStyle);
        if (renderCfg.ambientOcclusion)
            setAmbientOcclusionEnabled(*renderCfg.ambientOcclusion);
        if (renderCfg.shadows)
            setShadowsEnabled(*renderCfg.shadows);
        if (renderCfg.reflections)
            setReflectionsEnabled(*renderCfg.reflections);
        if (renderCfg.lineFade)
            setLineFadeEnabled(*renderCfg.lineFade);
        if (renderCfg.seeThrough)
            setSeeThroughEnabled(*renderCfg.seeThrough);

        if (!m_backend->initEngine(glfwWindow, static_cast<uint32_t>(width), static_cast<uint32_t>(height)))
        {
            msg_error("SofaGLFWBaseGUI") << "Could not initialize the " << render::toString(m_renderAPI)
                                         << " rendering backend: no window is opened.";
            s_mapGUIs.erase(glfwWindow);
            if (m_firstWindow == glfwWindow)
                m_firstWindow = nullptr;
            s_numberOfActiveWindows--;
            glfwDestroyWindow(glfwWindow);
            return false;
        }

        m_guiEngine->initBackend(glfwWindow);

        SofaGLFWWindow* sofaWindow = new SofaGLFWWindow(glfwWindow, this->currentCamera, m_renderAPI);

        s_mapWindows[glfwWindow] = sofaWindow;

        return true;
    }

    return false;

}
void SofaGLFWBaseGUI::updateViewportPosition(const float viewportPositionX, const float viewportPositionY)
{
    m_viewPortPosition = { viewportPositionX, viewportPositionY };
}

void SofaGLFWBaseGUI::resizeWindow(int width, int height)
{
    if (hasWindow())
    {
        glfwSetWindowSize(m_firstWindow, width, height);
    }
}

void SofaGLFWBaseGUI::destroyWindow()
{
}

GLFWmonitor* SofaGLFWBaseGUI::getCurrentMonitor(GLFWwindow *glfwWindow)
{
    int monitorsCount, i;
    int windowsX, windowsY, windowsWidth, windowsHeight;
    int monitorX, monitorY, monitorWidth, monitorHeight;
    int overlap, bestOverlap;
    GLFWmonitor *bestMonitor;
    GLFWmonitor **monitors;
    const GLFWvidmode *mode;

    bestOverlap = 0;
    bestMonitor = nullptr;

    glfwGetWindowPos(glfwWindow, &windowsX, &windowsY);
    glfwGetWindowSize(glfwWindow, &windowsWidth, &windowsHeight);
    monitors = glfwGetMonitors(&monitorsCount);
    for (i=0; i<monitorsCount; i++)
    {
        mode = glfwGetVideoMode(monitors[i]);
        glfwGetMonitorPos(monitors[i], &monitorX, &monitorY);
        monitorWidth = mode->width;
        monitorHeight = mode->height;

        overlap = std::max(0, std::min(windowsX + windowsWidth, monitorX + monitorWidth) - std::max(windowsX, monitorX)) *
                  std::max(0, std::min(windowsY + windowsHeight, monitorY + monitorHeight) - std::max(windowsY, monitorY));

        if (bestOverlap < overlap)
        {
            bestOverlap = overlap;
            bestMonitor = monitors[i];
        }
    }

    return bestMonitor;
}


bool SofaGLFWBaseGUI::isFullScreen(GLFWwindow* glfwWindow) const
{
    if (hasWindow())
    {
        glfwWindow = (!glfwWindow) ? m_firstWindow : glfwWindow;
        return glfwGetWindowMonitor(glfwWindow) != nullptr;
    }
    return false;
}

void SofaGLFWBaseGUI::switchFullScreen(GLFWwindow* glfwWindow, unsigned int /* screenID */)
{
    if (m_bOffscreen)
    {
        msg_warning("SofaGLFWBaseGUI") << "Cannot switch to fullscreen in offscreen mode.";
        return;
    }

    if (hasWindow())
    {
        // only manage the first window for now
        // and the main screen
        glfwWindow = (!glfwWindow) ? m_firstWindow : glfwWindow;

        bool isFullScreen = glfwGetWindowMonitor(glfwWindow) != nullptr;

        if (!isFullScreen)
        {
            // backup window position and window size
            glfwGetWindowPos(glfwWindow, &m_lastWindowPositionX, &m_lastWindowPositionY);
            glfwGetWindowSize(glfwWindow, &m_lastWindowWidth, &m_lastWindowHeight);

            GLFWmonitor* monitor = getCurrentMonitor(glfwWindow);
            const GLFWvidmode* mode = glfwGetVideoMode(monitor);

            glfwSetWindowMonitor(glfwWindow, monitor, 0, 0, mode->width, mode->height, GLFW_DONT_CARE);
        }
        else
        {
            glfwSetWindowAttrib(glfwWindow, GLFW_DECORATED, GLFW_TRUE);
            glfwSetWindowMonitor(glfwWindow, nullptr, m_lastWindowPositionX, m_lastWindowPositionY, m_lastWindowWidth, m_lastWindowHeight, GLFW_DONT_CARE);
        }
    }
    else
    {
        msg_error("SofaGLFWBaseGUI") << "No window to set fullscreen"; // can happen with runSofa/BaseGUI
    }
}

void SofaGLFWBaseGUI::setWindowBackgroundColor(const RGBAColor& newColor, unsigned int /* windowID */)
{
    // only manage the first window for now
    if (hasWindow())
    {
        s_mapWindows[m_firstWindow]->setBackgroundColor(newColor);
    }
    else
    {
        msg_error("SofaGLFWBaseGUI") << "No window to set the background in";// can happen with runSofa/BaseGUI
    }
}


void SofaGLFWBaseGUI::setWindowBackgroundImage(const std::string& filename, unsigned int /* windowID */)
{
    if (hasWindow())
    {
        s_mapWindows[m_firstWindow]->setBackgroundImage(filename);
    }
    else
    {
        msg_error("SofaGLFWBaseGUI") << "No window to set the background in";// can happen with runSofa/BaseGUI
    }
}

void SofaGLFWBaseGUI::setWindowBackgroundGradient(const RGBAColor& top, const RGBAColor& bottom,
                                                  const std::string& watermarkFileName, unsigned int /* windowID */)
{
    if (hasWindow())
    {
        s_mapWindows[m_firstWindow]->setBackgroundGradient(top, bottom, watermarkFileName);
    }
    else
    {
        msg_error("SofaGLFWBaseGUI") << "No window to set the background in";// can happen with runSofa/BaseGUI
    }
}

void SofaGLFWBaseGUI::setWindowTitle(GLFWwindow* window, const char* title)
{
    if(hasWindow())
    {
        auto* glfwWindow = (window) ? window : m_firstWindow ;
        glfwSetWindowTitle(glfwWindow, title);
    }
    else
    {
        msg_error("SofaGLFWBaseGUI") << "No window to set the title on";// can happen with runSofa/BaseGUI
    }
}

void SofaGLFWBaseGUI::makeCurrentContext(GLFWwindow* glfwWindow)
{
    m_backend->makeCurrent(glfwWindow);
}

std::size_t SofaGLFWBaseGUI::runLoop(std::size_t targetNbIterations)
{
    if (!this->groot)
    {
        msg_error("SofaGLFWBaseGUI") << "Cannot start main loop: root node is invalid";
        return 0;
    }

    m_vparams = VisualParams::defaultInstance();
    m_viewPortWidth = m_vparams->viewport()[2];
    m_viewPortHeight = m_vparams->viewport()[3];

    bool running = true;
    std::size_t currentNbIterations = 0;
    std::stringstream tmpStr;
    std::vector<uint8_t> pixels;

#if SOFAGLFW_HAVE_SOFA_GUI_BATCH
    std::unique_ptr<sofa::gui::batch::ProgressBar> progressBar;
    if (targetNbIterations > 0 && !m_bHideProgressBar)
    {
        progressBar = std::make_unique<sofa::gui::batch::ProgressBar>(static_cast<int>(targetNbIterations));
    }
#endif

    const auto startTime = std::chrono::steady_clock::now();

    while (s_numberOfActiveWindows > 0 && running)
    {
        SIMULATION_LOOP_SCOPE

        // Keep running
        runStep();
        sofa::type::vector<std::pair<GLFWwindow*, SofaGLFWWindow*>> closedWindows;

        for (auto& [glfwWindow, sofaGlfwWindow] : s_mapWindows)
        {
            if (glfwWindow && sofaGlfwWindow)
            {
                // while user did not request to close this window (i.e press escape), draw
                if (!glfwWindowShouldClose(glfwWindow) && !m_guiEngine->isTerminated())
                {
                    makeCurrentContext(glfwWindow);

                    m_guiEngine->beforeDraw(glfwWindow);
                    sofaGlfwWindow->draw(this->groot, m_vparams);

                    drawSelection(m_vparams);

                    m_guiEngine->afterDraw();

                    // Capture the frame before startFrame() presents it: GL reads the
                    // back buffer, which is undefined after the swap, and bgfx services
                    // a screenshot request with the frame submitted after it.
                    // Read framebuffer for video recording (only supported by
                    // backends providing synchronous read-back; no-op otherwise)
                    if(this->groot->getAnimate() && this->m_bVideoRecording && m_videoRecorder)
                    {
                        const auto [width, height] = this->m_guiEngine->getFrameBufferPixels(pixels);
                        if (width > 0 && height > 0)
                            m_videoRecorder->addFrame(pixels.data(), width, height);
                    }

                    if (this->groot->getAnimate() && !m_frameOutputDirectory.empty())
                    {
                        saveCurrentFrame();
                    }

                    if (!m_pendingScreenshotPath.empty())
                    {
                        m_guiEngine->saveNamedScreenshot(this, m_pendingScreenshotPath, -1);
                        m_pendingScreenshotPath.clear();
                    }

                    m_guiEngine->startFrame(this);
                    m_guiEngine->endFrame();

                    m_viewPortHeight = m_vparams->viewport()[3];
                    m_viewPortWidth = m_vparams->viewport()[2];
                }
                else
                {
                    // otherwise close this window
                    closedWindows.emplace_back(glfwWindow, sofaGlfwWindow);
                }
            }
        }

        glfwPollEvents();

        // the engine must be terminated before the window
        if (s_numberOfActiveWindows == closedWindows.size())
        {
            // could be not necessary if m_guiEngine already terminated but we may need it if GLFW closed itself. (typically escape key)
            m_guiEngine->terminate();
            m_guiEngine.reset();

            // The renderer too, while its windows exist: bgfx presents its last
            // frames to the window when it shuts down.
            for (auto& [glfwWindow, sofaGlfwWindow] : closedWindows)
                sofaGlfwWindow->releaseResources();
            shutdownRenderer();
        }

        for (auto& [glfwWindow, sofaGlfwWindow] : closedWindows)
        {
            sofaGlfwWindow->close();

            auto currentSofaWindow = s_mapWindows.find(glfwWindow);
            if (currentSofaWindow != s_mapWindows.end())
            {
                s_numberOfActiveWindows--;
                s_mapWindows.erase(currentSofaWindow);
            }
            delete sofaGlfwWindow;
        }

        // The current context may have been the one of a closed window, and the next time step
        // uses it before a window is drawn (OglModel updates its buffers).
        if (!closedWindows.empty() && !s_mapWindows.empty())
            makeCurrentContext(s_mapWindows.begin()->first);

#if SOFAGLFW_HAVE_SOFA_GUI_BATCH
        if (progressBar)
        {
            progressBar->tick();
        }
#endif

        currentNbIterations++;
        running = (targetNbIterations > 0) ? currentNbIterations < targetNbIterations : true;
    }

    // measurements only make sense for a bounded run
    if (targetNbIterations > 0)
    {
        const auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now() - startTime).count() / 1000.0;
        msg_info("SofaGLFWBaseGUI") << currentNbIterations << " iterations done in " << elapsed << " s ( "
                                    << (elapsed > 0.0 ? static_cast<double>(currentNbIterations) / elapsed : 0.0)
                                    << " FPS)." << msgendl;
    }

    return currentNbIterations;
}

bool SofaGLFWBaseGUI::hasOpenGLComponents(sofa::simulation::Node* root)
{
    if (!root)
        return false;
    std::vector<sofa::core::objectmodel::BaseObject*> objects;
    root->getTreeObjects<sofa::core::objectmodel::BaseObject>(&objects);
    return std::any_of(objects.begin(), objects.end(), [](const sofa::core::objectmodel::BaseObject* object)
    {
        const std::string& ns = object->getClass()->namespaceName;
        return ns == "sofa::gl" || ns.starts_with("sofa::gl::");
    });
}

void SofaGLFWBaseGUI::initVisual()
{
    node::initTextures(this->groot.get());

    VisualStyle::SPtr visualStyle = nullptr;
    this->groot->get(visualStyle);
    if (!visualStyle)
    {
        visualStyle = sofa::core::objectmodel::New<VisualStyle>();
        visualStyle->setName(sofa::core::objectmodel::BaseClassNameHelper::getShortName<decltype(visualStyle.get())>());

        DisplayFlags* displayFlags = visualStyle->d_displayFlags.beginEdit();
        displayFlags->setShowVisualModels(tristate::true_value);
        visualStyle->d_displayFlags.endEdit();

        this->groot->addObject(visualStyle);
        visualStyle->init();
    }

    m_vparams = VisualParams::defaultInstance();
    for (auto& [glfwWindow, sofaGlfwWindow] : s_mapWindows)
    {
        sofaGlfwWindow->centerCamera(this->groot, m_vparams);
    }

    applySceneBackground();
}

void SofaGLFWBaseGUI::applySceneBackground()
{
    // Here rather than only in BaseGUI::configureGUI, which runs before initVisual and not
    // for the scenes opened afterwards: the default background used to replace the scene's.
    sofa::component::setting::BackgroundSetting* background = nullptr;
    if (this->groot)
        this->groot->get(background, sofa::core::objectmodel::BaseContext::SearchRoot);
    if (!background)
        setDefaultBackground();
    else if (background->d_image.getValue().empty())
        setWindowBackgroundColor(background->d_color.getValue(), 0);
    else
        setWindowBackgroundImage(background->d_image.getFullPath(), 0);
}

void SofaGLFWBaseGUI::setDefaultBackground()
{
    // A gradient as in CAD viewports (Maya's default), lighter at the top.
    static const RGBAColor top(138 / 255.0f, 158 / 255.0f, 179 / 255.0f, 1.0f);
    static const RGBAColor bottom(13 / 255.0f, 13 / 255.0f, 13 / 255.0f, 1.0f);
    m_backgroundID = 0; // the first of the backgrounds that the B key cycles through
    setWindowBackgroundGradient(top, bottom, "textures/SOFA_logo.bmp", 0);
}

bool SofaGLFWBaseGUI::setFrameOutputDirectory(const std::string& directory)
{
    m_frameOutputDirectory.clear();

    if (directory.empty())
    {
        return true;
    }

    std::error_code errorCode;
    std::filesystem::create_directories(directory, errorCode);
    if (errorCode)
    {
        msg_error("SofaGLFWBaseGUI") << "Cannot create the frame output directory '" << directory
                                     << "': " << errorCode.message();
        return false;
    }

    m_frameOutputDirectory = directory;
    m_frameCounter = 0;
    return true;
}

void SofaGLFWBaseGUI::saveCurrentFrame()
{
    std::ostringstream filename;
    filename << "frame_" << std::setfill('0') << std::setw(6) << m_frameCounter++ << ".png";

    const auto path = std::filesystem::path(m_frameOutputDirectory) / filename.str();
    m_guiEngine->saveNamedScreenshot(this, path.string());
}

void SofaGLFWBaseGUI::runStep()
{
    if(simulationIsRunning())
    {
        helper::AdvancedTimer::begin("Animate");

        node::animate(this->groot.get(), this->groot->getDt());
        node::updateVisual(this->groot.get());

        helper::AdvancedTimer::end("Animate");
    }
}

void SofaGLFWBaseGUI::terminate()
{
    if (!m_bGlfwIsInitialized)
        return;

    if (m_guiEngine)
        m_guiEngine->terminate();

    if(m_bVideoRecording && m_videoRecorder)
    {
        m_videoRecorder->finish();
        m_bVideoRecording = false;
    }

    shutdownRenderer();

    glfwTerminate();
}

void SofaGLFWBaseGUI::shutdownRenderer()
{
    // Release all backend GPU resources BEFORE shutting the engine down, so their
    // destructors (which free GPU programs/textures) still run against a live
    // context. The DrawTool holds bgfx programs and would otherwise crash in
    // its destructor after bgfx_shutdown().
    if (m_vparams)
        m_vparams->drawTool() = nullptr;
    sofa::core::visual::VisualParams::defaultInstance()->drawTool() = nullptr;
    m_drawTool.reset();

    if (m_backend)
        m_backend->terminate(); // safe to call more than once
}

void SofaGLFWBaseGUI::error_callback(int error, const char* description)
{
    SOFA_UNUSED(error);
    msg_error("SofaGLFWBaseGUI") << "Error: " << description << ".";
}

int SofaGLFWBaseGUI::handleArrowKeys(int key)
{
    // Handling arrow keys with custom codes
    switch (key)
    {
        case GLFW_KEY_UP: return 19;   // Custom code for up
        case GLFW_KEY_DOWN: return 21; // Custom code for down
        case GLFW_KEY_LEFT: return 18; // Custom code for left
        case GLFW_KEY_RIGHT: return 20; // Custom code for right
    }
    // Default case return the given value as GLFW handle it
    return key;
}

void SofaGLFWBaseGUI::key_callback(GLFWwindow* window, int key, int scancode, int action, int mods)
{
    SOFA_UNUSED(scancode);
    SOFA_UNUSED(mods);

    const char keyName = handleArrowKeys(key);
    const bool isCtrlKeyPressed = (glfwGetKey(window, GLFW_KEY_LEFT_CONTROL) == GLFW_PRESS || glfwGetKey(window, GLFW_KEY_RIGHT_CONTROL) == GLFW_PRESS);
    const bool isShiftKeyPressed = glfwGetKey(window, GLFW_KEY_LEFT_SHIFT ) == GLFW_PRESS;

    const bool foundGUI = s_mapGUIs.contains(window);
    if (!foundGUI)
    {
        return;
    }
    auto currentGUI = s_mapGUIs[window];
    if (!currentGUI)
    {
        return;
    }

    auto rootNode = currentGUI->getRootNode();
    if (!rootNode)
    {
        return;
    }

    // Key events are forwarded to SOFA using: CTRL + SHIFT
    if (isCtrlKeyPressed && isShiftKeyPressed)
    {

        if (action == GLFW_PRESS || action == GLFW_REPEAT)
        {
            KeypressedEvent keyPressedEvent(keyName);
            rootNode->propagateEvent(core::ExecParams::defaultInstance(), &keyPressedEvent);
        }
        else if (action == GLFW_RELEASE)
        {
            KeyreleasedEvent keyReleasedEvent(keyName);
            rootNode->propagateEvent(core::ExecParams::defaultInstance(), &keyReleasedEvent);
        }
    }

    // Handle specific keys for additional functionality
    switch (key)
    {
        case GLFW_KEY_B:
            if (action == GLFW_PRESS)
            {
                currentGUI->m_backgroundID = (currentGUI->m_backgroundID + 1) % 4;
                switch (currentGUI->m_backgroundID)
                {
                    case 0:
                        currentGUI->setDefaultBackground();
                        break;
                    case 1:
                        currentGUI->setWindowBackgroundImage("textures/SOFA_logo_white.bmp", 0);
                        break;
                    case 2:
                        currentGUI->setWindowBackgroundColor(sofa::type::RGBAColor::black());
                        break;
                    case 3:
                        currentGUI->setWindowBackgroundColor(sofa::type::RGBAColor::white());
                        break;
                }
                break;
            }
            break;
        case GLFW_KEY_F:
            if (action == GLFW_PRESS && (mods & GLFW_MOD_CONTROL))
            {
                currentGUI->switchFullScreen(window);
            }
            break;
        case GLFW_KEY_V:
            if (action == GLFW_PRESS)
            {
                currentGUI->toggleVideoRecording();
            }
            break;
        // F11 goes fullscreen
        case GLFW_KEY_F11:
            if (action == GLFW_PRESS)
            {
                currentGUI->switchFullScreen(window);
            }
            break;
        // ESCAPE exits
        case GLFW_KEY_ESCAPE:
            if (action == GLFW_PRESS)
            {
                glfwSetWindowShouldClose(window, GLFW_TRUE);
            }
            break;
        // SPACE runs/stops the simulation
        case GLFW_KEY_SPACE:
            if (action == GLFW_PRESS)
            {
                const bool isRunning = currentGUI->simulationIsRunning();
                currentGUI->setSimulationIsRunning(!isRunning);
            }
            break;
        // SHIFT allows for mouse interaction
        case GLFW_KEY_LEFT_SHIFT:
            if (currentGUI->getPickHandler())
            {
                if (action == GLFW_PRESS)
                {
                    currentGUI->getPickHandler()->activateRay(0, 0, rootNode.get());
                }
                else if (action == GLFW_RELEASE)
                {
                    currentGUI->getPickHandler()->deactivateRay();
                }
            }
            break;
        default:
            break;
    }
    // List of regular GUI keyboard interactions
    // (to be used with the CTRL key pressed)
    if(isCtrlKeyPressed && !isShiftKeyPressed && action == GLFW_PRESS)
    {
        switch (key)
        {
            // A: Show scene axis
            case GLFW_KEY_A:
            {
                triggerSceneAxis(currentGUI->groot);
                break;
            }
            // S: Save screenshot
            case GLFW_KEY_S:
            {
                const auto sceneFilename = currentGUI->getSceneFileName();
                std::string baseName = "screenshot";
                if (!sceneFilename.empty())
                {
                    std::filesystem::path path(sceneFilename);
                    baseName = path.stem().string();
                }
                std::string filePath = baseName + ".png";
                currentGUI->saveScreenshot(filePath);
                msg_info("SofaGLFWBaseGUI") << "Saving a screenshot to " << filePath;
                break;
            }
            // B: Switch background
            case GLFW_KEY_B:
            {
                currentGUI->m_backgroundID = (currentGUI->m_backgroundID + 1) % 4;
                switch (currentGUI->m_backgroundID)
                {
                    case 0:
                        currentGUI->setDefaultBackground();
                        break;
                    case 1:
                        currentGUI->setWindowBackgroundImage("textures/SOFA_logo_white.bmp", 0);
                        break;
                    case 2:
                        currentGUI->setWindowBackgroundColor(sofa::type::RGBAColor::black());
                        break;
                    case 3:
                        currentGUI->setWindowBackgroundColor(sofa::type::RGBAColor::white());
                        break;
                }
                break;
            }
            // O: Open a file
            case GLFW_KEY_O:
            {
                currentGUI->m_guiEngine->openFile(currentGUI, currentGUI->groot);
                break;
            }
            // R: Reload the file
            case GLFW_KEY_R:
            {
                std::string filename = currentGUI->getSceneFileName();

                if (!filename.empty() && helper::system::FileSystem::exists(filename))
                {
                    msg_info("GUI") << "Reloading file " << filename;
                    currentGUI->m_guiEngine->loadFile(currentGUI, currentGUI->groot, filename, true);
                }
                break;
            }
            default:
                break;
        }
    }
}

void SofaGLFWBaseGUI::triggerSceneAxis(sofa::simulation::NodeSPtr groot)
{
    static const auto createdByGuiTag = sofa::core::objectmodel::Tag("createdByGUI");

    auto axis = groot->get<sofa::component::visual::LineAxis>(createdByGuiTag);
    if (!axis)
    {
        auto newAxis = sofa::core::objectmodel::New<sofa::component::visual::LineAxis>();
        groot->addObject(newAxis);
        newAxis->setName("viewportAxis");
        newAxis->addTag(createdByGuiTag);
        newAxis->d_enable.setValue(true);
        auto box = groot->f_bbox.getValue().maxBBox() - groot->f_bbox.getValue().minBBox();
        newAxis->d_size.setValue(*std::max_element(box.begin(), box.end()));
        newAxis->d_infinite.setValue(true);
        newAxis->d_vanishing.setValue(true);
        newAxis->init();
    }
    else
    {
        axis->d_enable.setValue(!axis->d_enable.getValue());
    }
}

void SofaGLFWBaseGUI::moveRayPickInteractor(int eventX, int eventY)
{
    const VisualParams::Viewport& viewport = m_vparams->viewport();

    double lastProjectionMatrix[16];
    double lastModelviewMatrix[16];

    m_vparams->getProjectionMatrix(lastProjectionMatrix);
    m_vparams->getModelViewMatrix(lastModelviewMatrix);

    Vec3d p0;
    Vec3d px;
    Vec3d py;
    Vec3d pz;
    Vec3d px1;
    Vec3d py1;

    glhUnProjectf<double>(eventX,   viewport[3]-1-(eventY),   0,   lastModelviewMatrix, lastProjectionMatrix, viewport, p0.ptr());
    glhUnProjectf<double>(eventX+1, viewport[3]-1-(eventY),   0,   lastModelviewMatrix, lastProjectionMatrix, viewport, px.ptr());
    glhUnProjectf<double>(eventX,   viewport[3]-1-(eventY+1), 0,   lastModelviewMatrix, lastProjectionMatrix, viewport, py.ptr());
    glhUnProjectf<double>(eventX,   viewport[3]-1-(eventY),   0.1, lastModelviewMatrix, lastProjectionMatrix, viewport, pz.ptr());
    glhUnProjectf<double>(eventX+1, viewport[3]-1-(eventY),   0.1, lastModelviewMatrix, lastProjectionMatrix, viewport, px1.ptr());
    glhUnProjectf<double>(eventX,   viewport[3]-1-(eventY+1), 0,   lastModelviewMatrix, lastProjectionMatrix, viewport, py1.ptr());

    px1 -= pz;
    py1 -= pz;
    px -= p0;
    py -= p0;
    pz -= p0;

    const double r0 = sqrt(px.norm2() + py.norm2());
    double r1 = sqrt(px1.norm2() + py1.norm2());
    r1 = r0 + (r1 - r0) / pz.norm();
    px.normalize();
    py.normalize();
    pz.normalize();

    Mat4x4d transform;
    transform.identity();
    transform[0][0] = px[0];
    transform[1][0] = px[1];
    transform[2][0] = px[2];
    transform[0][1] = py[0];
    transform[1][1] = py[1];
    transform[2][1] = py[2];
    transform[0][2] = pz[0];
    transform[1][2] = pz[1];
    transform[2][2] = pz[2];
    transform[0][3] = p0[0];
    transform[1][3] = p0[1];
    transform[2][3] = p0[2];

    Mat3x3d mat;
    mat = transform;
    Quat<SReal> q;
    q.fromMatrix(mat);

    Vec3d position, direction;
    Vec4d tempPos = transform * Vec4d(0, 0, 0, 1);
    Vec4d tempDir = transform * Vec4d(0, 0, 1, 0);
    position = Vec3d(tempPos[0],tempPos[1],tempPos[2]);
    direction = Vec3d(tempDir[0],tempDir[1],tempDir[2]);
    direction.normalize();
    getPickHandler()->updateRay(position, direction);
}

void SofaGLFWBaseGUI::mouse_button_callback(GLFWwindow* window, int button, int action, int mods)
{
    auto currentGUI = s_mapGUIs.find(window);
    if (currentGUI == s_mapGUIs.end() || !currentGUI->second) {
        return;
    }

    SofaGLFWBaseGUI* gui = currentGUI->second;

    auto rootNode = currentGUI->second->getRootNode();
    if (!rootNode) {
        return;
    }

    const bool shiftPressed = glfwGetKey(window, GLFW_KEY_LEFT_SHIFT) == GLFW_PRESS || glfwGetKey(window, GLFW_KEY_RIGHT_SHIFT) == GLFW_PRESS;

    if (shiftPressed )
    {
        // Check if the animation is running
        if (!currentGUI->second->simulationIsRunning())
        {
            msg_info("SofaGLFWBaseGUI") << "Animation is not running. Ignoring mouse interaction.";
            return;
        }

        const auto currentSofaWindow = s_mapWindows.find(window);
        if (currentSofaWindow != s_mapWindows.end() && currentSofaWindow->second)
        {
            double xpos, ypos;
            glfwGetCursorPos(window, &xpos, &ypos);
            translateToViewportCoordinates(gui,xpos,ypos);

            currentSofaWindow->second->mouseEvent(
                window, gui->m_viewPortWidth, gui->m_viewPortHeight, button,
                action, mods,
                gui->m_translatedCursorPos[0],
                gui->m_translatedCursorPos[1]);
        }
    }
    else
    {
        if (currentGUI != s_mapGUIs.end() && currentGUI->second)
        {
            if (!currentGUI->second->getGUIEngine()->dispatchMouseEvents())
                return;
        }

        auto currentSofaWindow = s_mapWindows.find(window);
        if (currentSofaWindow != s_mapWindows.end() && currentSofaWindow->second)
        {
            currentSofaWindow->second->mouseButtonEvent(button, action, mods);
        }
    }
}

void SofaGLFWBaseGUI::translateToViewportCoordinates (SofaGLFWBaseGUI* gui,double xpos, double ypos)
{
    gui->m_translatedCursorPos = Vec2d{xpos, ypos} - gui->m_viewPortPosition;
}

void SofaGLFWBaseGUI::content_scale_callback(GLFWwindow *window, float xscale, float yscale)
{
    auto currentGUI = s_mapGUIs[window];
    if (currentGUI && currentGUI->m_guiEngine)
    {
        currentGUI->m_guiEngine->contentScaleChanged(xscale, yscale);
    }
}

void SofaGLFWBaseGUI::framebuffer_size_callback(GLFWwindow* window, int width, int height)
{
    // width/height are framebuffer pixels on every platform. (Window size times
    // content scale only equals them on macOS: on Windows and X11 the window size
    // is already in pixels.)
    auto currentGUI = s_mapGUIs[window];
    if (currentGUI && currentGUI->m_backend)
        currentGUI->m_backend->resize(static_cast<uint32_t>(width), static_cast<uint32_t>(height));
}

void SofaGLFWBaseGUI::setVsync(bool enabled)
{
    if (m_backend)
        m_backend->setVsync(enabled);
}

bool SofaGLFWBaseGUI::isVsync() const
{
    return m_backend ? m_backend->isVsync() : false;
}

void SofaGLFWBaseGUI::setMsaa(int level)
{
    if (m_backend)
        m_backend->setMsaa(level);
}

int SofaGLFWBaseGUI::getMsaa() const
{
    return m_backend ? m_backend->getMsaa() : 0;
}

std::vector<std::string> SofaGLFWBaseGUI::renderStyles(render::RenderStyleScope scope) const
{
    return m_backend && m_drawTool ? m_backend->renderStyles(scope) : std::vector<std::string>{};
}

void SofaGLFWBaseGUI::setRenderStyle(render::RenderStyleScope scope, const std::string& style)
{
    if (m_backend && m_drawTool)
        m_backend->setRenderStyle(*m_drawTool, scope, style);
}

std::string SofaGLFWBaseGUI::getRenderStyle(render::RenderStyleScope scope) const
{
    return m_backend && m_drawTool ? m_backend->getRenderStyle(*m_drawTool, scope) : std::string{};
}

std::vector<std::string> SofaGLFWBaseGUI::ambientOcclusionStyles() const
{
    return m_backend && m_drawTool ? m_backend->ambientOcclusionStyles() : std::vector<std::string>{};
}

void SofaGLFWBaseGUI::setAmbientOcclusionEnabled(bool enabled)
{
    if (m_backend && m_drawTool)
        m_backend->setAmbientOcclusionEnabled(*m_drawTool, enabled);
}

bool SofaGLFWBaseGUI::isAmbientOcclusionEnabled() const
{
    return m_backend && m_drawTool && m_backend->isAmbientOcclusionEnabled(*m_drawTool);
}

std::vector<std::string> SofaGLFWBaseGUI::shadowStyles() const
{
    return m_backend && m_drawTool ? m_backend->shadowStyles() : std::vector<std::string>{};
}

void SofaGLFWBaseGUI::setShadowsEnabled(bool enabled)
{
    if (m_backend && m_drawTool)
        m_backend->setShadowsEnabled(*m_drawTool, enabled);
}

bool SofaGLFWBaseGUI::areShadowsEnabled() const
{
    return m_backend && m_drawTool && m_backend->areShadowsEnabled(*m_drawTool);
}

std::vector<std::string> SofaGLFWBaseGUI::reflectionStyles() const
{
    return m_backend && m_drawTool ? m_backend->reflectionStyles() : std::vector<std::string>{};
}

void SofaGLFWBaseGUI::setReflectionsEnabled(bool enabled)
{
    if (m_backend && m_drawTool)
        m_backend->setReflectionsEnabled(*m_drawTool, enabled);
}

bool SofaGLFWBaseGUI::areReflectionsEnabled() const
{
    return m_backend && m_drawTool && m_backend->areReflectionsEnabled(*m_drawTool);
}

std::vector<std::string> SofaGLFWBaseGUI::lineFadeStyles() const
{
    return m_backend && m_drawTool ? m_backend->lineFadeStyles() : std::vector<std::string>{};
}

void SofaGLFWBaseGUI::setLineFadeEnabled(bool enabled)
{
    if (m_backend && m_drawTool)
        m_backend->setLineFadeEnabled(*m_drawTool, enabled);
}

bool SofaGLFWBaseGUI::isLineFadeEnabled() const
{
    return m_backend && m_drawTool && m_backend->isLineFadeEnabled(*m_drawTool);
}

std::vector<std::string> SofaGLFWBaseGUI::seeThroughStyles() const
{
    return m_backend && m_drawTool ? m_backend->seeThroughStyles() : std::vector<std::string>{};
}

void SofaGLFWBaseGUI::setSeeThroughEnabled(bool enabled)
{
    if (m_backend && m_drawTool)
        m_backend->setSeeThroughEnabled(*m_drawTool, enabled);
}

bool SofaGLFWBaseGUI::isSeeThroughEnabled() const
{
    return m_backend && m_drawTool && m_backend->isSeeThroughEnabled(*m_drawTool);
}

void SofaGLFWBaseGUI::cursor_position_callback(GLFWwindow* window, double xpos, double ypos)
{
    auto currentGUI = s_mapGUIs.find(window);

    if (currentGUI != s_mapGUIs.end() && currentGUI->second)
    {
        if (!currentGUI->second->getGUIEngine()->dispatchMouseEvents())
            return;
    }
    SofaGLFWBaseGUI* gui = currentGUI->second;

    translateToViewportCoordinates(gui,xpos,ypos);

    bool shiftPressed = glfwGetKey(window, GLFW_KEY_LEFT_SHIFT) == GLFW_PRESS || glfwGetKey(window, GLFW_KEY_RIGHT_SHIFT) == GLFW_PRESS;


    auto currentSofaWindow = s_mapWindows.find(window);

    if (shiftPressed && gui->getPickHandler())
    {
        // Move the picking ray on every mouse move while SHIFT is held, so the element under the mouse is picked (and highlighted) before any click.
        if (auto rootNode = gui->getRootNode())
        {
            gui->getPickHandler()->activateRay(gui->m_viewPortWidth, gui->m_viewPortHeight, rootNode.get());
            gui->moveRayPickInteractor(static_cast<int>(gui->m_translatedCursorPos[0]), static_cast<int>(gui->m_translatedCursorPos[1]));
        }
    }

    if (currentSofaWindow != s_mapWindows.end() && currentSofaWindow->second)
    {
        currentSofaWindow->second->mouseMoveEvent(static_cast<int>(xpos), static_cast<int>(ypos), currentGUI->second);
    }
}

void SofaGLFWBaseGUI::scroll_callback(GLFWwindow* window, double xoffset, double yoffset)
{
    auto currentGUI = s_mapGUIs.find(window);
    if (currentGUI != s_mapGUIs.end() && currentGUI->second)
    {
        if (!currentGUI->second->getGUIEngine()->dispatchMouseEvents())
            return;
    }

    auto currentSofaWindow = s_mapWindows.find(window);
    if (currentSofaWindow != s_mapWindows.end() && currentSofaWindow->second)
    {
        currentSofaWindow->second->scrollEvent(xoffset, yoffset);
    }
}

void SofaGLFWBaseGUI::close_callback(GLFWwindow* window)
{
    SOFA_UNUSED(window);
}

void SofaGLFWBaseGUI::window_focus_callback(GLFWwindow* window, int focused)
{
    SOFA_UNUSED(window);
    SOFA_UNUSED(focused);
}
void SofaGLFWBaseGUI::cursor_enter_callback(GLFWwindow* window, int entered)
{
    SOFA_UNUSED(window);
    SOFA_UNUSED(entered);
}
void SofaGLFWBaseGUI::monitor_callback(GLFWmonitor* monitor, int event)
{
    SOFA_UNUSED(monitor);
    SOFA_UNUSED(event);
}

void SofaGLFWBaseGUI::character_callback(GLFWwindow* window, unsigned int codepoint)
{
    SOFA_UNUSED(window);
    SOFA_UNUSED(codepoint);

    // The callback function receives Unicode code points for key events
    // that would have led to regular text input and generally behaves as a standard text field on that platform.
}

bool SofaGLFWBaseGUI::centerWindow(GLFWwindow* window)
{
    if (hasWindow())
    {
        // only manage the first window for now
        // and the main screen
        window = (!window) ? m_firstWindow : window;
    }
    if (window == nullptr)
    {
            return false;
    }

    int sx = 0, sy = 0;
    int px = 0, py = 0;
    int mx = 0, my = 0;
    int monitor_count = 0;
    int best_area = 0;
    int final_x = 0, final_y = 0;

    glfwGetWindowSize(window, &sx, &sy);
    glfwGetWindowPos(window, &px, &py);

    // Iterate throug all monitors
    GLFWmonitor** m = glfwGetMonitors(&monitor_count);
    if (!m)
        return false;

    for (int j = 0; j < monitor_count; ++j)
    {

        glfwGetMonitorPos(m[j], &mx, &my);
        const GLFWvidmode* mode = glfwGetVideoMode(m[j]);
        if (!mode)
            continue;

        // Get intersection of two rectangles - screen and window
        const int minX = std::max(mx, px);
        const int minY = std::max(my, py);

        const int maxX = std::min(mx + mode->width, px + sx);
        const int maxY = std::min(my + mode->height, py + sy);

        // Calculate area of the intersection
        const int area = std::max(maxX - minX, 0) * std::max(maxY - minY, 0);

        // If its bigger than actual (window covers more space on this monitor)
        if (area > best_area)
        {
            // Calculate proper position in this monitor
            final_x = mx + (mode->width - sx) / 2;
            final_y = my + (mode->height - sy) / 2;

            best_area = area;
        }

    }

    // We found something
    if (best_area)
        glfwSetWindowPos(window, final_x, final_y);

    // Something is wrong - current window has NOT any intersection with any monitors. Move it to the default one.
    else
    {
        GLFWmonitor* primary = glfwGetPrimaryMonitor();
        if (primary)
        {
            const GLFWvidmode* desktop = glfwGetVideoMode(primary);

            if (desktop)
                glfwSetWindowPos(window, (desktop->width - sx) / 2, (desktop->height - sy) / 2);
            else
                return false;
        }
        else
            return false;
    }

    return true;
}


void SofaGLFWBaseGUI::saveScreenshot(const std::string& filePath)
{
    // Taken by runLoop with the next frame, before it is presented, through the GUI
    // engine's screenshot mechanism (backend-specific).
    m_pendingScreenshotPath = filePath;
}

void SofaGLFWBaseGUI::toggleVideoRecording()
{
    if (!m_videoRecorder)
    {
        msg_warning("SofaGLFWBaseGUI") << "Video recording is not supported by the current rendering backend.";
        return;
    }

    if(m_bVideoRecording)
    {
        m_bVideoRecording = false;
        m_videoRecorder->finish();
        msg_info("SofaGLFWBaseGUI") << "End recording";
    }
    else
    {
        // Initialize recorder with default parameters
        const int width = std::max(1, m_viewPortWidth);
        const int height = std::max(1, m_viewPortHeight);
        const unsigned int framerate = 60;
        const unsigned int bitrate = 2000000;
        const std::string codecExtension = "mp4";
        const std::string codecName = "yuv420p";

        if(initRecorder(width, height, framerate, bitrate, codecExtension, codecName))
        {
            m_bVideoRecording = true;
            msg_info("SofaGLFWBaseGUI") << "Start recording";
        }
        else
        {
            msg_error("SofaGLFWBaseGUI") << "Failed to initialize recorder";
        }
    }
}

bool SofaGLFWBaseGUI::initRecorder(int width, int height, unsigned int framerate, unsigned int bitrate, const std::string& codecExtension, const std::string& codecName)
{
    if (!m_videoRecorder)
        return false;

    // Validate parameters
    if (width <= 0 || height <= 0)
    {
        msg_error("SofaGLFWBaseGUI") << "Invalid video dimensions: " << width << "x" << height;
        return false;
    }

    std::string ffmpeg_exec_path = "";
    const std::string ffmpegIniFilePath = sofa::helper::Utils::getSofaPathTo("etc/SofaGLFW.ini");
    std::map<std::string, std::string> iniFileValues = sofa::helper::Utils::readBasicIniFile(ffmpegIniFilePath);
    if (iniFileValues.find("FFMPEG_EXEC_PATH") != iniFileValues.end())
    {
        // get absolute path of FFMPEG executable
        ffmpeg_exec_path = sofa::helper::system::SetDirectory::GetRelativeFromProcess(iniFileValues["FFMPEG_EXEC_PATH"].c_str());
        msg_info("SofaGLFWBaseGUI") << " The file " << ffmpegIniFilePath << " points to " << ffmpeg_exec_path << " for the ffmpeg executable.";
    }
    else
    {
        msg_warning("SofaGLFWBaseGUI") << " The file " << helper::Utils::getSofaPathPrefix() <<"/etc/SofaGLFW.ini either doesn't exist or doesn't contain the string FFMPEG_EXEC_PATH."
        " The initialization of the FFMPEG video recorder will likely fail. To fix this, provide a valid path to the ffmpeg executable inside this file using the syntax \"FFMPEG_EXEC_PATH=/usr/bin/ffmpeg\".";
    }

    return m_videoRecorder->init(ffmpeg_exec_path, width, height, framerate, bitrate, codecExtension, codecName);
}



} // namespace sofaglfw
