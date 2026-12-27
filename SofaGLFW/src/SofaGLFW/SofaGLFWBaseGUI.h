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

#include <sofa/simulation/Simulation.h>
#include <sofa/component/visual/BaseCamera.h>

#include <SofaGLFW/BaseGUIEngine.h>
#include <SofaGLFW/NullGUIEngine.h>
#include <sofa/gui/common/BaseViewer.h>
#include <memory>

#include <SofaGLFW/SofaGLFWMouseManager.h>
#include <SofaGLFW/render/RenderAPI.h>
#include <SofaGLFW/render/RenderTypes.h>

struct GLFWwindow;
struct GLFWmonitor;
using namespace sofa::type;

namespace sofa::helper::visual
{
    class DrawTool;
}

namespace sofaglfw::render
{
    class IRenderBackend;
    class IVideoRecorder;
}

namespace sofaglfw
{

class SofaGLFWWindow;
class SOFAGLFW_API SofaGLFWBaseGUI : public BaseViewer
{
public:

    SofaGLFWBaseGUI();

    virtual ~SofaGLFWBaseGUI();

    /// @p nbMSAASamples: samples of the multisample anti-aliasing, unless the settings of the GUI engine choose them
    bool init(int nbMSAASamples = 0);
    void setErrorCallback() const;
    void setSimulation(sofa::simulation::NodeSPtr groot, const std::string& filename = std::string());
    void setSimulationIsRunning(bool running);
    bool simulationIsRunning() const;

    /// Opens a window for the scene given to setSimulation. For a scene set after the first one, a
    /// backend with a single window (bgfx) shows it in this window instead of opening another.
    bool createWindow(int width, int height, const char* title, bool fullscreenAtStartup = false);
    void destroyWindow();

    /// Nothing is shown; graphics functions are still called. To be set before init():
    /// the bgfx backend then needs no display at all (GLFW's null platform, rendering into
    /// a frame buffer). The OpenGL backend needs one, for a window that is never shown; so
    /// does bgfx when this is only set between init() and createWindow().
    void setOffscreen(bool offscreen) { m_bOffscreen = offscreen; }
    bool isOffscreen() const { return m_bOffscreen; }

    /// Hide the progress bar of a bounded run
    void setHideProgressBar(bool hide) { m_bHideProgressBar = hide; }
    /// Save every rendered frame as a PNG in this directory, created if needed. Empty disables it.
    bool setFrameOutputDirectory(const std::string& directory);
    const std::string& getFrameOutputDirectory() const { return m_frameOutputDirectory; }

    void initVisual();
    std::size_t runLoop(std::size_t targetNbIterations = 0);
    void terminate();
    /// Release the DrawTool and shut the rendering backend down (idempotent). Must run
    /// while the windows still exist.
    void shutdownRenderer();

    int getWindowWidth() const { return m_windowWidth; }
    void setWindowWidth(int width) { m_windowWidth = width; }
    int getWindowHeight() const { return m_windowHeight; }
    void setWindowHeight(int height) { m_windowHeight = height; }
    void resizeWindow(int width, int height);
    bool centerWindow(GLFWwindow* window = nullptr);
    /// Top-left corner of the 3D viewport in the window, in window coordinates (the
    /// cursor positions of GLFW are relative to the same corner).
    void updateViewportPosition(float viewportPositionX, float viewportPositionY) ;

    GLFWmonitor* getCurrentMonitor(GLFWwindow *window);
    void viewAll() override;
    void saveView() override ;
    void setSizeW(int width) override;
    void setSizeH(int height) override;
    int getWidth() override;
    int getHeight() override;
    void drawScene() override ;
    void redraw() override;

    bool isFullScreen(GLFWwindow* glfwWindow = nullptr) const;
    void switchFullScreen(GLFWwindow* glfwWindow = nullptr, unsigned int screenID = 0);
    void setWindowBackgroundColor(const RGBAColor& newColor, unsigned int windowID = 0);
    void setWindowBackgroundImage(const std::string& imageFileName, unsigned int windowID = 0);
    void setWindowBackgroundGradient(const RGBAColor& top, const RGBAColor& bottom,
                                     const std::string& watermarkFileName, unsigned int windowID = 0);
    /// The background of a scene without BackgroundSetting: a gradient from a blue-gray
    /// top to a near-black bottom, with the SOFA logos as a watermark (renderers without
    /// gradients show the SOFA logo tiles).
    void setDefaultBackground();
    void setWindowTitle(GLFWwindow* window, const char* title);

    virtual void screenshot(const std::string& filename, int compression_level = -1) override
    {
        m_guiEngine->saveNamedScreenshot(this, filename,compression_level);
    }


    virtual void setBackgroundColour(float r, float g, float b) override
    {
        setWindowBackgroundColor(RGBAColor{r, g, b, 1.0f}, 0);
    }
    virtual void setBackgroundImage(std::string imageFileName) override
    {
        setWindowBackgroundImage(imageFileName, 0);
    }

    sofa::core::sptr<Node> getRootNode() const;
    bool hasWindow() const { return m_firstWindow != nullptr; }

    sofa::component::visual::BaseCamera::SPtr getCamera() const { return this->currentCamera; }
    void changeCamera(sofa::component::visual::BaseCamera::SPtr newCamera);
    void restoreCamera(sofa::component::visual::BaseCamera::SPtr camera);
    constexpr std::string_view getCameraFileExtension() { return ".view"; }
    
    void setWindowIcon(GLFWwindow* glfwWindow);

    void setGUIEngine(std::shared_ptr<BaseGUIEngine> guiEngine)
    {
        m_guiEngine = guiEngine;
    }
    std::shared_ptr<BaseGUIEngine> getGUIEngine()
    {
        return m_guiEngine;
    }
    void moveRayPickInteractor(int eventX, int eventY) override ;
    
    /// Saves the next frame drawn (the screenshot key: its callback runs after the frame
    /// was presented, when the back buffer is undefined).
    void saveScreenshot(const std::string& filePath);

    void toggleVideoRecording();
    bool initRecorder(int width, int height, unsigned int framerate, unsigned int bitrate, const std::string& codecExtension, const std::string& codecName);

    bool isVideoRecording() const
    {
        return m_bVideoRecording;
    }

    static void triggerSceneAxis(sofa::simulation::NodeSPtr groot);

    /// Access to the resolved rendering backend (may be null before init()).
    render::IRenderBackend* getRenderBackend() const { return m_backend.get(); }
    render::RenderAPI getRenderAPI() const { return m_renderAPI; }
    /// The backend init() picks when SOFA_RENDER_API names none (Auto: bgfx when built).
    void setPreferredRenderAPI(render::RenderAPI api) { m_preferredRenderAPI = api; }

    /// Whether the scene holds components of the Sofa.GL modules. They call OpenGL: the
    /// bgfx backend only runs a scene whose GL components it replaced, which it does for
    /// the components created after init().
    static bool hasOpenGLComponents(sofa::simulation::Node* root);

    void setVsync(bool enabled);
    bool isVsync() const;

    void setMsaa(int level);
    int getMsaa() const;

    /// Rendering styles the backend offers for the debug drawing or the visual models
    /// (IRenderBackend::renderStyles), and the current ones.
    std::vector<std::string> renderStyles(render::RenderStyleScope scope) const;
    void setRenderStyle(render::RenderStyleScope scope, const std::string& style);
    std::string getRenderStyle(render::RenderStyleScope scope) const;

    /// Styles of the visual models with an ambient occlusion
    /// (IRenderBackend::ambientOcclusionStyles), and whether it is on.
    std::vector<std::string> ambientOcclusionStyles() const;
    void setAmbientOcclusionEnabled(bool enabled);
    bool isAmbientOcclusionEnabled() const;

    /// Styles of the visual models with shadows (IRenderBackend::shadowStyles), and whether
    /// they are on.
    std::vector<std::string> shadowStyles() const;
    void setShadowsEnabled(bool enabled);
    bool areShadowsEnabled() const;

    /// Styles of the visual models with studio reflections (IRenderBackend::reflectionStyles),
    /// and whether they are on.
    std::vector<std::string> reflectionStyles() const;
    void setReflectionsEnabled(bool enabled);
    bool areReflectionsEnabled() const;

    /// Styles of the debug drawing and of the visual models whose lines fade with their depth
    /// (IRenderBackend::lineFadeStyles), and whether they do.
    std::vector<std::string> lineFadeStyles() const;
    void setLineFadeEnabled(bool enabled);
    bool isLineFadeEnabled() const;

    /// Styles of the debug drawing which shows through the visual models it is inside of
    /// (IRenderBackend::seeThroughStyles), and whether it does.
    std::vector<std::string> seeThroughStyles() const;
    void setSeeThroughEnabled(bool enabled);
    bool isSeeThroughEnabled() const;

private:
    /// The scene's BackgroundSetting (image, else color), or the default background.
    void applySceneBackground();

    // GLFW callbacks
    static void error_callback(int error, const char* description);
    static void key_callback(GLFWwindow* window, int key, int scancode, int action, int mods);
    static void cursor_position_callback(GLFWwindow* window, double xpos, double ypos);
    static void mouse_button_callback(GLFWwindow* window, int button, int action, int mods);
    static void scroll_callback(GLFWwindow* window, double xoffset, double yoffset);
    static void close_callback(GLFWwindow* window);
    static void window_focus_callback(GLFWwindow* window, int focused);
    static void cursor_enter_callback(GLFWwindow* window, int entered);
    static void monitor_callback(GLFWmonitor* monitor, int event);
    static void character_callback(GLFWwindow* window, unsigned int codepoint);
    static int handleArrowKeys(int key);
    static void translateToViewportCoordinates (SofaGLFWBaseGUI* gui,double xpos, double ypos);
    static void content_scale_callback(GLFWwindow* window, float xscale, float yscale);
    static void framebuffer_size_callback(GLFWwindow* window, int width, int height);

    void makeCurrentContext(GLFWwindow* glfwWindow);
    void runStep();
    void saveCurrentFrame();

    inline static std::map<GLFWwindow*, SofaGLFWWindow*> s_mapWindows{};
    inline static std::map<GLFWwindow*, SofaGLFWBaseGUI*> s_mapGUIs{};
    inline static std::size_t s_numberOfActiveWindows = 0;

    bool m_bGlfwIsInitialized{ false };
    bool m_bOffscreen{ false };
    bool m_bHideProgressBar{ false };
    std::string m_frameOutputDirectory;
    std::string m_pendingScreenshotPath;
    std::size_t m_frameCounter{ 0 };

    std::unique_ptr<sofa::helper::visual::DrawTool> m_drawTool;
    sofa::core::visual::VisualParams* m_vparams{ nullptr };
    GLFWwindow* m_firstWindow{ nullptr };
    int m_windowWidth{ 0 };
    int m_windowHeight{ 0 };
    int m_lastWindowPositionX{ 0 };
    int m_lastWindowPositionY{ 0 };
    int m_lastWindowWidth{ 0 };
    int m_lastWindowHeight{ 0 };
    SofaGLFWMouseManager m_sofaGLFWMouseManager;
    int m_viewPortHeight{0};
    int m_viewPortWidth {0};
    Vec2d m_translatedCursorPos;
    Vec2f m_viewPortPosition;
    std::size_t m_backgroundID{0};

    std::shared_ptr<BaseGUIEngine> m_guiEngine;

    render::RenderAPI m_renderAPI{ render::RenderAPI::Auto };
    render::RenderAPI m_preferredRenderAPI{ render::RenderAPI::Auto };
    std::unique_ptr<render::IRenderBackend> m_backend;
    int m_nbMSAASamples{ 0 };

    bool m_bVideoRecording {false};
    std::unique_ptr<render::IVideoRecorder> m_videoRecorder;
};

} // namespace sofaglfw
