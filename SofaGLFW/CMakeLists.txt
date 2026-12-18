cmake_minimum_required(VERSION 3.12)
project(SofaGLFW LANGUAGES CXX)

include(cmake/environment.cmake)

find_package(Sofa.Config REQUIRED)
sofa_find_package(Sofa.Simulation.Common REQUIRED)
sofa_find_package(Sofa.Component.Visual REQUIRED)
sofa_find_package(Sofa.GUI.Batch QUIET)
sofa_find_package(Sofa.Component.Setting REQUIRED)
sofa_find_package(Sofa.GUI.Common QUIET)
sofa_find_package(BGFXPlugin QUIET)
sofa_find_package(Sofa.GL QUIET)

# Both rendering backends can be compiled into the same library and selected at
# runtime (sofa_find_package sets SOFAGLFW_HAVE_BGFXPLUGIN and SOFAGLFW_HAVE_SOFA_GL).
# At least one must be available.
if(NOT BGFXPlugin_FOUND AND NOT Sofa.GL_FOUND)
    message(FATAL_ERROR "${PROJECT_NAME}: neither BGFXPlugin nor Sofa.GL found. "
        "At least one rendering backend is required.")
endif()

if( UNIX AND NOT APPLE )
    option(SOFAGLFW_USEX11 "Flag to force x11 for windows management" ON)
    if(SOFAGLFW_USEX11)
        set(SOFAGLFW_USEX11_INTERNAL ON)
    endif ()
endif ()

sofa_find_package(glfw3 3.4 CONFIG QUIET)

if(TARGET glfw)
    if(CMAKE_SYSTEM_NAME STREQUAL Windows)
        sofa_install_libraries(TARGETS glfw)
    endif()
elseif( (DEFINED SOFA_ALLOW_FETCH_DEPENDENCIES AND SOFA_ALLOW_FETCH_DEPENDENCIES) OR (NOT DEFINED SOFA_ALLOW_FETCH_DEPENDENCIES))
    # Download if 
    # 1) SOFA_ALLOW_FETCH_DEPENDENCIES is defined, meaning a in-tree project AND its value is TRUE
    # 2) SOFA_ALLOW_FETCH_DEPENDENCIES is not defined, which means it is a out-of-tree project
    message("${PROJECT_NAME}: glfw3 not found and SOFA_ALLOW_FETCH_DEPENDENCIES is ON, fetching source code...")
    set(GLFW_BUILD_EXAMPLES OFF CACHE INTERNAL "Build the GLFW example programs")
    set(GLFW_BUILD_TESTS OFF CACHE INTERNAL "Build the GLFW test programs")
    set(GLFW_BUILD_DOCS OFF CACHE INTERNAL "Build the GLFW documentation")
    set(GLFW_INSTALL ON CACHE INTERNAL "Generate installation target")
    set(BUILD_SHARED_LIBS ON CACHE INTERNAL "Build GLFW as a shared library")

    sofa_fetch_dependency(glfw
            GIT_REPOSITORY https://github.com/glfw/glfw
            GIT_TAG        3.4
    )

endif()

set(SOFAGLFW_SOURCE_DIR src/SofaGLFW)

set(HEADER_FILES
    ${SOFAGLFW_SOURCE_DIR}/config.h.in
    ${SOFAGLFW_SOURCE_DIR}/init.h
    ${SOFAGLFW_SOURCE_DIR}/SofaGLFWWindow.h
    ${SOFAGLFW_SOURCE_DIR}/SofaGLFWBaseGUI.h
    ${SOFAGLFW_SOURCE_DIR}/BaseGUIEngine.h
    ${SOFAGLFW_SOURCE_DIR}/NullGUIEngine.h
    ${SOFAGLFW_SOURCE_DIR}/SofaGLFWMouseManager.h
    # Backend-agnostic render abstraction (no GL/bgfx headers)
    ${SOFAGLFW_SOURCE_DIR}/render/RenderAPI.h
    ${SOFAGLFW_SOURCE_DIR}/render/RenderTypes.h
    ${SOFAGLFW_SOURCE_DIR}/render/IRenderBackend.h
    ${SOFAGLFW_SOURCE_DIR}/render/ISceneRenderer.h
    ${SOFAGLFW_SOURCE_DIR}/render/IVideoRecorder.h
    ${SOFAGLFW_SOURCE_DIR}/render/RenderBackendFactory.h
)

set(SOURCE_FILES
    ${SOFAGLFW_SOURCE_DIR}/initSofaGLFW.cpp
    ${SOFAGLFW_SOURCE_DIR}/SofaGLFWWindow.cpp
    ${SOFAGLFW_SOURCE_DIR}/NullGUIEngine.cpp
    ${SOFAGLFW_SOURCE_DIR}/SofaGLFWBaseGUI.cpp
    ${SOFAGLFW_SOURCE_DIR}/SofaGLFWMouseManager.cpp
    ${SOFAGLFW_SOURCE_DIR}/render/RenderBackendFactory.cpp
)

# bgfx backend translation units (only the bgfx TUs include <bgfx/*>)
if(BGFXPlugin_FOUND)
    LIST(APPEND HEADER_FILES
        ${SOFAGLFW_SOURCE_DIR}/render/bgfx/RenderBackendBGFX.h
        ${SOFAGLFW_SOURCE_DIR}/render/bgfx/SceneRendererBGFX.h
        ${SOFAGLFW_SOURCE_DIR}/render/bgfx/BgfxNativeWindow.h
        ${SOFAGLFW_SOURCE_DIR}/render/bgfx/BgfxCallback.h
        ${SOFAGLFW_SOURCE_DIR}/render/bgfx/SceneFrameBuffer.h
    )
    LIST(APPEND SOURCE_FILES
        ${SOFAGLFW_SOURCE_DIR}/render/bgfx/RenderBackendBGFX.cpp
        ${SOFAGLFW_SOURCE_DIR}/render/bgfx/SceneRendererBGFX.cpp
        ${SOFAGLFW_SOURCE_DIR}/render/bgfx/BgfxNativeWindow.cpp
        ${SOFAGLFW_SOURCE_DIR}/render/bgfx/BgfxCallback.cpp
        ${SOFAGLFW_SOURCE_DIR}/render/bgfx/SceneFrameBuffer.cpp
    )
endif()

# OpenGL backend translation units (only the gl TUs include <GL/*>, Sofa.GL)
if(Sofa.GL_FOUND)
    LIST(APPEND HEADER_FILES
        ${SOFAGLFW_SOURCE_DIR}/render/gl/RenderBackendGL.h
        ${SOFAGLFW_SOURCE_DIR}/render/gl/SceneRendererGL.h
    )
    LIST(APPEND SOURCE_FILES
        ${SOFAGLFW_SOURCE_DIR}/render/gl/RenderBackendGL.cpp
        ${SOFAGLFW_SOURCE_DIR}/render/gl/SceneRendererGL.cpp
        ${SOFAGLFW_SOURCE_DIR}/render/gl/VideoRecorderGL.cpp
    )
endif()

if(Sofa.GUI.Common_FOUND)
    LIST(APPEND HEADER_FILES ${SOFAGLFW_SOURCE_DIR}/SofaGLFWGUI.h)
    LIST(APPEND SOURCE_FILES ${SOFAGLFW_SOURCE_DIR}/SofaGLFWGUI.cpp)
endif()

add_library(${PROJECT_NAME} SHARED ${HEADER_FILES} ${SOURCE_FILES})

target_link_libraries(${PROJECT_NAME} PUBLIC Sofa.Simulation.Common Sofa.Component.Visual Sofa.Component.Setting)
target_link_libraries(${PROJECT_NAME} PUBLIC glfw)

target_include_directories(${PROJECT_NAME} PUBLIC 
    $<BUILD_INTERFACE:${glfw_SOURCE_DIR}/include>  
    $<INSTALL_INTERFACE:include>
)

if(BGFXPlugin_FOUND)
    message("${PROJECT_NAME}: BGFXPlugin (bgfx) rendering backend enabled.")
    target_link_libraries(${PROJECT_NAME} PUBLIC BGFXPlugin)
    # The background image shaders, compiled with BGFXPlugin's shaderc. The build
    # tree's copy is used until they are installed (SceneRendererBGFX::drawBackgroundImage).
    set(SOFAGLFW_SHADERS_DIR "${CMAKE_CURRENT_BINARY_DIR}/shaders")
    bgfxplugin_add_shaders(${PROJECT_NAME}
        SOURCE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/resources/shaders/src"
        OUTPUT_DIR "${SOFAGLFW_SHADERS_DIR}"
        INSTALL_DIR "share/sofa/${PROJECT_NAME}/shaders"
        SHADERS
            vs_background VERTEX varying_background.def.sc
            fs_background FRAGMENT varying_background.def.sc
            fs_background_gradient FRAGMENT varying_background.def.sc
    )
    target_compile_definitions(${PROJECT_NAME} PRIVATE SOFAGLFW_SHADERS_DIR="${SOFAGLFW_SHADERS_DIR}")
endif()

if(Sofa.GL_FOUND)
    message("${PROJECT_NAME}: Sofa.GL (legacy OpenGL) rendering backend enabled.")
    target_link_libraries(${PROJECT_NAME} PUBLIC Sofa.GL)
endif()

if(Sofa.GUI.Common_FOUND)
    target_link_libraries(${PROJECT_NAME} PUBLIC Sofa.GUI.Common)
endif()

if(Sofa.GUI.Batch_FOUND)
    target_link_libraries(${PROJECT_NAME} PRIVATE Sofa.GUI.Batch)
endif()

sofa_find_package(SofaPython3 QUIET)
if(SofaPython3_FOUND)
    add_subdirectory(bindings)
endif()

if(TARGET PkgConfig::FFMPEG)
    target_link_libraries(${PROJECT_NAME} PRIVATE PkgConfig::FFMPEG)
    set(SOFAGLFW_HAVE_FFMPEG 1)
endif()

add_definitions("-DSOFAGLFW_RESOURCES_DIR=\"${CMAKE_CURRENT_SOURCE_DIR}/resources\"")

# FFMPEG_exec
sofa_find_package(FFMPEG_exec BOTH_SCOPES)
# FFMPEG
if(FFMPEG_EXEC_FOUND)
    install(PROGRAMS "${FFMPEG_EXEC_FILE}" DESTINATION ${CMAKE_INSTALL_PREFIX}/bin COMPONENT applications)
endif()

# Create build and install versions of .ini file for resources finding
#### For build tree
set(FFMPEG_EXEC_PATH "${FFMPEG_EXEC_FILE}") # absolute path for build dir, see .ini file
configure_file(${CMAKE_CURRENT_SOURCE_DIR}/etc/${PROJECT_NAME}.ini.in "${CMAKE_BINARY_DIR}/etc/${PROJECT_NAME}.ini")

#### For install tree
get_filename_component(FFMPEG_EXEC_FILENAME "${FFMPEG_EXEC_FILE}" NAME)
if(FFMPEG_EXEC_FILENAME)
    set(FFMPEG_EXEC_PATH "../bin/${FFMPEG_EXEC_FILENAME}")
else()
    #If ffmpeg hasn't been found, it'll not be shipped but we still want to offer the possibility for the user to use it
    #easily by putting the executable alongside runSofa
    set(FFMPEG_EXEC_PATH "../bin/ffmpeg")
    if(WIN32)
        set(FFMPEG_EXEC_PATH "${FFMPEG_EXEC_PATH}.exe")
    endif()
endif()
configure_file(${CMAKE_CURRENT_SOURCE_DIR}/etc/${PROJECT_NAME}.ini.in "${CMAKE_BINARY_DIR}/etc/installed${PROJECT_NAME}.ini")
#Hack relative tree to ../../etc because of Windows:NSIS that doesn't allow absolute install path.  
install(FILES "${CMAKE_BINARY_DIR}/etc/installed${PROJECT_NAME}.ini" DESTINATION ../../etc  RENAME ${PROJECT_NAME}.ini COMPONENT applications)



sofa_create_package_with_targets(
    PACKAGE_NAME ${PROJECT_NAME}
    PACKAGE_VERSION ${Sofa_VERSION}
    TARGETS ${PROJECT_NAME} AUTO_SET_TARGET_PROPERTIES
    INCLUDE_SOURCE_DIR "src"
    INCLUDE_INSTALL_DIR "${PROJECT_NAME}"
    RELOCATABLE "plugins"
)

include(cmake/packaging.cmake)
