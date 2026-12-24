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

#include <SofaImGui/ImGuiGUIEngine.h>
#include <algorithm>
#include <SofaGLFW/SofaGLFWBaseGUI.h>
#include <sofa/simulation/SceneLoaderFactory.h>
#include <imgui.h>
#include <imgui_internal.h> //imgui_internal.h is included in order to use the DockspaceBuilder API (which is still in development)
#include <Style.h>
#include <sofa/helper/Utils.h>
#include "Settings.h"

#include <SofaImGui/UIStrings.h>
#include "SofaImGui/AppIniFile.h"

namespace windows
{

    void showSettings(const char* const& windowNameSettings,
                      CSimpleIniA &ini,
                      WindowState& winManagerSettings,
                      sofaimgui::ImGuiGUIEngine* engine,
                      sofaglfw::SofaGLFWBaseGUI* baseGUI)
    {
        if (*winManagerSettings.getStatePtr())
        {
            if (ImGui::Begin(windowNameSettings, winManagerSettings.getStatePtr()))
            {
                const char* theme = ini.GetValue("Style", "theme", sofaimgui::defaultStyle.c_str());
                static std::size_t styleCurrent = std::distance(std::begin(sofaimgui::listStyles), std::find_if(std::begin(sofaimgui::listStyles), std::end(sofaimgui::listStyles),
                                                                                                                [&theme](const char* el){return std::string(el) == std::string(theme); }));
                if (ImGui::BeginCombo("Theme",  sofaimgui::listStyles[styleCurrent]))
                {
                    for (std::size_t n = 0 ; n < sofaimgui::listStyles.size(); ++n)
                    {
                        const bool isSelected = styleCurrent == n;
                        if (ImGui::Selectable(sofaimgui::listStyles[n], isSelected))
                        {
                            styleCurrent = n;

                            sofaimgui::setStyle(sofaimgui::listStyles[styleCurrent]);
                            const auto style = sofaimgui::listStyles[styleCurrent];
                            ini.SetValue("Style", "theme", style, sofaimgui::ini::styleDescription);
                            SI_Error rc = ini.SaveFile(sofaimgui::AppIniFile::getAppIniFile().c_str());
                        }
                        if (isSelected)
                            ImGui::SetItemDefaultFocus();
                    }
                    ImGui::EndCombo();
                }

                float iniGlobalScale = static_cast<float>(ini.GetDoubleValue("Visualization", "globalScale", 1.0));
                {
                    float globalScale = iniGlobalScale;
                    constexpr float MIN_SCALE = 0.3f;
                    constexpr float MAX_SCALE = 2.0f;
                    ImGui::DragFloat("global scale", &globalScale, 0.005f, MIN_SCALE, MAX_SCALE, "%.2f", ImGuiSliderFlags_AlwaysClamp); // Scale everything
                    
                    engine->setScale(globalScale);
                    
                    ini.SetDoubleValue("Visualization", "globalScale", static_cast<double>(globalScale));
                    if (std::abs(iniGlobalScale - globalScale) > 0.005f)
                    {
                        [[maybe_unused]] SI_Error rc = ini.SaveFile(sofaimgui::AppIniFile::getAppIniFile().c_str());
                    }
                }

                bool alwaysShowFrameGizmo = ini.GetBoolValue("Visualization", "alwaysShowFrameGizmo", true);
                if (ImGui::Checkbox("Always show frame gizmo", &alwaysShowFrameGizmo))
                {
                    ini.SetBoolValue("Visualization", "alwaysShowFrameGizmo", alwaysShowFrameGizmo);
                    [[maybe_unused]] SI_Error rc = ini.SaveFile(sofaimgui::AppIniFile::getAppIniFile().c_str());
                }

                bool showViewportSettingsButton = ini.GetBoolValue("Visualization", "showViewportSettingsButton", true);
                if (ImGui::Checkbox("Show viewport settings button", &showViewportSettingsButton))
                {
                    ini.SetBoolValue("Visualization", "showViewportSettingsButton", showViewportSettingsButton);
                    [[maybe_unused]] SI_Error rc = ini.SaveFile(sofaimgui::AppIniFile::getAppIniFile().c_str());
                }
                
                bool rememberWindowPosition = ini.GetBoolValue("Window", "rememberWindowPosition", true);
                if (ImGui::Checkbox("Remember window position", &rememberWindowPosition))
                {
                    ini.SetBoolValue("Window", "rememberWindowPosition", rememberWindowPosition);
                    [[maybe_unused]] SI_Error rc = ini.SaveFile(sofaimgui::AppIniFile::getAppIniFile().c_str());
                }
                
                bool rememberWindowSize = ini.GetBoolValue("Window", "rememberWindowSize", true);
                if (ImGui::Checkbox("Remember window size", &rememberWindowSize))
                {
                    ini.SetBoolValue("Window", "rememberWindowSize", rememberWindowSize);
                    [[maybe_unused]] SI_Error rc = ini.SaveFile(sofaimgui::AppIniFile::getAppIniFile().c_str());
                }

                if (baseGUI)
                {
                    bool vsync = baseGUI->isVsync();
                    if (ImGui::Checkbox("VSync", &vsync))
                    {
                        baseGUI->setVsync(vsync);
                        ini.SetBoolValue("Rendering", "vsync", vsync);
                        [[maybe_unused]] SI_Error rc = ini.SaveFile(sofaimgui::AppIniFile::getAppIniFile().c_str());
                    }

                    static constexpr int msaaLevels[] = { 0, 2, 4, 8, 16 };
                    static constexpr const char* msaaLabels[] = { "Off", "2x", "4x", "8x", "16x" };
                    int currentMsaa = baseGUI->getMsaa();
                    int currentIdx = 0;
                    for (int i = 0; i < 5; ++i)
                    {
                        if (msaaLevels[i] == currentMsaa)
                        {
                            currentIdx = i;
                            break;
                        }
                    }
                    if (ImGui::Combo("MSAA", &currentIdx, msaaLabels, 5))
                    {
                        baseGUI->setMsaa(msaaLevels[currentIdx]);
                        ini.SetLongValue("Rendering", "msaa", msaaLevels[currentIdx]);
                        [[maybe_unused]] SI_Error rc = ini.SaveFile(sofaimgui::AppIniFile::getAppIniFile().c_str());
                    }

                    // Rendering styles of the debug drawing (collision models, force
                    // fields...) and of the visual models, when the backend offers several.
                    auto styleCombo = [&](sofaglfw::render::RenderStyleScope scope, const char* label,
                                          const char* iniKey, const char* tooltip)
                    {
                        const std::vector<std::string> styles = baseGUI->renderStyles(scope);
                        if (styles.empty())
                            return;
                        const std::string currentStyle = baseGUI->getRenderStyle(scope);
                        if (ImGui::BeginCombo(label, currentStyle.c_str()))
                        {
                            for (const std::string& style : styles)
                            {
                                const bool isSelected = style == currentStyle;
                                if (ImGui::Selectable(style.c_str(), isSelected) && !isSelected)
                                {
                                    baseGUI->setRenderStyle(scope, style);
                                    ini.SetValue("Rendering", iniKey, style.c_str());
                                    [[maybe_unused]] SI_Error rc = ini.SaveFile(sofaimgui::AppIniFile::getAppIniFile().c_str());
                                }
                                if (isSelected)
                                    ImGui::SetItemDefaultFocus();
                            }
                            ImGui::EndCombo();
                        }
                        ImGui::SetItemTooltip("%s", tooltip);
                    };
                    styleCombo(sofaglfw::render::RenderStyleScope::Debug, "Debug rendering", "debugDrawStyle",
                               "Studio: soft lighting, outlined elements and round points.\n"
                               "Classic: a headlight, square points.");
                    styleCombo(sofaglfw::render::RenderStyleScope::Visual, "Visual rendering", "visualStyle",
                               "Studio: physically based materials under key and fill lights.\n"
                               "Classic: a headlight with Phong highlights.");

                    // Effects, in the styles that have them (@p effectStyles): a checkbox, disabled
                    // when none of the current styles @p current is one of them, saved under
                    // @p iniKey. @p scope: what these styles are of, for the tooltip.
                    const std::string visualStyle = baseGUI->getRenderStyle(sofaglfw::render::RenderStyleScope::Visual);
                    const std::string debugStyle = baseGUI->getRenderStyle(sofaglfw::render::RenderStyleScope::Debug);
                    auto effectCheckbox = [&](const char* label, const char* iniKey,
                                              const std::vector<std::string>& effectStyles, bool enabled,
                                              const auto& setEnabled, const char* tooltip,
                                              const std::vector<std::string>& current, const char* scope)
                    {
                        if (effectStyles.empty())
                            return;
                        const bool applies = std::find_first_of(current.begin(), current.end(),
                                                                effectStyles.begin(), effectStyles.end()) != current.end();
                        ImGui::BeginDisabled(!applies);
                        if (ImGui::Checkbox(label, &enabled))
                        {
                            setEnabled(enabled);
                            ini.SetBoolValue("Rendering", iniKey, enabled);
                            [[maybe_unused]] SI_Error rc = ini.SaveFile(sofaimgui::AppIniFile::getAppIniFile().c_str());
                        }
                        ImGui::EndDisabled();
                        if (ImGui::IsItemHovered(ImGuiHoveredFlags_ForTooltip | ImGuiHoveredFlags_AllowWhenDisabled))
                        {
                            std::string styles;
                            for (const std::string& style : effectStyles)
                                styles += (styles.empty() ? "" : ", ") + style;
                            ImGui::SetTooltip("%s\n(%s %s rendering).", tooltip, styles.c_str(), scope);
                        }
                    };
                    effectCheckbox("Ambient occlusion", "ambientOcclusion", baseGUI->ambientOcclusionStyles(),
                                   baseGUI->isAmbientOcclusionEnabled(),
                                   [&](bool enabled) { baseGUI->setAmbientOcclusionEnabled(enabled); },
                                   "Darkens the creases and contacts of the visual models",
                                   { visualStyle }, "visual");
                    effectCheckbox("Shadows", "shadows", baseGUI->shadowStyles(), baseGUI->areShadowsEnabled(),
                                   [&](bool enabled) { baseGUI->setShadowsEnabled(enabled); },
                                   "Casts soft shadows of the visual models on each other,\n"
                                   "from the key light",
                                   { visualStyle }, "visual");
                    effectCheckbox("Reflections", "reflections", baseGUI->reflectionStyles(),
                                   baseGUI->areReflectionsEnabled(),
                                   [&](bool enabled) { baseGUI->setReflectionsEnabled(enabled); },
                                   "Glossy visual models reflect a photo studio,\n"
                                   "whose softboxes make their highlights",
                                   { visualStyle }, "visual");
                    effectCheckbox("Fade lines with depth", "lineFade", baseGUI->lineFadeStyles(),
                                   baseGUI->isLineFadeEnabled(),
                                   [&](bool enabled) { baseGUI->setLineFadeEnabled(enabled); },
                                   "The lines and wireframes of each object fade toward the background\n"
                                   "with their depth, which makes dense ones readable",
                                   { debugStyle, visualStyle }, "debug or visual");
                    effectCheckbox("See-through debug drawing", "seeThrough", baseGUI->seeThroughStyles(),
                                   baseGUI->isSeeThroughEnabled(),
                                   [&](bool enabled) { baseGUI->setSeeThroughEnabled(enabled); },
                                   "What the opaque visual models hide inside them shows faintly\n"
                                   "through them: finite elements, springs, collision models",
                                   { debugStyle }, "debug");
                }

            }
            ImGui::End();
        }
    }
}
