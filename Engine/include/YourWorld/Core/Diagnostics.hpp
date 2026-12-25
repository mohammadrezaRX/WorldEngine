#pragma once

#include <SDL3/SDL.h>

#include <fstream>
#include <string>
#include <string_view>

namespace yw::diagnostics {

// Reports a recoverable failure without calling assert(), abort(), or terminating
// the process. The report is saved and copied before the optional dialog appears.
inline bool reportError(
    const char* title,
    std::string_view details,
    const char* expression = nullptr,
    const char* sourceFile = nullptr,
    int sourceLine = 0) noexcept {
    try {
        std::string report = "PISHTAZ / WORLDENGINE ERROR REPORT\n";
        report += "Title: ";
        report += (title != nullptr ? title : "Runtime error");
        report += "\nPlatform: ";
        const char* platform = SDL_GetPlatform();
        report += (platform != nullptr ? platform : "unknown");
        report += "\n";

        if (expression != nullptr) {
            report += "Assertion: ";
            report += expression;
            report += "\n";
        }
        if (sourceFile != nullptr) {
            report += "Source: ";
            report += sourceFile;
            report += ":";
            report += std::to_string(sourceLine);
            report += "\n";
        }
        report += "Details:\n";
        if (!details.empty()) {
            report.append(details.data(), details.size());
        } else {
            report += "(no additional details)";
        }

        const char* sdlError = SDL_GetError();
        if (sdlError != nullptr && sdlError[0] != '\0') {
            report += "\n\nLast SDL error: ";
            report += sdlError;
        }

        std::string reportPath;
        char* preferencePath = SDL_GetPrefPath("WorldEngine", "Pishtaz");
        if (preferencePath != nullptr) {
            reportPath = preferencePath;
            reportPath += "last_error.txt";
            SDL_free(preferencePath);
            std::ofstream output(reportPath, std::ios::out | std::ios::trunc);
            if (output.is_open()) {
                output << report;
                output.flush();
            }
        }
        if (!reportPath.empty()) {
            report += "\n\nSaved report: ";
            report += reportPath;
        }

        SDL_LogCritical(SDL_LOG_CATEGORY_APPLICATION, "%s", report.c_str());

        // Copy immediately so the report is available even if the dialog cannot
        // be shown by the current platform. The dialog also offers a Copy button.
        (void)SDL_SetClipboardText(report.c_str());

        SDL_MessageBoxButtonData buttons[2]{};
        buttons[0].flags = SDL_MESSAGEBOX_BUTTON_RETURNKEY_DEFAULT;
        buttons[0].buttonID = 1;
        buttons[0].text = "Copy error";
        buttons[1].flags = SDL_MESSAGEBOX_BUTTON_ESCAPEKEY_DEFAULT;
        buttons[1].buttonID = 0;
        buttons[1].text = "Close";

        SDL_MessageBoxData messageBox{};
        messageBox.flags = SDL_MESSAGEBOX_ERROR;
        messageBox.title = "Pishtaz - Error Report";
        messageBox.message = report.c_str();
        messageBox.numbuttons = 2;
        messageBox.buttons = buttons;

        int selectedButton = 0;
        if (SDL_ShowMessageBox(&messageBox, &selectedButton) && selectedButton == 1) {
            (void)SDL_SetClipboardText(report.c_str());
        }
    } catch (...) {
        constexpr const char* fallback =
            "Pishtaz detected an error, but could not construct the full report.";
        SDL_LogCritical(SDL_LOG_CATEGORY_APPLICATION, "%s", fallback);
        (void)SDL_SetClipboardText(fallback);
        (void)SDL_ShowSimpleMessageBox(
            SDL_MESSAGEBOX_ERROR, "Pishtaz - Error Report", fallback, nullptr);
    }
    return false;
}

// Always-active, non-fatal assertion. On failure it reports and returns false;
// callers must stop the current operation instead of continuing with invalid state.
inline bool softAssert(
    bool condition,
    const char* expression,
    const char* sourceFile,
    int sourceLine,
    std::string_view details) noexcept {
    if (condition) return true;
    return reportError(
        "Recoverable assertion failed", details, expression, sourceFile, sourceLine);
}

} // namespace yw::diagnostics

#define YW_SOFT_ASSERT(condition, details) \
    (::yw::diagnostics::softAssert( \
        static_cast<bool>(condition), #condition, __FILE__, __LINE__, (details)))
