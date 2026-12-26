// SPDX-License-Identifier: GPL-3.0-or-later
// Texts of the tracker and the setup window in the language chosen in the filter. Every text is written in both languages where it is used.
#pragma once
#include "shared.h"
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#undef small
#include <string>
namespace hc {
inline std::atomic<uint32_t> *LANG = nullptr;
inline bool japanese() { static const bool win = PRIMARYLANGID(GetUserDefaultUILanguage()) == LANG_JAPANESE; const uint32_t l = LANG ? LANG->load() : 0; return l ? l == 1 : win; }
inline const char *say_in(const char *ja, const char *en) { return japanese() ? ja : en; }
inline std::string one_of(const std::string &s) { const size_t i = s.find(" / "); return i == std::string::npos ? s : japanese() ? s.substr(0, i) : s.substr(i + 3); }      // "Japanese / English"
}
