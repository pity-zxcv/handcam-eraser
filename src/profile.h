// SPDX-License-Identifier: GPL-3.0-or-later
// A profile = what was registered: the empty pad and photos of the mouse without a hand.
// Coordinates are "work pixels": rotated so the mouse points up and scaled so it is about 220 px wide.
#pragma once
#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>
#include <filesystem>
namespace hc {
constexpr uint32_t PROFILE_MAGIC = 0x32504348;
struct Bytes { uint32_t w = 0, h = 0, ch = 0; std::vector<uint8_t> d; };
struct Photo { float ax, ay, th, cx, cy; Bytes img, shadow; };   // anchor in work px, angle, anchor inside the crop; BGRA, BGRX
struct Profile {
	uint32_t W = 0, H = 0, src_w = 0, src_h = 0, tophat = 0; double M[6] = {}; float fall_ref[3] = {}, w0[2] = {15.7f, -119.7f};
	Bytes plate, fall; std::vector<Photo> ex;         // plate: BGR + pass-through mask
	template<class IO> bool io(IO &&f)
	{
		uint32_t magic = PROFILE_MAGIC, ver = 1, n = (uint32_t)ex.size();
		auto v = [&](auto &x) { return f((void *)&x, sizeof x); };
		auto b = [&](Bytes &x) { if (!v(x.w) || !v(x.h) || !v(x.ch) || x.w > 8192 || x.h > 8192 || x.ch > 4 || !x.w || !x.h || !x.ch) return false; x.d.resize((size_t)x.w * x.h * x.ch); return f(x.d.data(), x.d.size()); };
		if (!v(magic) || magic != PROFILE_MAGIC || !v(ver) || ver != 1 || !v(n) || n < 1 || n > 16) return false;
		ex.resize(n);
		if (!v(W) || !v(H) || !v(src_w) || !v(src_h) || !v(tophat) || !v(M) || !v(fall_ref) || !v(w0) || !b(plate) || !b(fall)) return false;
		for (auto &e : ex) if (!v(e.ax) || !v(e.ay) || !v(e.th) || !v(e.cx) || !v(e.cy) || !b(e.img) || !b(e.shadow)) return false;
		return plate.w == W && plate.h == H && plate.ch == 4;
	}
	bool load(const std::string &p) { FILE *f = _wfopen(std::filesystem::u8path(p).c_str(), L"rb"); if (!f) return false; bool ok = io([&](void *d, size_t n) { return fread(d, 1, n, f) == n; }); fclose(f); return ok; }
	bool save(const std::string &p)
	{
		auto dst = std::filesystem::u8path(p), tmp = dst; tmp += L".tmp"; FILE *f = _wfopen(tmp.c_str(), L"wb"); if (!f) return false;
		bool ok = io([&](void *d, size_t n) { return fwrite(d, 1, n, f) == n; }); ok = fclose(f) == 0 && ok; std::error_code e;
		if (ok) { std::filesystem::rename(tmp, dst, e); ok = !e; } return ok;
	}
};
}
