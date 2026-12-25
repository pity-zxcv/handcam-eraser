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
struct Area { float q[8] = {}; };                              // left out by the user: four corners in camera px
constexpr uint32_t AREA_MAGIC = 0x41455241; constexpr uint8_t BY_USER = 254;      // plate alpha: 255 found by itself, 254 chosen by the user
struct Profile {
	std::vector<Area> areas;                          // after the photos; older versions do not read that far
	uint32_t W = 0, H = 0, src_w = 0, src_h = 0, tophat = 0; double M[6] = {}; float fall_ref[3] = {}, w0[2] = {15.7f, -119.7f};
	Bytes plate, fall; std::vector<Photo> ex;         // plate: BGR + pass-through mask
	template<class IO> bool io(IO &&f)
	{
		uint32_t magic = PROFILE_MAGIC, ver = 1, n = (uint32_t)ex.size();
		auto v = [&](auto &x) { return f((void *)&x, sizeof x); };
		auto b = [&](Bytes &x) { if (!v(x.w) || !v(x.h) || !v(x.ch) || x.w > 8192 || x.h > 8192 || x.ch > 4 || !x.w || !x.h || !x.ch) return false; x.d.resize((size_t)x.w * x.h * x.ch); return f(x.d.data(), x.d.size()); };
		if (!v(magic) || magic != PROFILE_MAGIC || !v(ver) || ver != 1 || !v(n) || n < 1 || n > 24) return false;
		ex.resize(n);
		if (!v(W) || !v(H) || !v(src_w) || !v(src_h) || !v(tophat) || !v(M) || !v(fall_ref) || !v(w0) || !b(plate) || !b(fall)) return false;
		for (auto &e : ex) if (!v(e.ax) || !v(e.ay) || !v(e.th) || !v(e.cx) || !v(e.cy) || !b(e.img) || !b(e.shadow)) return false;
		return plate.w == W && plate.h == H && plate.ch == 4;
	}
	// Once the user has chosen areas only those count. What used to be found by itself could lie on the pad, where the hand moved, and there it was never erased.
	void only_chosen()
	{
		if (areas.empty() || plate.ch != 4) return; const double D = M[0] * M[4] - M[1] * M[3]; if (!D) return; const double a = M[4] / D, b = -M[1] / D, c = -M[3] / D, d = M[0] / D;
		for (uint32_t y = 0; y < H; y++) for (uint32_t x = 0; x < W; x++) { const double u = x - M[2], v = y - M[5], X = a * u + b * v, Y = c * u + d * v; bool in = false; for (auto &z : areas) { bool k = false; for (int i = 0, j = 3; i < 4; j = i++) { const float *p = z.q + 2 * i, *q = z.q + 2 * j; if ((p[1] > Y) != (q[1] > Y) && X < (q[0] - p[0]) * (Y - p[1]) / (q[1] - p[1]) + p[0]) k = !k; } if (k) { in = true; break; } } plate.d[((size_t)y * W + x) * 4 + 3] = in ? BY_USER : 0; }
	}
	bool load(const std::string &p) { FILE *f = _wfopen(std::filesystem::u8path(p).c_str(), L"rb"); if (!f) return false; bool ok = io([&](void *d, size_t n) { return fread(d, 1, n, f) == n; }); areas.clear(); uint32_t k[2] = {}; if (ok && fread(k, 4, 2, f) == 2 && k[0] == AREA_MAGIC && k[1] <= 64) { areas.resize(k[1]); if (k[1] && fread(areas.data(), sizeof(Area), k[1], f) != k[1]) areas.clear(); } fclose(f); if (ok) only_chosen(); return ok; }
	bool save(const std::string &p)
	{
		auto dst = std::filesystem::u8path(p), tmp = dst; tmp += L".tmp"; FILE *f = _wfopen(tmp.c_str(), L"wb"); if (!f) return false;
		bool ok = io([&](void *d, size_t n) { return fwrite(d, 1, n, f) == n; }); uint32_t k[2] = {AREA_MAGIC, (uint32_t)areas.size()}; ok = ok && fwrite(k, 4, 2, f) == 2 && fwrite(areas.data(), sizeof(Area), areas.size(), f) == areas.size(); ok = fclose(f) == 0 && ok; std::error_code e;
		if (ok) { std::filesystem::rename(tmp, dst, e); ok = !e; } return ok;
	}
};
}
