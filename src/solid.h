// SPDX-License-Identifier: GPL-3.0-or-later
// The mouse as one solid thing: lines with their heights over the pad, the camera that looks at it, and where it lay in every registered photo.
// Made once from the photos (fuse.h) and kept beside the profile. Lengths in work px.
#pragma once
#include "profile.h"
#include "predict.h"
namespace hc {
struct Solid {
	struct Pt { float x, y, nx, ny, z; uint32_t in; };            // place and normal in the mouse's own axes (anchor = 0, front = -y), height, 1 = line inside the outline
	struct Place { float x, y, th, q; };                         // of a photo: point of the pad below the anchor, angle, how well the lines fit there
	double f = 0, tx = 0, ty = 0, cx = 0, cy = 0, za = 0, h[6] = {};   // camera (the pad has scale 1 in the middle), height of the anchor, height of the shell over the anchor: x y xx xy yy
	uint32_t key = 0; float err = 0; std::vector<Place> at; std::vector<Pt> p; double R[9] = {};
	bool ready() const { return f > 0 && !p.empty(); }
	void init() { const double a = cos(tx), b = sin(tx), c = cos(ty), d = sin(ty); const double r[9] = {c, 0, d, b * d, a, -b * c, -a * d, b, a * c}; std::copy(r, r + 9, R); }
	V2 see(V2 g, double z) const { const double x = g.x - cx, y = g.y - cy, w = 1 / (1 + (R[6] * x + R[7] * y - R[8] * z) / f); return {(R[0] * x + R[1] * y - R[2] * z) * w + cx, (R[3] * x + R[4] * y - R[5] * z) * w + cy}; }
	V2 below(V2 q, double z) const { V2 g = q; for (int i = 0; i < 12; i++) { V2 e = see(g, z) - q; g = g - e; if (len(e) < 1e-4) break; } return g; }      // the point of the pad under something seen at q in height z
	double height(double x, double y) const { x *= .01; y *= .01; return h[1] * x + h[2] * y + h[3] * x * x + h[4] * x * y + h[5] * y * y; }
	// Near the anchor the picture is J * (place on the mouse) + k * (height over the anchor)
	struct Look { double J[4]; V2 k; };
	Look look(V2 anchor, double th) const { const V2 g = below(anchor, za); const double e = 60; Look o; V2 u = rot(th, {e, 0}), v = rot(th, {0, e}), a = (see(g + u, za) - see(g - u, za)) * (.5 / e), b = (see(g + v, za) - see(g - v, za)) * (.5 / e); o.J[0] = a.x; o.J[1] = b.x; o.J[2] = a.y; o.J[3] = b.y; o.k = (see(g, za + 30) - see(g, za - 30)) * (1 / 60.); return o; }
	static uint32_t sum(const Profile &p) { uint32_t s = 2166136261u; auto add = [&](const void *d, size_t n) { for (size_t i = 0; i < n; i++) s = (s ^ ((const uint8_t *)d)[i]) * 16777619u; }; for (auto &e : p.ex) { add(&e.ax, 20); add(&e.img.w, 8); add(e.img.d.data() + e.img.d.size() / 2, std::min<size_t>(4096, e.img.d.size() / 2)); } return s; }
	// all photos in the one frame of the solid mouse, instead of each with the error of its own registration
	void apply(Profile &p) const { if (at.size() != p.ex.size()) return; for (size_t i = 0; i < at.size(); i++) { auto &e = p.ex[i]; V2 a = see({at[i].x, at[i].y}, za); e.cx += (float)a.x - e.ax; e.cy += (float)a.y - e.ay; e.ax = (float)a.x; e.ay = (float)a.y; e.th = at[i].th; } }
	static std::filesystem::path path(const std::string &profile) { auto q = std::filesystem::u8path(profile); q.replace_extension(L".solid"); return q; }
	static constexpr uint32_t MAGIC3 = 0x33444C53;
	template<class IO> bool io(IO &&g) { uint32_t m = MAGIC3, v = 1, n = (uint32_t)at.size(), k = (uint32_t)p.size(); auto w = [&](auto &x) { return g((void *)&x, sizeof x); }; if (!w(m) || m != MAGIC3 || !w(v) || v != 1 || !w(key) || !w(err) || !w(n) || !w(k) || n > 24 || k > 5000 || !w(f) || !w(tx) || !w(ty) || !w(cx) || !w(cy) || !w(za) || !w(h)) return false; at.resize(n); p.resize(k); return (!n || g(at.data(), n * sizeof(Place))) && (!k || g(p.data(), k * sizeof(Pt))); }
	bool load(const std::string &profile, uint32_t want) { *this = Solid(); FILE *F = _wfopen(path(profile).c_str(), L"rb"); if (!F) return false; bool ok = io([&](void *d, size_t n) { return fread(d, 1, n, F) == n; }) && key == want; fclose(F); if (!ok) { *this = Solid(); return false; } init(); return true; }
	bool save(const std::string &profile) { auto dst = path(profile), tmp = dst; tmp += L".tmp"; FILE *F = _wfopen(tmp.c_str(), L"wb"); if (!F) return false; bool ok = io([&](void *d, size_t n) { return fwrite(d, 1, n, F) == n; }); ok = fclose(F) == 0 && ok; std::error_code e; if (ok) { std::filesystem::rename(tmp, dst, e); ok = !e; } return ok; }
};
}
