// SPDX-License-Identifier: GPL-3.0-or-later
// Draws the arm of a VRM model with the graphics functions of OBS, at the same moment and pose as the mouse.
#pragma once
#include "rig.h"
#include <graphics/graphics.h>
#include <functional>
#include <wincodec.h>
namespace hc {
struct ArmView { double M[6], cx, cy, mpp, lift; uint32_t w, h; };   // source px -> work px; work px of the picture's middle; metres per work px; camera height in metres
struct Arm {
	struct Part { gs_vertbuffer_t *vb = nullptr; gs_indexbuffer_t *ib = nullptr; uint32_t n = 0; int mat = 0; };
	Model model; Rig rig; std::vector<Part> parts; std::vector<gs_texture_t *> tex; Part body; gs_texture_t *white = nullptr; gs_effect_t *fx = nullptr; gs_texrender_t *pic = nullptr, *ground = nullptr, *high = nullptr; bool ready = false; std::string path, error; size_t tris = 0;
	static void drop(Part &p) { gs_vertexbuffer_destroy(p.vb); gs_indexbuffer_destroy(p.ib); p = {}; }
	void clear() { for (auto &p : parts) drop(p); for (auto *t : tex) gs_texture_destroy(t); drop(body); parts.clear(); tex.clear(); ready = false; tris = 0; }
	void free() { clear(); gs_texture_destroy(white); gs_texrender_destroy(pic); gs_texrender_destroy(ground); gs_texrender_destroy(high); gs_effect_destroy(fx); white = nullptr; pic = ground = high = nullptr; fx = nullptr; path.clear(); }
	static gs_texture_t *decode(const std::vector<uint8_t> &d)
	{
		if (d.empty()) return nullptr; IWICImagingFactory *f = nullptr; IWICStream *s = nullptr; IWICBitmapDecoder *c = nullptr; IWICBitmapFrameDecode *r = nullptr; IWICFormatConverter *v = nullptr; std::vector<std::vector<uint8_t>> mip; UINT w = 0, h = 0; HRESULT co = CoInitializeEx(nullptr, COINIT_MULTITHREADED);
		bool ok = SUCCEEDED(CoCreateInstance(CLSID_WICImagingFactory, nullptr, CLSCTX_INPROC_SERVER, IID_PPV_ARGS(&f))) && SUCCEEDED(f->CreateStream(&s)) && SUCCEEDED(s->InitializeFromMemory((BYTE *)d.data(), (DWORD)d.size())) && SUCCEEDED(f->CreateDecoderFromStream(s, nullptr, WICDecodeMetadataCacheOnDemand, &c)) && SUCCEEDED(c->GetFrame(0, &r)) && SUCCEEDED(r->GetSize(&w, &h)) && w && h && w <= 16384 && h <= 16384 && SUCCEEDED(f->CreateFormatConverter(&v)) && SUCCEEDED(v->Initialize(r, GUID_WICPixelFormat32bppRGBA, WICBitmapDitherTypeNone, nullptr, 0, WICBitmapPaletteTypeCustom));
		if (ok) { mip.emplace_back((size_t)w * h * 4); ok = SUCCEEDED(v->CopyPixels(nullptr, w * 4, (UINT)mip[0].size(), mip[0].data())); } for (IUnknown *u : {(IUnknown *)v, (IUnknown *)r, (IUnknown *)c, (IUnknown *)s, (IUnknown *)f}) if (u) u->Release(); if (SUCCEEDED(co)) CoUninitialize(); if (!ok) return nullptr;
		uint32_t W = w, H = h, bw = w, bh = h; size_t first = 0;
		while (W > 1 || H > 1) { uint32_t a = std::max(1u, W / 2), b = std::max(1u, H / 2); auto &p = mip.back(); std::vector<uint8_t> q((size_t)a * b * 4); for (uint32_t y = 0; y < b; y++) for (uint32_t x = 0; x < a; x++) { uint32_t x1 = std::min(2 * x + 1, W - 1), y1 = std::min(2 * y + 1, H - 1); const uint8_t *k[4] = {&p[(2 * y * (size_t)W + 2 * x) * 4], &p[(2 * y * (size_t)W + x1) * 4], &p[(y1 * (size_t)W + 2 * x) * 4], &p[(y1 * (size_t)W + x1) * 4]}; for (int i = 0; i < 4; i++) q[(y * (size_t)a + x) * 4 + i] = (uint8_t)((k[0][i] + k[1][i] + k[2][i] + k[3][i] + 2) / 4); } mip.push_back(std::move(q)); W = a; H = b; if (std::max(bw, bh) > 2048) { first++; bw = W; bh = H; } }
		std::vector<const uint8_t *> l; for (size_t i = first; i < mip.size(); i++) l.push_back(mip[i].data()); return gs_texture_create(bw, bh, GS_RGBA, (uint32_t)l.size(), l.data(), 0);
	}
	static Part upload(const std::vector<Vert> &v, const std::vector<uint32_t> &i, int mat)
	{
		auto *d = gs_vbdata_create(); size_t n = v.size(); d->num = n; d->points = (vec3 *)bzalloc(n * sizeof(vec3)); d->normals = (vec3 *)bzalloc(n * sizeof(vec3)); d->num_tex = 3; d->tvarray = (gs_tvertarray *)bzalloc(3 * sizeof(gs_tvertarray)); const size_t w[3] = {2, 4, 4}; float *t[3]; for (int k = 0; k < 3; k++) { d->tvarray[k].width = w[k]; d->tvarray[k].array = t[k] = (float *)bzalloc(n * w[k] * 4); }
		for (size_t k = 0; k < n; k++) { vec3_set(&d->points[k], v[k].p[0], v[k].p[1], v[k].p[2]); vec3_set(&d->normals[k], v[k].n[0], v[k].n[1], v[k].n[2]); memcpy(t[0] + k * 2, v[k].uv, 8); memcpy(t[1] + k * 4, v[k].j, 16); memcpy(t[2] + k * 4, v[k].w, 16); }
		void *q = bzalloc(i.size() * 4); memcpy(q, i.data(), i.size() * 4); Part p; p.vb = gs_vertexbuffer_create(d, 0); p.ib = gs_indexbuffer_create(GS_UNSIGNED_LONG, q, i.size(), 0); p.n = (uint32_t)i.size(); p.mat = mat; return p;
	}
	// call inside the graphics context
	void load(const std::string &file, gs_effect_t *effect)
	{
		if (effect) fx = effect; if (file == path) return; clear(); path = file; error.clear(); if (file.empty()) return;
		try {
			model.load(file); for (auto &d : model.images) tex.push_back(decode(d)); for (auto &d : model.images) std::vector<uint8_t>().swap(d); for (auto &p : model.prims) { parts.push_back(upload(p.v, p.i, p.mat)); tris += p.i.size() / 3; if (!parts.back().vb || !parts.back().ib) throw std::runtime_error("the graphics card refused the mesh"); std::vector<Vert>().swap(p.v); std::vector<uint32_t>().swap(p.i); }
			std::stable_sort(parts.begin(), parts.end(), [&](const Part &a, const Part &b) { return model.mats[a.mat].blend < model.mats[b.mat].blend; });
			if (!white) { const uint8_t w[4] = {255, 255, 255, 255}, *q = w; white = gs_texture_create(1, 1, GS_RGBA, 1, &q, 0); } ready = fx && white; if (!fx) error = "arm.effect";
		} catch (const std::exception &e) { clear(); error = e.what(); }
	}
	void setup(const Grip &g, double half_w, double half_l, double half_picture)
	{
		if (!ready) return; rig.setup(model, g, half_w, half_l, half_picture); drop(body); std::vector<Vert> v; std::vector<uint32_t> q; const int A = 32, B = 48;   // the mouse itself, only to hide what is behind it
		for (int i = 0; i <= A; i++) for (int j = 0; j <= B; j++) { double x = (i * 2. / A - 1) * half_w, z = (j * 2. / B - 1) * half_l; Vert p{}; p.p[0] = (float)x; p.p[1] = (float)(rig.top(x, z) * .97); p.p[2] = (float)z; v.push_back(p); } for (int i = 0; i < A; i++) for (int j = 0; j < B; j++) { uint32_t a = i * (B + 1) + j, b = a + B + 1; for (uint32_t x : {a, a + 1, b, b, a + 1, b + 1}) q.push_back(x); } body = upload(v, q, 0);
	}
	gs_eparam_t *P(const char *n) const { return gs_effect_get_param_by_name(fx, n); }
	void f1(const char *n, double a) const { gs_effect_set_float(P(n), (float)a); }
	void f3(const char *n, const std::array<float, 3> &a) const { vec3 v; vec3_set(&v, a[0], a[1], a[2]); gs_effect_set_vec3(P(n), &v); }
	void f4(const char *n, double a, double b, double c, double d) const { vec4 v; vec4_set(&v, (float)a, (float)b, (float)c, (float)d); gs_effect_set_vec4(P(n), &v); }
	void draw(const Part &p, const char *tech, const std::function<void()> &set) const { gs_load_vertexbuffer(p.vb); gs_load_indexbuffer(p.ib); while (gs_effect_loop(fx, tech)) { set(); gs_effect_update_params(fx); gs_draw(GS_TRIS, 0, 0); } }
	// mx, mz, th: middle and angle of the mouse, metres and degrees. Results: pic (colour, premultiplied) and ground (shadow on the pad, shadow on the mouse, mouse)
	bool render(const ArmView &v, double mx, double mz, double th, double dt, double light, double raise = 0)
	{
		if (!ready || !body.vb) return false; rig.pose(mx, mz, th, dt); const double D = v.M[0] * v.M[4] - v.M[1] * v.M[3]; double c = cos(th * .017453292519943295), s = sin(th * .017453292519943295); const float mb[12] = {(float)c, 0, (float)-s, (float)mx, 0, 1, 0, 0, (float)s, 0, (float)c, (float)mz}; bool good = true;
		auto cam = [&](const float *b, size_t n) { gs_effect_set_val(P("bones"), b, n * 4); f4("view", v.cx, v.cy, (1 - rig.mh * .95 / v.lift) / v.mpp, v.lift);   /* sizes are right at the top of the mouse, where the camera sees its outline */ f4("inv", v.M[4] / D, -v.M[1] / D, -v.M[3] / D, v.M[0] / D); f4("org", v.M[2], v.M[5], v.w, v.h); };
		auto model_cam = [&] { cam(rig.bones.data(), rig.bones.size()); }; auto cull = gs_get_cull_mode(); gs_blend_state_push(); bool srgb = gs_framebuffer_srgb_enabled(); gs_enable_framebuffer_srgb(false); vec4 zero; vec4_zero(&zero);
		auto pick = [&](int i) { return i >= 0 && i < (int)tex.size() && tex[i] ? tex[i] : white; }; if (!high) high = gs_texrender_create(GS_R16F, GS_Z24_S8); gs_texrender_reset(high);
		if (gs_texrender_begin(high, v.w, v.h)) {
			gs_clear(GS_CLEAR_COLOR | GS_CLEAR_DEPTH, &zero, 1, 0); gs_enable_blending(false); gs_enable_depth_test(true); gs_depth_function(GS_LESS); gs_set_cull_mode(GS_NEITHER); gs_enable_color(true, true, true, true);
			for (auto &p : parts) { auto &m = model.mats[p.mat]; draw(p, "High", [&] { model_cam(); f1("grow", 0); f4("cast", 0, 0, 0, 0); f4("misc", m.cut, 0, 1, 0); gs_effect_set_texture(P("base"), pick(m.tex)); }); }
			gs_texrender_end(high);
		} else good = false;
		double k = std::clamp(std::min(3840. / v.w, 2160. / v.h), 1., 2.); if (!pic) pic = gs_texrender_create(GS_RGBA, GS_Z24_S8); gs_texrender_reset(pic);
		if (gs_texrender_begin(pic, (uint32_t)(v.w * k), (uint32_t)(v.h * k))) {
			gs_clear(GS_CLEAR_COLOR | GS_CLEAR_DEPTH, &zero, 1, 0); gs_enable_blending(false); gs_enable_depth_test(true); gs_depth_function(GS_LESS); gs_set_cull_mode(GS_NEITHER); gs_enable_color(false, false, false, false); draw(body, "Flat", [&] { cam(mb, 12); f4("cast", 0, 0, 0, 0); f1("grow", 0); }); gs_enable_color(true, true, true, true);
			for (int z = 0; z < 2; z++) for (auto &p : parts) {
				auto &m = model.mats[p.mat]; if (z && m.width <= 0) continue; gs_set_cull_mode(z ? GS_FRONT : m.both ? GS_NEITHER : GS_BACK);
				draw(p, z ? "Line" : "Toon", [&] { model_cam(); if (!z) gs_effect_set_texture(P("high"), gs_texrender_get_texture(high)); f1("grow", z ? m.width : 0); f4("cast", 0, 0, 0, 0); gs_effect_set_texture(P("base"), pick(m.tex)); gs_effect_set_texture(P("shade_map"), pick(m.shade_tex)); gs_effect_set_texture(P("cap_map"), pick(m.cap_tex)); f3("lit", m.lit); f3("shade", m.shade); f3("line_rgb", m.line); f3("rim", m.rim); f3("cap", m.cap_tex >= 0 ? m.cap : std::array<float, 3>{0, 0, 0}); f4("tone", m.shift, m.toony, m.rim_pow, m.rim_lift); f4("misc", m.cut, m.both, light, 0); });
			}
			gs_texrender_end(pic);
		} else good = false;
		gs_enable_depth_test(false); gs_set_cull_mode(GS_NEITHER); if (!ground) ground = gs_texrender_create(GS_RGBA, GS_ZS_NONE); gs_texrender_reset(ground);
		if (good && gs_texrender_begin(ground, std::max(1u, v.w / 4), std::max(1u, v.h / 4))) {
			gs_clear(GS_CLEAR_COLOR, &zero, 1, 0); gs_enable_blending(false); for (int z = 0; z < 2; z++) { gs_enable_color(z == 0, z == 1, false, false); for (auto &p : parts) draw(p, "Flat", [&] { model_cam(); f1("grow", 0); f4("cast", .583, .20, z ? rig.mh * .8 : -raise, 1); }); }
			gs_enable_color(false, false, true, false); draw(body, "Flat", [&] { cam(mb, 12); f4("cast", 0, 0, 0, 0); f1("grow", 0); }); gs_enable_color(true, true, true, true); gs_texrender_end(ground);
		} else good = false;
		gs_load_vertexbuffer(nullptr); gs_load_indexbuffer(nullptr); gs_set_cull_mode(cull); gs_enable_framebuffer_srgb(srgb); gs_blend_state_pop(); return good;
	}
};
}
