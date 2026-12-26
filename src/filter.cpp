// SPDX-License-Identifier: GPL-3.0-or-later
// OBS filter: hands camera frames to the tracker process and blends hand and arm of the live picture into a scene without them.
// The bare mouse is never redrawn: it stays the camera picture. Whatever is not recognised as mouse is treated as hand.
#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>
#include <obs-module.h>
#include <util/platform.h>
#include <deque>
#include <filesystem>
#include <functional>
#include "arm.h"
#include "predict.h"
#include "profile.h"
#include "solid.h"
#ifndef HANDCAM_VERSION
#define HANDCAM_VERSION "dev"
#endif
OBS_DECLARE_MODULE()
OBS_MODULE_USE_DEFAULT_LOCALE("handcam-eraser", "en-US")
OBS_MODULE_AUTHOR("handcam-eraser contributors")
#define LOG(l, f, ...) blog(l, "[handcam-eraser] " f, ##__VA_ARGS__)
#include <util/text-lookup.h>
// Texts of the filter: the language of OBS, or the one chosen in the filter
static lookup_t *book[3]; static thread_local int spoken = 0;
static int language(int chosen) { if (chosen == 1 || chosen == 2) return chosen; const char *l = obs_get_locale(); return l && !strncmp(l, "ja", 2) ? 1 : 2; }
static const char *TR(const char *k) { const char *s = nullptr; return spoken && book[spoken] && text_lookup_getstr(book[spoken], k, &s) && s ? s : obs_module_text(k); }
using namespace hc;

struct Tex { float ax, ay, th; uint32_t w, h; gs_texture_t *img, *sh; float px, py; };
struct Held { obs_source_frame *f; double t; };
struct Dot { double t; V2 p; float v; bool gap; };
struct Filter {
	Solid solid;
	uint64_t frame_no = 0, placed_no = 0;
	obs_source_t *ctx = nullptr; gs_effect_t *fx = nullptr;
	gs_texture_t *plate = nullptr, *fall = nullptr; std::vector<Tex> ex; float shell[3] = {1, 1, 1}, box[4] = {-110, -100, 110, 330}; uint32_t W = 0, H = 0, sw = 0, sh = 0, fw = 0, fh = 0; float M[6] = {}, M0[2] = {}, fa[3] = {}; double calm = 1;
	bool loaded = false, bad = false; uint32_t gen = 0, ph = ~0u, placed = 0; std::string path, name, error;
	Glide glide; double air = 0; HANDLE map = nullptr, news = nullptr, proc = nullptr, job = nullptr; uint8_t *mem = nullptr; double delay = 0; bool restart = false;
	std::deque<Held> held; uint64_t last_ts = 0; double off = 0, launched = 0, logged = 0, refreshed = 0; bool have_off = false;
	Estimate est{}; Pose pose; bool shown = false; double sure = 0, mark = -1e9; int sx = 0, sy = 45; uint64_t drawn = 0, blank = 0;
	float hand = 0, arm = 0, vscale = 1; int vec = 0; float op = 0; double img_t = 0, tnow = 0; gs_texture_t *place = nullptr; struct Cross { int mode = 0; double x = 200, y = 200, w = 3, gap = 0, edge = 2, dot = 0; float a = 1; uint32_t rgb = 0xFFFFFF, rim = 0; } cross; double keep_s = .35; std::string skin_path; gs_texture_t *skin = nullptr; float skin_size = 1; gs_texrender_t *live = nullptr, *m1 = nullptr, *m2 = nullptr; std::deque<Dot> trail; V2 vel, tip, smear;
	Arm vr; Grip grip; bool vr_on = false, vr_set = true, vr_click = true, vr_ok = false; double vr_t = 0, vr_light = 1; uint64_t vr_no = 0;   // 3D arm of a VRM model
	int lang = 0;      // 0 as OBS, 1 Japanese, 2 English
	int lang_seen = 0; std::string old_words; // the status in the former language: refreshed once more when the tracker has written the next one
	Head *head() { return (Head *)mem; }
};
static double now_s() { return os_gettime_ns() * 1e-9; }

static void free_gpu(Filter *f) { gs_texture_destroy(f->plate); gs_texture_destroy(f->fall); for (auto &e : f->ex) { gs_texture_destroy(e.img); gs_texture_destroy(e.sh); } f->plate = f->fall = nullptr; f->ex.clear(); f->loaded = false; }
// Colour of the mouse and its outline around the anchor (turned upright), from the registered photos.
static void measure(Filter *f, const Profile &p)
{
	std::vector<uint8_t> c[3]; std::vector<float> b[4]; auto mid = [](auto &v) { std::nth_element(v.begin(), v.begin() + v.size() / 2, v.end()); return v[v.size() / 2]; };
	for (auto &e : p.ex) {
		float q[4] = {1e9f, 1e9f, -1e9f, -1e9f};
		for (uint32_t y = 0; y < e.img.h; y += 2) for (uint32_t x = 0; x < e.img.w; x += 2) {
			const uint8_t *d = &e.img.d[(y * (size_t)e.img.w + x) * 4]; if (d[3] < 128) continue; V2 v = rot(-e.th, {x - e.cx, y - e.cy});
			q[0] = std::min(q[0], (float)v.x); q[1] = std::min(q[1], (float)v.y); q[2] = std::max(q[2], (float)v.x); q[3] = std::max(q[3], (float)v.y);
			if (d[3] > 250 && !(x & 2) && !(y & 2)) for (int i = 0; i < 3; i++) c[i].push_back(d[2 - i]);
		}
		if (q[2] > q[0]) for (int i = 0; i < 4; i++) b[i].push_back(q[i]);
	}
	if (b[0].empty() || c[0].empty()) return; for (int i = 0; i < 4; i++) f->box[i] = mid(b[i]); for (int i = 0; i < 3; i++) f->shell[i] = mid(c[i]) / 255.f; f->vr_set = true;
	LOG(LOG_INFO, "mouse %.0f x %.0f px, front %.0f px ahead of the wheel mark, colour %.2f %.2f %.2f", f->box[2] - f->box[0], f->box[3] - f->box[1], -f->box[1], f->shell[0], f->shell[1], f->shell[2]);
}
static void load_profile(Filter *f)
{
	Profile p; std::error_code e; bool exists = std::filesystem::exists(std::filesystem::u8path(f->path), e), ok = exists && p.load(f->path);
	if (ok && f->solid.load(f->path, Solid::sum(p)) && f->solid.ready()) f->solid.apply(p); else f->solid = Solid();
	auto tex = [](const Bytes &b, gs_color_format c) { const uint8_t *d = b.d.data(); return gs_texture_create(b.w, b.h, c, 1, &d, 0); };
	obs_enter_graphics(); free_gpu(f);
	if (ok) {
		f->plate = tex(p.plate, GS_BGRA); f->fall = tex(p.fall, GS_R8); f->fw = p.fall.w; f->fh = p.fall.h; f->W = p.W; f->H = p.H; f->sw = p.src_w; f->sh = p.src_h; ok = f->plate && f->fall;
		for (int i = 0; i < 6; i++) f->M[i] = (float)p.M[i]; f->M0[0] = f->M[2]; f->M0[1] = f->M[5]; memcpy(f->fa, p.fall_ref, sizeof f->fa);
		for (auto &x : p.ex) { Tex t{x.cx, x.cy, x.th, x.img.w, x.img.h, tex(x.img, GS_BGRA), tex(x.shadow, GS_BGRX), x.ax, x.ay}; ok = ok && t.img && t.sh; f->ex.push_back(t); }
		f->loaded = ok; if (ok) measure(f, p);
	}
	obs_leave_graphics(); f->bad = exists && !ok; LOG(f->bad ? LOG_ERROR : LOG_INFO, "profile %s: %s", f->path.c_str(), ok ? "loaded" : exists ? "unreadable" : "not registered yet");
}
static void stop_tracker(Filter *f)
{
	if (!f->proc) return; f->head()->quit = 1; if (WaitForSingleObject(f->proc, 1000) != WAIT_OBJECT_0) TerminateProcess(f->proc, 1); CloseHandle(f->proc); f->proc = nullptr;
}
static void start_tracker(Filter *f)
{
	f->launched = now_s(); if (!f->mem) return; auto *h = f->head(); h->quit = 0; h->phase = P_NOPROFILE; h->status[0] = 0; h->cmd_ack = h->cmd_seq.load(); h->placed = 0; h->est_seq = 0; h->raw_n = 0; h->est = {};
	snprintf(h->profile, sizeof h->profile, "%s", f->path.c_str());
	std::filesystem::path exe = std::filesystem::u8path(obs_get_module_binary_path(obs_current_module())); exe = std::filesystem::absolute(exe).parent_path() / L"handcam-tracker.exe";
	std::wstring c = L"\"" + exe.wstring() + L"\" --shm " + std::wstring(f->name.begin(), f->name.end()); if (const wchar_t *x = _wgetenv(L"HANDCAM_TRACKER_ARGS")) c += std::wstring(L" ") + x;
	STARTUPINFOW si{sizeof si}; PROCESS_INFORMATION pi{};
	if (CreateProcessW(exe.c_str(), c.data(), nullptr, nullptr, FALSE, CREATE_NO_WINDOW | CREATE_SUSPENDED, nullptr, nullptr, &si, &pi)) { AssignProcessToJobObject(f->job, pi.hProcess); ResumeThread(pi.hThread); CloseHandle(pi.hThread); f->proc = pi.hProcess; LOG(LOG_INFO, "tracker started (pid %lu)", pi.dwProcessId); }
	else LOG(LOG_ERROR, "cannot start handcam-tracker.exe (error %lu)", GetLastError());
}
static void set_quad(Filter *f, obs_data_t *s)
{
	if (!f->mem) return; auto *h = f->head(); for (int i = 0; i < 8; i++) { char k[8]; snprintf(k, sizeof k, "q%d", i); h->quad[i] = (float)obs_data_get_int(s, k); } h->quad_on = obs_data_get_bool(s, "quad_on"); h->forward = (uint32_t)obs_data_get_int(s, "forward"); h->lang = (uint32_t)language(f->lang);
}
static std::string profile_path(obs_data_t *s)
{
	std::string n = obs_data_get_string(s, "profile"), o; for (unsigned char c : n) o += strchr("\\/:*?\"<>|.", c) || c < 32 ? '_' : (char)c; if (o.empty()) o = "default";
	char *p = obs_module_config_path((o + ".hcp").c_str()); std::string r = p ? p : ""; bfree(p); std::error_code e; std::filesystem::create_directories(std::filesystem::u8path(r).parent_path(), e); return std::filesystem::absolute(std::filesystem::u8path(r), e).u8string();
}
static const char *f_name(void *) { return TR("Name"); }
static void f_defaults(obs_data_t *s) { obs_data_set_default_int(s, "delay", 33); obs_data_set_default_string(s, "profile", "default"); obs_data_set_default_int(s, "vscale", 100); obs_data_set_default_int(s, "sy", 45); { const struct { const char *k; long long v; } c[] = {{"cross_x", 200}, {"cross_y", 200}, {"cross_w", 3}, {"cross_edge", 2}, {"cross_a", 100}, {"cross_rgb", 0xFFFFFFFF}, {"cross_rim", 0xFF000000}}; for (auto &x : c) obs_data_set_default_int(s, x.k, x.v); } obs_data_set_default_int(s, "trail_ms", 350); obs_data_set_default_int(s, "skin_size", 100); obs_data_set_default_int(s, "vrm_size", 100); obs_data_set_default_int(s, "vrm_light", 100); obs_data_set_default_int(s, "vrm_elbow", 3); obs_data_set_default_bool(s, "vrm_click", true); const int q[] = {0, 0, 480, 0, 480, 270, 0, 270}; for (int i = 0; i < 8; i++) { char k[8]; snprintf(k, sizeof k, "q%d", i); obs_data_set_default_int(s, k, q[i]); } }
// A picture that is drawn instead of the mouse, front up.
static void load_skin(Filter *f, const char *path)
{
	if (f->skin_path == path) return; f->skin_path = path; obs_enter_graphics(); gs_texture_destroy(f->skin); f->skin = *path ? gs_texture_create_from_file(path) : nullptr; obs_leave_graphics();
	if (*path && !f->skin) LOG(LOG_WARNING, "cannot read the picture %s", path);
}
static void load_arm(Filter *f, obs_data_t *s)
{
	auto num = [s](const char *k, int lo, int hi) { return (double)std::clamp((int)obs_data_get_int(s, k), lo, hi); }; f->vr_on = obs_data_get_bool(s, "vrm_on"); f->vr_click = obs_data_get_bool(s, "vrm_click"); f->vr_light = num("vrm_light", 20, 200) * .01;
	f->grip = {num("vrm_size", 50, 200) * .01, num("vrm_x", -60, 60) * .001, num("vrm_y", -80, 80) * .001, num("vrm_z", -40, 60) * .001, num("vrm_tilt", -40, 40), num("vrm_turn", -60, 60), num("vrm_elbow", -80, 80) * .01, (int)num("vrm_grip", 0, 2)}; f->vr_set = true; if (f->mem) f->head()->want_clicks = f->vr_on && f->vr_click;
	std::string p = f->vr_on ? obs_data_get_string(s, "vrm") : ""; if (p == f->vr.path) return; char *e = f->vr.fx ? nullptr : obs_module_file("arm.effect"), *err = nullptr; double t = now_s(); obs_enter_graphics(); gs_effect_t *fx = e ? gs_effect_create_from_file(e, &err) : nullptr; f->vr.load(p, fx); obs_leave_graphics(); if (err) LOG(LOG_ERROR, "effect: %s", err); bfree(e); bfree(err);
	if (!p.empty()) { if (f->vr.ready) LOG(LOG_INFO, "3D arm: %zu triangles, %zu joints, %zu swinging, %.2f s", f->vr.tris, f->vr.model.skin.size(), f->vr.model.swings.size(), now_s() - t); else LOG(LOG_WARNING, "cannot use the 3D model: %s", f->vr.error.c_str()); }
}
static void f_update(void *d, obs_data_t *s)
{
	load_arm((Filter *)d, s);
	{ auto *f = (Filter *)d; auto num = [s](const char *k, int hi) { return (double)std::clamp((int)obs_data_get_int(s, k), 0, hi); }; auto &c = f->cross; c.mode = (int)num("cross", 2); c.x = num("cross_x", 4000); c.y = num("cross_y", 4000); c.w = num("cross_w", 100); c.gap = num("cross_gap", 1000); c.edge = num("cross_edge", 50); c.dot = num("cross_dot", 200); c.a = (float)num("cross_a", 100) * .01f; c.rgb = (uint32_t)obs_data_get_int(s, "cross_rgb") & 0xFFFFFF; c.rim = (uint32_t)obs_data_get_int(s, "cross_rim") & 0xFFFFFF; f->keep_s = std::clamp((int)obs_data_get_int(s, "trail_ms"), 100, 5000) * .001; f->skin_size = std::clamp((int)obs_data_get_int(s, "skin_size"), 10, 400) * .01f; load_skin(f, obs_data_get_bool(s, "skin_on") ? obs_data_get_string(s, "skin") : ""); }
	auto *f = (Filter *)d; f->delay = std::clamp((int)obs_data_get_int(s, "delay"), 0, 500) * .001; f->hand = (float)obs_data_get_int(s, "hand") * .01f; f->arm = (float)obs_data_get_int(s, "arm") * .01f; int sx = (int)obs_data_get_int(s, "sx"), sy = (int)obs_data_get_int(s, "sy"); if (!f->path.empty() && (sx != f->sx || sy != f->sy)) f->mark = now_s(); f->sx = sx; f->sy = sy; f->vec = (int)obs_data_get_int(s, "vec"); f->vscale = (float)obs_data_get_int(s, "vscale") * .01f; { const int l = (int)obs_data_get_int(s, "lang"); if (l != f->lang) { f->lang = l; f->ph = ~0u; } } set_quad(f, s); std::string p = profile_path(s); if (p != f->path) { f->path = p; load_profile(f); f->restart = true; }
}
static void *f_create(obs_data_t *s, obs_source_t *ctx)
{
	static std::atomic<int> serial{0}; auto *f = new Filter; f->ctx = ctx; char *p = obs_module_file("handcam.effect"), *err = nullptr; obs_enter_graphics(); f->fx = p ? gs_effect_create_from_file(p, &err) : nullptr; obs_leave_graphics(); if (!f->fx) { f->error = "handcam.effect"; LOG(LOG_ERROR, "effect: %s", err ? err : "missing"); } bfree(p); bfree(err);
	f->name = "Local\\HandcamEraser2_" + std::to_string(GetCurrentProcessId()) + "_" + std::to_string(serial++); f->map = CreateFileMappingA(INVALID_HANDLE_VALUE, nullptr, PAGE_READWRITE, 0, TOTAL, f->name.c_str()); f->mem = f->map ? (uint8_t *)MapViewOfFile(f->map, FILE_MAP_ALL_ACCESS, 0, 0, TOTAL) : nullptr; f->news = CreateEventA(nullptr, FALSE, FALSE, (f->name + "_n").c_str());
	if (f->mem) { auto *h = f->head(); h->version = VERSION; h->slots = SLOTS; h->slot_size = SLOT_SIZE; h->magic = MAGIC; } else f->error = "shared memory";
	f->job = CreateJobObjectW(nullptr, nullptr); JOBOBJECT_EXTENDED_LIMIT_INFORMATION li{}; li.BasicLimitInformation.LimitFlags = JOB_OBJECT_LIMIT_KILL_ON_JOB_CLOSE; SetInformationJobObject(f->job, JobObjectExtendedLimitInformation, &li, sizeof li);
	f_update(f, s); f->restart = false; start_tracker(f); return f;
}
static void drop_held(Filter *f, obs_source_t *p) { for (auto &h : f->held) obs_source_release_frame(p, h.f); f->held.clear(); }
static void f_remove(void *d, obs_source_t *p) { drop_held((Filter *)d, p); }
static void f_destroy(void *d) { auto *f = (Filter *)d; if (f->mem) stop_tracker(f); if (f->job) CloseHandle(f->job); obs_enter_graphics(); free_gpu(f); f->vr.free(); gs_texture_destroy(f->place); gs_texture_destroy(f->skin); gs_texrender_destroy(f->live); gs_texrender_destroy(f->m1); gs_texrender_destroy(f->m2); gs_effect_destroy(f->fx); obs_leave_graphics(); if (f->mem) UnmapViewOfFile(f->mem); if (f->map) CloseHandle(f->map); if (f->news) CloseHandle(f->news); delete f; }

static void send_frame(Filter *f, const obs_source_frame *s, double t)
{
	auto *h = f->head(); uint64_t n = h->frame_seq; uint8_t *b = f->mem + HEAD_SIZE + (n % SLOTS) * SLOT_SIZE; auto *o = (Slot *)b; uint32_t bx[3] = {1, 1, 1}, sx = 1, sy = 1, np = 1;
	switch (s->format) {
	case VIDEO_FORMAT_NV12: np = 2; bx[1] = 2; sx = sy = 2; break; case VIDEO_FORMAT_I420: np = 3; sx = sy = 2; break; case VIDEO_FORMAT_I422: np = 3; sx = 2; break; case VIDEO_FORMAT_I444: np = 3; break;
	case VIDEO_FORMAT_YUY2: case VIDEO_FORMAT_UYVY: case VIDEO_FORMAT_YVYU: bx[0] = 2; break; case VIDEO_FORMAT_BGRA: case VIDEO_FORMAT_BGRX: case VIDEO_FORMAT_RGBA: bx[0] = 4; break; default: return;
	}
	uint32_t w = s->width & ~1u, H = s->height & ~1u, at = PIXELS; o->seq.store(0); std::atomic_thread_fence(std::memory_order_release); for (int p = 0; p < 3; p++) o->off[p] = o->stride[p] = 0;
	for (uint32_t p = 0; p < np; p++) { uint32_t st = w / (p ? sx : 1) * bx[p], rows = H / (p ? sy : 1); if (at + (uint64_t)st * rows > SLOT_SIZE) return; o->off[p] = at; o->stride[p] = st; if (st == s->linesize[p]) memcpy(b + at, s->data[p], (size_t)st * rows); else for (uint32_t i = 0; i < rows; i++) memcpy(b + at + (size_t)i * st, s->data[p] + (size_t)i * s->linesize[p], st); at += st * rows; }
	o->ts = s->timestamp; o->t = t; o->format = s->format; o->w = w; o->h = H; o->full_range = s->full_range; memcpy(o->matrix, s->color_matrix, sizeof o->matrix); memcpy(o->rmin, s->color_range_min, 12); memcpy(o->rmax, s->color_range_max, 12); o->seq.store(n + 1, std::memory_order_release); h->frame_seq.store(n + 1, std::memory_order_release); if (f->news) SetEvent(f->news);
}
static obs_source_frame *f_video(void *d, obs_source_frame *s)
{
	auto *f = (Filter *)d; obs_source_t *p = obs_filter_get_parent(f->ctx); double now = now_s(), ts = s->timestamp * 1e-9, df = now - ts;
	if (!f->have_off || s->timestamp < f->last_ts || s->timestamp - f->last_ts > 1000000000ull || std::abs(df - f->off) > .5) { drop_held(f, p); f->off = df; f->have_off = true; }
	f->off = std::min(f->off + 1.5e-4, df); f->last_ts = s->timestamp; double t = ts + f->off; if (f->mem && obs_source_showing(p)) send_frame(f, s, t);
	double hold = f->loaded ? f->vr_on && f->vr.ready ? std::max(f->delay, .100) : f->delay : 0;   // a drawn hand has no camera picture below it that hides errors: wait until the next pictures are measured too
	 f->held.push_back({s, t}); obs_source_frame *o = nullptr;
	while (!f->held.empty() && (f->held.front().t <= now - hold + .008 || f->held.size() > 40)) { if (o) obs_source_release_frame(p, o); o = f->held.front().f; f->img_t = f->held.front().t; f->held.pop_front(); }
	return o;
}
// Speed at the sensor, from Raw Input alone.
static void motion(Filter *f, const RawView &raw, double t)
{
	const double W = .024; double dt = std::clamp(t - f->tnow, 0., .1); f->tnow = t; if (!f->vec && !f->cross.mode && now_s() - f->mark > 5) return;
	const float *b = f->box; V2 v = rot(f->pose.th, Display::px(f->est, raw.at(t) - raw.at(t - W))) * (1 / W), s = V2{f->pose.x, f->pose.y} + rot(f->pose.th, {(b[0] + b[2]) * .5 + (b[2] - b[0]) * f->sx * .01, b[1] + (b[3] - b[1]) * f->sy * .01}); f->vel = f->vel + (v - f->vel) * (1 - std::exp(-dt * 6.28 * (3 + len(v - f->vel) * .012)));
	f->tip = s; if (f->vec != 2) { f->trail.clear(); return; }
	while (!f->trail.empty() && (f->trail.front().t < t - f->keep_s || f->trail.back().t > t)) f->trail.pop_front();
	bool first = f->trail.empty(); double gone = first ? 0 : len(s - f->trail.back().p), ago = first ? 0 : t - f->trail.back().t;   // jumps and lost moments leave a gap in the line
	if (first || (ago > .012 && gone > 2)) f->trail.push_back({t, s, (float)len(f->vel), first || gone > 220});
}
// Lines with soft edges, in work px. Uses the shared buffer of OBS (512 vertices): temporary buffers can crash the GPU driver,
// because OBS takes a new one at the address of a deleted one for the same buffer.
struct Pen {
	const float *M; float det, sc; int n = 0;
	explicit Pen(const float *m) : M(m), det(m[0] * m[4] - m[1] * m[3]) { sc = std::sqrt(std::abs(det)); gs_render_start(false); }
	~Pen() { gs_render_stop(GS_TRIS); }
	void v(V2 p, uint32_t rgb, float a) { double x = p.x - M[2], y = p.y - M[5]; gs_color((uint32_t)(std::clamp(a, 0.f, 1.f) * 255) << 24 | rgb); gs_vertex2f((float)((M[4] * x - M[1] * y) / det), (float)((M[0] * y - M[3] * x) / det)); if (++n >= 480) { gs_render_stop(GS_TRIS); gs_render_start(false); n = 0; } }
	void tri(V2 a, V2 b, V2 c, uint32_t rgb, float x, float y, float z) { v(a, rgb, x); v(b, rgb, y); v(c, rgb, z); }
	void line(V2 a, V2 b, double wa, double wb, uint32_t rgb, float x, float y)
	{
		V2 d = b - a; double l = len(d); if (l < 1e-6) return; V2 q{-d.y / l, d.x / l}; double e = 1.2 * sc;
		for (int s = -1; s <= 1; s += 2) { V2 a0 = a, b0 = b, a1 = a + q * (s * wa), b1 = b + q * (s * wb), a2 = a + q * (s * (wa + e)), b2 = b + q * (s * (wb + e)); tri(a0, b0, b1, rgb, x, y, y); tri(a0, b1, a1, rgb, x, y, x); tri(a1, b1, b2, rgb, x, y, 0); tri(a1, b2, a2, rgb, x, 0, 0); }
	}
	void dot(V2 c, double r, uint32_t rgb, float a) { double e = 1.2 * sc; for (int i = 0; i < 20; i++) { V2 p = rot(i * 18, {1, 0}), q = rot(i * 18 + 18, {1, 0}); tri(c, c + p * r, c + q * r, rgb, a, a, a); tri(c + p * r, c + q * r, c + q * (r + e), rgb, a, a, 0); tri(c + p * r, c + q * (r + e), c + p * (r + e), rgb, a, 0, 0); } }
};
// Piece t0..t1 of the line through c in direction u, cut off at the edge of the picture (OBS would draw it over the other sources).
static bool clip(const Filter *f, V2 c, V2 u, double t0, double t1, V2 &a, V2 &b)
{
	const float *M = f->M; double det = M[0] * M[4] - M[1] * M[3]; auto src = [&](double x, double y) { return V2{(M[4] * x - M[1] * y) / det, (M[0] * y - M[3] * x) / det}; }; V2 p = src(c.x - M[2], c.y - M[5]), d = src(u.x, u.y);
	const double o[2] = {p.x, p.y}, q[2] = {d.x, d.y}, m[2] = {(double)f->sw, (double)f->sh};
	for (int i = 0; i < 2; i++) { if (std::abs(q[i]) < 1e-9) { if (o[i] < 0 || o[i] > m[i]) return false; continue; } double x = -o[i] / q[i], y = (m[i] - o[i]) / q[i]; t0 = std::max(t0, std::min(x, y)); t1 = std::min(t1, std::max(x, y)); }
	if (t1 <= t0) return false; a = c + u * t0; b = c + u * t1; return true;
}
static void overlay(Filter *f)
{
	double sp = len(f->vel), k = f->vscale; V2 s = f->tip; const uint32_t dark = 0x201810; float op = f->op * (float)f->calm;
	if (op <= 0) return;
	gs_blend_state_push(); gs_enable_blending(true); gs_blend_function(GS_BLEND_SRCALPHA, GS_BLEND_INVSRCALPHA); bool srgb = gs_framebuffer_srgb_enabled(); gs_enable_framebuffer_srgb(false);
	auto tint = [](double v) { static const double c[3][3] = {{40, 210, 255}, {255, 214, 40}, {255, 60, 190}}; double x = std::clamp(v / 840, 0., 2.); int i = x < 1 ? 0 : 1; x -= i; uint32_t o = 0; for (int j = 0; j < 3; j++) o |= (uint32_t)(c[i][j] + (c[i + 1][j] - c[i][j]) * x) << 8 * j; return o; };   // slow cyan, yellow, fast magenta
	while (gs_effect_loop(f->fx, "Overlay")) {
		Pen pen(f->M);
		if (f->vec == 2) for (size_t i = 1; i < f->trail.size(); i++) { auto &a = f->trail[i - 1], &b = f->trail[i]; if (b.gap) continue; float x = (float)std::max(0., 1 - (f->tnow - a.t) / f->keep_s), y = (float)std::max(0., 1 - (f->tnow - b.t) / f->keep_s); pen.line(a.p, b.p, .5 + 4 * x, .5 + 4 * y, tint(b.v), op * x * .75f, op * y * .75f); }
		if (auto &c = f->cross; c.mode) {   // sizes are px of the camera picture
			const float *m = f->M; V2 u{m[0], m[3]}; u = c.mode == 2 ? rot(f->pose.th, {1, 0}) : u * (1 / len(u)); V2 q{-u.y, u.x}; double px = pen.sc, w = c.w * .5; const float o = op * c.a;
			auto arm = [&](V2 d, double from, double to, double g, uint32_t rgb) { V2 a, b; if (to <= from) return; if (g <= 0) { if (clip(f, s, d, from * px, to * px, a, b)) pen.line(a, b, w * px, w * px, rgb, o, o); return; }
				V2 n{-d.y, d.x}; double h = g * .5 * px;   // the outline goes round the line, not under it, so a see-through line keeps its colour
				for (int i = -1; i <= 1; i += 2) { if (clip(f, s + n * (i * (w * px + h)), d, (from - g) * px, (to + g) * px, a, b)) pen.line(a, b, h, h, rgb, o, o); V2 e = s + d * (i < 0 ? from * px - h : to * px + h); if (clip(f, e, n, -w * px, w * px, a, b)) pen.line(a, b, h, h, rgb, o, o); } };
			for (int z = c.edge > 0 ? 0 : 1; z < 2; z++) {
				double g = z ? 0 : c.edge; uint32_t rgb = z ? c.rgb : c.rim;
				if (c.w > 0) { if (c.gap > 0) { arm(u, c.gap, c.gap + c.x, g, rgb); arm(u * -1, c.gap, c.gap + c.x, g, rgb); } else if (c.x > 0) arm(u, -c.x, c.x, g, rgb); double from = c.gap > 0 ? c.gap : c.x > 0 ? w + (z ? 0 : g) : 0; arm(q, from, c.gap + c.y, g, rgb); arm(q * -1, from, c.gap + c.y, g, rgb); }
				if (c.dot > 0 && z) pen.dot(s, c.dot * .5 * px, rgb, o); else if (c.dot > 0) for (int i = 0; i < 24; i++) { double q0 = (c.dot * .5 + g * .5) * px; pen.line(s + rot(i * 15, {q0, 0}), s + rot(i * 15 + 15, {q0, 0}), g * .5 * px, g * .5 * px, rgb, o, o); }
			}
		}
		double l = k * 96 * std::log1p(sp / 270); float a = op * (float)std::clamp((sp - 48) / 100, 0., 1.) * (f->vec == 1 || f->vec == 2); const uint32_t core = tint(sp);
		if (a > 0) {
			V2 u = f->vel * (1 / sp), q{-u.y, u.x}; double hd = std::min(30., 10 + l * .25); V2 e = s + u * l, b = s + u * std::max(0., l - hd);
			for (int z = 0; z < 2; z++) { double g = z ? 0 : 3; uint32_t c = z ? core : dark; float o = z ? a : a * .75f; pen.line(s, b, 3 + g, 5 + g, c, o, o); pen.line(b - u * g, e + u * (g * 1.6), hd * .55 + g * 1.4, 0, c, o, o); }
		}
		if (f->vec || now_s() - f->mark < 5) { pen.dot(s, 10, dark, op * .75f); pen.dot(s, 6.5, 0xFFFFFF, op); }
	}
	gs_enable_framebuffer_srgb(srgb); gs_blend_state_pop();
}
static bool pass(gs_texrender_t *&r, uint32_t w, uint32_t h, gs_color_format fmt, const std::function<void()> &draw)
{
	if (!r) r = gs_texrender_create(fmt, GS_ZS_NONE); gs_texrender_reset(r); gs_blend_state_push(); gs_blend_function(GS_BLEND_ONE, GS_BLEND_ZERO); bool srgb = gs_framebuffer_srgb_enabled(); gs_enable_framebuffer_srgb(false);
	bool ok = gs_texrender_begin(r, w, h); if (ok) { vec4 z; vec4_zero(&z); gs_clear(GS_CLEAR_COLOR, &z, 0, 0); gs_ortho(0, (float)w, 0, (float)h, -100, 100); draw(); gs_texrender_end(r); }
	gs_enable_framebuffer_srgb(srgb); gs_blend_state_pop(); return ok;
}
// Pose at the moment the picture on screen was taken. Runs while drawing: OBS swaps in a new picture only after the ticks.
static void place_mouse(Filter *f)
{
	auto *h = f->head();
	bool have = read_estimate(h, f->est, memcpy) && f->est.n; if (have) { f->M[2] = f->M0[0] - f->est.shift[0]; f->M[5] = f->M0[1] - f->est.shift[1]; } double t = f->img_t - f->est.lag, age = t - f->est.last_good; f->shown = have && age < .75 && t >= f->est.s[0].t; f->drawn++; f->blank += !f->shown;
	f->op = f->shown ? f->est.opacity * (float)std::clamp((.45 - age) / .12, 0., 1.) : 0; f->sure += ((f->shown && t - f->est.last_exact < .03 ? 1. : 0.) - f->sure) * .3;
	{ const double o = f->shown ? Glide::unsure(f->est, t) : 0, w = 1 - .75 * std::clamp((o - 2.5) / 5.5, 0., 1.); f->calm += (w - f->calm) * (w < f->calm ? .35 : .15); }      // cross-hair and vector: fainter while the place is a guess
	if (f->shown) { RawView raw(h); const bool hand = f->vr_on && f->vr.ready; f->glide.have &= hand; f->pose = Display::anchor(f->est, hand ? f->glide.at(f->est, raw, t) : Display::at(f->est, raw, t));
		 f->smear = rot(f->pose.th, Display::px(f->est, raw.at(t + .005) - raw.at(t - .005))) * .9; if (const double fly = Glide::flying(f->est, t); fly > 0) { const Pose a = Display::at(f->est, raw, t - 1 / 60.), b = Display::at(f->est, raw, t + 1 / 60.); V2 s = V2{b.x - a.x, b.y - a.y} * (.54 / 2); const double l = len(s); if (l > 40) s = s * (40 / l); f->smear = f->smear + (s - f->smear) * fly; } if (f->est.open > 0) { V2 s = f->smear * std::clamp(f->est.open * 120., .3, 4.); const double l = len(s), top = std::max(90., len(f->smear)); f->smear = l > top ? s * (top / l) : s; }      // in the air there are no counts, but the camera sees it move
		 motion(f, raw, t); const float *b = f->box; V2 m = V2{f->pose.x, f->pose.y} + rot(f->pose.th, {0, (b[1] + b[3]) * .5}); if (m.x < 0 || m.y < 0 || m.x > f->W || m.y > f->H) f->op = 0; } else { f->glide.have = false; f->trail.clear(); f->vel = {}; f->smear = {}; }
}
// The arm for the picture on screen: same pose and time as the mouse, once per frame of OBS.
static void draw_arm(Filter *f, uint32_t w, uint32_t h)
{
	const float *b = f->box; double len_ = b[3] - b[1], wid = b[2] - b[0]; if (len_ < 20 || wid < 10) return; const float *M = f->M; ArmView v{}; for (int i = 0; i < 6; i++) v.M[i] = M[i]; v.w = w; v.h = h; v.mpp = .125 / len_; v.cx = M[0] * w * .5 + M[1] * h * .5 + M[2]; v.cy = M[3] * w * .5 + M[4] * h * .5 + M[5]; double half = h * .5 * std::sqrt(std::abs(M[0] * M[4] - M[1] * M[3])) * v.mpp; v.lift = 3.66 * half;
	if (f->vr_set) { f->vr_set = false; f->vr.setup(f->grip, wid * .5 * v.mpp, len_ * .5 * v.mpp, half); const double *e = f->vr.rig.err; LOG(LOG_INFO, "3D arm: fingertips off by %.0f %.0f %.0f %.0f %.0f mm", e[0], e[1], e[2], e[3], e[4]); }
	double t = f->img_t - f->est.lag, dt = std::clamp(t - f->vr_t, 0., 1.); f->vr_t = t; V2 m = V2{f->pose.x, f->pose.y} + rot(f->pose.th, {(b[0] + b[2]) * .5, (b[1] + b[3]) * .5}); auto *hd = f->head(); uint32_t held = 0;
	if (f->vr_click) for (uint64_t n = hd->click_n.load(std::memory_order_acquire), i = n > 60 ? n - 60 : 0; i < n; i++) if (auto &c = hd->click[i % 64]; c.t <= t + .012) held = c.down;
	for (int i = 0; i < 2; i++) { double &p = f->vr.rig.press[i], to = held >> i & 1; p += (to - p) * (1 - std::exp(-dt / (to > p ? .012 : .035))); }
	{ double l = std::clamp((f->glide.lift - .35) / .5, 0., 1.), to = l * l * (3 - 2 * l); f->air += (to - f->air) * (1 - std::exp(-dt / (to > f->air ? .05 : .11))); if (f->air < .004) f->air = 0; }
	f->vr_ok = f->vr.render(v, (m.x - v.cx) * v.mpp, (m.y - v.cy) * v.mpp, f->pose.th, dt, f->vr_light, .008 * f->air);
}
static void f_tick(void *d, float)
{
	auto *f = (Filter *)d; if (!f->mem) return; auto *h = f->head(); double now = now_s(); h->filter_beat = os_gettime_ns(); f->frame_no++;
	if (f->restart) { f->restart = false; stop_tracker(f); start_tracker(f); }
	if (now - f->launched > 5 && (!f->proc || WaitForSingleObject(f->proc, 0) == WAIT_OBJECT_0)) { DWORD c = 0; if (f->proc) { GetExitCodeProcess(f->proc, &c); CloseHandle(f->proc); f->proc = nullptr; } LOG(LOG_WARNING, "tracker exited (%lu), restarting: %s", c, h->status); start_tracker(f); }
	if (h->profile_gen != f->gen) { f->gen = h->profile_gen; load_profile(f); f->sure = 0; }
	uint32_t ph = h->phase, pl = h->placed; if ((ph != f->ph || pl != f->placed) && now - f->refreshed > .3) { f->ph = ph; f->placed = pl; f->refreshed = now; obs_source_update_properties(f->ctx); }
	if (f->lang != f->lang_seen) { f->lang_seen = f->lang; f->old_words = h->status; }
	if (!f->old_words.empty() && now - f->refreshed > .3 && f->old_words != h->status) { f->old_words.clear(); f->refreshed = now; obs_source_update_properties(f->ctx); }
	if (now - f->logged > 60) { if (f->logged) LOG(LOG_INFO, "drawn %llu, without mouse %llu, %s", f->drawn, f->blank, h->status); f->logged = now; f->drawn = f->blank = 0; }
}
static void f_render(void *d, gs_effect_t *)
{
	auto *f = (Filter *)d; obs_source_t *tgt = obs_filter_get_target(f->ctx); uint32_t w = obs_source_get_base_width(tgt), h = obs_source_get_base_height(tgt); if (!f->error.empty() || !f->mem || !w || !h) return;
	auto *hd = f->head(); uint32_t ph = hd->phase; bool setup = ph == P_EMPTY || ph == P_PLACE || ph == P_BUILD || (!f->loaded && !f->bad); if (!setup && (!f->loaded || w != f->sw || h != f->sh)) return;
	auto P = [f](const char *n) { return gs_effect_get_param_by_name(f->fx, n); }; auto v2 = [&](const char *n, double a, double b) { vec2 v; vec2_set(&v, (float)a, (float)b); gs_effect_set_vec2(P(n), &v); }; auto v3 = [&](const char *n, float a, float b, float c) { vec3 v; vec3_set(&v, a, b, c); gs_effect_set_vec3(P(n), &v); }; auto v4 = [&](const char *n, float a, float b, float c, float e) { vec4 v; vec4_set(&v, a, b, c, e); gs_effect_set_vec4(P(n), &v); };
	auto common = [&] { const float *q = hd->quad; v2("src_size", w, h); v4("q01", q[0], q[1], q[2], q[3]); v4("q23", q[4], q[5], q[6], q[7]); gs_effect_set_float(P("quad_on"), hd->quad_on ? 1.f : 0.f); };
	if (setup) {
		if (!obs_source_process_filter_begin(f->ctx, GS_RGBA, OBS_NO_DIRECT_RENDERING)) return;
		common(); bool fl = hd->flash != 0, busy = ph == P_EMPTY || ph == P_PLACE || ph == P_BUILD; v4("setup", fl ? .2f : 1.f, fl ? .9f : busy ? .75f : .4f, fl ? .35f : .1f, (float)hd->placed); obs_source_process_filter_tech_end(f->ctx, f->fx, w, h, "Setup"); return;
	}
	if (f->frame_no != f->placed_no) { f->placed_no = f->frame_no; place_mouse(f); }
	const bool vr = f->vr_on && f->vr.ready; if (vr && f->vr_no != f->frame_no) { f->vr_no = f->frame_no; f->vr_ok = false; if (f->op > 0) draw_arm(f, w, h); }
	const Estimate &e = f->est; const Pose p = f->pose; bool lit = e.gain[1] > 0;
	int n = (int)f->ex.size(), ix[MAXEX]; for (int i = 0; i < n; i++) ix[i] = i; std::sort(ix, ix + n, [&](int a, int b) { return e.wt[a] > e.wt[b]; }); float mx = std::max(e.wt[ix[0]], 1e-6f), cut = std::max(.03f, (n > 3 ? e.wt[ix[3]] : 0.f) / mx * .98f), wt[3] = {}, sum = 0;
	for (int i = 0; i < 3 && i < n; i++) sum += wt[i] = std::max(e.wt[ix[i]] / mx - cut, 0.f); if (sum <= 0) sum = 1;
	auto turn = [&](const Pose &q, const char *a, const char *b) { float c[4], s[4]; for (int i = 0; i < 4; i++) { int k = ix[std::min(i, n - 1)]; double g = (i == 3 ? q.th - f->fa[2] : q.th - f->ex[k].th + e.bias[k][2]) * D2R; c[i] = (float)cos(g); s[i] = (float)sin(g); } v4(a, c[0], s[0], c[1], s[1]); v4(b, c[2], s[2], c[3], s[3]); };
	// OBS forgets effect parameters after every technique, so each pass sets them again
	auto scene = [&] {
		common(); v3("mx", f->M[0], f->M[1], f->M[2]); v3("my", f->M[3], f->M[4], f->M[5]); v2("plate_size", f->W, f->H); v3("gain", lit ? e.gain[2] : 1, lit ? e.gain[1] : 1, lit ? e.gain[0] : 1); { const float *t = e.tone; const bool k = t[0] > 0; v3("tone_a", k ? t[2] : 1, k ? t[1] : 1, k ? t[0] : 1); v3("tone_b", k ? t[5] : 0, k ? t[4] : 0, k ? t[3] : 0); } gs_effect_set_texture(P("plate"), f->plate); gs_effect_set_texture(P("fall"), f->fall);
		static const char *en[] = {"ex0", "ex1", "ex2"}, *sn[] = {"sh0", "sh1", "sh2"}, *on[] = {"org0", "org1", "org2"};
		for (int i = 0; i < 3; i++) { int k = ix[std::min(i, n - 1)]; const Tex &t = f->ex[k]; const bool so = f->solid.ready(); const float none[3] = {}, *b = so ? none : e.bias[k]; V2 a = rot(t.th - b[2], {b[0], b[1]}); gs_effect_set_texture(P(en[i]), t.img); gs_effect_set_texture(P(sn[i]), t.sh); v4(on[i], t.ax - (float)a.x, t.ay - (float)a.y, (float)t.w, (float)t.h); }
		{      // where a point of the mouse is in the picture now, and where it was in each photo
			static const char *jn[] = {"in0", "in1", "in2"}; const Solid &S = f->solid; const bool so = S.ready(); double J[4], k[2] = {}; float ks[6] = {}; auto flat = [](double th, double *J) { J[0] = J[3] = cos(th * D2R); J[2] = sin(th * D2R); J[1] = -J[2]; };
			if (so) { auto l = S.look({p.x, p.y}, p.th); std::copy(l.J, l.J + 4, J); k[0] = l.k.x; k[1] = l.k.y; } else flat(p.th, J);
			const double D = J[0] * J[3] - J[1] * J[2]; v4("back", (float)(J[3] / D), (float)(-J[1] / D), (float)(-J[2] / D), (float)(J[0] / D)); v2("rise", (float)k[0], (float)k[1]);
			for (int i = 0; i < 3; i++) { int x = ix[std::min(i, n - 1)]; const Tex &t = f->ex[x]; if (so) { auto l = S.look({t.px, t.py}, t.th); std::copy(l.J, l.J + 4, J); ks[2 * i] = (float)l.k.x; ks[2 * i + 1] = (float)l.k.y; } else flat(t.th - e.bias[x][2], J); v4(jn[i], (float)J[0], (float)J[1], (float)J[2], (float)J[3]); }
			v4("rise01", ks[0], ks[1], ks[2], ks[3]); v2("rise2", ks[4], ks[5]); v3("bulge", so ? (float)S.h[1] : 0, so ? (float)S.h[2] : 0, so ? (float)S.za : 0); v3("bulge2", so ? (float)S.h[3] : 0, so ? (float)S.h[4] : 0, so ? (float)S.h[5] : 0);
		}
		v4("orgf", f->fa[0], f->fa[1], (float)f->fw, (float)f->fh); v3("wt", wt[0] / sum, wt[1] / sum, wt[2] / sum); gs_effect_set_float(P("opacity"), f->op); v2("mpos", p.x, p.y); v2("smear", f->smear.x, f->smear.y); { double a = vr && f->vr_ok ? f->air : 0, k = .008 * (f->box[3] - f->box[1]) / .125 * a; v3("aloft", (float)(.583 * k), (float)(.20 * k), (float)a); } turn(p, "cs01", "cs2f");
		const float *b = f->box; V2 m = V2{p.x, p.y} + rot(p.th, {(b[0] + b[2]) * .5, (b[1] + b[3]) * .5}); v2("mid", m.x, m.y);
		bool swap = f->skin != nullptr; float hh = (b[3] - b[1]) * f->skin_size, ww = swap ? hh * gs_texture_get_width(f->skin) / std::max(1u, gs_texture_get_height(f->skin)) : hh; gs_effect_set_texture(P("skin"), swap ? f->skin : f->plate); v3("skin_cs", (float)cos(p.th * D2R), (float)sin(p.th * D2R), swap ? 1.f : 0.f); v4("skin_org", ww * .5f - (b[0] + b[2]) * .5f, hh * .5f - (b[1] + b[3]) * .5f, ww, hh); gs_effect_set_texture(P("place"), f->place); v3("hand", vr ? 0 : f->hand, vr ? 0 : f->arm, (float)f->sure);
	};
	{ float one[LX * LY * 4]; const float *d = e.light; if (e.light[3] != 1) { for (float &v : one) v = 1; d = one; } if (!f->place) f->place = gs_texture_create(LX, LY, GS_RGBA32F, 1, nullptr, GS_DYNAMIC); if (f->place) gs_texture_set_image(f->place, (const uint8_t *)d, LX * 16, false); }
	uint32_t hw = std::max(1u, w / 2), hh = std::max(1u, h / 2); double grow = f->shown ? 1.12 + (1 - f->sure) * .5 : 50;   // unsure: look for the mouse in a wider area, or everywhere
	bool ok = pass(f->live, w, h, GS_RGBA, [&] { obs_source_video_render(tgt); })
		&& pass(f->m1, hw, hh, GS_RGBA, [&] { scene(); const float *b = f->box; v3("shell", f->shell[0], f->shell[1], f->shell[2]); v4("zone", (float)cos(p.th * D2R), (float)sin(p.th * D2R), (float)((b[2] - b[0]) * .5 * grow * 1.12), (float)((b[3] - b[1]) * .5 * grow * 1.06)); gs_effect_set_texture(P("image"), gs_texrender_get_texture(f->live)); while (gs_effect_loop(f->fx, "Matte")) gs_draw_sprite(nullptr, 0, hw, hh); })
		&& pass(f->m2, hw, hh, GS_RGBA, [&] { v2("texel", 1. / hw, 1. / hh); gs_effect_set_texture(P("matte"), gs_texrender_get_texture(f->m1)); while (gs_effect_loop(f->fx, "Soft")) gs_draw_sprite(nullptr, 0, hw, hh); });
	if (!ok || !obs_source_process_filter_begin(f->ctx, GS_RGBA, OBS_NO_DIRECT_RENDERING)) return;
	scene(); gs_effect_set_texture(P("matte"), gs_texrender_get_texture(f->m2));
	obs_source_process_filter_tech_end(f->ctx, f->fx, w, h, "Draw");
	if (vr && f->vr_ok) {
		gs_blend_state_push(); gs_enable_blending(true); gs_blend_function(GS_BLEND_ONE, GS_BLEND_INVSRCALPHA); bool srgb = gs_framebuffer_srgb_enabled(); gs_enable_framebuffer_srgb(false); scene(); const float *M = f->M; double D = M[0] * M[4] - M[1] * M[3]; V2 s = f->smear; v4("arm_v", (float)((M[4] * s.x - M[1] * s.y) / D / w), (float)((M[0] * s.y - M[3] * s.x) / D / h), f->op, .45f * (float)(1 - .3 * f->air));
		gs_effect_set_texture(P("arm_pic"), gs_texrender_get_texture(f->vr.pic)); gs_effect_set_texture(P("arm_ground"), gs_texrender_get_texture(f->vr.ground)); while (gs_effect_loop(f->fx, "Arm")) gs_draw_sprite(nullptr, 0, w, h); gs_enable_framebuffer_srgb(srgb); gs_blend_state_pop();
	}
	if ((f->vec || f->cross.mode || now_s() - f->mark < 5) && f->shown) overlay(f);
}
static bool command(void *d, uint32_t c) { auto *f = (Filter *)d; if (f->mem) { f->head()->cmd = c; f->head()->cmd_seq++; } return false; }
static bool b1(obs_properties_t *, obs_property_t *, void *d) { auto *f = (Filter *)d; if (f->proc) AllowSetForegroundWindow(GetProcessId(f->proc)); return command(d, CMD_EMPTY); }      // opens the setup window, or brings it to the front
static bool b5(obs_properties_t *, obs_property_t *, void *d) { ((Filter *)d)->restart = true; return false; }
static obs_properties_t *f_props(void *d)
{
	auto *f = (Filter *)d; spoken = language(f ? f->lang : 0); auto *p = obs_properties_create(); std::string s = !f ? "" : !f->error.empty() ? f->error : f->mem ? std::string(f->head()->status) : ""; obs_properties_add_text(p, "status_info", (std::string(TR("Status")) + ": " + (s.empty() ? TR("Starting") : s)).c_str(), OBS_TEXT_INFO);
	auto *lg = obs_properties_add_list(p, "lang", "Language / 言語", OBS_COMBO_TYPE_LIST, OBS_COMBO_FORMAT_INT); obs_property_list_add_int(lg, TR("LangAuto"), 0); obs_property_list_add_int(lg, "日本語", 1); obs_property_list_add_int(lg, "English", 2);
	auto *l = obs_properties_add_list(p, "delay", TR("Delay"), OBS_COMBO_TYPE_LIST, OBS_COMBO_FORMAT_INT); obs_property_list_add_int(l, TR("D0"), 0); obs_property_list_add_int(l, TR("D17"), 17); obs_property_list_add_int(l, TR("D33"), 33); obs_property_list_add_int(l, TR("D66"), 66); obs_property_set_long_description(l, TR("DelayHelp")); obs_properties_add_text(p, "delay_info", TR("DelayHelp"), OBS_TEXT_INFO);
	auto *k = obs_properties_create(); obs_property_int_set_suffix(obs_properties_add_int_slider(k, "hand", TR("Hand"), 0, 100, 5), " %"); obs_property_int_set_suffix(obs_properties_add_int_slider(k, "arm", TR("Arm"), 0, 100, 5), " %"); obs_properties_add_text(k, "hand_info", TR("HandHelp"), OBS_TEXT_INFO); obs_properties_add_group(p, "handg", TR("HandGroup"), OBS_GROUP_NORMAL, k);
	auto *y = obs_properties_create(); auto *o = obs_properties_add_list(y, "vec", TR("Vec"), OBS_COMBO_TYPE_LIST, OBS_COMBO_FORMAT_INT); { const char *t[] = {"V0", "V1", "V2", "V3"}; for (int i = 0; i < 4; i++) obs_property_list_add_int(o, TR(t[i]), i); } obs_property_int_set_suffix(obs_properties_add_int_slider(y, "vscale", TR("VScale"), 25, 300, 5), " %");
	auto *tl = obs_properties_add_list(y, "trail_ms", TR("Trail"), OBS_COMBO_TYPE_LIST, OBS_COMBO_FORMAT_INT); obs_property_list_add_int(tl, TR("T350"), 350); obs_property_list_add_int(tl, TR("T1000"), 1000); obs_property_list_add_int(tl, TR("T2000"), 2000); obs_property_list_add_int(tl, TR("T5000"), 5000);
	obs_property_int_set_suffix(obs_properties_add_int_slider(y, "sy", TR("SensorY"), 0, 100, 1), " %"); obs_property_int_set_suffix(obs_properties_add_int_slider(y, "sx", TR("SensorX"), -50, 50, 1), " %"); obs_properties_add_text(y, "sensor_info", TR("SensorHelp"), OBS_TEXT_INFO); obs_properties_add_group(p, "vecg", TR("VecGroup"), OBS_GROUP_NORMAL, y);
	auto *cg = obs_properties_create(); auto *cl = obs_properties_add_list(cg, "cross", TR("Vec"), OBS_COMBO_TYPE_LIST, OBS_COMBO_FORMAT_INT); { const char *t[] = {"C0", "C1", "C2"}; for (int i = 0; i < 3; i++) obs_property_list_add_int(cl, TR(t[i]), i); }
	obs_properties_add_color(cg, "cross_rgb", TR("CrossRgb")); { const struct { const char *k, *t, *u; int hi; } c[] = {{"cross_a", "CrossA", " %", 100}, {"cross_x", "CrossX", " px", 2000}, {"cross_y", "CrossY", " px", 2000}, {"cross_w", "CrossW", " px", 40}, {"cross_gap", "CrossGap", " px", 300}, {"cross_dot", "CrossDot", " px", 60}, {"cross_edge", "CrossEdge", " px", 20}}; for (auto &x : c) obs_property_int_set_suffix(obs_properties_add_int_slider(cg, x.k, TR(x.t), 0, x.hi, 1), x.u); }
	obs_properties_add_color(cg, "cross_rim", TR("CrossRim")); obs_properties_add_text(cg, "cross_info", TR("CrossHelp"), OBS_TEXT_INFO); obs_properties_add_group(p, "crossg", TR("Cross"), OBS_GROUP_NORMAL, cg);
	auto *sk = obs_properties_create(); obs_properties_add_bool(sk, "skin_on", TR("SkinOn")); obs_properties_add_path(sk, "skin", TR("Skin"), OBS_PATH_FILE, "PNG (*.png)", nullptr); obs_property_int_set_suffix(obs_properties_add_int_slider(sk, "skin_size", TR("SkinSize"), 30, 300, 5), " %"); obs_properties_add_text(sk, "skin_info", TR("SkinHelp"), OBS_TEXT_INFO); obs_properties_add_group(p, "sking", TR("SkinGroup"), OBS_GROUP_NORMAL, sk);
	auto *vg = obs_properties_create(); obs_properties_add_bool(vg, "vrm_on", TR("SkinOn")); obs_properties_add_path(vg, "vrm", TR("Vrm"), OBS_PATH_FILE, "VRM (*.vrm)", nullptr); if (f && f->vr_on) { auto &m = f->vr.model; obs_properties_add_text(vg, "vrm_state", (!f->vr.error.empty() ? std::string(TR("VrmBad")) + ": " + f->vr.error : m.title + (m.author.empty() ? "" : " / " + m.author)).c_str(), OBS_TEXT_INFO); }
	auto *gl = obs_properties_add_list(vg, "vrm_grip", TR("VrmGrip"), OBS_COMBO_TYPE_LIST, OBS_COMBO_FORMAT_INT); { const char *t[] = {"G0", "G1", "G2"}; for (int i = 0; i < 3; i++) obs_property_list_add_int(gl, TR(t[i]), i); }
	{ const struct { const char *k, *t, *u; int lo, hi; } c[] = {{"vrm_size", "VrmSize", " %", 50, 200}, {"vrm_y", "VrmY", " mm", -80, 80}, {"vrm_x", "VrmX", " mm", -60, 60}, {"vrm_z", "VrmZ", " mm", -40, 60}, {"vrm_turn", "VrmTurn", " °", -60, 60}, {"vrm_tilt", "VrmTilt", " °", -40, 40}, {"vrm_elbow", "VrmElbow", " cm", -80, 80}, {"vrm_light", "VrmLight", " %", 20, 200}}; for (auto &x : c) obs_property_int_set_suffix(obs_properties_add_int_slider(vg, x.k, TR(x.t), x.lo, x.hi, 1), x.u); }
	obs_properties_add_bool(vg, "vrm_click", TR("VrmClick")); obs_properties_add_text(vg, "vrm_info", TR("VrmHelp"), OBS_TEXT_INFO); obs_properties_add_group(p, "vrmg", TR("VrmGroup"), OBS_GROUP_NORMAL, vg);
	auto *q = obs_properties_create(); obs_properties_add_bool(q, "quad_on", TR("QuadOn")); for (int i = 0; i < 8; i++) { char k[8], n[64]; snprintf(k, sizeof k, "q%d", i); snprintf(n, sizeof n, "%s %d %s", TR("Corner"), i / 2 + 1, i % 2 ? "Y" : "X"); obs_properties_add_int_slider(q, k, n, 0, i % 2 ? 2160 : 3840, 1); }
	auto *g = obs_properties_create(); obs_properties_add_text(g, "setup_info", TR("SetupHelp"), OBS_TEXT_INFO); auto *w = obs_properties_add_list(g, "forward", TR("Forward"), OBS_COMBO_TYPE_LIST, OBS_COMBO_FORMAT_INT); { const char *n[] = {"FAuto", "FUp", "FRight", "FDown", "FLeft"}; for (int i = 0; i < 5; i++) obs_property_list_add_int(w, TR(n[i]), i); } obs_properties_add_button(g, "b1", TR("S1"), b1); obs_properties_add_text(g, "profile", TR("Profile"), OBS_TEXT_DEFAULT);
	obs_properties_add_group(p, "setup", TR("Setup"), OBS_GROUP_NORMAL, g); obs_properties_add_group(p, "quad", TR("Quad"), OBS_GROUP_NORMAL, q); obs_properties_add_button(p, "restart", TR("Restart"), b5); spoken = 0; return p;
}
void obs_module_unload(void) { for (auto &b : book) { if (b) text_lookup_destroy(b); b = nullptr; } }
bool obs_module_load(void)
{
	book[1] = obs_module_load_locale(obs_current_module(), "en-US", "ja-JP"); book[2] = obs_module_load_locale(obs_current_module(), "en-US", "en-US");
	static obs_source_info i{}; i.id = "handcam_eraser_filter"; i.type = OBS_SOURCE_TYPE_FILTER; i.output_flags = OBS_SOURCE_ASYNC_VIDEO; i.get_name = f_name; i.create = f_create; i.destroy = f_destroy; i.update = f_update; i.get_defaults = f_defaults; i.get_properties = f_props; i.video_tick = f_tick; i.video_render = f_render; i.filter_video = f_video; i.filter_remove = f_remove; obs_register_source(&i); LOG(LOG_INFO, "loaded (" HANDCAM_VERSION ")"); return true;
}
