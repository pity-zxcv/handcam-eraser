// SPDX-License-Identifier: GPL-3.0-or-later
// Tracker process started by the OBS filter. Saves only the registered profile and calibration numbers;
// never saves camera video or mouse history.
#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>
#include <timeapi.h>
#include "enroll.h"
#include "estimate.h"
#include "shape.h"
#include <cstdarg>
#include <fstream>
#include <sstream>
#include <thread>
using namespace hc;
static Head *H; static uint8_t *mem; static LARGE_INTEGER fq;
static double now_s() { LARGE_INTEGER q; QueryPerformanceCounter(&q); return (double)(q.QuadPart / fq.QuadPart) + (double)(q.QuadPart % fq.QuadPart) / fq.QuadPart; }
static void status(uint32_t phase, const char *f, ...) { char b[sizeof H->status]; va_list a; va_start(a, f); vsnprintf(b, sizeof b, f, a); va_end(a); memcpy(H->status, b, sizeof b); H->phase = phase; }

static LRESULT CALLBACK raw_proc(HWND h, UINT m, WPARAM w, LPARAM l)
{
	static double cx, cy;
	if (m == WM_INPUT) {
		double t = now_s(); RAWINPUT r; UINT sz = sizeof r;
		if (GetRawInputData((HRAWINPUT)l, RID_INPUT, &r, &sz, sizeof(RAWINPUTHEADER)) != (UINT)-1 && r.header.dwType == RIM_TYPEMOUSE && r.header.hDevice && !(r.data.mouse.usFlags & MOUSE_MOVE_ABSOLUTE) && (r.data.mouse.lLastX || r.data.mouse.lLastY)) {
			cx += r.data.mouse.lLastX; cy += r.data.mouse.lLastY; uint64_t n = H->raw_n; H->raw[n % NRAW] = {t, cx, cy}; H->raw_n.store(n + 1, std::memory_order_release);
		}
	}
	return DefWindowProcW(h, m, w, l);
}
static DWORD WINAPI raw_thread(void *)
{
	WNDCLASSW c{}; c.lpfnWndProc = raw_proc; c.hInstance = GetModuleHandleW(nullptr); c.lpszClassName = L"HandcamEraserRaw"; RegisterClassW(&c);
	HWND h = CreateWindowExW(0, c.lpszClassName, L"", 0, 0, 0, 0, 0, HWND_MESSAGE, nullptr, c.hInstance, nullptr); RAWINPUTDEVICE d{1, 2, RIDEV_INPUTSINK, h};   // mouse only, never keyboard
	if (!h || !RegisterRawInputDevices(&d, 1, sizeof d)) return 1; SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_HIGHEST); MSG m; while (GetMessageW(&m, nullptr, 0, 0) > 0) DispatchMessageW(&m); return 0;
}
static std::shared_ptr<Frame> read_frame(uint64_t n)
{
	const uint8_t *b = mem + HEAD_SIZE + (n % SLOTS) * SLOT_SIZE; const Slot *s = (const Slot *)b; if (s->seq.load(std::memory_order_acquire) != n + 1) return nullptr;
	auto f = std::make_shared<Frame>(); f->w = s->w; f->h = s->h; f->fmt = s->format; f->t = s->t; f->ts = s->ts; memcpy(f->m, s->matrix, sizeof f->m); for (int i = 0; i < 3; i++) { f->lo[i] = s->rmin[i]; f->hi[i] = s->rmax[0] > 0 ? s->rmax[i] : 1.f; }   // OBS leaves zeros for full range
	for (int i = 0; i < 3; i++) if (s->off[i]) {
		int rows = i && (f->fmt == 1 || f->fmt == 2) ? f->h / 2 : f->h, st = s->stride[i], type = f->fmt >= 6 && f->fmt <= 8 ? CV_8UC4 : (f->fmt >= 3 && f->fmt <= 5) || (i && f->fmt == 2) ? CV_8UC2 : CV_8U; int cols = st / (int)CV_ELEM_SIZE(type);
		if (s->off[i] + (size_t)st * rows > SLOT_SIZE) return nullptr; f->P[i] = cv::Mat(rows, cols, type, (void *)(b + s->off[i]), st).clone();
	}
	std::atomic_thread_fence(std::memory_order_acquire); return s->seq.load(std::memory_order_relaxed) == n + 1 && !f->P[0].empty() ? f : nullptr;
}
static std::filesystem::path state_path(const std::string &p) { auto q = std::filesystem::u8path(p); q.replace_extension(L".calib"); return q; }
static void save_state(const std::string &p, const Calib &C, const Fusion &F)
{
	std::ofstream o(state_path(p)); o.precision(12); o << "hc2 " << C.fits << ' ' << C.lag; for (double v : C.A) o << ' ' << v; o << ' ' << C.w[0] << ' ' << C.w[1] << ' ' << C.b[0] << ' ' << C.b[1]; for (int k = 0; k < (int)MAXEX; k++) o << ' ' << std::min(F.cnt[k], 3000.) << ' ' << F.bias[k][0] << ' ' << F.bias[k][1] << ' ' << F.bias[k][2]; o << " end\n";
}
static void load_state(const std::string &p, Calib &C, Fusion &F)
{
	std::ifstream i(state_path(p)); std::string s; Calib c = C; Fusion f; if (!(i >> s) || s != "hc2") return; i >> c.fits >> c.lag; for (double &v : c.A) i >> v; i >> c.w[0] >> c.w[1] >> c.b[0] >> c.b[1]; for (int k = 0; k < (int)MAXEX; k++) i >> f.cnt[k] >> f.bias[k][0] >> f.bias[k][1] >> f.bias[k][2];
	if (i >> s && s == "end") { c.sure = 1; C = c; memcpy(F.bias, f.bias, sizeof f.bias); memcpy(F.cnt, f.cnt, sizeof f.cnt); }
}

static int run(int argc, char **argv)
{
	std::string shm, csv, log, ref; double csv_t0 = 0; for (int i = 1; i + 1 < argc; i += 2) { std::string a = argv[i]; if (a == "--shm") shm = argv[i + 1]; else if (a == "--raw-csv") csv = argv[i + 1]; else if (a == "--raw-t0") csv_t0 = atof(argv[i + 1]); else if (a == "--log") log = argv[i + 1]; else if (a == "--raw-ref") ref = argv[i + 1]; }
	HANDLE map = OpenFileMappingA(FILE_MAP_ALL_ACCESS, FALSE, shm.c_str()); mem = map ? (uint8_t *)MapViewOfFile(map, FILE_MAP_ALL_ACCESS, 0, 0, TOTAL) : nullptr; if (!mem) return 2; H = (Head *)mem; if (H->magic != MAGIC || H->version != VERSION || H->slots != SLOTS || H->slot_size != SLOT_SIZE) return 3;
	timeBeginPeriod(1); cv::setNumThreads(1); const std::string path = H->profile; std::vector<RawEv> rec; size_t rp = 0; double rbase = 0, rkey = 0;
	if (csv.empty()) CreateThread(nullptr, 0, raw_thread, nullptr, 0, nullptr);
	else { std::ifstream f(csv); std::string l; std::getline(f, l); double cx = 0, cy = 0; while (std::getline(f, l)) { double t, dev, fl, dx, dy; if (sscanf_s(l.c_str(), "%lf,%lf,%lf,%lf,%lf", &t, &dev, &fl, &dx, &dy) == 5 && dev) { cx += dx; cy += dy; rec.push_back({t - csv_t0, cx, cy}); } } while (rp < rec.size() && rec[rp].t < -5) rp++; }
	Profile prof; Matcher M; Shape S; cv::Vec3f gain(1, 1, 1); struct Lamp { std::mutex m; cv::Vec3f v{1, 1, 1}; cv::Vec3f load() { std::lock_guard<std::mutex> l(m); return v; } void store(cv::Vec3f x) { std::lock_guard<std::mutex> l(m); v = x; } } lamp; Calib C; Fusion F; std::unique_ptr<Follower> T; Enroller E;
	bool have_gain = false; auto open = [&] { have_gain = false; T.reset(); prof = Profile(); if (!prof.load(path)) { status(P_NOPROFILE, "未登録: 「登録を始める」を押してください / Not registered yet: press Start setup"); return; } M.init(prof); C = Calib(); C.w[0] = prof.w0[0]; C.w[1] = prof.w0[1]; F = Fusion(); load_state(path, C, F); T = std::make_unique<Follower>(M, C.A, C.w); S.init(prof, M); T->outline = [&](const Frame &f, V2 p, double th, int rad, int span) { return S.fit(M, f, gain, p, th, rad, span, 4, .003); }; T->contrast = [&](V2 p, double th) { return S.contrast(p, th); }; T->anywhere = [&](const Frame &f) { return S.quick(M, f, gain, [&](V2 p, double a) { return T->banned(p) ? 1e4 : std::abs(a - T->usual(p, a)); }); }; status(P_RUN, "動作中: 映像を待っています / Running: waiting for video"); };
	open(); uint64_t n = H->frame_seq; cv::Mat prev; double pt = 0, saved = now_s(); bool dup = false; std::vector<double> wt; double op = 0; int gone = 0; std::deque<float> ms; uint64_t seen = 0, skip = 0, cnt[5] = {}; std::string cam; FILE *lf = log.empty() ? nullptr : fopen(log.c_str(), "wb");
	auto publish = [&](bool ok) {
		Estimate e{}; auto s = F.smooth(); if (ok && C.sure) F.learn(s, C); size_t k = std::min<size_t>(NHIST, F.h.size()); e.n = (uint32_t)k; for (size_t i = 0; i < k; i++) { size_t j = F.h.size() - k + i; e.s[i] = {F.h[j].t, s[j][0], s[j][1], s[j][2], F.h[j].c.x, F.h[j].c.y}; }
		e.last_good = F.last_good; e.last_exact = F.last_exact; e.lag = C.lag; memcpy(e.A, C.A, sizeof e.A); memcpy(e.w, C.w, sizeof e.w); memcpy(e.b, C.b, sizeof e.b); for (int c = 0; c < 3; c++) e.gain[c] = gain[c]; e.opacity = (float)op; for (size_t i = 0; i < wt.size(); i++) e.wt[i] = (float)wt[i]; for (int i = 0; i < (int)MAXEX; i++) for (int j = 0; j < 3; j++) e.bias[i][j] = (float)F.bias[i][j];
		for (int i = 0; i < (int)(LX * LY); i++) { auto v = S.field.empty() ? cv::Vec3f(1, 1, 1) : S.field.at<cv::Vec3f>(i / LX, i % LX); for (int c = 0; c < 3; c++) e.light[i * 4 + c] = v[c]; e.light[i * 4 + 3] = 1; } H->est_seq.fetch_add(1, std::memory_order_acq_rel); std::atomic_thread_fence(std::memory_order_release); memcpy(&H->est, &e, sizeof e); H->est_seq.fetch_add(1, std::memory_order_release);
	};
	while (!H->quit) {
		uint64_t ns = (uint64_t)(now_s() * 1e9); H->tracker_beat = ns; uint64_t fb = H->filter_beat; if (fb && ns > fb && ns - fb > 10000000000ull) break;
		bool full = E.active() && E.ready(); if (H->cmd_seq != H->cmd_ack || full) {
			uint32_t c = full ? (uint32_t)CMD_FINISH : H->cmd.load(), q = full ? H->cmd_ack.load() : H->cmd_seq.load(); if (c == CMD_CANCEL) { E.stop(); open(); } else if (c == CMD_FINISH) { if (E.active()) { status(P_BUILD, "登録データを作っています… / Building the profile..."); std::string er; if (E.finish(path, *H, er)) { std::error_code x; std::filesystem::remove(state_path(path), x); H->profile_gen++; open(); } else { E.more(); status(P_PLACE, "%s", er.c_str()); } } } else if (c == CMD_EMPTY || c == CMD_PLACE) { T.reset(); E.start(c == CMD_EMPTY, *H); }
			H->cmd_ack = q; n = H->frame_seq; prev.release(); pt = 0;
		}
		uint64_t fs = H->frame_seq; if (fs <= n) { Sleep(1); continue; } if (fs - n > (E.active() ? SLOTS - 3 : 3)) { skip += fs - 1 - n; n = fs - 1; }      // late: newest picture first, the counts bridge the gap
		auto f = read_frame(n++); if (!f) { skip++; continue; } double t0 = now_s();
		if (!rec.empty()) {      // test playback: --raw-ref holds small pictures of the first frames, to tell which one arrived first
			if (!rkey) { float a[64], b[65], lo = 1e30f; cv::Mat y; f->luma().convertTo(y, CV_32F); cv::resize(y, y, {8, 8}, 0, 0, cv::INTER_AREA); for (int i = 0; i < 64; i++) a[i] = y.at<float>(i / 8, i % 8); double at = 0; if (FILE *z = fopen(ref.c_str(), "rb")) { while (fread(b, 4, 65, z) == 65) { float d = 0; for (int i = 0; i < 64; i++) d += (a[i] - b[i + 1]) * (a[i] - b[i + 1]); if (d < lo) { lo = d; at = b[0]; } } fclose(z); } rkey = f->ts * 1e-9 - at; }
			bool first = rbase == 0; rbase = f->t - (f->ts * 1e-9 - rkey);
			if (first) std::thread([&, rp]() mutable { while (!H->quit) { uint64_t k = H->raw_n; double lim = now_s(), o = rbase; while (rp < rec.size() && rec[rp].t + o <= lim) { H->raw[k % NRAW] = {rec[rp].t + o, rec[rp].x, rec[rp].y}; k++; rp++; } H->raw_n = k; Sleep(1); } }).detach();
		}
		if (E.active()) { E.frame(*f, *H); continue; }
		if (!T) continue; if (f->w != (int)prof.src_w || f->h != (int)prof.src_h) { if (seen++ % 60 == 0) status(P_ERROR, "映像の大きさが登録時と違います (%dx%d → %ux%u) / Video size differs from the registered one", f->w, f->h, prof.src_w, prof.src_h); continue; }
		cv::Mat g = M.work(*f), sm; cv::resize(g, sm, {}, .5, .5, cv::INTER_NEAREST); if (pt && (f->t - pt > .25 || f->t <= pt)) { pt = 0; T->reset(); F.reset(); }
		dup = pt && cv::norm(sm, prev, cv::NORM_L1) / sm.total() <= .2; prev = sm; RawView raw(H); V2 dc; if (pt && C.sure) dc = raw.at(f->t - C.lag) - raw.at(pt - C.lag); pt = f->t;
		if (!have_gain) { gain = M.light(*f); have_gain = true; lamp.store(gain); S.first_light(M, *f, gain); } T->behind = (int)(H->frame_seq - n); Meas q = T->step(g, f, dc); C.add(f->t, q, dup); F.push(f->t - C.lag, q, dup, C, raw); cnt[q.state]++; seen++;
		if (seen % 3 == 1) { auto v = M.light(*f); gain = have_gain ? gain + .2f * (v - gain) : v; have_gain = true; lamp.store(gain); }
		if (seen % 6 == 2) { V2 c = V2{q.x, q.y} + rot(q.th, S.mid); S.learn_light(M, *f, gain, q.state == 2 || q.state == 1 ? nullptr : &c); }
		if (!F.h.empty()) { auto &X = F.h.back().X; V2 a = V2{X[0], X[1]} + rot(X[2], {C.w[0], C.w[1]}); std::vector<double> v; double lo = 1e9, su = 0; for (auto &i : M.it) { double d = std::pow((a.x - i.at.x) / 170, 2) + std::pow((a.y - i.at.y) / 170, 2) + std::pow((X[2] - i.th) / 9, 2); v.push_back(d); lo = std::min(lo, d); } for (auto &d : v) su += d = std::exp(-.5 * (d - lo)); if (wt.size() != v.size()) wt.assign(v.size(), 0); bool first = std::accumulate(wt.begin(), wt.end(), 0.) < .5; for (size_t i = 0; i < v.size(); i++) wt[i] += (first ? 1 : .12) * (v[i] / su - wt[i]); }
		gone = q.state == 2 ? gone + 1 : 0; op = std::clamp(op + (gone > 6 ? -.14 : gone ? 0 : .25), 0., 1.); publish((q.state == 0) && !dup); double e = now_s() - t0; ms.push_back((float)(e * 1e3)); if (ms.size() > 600) ms.pop_front();
		if (lf) { double r[] = {f->t, f->t - C.lag, q.s, q.x, q.y, q.th, (double)q.state, (double)q.k, (double)dup, e * 1e3, (now_s() - f->t) * 1e3, C.lag, C.A[0], C.A[2], C.w[0], C.w[1], C.b[0], C.b[1], (double)C.sure, (double)f->ts}; fwrite(r, 1, sizeof r, lf); }
		if (seen % 60 == 0 && H->frame_seq <= n + 1) {
			if (C.sure < 4 || seen % 300 == 0) C.fit(raw); V2 s; if (seen % 600 == 60) cam = !M.shift(g, s) ? "" : len(s) > 7 ? " / カメラかパッドが動いています。登録し直してください (Camera or pad moved)" : " / カメラ位置 OK";
			auto v = std::vector<float>(ms.begin(), ms.end()); std::sort(v.begin(), v.end()); double tot = (double)(cnt[0] + cnt[1] + cnt[2] + cnt[3] + cnt[4]);
			status(P_RUN, "動作中: 追跡 %.1f%% / 処理 %.1f ms (99%%: %.1f) / カメラの遅れ %.0f ms / %.4f px/count%s / 欠落 %llu%s", 100 * (cnt[0] + cnt[3] + cnt[4]) / tot, v[v.size() / 2], v[v.size() * 99 / 100], C.lag * 1e3, std::hypot(C.A[0], C.A[2]), C.sure ? "" : " (校正中: マウスを大きく動かしてください / Calibrating: move the mouse around)", skip, cam.c_str());
			if (tot > 1800) for (auto &c : cnt) c /= 2; if (C.sure && csv.empty() && now_s() - saved > 30) { saved = now_s(); save_state(path, C, F); }
		}
	}
	if (lf) fclose(lf); if (C.sure && (csv.empty() || !log.empty()) && T) save_state(path, C, F); T.reset(); return 0;
}
int main(int argc, char **argv)
{
	QueryPerformanceFrequency(&fq); int r = 9; try { r = run(argc, argv); } catch (const std::exception &e) { if (H) status(P_ERROR, "エラー / Error: %.300s", e.what()); r = 8; } catch (...) {} fflush(stdout); TerminateProcess(GetCurrentProcess(), r); return r;
}
