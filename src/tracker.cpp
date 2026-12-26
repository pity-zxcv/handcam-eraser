// SPDX-License-Identifier: GPL-3.0-or-later
// Tracker process started by the OBS filter. Saves only the registered profile and calibration numbers;
// never saves camera video or mouse history.
#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>
#include <timeapi.h>
#include "setup.h"
#include <fstream>
#include <opencv2/imgcodecs.hpp>
#include "estimate.h"
#include "refine.h"
#include "edges.h"
#include "tone.h"
#include "fuse.h"
#include <cstdarg>
#include <fstream>
#include <sstream>
#include <thread>
using namespace hc;
static Head *H; static uint8_t *mem; static LARGE_INTEGER fq;
static double now_s() { LARGE_INTEGER q; QueryPerformanceCounter(&q); return (double)(q.QuadPart / fq.QuadPart) + (double)(q.QuadPart % fq.QuadPart) / fq.QuadPart; }
static void status(uint32_t phase, const char *f, ...) { char b[sizeof H->status]; va_list a; va_start(a, f); vsnprintf(b, sizeof b, f, a); va_end(a); memcpy(H->status, b, sizeof b); H->phase = phase; }

static void click(double t, uint32_t down) { uint64_t n = H->click_n; H->click[n % 64] = {t, down}; H->click_n.store(n + 1, std::memory_order_release); }
static LRESULT CALLBACK raw_proc(HWND h, UINT m, WPARAM w, LPARAM l)
{
	static double cx, cy; static uint32_t held;
	if (m == WM_INPUT) {
		double t = now_s(); RAWINPUT r; UINT sz = sizeof r; bool got = GetRawInputData((HRAWINPUT)l, RID_INPUT, &r, &sz, sizeof(RAWINPUTHEADER)) != (UINT)-1 && r.header.dwType == RIM_TYPEMOUSE && r.header.hDevice;
		if (got && H->want_clicks) if (USHORT b = r.data.mouse.usButtonFlags & (RI_MOUSE_LEFT_BUTTON_DOWN | RI_MOUSE_LEFT_BUTTON_UP | RI_MOUSE_RIGHT_BUTTON_DOWN | RI_MOUSE_RIGHT_BUTTON_UP)) { held = (held | (b & RI_MOUSE_LEFT_BUTTON_DOWN ? 1 : 0) | (b & RI_MOUSE_RIGHT_BUTTON_DOWN ? 2 : 0)) & ~((b & RI_MOUSE_LEFT_BUTTON_UP ? 1u : 0) | (b & RI_MOUSE_RIGHT_BUTTON_UP ? 2u : 0)); click(t, held); }
		if (got && !(r.data.mouse.usFlags & MOUSE_MOVE_ABSOLUTE) && (r.data.mouse.lLastX || r.data.mouse.lLastY)) {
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
// first: work on the picture where it lies, done while it is being copied
static std::shared_ptr<Frame> read_frame(uint64_t n, const std::function<void(Frame &)> &first = nullptr)
{
	const uint8_t *b = mem + HEAD_SIZE + (n % SLOTS) * SLOT_SIZE; const Slot *s = (const Slot *)b; if (s->seq.load(std::memory_order_acquire) != n + 1) return nullptr;
	auto f = std::make_shared<Frame>(); f->w = s->w; f->h = s->h; f->fmt = s->format; f->t = s->t; f->ts = s->ts; memcpy(f->m, s->matrix, sizeof f->m); for (int i = 0; i < 3; i++) { f->lo[i] = s->rmin[i]; f->hi[i] = s->rmax[0] > 0 ? s->rmax[i] : 1.f; }   // OBS leaves zeros for full range
	for (int i = 0; i < 3; i++) if (s->off[i]) {
		int rows = i && (f->fmt == 1 || f->fmt == 2) ? f->h / 2 : f->h, st = s->stride[i], type = f->fmt >= 6 && f->fmt <= 8 ? CV_8UC4 : (f->fmt >= 3 && f->fmt <= 5) || (i && f->fmt == 2) ? CV_8UC2 : CV_8U; int cols = st / (int)CV_ELEM_SIZE(type);
		if (s->off[i] + (size_t)st * rows > SLOT_SIZE) return nullptr; f->P[i] = cv::Mat(rows, cols, type, (void *)(b + s->off[i]), st);
	}
	if (f->P[0].empty()) return nullptr; cv::Mat own[3]; auto copy = [&] { for (int i = 0; i < 3; i++) if (!f->P[i].empty()) own[i] = f->P[i].clone(); };
	if (first) { auto job = std::async(std::launch::async, copy); first(*f); job.get(); } else copy(); for (int i = 0; i < 3; i++) f->P[i] = own[i];
	std::atomic_thread_fence(std::memory_order_acquire); return s->seq.load(std::memory_order_relaxed) == n + 1 ? f : nullptr;
}
static std::filesystem::path state_path(const std::string &p) { auto q = std::filesystem::u8path(p); q.replace_extension(L".calib"); return q; }
static void save_state(const std::string &p, const Calib &C, const Fusion &F)
{
	std::ofstream o(state_path(p)); o.precision(12); o << (F.solid ? "hc5 " : "hc4 ") << C.fits << ' ' << C.lag; for (double v : C.A) o << ' ' << v; o << ' ' << C.w[0] << ' ' << C.w[1] << ' ' << C.b[0] << ' ' << C.b[1]; for (int k = 0; k < (int)MAXEX; k++) o << ' ' << std::min(F.cnt[k], 3000.) << ' ' << F.bias[k][0] << ' ' << F.bias[k][1] << ' ' << F.bias[k][2]; o << " end\n";
}
static void load_state(const std::string &p, Calib &C, Fusion &F)
{
	std::ifstream i(state_path(p)); std::string s; Calib c = C; Fusion f; if (!(i >> s) || (s != "hc5" && s != "hc4" && s != "hc3")) return; const bool same = (s == "hc5") == F.solid; const int had = s == "hc3" ? 16 : (int)MAXEX; i >> c.fits >> c.lag; for (double &v : c.A) i >> v; i >> c.w[0] >> c.w[1] >> c.b[0] >> c.b[1]; for (int k = 0; k < had; k++) i >> f.cnt[k] >> f.bias[k][0] >> f.bias[k][1] >> f.bias[k][2];
	if (i >> s && s == "end") { c.sure = 1; C = c; if (!same) C.fits = std::min(C.fits, 3); else memcpy(F.bias, f.bias, sizeof f.bias), memcpy(F.cnt, f.cnt, sizeof f.cnt); }
}

static int run(int argc, char **argv)
{
	std::string shm, csv, log, ref, mlp; bool quiet = false; double csv_t0 = 0; for (int i = 1; i + 1 < argc; i += 2) { std::string a = argv[i]; if (a == "--shm") shm = argv[i + 1]; else if (a == "--raw-csv") csv = argv[i + 1]; else if (a == "--raw-t0") csv_t0 = atof(argv[i + 1]); else if (a == "--log") log = argv[i + 1]; else if (a == "--raw-ref") ref = argv[i + 1]; else if (a == "--ml") mlp = argv[i + 1]; else if (a == "--setup-hidden") quiet = true; }
	HANDLE map = OpenFileMappingA(FILE_MAP_ALL_ACCESS, FALSE, shm.c_str()); mem = map ? (uint8_t *)MapViewOfFile(map, FILE_MAP_ALL_ACCESS, 0, 0, TOTAL) : nullptr; if (!mem) return 2; H = (Head *)mem; if (H->magic != MAGIC || H->version != VERSION || H->slots != SLOTS || H->slot_size != SLOT_SIZE) return 3; LANG = &H->lang;
	if (const char *z = getenv("FUS")) sscanf_s(z, "%lf,%lf,%lf,%lf,%lf,%lf", &Fusion::KEEP, &Fusion::WA, &Fusion::AA, &Fusion::LA, &Fusion::LV, &Fusion::LS);
	// OBS often runs at a lowered priority beside a game and hands that on to its children; late positions are wrong positions.
	SetPriorityClass(GetCurrentProcess(), ABOVE_NORMAL_PRIORITY_CLASS); PROCESS_POWER_THROTTLING_STATE eco{PROCESS_POWER_THROTTLING_CURRENT_VERSION, PROCESS_POWER_THROTTLING_EXECUTION_SPEED, 0}; SetProcessInformation(GetCurrentProcess(), ProcessPowerThrottling, &eco, sizeof eco);
	const HANDLE news = OpenEventA(SYNCHRONIZE, FALSE, (shm + "_n").c_str());      // set by the filter when a picture has arrived
	timeBeginPeriod(1); cv::setNumThreads(1); const std::string path = H->profile; std::vector<RawEv> rec; size_t rp = 0; double rbase = 0, rkey = 0;
	if (csv.empty()) CreateThread(nullptr, 0, raw_thread, nullptr, 0, nullptr);
	else { std::ifstream f(csv); std::string l; std::getline(f, l); double cx = 0, cy = 0; while (std::getline(f, l)) { double t, dev, fl, dx, dy; if (sscanf_s(l.c_str(), "%lf,%lf,%lf,%lf,%lf", &t, &dev, &fl, &dx, &dy) == 5 && dev) { cx += dx; cy += dy; rec.push_back({t - csv_t0, cx, cy}); } } while (rp < rec.size() && rec[rp].t < -5) rp++; }
	Profile prof; Solid solid; Matcher M; Shape S; Grip G; Lines L; cv::Vec3f gain(1, 1, 1); struct Lamp { std::mutex m; cv::Vec3f v{1, 1, 1}; cv::Vec3f load() { std::lock_guard<std::mutex> l(m); return v; } void store(cv::Vec3f x) { std::lock_guard<std::mutex> l(m); v = x; } } lamp; Calib C; Fusion F; std::unique_ptr<Follower> T; Setup U; U.ml = mlp.empty() ? std::filesystem::path() : std::filesystem::u8path(mlp); U.hidden = quiet; if (mlp.empty()) { wchar_t x[1024]; GetModuleFileNameW(nullptr, x, 1024); auto top = std::filesystem::path(x).parent_path().parent_path().parent_path() / L"data"; U.ml = top / L"ml"; if (!std::filesystem::exists(U.ml)) U.ml = top / L"obs-plugins" / L"handcam-eraser" / L"ml"; } Enroller &E = U.E; E.keep = [](const std::string &p, const cv::Mat &pl, const std::vector<Shot> &sh, const cv::Mat &lv) {      // only if the user made a folder "setup_photos" beside the profile
		namespace fs = std::filesystem; std::error_code x; fs::path d = fs::u8path(p).parent_path() / "setup_photos"; if (!fs::is_directory(d, x)) return; auto put = [&](const std::string &n, const cv::Mat &m) { if (m.empty()) return; std::vector<uint8_t> b; cv::imencode(".png", m, b, {cv::IMWRITE_PNG_COMPRESSION, 1}); std::ofstream o(d / n, std::ios::binary); o.write((const char *)b.data(), b.size()); };
		for (int i = 0; i < 40; i++) fs::remove(d / ("s" + std::to_string(i) + ".png"), x); put("plate.png", pl); put("live.png", lv.empty() ? cv::Mat(cv::Mat::zeros(pl.size(), CV_8U)) : lv); for (size_t i = 0; i < sh.size(); i++) put("s" + std::to_string(i) + ".png", sh[i].img);
	};
	ToneFit tone; std::mutex tone_m; uint64_t tone_n = 0;      // the lock is for the picture that is prepared on the side
	auto unregistered = [] { status(P_NOPROFILE, "%s", say_in("未登録: 「登録ウィンドウを開く」を押してください", "Not registered yet: press \"Open the setup window\"")); };
	bool have_gain = false; auto open = [&] { have_gain = false; T.reset(); prof = Profile(); if (!prof.load(path)) { unregistered(); return; } {
			const uint32_t key = Solid::sum(prof); tone.open(prof); if (getenv("NOSOLID")) solid = Solid(); else if (!solid.load(path, key)) { status(P_BUILD, "%s", say_in("マウスの立体モデルを作っています (数秒)", "Building the solid model of the mouse (a few seconds)")); if (!Fuse::build(prof, solid)) solid = Solid(); solid.key = key; if (solid.save(path) && solid.ready()) H->profile_gen++; }
			if (solid.ready()) solid.apply(prof); }
		M.init(prof); C = Calib(); C.w[0] = prof.w0[0]; C.w[1] = prof.w0[1]; F = Fusion(); F.solid = solid.ready(); load_state(path, C, F); T = std::make_unique<Follower>(M, C.A, C.w); S.init(prof, M); G.init(); L.init(prof, &solid); L.on = !getenv("NOLINES"); if (L.on && L.E.ready()) { L.pad(M); M.everywhere = [&](const cv::Mat &g, Meas &q) { return L.everywhere(g, q); }; } else M.everywhere = nullptr; L.colours = [&](const Frame &f) -> Edges::Colour { return [&, place = S.light_now()](V2 p) { return S.is_mouse(M, f, gain, place, p); }; }; T->outline = [&](const Frame &f, V2 p, double th, int rad, int span) { return S.fit(M, f, gain, p, th, rad, span, 4, .003); }; T->contrast = [&](V2 p, double th) { return S.contrast(p, th); }; T->anywhere = [&](const Frame &f) { return S.quick(M, f, gain, [&](V2 p, double a) { return T->banned(p) ? 1e4 : std::abs(a - T->usual(p, a)); }); }; status(P_RUN, "%s", say_in("動作中: 映像を待っています", "Running: waiting for video")); };
	open(); uint64_t n = H->frame_seq; cv::Mat prev; double pt = 0, saved = now_s(); bool dup = false; std::vector<double> wt; double op = 0; int gone = 0; std::deque<float> ms; uint64_t seen = 0, skip = 0, cnt[5] = {}; std::string cam; FILE *lf = log.empty() ? nullptr : fopen(log.c_str(), "wb");
	V2 knock; double beat = 1 / 60.;      // beat: time between pictures
	auto publish = [&](bool ok) {
		Estimate e{}; auto s = F.smooth(); if (ok && C.sure) F.learn(s, C); size_t k = std::min<size_t>(NHIST, F.h.size()); e.n = (uint32_t)k; for (size_t i = 0; i < k; i++) { size_t j = F.h.size() - k + i; e.s[i] = {F.h[j].t, s[j][0], s[j][1], s[j][2], F.h[j].c.x, F.h[j].c.y, F.h[j].air, F.off(j)}; }
		e.last_good = F.last_good; e.last_exact = F.last_exact; e.lag = C.lag; memcpy(e.A, C.A, sizeof e.A); memcpy(e.w, C.w, sizeof e.w); memcpy(e.b, C.b, sizeof e.b); for (int c = 0; c < 3; c++) { e.gain[c] = gain[c]; } tone.share(e.tone); e.open = (float)(G.EXPO * beat); e.shift[0] = (float)M.moved_by.x; e.shift[1] = (float)M.moved_by.y; e.opacity = (float)op; for (size_t i = 0; i < wt.size(); i++) e.wt[i] = (float)wt[i]; for (int i = 0; i < (int)MAXEX; i++) for (int j = 0; j < 3; j++) e.bias[i][j] = (float)F.bias[i][j];
		for (int i = 0; i < (int)(LX * LY); i++) { auto v = S.field.empty() ? cv::Vec3f(1, 1, 1) : S.field.at<cv::Vec3f>(i / LX, i % LX); for (int c = 0; c < 3; c++) e.light[i * 4 + c] = v[c]; e.light[i * 4 + 3] = 1; } H->est_seq.fetch_add(1, std::memory_order_acq_rel); std::atomic_thread_fence(std::memory_order_release); memcpy(&H->est, &e, sizeof e); H->est_seq.fetch_add(1, std::memory_order_release);
	};
	// Pictures that already wait are read and scaled on the side while the one before them is searched.
	auto toned = [&](Frame &f) { std::lock_guard<std::mutex> l(tone_m); tone.put(f); };
	struct Ready { std::shared_ptr<Frame> f; cv::Mat g; }; std::future<Ready> next; uint64_t next_n = ~0ull; auto prepare = [&](uint64_t k) { Ready r; r.f = read_frame(k, [&](Frame &f) { if (T && !U.active() && f.w == (int)prof.src_w && f.h == (int)prof.src_h) { toned(f); r.g = M.work(f); } }); return r; };
	uint32_t spoken = H->lang; while (!H->quit) {
		uint64_t ns = (uint64_t)(now_s() * 1e9); H->tracker_beat = ns; uint64_t fb = H->filter_beat; if (fb && ns > fb && ns - fb > 10000000000ull) break;
		if (const uint32_t l = H->lang; l != spoken) { spoken = l; cam.clear(); if (H->phase == P_NOPROFILE) unregistered(); }
		if (H->cmd_seq != H->cmd_ack) {
			if (next.valid()) next.get(); next_n = ~0ull; uint32_t c = H->cmd, q = H->cmd_seq; if (c == CMD_CANCEL) { U.shut(); open(); }
			else if (c == CMD_EMPTY) {
				T.reset(); int turn = 0; if (!U.active()) { E.old.release(); if (prof.src_w && prof.plate.ch == 4 && prof.plate.d.size() == (size_t)prof.W * prof.H * 4) { cv::Mat a; cv::extractChannel(cv::Mat((int)prof.H, (int)prof.W, CV_8UC4, prof.plate.d.data()), a, 3); a.setTo(0, a == BY_USER); cv::warpAffine(a, E.old, cv::Mat(2, 3, CV_64F, prof.M), cv::Size((int)prof.src_w, (int)prof.src_h), cv::INTER_LINEAR | cv::WARP_INVERSE_MAP); const double *m = prof.M; turn = std::abs(m[0]) >= std::abs(m[1]) ? (m[0] < 0 ? 2 : 0) : m[1] > 0 ? 1 : 3; } }
				U.open(*H, turn, &prof);
			}
			H->cmd_ack = q; tone_n = 0; n = H->frame_seq; prev.release(); pt = 0;
		}
		if (auto res = U.tick(*H, path)) { U.shut(); if (res == Setup::SAVED) { std::error_code x; std::filesystem::remove(state_path(path), x); H->profile_gen++; } else if (res == Setup::AREAS_SAVED) H->profile_gen++; open(); tone_n = 0; n = H->frame_seq; prev.release(); pt = 0; }
		uint64_t fs = H->frame_seq; if (fs <= n) { if (news && !U.active()) WaitForSingleObject(news, 2); else Sleep(1); continue; } if (fs - n > (U.active() ? SLOTS - 3 : 3)) { skip += fs - 1 - n; n = fs - 1; }      // late: newest picture first, the counts bridge the gap
		Ready in; if (next.valid()) { Ready r = next.get(); if (next_n == n) in = r; } next_n = ~0ull; if (!in.f) in = prepare(n); n++; auto f = in.f; if (!f) { skip++; continue; } double t0 = now_s();
		if (T && !U.active() && H->frame_seq > n) { next_n = n; next = std::async(std::launch::async, prepare, n); }
		if (!rec.empty()) {      // test playback: --raw-ref holds small pictures of the first frames, to tell which one arrived first
			if (!rkey) { float a[64], b[65], lo = 1e30f; cv::Mat y; f->luma().convertTo(y, CV_32F); cv::resize(y, y, {8, 8}, 0, 0, cv::INTER_AREA); for (int i = 0; i < 64; i++) a[i] = y.at<float>(i / 8, i % 8); double at = 0; if (FILE *z = fopen(ref.c_str(), "rb")) { while (fread(b, 4, 65, z) == 65) { float d = 0; for (int i = 0; i < 64; i++) d += (a[i] - b[i + 1]) * (a[i] - b[i + 1]); if (d < lo) { lo = d; at = b[0]; } } fclose(z); } rkey = f->ts * 1e-9 - at; }
			bool first = rbase == 0; rbase = f->t - (f->ts * 1e-9 - rkey);
			if (first) std::thread([&, rp]() mutable { while (!H->quit) { uint64_t k = H->raw_n; double lim = now_s(), o = rbase; while (rp < rec.size() && rec[rp].t + o <= lim) { H->raw[k % NRAW] = {rec[rp].t + o, rec[rp].x, rec[rp].y}; k++; rp++; } H->raw_n = k; if (H->want_clicks) { static uint32_t last = 0; uint32_t z = fmod(lim - o, .5) < .12 ? (fmod(lim - o, 1.5) < .5 ? 2 : 1) : 0; if (z != last) click(lim, last = z); } Sleep(1); } }).detach();
		}
		if (U.active()) { U.frame(*f, *H); continue; }
		if (!T) continue; if (f->w != (int)prof.src_w || f->h != (int)prof.src_h) { if (seen++ % 60 == 0) status(P_ERROR, say_in("映像の大きさが登録時と違います (今 %dx%d、登録時 %ux%u)", "The video size differs from the registered one (now %dx%d, registered %ux%u)"), f->w, f->h, prof.src_w, prof.src_h); continue; }
		if (tone_n++ % 30 == 0) {      // compared without the correction; when it starts or stops, all that was learned from the picture starts again
			Frame z = *f; z.toned = false; ToneFit u = tone; const bool turned = u.update(M, z); { std::lock_guard<std::mutex> l(tone_m); tone = u; }
			if (turned) { if (next.valid()) next.get(); next_n = ~0ull; in.g.release(); toned(*f); have_gain = false; S.dark_again(); G.init(); T->last_g.release(); prev.release(); if (getenv("TONE_DBG")) fprintf(stderr, "tone %d at %.2f: %.2f %.2f %.2f / %.0f %.0f %.0f\n", tone.on, f->t, tone.a[0], tone.a[1], tone.a[2], tone.b[0], tone.b[1], tone.b[2]); }
		}
		if (in.g.empty()) toned(*f); cv::Mat g = in.g.empty() ? M.work(*f) : in.g, sm; cv::resize(g, sm, {}, .5, .5, cv::INTER_NEAREST); if (pt && (f->t - pt > .25 || f->t <= pt)) { pt = 0; T->reset(); F.reset(); }
		dup = pt && !prev.empty() && cv::norm(sm, prev, cv::NORM_L1) / sm.total() <= .2; prev = sm; RawView raw(H); V2 dc; if (pt && f->t > pt && f->t - pt < .12) beat += .05 * (f->t - pt - beat); if (pt && C.sure) dc = raw.at(f->t - C.lag) - raw.at(pt - C.lag); pt = f->t;
		if (!have_gain) { gain = M.light(*f); have_gain = true; lamp.store(gain); S.first_light(M, *f, gain); } T->behind = (int)(H->frame_seq - n); T->same = dup; Meas q = L.step(*T, g, f, dc); T->keep(g);
		// blurred: lay the learned picture of hand and mouse, smeared the same way, over the pad and shift it until it fits
		if (q.state == 4 && G.ready() && T->behind < 2) { const V2 p0{q.x, q.y}; const double a0 = q.th; Meas r = G.find(M, S, S.light_now(), *f, gain, p0, a0, T->flow, 32, 6); if (r.s > .5 && len(T->flow) > 24 && T->behind < 1) { const Meas z = G.find(M, S, S.light_now(), *f, gain, {r.x, r.y}, r.th, T->flow, 16, 3, G.next_expo()), y = G.find(M, S, S.light_now(), *f, gain, {r.x, r.y}, r.th, T->flow, 16, 3, G.EXPO); G.vote(y.s, z.s); if (getenv("TONE_DBG")) fprintf(stderr, "open %.2f %+.4f %.0f\n", G.EXPO, z.s - y.s, len(T->flow)); } if (r.s > .58) { q.s = 1 + r.s; q.x = r.x; q.y = r.y; q.th = r.th; } }
		C.add(f->t, q, dup); F.push(f->t - C.lag, q, dup, C, raw); cnt[q.state]++; seen++;
		if (!F.h.empty()) { auto &X = F.h.back().X; V2 a = V2{X[0], X[1]} + rot(X[2], {C.w[0], C.w[1]}); std::vector<double> v; double lo = 1e9, su = 0; for (auto &i : M.it) { double d = std::pow((a.x - i.at.x) / 170, 2) + std::pow((a.y - i.at.y) / 170, 2) + std::pow((X[2] - i.th) / 9, 2); v.push_back(d); lo = std::min(lo, d); } for (auto &d : v) su += d = std::exp(-.5 * (d - lo)); if (wt.size() != v.size()) wt.assign(v.size(), 0); bool first = std::accumulate(wt.begin(), wt.end(), 0.) < .5; for (size_t i = 0; i < v.size(); i++) wt[i] += (first ? 1 : .12) * (v[i] / su - wt[i]); }
		gone = q.state == 2 ? gone + 1 : 0; op = std::clamp(op + (gone > 6 ? -.14 : gone ? 0 : .25), 0., 1.); publish((q.state == 0 || q.state == 4) && !dup); double e = now_s() - t0; const double told = now_s(); ms.push_back((float)(e * 1e3)); if (ms.size() > 600) ms.pop_front();
		if (lf) { double r[] = {f->t, f->t - C.lag, q.s, q.x, q.y, q.th, (double)q.state, (double)q.k, (double)dup, e * 1e3, (told - f->t) * 1e3, C.lag, C.A[0], C.A[2], C.w[0], C.w[1], C.b[0], C.b[1], (double)C.sure, (double)f->ts}; fwrite(r, 1, sizeof r, lf); }
		// What only the next pictures need comes after the result has been handed over.
		if (q.state == 0 && q.s >= .62 && !dup && len(T->flow) < 12 && seen % 6 == 4) G.learn(M, S, S.light_now(), *f, gain, {q.x, q.y}, q.th);
		if (seen % 3 == 1) { auto v = M.light(*f); gain = have_gain ? gain + .2f * (v - gain) : v; have_gain = true; lamp.store(gain); }
		if (seen % 6 == 2) { V2 c = V2{q.x, q.y} + rot(q.th, S.mid); S.learn_light(M, *f, gain, q.state == 2 || q.state == 1 ? nullptr : &c); }
		if (seen % 60 == 0 && H->frame_seq <= n + 1) {
			if (C.sure < 4 || seen % 300 == 0) C.fit(raw); V2 s; if (seen % 120 == 60) {      // a camera that was knocked a little: move everything along, once two looks agree
				const bool ok = M.shift(g, s); const double all = len(M.moved_by + s); if (ok && len(s) > 1.5 && all < 40 && len(s - knock) < 1) { if (next.valid()) next.get(); next_n = ~0ull; if (T->job.valid()) T->job.wait(); M.knock(s); T->x = T->x - s; T->last_g.release(); T->x_old = T->x_old - s; F.reset(); prev.release(); knock = {}; } else { knock = ok ? s : V2{}; if (seen % 600 == 60) cam = !ok ? "" : all > 40 ? say_in(" / カメラかパッドが動いています。登録し直してください", " / Camera or pad moved: please register again") : len(M.moved_by) > 1 ? say_in(" / カメラのずれを補正中", " / Small camera shift corrected") : say_in(" / カメラ位置 OK", " / Camera position OK"); }
			}
			auto v = std::vector<float>(ms.begin(), ms.end()); std::sort(v.begin(), v.end()); double tot = (double)(cnt[0] + cnt[1] + cnt[2] + cnt[3] + cnt[4]);
			status(P_RUN, say_in("動作中: 追跡 %.1f%% / 処理 %.1f ms (99%%: %.1f) / カメラの遅れ %.0f ms / %.4f px/count%s / 欠落 %llu%s", "Running: tracked %.1f%% / processing %.1f ms (99%%: %.1f) / camera delay %.0f ms / %.4f px/count%s / dropped %llu%s"), 100 * (cnt[0] + cnt[3] + cnt[4]) / tot, v[v.size() / 2], v[v.size() * 99 / 100], C.lag * 1e3, std::hypot(C.A[0], C.A[2]), C.sure ? "" : say_in(" (校正中: マウスを大きく動かしてください)", " (calibrating: move the mouse around)"), skip, cam.c_str());
			if (tot > 1800) for (auto &c : cnt) c /= 2; if (C.sure && csv.empty() && now_s() - saved > 30) { saved = now_s(); save_state(path, C, F); }
		}
	}
	U.shut(); if (lf) fclose(lf); if (C.sure && (csv.empty() || !log.empty()) && T) save_state(path, C, F); T.reset(); return 0;
}
int main(int argc, char **argv)
{
	if (argc == 4 && !strcmp(argv[1], "--solid")) { hc::Profile p; hc::Solid o; if (!p.load(argv[2])) return 1; const bool ok = hc::Fuse::build(p, o, true); return ok && o.save(argv[3]) ? 0 : 2; }      // test: PROFILE, name for the result
	QueryPerformanceFrequency(&fq); int r = 9; try { r = run(argc, argv); } catch (const std::exception &e) { if (H) status(P_ERROR, "%s: %.300s", say_in("エラー", "Error"), e.what()); r = 8; } catch (...) {} fflush(stdout); TerminateProcess(GetCurrentProcess(), r); return r;
}
