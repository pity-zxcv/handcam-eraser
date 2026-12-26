// SPDX-License-Identifier: GPL-3.0-or-later
// Setup window: shows the camera picture, takes a photo when the user asks for one, lets the network find the mouse in each photo at once,
// shows the result, and lets the user delete, retake and add photos before anything is saved. Photos stay in memory only.
#pragma once
#include "enroll.h"
#include <windowsx.h>
#include <mmsystem.h>
#include <condition_variable>
namespace hc {
class Setup {
public:
	enum Result { NONE, SAVED, AREAS_SAVED, CANCELLED };
	Enroller E; std::filesystem::path ml; bool hidden = false;      // hidden: for tests, off screen and silent
	bool active() const { return on; }
	~Setup() { shut(); }

	void open(Head &H, int quarter, const Profile *base = nullptr)      // quarter: turns that put the front of the mouse up (from the registration before)
	{
		if (on) { PostMessageW(win, WM_APP, 0, 0); return; } auto old = E.old; E.stop(); E.old = old; E.start(true, H); E.autos = false; on = true; { std::lock_guard<std::mutex> l(m); V = View(); V.turn = quarter & 3; cmds.clear(); if (base && base->src_w) { V.areas = base->areas; base_w = base->src_w; base_h = base->src_h; } else base_w = base_h = 0; E.areas = V.areas; } ver.clear(); extra.clear(); again.clear(); skipped.clear(); tip = {}; seen_id = 0; since = clock(); had_plate = false; bld.reset(); stage = PHOTOS; want = 16; go = false; shot_at = 0; note_t = -9; repaired = false; judged_n = -1;
		quit = false; worker = std::thread([this] { SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_BELOW_NORMAL); work(); }); ui = std::thread([this] { window(); });
		task([this] { std::string e; if (!net.load(ml, e)) { std::lock_guard<std::mutex> l(m); fatal = e; } });
	}
	void shut()
	{
		if (!on) return; on = false; { std::lock_guard<std::mutex> l(m); quit = true; jobs.clear(); } cv_.notify_all(); if (win) PostMessageW(win, WM_APP + 1, 0, 0); if (ui.joinable()) ui.join(); if (worker.joinable()) worker.join(); net.close(); E.stop(); done.clear(); fatal.clear(); bld.reset(); win = nullptr;
	}
	// Called all the time by the main loop
	Result tick(Head &H, const std::string &path)
	{
		if (!on) return NONE; if (ja() != was_ja) { was_ja = ja(); judged_n = -1; note_s.clear(); if (win) PostMessageW(win, WM_APP + 2, 0, 0); } std::vector<std::pair<int, int>> c; std::vector<std::function<void()>> d; { std::lock_guard<std::mutex> l(m); c.swap(cmds); d.swap(done); } for (auto &f : d) f(); double t = clock();
		for (auto [k, v] : c) switch (k) {
			case SHOOT: if (stage == PHOTOS) { if (shot_at) shot_at = 0; else if (E.mode == Enroller::EMPTY || (int)E.shots.size() < (int)MAXEX + 8) shot_at = E.mode == Enroller::EMPTY ? std::max(t + 3, since + 7) : t + 2; } break;
			case MORE: want = std::clamp(want + v, MIN, (int)MAXEX); break;
			case DEL: if (stage == PHOTOS) { int id = v; if (!id && !E.shots.empty()) id = E.shots.back().id; E.remove(id); judged_n = -1; { std::lock_guard<std::mutex> l(m); if (V.big == id) V.big = 0; } } break;
			case EMPTY_AGAIN: if (stage == PHOTOS) { auto keep = E.shots; int ids = E.ids; auto o = E.old; E.start(true, H); E.old = o; again = keep; E.ids = ids; since = t; judged_n = -1; repaired = false; } break;
			case FINISH: if (stage == PHOTOS) go = E.mode == Enroller::PLACE; else if (stage == REVIEW && bld && bld->ok) { if (bld->P.save(path)) { sound(1); return SAVED; } note(T("登録データを保存できませんでした。空き容量を確認してください", "Could not save the profile; check the free disk space"), t); stage = PHOTOS; } break;
			case NOHAND: extra[v].no_hand = true; judged_n = -1; { std::lock_guard<std::mutex> l(m); if (V.big == v) V.big = 0; } break;
			case BACK: if (stage == REVIEW) { stage = PHOTOS; bld.reset(); judged_n = -1; } break;
				case EDIT: { bool e; { std::lock_guard<std::mutex> l(m); e = V.edit = stage == PHOTOS && !V.edit; V.big = 0; if (!e) { E.areas = V.areas; } } if (!e) { E.areas_changed(); since = t; judged_n = -1; } shot_at = 0; go = false; E.force = false; } break;
				case KEEP: { std::vector<Area> a; { std::lock_guard<std::mutex> l(m); a = V.areas; } Profile P; if (base_w && P.load(path) && P.src_w == base_w) { set_areas(P, a); if (P.save(path)) { sound(1); return AREAS_SAVED; } } note(T("保存できませんでした。空き容量を確認してください", "Could not save; check the free disk space"), t); } break;
				case OTHER: if (stage == PHOTOS && tip.x > 0) { skipped.push_back({tip, tip_a}); if (skipped.size() > 12) skipped.erase(skipped.begin()); judged_n = -1; } break;
			case PEN: if (stage != BUILD) pen(v); break;
			case PEN_OFF: { std::lock_guard<std::mutex> l(m); V.pen = Pen(); } break;
			case PEN_OK: {
				Pen p; { std::lock_guard<std::mutex> l(m); p = V.pen; V.pen = Pen(); } Shot *s = shot(p.id); if (!s || p.undo.empty()) break; Cut c = Segmenter::drawn(p.line); if (!c.ok) { note(T("線を読み取れませんでした。もう一度直してください", "The line could not be used; please try again"), t); sound(0); break; }
				s->cut = c; s->touch = false; judged_n = -1; { std::lock_guard<std::mutex> l(m); V.big = 0; } if (stage == REVIEW) { stage = PHOTOS; bld.reset(); go = true; } else note(T("直した線を使います", "Your line will be used"), t);
			} break;
			case CLOSE: return CANCELLED;
		}
		if (go && stage == PHOTOS && !waiting()) { go = false; if (good() >= MIN) build(H); }      // pressed while the last photo is still being checked: wait for it
		E.autos = false; E.want = want; if (shot_at && t >= shot_at && !E.force) { E.force = true; E.missed = false; forced = t; shot_at = 0; } if (E.force && t - forced > 3) E.force = false; if (E.missed) { E.missed = false; note(T("マウスが見つかりませんでした。パッドの上に置いてから撮ってください", "No mouse found: put it on the pad first"), t); sound(0); }
		if (E.mode == Enroller::PLACE && !again.empty()) { E.shots = again; for (auto &s : E.shots) { if (!s.cut.hand) s.cut = Cut(); s.id = ++E.ids; } again.clear(); for (auto &s : E.shots) look_at(s); seen_id = E.ids; judged_n = -1; }      // the photos stay when only the empty pad is taken again
		if (E.ids > seen_id) { seen_id = E.ids; if (!E.shots.empty() && E.shots.back().id == seen_id) { look_at(E.shots.back()); judged_n = -1; flash = t; } sound(1); }
		if (E.mode == Enroller::EMPTY) had_plate = false; else if (!had_plate) { had_plate = true; judged_n = -1; flash = t; if (E.shots.empty()) sound(1); }
		if (judged_n < 0) judge(); else if (c.empty() && t - show_t < .04) return NONE; show_t = t; show(H, t); snprintf(H.status, sizeof H.status, "%s", say_in("登録中: 登録ウィンドウの案内にしたがってください", "Setup: follow the setup window")); H.phase = stage == BUILD ? P_BUILD : E.mode == Enroller::EMPTY ? P_EMPTY : P_PLACE; return NONE;
	}
	void frame(const Frame &f, Head &H)
	{
		if (base_w && ((int)base_w != f.w || (int)base_h != f.h)) { base_w = base_h = 0; E.areas.clear(); std::lock_guard<std::mutex> l(m); V.areas.clear(); } bool e; { std::lock_guard<std::mutex> l(m); e = V.edit; } if (stage == PHOTOS && !e) E.frame(f, H); double t = clock(); if (t - live_t < .06) return; live_t = t; int w = std::min(f.w, 960), h = f.h * w / f.w; Mat o(h, w, CV_8UC3); double k = (double)f.w / w; for (int y = 0; y < h; y++) for (int x = 0; x < w; x++) { auto v = f.bgr((int)((x + .5) * k), (int)((y + .5) * k)); o.at<cv::Vec3b>(y, x) = {cv::saturate_cast<uchar>(v[0]), cv::saturate_cast<uchar>(v[1]), cv::saturate_cast<uchar>(v[2])}; }
		std::lock_guard<std::mutex> l(m); V.live = o; V.k = 1 / k; dirty = true;
	}
	void note_error(const std::string &s) { std::lock_guard<std::mutex> l(m); fatal = s; }
	static constexpr int MIN = 5;
private:
	enum Stage { PHOTOS, BUILD, REVIEW }; enum Cmd2 { SHOOT = 1, MORE, DEL, EMPTY_AGAIN, FINISH, BACK, CLOSE, PICK, TURN, EDIT, KEEP, AREA_DEL, AREA_CLEAR, OTHER, NOHAND, PEN, PEN_OK, PEN_OFF, PEN_UNDO, PEN_FOUND, PEN_BRIGHT };
	enum Mark { WAIT, GOOD, CHECK, BAD };
	// Correcting an outline by hand. The line follows the pointer, its neighbourhood goes along; all in source px
	typedef std::vector<cv::Point2f> Line;
	struct Pen { int id = 0; Mat pic, light; V2 p; double q = 1; int z = 0; Line line, found; std::vector<Line> undo; double reach = 0; bool bright = false; };      // pic: the photo around the mouse, z x z, q px per source px, middle at p; found: the line before the user touched it
	static Line even(const Line &a, int n = 240)      // the same line with points at equal distances
	{
		Line o; std::vector<double> s{0}; const int m = (int)a.size(); if (m < 3) return a; for (int i = 0; i < m; i++) { auto d = a[(i + 1) % m] - a[i]; s.push_back(s.back() + std::hypot(d.x, d.y)); } if (s.back() <= 0) return a;
		for (int i = 0, k = 0; i < n; i++) { const double t = s.back() * i / n; while (k < m - 1 && s[k + 1] <= t) k++; o.push_back(a[k] + (a[(k + 1) % m] - a[k]) * (float)((t - s[k]) / std::max(1e-9, s[k + 1] - s[k]))); } return o;
	}
	struct Tile { int id = 0; Mark mark = WAIT; bool only_hand = false; std::wstring why; Mat pic, big; };      // pic: cut-out with outline; big: made when asked for
	struct View { Mat live; double k = 1; int turn = 0, big = 0, stage = 0, n = 0, ok = 0, want = 16, left = 0, tilt = 0; bool empty = true, can = false, wait = false; std::wstring head, sub, note; bool warn = false; double flash = -9; std::vector<Tile> tiles; Mat plate; std::vector<cv::Point2f> hint; std::vector<std::vector<cv::Point>> last; bool edit = false, base = false; std::vector<Area> areas; Mat found; Pen pen; };
	struct Verdict { Mark mark = WAIT; std::wstring why; bool only_hand = false; }; struct Extra { int skin = 0; bool blown = false, no_hand = false; };      // no_hand: the user says so
	std::vector<std::pair<V2, double>> skipped; V2 tip; double tip_a = 0;      // suggestions the user did not want; the present one
	bool was_ja = ja(); uint32_t base_w = 0, base_h = 0;      // camera size of the registration there is
	struct Built { bool ok = false; std::string err; std::vector<int> used; Profile P; std::vector<Mat> pics; std::vector<Line> rims; };
	bool on = false; std::atomic<bool> quit{false}; std::thread ui, worker; std::mutex m; std::condition_variable cv_; std::deque<std::function<void()>> jobs; std::vector<std::function<void()>> done; std::vector<std::pair<int, int>> cmds; View V; std::atomic<HWND> win{nullptr}; std::atomic<bool> dirty{true}; Segmenter net; std::string fatal;
	int stage = PHOTOS, want = 16, seen_id = 0, judged_n = -1, tilt = 0; bool go = false, repaired = false, had_plate = false; double shot_at = 0, forced = 0, flash = -9, live_t = 0, note_t = -9, since = 0, show_t = 0, raw_t = -9; uint64_t raw_c = 0; std::wstring note_s; std::shared_ptr<Built> bld; std::vector<Shot> again; std::map<int, Verdict> ver; std::map<int, Extra> extra;

	static double clock() { LARGE_INTEGER a, f; QueryPerformanceCounter(&a); QueryPerformanceFrequency(&f); return (double)a.QuadPart / f.QuadPart; }
	static bool ja() { return japanese(); }
	static std::wstring W(const std::string &s) { int n = MultiByteToWideChar(CP_UTF8, 0, s.data(), (int)s.size(), nullptr, 0); std::wstring o(n, 0); MultiByteToWideChar(CP_UTF8, 0, s.data(), (int)s.size(), &o[0], n); return o; }
	static std::wstring T(const char *j, const char *e) { return W(ja() ? j : e); }
	static std::wstring part(const std::string &s) { return W(one_of(s)); }
	static std::wstring num(std::wstring s, int a, int b = 0) { for (auto [k, v] : {std::pair<const wchar_t *, int>{L"{a}", a}, {L"{b}", b}}) { size_t i = s.find(k); if (i != std::wstring::npos) s.replace(i, 3, std::to_wstring(v)); } return s; }
	void note(const std::wstring &s, double t) { note_s = s; note_t = t; }
	void sound(int good) const
	{
		if (hidden) return; static std::vector<char> w[2]; auto &b = w[good]; if (b.empty()) { const int R = 22050, n = R * (good ? 14 : 28) / 100; b.resize(44 + n * 2); auto u = [&](int o, uint32_t v, int k) { memcpy(&b[o], &v, k); }; memcpy(&b[0], "RIFF", 4); u(4, 36 + n * 2, 4); memcpy(&b[8], "WAVEfmt ", 8); u(16, 16, 4); u(20, 1, 2); u(22, 1, 2); u(24, R, 4); u(28, R * 2, 4); u(32, 2, 2); u(34, 16, 2); memcpy(&b[36], "data", 4); u(40, n * 2, 4); for (int i = 0; i < n; i++) { double x = (double)i / R, e = std::exp(-x * (good ? 28 : 10)); short v = (short)(5000 * e * std::sin(2 * CV_PI * x * (good ? (i < n / 3 ? 990 : 1320) : 260))); memcpy(&b[44 + i * 2], &v, 2); } }
		PlaySoundA(b.data(), nullptr, SND_MEMORY | SND_ASYNC | SND_NODEFAULT);
	}
	void task(std::function<void()> f) { { std::lock_guard<std::mutex> l(m); jobs.push_back(std::move(f)); } cv_.notify_one(); }
	void post(std::function<void()> f) { std::lock_guard<std::mutex> l(m); done.push_back(std::move(f)); }
	void work() { while (true) { std::function<void()> f; { std::unique_lock<std::mutex> l(m); cv_.wait(l, [&] { return quit || !jobs.empty(); }); if (quit) return; f = std::move(jobs.front()); jobs.pop_front(); } try { f(); } catch (const std::exception &e) { std::lock_guard<std::mutex> l(m); fatal = e.what(); } } }

	// ---- judging photos
	Shot *shot(int id) { for (auto &s : E.shots) if (s.id == id) return &s; return nullptr; }
	int good() const { int n = 0; for (auto &s : E.shots) { auto i = ver.find(s.id); n += i != ver.end() && (i->second.mark == GOOD || i->second.mark == CHECK); } return n; }
	bool waiting() const { for (auto &s : E.shots) { auto i = ver.find(s.id); if (i == ver.end() || i->second.mark == WAIT) return true; } return false; }
	void look_at(const Shot &s)
	{
		Shot q = s; Mat plate = E.plate, skip = E.left_out(s.mask); q.mask = s.mask.clone(); Mat big = s.one.empty() ? q.mask : s.one.clone();
		task([this, q, plate, skip, big]() mutable {
			if (!net.loaded()) return; Mat main = big, ghost; const Mat first = big.clone(); bool wrong = false; Cut c = net.find(q.img, main); Mat lb, st, ce, all = q.mask; int n = cv::connectedComponentsWithStats(all, lb, st, ce), a = cv::countNonZero(big);
			// something else changed too: if the pad photo shows a mouse there, the "empty" pad was not empty
			auto mouse = [](const Cut &x) { return x.ok && x.like > .9 && x.ratio > 1.45 && x.ratio < 2.3; }; auto here = [&](const Mat &b) { return cv::countNonZero(b & all) > 0; };
			std::vector<Mat> bl; for (int i = 1; i < n; i++) if (st.at<int>(i, cv::CC_STAT_AREA) > (mouse(c) ? std::max(.3 * a, all.total() * .003) : all.total() * .003)) bl.push_back(lb == i); 
				// the place that was picked holds no mouse: look at the other places that changed
				if (!mouse(c)) { std::vector<Mat> more = bl; if (more.size() > 5) { std::sort(more.begin(), more.end(), [](const Mat &x, const Mat &y) { return cv::countNonZero(x) < cv::countNonZero(y); }); more.resize(5); } for (auto &b : more) if (!cv::countNonZero(b & main)) { Cut k = net.find(q.img, b), p = net.find(plate, b); if (mouse(k) && !(mouse(p) && p.like > k.like - .02)) { if (!mouse(c) || k.like > c.like) c = k, main = b, big = b; } } a = std::max(1, cv::countNonZero(big)); wrong = !mouse(c) || !cv::countNonZero(main & first); }
				if (bl.size() < 4) for (auto &b : bl) { Cut p = net.find(plate, b); if (!mouse(p) || !here(b)) continue; Cut now = net.find(q.img, b); if (mouse(now) && now.like > p.like - .02) continue; ghost = b; break; }
			if (!ghost.empty() && cv::countNonZero(ghost & main) > .5 * a) { main.release(); for (auto &b : bl) if (!cv::countNonZero(b & ghost)) { Cut k = net.find(q.img, b); if (mouse(k)) { main = b; c = k; break; } } }
			Extra x; if (c.ok) { Mat in = c.mask(q.img.size()), i2, i, p, w; cv::resize(q.img, i, all.size(), 0, 0, cv::INTER_AREA); cv::resize(plate, p, all.size(), 0, 0, cv::INTER_AREA); cv::resize(in, i2, all.size(), 0, 0, cv::INTER_AREA); cv::dilate(i2 > 60, i2, Mat::ones(3, 3, CV_8U)); cv::dilate(i2, w, Mat::ones(21, 21, CV_8U)); w.setTo(0, i2); if (!skip.empty()) w.setTo(0, skip); x.skin = Enroller::hand(i, p, i2, w);
				int hot = 0, tot = 0; for (int y = 0; y < q.img.rows; y += 3) for (int z = 0; z < q.img.cols; z += 3) if (in.at<uchar>(y, z)) { auto v = q.img.at<cv::Vec3b>(y, z); tot++; hot += v[0] > 250 && v[1] > 250 && v[2] > 250; } x.blown = hot > .5 * tot; }
			post([this, id = q.id, c, x, ghost, main, plate, wrong, first] {
					if (wrong && plate.data == E.plate.data) E.duds.push_back(first);
				Shot *s = shot(id); if (!s) return; const bool hand = s->cut.hand; if (!hand) { s->cut = c; s->cut.ok = c.ok; } { Extra &o = extra[id]; const bool keep = o.no_hand; o = x; o.no_hand = keep; } if (!c.ok && !hand) s->cut.like = -1; if (!main.empty()) { auto mo = cv::moments(main, true); double k = 240. / s->img.cols; s->area = mo.m00 / (k * k); s->c = {mo.m10 / mo.m00 / k, mo.m01 / mo.m00 / k}; }
				if (!ghost.empty() && !repaired && plate.data == E.plate.data) { E.repair(ghost, *s); repaired = true; s->mask.setTo(0, ghost); note(T("空のパッドにマウスが写っていたので、自動で消しました", "The empty pad showed the mouse; it was removed automatically"), clock()); for (auto &o : E.shots) if (o.id != id) { o.mask.setTo(0, ghost); } }
				judged_n = -1; });
		});
	}
	static Mat upright(const Cut &c, double a) { Mat o; double f = 40 / c.hl; V2 p{c.M(0, 0) * c.c.x + c.M(0, 2), c.M(1, 1) * c.c.y + c.M(1, 2)}; double k = c.M(0, 0) / f, s = std::sin(a * D2R) * k, d = std::cos(a * D2R) * k; cv::Matx23d R(d, -s, p.x - d * 50 + s * 50, s, d, p.y - s * 50 - d * 50); cv::warpAffine(c.logit, o, R, {101, 101}, cv::INTER_LINEAR | cv::WARP_INVERSE_MAP, cv::BORDER_CONSTANT, -9); return o; }
	void judge()
	{
		judged_n = (int)E.shots.size(); std::vector<float> z, r; double X = 0, Y = 0; for (auto &s : E.shots) if (s.cut.ok && s.cut.like > .88 && !s.moving && !s.touch) { z.push_back((float)std::sqrt(s.cut.hw * s.cut.hl)); r.push_back((float)s.cut.ratio); X += std::cos(2 * s.cut.ang * D2R); Y += std::sin(2 * s.cut.ang * D2R); }
		float mz = z.empty() ? 0 : Matcher::med(z), mr = r.empty() ? 0 : Matcher::med(r); double dir = std::atan2(Y, X) / D2R / 2; auto angle = [&](const Shot &s) { return dir + std::remainder(s.cut.ang - dir, 180); }; Mat mean; int n = 0; std::map<int, Mat> up; for (auto &s : E.shots) if (s.cut.ok) { Mat u = upright(s.cut, angle(s)) > 0; up[s.id] = u; if (s.cut.like > .88) { Mat f; u.convertTo(f, CV_32F, 1 / 255.); if (mean.empty()) mean = f; else mean += f; n++; } } if (n) mean = mean > n * .5;
		std::map<int, Verdict> out; std::vector<const Shot *> before; for (auto &s : E.shots) {
			Verdict &v = out[s.id]; const Cut &c = s.cut; auto set = [&](Mark k, const std::wstring &w) { if (k > v.mark) { v.mark = k; v.why = w; } }; if (!c.ok && c.like == 0) continue; v.mark = GOOD;
			if (!c.ok) { set(BAD, T("マウスを見つけられません", "No mouse found")); continue; } const Extra &x = extra[s.id]; double w = s.img.cols, h = s.img.rows, e = std::min({c.c.x, c.c.y, w - c.c.x, h - c.c.y}); double a = angle(s) * D2R, ex = std::hypot(c.hl * std::sin(a), c.hw * std::cos(a)), ey = std::hypot(c.hl * std::cos(a), c.hw * std::sin(a));
			if (s.touch && c.like < .915) set(BAD, T("手か腕が写っています", "A hand or arm is in the photo")); if (s.moving) set(BAD, T("撮るときに動いていました", "It moved while the photo was taken")); (void)e;
			if (c.c.x - ex < 2 || c.c.y - ey < 2 || c.c.x + ex > w - 2 || c.c.y + ey > h - 2) set(BAD, T("画面の端で切れています", "Cut off by the edge of the picture"));
			if (!c.hand && (c.like < .84 || c.ratio < 1.4 || c.ratio > 2.4)) set(BAD, T("輪郭がマウスの形になっていません", "The outline does not look like a mouse")); double dz = mz > 0 ? std::abs(std::log(std::sqrt(c.hw * c.hl) / mz)) : 0; if (!c.hand && z.size() >= 3 && dz > .16) set(BAD, T("ほかの写真と大きさが違います", "Different in size from the other photos"));
			if (x.skin > s.mask.total() * .0008 && !x.no_hand) { v.only_hand = v.mark != BAD; set(BAD, T("手が写っています", "A hand is in the photo")); }
			if (s.touch) set(CHECK, T("手か腕がつながって見えます", "A hand or arm seems to touch it")); if (c.like < .915 || c.score < .85) set(CHECK, T("輪郭がはっきりしません", "The outline is unsure")); if (z.size() >= 3 && (dz > .07 || std::abs(c.ratio - mr) > .13)) set(CHECK, T("ほかの写真と形が少し違います", "Shape differs a little from the others"));
			if (c.hand) v.why = T("OK（直した線）", "OK (corrected)"); else if (n >= 3 && v.mark == GOOD) { double i = cv::countNonZero(up[s.id] & mean), u = cv::countNonZero(up[s.id] | mean); if (i / std::max(u, 1.) < .93) set(CHECK, T("ほかの写真と形が少し違います", "Shape differs a little from the others")); } if (x.blown) set(CHECK, T("明るすぎます。照明を弱めると安定します", "Too bright: dim the light if you can"));
			if (v.mark == GOOD) for (auto *o : before) if (len(o->cut.c - c.c) < .3 * c.hl && std::abs(std::remainder(o->cut.ang - c.ang, 180)) < 5) { set(CHECK, T("前の写真とほぼ同じ場所です", "Almost the same place as another photo")); break; } if (v.mark != BAD) before.push_back(&s);
		}
		if (!E.shots.empty()) { int id = E.shots.back().id; if (out[id].mark == BAD && ver[id].mark != BAD) { note(num(T("{a}枚目は使えません: ", "Photo {a} is not usable: "), (int)E.shots.size()) + out[id].why + (out[id].only_hand ? T("。写っていなければ写真をクリック", ". If there is none, click the photo") : L""), clock()); sound(0); } } ver = out;
		std::vector<Tile> t; for (auto &s : E.shots) { Tile q; q.id = s.id; q.mark = ver[s.id].mark; q.only_hand = ver[s.id].only_hand; q.why = ver[s.id].why; q.pic = picture(s, 300); t.push_back(q); } std::vector<cv::Point2f> h = hint(); std::vector<std::vector<cv::Point>> last; if (!E.shots.empty() && E.shots.back().cut.ok) { cv::findContours(E.shots.back().cut.mask(E.plate.size()), last, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE); }
		std::lock_guard<std::mutex> l(m); V.tiles = t; V.hint = h; V.last = last; V.plate.release(); if (!E.plate.empty()) cv::resize(E.plate, V.plate, {}, 640. / E.plate.cols, 640. / E.plate.cols, cv::INTER_AREA); dirty = true;
	}
	static cv::Scalar colour(Mark k) { return k == GOOD ? cv::Scalar(110, 220, 80) : k == CHECK ? cv::Scalar(40, 190, 250) : k == BAD ? cv::Scalar(80, 80, 245) : cv::Scalar(160, 160, 160); }
	Mat picture(const Shot &s, int z) const      // the mouse in this photo with the outline that was found
	{
		const Cut &c = s.cut; bool k = c.ok; double side = k ? c.hl * 2.5 : std::max(std::sqrt(s.area) * 2, s.img.cols * .1), q = z / side; V2 p = k ? c.c : s.c; int tn; { tn = V.turn; } cv::Matx23d M(q, 0, z / 2. - p.x * q, 0, q, z / 2. - p.y * q); Mat o; cv::warpAffine(s.img, o, M, {z, z}, q < 1 ? cv::INTER_AREA : cv::INTER_CUBIC, cv::BORDER_CONSTANT, cv::Scalar(30, 30, 30));
		if (k) { Mat l; cv::Matx23d R(c.M(0, 0) / q, 0, c.M(0, 0) * (p.x - z / 2. / q) + c.M(0, 2), 0, c.M(1, 1) / q, c.M(1, 1) * (p.y - z / 2. / q) + c.M(1, 2)); cv::warpAffine(c.logit, l, R, {z, z}, cv::INTER_CUBIC | cv::WARP_INVERSE_MAP, cv::BORDER_CONSTANT, -9); auto i = ver.find(s.id); std::vector<std::vector<cv::Point>> cs; cv::findContours(l > 0, cs, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_NONE); cv::polylines(o, cs, true, colour(i == ver.end() ? WAIT : i->second.mark), std::max(2, z / 150), cv::LINE_AA); } return turned(o, tn);
	}
	void pen(int id)
	{
		Shot *s = shot(id); if (!s) return; Pen p; p.id = id; const Cut &c = s->cut; if (stage == REVIEW && bld) for (size_t i = 0; i < bld->used.size() && i < bld->rims.size(); i++) if (bld->used[i] == id) p.line = even(bld->rims[i]);
		if (p.line.empty() && c.ok) { std::vector<std::vector<cv::Point>> k; Mat big; const int F = 4; cv::resize(c.logit, big, {}, F, F, cv::INTER_CUBIC); cv::findContours(big > 0, k, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_NONE); size_t b = 0; for (size_t i = 1; i < k.size(); i++) if (cv::contourArea(k[i]) > cv::contourArea(k[b])) b = i; if (!k.empty()) { Line l; for (auto &q : k[b]) l.push_back({(float)(((q.x + .5) / F - .5 - c.M(0, 2)) / c.M(0, 0)), (float)(((q.y + .5) / F - .5 - c.M(1, 2)) / c.M(1, 1))}); p.line = even(l); } }
		if (p.line.size() < 8)      // nothing found: a plain mouse shape to start from
		{
			std::vector<float> w, h; double X = 0, Y = 0; for (auto &o : E.shots) if (o.cut.ok && o.id != id) { w.push_back((float)o.cut.hw); h.push_back((float)o.cut.hl); X += std::cos(2 * o.cut.ang * D2R); Y += std::sin(2 * o.cut.ang * D2R); } const double hl = h.empty() ? std::max(20., std::sqrt(s->area) * .75) : Matcher::med(h), hw = w.empty() ? hl / 1.85 : Matcher::med(w), a = h.empty() ? 0 : std::atan2(Y, X) / D2R / 2;
			p.line.clear(); for (int i = 0; i < 240; i++) { const double t = CV_PI * i / 120, x = std::cos(t), y = std::sin(t), r = std::pow(std::pow(std::abs(x / hw), 2.6) + std::pow(std::abs(y / hl), 2.6), -1 / 2.6); const V2 q = s->c + rot(a, {x * r, y * r}); p.line.push_back({(float)q.x, (float)q.y}); }
		}
		p.found = p.line; cv::Rect2f b = cv::boundingRect(p.line); const double L = std::max(b.width, b.height); p.z = 1000; p.q = p.z / (L * 1.3); p.p = {b.x + b.width / 2., b.y + b.height / 2.}; p.reach = L * .12; cv::Matx23d M(p.q, 0, p.z / 2. - p.p.x * p.q, 0, p.q, p.z / 2. - p.p.y * p.q); cv::warpAffine(s->img, p.pic, M, {p.z, p.z}, p.q < 1 ? cv::INTER_AREA : cv::INTER_CUBIC, cv::BORDER_CONSTANT, cv::Scalar(30, 30, 30));
		Mat t(1, 256, CV_8U); for (int i = 0; i < 256; i++) t.at<uchar>(i) = cv::saturate_cast<uchar>(255 * std::pow(i / 255., .42)); cv::LUT(p.pic, t, p.light); std::lock_guard<std::mutex> l(m); V.pen = p; dirty = true;
	}
	static Mat turned(const Mat &a, int t) { Mat o; if (!t) return a; cv::rotate(a, o, t == 1 ? cv::ROTATE_90_COUNTERCLOCKWISE : t == 2 ? cv::ROTATE_180 : cv::ROTATE_90_CLOCKWISE); return o; }
	// Where to put it next: straight and turned both ways (seen from the side of the picture that is closest to its front), all over the pad, as far as possible from the photos there are
	std::vector<cv::Point2f> hint()
	{
		const Shot *b = nullptr; std::vector<const Shot *> g; for (auto &s : E.shots) if (s.cut.ok && ver.at(s.id).mark != BAD) { if (!b) b = &s; g.push_back(&s); } tilt = 0; tip = {}; if (!b) return {}; const double dir = std::round(b->cut.ang / 90) * 90, L = b->cut.hl * 2, w = b->img.cols, h = b->img.rows; double top = -9; V2 at; double an = 0; const Mat off = b->mask.empty() ? Mat() : E.left_out(b->mask);
		for (int i = -3; i <= 3; i++) for (int j = -3; j <= 3; j++) for (int a = -2; a <= 2; a++) { V2 p = b->cut.c + rot(dir, {i * .6 * L, j * .6 * L}); double A = dir + a * 20, m0 = .62 * L; if (p.x < m0 || p.y < m0 || p.x > w - m0 || p.y > h - m0) continue; if (!off.empty()) { double k = 240. / w; cv::Rect r((int)((p.x - m0 * .8) * k), (int)((p.y - m0 * .8) * k), (int)(1.6 * m0 * k), (int)(1.6 * m0 * k)); r &= cv::Rect(0, 0, off.cols, off.rows); if (cv::countNonZero(off(r))) continue; }
			double d = 1e9, near_ = 1e9; for (auto *s : g) near_ = std::min(near_, len(s->cut.c - p)); if (near_ > 1.25 * L) continue; bool no = false; for (auto &k : skipped) no |= len(k.first - p) < .5 * L; if (no) continue;      // grows outwards from where the mouse has been: what lies further away may not be the pad
				for (auto *s : g) d = std::min(d, std::pow(len(s->cut.c - p) / (1.2 * L), 2) + std::pow(std::remainder(s->cut.ang - A, 180) / 25, 2)); d = std::sqrt(std::min(d, 6.)) - .02 * (i * i + j * j) - .1 * std::abs(a); if (d > top) { top = d; at = p; an = A; tilt = a * 20; } }
		std::vector<cv::Point2f> o; if (top < -8) return o; tip = at; tip_a = an; for (int i = 0; i < 72; i++) { double t = CV_PI * i / 36, c = std::cos(t), s = std::sin(t), r = std::pow(std::pow(std::abs(c / b->cut.hw), 2.6) + std::pow(std::abs(s / b->cut.hl), 2.6), -1 / 2.6); V2 q = at + rot(an, {c * r, s * r}); o.push_back({(float)q.x, (float)q.y}); } return o;
	}
	void build(Head &H)
	{
		stage = BUILD; auto B = std::make_shared<Builder>(); B->plate = E.plate; for (int pass = GOOD; pass <= CHECK; pass++) for (auto &s : E.shots) if (ver[s.id].mark == pass && (int)B->shots.size() < (int)MAXEX) B->shots.push_back(s); B->quad = E.quad_mask(H, E.plate.size(), 1); Mat found = E.quad_mask(H, E.plate.size(), 1, false); auto ar = E.areas; B->forward = (int)H.forward; if (E.keep) E.keep(H.profile, E.plate, E.shots, B->quad);
		task([this, B, found, ar] { auto R = std::make_shared<Built>(); try { R->ok = B->build(R->P); if (R->ok) set_areas(R->P, ar, &found); } catch (const std::exception &e) { B->err = e.what(); } R->err = B->err; R->used = B->used; R->rims = B->rims; if (R->ok) for (auto &p : R->P.ex) { Mat a((int)p.img.h, (int)p.img.w, CV_8UC4, (void *)p.img.d.data()), c, al; cv::cvtColor(a, c, cv::COLOR_BGRA2BGR); cv::extractChannel(a, al, 3); cv::Rect b = cv::boundingRect(al > 127); int z = (int)(std::max(b.width, b.height) * 1.2); double q = 640. / z; cv::Matx23d M(q, 0, 320 - (b.x + b.width / 2.) * q, 0, q, 320 - (b.y + b.height / 2.) * q); Mat o, l; cv::warpAffine(c, o, M, {640, 640}, cv::INTER_AREA, cv::BORDER_CONSTANT, cv::Scalar(30, 30, 30)); cv::warpAffine(al, l, M, {640, 640}); std::vector<std::vector<cv::Point>> cs; cv::findContours(l > 127, cs, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_NONE); cv::polylines(o, cs, true, cv::Scalar(110, 220, 80), 3, cv::LINE_AA); R->pics.push_back(o); }
			post([this, R] { if (stage != BUILD) return; bld = R; if (R->ok) { stage = REVIEW; sound(1); } else { stage = PHOTOS; note(part(R->err), clock() + 6); sound(0); } }); });
	}
	void show(Head &H, double t)
	{
		std::unique_lock<std::mutex> l(m); View &v = V; int ok = good(), n = (int)E.shots.size(); bool w = waiting(); v.stage = stage; v.empty = E.mode == Enroller::EMPTY; v.tilt = tilt; v.want = want; v.n = n; v.ok = ok; v.wait = w; v.can = stage == PHOTOS ? ok >= MIN && !go && !v.empty : stage == REVIEW; v.left = shot_at ? (int)std::ceil(shot_at - t) : 0; v.flash = flash; v.note = t - note_t < 7 ? note_s : L""; v.warn = false; v.base = base_w != 0; v.found = Mat();
		if (!fatal.empty()) { v.head = T("登録に必要な部品を読み込めませんでした", "A part needed for setup could not be loaded"); v.sub = T("プラグインを入れ直してください。", "Please reinstall the plugin. ") + W(fatal); v.can = false; v.warn = true; }
		else if (v.edit) { v.head = T("除外したい所をドラッグで囲んでください", "Drag over what should be left out"); v.sub = T("モニター・布・予備のマウスなど。囲んだ所は映像をそのまま映し、マウスも探しません。手が通る所は囲まないでください（手が見えます）。\n丸を引くと形を、中を引くと場所を変えられます。", "Screens, cloths, spare mice... The camera picture stays as it is there and the mouse is never looked for. Do not cover places your hand passes: it would be visible.\nDrag a dot to reshape, the inside to move."); v.can = false; }
		else if (v.pen.id) { v.head = T("線をつかんで、マウスの縁まで動かしてください", "Drag the line to the edge of the mouse"); v.sub = T("近くの線もいっしょに動きます。動く幅はホイールで変えられます。影や絵は線の外に出してください。\n直した線は、この写真でそのまま使います。", "Nearby parts of the line move with it; scroll to change how much. Keep shadows and artwork outside.\nThis photo uses your line exactly as you draw it."); v.can = false; }
		else if (stage == BUILD) { v.head = T("登録データを作っています…", "Building the profile..."); v.sub = T("数秒かかります", "This takes a few seconds"); }
		else if (stage == REVIEW) { v.head = T("緑の線がマウスにぴったり合っていれば完了です", "You are done if the green line fits the mouse"); v.sub = num(T("{a} 枚を使います。ずれているときは、写真をクリックして「輪郭を直す」を押してください。", "{a} photos are used. If a line is off, click the photo and press Correct outline."), (int)bld->pics.size()); }
		else if (v.left) { v.head = v.empty ? T("マウスと手をどけてください", "Take the mouse and your hands away") : T("手を離してください", "Let go of the mouse"); v.sub = num(T("{a} 秒後に撮ります", "Photo in {a}"), v.left); }
		else if (v.empty) { v.head = T("マウスと手をどけて、「撮る」を押してください", "Clear the pad, then press Shoot"); v.sub = T("何も乗っていないパッドを撮ります (押してから数秒後)。スペースキーでも撮れます。\nモニターなど映像をそのまま映したい所は、先に「除外する範囲を選ぶ」で囲んでください。囲まない所は静止画になります。", "Photographs the pad with nothing on it, a few seconds after you press. Space works too.\nFirst mark what should stay live, like a monitor, with \"Leave out areas\". Everything else becomes a still picture."); }
		else if (ok >= want) { v.head = T("必要な枚数がそろいました", "Enough photos"); v.sub = T("右の写真で線がマウスに合っているか見て、「登録データを作る」を押してください。合っていない写真は、クリックして輪郭を直すか × で消せます。", "Check the outlines on the right, then press Build. Click a photo to correct its outline, or delete it with the x."); }
		else if (!n) { v.head = T("いつもの場所にマウスを置いて、「撮る」を押してください", "Put the mouse where you usually play and press Shoot"); v.sub = T("スペースキーでも撮れます。押してから2秒後に撮るので、その間に手を離して映らない所へ出してください。", "Space works too. The photo is taken 2 s later: let go and take your hand out of view."); }
		else { v.head = tilt < 0 ? num(T("点線に合わせて、左に約{a}°傾けて置いてください", "Match the dotted shape: turned about {a} degrees to the left"), -tilt) : tilt > 0 ? num(T("点線に合わせて、右に約{a}°傾けて置いてください", "Match the dotted shape: turned about {a} degrees to the right"), tilt) : T("点線に合わせて、まっすぐ置いてください", "Match the dotted shape: straight"); v.sub = T("だいたいで大丈夫です。置いたらスペースキーか「撮る」を押し、2秒以内に手をどけてください。\n場所と傾きが散らばっているほど、動いているときの見た目と追跡が正確になります。", "It does not have to be exact. Press Space or Shoot and take your hand away within 2 s.\nThe more the places and angles differ, the better."); }
		if (stage == REVIEW) { std::vector<Tile> k; for (size_t i = 0; i < bld->pics.size(); i++) { Tile q; q.id = i < bld->used.size() ? bld->used[i] : 0; q.mark = GOOD; q.pic = q.big = bld->pics[i]; k.push_back(q); } if (v.tiles.empty() || v.tiles[0].big.empty()) { v.tiles = k; v.big = 0; } }
		if (stage == PHOTOS && v.big) for (auto &q : v.tiles) if (q.id == v.big && q.big.empty()) if (Shot *s = shot(v.big)) { Mat b = picture(*s, 900); q.big = b; } dirty = true;
	}

	// ---- window
	struct Btn { RECT r; int cmd, arg; bool on; }; std::vector<Btn> btns; std::map<int, HFONT> fonts; float sc = 1; int scroll = 0, maxscroll = 0; HDC dc = nullptr; HBITMAP bmp = nullptr; Mat cvs;
	int S(double v) const { return (int)std::lround(v * sc); }
	HFONT font(int px, bool b) { auto &f = fonts[px * 2 + b]; if (!f) f = CreateFontW(-px, 0, 0, 0, b ? 700 : 400, 0, 0, 0, DEFAULT_CHARSET, 0, 0, CLEARTYPE_QUALITY, 0, ja() ? L"Yu Gothic UI" : L"Segoe UI"); return f; }
	int text(RECT r, const std::wstring &s, double px, COLORREF c, UINT fl = DT_LEFT | DT_TOP | DT_WORDBREAK, bool b = false) { SelectObject(dc, font(S(px), b)); SetTextColor(dc, c); return DrawTextW(dc, s.c_str(), (int)s.size(), &r, fl | DT_NOPREFIX); }
	void box(RECT r, COLORREF fill, int rad = 8, COLORREF edge = CLR_INVALID) { HBRUSH b = CreateSolidBrush(fill); HPEN p = CreatePen(PS_SOLID, std::max(1, S(1)), edge == CLR_INVALID ? fill : edge); auto o1 = SelectObject(dc, b), o2 = SelectObject(dc, p); RoundRect(dc, r.left, r.top, r.right, r.bottom, S(rad), S(rad)); SelectObject(dc, o1); SelectObject(dc, o2); DeleteObject(b); DeleteObject(p); }
	// ---- areas to leave out: window <-> camera picture
	struct Look { double x = 0, y = 0, w = 0, h = 0; int turn = 0, sw = 0, sh = 0; } lk; int sel = -1, grab = -1; cv::Point2f from; Area start;      // grab: corner 0-3, 4 = whole, 5 = new one
	/* sticks to the edge of the picture: a narrow strip left beside an area would still count */ cv::Point2f to_src(double X, double Y) const { double a = std::clamp((X - lk.x) / lk.w, 0., 1.), b = std::clamp((Y - lk.y) / lk.h, 0., 1.), u = lk.turn == 1 ? 1 - b : lk.turn == 2 ? 1 - a : lk.turn == 3 ? b : a, v = lk.turn == 1 ? a : lk.turn == 2 ? 1 - b : lk.turn == 3 ? 1 - a : b; for (double *q : {&u, &v}) *q = *q < .015 ? 0 : *q > .985 ? 1 : *q; return {(float)(u * lk.sw), (float)(v * lk.sh)}; }
	POINT to_win(float sx, float sy) const { double u = sx / lk.sw, v = sy / lk.sh, a = lk.turn == 1 ? v : lk.turn == 2 ? 1 - u : lk.turn == 3 ? 1 - v : u, b = lk.turn == 1 ? 1 - u : lk.turn == 2 ? 1 - v : lk.turn == 3 ? u : v; return {(LONG)std::lround(lk.x + a * lk.w), (LONG)std::lround(lk.y + b * lk.h)}; }
	static std::vector<cv::Point2f> poly(const Area &a) { std::vector<cv::Point2f> p; for (int i = 0; i < 4; i++) p.push_back({a.q[2 * i], a.q[2 * i + 1]}); return p; }
	// ---- correcting an outline: window <-> photo
	struct Sheet { double x = 0, y = 0, k = 0; int turn = 0; } sh; bool pull = false; cv::Point2f from_; Line line0; int near_ = 0; POINT ptr{-1, -1};
	cv::Point2f pen_win(const Pen &p, cv::Point2f s) const { double u = (s.x - p.p.x) * p.q + p.z / 2., v = (s.y - p.p.y) * p.q + p.z / 2., a = sh.turn == 1 ? v : sh.turn == 2 ? p.z - u : sh.turn == 3 ? p.z - v : u, b = sh.turn == 1 ? p.z - u : sh.turn == 2 ? p.z - v : sh.turn == 3 ? u : v; return {(float)(sh.x + a * sh.k), (float)(sh.y + b * sh.k)}; }
	cv::Point2f pen_src(const Pen &p, double X, double Y) const { double a = (X - sh.x) / sh.k, b = (Y - sh.y) / sh.k, u = sh.turn == 1 ? p.z - b : sh.turn == 2 ? p.z - a : sh.turn == 3 ? b : a, v = sh.turn == 1 ? a : sh.turn == 2 ? p.z - b : sh.turn == 3 ? p.z - a : b; return {(float)((u - p.z / 2.) / p.q + p.p.x), (float)((v - p.z / 2.) / p.q + p.p.y)}; }
	bool pen_press(int x, int y)
	{
		std::lock_guard<std::mutex> l(m); Pen &p = V.pen; if (!p.id || sh.k <= 0 || x < sh.x || y < sh.y || x > sh.x + p.z * sh.k || y > sh.y + p.z * sh.k) return false; double top = S(70); near_ = -1; for (int i = 0; i < (int)p.line.size(); i++) { auto w = pen_win(p, p.line[i]); double d = std::hypot(w.x - x, w.y - y); if (d < top) top = d, near_ = i; } if (near_ < 0) return false;
		from_ = pen_src(p, x, y); line0 = p.line; p.undo.push_back(p.line); if (p.undo.size() > 60) p.undo.erase(p.undo.begin()); pull = true; return true;
	}
	void pen_drag(int x, int y)
	{
		std::lock_guard<std::mutex> l(m); Pen &p = V.pen; if (!pull || !p.id) return; const auto d = pen_src(p, x, y) - from_; const int n = (int)line0.size(); double len_ = 0; for (int i = 0; i < n; i++) { auto e = line0[(i + 1) % n] - line0[i]; len_ += std::hypot(e.x, e.y); } const double step = len_ / n;
		for (int i = 0; i < n; i++) { int k = std::abs(i - near_); k = std::min(k, n - k); const double t = k * step / (2 * p.reach); p.line[i] = line0[i] + d * (float)(t < 1 ? (1 + std::cos(CV_PI * t)) / 2 : 0); } dirty = true;
	}
	void pen_release() { std::lock_guard<std::mutex> l(m); Pen &p = V.pen; if (pull && p.id) { p.line = even(p.line); double d = 0; for (size_t i = 0; i < line0.size() && i < p.line.size(); i++) d = std::max(d, (double)std::hypot(p.line[i].x - line0[i].x, p.line[i].y - line0[i].y)); if (d < .2 && !p.undo.empty()) p.undo.pop_back(); } pull = false; dirty = true; }
	bool press(int x, int y)
	{
		std::lock_guard<std::mutex> l(m); if (!V.edit || lk.w <= 0 || x < lk.x || y < lk.y || x > lk.x + lk.w || y > lk.y + lk.h) return false; from = to_src(x, y); grab = -1; auto &A = V.areas; double top = S(16);
		for (int i = (int)A.size() - 1; i >= 0; i--) for (int k = 0; k < 4; k++) { POINT p = to_win(A[i].q[2 * k], A[i].q[2 * k + 1]); double d = std::hypot(p.x - x, p.y - y); if (d < top) top = d, sel = i, grab = k; }
		if (grab < 0) for (int i = (int)A.size() - 1; i >= 0 && grab < 0; i--) if (cv::pointPolygonTest(poly(A[i]), from, false) >= 0) sel = i, grab = 4;
		if (grab < 0) { if (A.size() >= 16) return true; Area a; for (int k = 0; k < 4; k++) { a.q[2 * k] = from.x; a.q[2 * k + 1] = from.y; } A.push_back(a); sel = (int)A.size() - 1; grab = 5; } start = A[sel]; dirty = true; return true;
	}
	void drag(int x, int y)
	{
		std::lock_guard<std::mutex> l(m); if (grab < 0 || sel < 0 || sel >= (int)V.areas.size()) return; auto &a = V.areas[sel]; auto p = to_src(x, y); if (grab < 4) { a.q[2 * grab] = p.x; a.q[2 * grab + 1] = p.y; } else if (grab == 5) { const float q[8] = {from.x, from.y, p.x, from.y, p.x, p.y, from.x, p.y}; memcpy(a.q, q, sizeof q); }
		else { float dx = p.x - from.x, dy = p.y - from.y, x0 = 1e9f, x1 = -1e9f, y0 = 1e9f, y1 = -1e9f; for (int k = 0; k < 4; k++) { x0 = std::min(x0, start.q[2 * k]); x1 = std::max(x1, start.q[2 * k]); y0 = std::min(y0, start.q[2 * k + 1]); y1 = std::max(y1, start.q[2 * k + 1]); } dx = std::clamp(dx, -x0, lk.sw - x1); dy = std::clamp(dy, -y0, lk.sh - y1); for (int k = 0; k < 4; k++) { a.q[2 * k] = start.q[2 * k] + dx; a.q[2 * k + 1] = start.q[2 * k + 1] + dy; } } dirty = true;
	}
	void release() { std::lock_guard<std::mutex> l(m); if (grab >= 0 && sel >= 0 && sel < (int)V.areas.size() && std::abs(cv::contourArea(poly(V.areas[sel]))) < 2e-4 * lk.sw * lk.sh) { V.areas.erase(V.areas.begin() + sel); sel = -1; } grab = -1; dirty = true; }
	void button(RECT r, const std::wstring &s, int cmd, int arg, bool on_, int kind = 0, double px = 15) { box(r, !on_ ? RGB(44, 47, 54) : kind == 1 ? RGB(38, 132, 88) : kind == 2 ? RGB(52, 92, 160) : RGB(62, 66, 76)); text(r, s, px, on_ ? RGB(245, 246, 248) : RGB(120, 124, 132), DT_CENTER | DT_VCENTER | DT_SINGLELINE, kind != 0); btns.push_back({r, cmd, arg, on_}); }
	void picture(const Mat &p, RECT r, bool fill = false)
	{
		if (p.empty()) return; GdiFlush(); int w = r.right - r.left, h = r.bottom - r.top; double q = fill ? std::max((double)w / p.cols, (double)h / p.rows) : std::min((double)w / p.cols, (double)h / p.rows); int a = std::max(1, cvRound(p.cols * q)), b = std::max(1, cvRound(p.rows * q)); Mat z; cv::resize(p, z, {a, b}, 0, 0, q < 1 ? cv::INTER_AREA : cv::INTER_LINEAR); cv::Rect d(r.left + (w - a) / 2, r.top + (h - b) / 2, a, b), c = d & cv::Rect(r.left, r.top, w, h) & clip; if (c.area() <= 0) return; Mat s = z(cv::Rect(c.x - d.x, c.y - d.y, c.width, c.height)), t; cv::cvtColor(s, t, cv::COLOR_BGR2BGRA); t.copyTo(cvs(c));
	}
	cv::Rect clip;
	void paint(HWND h)
	{
		PAINTSTRUCT ps; HDC out = BeginPaint(h, &ps); RECT cr; GetClientRect(h, &cr); int cw = std::max(1L, cr.right), ch = std::max(1L, cr.bottom); View v; { std::lock_guard<std::mutex> l(m); v = V; }
		if (cvs.cols != cw || cvs.rows != ch || !dc) { if (dc) DeleteDC(dc); if (bmp) DeleteObject(bmp); dc = CreateCompatibleDC(out); BITMAPINFO bi{}; bi.bmiHeader = {sizeof(BITMAPINFOHEADER), cw, -ch, 1, 32, BI_RGB}; void *p = nullptr; bmp = CreateDIBSection(dc, &bi, DIB_RGB_COLORS, &p, nullptr, 0); if (!bmp) { EndPaint(h, &ps); return; } SelectObject(dc, bmp); SetBkMode(dc, TRANSPARENT); cvs = Mat(ch, cw, CV_8UC4, p); }
		GdiFlush(); clip = cv::Rect(0, 0, cw, ch); cvs.setTo(cv::Scalar(30, 25, 23, 255)); btns.clear(); double t = clock(); const int P = S(16); const COLORREF white = RGB(246, 247, 249), grey = RGB(172, 177, 187);
		// steps
		{ const std::wstring st[] = {T("1  空のパッド", "1  Bare pad"), T("2  マウスを撮る", "2  Photos"), T("3  確認して完了", "3  Check")}; int at = v.stage ? 2 : v.empty ? 0 : 1, w = S(170), x = P; for (int i = 0; i < 3; i++) { RECT r{x, S(12), x + w, S(38)}; box(r, i == at ? RGB(38, 132, 88) : RGB(40, 43, 50), 26); text(r, st[i], 14, i == at ? white : i < at ? RGB(130, 205, 160) : grey, DT_CENTER | DT_VCENTER | DT_SINGLELINE, i == at); x += w + S(8); } }
		text({P, S(46), cw - P, S(84)}, v.head, 26, v.warn ? RGB(255, 176, 92) : white, DT_LEFT | DT_SINGLELINE | DT_END_ELLIPSIS, true); text({P, S(84), cw - P, S(128)}, v.sub, 15, grey);
		const int top = S(130), foot = ch - S(70), mid = std::max(S(430), (int)(cw * .54)); RECT lv{P, top, mid - P / 2, foot - S(8)}; box(lv, RGB(14, 15, 18), 6);
		const Tile *big = nullptr; for (auto &q : v.tiles) if (q.id == v.big && v.big) big = &q;
		if (v.pen.id) {
			const Pen &p = v.pen; Mat o = turned(p.bright ? p.light : p.pic, v.turn); const double w = lv.right - lv.left, h = lv.bottom - lv.top; sh.k = std::min(w, h) / p.z; sh.turn = v.turn; sh.x = lv.left + (w - p.z * sh.k) / 2; sh.y = lv.top + (h - p.z * sh.k) / 2; picture(o, lv); GdiFlush();
			const cv::Rect f = cv::Rect(lv.left, lv.top, lv.right - lv.left, lv.bottom - lv.top) & cv::Rect(0, 0, cw, ch); Mat r = cvs(f); std::vector<cv::Point> q; for (auto &s : p.line) { auto a = pen_win(p, s); q.push_back({cvRound((a.x - f.x) * 16), cvRound((a.y - f.y) * 16)}); } cv::polylines(r, std::vector<std::vector<cv::Point>>{q}, true, cv::Scalar(0, 0, 0, 255), S(3), cv::LINE_AA, 4); cv::polylines(r, std::vector<std::vector<cv::Point>>{q}, true, cv::Scalar(110, 230, 80, 255), std::max(1, S(1.5)), cv::LINE_AA, 4);
			int at = -1; double top = S(70); for (int i = 0; i < (int)q.size(); i++) { double d = std::hypot(q[i].x / 16. + f.x - ptr.x, q[i].y / 16. + f.y - ptr.y); if (d < top) top = d, at = i; } if (pull) at = near_;      // what will move, and how far it reaches
			if (at >= 0 && at < (int)q.size()) { double len_ = 0; const int n = (int)p.line.size(); for (int i = 0; i < n; i++) { auto e = p.line[(i + 1) % n] - p.line[i]; len_ += std::hypot(e.x, e.y); } const int k = std::clamp((int)(p.reach * n / std::max(1., len_)), 1, n / 2 - 1); std::vector<cv::Point> a; for (int i = -k; i <= k; i++) a.push_back(q[(at + i + n) % n]); cv::polylines(r, std::vector<std::vector<cv::Point>>{a}, false, cv::Scalar(60, 200, 255, 255), S(3), cv::LINE_AA, 4); cv::circle(r, q[at], S(6) * 16, cv::Scalar(255, 255, 255, 255), -1, cv::LINE_AA, 4); }
		} else if (big) {
			RECT r = lv; r.bottom -= S(52); picture(big->big.empty() ? big->pic : big->big, r); if (!big->why.empty() && big->mark != GOOD) text({r.left, r.top + S(8), r.right, r.top + S(40)}, big->why, 18, RGB(255, 190, 110), DT_CENTER | DT_SINGLELINE, true); int y = lv.bottom - S(46), w = (lv.right - lv.left - S(36)) / 3, x = lv.left + S(12); button({x, y, x + w, y + S(38)}, T("もどる", "Back"), PICK, 0, true); button({x + w + S(6), y, x + 2 * w + S(6), y + S(38)}, T("輪郭を直す", "Correct outline"), PEN, big->id, big->mark != WAIT && v.stage != BUILD, 2); if (!v.stage) button({x + 2 * w + S(12), y, lv.right - S(12), y + S(38)}, T("写真を消す (Del)", "Delete photo (Del)"), DEL, big->id, true, 0); if (!v.stage && big->only_hand) button({lv.left + S(12), y - S(46), lv.right - S(12), y - S(8)}, T("手は写っていない → この写真を使う", "There is no hand: use this photo"), NOHAND, big->id, true);
		} else if (!v.live.empty()) {
			Mat o = v.live.clone(); auto pt = [&](cv::Point2f p) { return cv::Point(cvRound(p.x * v.k), cvRound(p.y * v.k)); }; if (!v.stage && !v.empty && !v.edit && v.ok < v.want) for (size_t i = 0; i < v.hint.size(); i++) if (i % 4 < 2) { cv::line(o, pt(v.hint[i]), pt(v.hint[(i + 1) % v.hint.size()]), {0, 0, 0}, 6, cv::LINE_AA); cv::line(o, pt(v.hint[i]), pt(v.hint[(i + 1) % v.hint.size()]), {255, 235, 90}, 3, cv::LINE_AA); }
				if (!v.found.empty()) { Mat f; cv::resize(v.found, f, o.size(), 0, 0, cv::INTER_LINEAR); f = f > 127; Mat c; cv::addWeighted(o, .6, Mat(o.size(), o.type(), cv::Scalar(230, 150, 60)), .4, 0, c); c.copyTo(o, f); }
				if (!v.areas.empty() && v.stage != REVIEW) { Mat f = Mat::zeros(o.size(), CV_8U), c; draw_areas(f, v.areas, v.k); cv::addWeighted(o, v.edit ? .55 : .7, Mat(o.size(), o.type(), cv::Scalar(40, 110, 250)), v.edit ? .45 : .3, 0, c); c.copyTo(o, f); for (int i = 0; i < (int)v.areas.size(); i++) { std::vector<cv::Point> p; for (auto &q : poly(v.areas[i])) p.push_back(pt(q)); cv::polylines(o, std::vector<std::vector<cv::Point>>{p}, true, v.edit && i == sel ? cv::Scalar(255, 255, 255) : cv::Scalar(60, 140, 255), 3, cv::LINE_AA); if (v.edit) for (auto &q : p) { cv::circle(o, q, 11, {30, 30, 30}, -1, cv::LINE_AA); cv::circle(o, q, 8, {255, 255, 255}, -1, cv::LINE_AA); } } }
				lk.sw = cvRound(o.cols / v.k); lk.sh = cvRound(o.rows / v.k); lk.turn = v.turn; bool fl = t - v.flash < .5 && !v.edit; if (fl) cv::rectangle(o, {0, 0, o.cols, o.rows}, {110, 230, 80}, 16); o = turned(o, v.turn); picture(o, lv); { double q = std::min((double)(lv.right - lv.left) / o.cols, (double)(lv.bottom - lv.top) / o.rows); lk.w = o.cols * q; lk.h = o.rows * q; lk.x = lv.left + (lv.right - lv.left - lk.w) / 2; lk.y = lv.top + (lv.bottom - lv.top - lk.h) / 2; }
			if (v.left) { RECT r = lv; text(r, std::to_wstring(v.left), 150, RGB(0, 0, 0), DT_CENTER | DT_VCENTER | DT_SINGLELINE, true); r.left -= S(4); r.top -= S(4); r.right -= S(4); r.bottom -= S(4); text(r, std::to_wstring(v.left), 150, RGB(255, 255, 255), DT_CENTER | DT_VCENTER | DT_SINGLELINE, true); }
			button({lv.right - S(98), lv.top + S(8), lv.right - S(8), lv.top + S(36)}, T("向きを回す", "Rotate"), TURN, 0, true, 0, 13);
				if (!v.edit && !v.stage) button({lv.right - S(98) - S(168), lv.top + S(8), lv.right - S(106), lv.top + S(36)}, v.areas.empty() ? T("除外する範囲を選ぶ", "Leave out areas") : num(T("除外する範囲 ({a})", "Left out ({a})"), (int)v.areas.size()), EDIT, 0, true, 2, 13);
				if (!v.edit && !v.stage && !v.hint.empty() && v.ok < v.want) button({lv.left + S(8), lv.top + S(8), lv.left + S(128), lv.top + S(36)}, T("別の場所にする", "Another place"), OTHER, 0, true, 0, 13);
				if (v.edit && grab < 0) for (int i = 0; i < (int)v.areas.size(); i++) { double X = 0, Y = 0; for (auto &q : poly(v.areas[i])) { X += q.x / 4; Y += q.y / 4; } POINT c = to_win((float)X, (float)Y); int z = S(14); button({c.x - z, c.y - z, c.x + z, c.y + z}, L"×", AREA_DEL, i, true, 0, 18); }
		} else text(lv, T("カメラの映像を待っています", "Waiting for the camera picture"), 16, grey, DT_CENTER | DT_VCENTER | DT_SINGLELINE);
		if (!v.note.empty() && !big && !v.pen.id) { RECT r{lv.left + S(10), lv.bottom - S(52), lv.right - S(10), lv.bottom - S(10)}; box(r, RGB(96, 58, 20)); r.left += S(10); r.right -= S(10); text(r, v.note, 15, RGB(255, 226, 190), DT_VCENTER | DT_SINGLELINE | DT_END_ELLIPSIS | DT_CENTER, true); }
		// photos
		RECT rp{mid + P / 2, top, cw - P, foot - S(8)}; int pw = rp.right - rp.left; int y0 = rp.top;
		if (v.stage != REVIEW) {
			text({rp.left, y0, rp.right, y0 + S(30)}, num(T("使える写真  {a} / {b} 枚", "Usable photos  {a} / {b}"), v.ok, v.want), 18, v.ok >= v.want ? RGB(130, 215, 165) : white, DT_LEFT | DT_VCENTER | DT_SINGLELINE, true); int bx = rp.right - S(34); button({bx, y0, bx + S(34), y0 + S(30)}, L"+", MORE, 1, !v.stage && v.want < (int)MAXEX, 0, 20); button({bx - S(40), y0, bx - S(6), y0 + S(30)}, L"−", MORE, -1, !v.stage && v.want > MIN, 0, 20); text({rp.left, y0, bx - S(48), y0 + S(30)}, T("枚数を変える", "Number"), 13, grey, DT_RIGHT | DT_VCENTER | DT_SINGLELINE);
		} else text({rp.left, y0, rp.right, y0 + S(30)}, T("この輪郭で登録します (クリックで拡大)", "These outlines will be used (click to enlarge)"), 17, white, DT_LEFT | DT_VCENTER | DT_SINGLELINE, true);
		y0 += S(38); RECT area{rp.left, y0, rp.right, rp.bottom}; int cols = std::max(2, pw / S(150)), gap = S(8), tw = (pw - gap * (cols - 1)) / cols, th = tw + S(26), k = 0; const bool pad = v.stage != REVIEW && !v.plate.empty() && !v.empty; int total = (int)v.tiles.size() + pad; int rows = (total + cols - 1) / cols; maxscroll = std::max(0, rows * (th + gap) - (int)(area.bottom - area.top)); scroll = std::clamp(scroll, 0, maxscroll);
		HRGN rg = CreateRectRgn(area.left, area.top, area.right, area.bottom); SelectClipRgn(dc, rg); clip = cv::Rect(area.left, area.top, area.right - area.left, area.bottom - area.top) & cv::Rect(0, 0, cw, ch);
		auto place = [&](int i) { int x = area.left + (i % cols) * (tw + gap), y = area.top + (i / cols) * (th + gap) - scroll; return RECT{x, y, x + tw, y + th}; }; auto vis = [&](RECT r) { return r.bottom > area.top && r.top < area.bottom; };
		if (pad) { RECT r = place(k++); if (vis(r)) { box(r, RGB(40, 43, 50), 6); RECT q{r.left + 3, r.top + 3, r.right - 3, r.top + tw}; picture(turned(v.plate, v.turn), q); text({r.left, r.top + tw, r.right, r.bottom}, T("空のパッド", "Bare pad"), 13, grey, DT_CENTER | DT_VCENTER | DT_SINGLELINE); } }
		int no = 0; for (auto &q : v.tiles) {
			RECT r = place(k++); no++; if (!vis(r)) continue; cv::Scalar c = colour(q.mark); COLORREF cc = RGB((int)c[2], (int)c[1], (int)c[0]); box(r, RGB(40, 43, 50), 6, q.mark >= CHECK || q.id == v.big ? cc : RGB(40, 43, 50)); RECT p{r.left + 3, r.top + 3, r.right - 3, r.top + tw}; picture(q.pic, p, true);
			std::wstring s = q.mark == WAIT ? T("確認中…", "Checking...") : q.mark == GOOD ? (q.why.empty() ? L"OK" : q.why) : q.mark == CHECK ? L"△ " + q.why : L"× " + q.why; text({r.left + S(4), r.top + tw, r.right - S(4), r.bottom}, s, 13, cc, DT_CENTER | DT_VCENTER | DT_SINGLELINE | DT_END_ELLIPSIS, q.mark != WAIT); text({r.left + S(8), r.top + S(5), r.right, r.top + S(26)}, std::to_wstring(no), 13, white, DT_LEFT | DT_SINGLELINE, true);
			RECT hit = r; hit.top = std::max(r.top, area.top); hit.bottom = std::min(r.bottom, area.bottom); btns.push_back({hit, PICK, q.id, true}); if (!v.stage) { RECT x{r.right - S(30), r.top + S(5), r.right - S(5), r.top + S(30)}; if (x.top >= area.top && x.bottom <= area.bottom) button(x, L"×", DEL, q.id, true, 0, 17); }
		}
		if (!total || (total == 1 && pad)) { RECT r = area; r.top += pad ? th + S(12) : S(8); text(r, v.empty ? T("撮った写真がここに並びます", "Your photos will appear here") : T("撮るとすぐに、見つけた輪郭がここに出ます", "The outline found in each photo appears here at once"), 15, grey, DT_CENTER); }
		SelectClipRgn(dc, nullptr); DeleteObject(rg); clip = cv::Rect(0, 0, cw, ch); if (maxscroll) { int H0 = area.bottom - area.top, bh = std::max(S(24), H0 * H0 / (H0 + maxscroll)), y = area.top + (H0 - bh) * scroll / maxscroll; box({cw - S(9), y, cw - S(4), y + bh}, RGB(95, 100, 112), 4); }
		// buttons
		int y = foot + S(6), hh = S(46), x = P; auto add = [&](double w, const std::wstring &s, int cmd, bool en, int kind) { button({x, y, x + S(w), y + hh}, s, cmd, 0, en, kind); x += S(w) + S(8); };
		if (v.pen.id) { add(150, T("できた (Enter)", "Done (Enter)"), PEN_OK, !v.pen.undo.empty(), 1); add(150, T("1つ戻す (Ctrl+Z)", "Undo (Ctrl+Z)"), PEN_UNDO, !v.pen.undo.empty(), 0); add(150, T("元の線に戻す", "Original line"), PEN_FOUND, !v.pen.undo.empty(), 0); add(150, v.pen.bright ? T("明るさを戻す", "Normal light") : T("明るく見る", "Brighten"), PEN_BRIGHT, true, 0); add(170, T("直さずにもどる (Esc)", "Leave as it was (Esc)"), PEN_OFF, true, 0); }
			else if (v.edit) { add(150, T("できた (Enter)", "Done (Enter)"), EDIT, true, 1); add(120, T("全部消す", "Clear all"), AREA_CLEAR, !v.areas.empty(), 0); if (v.base) add(290, T("撮り直さずに今の登録へ反映", "Apply to the present registration"), KEEP, true, 2); }
			else if (v.stage != REVIEW) { bool e = !v.stage; add(150, v.left ? T("撮影をやめる", "Stop") : T("撮る (スペース)", "Shoot (Space)"), SHOOT, e, 2); add(180, T("空のパッドを撮り直す", "Retake bare pad"), EMPTY_AGAIN, e && !v.empty, 0); }
		else add(180, T("写真を直す", "Back to photos"), BACK, true, 0);
		int bw = S(270); std::wstring s = v.stage == REVIEW ? T("これで登録する (Enter)", "Use this (Enter)") : v.stage == BUILD ? T("作っています…", "Building...") : v.ok < MIN ? num(T("登録データを作る (あと {a} 枚)", "Build ({a} more needed)"), MIN - v.ok) : v.wait && !v.can ? T("写真を確認中…", "Checking photos...") : T("登録データを作る (Enter)", "Build (Enter)"); if (!v.edit && !v.pen.id) button({cw - P - bw, y, cw - P, y + hh}, s, FINISH, 0, v.can, 1, 16); if (!v.edit && !v.pen.id) button({cw - P - bw - S(98), y, cw - P - bw - S(8), y + hh}, T("やめる", "Cancel"), CLOSE, 0, true, 0);
		GdiFlush(); BitBlt(out, 0, 0, cw, ch, dc, 0, 0, SRCCOPY); EndPaint(h, &ps);
	}
	void send(int c, int a = 0)
	{
		if (c == CLOSE) { int n; { std::lock_guard<std::mutex> l(m); n = V.n; } if (n && !hidden && MessageBoxW(win, T("登録をやめますか? 撮った写真は消えます。前の登録はそのまま残ります。", "Cancel setup? The photos are discarded; the previous registration is kept.").c_str(), T("登録", "Setup").c_str(), MB_YESNO | MB_ICONQUESTION) != IDYES) return; }
		std::lock_guard<std::mutex> l(m); if (c == AREA_DEL) { if (a >= 0 && a < (int)V.areas.size()) V.areas.erase(V.areas.begin() + a); sel = -1; } else if (c == AREA_CLEAR) { V.areas.clear(); sel = -1; } else if (V.edit && c == PICK) { } else if (V.pen.id && (c == PICK || c == DEL || c == MORE || c == TURN)) { } else if (c == PEN_UNDO) { if (!V.pen.undo.empty()) { V.pen.line = V.pen.undo.back(); V.pen.undo.pop_back(); } } else if (c == PEN_FOUND) { if (V.pen.id) V.pen.line = V.pen.found, V.pen.undo.clear(); } else if (c == PEN_BRIGHT) { V.pen.bright = !V.pen.bright; } else if (c == PICK) { V.big = V.big == a ? 0 : a; } else if (c == TURN) { V.turn = (V.turn + 1) & 3; cmds.push_back({0, 0}); for (auto &t : V.tiles) if (V.stage != REVIEW) { t.pic = turned(t.pic, 1); if (!t.big.empty()) t.big = turned(t.big, 1); } } else cmds.push_back({c, a}); dirty = true;
	}
	LRESULT proc(HWND h, UINT msg, WPARAM w, LPARAM l)
	{
		switch (msg) {
		case WM_PAINT: paint(h); return 0; case WM_ERASEBKGND: return 1; case WM_TIMER: if (dirty.exchange(false)) InvalidateRect(h, nullptr, FALSE); return 0; case WM_SIZE: InvalidateRect(h, nullptr, FALSE); return 0;
		case WM_DPICHANGED: { sc = LOWORD(w) / 96.f; for (auto &f : fonts) DeleteObject(f.second); fonts.clear(); RECT *r = (RECT *)l; SetWindowPos(h, nullptr, r->left, r->top, r->right - r->left, r->bottom - r->top, SWP_NOZORDER | SWP_NOACTIVATE); return 0; }
		case WM_GETMINMAXINFO: ((MINMAXINFO *)l)->ptMinTrackSize = {S(900), S(600)}; return 0;
		case WM_LBUTTONDOWN: { POINT p{GET_X_LPARAM(l), GET_Y_LPARAM(l)}; for (size_t i = btns.size(); i-- > 0;) if (PtInRect(&btns[i].r, p)) { if (btns[i].on) send(btns[i].cmd, btns[i].arg); return 0; } if (pen_press(p.x, p.y) || press(p.x, p.y)) { SetCapture(h); InvalidateRect(h, nullptr, FALSE); } return 0; }
		case WM_MOUSEMOVE: { bool pen_; { std::lock_guard<std::mutex> g(m); pen_ = V.pen.id != 0; } ptr = {GET_X_LPARAM(l), GET_Y_LPARAM(l)}; if (pen_) { if (pull) pen_drag(ptr.x, ptr.y); InvalidateRect(h, nullptr, FALSE); return 0; } } if (grab >= 0) { drag(GET_X_LPARAM(l), GET_Y_LPARAM(l)); InvalidateRect(h, nullptr, FALSE); } return 0;
		case WM_LBUTTONUP: if (pull) { pen_drag(GET_X_LPARAM(l), GET_Y_LPARAM(l)); pen_release(); ReleaseCapture(); return 0; } if (grab >= 0) { drag(GET_X_LPARAM(l), GET_Y_LPARAM(l)); release(); ReleaseCapture(); } return 0; case WM_CAPTURECHANGED: if (pull) pen_release(); if (grab >= 0) release(); return 0;
		case WM_SETCURSOR: if (LOWORD(l) == HTCLIENT) { POINT p; GetCursorPos(&p); ScreenToClient(h, &p); bool hit = false; for (auto &b : btns) hit |= b.on && PtInRect(&b.r, p); SetCursor(LoadCursor(nullptr, hit ? IDC_HAND : IDC_ARROW)); return TRUE; } break;
		case WM_MOUSEWHEEL: { std::lock_guard<std::mutex> g(m); if (Pen &p = V.pen; p.id) { const double L = p.z / p.q / 1.3; if (!pull) p.reach = std::clamp(p.reach * std::pow(1.2, GET_WHEEL_DELTA_WPARAM(w) / 120.), L * .02, L * .6); InvalidateRect(h, nullptr, FALSE); return 0; } } scroll = std::clamp(scroll - GET_WHEEL_DELTA_WPARAM(w) * S(90) / 120, 0, maxscroll); InvalidateRect(h, nullptr, FALSE); return 0;
		case WM_KEYDOWN: { if (l & (1 << 30) && w != 'Z') return 0; int big, st, pen_; bool can, ed, did; { std::lock_guard<std::mutex> g(m); pen_ = V.pen.id; did = !V.pen.undo.empty(); big = V.big; st = V.stage; can = V.can; ed = V.edit; } if (pen_) { if (pull) return 0; if (w == VK_RETURN) send(did ? PEN_OK : PEN_OFF); else if (w == VK_ESCAPE) send(PEN_OFF); else if (w == 'Z' && GetKeyState(VK_CONTROL) < 0) send(PEN_UNDO); return 0; } if (ed) { if (w == VK_RETURN || w == VK_ESCAPE) send(EDIT); else if (w == VK_DELETE || w == VK_BACK) send(AREA_DEL, sel); return 0; } if (w == VK_SPACE) send(SHOOT); else if (w == VK_RETURN) { if (can) send(FINISH); } else if (w == VK_DELETE || w == VK_BACK) { if (!st && (big || w == VK_BACK)) send(DEL, big); } else if (w == VK_ESCAPE) { if (big) send(PICK, big); else if (st == REVIEW) send(BACK); } return 0; }
		case WM_CLOSE: send(CLOSE); return 0; case WM_APP: if (IsIconic(h)) ShowWindow(h, SW_RESTORE); SetForegroundWindow(h); return 0; case WM_APP + 1: DestroyWindow(h); return 0; case WM_APP + 2: for (auto &f : fonts) DeleteObject(f.second); fonts.clear(); SetWindowTextW(h, title().c_str()); InvalidateRect(h, nullptr, FALSE); return 0; case WM_DESTROY: PostQuitMessage(0); return 0;
		}
		return DefWindowProcW(h, msg, w, l);
	}
	static LRESULT CALLBACK proc0(HWND h, UINT msg, WPARAM w, LPARAM l) { if (msg == WM_NCCREATE) SetWindowLongPtrW(h, GWLP_USERDATA, (LONG_PTR)((CREATESTRUCTW *)l)->lpCreateParams); auto *s = (Setup *)GetWindowLongPtrW(h, GWLP_USERDATA); return s ? s->proc(h, msg, w, l) : DefWindowProcW(h, msg, w, l); }
	static std::wstring title() { return T("手消し - マウスの登録", "Handcam Eraser - mouse setup"); }
	void window()
	{
		SetThreadDpiAwarenessContext(DPI_AWARENESS_CONTEXT_PER_MONITOR_AWARE_V2); WNDCLASSW c{}; c.lpfnWndProc = proc0; c.hInstance = GetModuleHandleW(nullptr); c.lpszClassName = L"HandcamEraserSetup"; c.hCursor = LoadCursor(nullptr, IDC_ARROW); c.hIcon = LoadIcon(nullptr, IDI_APPLICATION); RegisterClassW(&c); POINT p; GetCursorPos(&p); HMONITOR mo = MonitorFromPoint(p, MONITOR_DEFAULTTOPRIMARY); MONITORINFO mi{sizeof mi}; GetMonitorInfoW(mo, &mi);
		RECT a = mi.rcWork; HWND h = CreateWindowExW(hidden ? WS_EX_NOACTIVATE | WS_EX_TOOLWINDOW : 0, c.lpszClassName, title().c_str(), WS_OVERLAPPEDWINDOW, hidden ? -20000 : a.left + 20, hidden ? 0 : a.top + 20, 1240, 820, nullptr, nullptr, c.hInstance, this); if (!h) return; sc = GetDpiForWindow(h) / 96.f; int w = std::min(S(1240), (int)(a.right - a.left)), ht = std::min(S(820), (int)(a.bottom - a.top)); if (hidden) SetWindowPos(h, nullptr, -20000, 0, w, ht, SWP_NOZORDER | SWP_NOACTIVATE); else SetWindowPos(h, nullptr, a.left + (a.right - a.left - w) / 2, a.top + (a.bottom - a.top - ht) / 2, w, ht, SWP_NOZORDER);
		BOOL dark = TRUE; if (HMODULE d = LoadLibraryW(L"dwmapi.dll")) { if (auto f = (HRESULT(WINAPI *)(HWND, DWORD, LPCVOID, DWORD))GetProcAddress(d, "DwmSetWindowAttribute")) f(h, 20, &dark, sizeof dark); } win = h; ShowWindow(h, hidden ? SW_SHOWNOACTIVATE : SW_SHOW); if (!hidden) SetForegroundWindow(h); SetTimer(h, 1, 50, nullptr); if (quit) DestroyWindow(h); MSG msg; while (GetMessageW(&msg, nullptr, 0, 0) > 0) { TranslateMessage(&msg); DispatchMessageW(&msg); }
		if (dc) DeleteDC(dc); if (bmp) DeleteObject(bmp); dc = nullptr; bmp = nullptr; cvs.release(); for (auto &f : fonts) DeleteObject(f.second); fonts.clear();
	}
};
}
