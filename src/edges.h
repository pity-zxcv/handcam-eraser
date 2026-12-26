// SPDX-License-Identifier: GPL-3.0-or-later
// Place and angle of the mouse from the lines of it that can be seen: its rim, the gaps between the buttons, the wheel.
// Every point of a registered photo votes only if the picture has a line of the same direction there. A finger lying over
// a point takes that vote away but does not pull the result anywhere, so the angle stays right in a hand of any grip.
#pragma once
#include <functional>
#include "track.h"
#include "solid.h"
namespace hc {
struct Edges {
	struct Pt { float x, y, nx, ny; bool in; };
	struct Model { std::vector<Pt> p; V2 at; double th = 0; int n[2] = {}; };
	struct Fit { double s = 0, th = 0; V2 p; int k = -1; double out = 0, in = 0, side = 0; };      // s from both: share of the outline and of the lines inside it that the picture shows
	struct Field { cv::Mat fine, wide; int x0 = 0, y0 = 0; };      // unit gradients, weaker where there is hardly any contrast
	const Solid *so = nullptr;                                     // one solid mouse seen from the place in question, instead of a separate flat model per photo
	std::vector<Model> m; static constexpr double GOOD = .5; static inline double PA = .0004, PD = .00004;
	static cv::Mat unit(const cv::Mat &gx, const cv::Mat &gy) { cv::Mat o(gx.size(), CV_32FC2); for (int y = 0; y < gx.rows; y++) { const float *a = gx.ptr<float>(y), *b = gy.ptr<float>(y); auto *q = o.ptr<cv::Vec2f>(y); for (int x = 0; x < gx.cols; x++) { float k = 1 / std::sqrt(a[x] * a[x] + b[x] * b[x] + 9); q[x] = {a[x] * k, b[x] * k}; } } return o; }
	static void grad(const cv::Mat &g, double s, cv::Mat &gx, cv::Mat &gy) { cv::Mat f; g.convertTo(f, CV_32F); cv::GaussianBlur(f, f, {0, 0}, s); cv::Sobel(f, gx, CV_32F, 1, 0, 3, .125); cv::Sobel(f, gy, CV_32F, 0, 1, 3, .125); }
	static Field field(const cv::Mat &g, V2 p, int rad)                 // p in half work px
	{
		Field f; cv::Rect r = cv::Rect(cvRound(p.x) - rad, cvRound(p.y) - rad, 2 * rad, 2 * rad) & cv::Rect(0, 0, g.cols, g.rows); if (r.width < 60 || r.height < 60) return f;
		// in strips at the same time; each strip sees enough of its neighbours to give the same numbers as in one piece
		constexpr int PARTS = 4, EDGE = 6; f.fine.create(r.size(), CV_32FC2); f.x0 = r.x; f.y0 = r.y; const cv::Mat in = g(r);
		Matcher::each(PARTS, true, [&](size_t i) { const int a = r.height * (int)i / PARTS, b = r.height * ((int)i + 1) / PARTS, u = std::max(0, a - EDGE), v = std::min(r.height, b + EDGE); cv::Mat x, y; grad(in.rowRange(u, v).clone(), 1, x, y); unit(x.rowRange(a - u, b - u), y.rowRange(a - u, b - u)).copyTo(f.fine.rowRange(a, b)); }); return f;
	}
	Model view(V2 p, double th) const
	{
		Model o; o.at = p; o.th = th; const V2 g = so->below(p * 2, so->za), cs = rot(th, {1, 0}); o.p.reserve(so->p.size());
		for (auto &q : so->p) { V2 v = so->see(g + V2{cs.x * q.x - cs.y * q.y, cs.y * q.x + cs.x * q.y}, q.z) * .5 - p; o.p.push_back({(float)v.x, (float)v.y, (float)(cs.x * q.nx - cs.y * q.ny), (float)(cs.y * q.nx + cs.x * q.ny), q.in != 0}); o.n[q.in != 0]++; } return o;
	}
	void init(const Profile &p, const Solid *solid = nullptr)
	{
		so = solid && solid->ready() ? solid : nullptr; m.clear(); if (so) { for (auto &e : p.ex) m.push_back(view({e.ax / 2., e.ay / 2.}, e.th)); return; }
		std::vector<cv::Mat> F;
		for (auto &e : p.ex) {
			Model o; o.at = {e.ax / 2., e.ay / 2.}; o.th = e.th; cv::Mat c(e.img.h, e.img.w, CV_8UC4, (void *)e.img.d.data()), h, g, a, ab, gx, gy, ax, ay; cv::copyMakeBorder(c, c, 0, c.rows & 1, 0, c.cols & 1, cv::BORDER_REPLICATE); cv::resize(c, h, {}, .5, .5, cv::INTER_AREA);
			cv::cvtColor(h, g, cv::COLOR_BGRA2GRAY); cv::extractChannel(h, a, 3); grad(g, 1, gx, gy); grad(a, 1.2, ax, ay); F.push_back(unit(gx, gy)); const double cx = e.cx / 2., cy = e.cy / 2.;
			std::vector<std::vector<cv::Point>> cs; cv::findContours(a > 127, cs, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_NONE); if (!cs.empty()) { auto &C = *std::max_element(cs.begin(), cs.end(), [](auto &u, auto &v) { return u.size() < v.size(); }); for (size_t i = 0; i < C.size(); i += 3) { float u = ax.at<float>(C[i]), v = ay.at<float>(C[i]), l = std::hypot(u, v); if (l > 2 && C[i].x > 1 && C[i].y > 1 && C[i].x < a.cols - 2 && C[i].y < a.rows - 2) o.p.push_back({(float)(C[i].x - cx), (float)(C[i].y - cy), u / l, v / l, false}); } }
			cv::erode(a > 250, ab, cv::Mat::ones(9, 9, CV_8U)); struct Q { float m; int x, y; }; std::vector<Q> q; cv::Mat mag, used = cv::Mat::zeros(a.size(), CV_8U); cv::magnitude(gx, gy, mag);
			for (int y = 3; y < a.rows - 3; y++) for (int x = 3; x < a.cols - 3; x++) if (ab.at<uchar>(y, x) && mag.at<float>(y, x) > 5) { float l = mag.at<float>(y, x); int u = cvRound(gx.at<float>(y, x) / l), v = cvRound(gy.at<float>(y, x) / l); if (mag.at<float>(y + v, x + u) <= l && mag.at<float>(y - v, x - u) <= l) q.push_back({l, x, y}); }
			std::sort(q.begin(), q.end(), [](auto &u, auto &v) { return u.m > v.m; }); int n = 0; for (auto &z : q) { if (used.at<uchar>(z.y, z.x)) continue; cv::rectangle(used, {z.x - 2, z.y - 2}, {z.x + 2, z.y + 2}, 1, -1); o.p.push_back({(float)(z.x - cx), (float)(z.y - cy), gx.at<float>(z.y, z.x) / z.m, gy.at<float>(z.y, z.x) / z.m, true}); if (++n >= 260) break; }
			m.push_back(std::move(o));
		}
		// a line that only one photo has is light or shadow, not part of the mouse
		if (m.size() > 3) for (size_t i = 0; i < m.size(); i++) { std::vector<Pt> keep; for (auto &p0 : m[i].p) { int ok = 0; if (p0.in) for (size_t j = 0; j < m.size(); j++) if (j != i) { Field f; f.fine = F[j]; V2 c{p.ex[j].cx / 2., p.ex[j].cy / 2.}; double d; ok += seen(f.fine, p0, rot(m[j].th - m[i].th, {1, 0}), c, 4, d) > .6; } if (!p0.in || ok * 2 >= (int)m.size() - 1) keep.push_back(p0); } m[i].p = keep; }
		for (auto &o : m) { o.n[0] = o.n[1] = 0; for (auto &q : o.p) o.n[q.in]++; }
	}
	bool ready() const { return !m.empty() && m[0].n[0] > 40; }
	// How well the picture shows this point, looking up to r px along its normal; d = where.
	static double seen(const cv::Mat &F, const Pt &q, V2 cs, V2 c, int r, double &d)
	{
		const double x = cs.x * q.x - cs.y * q.y + c.x, y = cs.y * q.x + cs.x * q.y + c.y, nx = cs.x * q.nx - cs.y * q.ny, ny = cs.y * q.nx + cs.x * q.ny; double best = 0, val = 0; d = 0; double v[32];
		for (int i = -r; i <= r; i++) { double u = x + i * nx, w = y + i * ny; int a = (int)std::floor(u), b = (int)std::floor(w); double &z = v[i + r] = 0; if (a < 0 || b < 0 || a + 1 >= F.cols || b + 1 >= F.rows) continue; const float fx = (float)(u - a), fy = (float)(w - b); const auto *A = F.ptr<cv::Vec2f>(b) + a, *B = F.ptr<cv::Vec2f>(b + 1) + a; cv::Vec2f g = (A[0] * (1 - fx) + A[1] * fx) * (1 - fy) + (B[0] * (1 - fx) + B[1] * fx) * fy; z = g[0] * nx + g[1] * ny; if (!q.in) z = std::abs(z); double k = z * (1 - .35 * i * i / ((r + 1.) * (r + 1.))); if (k > best) best = k, val = z, d = i; }
		int j = (int)d + r; if (best > 0 && j > 0 && j < 2 * r) d += para(v[j - 1], v[j], v[j + 1]); return val;
	}
	double score(const Field &f, int k, V2 p, double th, int r = 1) const { return so ? score(f, view(p, th), p, th, r) : score(f, m[k], p, th, r); }
	double score(const Field &f, const Model &o, V2 p, double th, int r = 1, Fit *parts = nullptr) const { if (f.fine.empty()) return 0; double s[2] = {}, d; V2 cs = rot(th - o.th, {1, 0}), c{p.x - f.x0, p.y - f.y0}; for (auto &q : o.p) { double v = seen(f.fine, q, cs, c, r, d); if (v > .5) s[q.in] += v; } const double a = s[0] / std::max(1, o.n[0]), b = o.n[1] < 15 ? a : s[1] / o.n[1]; if (parts) parts->out = a, parts->in = b; return .5 * a + .5 * b; }
	Fit refine(const Field &f, int k, V2 p, double th, int r = 6) const
	{
		Fit o; o.k = k; o.p = p; o.th = th; if (f.fine.empty()) return o; Model V; struct Row { double a, b, c, d, w; }; std::vector<Row> R;
		for (int it = 0; it < 8; it++) {
			const int rr = std::max(2, cvRound(r * (1 - it / 8.))); R.clear(); if (so) V = view(o.p, o.th); const Model &M = so ? V : m[k]; V2 cs = rot(o.th - M.th, {1, 0}), c{o.p.x - f.x0, o.p.y - f.y0};
			for (auto &q : M.p) { double d, v = seen(f.fine, q, cs, c, rr, d); if (v <= .5) continue; double nx = cs.x * q.nx - cs.y * q.ny, ny = cs.y * q.nx + cs.x * q.ny, x = cs.x * q.x - cs.y * q.y, y = cs.y * q.x + cs.x * q.y; R.push_back({nx, ny, x * ny - y * nx, d, v / std::max(1, M.n[q.in])}); }
			if (R.size() < 25) return o; cv::Vec3d z(0, 0, 0); const double sg = std::max(1., rr / 3.);
			for (int i = 0; i < 4; i++) { cv::Matx33d H = cv::Matx33d::diag({1e-6, 1e-6, 1e-3}); cv::Vec3d g(0, 0, 0); for (auto &q : R) { double e = q.a * z[0] + q.b * z[1] + q.c * z[2] - q.d, w = 1 + e * e / (sg * sg); w = q.w / (w * w); cv::Vec3d J(q.a, q.b, q.c); H += w * (J * J.t()); g += w * q.d * J; } if (!cv::solve(H, g, z, cv::DECOMP_CHOLESKY)) return o; }
			o.p = o.p + V2{z[0], z[1]}; o.th += z[2] / D2R; if (it > 3 && std::abs(z[0]) + std::abs(z[1]) < .05 && std::abs(z[2]) < .0004) break;
		}
		o.s = so ? score(f, view(o.p, o.th), o.p, o.th, 1, &o) : score(f, m[k], o.p, o.th, 1, &o); return o;
	}
	// The part of the outline that has the colour of the mouse on its inner side: edges of fingers and shadows have not.
	using Colour = std::function<double(V2)>;
	double side(const Field &f, const Fit &q, const Colour &mouse) const { const Model o = view(q.p, q.th); double s = 0, d; const V2 c{q.p.x - f.x0, q.p.y - f.y0}; for (auto &e : o.p) if (!e.in) { const double v = seen(f.fine, e, {1, 0}, c, 1, d); if (v > .5) s += v * mouse((q.p + V2{e.x, e.y}) * 2 + V2{e.nx, e.ny} * 9); } return s / std::max(1, o.n[0]); }
	std::vector<int> closest(V2 p, double th, int n) const { std::vector<int> o(m.size()); std::iota(o.begin(), o.end(), 0); auto d = [&](int i) { return std::hypot((p.x - m[i].at.x) / 90, (p.y - m[i].at.y) / 90, (th - m[i].th) / 12); }; std::sort(o.begin(), o.end(), [&](int a, int b) { return d(a) < d(b); }); if ((int)o.size() > n) o.resize(n); return o; }
	// Whole neighbourhood, for when following it from picture to picture does not hold.
	Fit find(Field &f, V2 p, double th, int rad, int span, double pa = PA) const
	{
		Fit best; best.p = p; best.th = th; if (f.fine.empty()) return best; if (f.wide.empty()) cv::GaussianBlur(f.fine, f.wide, {0, 0}, 2.); struct C { double s; int k; V2 p; double th; }; std::vector<C> L; const int st = 6, d = 2 * (rad / st) + 1;
		for (int k : closest(p, th, so ? 1 : 2)) for (int a = -span; a <= span; a += 5) {
			Model V; if (so) V = view(p, th + a); const Model &M = so ? V : m[k]; V2 cs = rot(th + a - M.th, {1, 0}); std::vector<float> S(d * d * 2, 0.f); int n[2] = {};
			for (size_t i = 0; i < M.p.size(); i += 3) {
				const Pt &q = M.p[i]; n[q.in]++; const float nx = (float)(cs.x * q.nx - cs.y * q.ny), ny = (float)(cs.y * q.nx + cs.x * q.ny); const double X = cs.x * q.x - cs.y * q.y + p.x - f.x0 - rad / st * st, Y = cs.y * q.x + cs.x * q.y + p.y - f.y0 - rad / st * st; float *o = &S[q.in ? d * d : 0];
				for (int j = 0; j < d; j++) for (int l = 0; l < d; l++) { float b = 0; for (int e = -3; e <= 3; e += 3) { int u = cvRound(X + l * st + e * nx), v = cvRound(Y + j * st + e * ny); if (u < 0 || v < 0 || u >= f.wide.cols || v >= f.wide.rows) continue; auto &g = f.wide.at<cv::Vec2f>(v, u); float z = g[0] * nx + g[1] * ny; if (!q.in) z = std::abs(z); b = std::max(b, z); } o[j * d + l] += b; }
			}
			for (int j = 0; j < d; j++) for (int l = 0; l < d; l++) { double s = S[j * d + l] / std::max(1, n[0]); if (n[1] > 4) s = .5 * s + .5 * S[d * d + j * d + l] / n[1]; L.push_back({s, k, {p.x + (l - d / 2) * st, p.y + (j - d / 2) * st}, th + a}); }
		}
		std::sort(L.begin(), L.end(), [](auto &a, auto &b) { return a.s > b.s; }); std::vector<C> S; for (auto &c : L) { bool dup = false; for (auto &o : S) dup |= std::abs(o.th - c.th) < 6 && len(o.p - c.p) < 9; if (!dup) S.push_back(c); if (S.size() >= 5) break; }
		double top = -1; for (auto &c : S) { Fit q = refine(f, c.k, c.p, c.th); double v = q.s - pa * (q.th - th) * (q.th - th) - PD * len(q.p - p); if (v > top) top = v, best = q; } return best;
	}
};
// The round front of a mouse fits nearly as well when it is turned by ten degrees, above all under fingers. So a few angles are followed side by side,
// and the one with the most natural way through all pictures so far wins, not the one that happens to fit best in this picture.
struct Rivals {
	struct R { Edges::Fit f; double cost = 0; }; std::vector<R> v; V2 sum; double counts = 0; int gap = 0, tick = 0; double shown = 0;
	static constexpr double GAIN = 30, SIDE = 2, TURN = 1, CAP = 40, STILL = .2, FLY = 7; static constexpr size_t KEEP = 7;      // FLY in half work px
	void reset() { v.clear(); sum = {}; counts = 0; gap = 0; }
	void pass(V2 move, double n) { sum = sum + move; counts += n; if (++gap > 12) reset(); }      // move = way by the counts in half work px, in the axes of the mouse; call once per picture
	// b = what was found so far, w = sensor seen from the anchor (half px), air = way that hand and mouse were seen to go without counts
	Edges::Fit pick(const Edges &E, const Edges::Field &F, const Edges::Fit &b, V2 w, V2 air, bool all, const Edges::Colour &mouse)
	{
		std::vector<Edges::Fit> S, O; for (auto &r : v) { Edges::Fit s = r.f; s.p = s.p + rot(s.th, sum) + (counts < 2 ? air : V2{}); if (len(s.p - b.p) < 40 && !(len(s.p - b.p) < 1.5 && std::abs(s.th - b.th) < 1.5)) S.push_back(s); }
		const bool weak = b.s < .6; if (all || v.empty() || weak) for (double a : {-7., 7., -14., 14., -21., 21.}) { if (std::abs(a) > 20 && !weak) continue; Edges::Fit s = b; s.th += a; bool close = false; for (auto &o : S) close |= std::abs(o.th - s.th) < 3 && len(o.p - s.p) < 8; if (!close) S.push_back(s); }
		O.resize(S.size()); Matcher::each(S.size(), S.size() > 1, [&](size_t i) { O[i] = E.refine(F, b.k, S[i].p, S[i].th, 7); if (mouse) O[i].side = E.side(F, O[i], mouse); }); std::vector<R> n{{b, 0}}; if (mouse) n[0].f.side = E.side(F, b, mouse); for (auto &o : O) { bool dup = o.s < .35 || std::abs(o.th) > 60 || len(o.p - b.p) > 6; for (auto &q : n) dup |= len(q.f.p - o.p) < 1 && std::abs(q.f.th - o.th) < 1; if (!dup) n.push_back({o, 0}); }
		const double sp = 2 * len(sum), g = std::sqrt((double)std::max(1, gap)); const bool moving = counts > 40 || sp > 4 || len(air) > 2; double lo = 1e9;
		for (auto &q : n) {
			double e = 1e9; for (auto &r : v) { const V2 to = r.f.p + rot((r.f.th + q.f.th) / 2, sum) + rot(q.f.th, w) - rot(r.f.th, w); const double d = len(q.f.p - to) / ((counts >= 2 ? .75 + .04 * sp : FLY) * g), t = (q.f.th - r.f.th) / ((TURN + .03 * sp + (counts < 2 && moving ? .8 : 0)) * g); e = std::min(e, r.cost + 2 * std::log1p(d * d) + CAP * (1 - std::exp(-.5 * t * t / CAP))); }
			q.cost = (v.empty() ? 0 : e) + GAIN * (moving ? 1 : STILL) * (1 + SIDE - .5 * q.f.out - .5 * q.f.in - SIDE * q.f.side); lo = std::min(lo, q.cost);
		}
		for (auto &q : n) q.cost -= lo;
		// Two angles are often equally good: stay with the one shown until another is clearly better.
		constexpr double EDGE = 3; int stay = -1; if (!v.empty()) for (size_t i = 0; i < n.size(); i++) { const double d = std::abs(n[i].f.th - shown); if (n[i].cost < EDGE && d < 2.5 + .1 * sp && (stay < 0 || d < std::abs(n[stay].f.th - shown))) stay = (int)i; } const Edges::Fit out = stay >= 0 ? n[stay].f : std::min_element(n.begin(), n.end(), [](auto &a, auto &b) { return a.cost < b.cost; })->f; shown = out.th;
		std::sort(n.begin(), n.end(), [](auto &a, auto &b) { return a.cost < b.cost; }); if (n.size() > KEEP) n.resize(KEEP); while (n.size() > 1 && n.back().cost > 60) n.pop_back(); v = n; sum = {}; counts = 0; gap = 0; tick++; return out;
	}
};
// The follower's own result, put right by the visible lines of the mouse.
struct Lines {
	Edges E; Rivals riv; std::function<Edges::Colour(const Frame &)> colours; double level = 0; int low = 0, tick = 0; double seen_t = 0; static constexpr double FAR0 = 1.35; bool on = true; Edges::Fit last;
	void init(const Profile &p, const Solid *so = nullptr) { E.init(p, so); level = 0; low = 0; riv.reset(); }
	cv::Mat plate, off;      // empty pad in half work px; where nothing is ever searched
	void pad(const Matcher &m) { cv::cvtColor(m.plate, plate, cv::COLOR_BGR2GRAY); cv::resize(plate, plate, {}, .5, .5, cv::INTER_AREA); off = m.mask; }
	// Whole picture at once: directions of all lines that the empty pad does not have, evened out and thinned, laid under the turned models.
	bool everywhere(const cv::Mat &g, Meas &q) const
	{
		constexpr int S = 4; cv::Mat gx, gy, d, big; Edges::grad(g, 1, gx, gy); cv::Mat u = Edges::unit(gx, gy), t(u.size(), CV_32FC2); double k = cv::mean(g)[0] / std::max(1., cv::mean(plate)[0]); cv::Mat pl; plate.convertTo(pl, CV_8U, std::clamp(k, .7, 1.4)); cv::absdiff(g, pl, d); d = d > 22; d.setTo(0, off); cv::boxFilter(d, d, CV_8U, {5, 5}); d = d > 150; cv::dilate(d, big, cv::Mat::ones(9, 9, CV_8U));
		for (int y = 0; y < t.rows; y++) for (int x = 0; x < t.cols; x++) { auto v = u.at<cv::Vec2f>(y, x); t.at<cv::Vec2f>(y, x) = big.at<uchar>(y, x) ? cv::Vec2f(v[0] * v[0] - v[1] * v[1], 2 * v[0] * v[1]) : cv::Vec2f(0, 0); }
		cv::Mat f, c; cv::GaussianBlur(t, f, {0, 0}, 3.5); cv::resize(f, f, {}, 1. / S, 1. / S, cv::INTER_NEAREST); cv::resize(d, c, {}, 1. / S, 1. / S, cv::INTER_AREA); struct C { double s; V2 p; double th; }; std::vector<C> L; std::vector<int> ks; for (double x : {-25., 0., 25.}) { int b = 0; for (size_t i = 0; i < E.m.size(); i++) if (std::abs(E.m[i].th - x) < std::abs(E.m[b].th - x)) b = (int)i; if (std::find(ks.begin(), ks.end(), b) == ks.end()) ks.push_back(b); }
		for (int a = -48; a <= 48; a += 8) {
			int b = ks[0]; for (int i : ks) if (std::abs(E.m[i].th - a) < std::abs(E.m[b].th - a)) b = i; const auto &M = E.m[b]; V2 cs = rot(a - M.th, {1, 0}), mid; struct P { int x, y; float u, v; }; std::vector<P> R; int n = 0;
			for (auto &p : M.p) if (!p.in) { mid = mid + V2{p.x, p.y}; n++; } mid = mid * (1. / std::max(1, n)); mid = V2{cs.x * mid.x - cs.y * mid.y, cs.y * mid.x + cs.x * mid.y} * (1. / S);
			for (size_t i = 0; i < M.p.size(); i += 4) { auto &p = M.p[i]; double nx = cs.x * p.nx - cs.y * p.ny, ny = cs.y * p.nx + cs.x * p.ny; R.push_back({cvRound((cs.x * p.x - cs.y * p.y) / S), cvRound((cs.y * p.x + cs.x * p.y) / S), (float)(nx * nx - ny * ny), (float)(2 * nx * ny)}); }
			for (int y = 2; y < f.rows - 2; y += 2) for (int x = 2; x < f.cols - 2; x += 2) { int mx = x + cvRound(mid.x), my = y + cvRound(mid.y); if (mx < 0 || my < 0 || mx >= c.cols || my >= c.rows || c.at<uchar>(my, mx) < 60) continue; float s = 0; for (auto &r : R) { int X = x + r.x, Y = y + r.y; if (X < 0 || Y < 0 || X >= f.cols || Y >= f.rows) continue; auto &v = f.at<cv::Vec2f>(Y, X); s += std::max(0.f, v[0] * r.u + v[1] * r.v); } L.push_back({s / R.size(), {x * (double)S, y * (double)S}, (double)a}); }
		}
		std::sort(L.begin(), L.end(), [](auto &a, auto &b) { return a.s > b.s; }); std::vector<C> Z; for (auto &x : L) { bool dup = false; for (auto &o : Z) dup |= std::abs(o.th - x.th) < 12 && len(o.p - x.p) < 24; if (!dup) Z.push_back(x); if (Z.size() >= 12) break; }
		Edges::Fit top; for (auto &z : Z) { auto F = Edges::field(g, z.p, 290); auto b = E.find(F, z.p, z.th, 12, 5); if (b.s > top.s) top = b; } if (getenv("LINES_DBG")) fprintf(stderr, "everywhere %.2f at %.0f %.0f %.0f\n", top.s, top.p.x, top.p.y, top.th);
		if (top.s < Edges::GOOD + .04) return false; q.s = top.s; q.x = 2 * top.p.x; q.y = 2 * top.p.y; q.th = top.th; q.k = top.k; return true;
	}
	double th0 = 0; bool had = false;      // angle in the picture before
	void put(Follower &T, Meas &q, const Edges::Fit &b, bool was)
	{
		q.line = true; level += (level ? .03 : 1) * (b.s - level); low = 0; q.x = 2 * b.p.x; q.y = 2 * b.p.y; q.th = b.th; q.k = b.k; q.s = std::max(was ? q.s : 0, .62 + .5 * (b.s - Edges::GOOD)); if (!was) q.state = 0;
		T.om = had ? std::clamp(q.th - th0, -6., 6.) : 0; T.have = true; if (len(V2{q.x, q.y} - T.guess) > 120) { T.counted = false; T.om = 0; T.air = {}; } T.x = {q.x, q.y}; T.th = q.th; T.miss = T.soft = 0; T.lead = T.along = 0; T.ban = {-1e9, -1e9};
	}
	Edges::Fit choose(Follower &T, const Frame &f, const Edges::Field &F, const Edges::Fit &b)
	{
		if (!E.so || b.s < .4) return b; const bool all = riv.v.size() < 2 ? riv.tick % 3 == 0 || b.s < .6 : riv.tick % 3 == 0; const Edges::Fit o = riv.pick(E, F, b, V2{T.w[0], T.w[1]} * .5, T.seen_air() * .5, T.behind < 2 && all, colours ? colours(f) : nullptr); return o.s > .75 * b.s ? o : b;
	}
	Meas step(Follower &T, const cv::Mat &g, const std::shared_ptr<Frame> &f, V2 dc)
	{
		const double far_ = seen_t > 0 && f->t > seen_t ? std::clamp((f->t - seen_t) * 60 > FAR0 ? (f->t - seen_t) * 60 : 1., 1., 2.) : 1; seen_t = f->t;      // a slow camera sees longer ways between pictures, not blurrier ones
		last = {}; th0 = T.th; had = T.have && T.miss == 0; Meas q; if (!on || !E.ready()) { q = T.follow(g, f, dc); T.teach(f, q); return q; }
		riv.pass(T.move(dc) * .5, std::abs(dc.x) + std::abs(dc.y)); tick++; const double need = std::max(Edges::GOOD, .8 * level); Edges::Fit b; auto take = [&](const Edges::Fit &o) { if (o.s > b.s) b = o; }; double sp = 0;
		if (T.have && T.miss <= 20) {      // mostly it is where the counts say
			T.ahead(g, f->t, dc); sp = len(T.guess - T.x); const V2 p0 = T.guess * .5; if (sp <= 45 * far_) {
				auto F = Edges::field(g, p0, 290); for (int k : E.closest(p0, T.guess_th, E.so ? 1 : 2)) take(E.refine(F, k, p0, T.guess_th));
				if (T.behind < 1 && sp < 25 * far_ && (b.s < need ? low < 4 || tick % 4 == 0 : b.s < .93 * level && tick % 15 == 0)) take(E.find(F, p0, T.guess_th, 24, 30));
				if (b.s >= need) { b = choose(T, *f, F, b); T.accept(dc); put(T, q, b, false); last = b; T.teach(f, q); return q; }
			}
		}
		T.stale = false; q = T.follow(g, f, dc); sp = len(T.flow);
		if (T.stale && q.state != 1 && q.state != 2) { const V2 p{q.x / 2, q.y / 2}; auto F = Edges::field(g, p, 400); take(E.find(F, p, q.th, 110, 20)); if (b.s >= Edges::GOOD) { b = choose(T, *f, F, b); put(T, q, b, false); last = b; T.teach(f, q); return q; } } if (sp > 45 * far_ || (q.state == 1 || q.state == 2)) return q;
		const V2 p1{q.x / 2, q.y / 2}; if (len(p1 - T.guess * .5) > 4 || std::abs(q.th - T.guess_th) > 4) { auto F = Edges::field(g, p1, 290); for (int k : E.closest(p1, q.th, E.so ? 1 : 2)) take(E.refine(F, k, p1, q.th)); if (b.s < need && T.behind < 1 && sp < 25 * far_ && (low < 4 || tick % 4 == 0)) take(E.find(F, p1, q.th, 24, 30)); }
		// only its colour is known, and its angle hardly: try all of them
		if (E.so && q.state == 4 && b.s < need && T.behind < 1 && sp < 25 && (level == 0 || low > 2) && tick % 3 == 0) { auto F = Edges::field(g, p1, 380); Edges::Fit o = E.find(F, p1, 0, 72, 50, 0); if (o.s >= Edges::GOOD + .04) { put(T, q, o, false); last = o; T.teach(f, q); return q; } }
		last = b; if (b.s >= Edges::GOOD && (b.s >= .72 * level || low > 20)) { b = choose(T, *f, Edges::field(g, b.p, 290), b); last = b; put(T, q, b, q.state == 0 || q.state == 3); T.teach(f, q); } else { if (sp < 12) low++; if (level == 0) T.teach(f, q); } return q;
	}
};
}
