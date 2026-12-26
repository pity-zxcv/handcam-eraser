// SPDX-License-Identifier: GPL-3.0-or-later
// Guided registration. The user removes the mouse, then rests it at several places; everything else is automatic:
//   empty pad -> still photos -> rough mutual alignment -> size and direction -> fine alignment -> outline -> shadows.
// The outline is found from all photos together: the pad artwork shows through shadows but not through the mouse,
// and one closed curve plus one height coefficient per angle has to explain every photo.
#pragma once
#include "segment.h"
#include "stiff.h"
#include "words.h"
#include <functional>
namespace hc {
using cv::Mat;
struct Shot { Mat img, mask, one; V2 c; double area = 0; Cut cut; int id = 0; bool moving = false, touch = false; };     // BGR photo, changed area at small scale, centre in source px; one: only the thing that was put down; the mouse as the network sees it
constexpr int NA = 180, NU = 160;                           // outline: angles, radii

// Outline: edge strength that counts half; pull towards a plain mouse shape; how far the height of the mouse may shift its outline (1/1000 per 1/100 of the size), and a pull towards none
constexpr float SAT = .05f, BOX = 1, GMIN = -60, GMAX = 10, KEEP0 = 2, OWNK = 2.5f, RAT = .2f, SEG = .04f;      // SEG: weight of the network's inside and outside; OWNK: a faint edge of the mouse itself is enough; RAT: mice are about 1.85 times as long as wide
inline float SEGW = SEG, FINE = 1; constexpr double SLIP = 8;      // FINE: how freely the outline of the network is moved to the nearest edge; SLIP: in 1/100 of the size, how far a photo may differ from the common shape
struct Builder {
	Mat plate; std::vector<Shot> shots; Mat quad; int forward = 0; std::string err; std::vector<int> used; std::vector<std::vector<cv::Point2f>> rims; bool debug = false; double iou_ref = 0;   // quad: 255 = pass-through, source size
	std::function<void(const char *, const Mat &)> hook = [](const char *, const Mat &) {};
	struct Pose3 { V2 p; double a = 0, s = 0; };
	static Mat logf(const Mat &m, double sig) { Mat f; m.convertTo(f, CV_32F); cv::GaussianBlur(f, f, {}, sig); f += cv::Scalar::all(6); cv::log(f, f); return f; }
	static void grad(const Mat &a, const Mat &p, Mat &gx, Mat &gy) { Mat d = a - p; cv::Sobel(d, gx, CV_32F, 1, 0, 3, .125); cv::Sobel(d, gy, CV_32F, 0, 1, 3, .125); }
	static Mat strength(const Mat &gx, const Mat &gy)
	{
		Mat o(gx.size(), CV_32F); for (int y = 0; y < gx.rows; y++) for (int x = 0; x < gx.cols; x++) { auto a = gx.at<cv::Vec3f>(y, x), b = gy.at<cv::Vec3f>(y, x); float m = 0; for (int c = 0; c < 3; c++) m = std::max(m, a[c] * a[c] + b[c] * b[c]); m = std::sqrt(m); o.at<float>(y, x) = m / (m + .02f); } return o;
	}
	static cv::Vec3f ratio(const Mat &im, const Mat &pl, const Mat &changed)
	{
		Mat a, b; cv::resize(im, a, changed.size(), 0, 0, cv::INTER_AREA); cv::resize(pl, b, changed.size(), 0, 0, cv::INTER_AREA); std::vector<float> v[3];
		for (int y = 0; y < a.rows; y++) for (int x = 0; x < a.cols; x++) if (!changed.at<uchar>(y, x)) { auto p = a.at<cv::Vec3b>(y, x), q = b.at<cv::Vec3b>(y, x); for (int c = 0; c < 3; c++) if (q[c] > 20 && q[c] < 245) v[c].push_back((float)p[c] / q[c]); }
		cv::Vec3f o(1, 1, 1); for (int c = 0; c < 3; c++) if (v[c].size() > 50) o[c] = std::clamp(Matcher::med(v[c]), .7f, 1.4f); return o;
	}
	static Mat around(const Mat &m, V2 c, double a, int half) { Mat o; cv::warpAffine(m, o, Matcher::affine(c, a, {(double)half, (double)half}), {2 * half + 1, 2 * half + 1}); return o; }

	// ---- closed smooth path that maximises cost (angles x radii)
	static std::vector<int> ring(const Mat &cost, float lam, int mxs)
	{
		int n = cost.rows, m = cost.cols, N = 3 * n; Mat D(N, m, CV_32F), B(N, m, CV_32S, cv::Scalar(0)); cost.row(0).copyTo(D.row(0));
		for (int i = 1; i < N; i++) { const float *c = cost.ptr<float>(i % n), *p = D.ptr<float>(i - 1); float *d = D.ptr<float>(i); int *b = B.ptr<int>(i); for (int j = 0; j < m; j++) { float v = -1e30f; int w = j; for (int s = -mxs; s <= mxs; s++) { int q = j + s; if (q < 0 || q >= m) continue; float z = p[q] - lam * s * s; if (z > v) { v = z; w = q; } } d[j] = v + c[j]; b[j] = w; } }
		std::vector<int> r(N); const float *e = D.ptr<float>(N - 1); r[N - 1] = (int)(std::max_element(e, e + m) - e); for (int i = N - 1; i > 0; i--) r[i - 1] = B.at<int>(i, r[i]); return {r.begin() + n, r.begin() + 2 * n};
	}
	template<class T> static std::vector<double> low(const std::vector<T> &v, int h)
	{
		int n = (int)v.size(); std::vector<double> o(n, 0.); for (int k = 0; k < h; k++) { double a = 0, b = 0; for (int i = 0; i < n; i++) { double t = 2 * CV_PI * k * i / n; a += v[i] * cos(t); b += v[i] * sin(t); } double q = (k ? 2. : 1.) / n; for (int i = 0; i < n; i++) { double t = 2 * CV_PI * k * i / n; o[i] += q * (a * cos(t) + b * sin(t)); } } return o;
	}
	struct Base { double R[NA], nx[NA], ny[NA]; void set(double hw, double hl) { const double p = 2.6; for (int i = 0; i < NA; i++) { double t = 2 * CV_PI * i / NA, c = cos(t), s = sin(t); R[i] = std::pow(std::pow(std::abs(c / hw), p) + std::pow(std::abs(s / hl), p), -1 / p); double x = std::copysign(std::pow(std::abs(c * R[i] / hw), p - 1) / hw, c), y = std::copysign(std::pow(std::abs(s * R[i] / hl), p - 1) / hl, s), q = std::hypot(x, y); nx[i] = x / q; ny[i] = y / q; } } };

	bool build(Profile &P, int retry = 2)
	{
		if (shots.size() < 3) { err = "写真が足りません。もう少し多くの場所に置いてください / Not enough photos: rest the mouse at more places"; return false; }
		// ---- 1. rough alignment at a scale where the mouse is about 170 px long
		std::vector<double> ar; for (auto &s : shots) ar.push_back(s.area); std::nth_element(ar.begin(), ar.begin() + ar.size() / 2, ar.end()); double s1 = std::min(1., 135 / std::sqrt(ar[ar.size() / 2]));
		int cuts = 0; for (auto &s : shots) cuts += s.cut.ok; const bool net = cuts >= 3;      // the network has found the mouse: places, directions and size are known
		if (net) { std::vector<Shot> k; std::vector<float> a; for (auto &s : shots) if (s.cut.ok) { k.push_back(s); a.push_back((float)std::sqrt(s.cut.hw * s.cut.hl)); } float m = Matcher::med(a); shots.clear(); for (auto &s : k) if (s.cut.hand || std::abs(std::log(std::sqrt(s.cut.hw * s.cut.hl) / m)) < .18) shots.push_back(s); if (shots.size() < 3) { err = "写真ごとにマウスの大きさが違って見えます。手や影が入った写真を消して撮り直してください / The mouse looks different in size in each photo: delete the ones with a hand or hard shadow"; return false; } s1 = std::min(1., 85. / m * .7); }
		else { std::vector<Shot> k; for (auto &s : shots) if (s.area < 4 * ar[ar.size() / 2] && s.area > .25 * ar[ar.size() / 2]) k.push_back(s); shots = k; }
		int n = (int)shots.size(); std::vector<cv::Vec3f> gain(n); std::vector<Mat> img(n), e(n), gray(n); Mat ps, lp; cv::resize(plate, ps, {}, s1, s1, cv::INTER_AREA); lp = logf(ps, 1);
		Matcher::each(n, true, [&](size_t i) { gain[i] = ratio(shots[i].img, plate, shots[i].mask); shots[i].img.convertTo(img[i], CV_32F); cv::multiply(img[i], cv::Scalar(1 / gain[i][0], 1 / gain[i][1], 1 / gain[i][2]), img[i]); img[i].convertTo(img[i], CV_8U); Mat s, gx, gy; cv::resize(img[i], s, {}, s1, s1, cv::INTER_AREA); cv::cvtColor(s, gray[i], cv::COLOR_BGR2GRAY); Mat ls = logf(s, 1), own; grad(ls, lp, gx, gy); e[i] = strength(gx, gy); grad(ls, Mat::zeros(ls.size(), ls.type()), gx, gy); gx *= OWNK; gy *= OWNK; own = strength(gx, gy); e[i] = cv::min(e[i], own);   /* an edge of the mouse is new and really there: lines of the pad that it hides are not there, those in its shadow are not new */ { Mat b; cv::GaussianBlur(e[i], b, {}, 4); e[i] = cv::max(e[i] - b, 0); cv::GaussianBlur(e[i], e[i], {}, 1.2); }   /* thin lines only: the soft rim of a shadow must not steer */ if (!quad.empty()) { Mat q; cv::resize(quad, q, e[i].size(), 0, 0, cv::INTER_NEAREST); cv::dilate(q, q, Mat::ones(7, 7, CV_8U)); e[i].setTo(0, q); } });
		const int HT = 100, HS = 165; std::vector<Pose3> pose(n);
		auto align = [&](const Mat &t, std::vector<Pose3> &o, int step, int span) {
			auto was = o; o.assign(n, {}); Matcher::each(n, true, [&](size_t k) { V2 c = shots[k].c * s1; int mid = span < 60 ? cvRound(was[k].a) : 0; for (int a = mid - span; a <= mid + span; a += step) { Mat q = around(e[k], c, a, HS), r; cv::matchTemplate(q, t, r, cv::TM_CCOEFF_NORMED); double v; cv::Point l; cv::minMaxLoc(r, nullptr, &v, nullptr, &l); if (v > o[k].s) { o[k].s = v; o[k].a = a; o[k].p = c + rot(a, {l.x + HT - HS + 0., l.y + HT - HS + 0.}); } } });
			double s = 0; for (auto &x : o) s += std::min(x.s, .6); return s;
		};
		auto usable = [&] { std::vector<float> v; for (auto &x : pose) v.push_back((float)x.s); float m = Matcher::med(v); std::vector<int> o; for (int k = 0; k < n; k++) if (pose[k].s > .6 * m) o.push_back(k); return o; };
		std::vector<int> ord(n); std::iota(ord.begin(), ord.end(), 0); V2 mid{plate.cols / 2., plate.rows / 2.}; std::sort(ord.begin(), ord.end(), [&](int a, int b) { return len(shots[a].c - mid) < len(shots[b].c - mid); }); double best = -1; std::vector<Pose3> q;
		if (net) { double x = 0, y = 0; for (auto &s : shots) x += cos(2 * s.cut.ang * D2R), y += sin(2 * s.cut.ang * D2R); double main = std::atan2(y, x) / D2R / 2; for (int k = 0; k < n; k++) pose[k] = {shots[k].cut.c * s1, main + std::remainder(shots[k].cut.ang - main, 180), 1}; }      // nobody turns the mouse around between photos
		else for (int i = 0; i < std::min(n, 4); i++) { double s = align(around(e[ord[i]], shots[ord[i]].c * s1, 0, HT), q, 5, 60); if (s > best) { best = s; pose = q; } }
		auto mean = [&](const std::vector<Mat> &v, int h) { Mat a = Mat::zeros(2 * h + 1, 2 * h + 1, CV_32F); auto u = usable(); for (int k : u) { Mat t, r = around(v[k], pose[k].p, pose[k].a, h); r.convertTo(t, CV_32F); if (v[k].type() == CV_32F) cv::sqrt(t, t); a += t / (double)u.size(); } if (v[0].type() == CV_32F) a = a.mul(a); return a; };
		if (!net) align(mean(e, HT), pose, 4, 60); if (!net) for (int i = 0; i < 2; i++) align(mean(e, HT), pose, 2, 8);
		// ---- 2. size and direction: rounded box whose rim carries the common edge
		const int HM = 155; Mat M = mean(e, HM); { cv::GaussianBlur(M, M, {}, 2); std::vector<float> v(M.begin<float>(), M.end<float>()); std::nth_element(v.begin(), v.begin() + v.size() * 985 / 1000, v.end()); M /= v[v.size() * 985 / 1000] + 1e-9; M = cv::min(M, 1); cv::sqrt(M, M); }  /* every part of the rim counts about the same */ struct Box { double x = 0, y = 0, hw = 42, r = 1.9, a = 0, s = -1; } bx; Base bs;
		auto score = [&](Box &b) { bs.set(b.hw, b.hw * b.r); double in = 0, out = 0; int m = 0; for (int i = 0; i < NA; i += 5, m++) { double t = 2 * CV_PI * i / NA; for (int j = 0; j < 2; j++) { double R = bs.R[i] * (j ? 1.18 : 1); V2 p = rot(b.a, {cos(t) * R, sin(t) * R}); int x = cvRound(p.x + b.x) + HM, y = cvRound(p.y + b.y) + HM; float v = x < 0 || y < 0 || x >= M.cols || y >= M.rows ? 0 : M.at<float>(y, x); (j ? out : in) += v; } } b.s = (in - .5 * out) / m + .0015 * (b.hw * b.r - 80) - RAT * (b.r - 1.85) * (b.r - 1.85); };
		if (net) { std::vector<float> a, b; for (auto &s : shots) { a.push_back((float)(s.cut.hw * s1)); b.push_back((float)(s.cut.hl / s.cut.hw)); } bx.hw = Matcher::med(a); bx.r = Matcher::med(b); bx.s = 1; }
		else for (double a = -90; a < 90; a += 10) for (double hw = 26; hw < 66; hw += 4) for (double r = 1.4; r < 2.35; r += .15) for (int x = -42; x <= 42; x += 3) for (int y = -42; y <= 42; y += 3) { Box b{(double)x, (double)y, hw, r, a}; if ((x + y) & 1) continue; score(b); if (b.s > bx.s) bx = b; }
		if (!net) for (double st = 1; st > .2; st *= .6) for (int it = 0; it < 12; it++) { Box o = bx; for (int j = 0; j < 10; j++) { Box b = o; double d = (j & 1 ? 1 : -1) * st; (j < 2 ? b.x : j < 4 ? b.y : j < 6 ? b.hw : j < 8 ? b.r : b.a) += j < 6 ? d * 2 : j < 8 ? d * .05 : d * 4; if (b.r < 1.2 || b.r > 2.6) continue; score(b); if (b.s > bx.s) bx = b; } if (o.s == bx.s) break; }
		if (debug) { Mat v, c; cv::resize(M, v, {}, 3, 3, cv::INTER_CUBIC); v.convertTo(v, CV_8U, 255); cv::cvtColor(v, c, cv::COLOR_GRAY2BGR); bs.set(bx.hw, bx.hw * bx.r); for (int i = 0; i < NA; i++) { double t = 2 * CV_PI * i / NA; V2 p = rot(bx.a, {cos(t) * bs.R[i], sin(t) * bs.R[i]}); cv::circle(c, {cvRound((p.x + bx.x + HM) * 3), cvRound((p.y + bx.y + HM) * 3)}, 2, {0, 0, 255}, -1); } Mat g = mean(gray, HM); cv::resize(g, g, c.size()); g.convertTo(g, CV_8U); cv::cvtColor(g, g, cv::COLOR_GRAY2BGR); cv::hconcat(c, g, c); hook("rough", c); }
		// the end with the wheel and button gaps is the front
		double front[2] = {}; { Mat g = mean(gray, HM), g8; g.convertTo(g8, CV_8U); Mat h, t, el = Mat::ones(9, 9, CV_8U); cv::morphologyEx(g8, h, cv::MORPH_BLACKHAT, el); cv::morphologyEx(g8, t, cv::MORPH_TOPHAT, el); h = h + t; for (int y = 0; y < h.rows; y++) for (int x = 0; x < h.cols; x++) { V2 p = rot(-bx.a, {x - HM - bx.x, y - HM - bx.y}); double u = p.x / bx.hw, v = p.y / (bx.hw * bx.r); if (std::abs(u) < .6 && std::abs(v) < .85 && std::abs(v) > .1) front[v > 0] += h.at<uchar>(y, x); } }
		double sx = 0, sy = 0; for (int k : usable()) { sx += cos((pose[k].a + bx.a) * D2R); sy += sin((pose[k].a + bx.a) * D2R); } double main = std::atan2(sy, sx) / D2R; bool flip = front[1] > front[0]; if (forward) { double d = std::remainder(main - 90 * (forward - 1), 360); flip = std::abs(d) > 90; } if (flip) { bx.a += 180; main += 180; }
		int turn = ((int)std::lround(main / 90) % 4 + 4) % 4; double S = 115 / bx.hw * s1; const double L = 230 * bx.r;                    // work px per source px
		if (debug) printf("rough: scale %.3f box %.1f,%.1f hw %.1f ratio %.2f angle %.0f score %.3f front %.0f/%.0f turn %d work scale %.3f\n", s1, bx.x, bx.y, bx.hw, bx.r, bx.a, bx.s, front[0], front[1], turn, S);
		if (std::max(plate.cols, plate.rows) * S > 6000 || S < .2) { err = "マウスが小さすぎるか大きすぎて写っています / The mouse appears too small or too large in the picture"; return false; }
		cv::Matx22d R = turn == 0 ? cv::Matx22d(1, 0, 0, 1) : turn == 1 ? cv::Matx22d(0, 1, -1, 0) : turn == 2 ? cv::Matx22d(-1, 0, 0, -1) : cv::Matx22d(0, -1, 1, 0); int w = plate.cols, h = plate.rows; R *= S; double ox = -std::min({0., R(0, 0) * w, R(0, 1) * h}), oy = -std::min({0., R(1, 0) * w, R(1, 1) * h});
		cv::Matx23d F(R(0, 0), R(0, 1), ox, R(1, 0), R(1, 1), oy), I; cv::invertAffineTransform(F, I); memcpy(P.M, F.val, sizeof P.M); P.src_w = w; P.src_h = h; P.W = (uint32_t)(((turn & 1) ? h : w) * S) & ~3u; P.H = (uint32_t)(((turn & 1) ? w : h) * S) & ~3u;
		auto to_work = [&](const Mat &m, cv::Rect r, int fl, int border) { Mat o; cv::Matx23d q(I(0, 0), I(0, 1), I(0, 0) * (r.x + .5) + I(0, 1) * (r.y + .5) + I(0, 2) - .5, I(1, 0), I(1, 1), I(1, 0) * (r.x + .5) + I(1, 1) * (r.y + .5) + I(1, 2) - .5); cv::warpAffine(m, o, q, r.size(), fl | cv::WARP_INVERSE_MAP, border); return o; };
		// ---- 3. fine alignment of the front, both for dark gaps and for bright ones
		const int HC = 640; struct Cut { cv::Rect r; Mat im, pl, ok; Meas m; }; std::vector<Cut> cut(n); const double A0 = .115 * L; std::vector<int> us = usable(); int ref = us[0];
		std::vector<V2> at(n); std::vector<double> th(n); double lo = 1e9; for (int k : us) { V2 c = pose[k].p + rot(pose[k].a, {bx.x, bx.y}); th[k] = std::remainder(pose[k].a + bx.a - 90 * turn, 360); c = c * (1 / s1); at[k] = V2{F(0, 0) * c.x + F(0, 1) * c.y + ox, F(1, 0) * c.x + F(1, 1) * c.y + oy} + rot(th[k], {0, A0 - L / 2}); double z = std::abs(th[k]) / 30 + len(V2{at[k].x - P.W / 2., at[k].y - P.H / 2.}) / std::max(P.W, P.H) - pose[k].s; if (z < lo) { lo = z; ref = k; } }
		Mat okm(plate.size(), CV_8U, cv::Scalar(255)); if (!quad.empty()) okm.setTo(0, quad);
		Matcher::each(us.size(), true, [&](size_t j) { int k = us[j]; Cut &c = cut[k]; c.r = cv::Rect((cvRound(at[k].x) - HC) & ~1, (cvRound(at[k].y) - HC) & ~1, 2 * HC, 2 * HC); c.im = to_work(img[k], c.r, cv::INTER_LINEAR, cv::BORDER_REPLICATE); c.pl = to_work(plate, c.r, cv::INTER_LINEAR, cv::BORDER_REPLICATE); c.ok = to_work(okm, c.r, cv::INTER_LINEAR, cv::BORDER_CONSTANT); });
		double top = -1; for (int mode = 0; mode < 4; mode++) {
			Matcher T; T.set_mode(mode); T.W = P.W; T.H = P.H; auto half = [&](int k) { Mat g; cv::cvtColor(cut[k].im, g, cv::COLOR_BGR2GRAY); cv::resize(g, g, {}, .5, .5, cv::INTER_AREA); return g; }; Matcher::Item it; it.gray = half(ref); it.ft = T.feature(it.gray); V2 a = at[ref] - V2{(double)cut[ref].r.x, (double)cut[ref].r.y}; it.arc = a * .5; it.at = a; it.th = th[ref]; T.it = {it};
			std::vector<Meas> m(n); Matcher::each(us.size(), true, [&](size_t j) { int k = us[j]; m[k] = T.local(half(k), at[k] - V2{(double)cut[k].r.x, (double)cut[k].r.y}, th[k], nullptr, 60, 12); }); std::vector<float> v; for (int k : us) if (k != ref) v.push_back((float)m[k].s); double s = Matcher::med(v); if (debug) printf("front match %s: median %.3f\n", mode & 1 ? "bright" : "dark", s);
			if (s > top + (mode ? .05 : 0)) { top = s; P.tophat = mode; for (int k : us) cut[k].m = m[k]; }
		}
		if (top < .45) { err = "マウスの先端(ホイールとボタンの境目)をうまく見分けられませんでした。明るくして撮り直してください / Could not recognise the front of the mouse; try more light"; return false; }
		std::vector<int> ks; for (int k : us) { if (debug) printf("  shot %d: rough %.2f fine %.3f at %.0f,%.0f angle %.1f\n", k, pose[k].s, cut[k].m.s, cut[k].m.x + cut[k].r.x, cut[k].m.y + cut[k].r.y, cut[k].m.th); if (cut[k].m.s > std::max(.4, .65 * top)) ks.push_back(k); } if (ks.size() < 3) { err = "使える写真が3枚未満でした。手を離した状態で置き直してください / Fewer than 3 usable photos; let go of the mouse each time"; return false; } if (ks.size() > MAXEX) ks.resize(MAXEX); n = (int)ks.size();
		// Compare every photo with every other and settle on the poses that contradict each other least:
		// one reference alone leaves errors of several degrees where the light falls differently.
		{
			Matcher T; T.set_mode(P.tophat); T.W = P.W; T.H = P.H; std::vector<Mat> g(n); std::vector<Matcher::Item> its(n); std::vector<Meas> q0(n); std::vector<std::vector<Meas>> R(n, std::vector<Meas>(n));
			for (int j = 0; j < n; j++) { Cut &c = cut[ks[j]]; cv::cvtColor(c.im, g[j], cv::COLOR_BGR2GRAY); cv::resize(g[j], g[j], {}, .5, .5, cv::INTER_AREA); q0[j] = c.m; its[j].gray = g[j]; its[j].ft = T.feature(g[j]); its[j].arc = {c.m.x / 2, c.m.y / 2}; its[j].at = {c.m.x, c.m.y}; its[j].th = c.m.th; }
			Matcher::each(n, true, [&](size_t j) { Matcher U; U.set_mode(P.tophat); U.it = {its[j]}; for (int k = 0; k < n; k++) if (k != (int)j) R[j][k] = U.local(g[k], {q0[k].x, q0[k].y}, q0[k].th, nullptr, 0, 9); });
			std::vector<cv::Vec3d> c(n, {0, 0, 0});      // correction in the frame of the mouse: x, y, angle
			for (int it = 0; it < 60; it++) {
				auto o = c; cv::Vec3d mean(0, 0, 0); for (int k = 0; k < n; k++) {
					double w = .012; cv::Vec3d s = -w * c[k]; for (int j = 0; j < n; j++) { const Meas &m = R[j][k]; if (j == k || m.s < .5) continue; V2 a = V2{m.x, m.y} + rot(m.th, {c[j][0], c[j][1]}) - V2{q0[k].x, q0[k].y}, v = rot(-q0[k].th, a); cv::Vec3d z(v.x, v.y, m.th + c[j][2] - q0[k].th), d = z - c[k]; double u = std::pow(m.s - .45, 2) / (1 + d[0] * d[0] / 9 + d[1] * d[1] / 9 + d[2] * d[2] / 2.25); s += u * d; w += u; }
					o[k] = c[k] + .5 / w * s; mean += o[k] * (1. / n);
				}
				for (int k = 0; k < n; k++) c[k] = o[k] - mean;
			}
			for (int k = 0; k < n; k++) { Meas &m = cut[ks[k]].m; V2 v = rot(q0[k].th, {c[k][0], c[k][1]}); if (debug) printf("  photo %d adjusted %.1f,%.1f px %.1f deg\n", ks[k], c[k][0], c[k][1], c[k][2]); m.x += v.x; m.y += v.y; m.th += c[k][2]; }
		}
		// ---- 4. outline
		const V2 C0{230, 110}; const cv::Size CS{460, 720}; const double cy = C0.y - A0 + L / 2; bs.set(115, L / 2); std::vector<Mat> E(n), SQ(n), OK(n), LL(n), SG(n); Mat mx(NA, NU, CV_32F), my = mx.clone(), rows = mx.clone();
		for (int i = 0; i < NA; i++) for (int j = 0; j < NU; j++) { double t = 2 * CV_PI * i / NA; mx.at<float>(i, j) = (float)(C0.x + cos(t) * bs.R[i] * j / 100); my.at<float>(i, j) = (float)(cy + sin(t) * bs.R[i] * j / 100); rows.at<float>(i, j) = (float)i; }
		auto canon = [&](const Mat &m, const Meas &q, int border) { Mat o; cv::warpAffine(m, o, Matcher::affine({q.x, q.y}, q.th, C0), CS, cv::INTER_LINEAR, border); return o; };
		Matcher::each(n, true, [&](size_t j) {
			Cut &c = cut[ks[j]]; Mat a = canon(c.im, c.m, cv::BORDER_REPLICATE), p = canon(c.pl, c.m, cv::BORDER_REPLICATE), o = canon(c.ok, c.m, cv::BORDER_CONSTANT), gx, gy, pok; auto pc = [&](const Mat &m) { Mat r; cv::remap(m, r, mx, my, cv::INTER_LINEAR); return r; };
			Mat la = logf(a, 1.3), ox_, oy_; grad(la, logf(p, 1.3), gx, gy); gx = pc(gx); gy = pc(gy); grad(la, Mat::zeros(la.size(), la.type()), ox_, oy_); ox_ = pc(ox_); oy_ = pc(oy_); pok = pc(o); OK[j] = Mat(NA, NU, CV_32F); E[j] = OK[j].clone(); Mat ga, gp; cv::cvtColor(a, ga, cv::COLOR_BGR2GRAY); cv::cvtColor(p, gp, cv::COLOR_BGR2GRAY);
			auto hp = [](const Mat &m) { Mat f, u, v; m.convertTo(f, CV_32F); f += 6; cv::log(f, f); cv::GaussianBlur(f, u, {}, 1.2); cv::GaussianBlur(f, v, {}, 6); return Mat(u - v); }; auto g3 = [](const Mat &m) { Mat r; cv::GaussianBlur(m, r, {}, 3); return r; }; Mat ha = hp(ga), hb = hp(gp), hd = ha - hb, va = g3(ha.mul(ha)), vb = g3(hb.mul(hb)), vd = g3(hd.mul(hd)); const float s2 = .012f * .012f; Mat l = va - vd, d1 = va + vd + s2, d2 = vb + s2, t2; cv::divide(l, d1, l); cv::divide(vb, d2, t2); l = pc(l.mul(t2));
			for (int i = 0; i < NA; i++) for (int u = 0; u < NU; u++) { float ok = pok.at<uchar>(i, u) > 204 ? 1.f : 0.f, r = 0, r2 = 0; auto x2 = ox_.at<cv::Vec3f>(i, u), y2 = oy_.at<cv::Vec3f>(i, u); auto x = gx.at<cv::Vec3f>(i, u), y = gy.at<cv::Vec3f>(i, u); for (int b = 0; b < 3; b++) r = std::max(r, std::abs(x[b] * (float)bs.nx[i] + y[b] * (float)bs.ny[i])), r2 = std::max(r2, std::abs(x2[b] * (float)bs.nx[i] + y2[b] * (float)bs.ny[i])); r = std::min(r, r2 * OWNK); OK[j].at<float>(i, u) = ok; E[j].at<float>(i, u) = r / (r + SAT) * ok; l.at<float>(i, u) *= ok; }
			LL[j] = l; cv::sqrt(E[j], SQ[j]); SG[j] = Mat::zeros(NA, NU, CV_32F); const hc::Cut &sc = shots[ks[j]].cut;
			if (sc.ok) { Mat x(NA, NU, CV_32F), y = x.clone(); for (int i = 0; i < NA; i++) for (int u = 0; u < NU; u++) { V2 q = V2{c.m.x + c.r.x, c.m.y + c.r.y} + rot(c.m.th, V2{mx.at<float>(i, u) - C0.x, my.at<float>(i, u) - C0.y}); double X = I(0, 0) * q.x + I(0, 1) * q.y + I(0, 2), Y = I(1, 0) * q.x + I(1, 1) * q.y + I(1, 2); x.at<float>(i, u) = (float)(sc.M(0, 0) * X + sc.M(0, 2)); y.at<float>(i, u) = (float)(sc.M(1, 1) * Y + sc.M(1, 2)); } cv::remap(sc.logit, SG[j], x, y, cv::INTER_LINEAR, cv::BORDER_CONSTANT, -9); SG[j] = cv::min(cv::max(SG[j] / 6, -1), 1); }
		});
		std::vector<std::vector<double>> vn(n, std::vector<double>(NA)), dl(n, std::vector<double>(NA, 0.)), base; V2 cam{F(0, 0) * w / 2 + F(0, 1) * h / 2 + ox, F(1, 0) * w / 2 + F(1, 1) * h / 2 + oy};
		for (int j = 0; j < n; j++) { Cut &c = cut[ks[j]]; V2 v = rot(-c.m.th, V2{c.m.x + c.r.x, c.m.y + c.r.y} - cam) * .001; for (int i = 0; i < NA; i++) { double t = 2 * CV_PI * i / NA; vn[j][i] = (v.x * bs.nx[i] + v.y * bs.ny[i]) / (bs.R[i] * (cos(t) * bs.nx[i] + sin(t) * bs.ny[i]) / 100); } }
		auto shifted = [&](const Mat &m, const std::vector<double> &d, double k) { Mat x(NA, NU, CV_32F), o; for (int i = 0; i < NA; i++) for (int u = 0; u < NU; u++) x.at<float>(i, u) = (float)(u + k * d[i]); cv::remap(m, o, x, rows, cv::INTER_LINEAR); return o; };
		auto combine = [&](auto &&sh, Mat &edge) { Mat a = Mat::zeros(NA, NU, CV_32F), o = a.clone(), l = a.clone(), g = a.clone(); for (int j = 0; j < n; j++) { g += sh(SG[j], j) / n; a += sh(SQ[j], j); o += sh(OK[j], j); l += sh(LL[j], j); } o = cv::max(o, std::min(3., n * .5)); cv::divide(a, o, a); cv::divide(l, o, l); edge = a.mul(a); Mat c = edge.clone(); for (int i = 0; i < NA; i++) { float s = 0; for (int u = 0; u < NU; u++) { s += SEGW / .1f * g.at<float>(i, u) - l.at<float>(i, u); c.at<float>(i, u) = u < 45 ? -9.f : c.at<float>(i, u) + .1f * s - BOX * (u - 100) * (u - 100) * 1e-4f; } } return c; };
		std::vector<double> rc;
		std::vector<int> r(NA); Mat ed; if (net) {
			// The network sees the rim of every single photo well, also in a black shadow on a black pad. The photos together only catch slips:
			// shape + height x place has to explain every photo, what is far from that is brought back.
			auto by_hand = [&](int j) { return shots[ks[j]].cut.hand; }; std::vector<std::vector<double>> us(n, std::vector<double>(NA)); for (int j = 0; j < n; j++) { std::vector<float> q(NA); for (int i = 0; i < NA; i++) { const float *g = SG[j].ptr<float>(i); int u = 45; while (u < NU - 3 && !(g[u] < 0 && g[u + 1] < 0 && g[u + 2] < 0)) u++; q[i] = u >= NU - 3 ? 110.f : u - g[u] / std::min(g[u] - g[u - 1], -1e-3f); } for (int i = 0; i < NA; i++) { std::vector<float> v; for (int d = -2; d <= 2; d++) v.push_back(q[(i + d + NA) % NA]); us[j][i] = by_hand(j) ? q[i] : Matcher::med(v); } us[j] = low(us[j], 40); }
			std::vector<double> c;
			// The mouse is stiff: one shape has to explain every photo; what does not fit is left to the other photos
			Stiff st; st.R.assign(bs.R, bs.R + NA); for (int j = 0; j < n; j++) { Cut &k = cut[ks[j]]; st.at.push_back(V2{k.m.x + k.r.x, k.m.y + k.r.y} - cam); st.th.push_back(k.m.th); } st.u = us; for (int j = 0; j < n; j++) st.fixed.push_back(by_hand(j)); st.solve(); auto &pr = st.fit; c = st.shape(); auto rs = us; for (int j = 0; j < n; j++) for (int i = 0; i < NA; i++) rs[j][i] -= pr[j][i];
			if (debug) for (int j = 0; j < n; j++) { const double *q = &st.x[Stiff::G + 4 * j]; printf("  photo %d placed %.1f,%.1f px %.1f deg size %.1f%%\n", ks[j], q[0] * 3, q[1] * 3, q[2] * .025 / D2R, q[3] * 2); }
			// What is left over is believed as far as it is small and smooth
			for (int j = 0; j < n; j++) { std::vector<double> e(NA); int far_ = 0; for (int i = 0; i < NA; i++) { double x = rs[j][i]; far_ += std::abs(x) > 3; e[i] = x * (by_hand(j) ? 1 : std::clamp((4 - std::abs(x)) / 2, 0., 1.)); } e = low(e, by_hand(j) ? 40 : 12); for (int i = 0; i < NA; i++) dl[j][i] = pr[j][i] - c[i] + e[i]; if (debug) printf("  photo %d: %d of %d angles off the common shape\n", ks[j], far_, NA); }
			// Nearest edge: what all photos agree on belongs to the shape, in single photos only a smooth, small rest
			if (FINE > 0) { std::vector<std::vector<double>> z(n); for (int pass = 0; pass < 2; pass++) { auto start = dl; Matcher::each(n, true, [&](size_t j) { Mat x(NA, 9, CV_32F), y = x.clone(), a; for (int i = 0; i < NA; i++) for (int q = -4; q <= 4; q++) { x.at<float>(i, q + 4) = (float)(c[i] + start[j][i] + q * .75); y.at<float>(i, q + 4) = (float)i; } cv::remap(E[j], a, x, y, cv::INTER_LINEAR); for (int i = 0; i < NA; i++) for (int q = -4; q <= 4; q++) a.at<float>(i, q + 4) -= .02f * q * q / FINE; auto p = ring(a, .05f, 1); z[j].resize(NA); for (int i = 0; i < NA; i++) z[j][i] = (p[i] - 4) * .75; });
				if (!pass) { std::vector<double> m(NA); for (int i = 0; i < NA; i++) { std::vector<float> v; for (int j = 0; j < n; j++) v.push_back((float)z[j][i]); m[i] = Matcher::med(v); } m = low(m, 30); for (int i = 0; i < NA; i++) { c[i] += m[i]; for (int j = 0; j < n; j++) if (by_hand(j)) dl[j][i] -= m[i]; } }
				else for (int j = 0; j < n; j++) if (!by_hand(j)) { for (double &v : z[j]) v = std::clamp(v, -1.5, 1.5); z[j] = low(z[j], 8); for (int i = 0; i < NA; i++) dl[j][i] = start[j][i] + z[j][i]; } } }
			for (int i = 0; i < NA; i++) r[i] = 0; combine([&](const Mat &m, int j) { return shifted(m, dl[j], 1); }, ed); rc = c; 
		} else {
		const int NG = 41; std::vector<Mat> Cg(NG); std::vector<double> G(NG); Matcher::each(NG, true, [&](size_t g) { G[g] = GMIN + (GMAX - GMIN) / 40 * g; Mat ed; Cg[g] = combine([&](const Mat &m, int j) { return shifted(m, vn[j], G[g]); }, ed); });
		Mat J = Cg[0].clone(); for (auto &c : Cg) J = cv::max(J, c); r = ring(J, .012f, 3); std::vector<int> gi;
		for (int it = 0; it < 6; it++) { Mat N(NA, NG, CV_32F), N3, c(NA, NU, CV_32F); for (int i = 0; i < NA; i++) for (int g = 0; g < NG; g++) { float v = -9; for (int d = -3; d <= 3; d++) v = std::max(v, Cg[g].at<float>(i, std::clamp(r[i] + d, 0, NU - 1))); N.at<float>(i, g) = v - KEEP0 * std::abs((float)G[g]) * .001f; } cv::vconcat(std::vector<Mat>{N, N, N}, N3); cv::GaussianBlur(N3, N3, {1, 9}, 0); gi = ring(N3.rowRange(NA, 2 * NA).clone(), .02f, 1); for (int i = 0; i < NA; i++) Cg[gi[i]].row(i).copyTo(c.row(i)); r = ring(c, .012f, 3); }
		std::vector<double> gv; for (int i : gi) gv.push_back(G[i]); gv = low(gv, 7); for (int j = 0; j < n; j++) for (int i = 0; i < NA; i++) dl[j][i] = vn[j][i] * gv[i]; base = dl;
		for (int it = 0; it < 3; it++) {
			r = ring(combine([&](const Mat &m, int j) { return shifted(m, dl[j], 1); }, ed), .012f, 3);
			Matcher::each(n, true, [&](size_t j) { Mat x(NA, 17, CV_32F), y = x.clone(), a, b, cu = LL[j].clone(); for (int i = 0; i < NA; i++) { float s = 0; for (int u = 0; u < NU; u++) cu.at<float>(i, u) = s -= cu.at<float>(i, u); for (int q = -8; q <= 8; q++) { x.at<float>(i, q + 8) = (float)(r[i] + base[j][i] + q); y.at<float>(i, q + 8) = (float)i; } } cv::remap(E[j], a, x, y, cv::INTER_LINEAR); cv::remap(cu, b, x, y, cv::INTER_LINEAR); a += .1 * b; for (int i = 0; i < NA; i++) for (int q = -8; q <= 8; q++) a.at<float>(i, q + 8) -= .002f * q * q; auto p = ring(a, .05f, 1); for (int &v : p) v -= 8; auto z = low(p, 9); for (int i = 0; i < NA; i++) dl[j][i] = base[j][i] + z[i]; });
			for (int i = 0; i < NA; i++) { double m = 0; for (int j = 0; j < n; j++) m += (dl[j][i] - base[j][i]) / n; for (int j = 0; j < n; j++) dl[j][i] -= m; }
		}
		}
		auto rr = rc.empty() ? low(r, 36) : rc; double rim = 0; for (int i = 0; i < NA; i++) rim += ed.at<float>(i, std::clamp((int)std::lround(rr[i]), 0, NU - 1)) / NA; if (debug) printf("outline: rim strength %.3f\n", rim);
		{	// a photo whose own edges do not follow the common outline was misplaced: drop it and start over without it
			std::vector<float> f(n); for (int j = 0; j < n; j++) { int m = 0; for (int i = 0; i < NA; i++) { int u = std::clamp((int)std::lround(rr[i] + dl[j][i]), 1, NU - 2); if (OK[j].at<float>(i, u) < .5f) continue; m++; f[j] += std::max({E[j].at<float>(i, u - 1), E[j].at<float>(i, u), E[j].at<float>(i, u + 1)}); } f[j] /= std::max(m, 1); } auto v = f; float md = Matcher::med(v); std::vector<int> bad; for (int j = 0; j < n; j++) { if (debug) printf("  photo %d rim %.2f\n", ks[j], f[j]); if (f[j] < .6f * md && !shots[ks[j]].cut.hand) bad.push_back(ks[j]); }
			if (!bad.empty() && retry > 0 && n - (int)bad.size() >= 3) { for (size_t i = bad.size(); i-- > 0;) shots.erase(shots.begin() + bad[i]); return build(P, retry - 1); }
		}
		// ---- 5. layers
		auto poly = [&](int j, const cv::Matx23d &m, cv::Size z) { std::vector<cv::Point> p; for (int i = 0; i < NA; i++) { double t = 2 * CV_PI * i / NA, s = (rr[i] + (j < 0 ? 0 : dl[j][i])) / 100 * bs.R[i], x = C0.x + cos(t) * s, y = cy + sin(t) * s; p.push_back({cvRound((m(0, 0) * x + m(0, 1) * y + m(0, 2)) * 16), cvRound((m(1, 0) * x + m(1, 1) * y + m(1, 2)) * 16)}); } Mat a = Mat::zeros(z, CV_8U); cv::fillPoly(a, std::vector<std::vector<cv::Point>>{p}, 255, cv::LINE_AA, 4); return a; };
		auto el = [](int k) { return cv::getStructuringElement(cv::MORPH_ELLIPSE, {k, k}); }; const int FM = 230; cv::Matx23d id(1, 0, FM - 0., 0, 1, FM - 0.); Mat fall = poly(-1, id, {CS.width + 2 * FM, CS.height + 2 * FM}); cv::dilate(fall, fall, el(241)); cv::GaussianBlur(fall, fall, {}, 25); cv::rectangle(fall, {0, 0, fall.cols, fall.rows}, 0, 1); P.fall_ref[0] = (float)(C0.x + FM); P.fall_ref[1] = (float)(C0.y + FM); P.fall_ref[2] = 0; auto put = [](Bytes &b, const Mat &m) { Mat c = m.isContinuous() ? m : m.clone(); b.w = c.cols; b.h = c.rows; b.ch = c.channels(); b.d.assign(c.data, c.data + c.total() * c.elemSize()); }; put(P.fall, fall);
		Mat pw = to_work(plate, {0, 0, (int)P.W, (int)P.H}, cv::INTER_LINEAR, cv::BORDER_REPLICATE), pa = Mat::zeros(pw.size(), CV_8U), pb; if (!quad.empty()) { Mat s; cv::GaussianBlur(quad, s, {}, 1); pa = to_work(s, {0, 0, (int)P.W, (int)P.H}, cv::INTER_LINEAR, cv::BORDER_REPLICATE); } cv::merge(std::vector<Mat>{pw, pa}, pb); put(P.plate, pb); P.w0[0] = 0; P.w0[1] = (float)(-.344 * L);       /* measured on one mouse: sensor 45% behind the front; refined while running */ P.ex.assign(n, {}); used.clear(); for (int k : ks) used.push_back(shots[k].id);
		rims.assign(n, {}); for (int j = 0; j < n; j++) for (int i = 0; i < NA; i++) { double t = 2 * CV_PI * i / NA, s = (rr[i] + dl[j][i]) / 100 * bs.R[i]; const Meas &q = cut[ks[j]].m; V2 v = V2{q.x + cut[ks[j]].r.x, q.y + cut[ks[j]].r.y} + rot(q.th, {cos(t) * s, cy + sin(t) * s - C0.y}); rims[j].push_back({(float)(I(0, 0) * v.x + I(0, 1) * v.y + I(0, 2)), (float)(I(1, 0) * v.x + I(1, 1) * v.y + I(1, 2))}); }
		Matcher::each(n, true, [&](size_t j) {
			Cut &c = cut[ks[j]]; cv::Matx23d m = Matcher::affine(C0, -c.m.th, {c.m.x, c.m.y}); Mat a = poly((int)j, m, c.im.size()), inside, f, u, v, b3; cv::dilate(a, inside, Mat::ones(9, 9, CV_8U)); inside = inside > 8; c.im.convertTo(u, CV_32F); c.pl.convertTo(v, CV_32F); cv::GaussianBlur(u, u, {}, 3); cv::GaussianBlur(v, v, {}, 3); v = cv::max(v, cv::Scalar::all(4)); cv::divide(u, v, u); u = cv::min(u, cv::Scalar::all(1)); Mat bad; cv::dilate(c.ok < 250, bad, Mat::ones(25, 25, CV_8U)); u.setTo(cv::Scalar::all(1), bad);
			// under the mouse: continue the shadow smoothly from outside
			Mat s, k, fill, have; cv::resize(u, s, {}, .25, .25, cv::INTER_AREA); cv::resize(inside, k, s.size(), 0, 0, cv::INTER_NEAREST); cv::dilate(k, k, Mat::ones(3, 3, CV_8U)); fill = s.clone(); have = k == 0; for (double sg = 1.5; sg < 80; sg *= 1.6) { Mat w1, w3, z; have.convertTo(w1, CV_32F, 1 / 255.); cv::merge(std::vector<Mat>{w1, w1, w1}, w3); z = fill.mul(w3); cv::GaussianBlur(z, z, {}, sg); cv::GaussianBlur(w3, w3, {}, sg); Mat w4; cv::extractChannel(w3, w4, 0); Mat ok = (w4 > .02) & (have == 0); cv::divide(z, cv::max(w3, cv::Scalar::all(1e-6)), z); z.copyTo(fill, ok); have |= ok; } { Mat t; cv::GaussianBlur(fill, t, {}, 3); t.copyTo(fill, k); } cv::resize(fill, fill, u.size(), 0, 0, cv::INTER_LINEAR); fill.copyTo(u, inside);
			u.forEach<cv::Vec3f>([](cv::Vec3f &x, const int *) { for (int i = 0; i < 3; i++) { float d = 1 - std::clamp(x[i], 0.f, 1.f); x[i] = 255 * (1 - d * std::min(1.f, d / .06f)); } }); u.convertTo(b3, CV_8U);
			cv::warpAffine(fall, f, Matcher::affine({C0.x + FM, C0.y + FM}, -c.m.th, {c.m.x, c.m.y}), c.im.size()); Mat al; cv::erode(a, al, Mat::ones(3, 3, CV_8U)); cv::GaussianBlur(al, al, {}, .8); al.setTo(0, c.ok < 128); cv::Rect z = cv::boundingRect(cv::max(f, a)); int x0 = std::max(0, z.x - 3) & ~1, y0 = std::max(0, z.y - 3) & ~1; z = cv::Rect(x0, y0, z.br().x + 4 - x0, z.br().y + 4 - y0) & cv::Rect(0, 0, a.cols, a.rows); al = al(z).clone(); cv::rectangle(al, {0, 0, al.cols, al.rows}, 0, 1); Mat o, t; cv::merge(std::vector<Mat>{c.im(z), al}, o); cv::merge(std::vector<Mat>{b3(z), Mat::zeros(z.size(), CV_8U)}, t);
			Photo &p = P.ex[j]; p.ax = (float)(c.m.x + c.r.x); p.ay = (float)(c.m.y + c.r.y); p.th = (float)c.m.th; p.cx = (float)(c.m.x - z.x); p.cy = (float)(c.m.y - z.y); put(p.img, o); put(p.shadow, t);
		});
		if (rim < .12) { err = "マウスの輪郭がはっきりしません。影や白飛びを減らして撮り直してください / The outline of the mouse is unclear; reduce glare and hard shadows"; return false; } return true;
	}
};

// Areas chosen by the user: the camera picture stays as it is there, and the mouse is never looked for.
inline void draw_areas(Mat &m, const std::vector<Area> &areas, double k) { for (auto &a : areas) { std::vector<cv::Point> p; for (int i = 0; i < 4; i++) p.push_back({cvRound(a.q[2 * i] * k * 16), cvRound(a.q[2 * i + 1] * k * 16)}); cv::fillPoly(m, std::vector<std::vector<cv::Point>>{p}, 255, cv::LINE_8, 4); } }
// found: what was found by itself, source size (only right after building; otherwise it is read from the profile)
inline void set_areas(Profile &P, const std::vector<Area> &areas, const Mat *found = nullptr)
{
	P.areas = areas; Mat pl((int)P.H, (int)P.W, CV_8UC4, P.plate.d.data()), a, in, w; cv::extractChannel(pl, a, 3); a.setTo(0, a == BY_USER); Mat s = Mat::zeros((int)P.src_h, (int)P.src_w, CV_8U); draw_areas(s, areas, 1); const Mat M(2, 3, CV_64F, P.M); cv::warpAffine(s, in, M, a.size(), cv::INTER_NEAREST); in = in > 0;
	if (found) { if (found->empty()) a.setTo(0, in); else { cv::warpAffine(*found, w, M, a.size(), cv::INTER_NEAREST); Mat only = in & (w == 0); a.setTo(0, only); } } Mat put = in & (a < BY_USER); a.setTo(BY_USER, put); cv::insertChannel(a, pl, 3);
}

struct Enroller {
	std::vector<Area> areas; std::vector<Mat> duds;      // duds: faint changes that turned out not to be the mouse
	enum { OFF, EMPTY, PLACE } mode = OFF; Mat plate, small0, prev, sum, last; std::vector<Shot> shots; std::deque<std::pair<double, Mat>> hist; double t0 = -1, still0 = -1, flash_t = -1; bool moved = false; int cnt = 0; static constexpr int WANT = 8; int want = WANT; bool debug = false, autos = true, force = false; int ids = 0;      // autos: take a photo when the mouse rests; force: take one now
	Mat skip, pass, old;                                        // small scale: moving parts that do not count, monitor shown live; source size: pass-through of the profile before
	struct Act { double t; Mat weak, strong; uint64_t raw; }; std::deque<Act> act; double learned = -1;
	bool active() const { return mode != OFF; }
	bool ready() const { return mode == PLACE && (int)shots.size() >= want && still0 < 0; }      // the hand is already back: enough photos
	void more() { want = (int)shots.size() + 3; if (want > (int)MAXEX) { shots.erase(shots.begin(), shots.end() - 9); want = 12; } }      // building failed: ask for a few more
	void stop() { auto k = keep; *this = Enroller(); keep = k; }
	void remove(int id) { for (size_t i = 0; i < shots.size(); i++) if (shots[i].id == id) { if (i + 1 == shots.size()) { last_big.release(); last_s.release(); } shots.erase(shots.begin() + i); break; } }
	static void say(Head &H, Phase p, const char *s) { snprintf(H.status, sizeof H.status, "%s", one_of(s).c_str()); H.phase = p; }
	void start(bool empty, Head &H)
	{
		H.flash = 0; if (!empty && plate.empty()) { say(H, P_EMPTY, "先に空のパッドを撮ります。マウスと手をどけてください / First the empty pad: take the mouse and hands away"); empty = true; } else if (empty) say(H, P_EMPTY, "マウスと手をカメラの外へどけて、そのまま待ってください / Take the mouse and your hands out of view and wait");
		act.clear(); learned = -1; if (empty) { shots.clear(); duds.clear(); plate.release(); skip.release(); pass.release(); } mode = empty ? EMPTY : PLACE; want = std::max(empty ? 0 : (int)shots.size() + 3, (int)WANT); hist.clear(); sum.release(); cnt = 0; t0 = still0 = -1; moved = false; H.placed = (uint32_t)shots.size(); if (!empty) place_text(H);
	}
	void place_text(Head &H) { char b[400]; snprintf(b, sizeof b, "マウスを置いて手を離す、を場所と向きを変えて %d 回 (%d 枚撮影)。緑に光ったら次へ / Rest the mouse and let go at %d different places and angles (%d done). Move on at each green flash", want, (int)shots.size(), want, (int)shots.size()); say(H, P_PLACE, b); }
	Mat quad_mask(const Head &H, cv::Size z, double sx, bool user = true) const { Mat m; if (!H.quad_on && (areas.empty() || !user)) return m; m = Mat::zeros(z, CV_8U); if (user) draw_areas(m, areas, sx); if (!H.quad_on) return m; std::vector<cv::Point> p; for (int i = 0; i < 4; i++) p.push_back({cvRound(H.quad[2 * i] * sx * 16), cvRound(H.quad[2 * i + 1] * sx * 16)}); cv::fillPoly(m, std::vector<std::vector<cv::Point>>{p}, 255, cv::LINE_8, 4); return m; }
	// Things that never rest are often in view: a monitor, the lap and the other hand of the user. Places that keep changing while the mouse is not touched are left out.
	// Weak changes (also the glow of a screen on the pad) are only ignored; where the change is strong the live picture stays in the result.
	bool learn(const Mat &s, const Mat &ex, double t, uint64_t raw, bool now = false)
	{
		if (!now && !act.empty() && t - act.back().t < .24) return false; act.push_back({t, changed(s, hist[0].second, ex, .10f, 7), changed(s, hist[0].second, ex, .30f, 12), raw}); while (act.size() > 2 && t - act[1].t >= 6) act.pop_front();
		if (!now && (t - act[0].t < 5.7 || raw - act[0].raw > 20 || t - learned < 6)) return false; const cv::Size z = s.size(); const double tot = (double)s.total(), half = (t + act[0].t) / 2; auto box = [](int k) { return Mat::ones(k, k, CV_8U); }; Mat h[2], strong = Mat::zeros(z, CV_8U), wide[2]; for (auto &m : h) m = strong.clone();
		for (auto &a : act) { h[a.t > half] |= a.weak; strong |= a.strong; } for (int i = 0; i < 2; i++) { cv::morphologyEx(h[i], h[i], cv::MORPH_CLOSE, box(3)); cv::morphologyEx(h[i], h[i], cv::MORPH_OPEN, box(3)); cv::dilate(h[i], wide[i], box(21)); } Mat all = h[0] | h[1]; if (cv::countNonZero(all) < tot * .001) return false;
		// a hand that came or went during these seconds is no fixed thing: wait until it is gone. People also move now and then: after a while accept that near the edge
		int odd = cv::countNonZero(h[0] & ~wide[1]) + cv::countNonZero(h[1] & ~wide[0]); if (!now && odd > tot * (t - t0 > 14 ? .03 : .003)) return false;
		auto shape = [&](const Mat &m, int join, int grow) {      // a screen is a filled, convex patch; people are not: join their parts, also with the edge of the picture
			Mat a, o = Mat::zeros(z, CV_8U), rest = o.clone(); cv::morphologyEx(m, a, cv::MORPH_CLOSE, box(join)); std::vector<std::vector<cv::Point>> c; cv::findContours(a, c, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_NONE); for (size_t i = 0; i < c.size(); i++) { std::vector<cv::Point> q; cv::convexHull(c[i], q); double A = cv::contourArea(c[i]), B = cv::contourArea(q); if (B > 0 && A > .72 * B && A < .25 * tot) cv::fillConvexPoly(o, q, 255); else cv::drawContours(rest, c, (int)i, 255, cv::FILLED); }
			if (cv::countNonZero(rest) > tot * .02) { const int P = 25; Mat b; cv::copyMakeBorder(rest, b, P, P, P, P, cv::BORDER_CONSTANT, 255); cv::morphologyEx(b, b, cv::MORPH_CLOSE, box(P)); Mat e = b(cv::Rect(P, P, z.width, z.height)).clone(); cv::morphologyEx(e, e, cv::MORPH_OPEN, box(5)); rest |= e; } o |= rest; cv::dilate(o, o, box(grow)); return o;
		};
		cv::morphologyEx(strong, strong, cv::MORPH_OPEN, box(3)); Mat w = shape(all, 9, 7), b = shape(strong, 9, 3); if (mode == PLACE) { Mat q; if (skip.empty()) return false; cv::dilate(skip, q, box(15)); if (!cv::countNonZero(q & w) || cv::countNonZero(w & ~q) > tot * .01) return false; }      // later only more of the same
		if (!old.empty()) { Mat o, q; cv::resize(old, o, z, 0, 0, cv::INTER_AREA); o = o > 127; cv::dilate(o, q, box(9)); int a = cv::countNonZero(o), in = cv::countNonZero(o & b), out = cv::countNonZero(b & q), n = cv::countNonZero(b); if (a && in > .5 * a && out > .9 * n) b |= o; }      // the camera stands where it stood: the screen is known already
		if (!skip.empty()) { w |= skip; b |= pass; } w |= b;
		{ Mat free_ = ~w, lb, st, ce; int n = cv::connectedComponentsWithStats(free_, lb, st, ce), m = 0; for (int i = 1; i < n; i++) m = std::max(m, st.at<int>(i, cv::CC_STAT_AREA)); if (m < tot * .25) return false; }      // no pad left
		skip = w; pass = b; learned = t; act.clear(); return true;
	}
	// Size of the skin that touches the mouse: redder than the pad there, more than the light, the exposure or a shadow can explain (a shadow on a drawn face is redder than the face).
	// All small pictures of one size; inside: the mouse; around: where a hand on it would show.
	static int hand(const Mat &photo, const Mat &pad, const Mat &inside, const Mat &around)
	{
		const int W = photo.cols, H = photo.rows; Mat d(H, W, CV_32F), k(H, W, CV_32F), v(H, W, CV_32F), z = Mat::zeros(H, W, CV_8U); std::vector<float> D, K; auto ratio = [](const cv::Vec3b &p) { return std::log((p[2] + 4.f) / (p[1] + 4.f)); };
		for (int y = 0; y < H; y++) for (int x = 0; x < W; x++) { auto &a = photo.at<cv::Vec3b>(y, x), &b = pad.at<cv::Vec3b>(y, x); v.at<float>(y, x) = ratio(b); D.push_back(d.at<float>(y, x) = ratio(a) - ratio(b)); K.push_back(k.at<float>(y, x) = std::log((a[1] + 4.f) / (b[1] + 4.f))); }
		const float d0 = Matcher::med(D), k0 = Matcher::med(K);
		for (int y = 0; y < H; y++) for (int x = 0; x < W; x++) if (!inside.at<uchar>(y, x)) { auto &a = photo.at<cv::Vec3b>(y, x); const float dark = std::clamp(k0 - k.at<float>(y, x), 0.f, 1.2f), allow = .1f + dark * (.12f + 1.2f * std::clamp(v.at<float>(y, x), 0.f, .4f)); z.at<uchar>(y, x) = a[2] > 45 && ratio(a) > .12f && d.at<float>(y, x) - d0 > allow ? 255 : 0; }
		cv::morphologyEx(z, z, cv::MORPH_OPEN, Mat::ones(2, 2, CV_8U)); Mat lb, st, ce; int n = cv::connectedComponentsWithStats(z, lb, st, ce), sum = 0; for (int i = 1; i < n; i++) if (cv::countNonZero((lb == i) & around) >= 3) sum += st.at<int>(i, cv::CC_STAT_AREA); return sum;
	}
	int skin(const Frame &f, const Mat &thing) const { Mat a, b, m; cv::resize(f.color(), a, thing.size(), 0, 0, cv::INTER_AREA); cv::resize(plate, b, thing.size(), 0, 0, cv::INTER_AREA); cv::dilate(thing, m, Mat::ones(25, 25, CV_8U)); if (!skip.empty()) m.setTo(0, skip); return hand(a, b, Mat::zeros(m.size(), CV_8U), m); }
	// The mouse that was put down: the largest change that stands alone. A hand still reaches over from the edge or from the parts left out.
	Mat pick(Mat c, int tot, Mat &all, const Mat &s) const
	{
		cv::morphologyEx(c, c, cv::MORPH_OPEN, Mat::ones(3, 3, CV_8U)); all = c; Mat lb, st, ce, q; if (skip.empty()) q = Mat::zeros(c.size(), CV_8U); else cv::dilate(skip, q, Mat::ones(5, 5, CV_8U)); cv::rectangle(q, {0, 0, q.cols, q.rows}, 255, 1); Mat best;
		// Light and exposure drift a little all the time, most visibly over dark parts of the pad, and such a patch can be larger than the mouse. What was put down stands out strongly and is compact.
		Mat u = Mat::zeros(c.size(), CV_8U), d = strength(s); draw_areas(u, areas, c.cols / std::max(1., (double)plate.cols)); if (!areas.empty()) cv::dilate(u, u, Mat::ones(5, 5, CV_8U)); std::vector<float> size; for (auto &x : shots) if (x.cut.ok && x.cut.like > .9) size.push_back((float)x.area * (float)std::pow(240. / std::max(1, x.img.cols), 2)); const double usual = size.empty() ? 0 : Matcher::med(size); double top = 0;
		for (int level = 0; level < 3; level++) { Mat z = c; if (level) { z = c & (d > (level == 1 ? 14 : 24)); cv::morphologyEx(z, z, cv::MORPH_OPEN, Mat::ones(3, 3, CV_8U)); } int n = cv::connectedComponentsWithStats(z, lb, st, ce);      // where the mouse runs into such a patch, only the strong part stands alone
		for (int i = 1; i < n; i++) {
			int a = st.at<int>(i, cv::CC_STAT_AREA); if (a < tot * .003 || a > tot * .2) continue; Mat o = lb == i; if (cv::countNonZero(q & o) > 3 || cv::countNonZero(u & o) > 10) continue;
			const double grey = cv::mean(d, o)[0]; bool dud = false; if (grey < 20) for (auto &x : duds) dud |= cv::countNonZero(x & o) > .5 * cv::countNonZero(x | o); if (dud) continue;
			std::vector<std::vector<cv::Point>> cs; cv::findContours(o, cs, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_NONE); std::vector<cv::Point> all_, hull; for (auto &k : cs) all_.insert(all_.end(), k.begin(), k.end()); cv::convexHull(all_, hull); const double solid = std::min(1., a / std::max(1., cv::contourArea(hull) + .5 * hull.size())), dev = usual > 0 ? std::log(a / usual) : 0;
			const double v = std::sqrt((double)a) * solid * solid * std::min(40., grey) * std::exp(-dev * dev); if (v * (level ? .85 : 1) > top) top = v * (level ? .85 : 1), best = o;
		} } return best;
	}
	Mat live(const Head &H, cv::Size z, bool user = true) const { Mat q = quad_mask(H, z, 1, user), m; if (pass.empty() || !cv::countNonZero(pass)) return q; cv::resize(pass, m, z, 0, 0, cv::INTER_CUBIC); m = m > 127; if (!q.empty()) m |= q; return m; }
	Mat strength(const Mat &s) const { std::vector<float> v; for (int y = 0; y < s.rows; y += 3) for (int x = 0; x < s.cols; x += 3) v.push_back((s.at<float>(y, x) + 8) / (small0.at<float>(y, x) + 8)); Mat d; cv::absdiff(s, small0 * Matcher::med(v), d); return d; }      // grey levels between now and the empty pad
	Mat changed(const Mat &a, const Mat &b, const Mat &ex, float thr, float least = 0) const       // log ratio after removing overall brightness; least: grey levels, for the glow of a screen in dark places
	{
		std::vector<float> v; for (int y = 0; y < a.rows; y += 3) for (int x = 0; x < a.cols; x += 3) v.push_back((a.at<float>(y, x) + 8) / (b.at<float>(y, x) + 8)); float g = Matcher::med(v); Mat o(a.size(), CV_8U); for (int y = 0; y < a.rows; y++) for (int x = 0; x < a.cols; x++) o.at<uchar>(y, x) = std::abs(std::log((a.at<float>(y, x) + 8) / (b.at<float>(y, x) + 8) / g)) > thr && std::abs(a.at<float>(y, x) - b.at<float>(y, x) * g) >= least ? 255 : 0; if (!ex.empty()) o.setTo(0, ex); return o;
	}
	// After the areas were changed: watch the picture anew, and forget what the photos had there
	void areas_changed() { hist.clear(); act.clear(); sum.release(); last.release(); cnt = 0; t0 = still0 = -1; moved = false; for (auto &s : shots) if (!s.mask.empty()) { Mat m = Mat::zeros(s.mask.size(), CV_8U); draw_areas(m, areas, (double)s.mask.cols / s.img.cols); s.mask = s.mask.clone(); s.mask.setTo(0, m); } }
	Mat left_out(const Mat &like) const { Mat m = skip.empty() ? Mat::zeros(like.size(), CV_8U) : skip.clone(); draw_areas(m, areas, m.cols / std::max(1., (double)plate.cols)); return m; }
	void add() { cur.cut = Cut(); cur.id = ++ids; if (replace) shots.back() = cur; else if ((int)shots.size() < (int)MAXEX + 8) shots.push_back(cur); }
	// The user pressed the shutter: whatever is there is taken; how good it is, is judged afterwards
	void by_hand(const Frame &f, const Mat &s, const Mat &ex, Head &H)
	{
		if (cnt < 0) cnt = 0; if (!cnt) {
			sum.release(); first = s; if (mode == EMPTY) { if (autos) learn(s, quad_mask(H, s.size(), 240. / f.w), f.t, H.raw_n.load(), true); }
			else {
				Mat c, b = pick(changed(s, small0, ex, .10f, 6), (int)s.total(), c, s); cur = Shot(); replace = false; if (b.empty()) { Mat lb, st, ce; int n = cv::connectedComponentsWithStats(c, lb, st, ce), i0 = 0; for (int i = 1; i < n; i++) if (!i0 || st.at<int>(i, cv::CC_STAT_AREA) > st.at<int>(i0, cv::CC_STAT_AREA)) i0 = i; if (!i0 || st.at<int>(i0, cv::CC_STAT_AREA) < s.total() * .003) { force = false; missed = true; return; } b = lb == i0; cur.touch = true; }
				auto m = cv::moments(b, true); double k = 240. / f.w; cur.mask = c; cur.one = b; cur_big = b; cur.area = m.m00 / (k * k); cur.c = {m.m10 / m.m00 / k, m.m01 / m.m00 / k};
			}
		}
		Mat c = f.color(), d; c.convertTo(d, CV_32FC3); if (sum.empty()) sum = d; else sum += d; if (++cnt < (mode == EMPTY ? 16 : 8)) return; Mat im; sum.convertTo(im, CV_8U, 1. / cnt); sum.release(); cnt = -1; still0 = -1; force = false; H.flash = 1; flash_t = f.t;
		if (mode == EMPTY) { plate = im; small0 = s.clone(); mode = PLACE; H.placed = 0; place_text(H); return; }
		Mat w; cv::dilate(cur_big, w, Mat::ones(5, 5, CV_8U)); cur.moving = cv::countNonZero(changed(s, first, ex, .10f, 7) & w) > s.total() * .0012; cur.img = im; add(); last_big = cur_big; last_s = s.clone(); H.placed = (uint32_t)shots.size(); place_text(H);
	}
	// The "empty" pad showed the mouse (region: small scale). The photo shows the pad there: put it in.
	void repair(const Mat &region, const Shot &by)
	{
		Mat r, a, g, p; cv::dilate(region, r, cv::getStructuringElement(cv::MORPH_ELLIPSE, {15, 15})); { Mat m; cv::dilate(by.mask & ~region, m, Mat::ones(5, 5, CV_8U)); r.setTo(0, m); } Mat ch = by.mask | r; auto k = Builder::ratio(by.img, plate, ch); cv::resize(r, a, plate.size(), 0, 0, cv::INTER_LINEAR); cv::GaussianBlur(a, a, {}, 5);
		by.img.convertTo(g, CV_32F); cv::multiply(g, cv::Scalar(1 / k[0], 1 / k[1], 1 / k[2]), g); plate.convertTo(p, CV_32F); for (int y = 0; y < p.rows; y++) for (int x = 0; x < p.cols; x++) if (float w = a.at<uchar>(y, x) / 255.f) p.at<cv::Vec3f>(y, x) += w * (g.at<cv::Vec3f>(y, x) - p.at<cv::Vec3f>(y, x));
		p.convertTo(plate, CV_8U); Mat l; cv::cvtColor(plate, l, cv::COLOR_BGR2GRAY); cv::resize(l, l, small0.size(), 0, 0, cv::INTER_AREA); l.convertTo(l, CV_32F); std::vector<float> v; for (int y = 0; y < l.rows; y++) for (int x = 0; x < l.cols; x++) if (!r.at<uchar>(y, x)) v.push_back((small0.at<float>(y, x) + 1) / (l.at<float>(y, x) + 1)); l *= Matcher::med(v); Mat in = r > 0; l.copyTo(small0, in);
	}
	void frame(const Frame &f, Head &H)
	{
		double t = f.t; if (t0 < 0) t0 = t; if (H.flash && t - flash_t > .5) H.flash = 0; Mat s, g = f.luma(); double k = 240. / f.w; cv::resize(g, s, {240, cvRound(f.h * k)}, 0, 0, cv::INTER_AREA); s.convertTo(s, CV_32F); if (!plate.empty() && small0.size() != s.size()) { say(H, P_ERROR, "映像の大きさが変わりました。最初からやり直してください / Video size changed; start again"); stop(); return; }
		Mat ex = quad_mask(H, s.size(), k); hist.push_back({t, s}); while (hist.size() > 2 && t - hist[1].first > .25) hist.pop_front(); if (t - hist[0].first < .2) return; if (autos && learn(s, ex, t, H.raw_n.load())) { still0 = -1; sum.release(); cnt = 0; if (debug) printf("%.2f left out %.1f%%, live %.1f%%\n", t, 100. * cv::countNonZero(skip) / skip.total(), 100. * cv::countNonZero(pass) / pass.total()); } if (!skip.empty()) { if (ex.empty()) ex = skip; else ex |= skip; } int tot = (int)s.total(); if (force) { by_hand(f, s, ex, H); return; } if (!autos) { still0 = -1; sum.release(); cnt = 0; return; } Mat dm = changed(s, hist[0].second, ex, .10f, skip.empty() && areas.empty() && mode == EMPTY ? 0.f : 7.f); if (!skip.empty()) cv::morphologyEx(dm, dm, cv::MORPH_OPEN, Mat::ones(2, 2, CV_8U)); Mat spot; if (mode == PLACE) {      // others keep moving next to the pad: only the thing that was put down has to rest
			Mat c; blob = pick(changed(s, small0, ex, .10f, 6), tot, c, s); blob_all = c; if (blob.empty()) { still0 = -1; sum.release(); cnt = 0; return; } cv::dilate(blob, spot, Mat::ones(11, 11, CV_8U)); int far_ = 0; { Mat o = dm & ~spot, z; if (!skip.empty()) { cv::dilate(skip, z, Mat::ones(9, 9, CV_8U)); o.setTo(0, z); } cv::morphologyEx(o, o, cv::MORPH_OPEN, Mat::ones(3, 3, CV_8U)); far_ = cv::countNonZero(o); } dm &= spot; if (far_ > tot * .004) { still0 = -1; sum.release(); cnt = 0; return; } }      // a hand is still on its way
		int diff = cv::countNonZero(dm), free_ = 0; if (!skip.empty() && mode == EMPTY) { Mat lb, st, ce, q; cv::dilate(skip, q, Mat::ones(9, 9, CV_8U)); int n = cv::connectedComponentsWithStats(dm, lb, st, ce); for (int i = 1; i < n; i++) if (cv::countNonZero(q & (lb == i))) free_ += st.at<int>(i, cv::CC_STAT_AREA); free_ = std::min(free_, (int)(tot * .006)); }      // somebody beside the pad leans a little further
		bool still = diff - free_ < tot * .0012; if (diff > tot * .01) moved = true;
		if (!still) { still0 = -1; sum.release(); cnt = 0; last.release(); if (t - t0 > 30 && mode == EMPTY && !moved) t0 = t; if (mode == EMPTY && t - t0 > 4 && t - t0 <= 25) say(H, P_EMPTY, "動き続けている部分 (モニターや体) を探しています。マウスにさわらず、手をパッドの外に出して待ってください / Looking for things that keep moving (monitor, yourself): do not touch the mouse, keep your hands off the pad"); if (mode == EMPTY && t - t0 > 25) say(H, P_EMPTY, "映像が止まりません。手をパッドの外に出し、マウスを動かさないでください。続くときは、カメラをパッドに寄せるか、モニターを「そのまま映す範囲」で囲んでください / The picture keeps changing: keep your hands off the pad and do not move the mouse. If it goes on, move the camera closer to the pad or cover the monitor with the pass-through area"); return; }
		if (still0 < 0) still0 = t; double need = mode == EMPTY ? (moved ? 1.5 : 10) : .6; if (t - still0 < need || cnt < 0) return;
		if (mode == PLACE && !cnt) {
			Mat c = blob.clone(), lb, st, ce; int nl = cv::connectedComponentsWithStats(c, lb, st, ce), bi = 0; for (int i = 1; i < nl; i++) if (!bi || st.at<int>(i, cv::CC_STAT_AREA) > st.at<int>(bi, cv::CC_STAT_AREA)) bi = i;
			int area = bi ? st.at<int>(bi, cv::CC_STAT_AREA) : 0; if (area < tot * .003 || area > tot * .45) { cnt = -1; return; }
			if (t - still0 < 5 && skin(f, lb == bi) > tot * .001) { asked = true; say(H, P_PLACE, "手が写っています。マウスから手を離して、パッドの外に出してください / Your hand is in view: let go of the mouse and take the hand off the pad"); return; }      // a mouse in the colour of skin still gets its turn after 5 s
			if (asked) { asked = false; place_text(H); } cur.mask = blob_all.clone(); Mat big = lb == bi; cur.area = area / (k * k); cur.c = {ce.at<double>(bi, 0) / k, ce.at<double>(bi, 1) / k}; cur_big = big; cur.one = big; replace = false; cur.moving = cur.touch = false;
			if (!shots.empty() && !last_big.empty()) { Mat p = last_big; int in = cv::countNonZero(p & big), pa = cv::countNonZero(p); bool lens = cv::norm(s, last_s, cv::NORM_L1) / tot < .35; if (lens) { cnt = -1; return; } if (in > .85 * area && area < .8 * pa) replace = true; else if (in > .85 * pa && pa < .8 * area) { cnt = -1; return; } }
		}
		Mat c = f.color(), d; c.convertTo(d, CV_32FC3); if (sum.empty()) sum = d; else sum += d; if (++cnt < (mode == EMPTY ? 16 : 8)) return; Mat im; sum.convertTo(im, CV_8U, 1. / cnt); sum.release(); cnt = -1; H.flash = 1; flash_t = t;
		if (mode == EMPTY) { plate = im; small0 = s.clone(); mode = PLACE; H.placed = 0; place_text(H); if (debug) printf("%.2f empty pad\n", t); return; }
		cur.img = im; add();  last_big = cur_big; last_s = s.clone(); H.placed = (uint32_t)std::min<size_t>(shots.size(), MAXEX); place_text(H); if (debug) printf("%.2f shot %d%s at %.0f,%.0f area %.0f\n", t, (int)shots.size() - 1, replace ? " (replaced)" : "", cur.c.x, cur.c.y, cur.area);
	}
	bool finish(const std::string &path, Head &H, std::string &err)
	{
		if (plate.empty()) { err = "先に空のパッドを撮ってください / Take the empty pad first"; return false; }
		Builder B; B.debug = debug; if (hook) B.hook = hook; B.plate = plate; B.shots = shots; B.quad = live(H, plate.size()); if (keep) keep(path, plate, shots, B.quad); B.forward = (int)H.forward; Profile P; bool ok = B.build(P); if (ok) H.placed = (uint32_t)P.ex.size(); if (!ok) { err = B.err + "  (「2」で写真を足せます / press 2 to add photos)"; return false; }
		if (!P.save(path)) { err = "登録データを保存できませんでした / Could not save the profile"; return false; } stop(); return true;
	}
	std::function<void(const char *, const Mat &)> hook;
	std::function<void(const std::string &, const Mat &, const std::vector<Shot> &, const Mat &)> keep;      // for looking into failed setups
	Shot cur; Mat cur_big, last_big, last_s, blob, blob_all, first; bool replace = false, asked = false, missed = false;      // asked: a hand is in view; missed: pressed the shutter without a mouse
};
}
