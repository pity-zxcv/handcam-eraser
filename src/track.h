// SPDX-License-Identifier: GPL-3.0-or-later
// Finds the uncovered front of the mouse (wheel and button gaps) in each camera image.
#pragma once
#include "predict.h"
#include "profile.h"
#include <opencv2/imgproc.hpp>
#include <deque>
#include <functional>
#include <future>
#include <map>
#include <memory>
#include <mutex>
#include <numeric>
namespace hc {
constexpr int TW = 52, TH = 62, AX = 26, AY = 24;          // template in half work px and its anchor
struct Meas { double s = 0, x = 0, y = 0, th = 0; int k = -1, state = 2; bool line = false; };   // state: 0 seen, 1 estimated, 2 lost, 3 maybe lifted, 4 only colour and outline seen

struct Frame {                                              // one camera image, converted on demand
	int w = 0, h = 0, fmt = 0; cv::Mat P[3]; float m[16], lo[3], hi[3]; double t = 0; uint64_t ts = 0; bool toned = false; float ta[3], tb[3]; double ya = 1, yb = 0;      // toned: colours are given as they would have been at registration
	static int strips(int rows, int i, int n) { return i >= n ? rows : rows / 2 * i / n * 2; }
	// Brightness at full size, in four parts at once; buf is kept from picture to picture, so that no fresh memory has to be set up.
	template<class E> void luma(cv::Mat &buf, E each4, double k = 1, double c = 0) const
	{
		const bool rgb = fmt >= 6 && fmt <= 8, two = P[0].channels() == 2; const float a = rgb ? 0 : lo[0] * 255, b = rgb ? 255 : hi[0] * 255; const bool wide = a > 1; const double k1 = wide ? 255 / (b - a) : 1, c1 = wide ? -a * 255 / (b - a) : 0; buf.create(P[0].rows, w, CV_8U);
		uchar t[256]; for (int i = 0; i < 256; i++) t[i] = cv::saturate_cast<uchar>(k * cv::saturate_cast<uchar>(k1 * i + c1) + c); const bool plain = !wide && k == 1 && c == 0; const cv::Mat lut(1, 256, CV_8U, t);
		each4([&](size_t i) { const int u = strips(buf.rows, (int)i, 4), v = strips(buf.rows, (int)i + 1, 4); if (u >= v) return; cv::Mat o = buf.rowRange(u, v); const cv::Mat s = P[0](cv::Rect(0, u, std::min(w, P[0].cols), v - u)); if (rgb) cv::cvtColor(s, o, fmt == 6 ? cv::COLOR_RGBA2GRAY : cv::COLOR_BGRA2GRAY); else if (two) cv::extractChannel(s, o, fmt == 5 ? 1 : 0); else s.copyTo(o); if (!plain) cv::LUT(o, lut, o); });
	}
	cv::Mat luma() const
	{
		cv::Mat y;
		if (fmt >= 6 && fmt <= 8) { cv::cvtColor(P[0], y, fmt == 6 ? cv::COLOR_RGBA2GRAY : cv::COLOR_BGRA2GRAY); return y; }
		if (P[0].channels() == 2) cv::extractChannel(P[0], y, fmt == 5 ? 1 : 0); else y = P[0];
		float a = lo[0] * 255, b = hi[0] * 255; if (a > 1) { cv::Mat z; y.convertTo(z, CV_8U, 255 / (b - a), -a * 255 / (b - a)); return z; }
		return y;
	}
	cv::Vec3f bgr(int x, int y) const
	{
		x = std::clamp(x, 0, w - 1); y = std::clamp(y, 0, h - 1); float c[3];
		if (fmt >= 6 && fmt <= 8) { auto v = P[0].at<cv::Vec4b>(y, x); return fmt == 6 ? cv::Vec3f(v[2], v[1], v[0]) : cv::Vec3f(v[0], v[1], v[2]); }
		if (P[0].channels() == 2) { const uint8_t *r = P[0].ptr(y); int b = x / 2 * 4, yo = fmt == 5 ? 1 : 0, uo = fmt == 4 ? 1 : fmt == 5 ? 0 : 3, vo = fmt == 4 ? 3 : fmt == 5 ? 2 : 1; c[0] = r[x * 2 + yo]; c[1] = r[b + uo]; c[2] = r[b + vo]; }
		else {
			c[0] = P[0].at<uint8_t>(y, x); int cx = x * P[1].cols / w, cy = y * P[1].rows / h;
			if (P[2].empty()) { auto v = P[1].at<cv::Vec2b>(cy, cx); c[1] = v[0]; c[2] = v[1]; } else { c[1] = P[1].at<uint8_t>(cy, cx); c[2] = P[2].at<uint8_t>(cy, cx); }
		}
		for (int i = 0; i < 3; i++) c[i] = std::clamp(c[i] / 255.f, lo[i], hi[i]);
		cv::Vec3f o; for (int i = 0; i < 3; i++) o[2 - i] = std::clamp((m[i * 4] * c[0] + m[i * 4 + 1] * c[1] + m[i * 4 + 2] * c[2] + m[i * 4 + 3]) * 255.f, 0.f, 255.f);
		if (toned) for (int i = 0; i < 3; i++) o[i] = std::clamp(o[i] * ta[i] + tb[i], 0.f, 255.f);
		return o;
	}
	cv::Mat color() const { cv::Mat o(h, w, CV_8UC3); for (int y = 0; y < h; y++) for (int x = 0; x < w; x++) { auto v = bgr(x, y); o.at<cv::Vec3b>(y, x) = cv::Vec3b(cv::saturate_cast<uchar>(v[0]), cv::saturate_cast<uchar>(v[1]), cv::saturate_cast<uchar>(v[2])); } return o; }
};

inline double para(double a, double b, double c) { double d = a - 2 * b + c; return std::abs(d) < 1e-9 ? 0 : std::clamp(.5 * (a - c) / d, -.5, .5); }

struct Matcher {
	struct Item { cv::Mat ft, gray; V2 arc, at; double th; cv::Vec3f col[5]; };
	std::vector<Item> it; cv::Mat plate_ft, mask, plate, bare; cv::Matx23d inv; int W = 0, H = 0, morph = cv::MORPH_BLACKHAT; cv::Mat tone; std::vector<int> coarse;
	std::vector<cv::Rect> blocks; std::map<int, cv::Mat> cache; std::mutex mu; cv::Mat el = cv::Mat::ones(13, 13, CV_8U);
	static constexpr double PU[5][2] = {{-48, -12}, {48, -12}, {-25, -28}, {25, -28}, {-65, 12}};

	cv::Mat feature(const cv::Mat &half) const { cv::Mat f; if (tone.empty()) cv::morphologyEx(half, f, morph, el); else { cv::LUT(half, tone, f); cv::GaussianBlur(f, f, {3, 3}, 0); cv::morphologyEx(f, f, morph, el); f.convertTo(f, CV_8U, 2.5); } cv::min(f, 65, f); return f; }
	// mode bit 0: bright gaps instead of dark ones; bit 1: dark mouse, so stretch the dark tones
	void set_mode(uint32_t m) { morph = m & 1 ? cv::MORPH_TOPHAT : cv::MORPH_BLACKHAT; tone.release(); if (m & 2) { tone.create(1, 256, CV_8U); for (int i = 0; i < 256; i++) tone.at<uchar>(0, i) = cv::saturate_cast<uchar>(255 * std::log(1 + i / 10.) / std::log(26.5)); } }
	static cv::Mat affine(V2 c, double deg, V2 to) { cv::Mat m = cv::getRotationMatrix2D(cv::Point2f((float)c.x, (float)c.y), deg, 1); m.at<double>(0, 2) += to.x - c.x; m.at<double>(1, 2) += to.y - c.y; return m; }
	void init(const Profile &p)
	{
		W = p.W; H = p.H; set_mode(p.tophat); cv::Matx23d M(p.M); cv::invertAffineTransform(M, inv); it.clear(); cache.clear(); moved_by = {};
		cv::Mat bgra(H, W, CV_8UC4, (void *)p.plate.d.data()), g, a; cv::cvtColor(bgra, plate, cv::COLOR_BGRA2BGR); cv::cvtColor(plate, g, cv::COLOR_BGR2GRAY); cv::resize(g, g, {}, .5, .5, cv::INTER_AREA);
		cv::GaussianBlur(g, bare, {0, 0}, 2); cv::resize(bare, bare, {}, .5, .5, cv::INTER_AREA); cv::dilate(feature(g), plate_ft, cv::Mat::ones(3, 3, CV_8U)); cv::extractChannel(bgra, a, 3); cv::resize(a, a, {}, .5, .5, cv::INTER_AREA); cv::dilate(a > 100, mask, cv::Mat::ones(15, 15, CV_8U));
		for (auto &e : p.ex) {
			Item i; cv::Mat c(e.img.h, e.img.w, CV_8UC4, (void *)e.img.d.data()), b, gr; cv::cvtColor(c, b, cv::COLOR_BGRA2BGR); cv::cvtColor(b, gr, cv::COLOR_BGR2GRAY);
			cv::copyMakeBorder(gr, gr, 0, gr.rows & 1, 0, gr.cols & 1, cv::BORDER_REPLICATE); cv::resize(gr, i.gray, {}, .5, .5, cv::INTER_AREA); i.ft = feature(i.gray); i.arc = {e.cx / 2., e.cy / 2.}; i.at = {e.ax, e.ay}; i.th = e.th;
			for (int k = 0; k < 5; k++) { V2 q = rot(e.th, {PU[k][0], PU[k][1]}); cv::Rect r(cvRound(e.cx + q.x) - 5, cvRound(e.cy + q.y) - 5, 11, 11); r &= cv::Rect(0, 0, b.cols, b.rows); auto m = r.area() ? cv::mean(b(r)) : cv::Scalar(); i.col[k] = {(float)m[0], (float)m[1], (float)m[2]}; }
			it.push_back(i);
		}
		// three photos under different light for the full search: middle, left, right
		std::vector<int> o(it.size()); std::iota(o.begin(), o.end(), 0); std::sort(o.begin(), o.end(), [&](int x, int y) { return it[x].at.x < it[y].at.x; });
		coarse = {o[o.size() / 2]}; if (o.size() > 2) { coarse.push_back(o[o.size() / 8]); coarse.push_back(o[o.size() - 1 - o.size() / 8]); }
		blocks.clear(); int bw = W / 9, bh = H / 7;
		for (int y = 0; y < 7; y++) for (int x = 0; x < 9; x++) { cv::Rect r(x * bw + bw / 6, y * bh + bh / 6, bw * 2 / 3, bh * 2 / 3); if (!cv::countNonZero(mask(cv::Rect(r.x / 2, r.y / 2, r.width / 2, r.height / 2))) && cv::mean(plate(r))[1] > 12) blocks.push_back(r); }
	}
	V2 moved_by;      // how far the camera was knocked since the registration, work px
	void knock(V2 d) { moved_by = moved_by + d; inv(0, 2) += inv(0, 0) * d.x + inv(0, 1) * d.y; inv(1, 2) += inv(1, 0) * d.x + inv(1, 1) * d.y; }
	// Where each point of the work image lies in the camera picture, in whole px and 1/32 of them. Always the same, so it is worked out only once.
	struct Way { cv::Matx23d m; cv::Mat xy, part; }; mutable std::shared_ptr<const Way> way;
	static std::shared_ptr<const Way> make_way(const cv::Matx23d &m, cv::Size s)
	{
		auto w = std::make_shared<Way>(); w->m = m; w->xy.create(s, CV_16SC2); w->part.create(s, CV_16UC1);
		for (int y = 0; y < s.height; y++) { auto *p = w->xy.ptr<cv::Vec2s>(y); auto *q = w->part.ptr<ushort>(y); for (int x = 0; x < s.width; x++) { const int u = cvFloor((m(0, 0) * x + m(0, 1) * y + m(0, 2)) * 32 + .5), v = cvFloor((m(1, 0) * x + m(1, 1) * y + m(1, 2)) * 32 + .5); p[x] = {cv::saturate_cast<short>(u >> 5), cv::saturate_cast<short>(v >> 5)}; q[x] = (ushort)((v & 31) * 32 + (u & 31)); } }
		return w;
	}
	cv::Mat work(const Frame &f) const                      // half-size grey work image
	{
		thread_local cv::Mat buf; const bool as_is = !f.toned && f.fmt < 3 && f.lo[0] * 255 <= 1; if (!as_is) f.luma(buf, [](auto part) { each(4, true, part); }, f.toned ? f.ya : 1, f.toned ? f.yb : 0); cv::Mat y = as_is ? f.P[0] : buf, o; cv::Matx22d R(inv(0, 0) * 2, inv(0, 1) * 2, inv(1, 0) * 2, inv(1, 1) * 2); double step = std::hypot(R(0, 0), R(1, 0));
		if (step > 1.5) { int k = (int)step | 1; cv::Mat z; cv::blur(y, z, {k, k}); y = z; }
		cv::Matx23d m(R(0, 0), R(0, 1), inv(0, 2) + (R(0, 0) + R(0, 1)) / 2 - .5, R(1, 0), R(1, 1), inv(1, 2) + (R(1, 0) + R(1, 1)) / 2 - .5);
		o.create(H / 2, W / 2, CV_8U); std::shared_ptr<const Way> t = std::atomic_load(&way); if (!t || t->m != m || t->xy.size() != o.size()) std::atomic_store(&way, t = make_way(m, o.size()));
		each(6, true, [&](size_t i) { const int a = o.rows * (int)i / 6, b = o.rows * ((int)i + 1) / 6; cv::Mat z = o.rowRange(a, b); cv::remap(y, z, t->xy.rowRange(a, b), t->part.rowRange(a, b), cv::INTER_LINEAR, cv::BORDER_REPLICATE); }); return o;
	}
	cv::Vec3f sample(const Frame &f, double x, double y) const { x += .5; y += .5; return f.bgr((int)std::floor(inv(0, 0) * x + inv(0, 1) * y + inv(0, 2)), (int)std::floor(inv(1, 0) * x + inv(1, 1) * y + inv(1, 2))); }
	bool colour_ok(const Frame &f, const Meas &q) const      // same colours as the registered photo, not skin or pad artwork
	{
		int n = 0; const Item &i = it[q.k];
		for (int k = 0; k < 5; k++) {
			V2 p = V2{q.x, q.y} + rot(q.th, {PU[k][0], PU[k][1]}); if (p.x < 6 || p.y < 6 || p.x > W - 7 || p.y > H - 7) continue;
			cv::Vec3f s(0, 0, 0); for (int a = -4; a <= 4; a += 2) for (int b = -4; b <= 4; b += 2) s += sample(f, p.x + a, p.y + b); s *= 1 / 25.f; const cv::Vec3f &e = i.col[k];
			n += std::abs((s[2] - s[0]) - (e[2] - e[0])) < 30 && std::abs((s[2] - s[1]) - (e[2] - e[1])) < 26 && s[1] > e[1] * .55 - 6 && s[1] < e[1] * 1.7 + 25;
		}
		return n >= 4;
	}
	// average of the picture along a straight way of v px (motion blur); m = border that o has around the wanted size
	static cv::Mat smear(const cv::Mat &o, V2 v, int m)
	{
		const int n = std::min(255, (int)std::ceil(std::max(std::abs(v.x), std::abs(v.y))) + 1), w = o.cols - 2 * m, h = o.rows - 2 * m; cv::Mat r(h, w, CV_8U); std::vector<cv::Point> d(n); for (int i = 0; i < n; i++) { const double f = n > 1 ? (double)i / (n - 1) - .5 : 0; d[i] = {std::clamp(cvRound(v.x * f), -m, m), std::clamp(cvRound(v.y * f), -m, m)}; }
		std::vector<uint16_t> sum(w); const float k = 1.f / n;
		for (int y = 0; y < h; y++) { std::fill(sum.begin(), sum.end(), (uint16_t)0); uint16_t *s = sum.data(); for (auto &q : d) { const uint8_t *p = o.ptr(y + m + q.y) + m + q.x; for (int x = 0; x < w; x++) s[x] = (uint16_t)(s[x] + p[x]); } uint8_t *z = r.ptr(y); for (int x = 0; x < w; x++) z[x] = (uint8_t)(int)(s[x] * k + .5f); }
		return r;
	}
	cv::Mat templ(int k, int a, const V2 *ker)
	{
		if (!ker) { std::lock_guard<std::mutex> l(mu); auto c = cache.find(k * 1000 + a); if (c != cache.end()) return c->second; }
		const Item &i = it[k]; cv::Mat o;
		if (!ker) { cv::warpAffine(i.ft, o, affine(i.arc, i.th - a, {AX, AY}), {TW, TH}); std::lock_guard<std::mutex> l(mu); cache[k * 1000 + a] = o; return o; }
		const int e = 8, b = std::min(60, (int)std::ceil(std::max(std::abs(ker->x), std::abs(ker->y)) / 2) + 1); cv::warpAffine(i.gray, o, affine(i.arc, i.th - a, {(double)(AX + e + b), (double)(AY + e + b)}), {TW + 2 * (e + b), TH + 2 * (e + b)}, cv::INTER_LINEAR, cv::BORDER_REPLICATE); return feature(smear(o, *ker, b))(cv::Rect(e, e, TW, TH)).clone();
	}
	static cv::Mat contrast(const cv::Mat &ft, cv::Size b)
	{
		cv::Mat f, m, v; ft.convertTo(f, CV_32F); cv::boxFilter(f, m, -1, b, {0, 0}, true, cv::BORDER_CONSTANT); cv::sqrBoxFilter(f, v, CV_32F, b, {0, 0}, true, cv::BORDER_CONSTANT); v = cv::max(v - m.mul(m), 0);
		cv::Mat r = v / (v + 36.); cv::sqrt(r, r); return r(cv::Rect(0, 0, ft.cols - b.width + 1, ft.rows - b.height + 1));
	}
	std::vector<int> closest(V2 p, double th, int n) const { std::vector<int> o(it.size()); std::iota(o.begin(), o.end(), 0); auto d = [&](int i) { return std::hypot((p.x - it[i].at.x) / 350, (p.y - it[i].at.y) / 350, (th - it[i].th) / 12); }; std::sort(o.begin(), o.end(), [&](int a, int b) { return d(a) < d(b); }); if ((int)o.size() > n) o.resize(n); return o; }
	Meas local(const cv::Mat &g, V2 p, double th0, const V2 *ker = nullptr, int pad = 0, int span = 12, bool par = false)
	{
		int hw = 60 + pad / 2, hh = 66 + pad / 2, x = cvRound(p.x / 2) - hw, y = cvRound(p.y / 2) - hh; cv::Mat roi, ft; cv::Rect r(x, y, 2 * hw, 2 * hh), in = r & cv::Rect(0, 0, g.cols, g.rows); Meas best; best.x = p.x; best.y = p.y; best.th = th0; best.k = 0;
		if (in.width < 20 || in.height < 20) return best;
		cv::copyMakeBorder(g(in), roi, in.y - r.y, r.br().y - in.br().y, in.x - r.x, r.br().x - in.br().x, cv::BORDER_REPLICATE); ft = feature(roi); cv::Mat wt = contrast(ft, {TW, TH}), ft2, wt2; const bool coarse_first = par && pad >= 0; if (coarse_first) { cv::resize(ft, ft2, {}, .5, .5, cv::INTER_AREA); wt2 = contrast(ft2, {TW / 2, TH / 2}); }
		auto ks = closest(p, th0, 2); std::vector<Meas> out(ks.size(), best);
		auto one = [&](size_t idx) {
			int k = ks[idx]; Meas &best = out[idx];
			struct R { double v; cv::Point l; cv::Mat r; }; std::map<int, R> res;
			auto run = [&](std::vector<int> A) { A.erase(std::remove_if(A.begin(), A.end(), [&](int a) { return res.count(a) || a < -60 || a > 60; }), A.end()); std::vector<R> O(A.size()); const size_t parts = par && ker ? std::min<size_t>(3, A.size()) : 1; each(parts, par, [&](size_t j) { for (size_t i = j; i < A.size(); i += parts) { R &o = O[i]; cv::matchTemplate(ft, templ(k, A[i], ker), o.r, cv::TM_CCOEFF_NORMED); o.r = o.r.mul(wt); cv::minMaxLoc(o.r, nullptr, &o.v, nullptr, &o.l); } }); for (size_t i = 0; i < A.size(); i++) res[A[i]] = O[i]; };
			auto top = [&] { int b = res.begin()->first; for (auto &q : res) if (q.second.v > res[b].v) b = q.first; return b; };
			int c = cvRound(th0); std::vector<int> A; for (int a = c - span; a <= c + span; a += 3) A.push_back(a);
			if (coarse_first && A.size() > 3) {      // first at half the size, then only next to the best angle
				std::vector<double> v(A.size(), -1); each(par ? 3 : 1, par, [&](size_t j) { for (size_t i = j; i < A.size(); i += par ? 3 : 1) { if (std::abs(A[i]) > 60) continue; cv::Mat t, o; cv::resize(templ(k, A[i], ker), t, {TW / 2, TH / 2}, 0, 0, cv::INTER_AREA); cv::matchTemplate(ft2, t, o, cv::TM_CCOEFF_NORMED); o = o.mul(wt2); cv::minMaxLoc(o, nullptr, &v[i]); } });
				const int m = A[std::max_element(v.begin(), v.end()) - v.begin()]; A = {m - 2, m, m + 2};
			}
			run(A); if (res.empty()) return;
			int b = top(); if (coarse_first) run({b - 1, b, b + 1}); else run({b - 2, b - 1, b, b + 1, b + 2}); b = top(); R &q = res[b]; int i = q.l.x, j = q.l.y; double v = q.v, dx = 0, dy = 0, da = 0;
			if (i > 0 && i < q.r.cols - 1) dx = para(q.r.at<float>(j, i - 1), v, q.r.at<float>(j, i + 1)); if (j > 0 && j < q.r.rows - 1) dy = para(q.r.at<float>(j - 1, i), v, q.r.at<float>(j + 1, i));
			if (res.count(b - 1) && res.count(b + 1)) da = para(res[b - 1].v, v, res[b + 1].v);
			if (v > best.s) { best.s = v; best.x = 2 * (x + i + dx + AX); best.y = 2 * (y + j + dy + AY); best.th = b + da; best.k = k; }
		};
		each(ks.size(), par, one); for (auto &o : out) if (o.s > best.s) best = o; return best;
	}
	// coarse search at quarter size, then verify the best few. near_ = only around p.
	std::function<bool(const cv::Mat &, Meas &)> everywhere;      // set by the follower: looks for the lines of the mouse in the whole picture
	Meas search(const cv::Mat &g, const Frame &f, int n, const V2 *p, double th, bool parallel)
	{
		if (!p && everywhere) { Meas z; if (everywhere(g, z)) { z.state = 5; return z; } }
		const int rad = 170; int x0 = 0, y0 = 0; cv::Rect r(0, 0, g.cols, g.rows); std::vector<int> A, ks = coarse;
		if (p) { r = cv::Rect(cvRound(p->x / 2) - rad, cvRound(p->y / 2) - rad, 2 * rad, 2 * rad) & r; r.x &= ~1; r.y &= ~1; for (int a = -28; a <= 28; a += 7) A.push_back((int)std::clamp(th + a, -45., 45.)); ks = closest(*p, th, 2); }
		else for (int a = -42; a <= 42; a += 7) A.push_back(a);
		Meas best; if (p) { best.x = p->x; best.y = p->y; best.th = th; } if (r.width < 80 || r.height < 80) return best; x0 = r.x; y0 = r.y;
		cv::Mat ft = feature(g(r)); cv::subtract(ft, plate_ft(r), ft); ft.setTo(0, mask(r)); cv::Mat q; cv::resize(ft, q, {}, .5, .5, cv::INTER_AREA); cv::Size bx(TW / 2, TH / 2); cv::Mat w = contrast(q, bx);
		std::vector<std::vector<Meas>> C(ks.size());
		auto job = [&](size_t i) { for (int a : A) { cv::Mat t, m; cv::resize(templ(ks[i], a, nullptr), t, bx, 0, 0, cv::INTER_AREA); cv::matchTemplate(q, t, m, cv::TM_CCOEFF_NORMED); m = m.mul(w); double v; cv::Point l; cv::minMaxLoc(m, nullptr, &v, nullptr, &l); Meas o; o.s = v; o.x = 2 * (x0 + 2 * l.x + AX); o.y = 2 * (y0 + 2 * l.y + AY); o.th = a; o.k = ks[i]; C[i].push_back(o); } };
		each(ks.size(), parallel, job); std::vector<Meas> L, S; for (auto &c : C) L.insert(L.end(), c.begin(), c.end()); std::sort(L.begin(), L.end(), [](const Meas &a, const Meas &b) { return a.s > b.s; });
		for (auto &c : L) { bool dup = false; for (auto &o : S) dup |= std::abs(o.x - c.x) + std::abs(o.y - c.y) < 40; if (dup || !colour_ok(f, c)) continue; S.push_back(c); if ((int)S.size() >= n) break; }
		std::vector<Meas> R(S.size()); each(S.size(), parallel, [&](size_t i) { R[i] = local(g, {S[i].x, S[i].y}, S[i].th, nullptr, 0, 9); }); for (auto &o : R) if (o.s > best.s) best = o; return best;
	}
	template<class F> static void each(size_t n, bool par, F f) { if (!par || n < 2) { for (size_t i = 0; i < n; i++) f(i); return; } std::vector<std::future<void>> v; for (size_t i = 1; i < n; i++) v.push_back(std::async(std::launch::async, f, i)); f(0); for (auto &x : v) x.get(); }
	cv::Vec3f light(const Frame &f) const                    // live brightness relative to the registered pad
	{
		std::vector<float> r[3];
		for (auto &b : blocks) { std::vector<float> v[3], q[3]; for (int y = b.y; y < b.br().y; y += std::max(4, b.height / 9)) for (int x = b.x; x < b.br().x; x += std::max(4, b.width / 9)) { auto s = sample(f, x, y); auto p = plate.at<cv::Vec3b>(y, x); for (int c = 0; c < 3; c++) { v[c].push_back(s[c]); q[c].push_back(p[c]); } } for (int c = 0; c < 3; c++) r[c].push_back(med(v[c]) / std::max(1.f, med(q[c]))); }
		cv::Vec3f o(1, 1, 1); if (blocks.size() < 3) return o;
		// a hand only darkens or recolours blocks, so use the ones closest to "all channels changed alike"
		std::vector<std::pair<float, int>> z; for (size_t i = 0; i < r[0].size(); i++) { float a = std::max({r[0][i], r[1][i], r[2][i]}), b = std::min({r[0][i], r[1][i], r[2][i]}); z.push_back({(a - b) / std::max(a, .01f) + .3f * std::abs(r[1][i] - 1), (int)i}); } std::sort(z.begin(), z.end()); z.resize(std::max<size_t>(3, z.size() / 2));
		for (int c = 0; c < 3; c++) { std::vector<float> v; for (auto &q : z) v.push_back(r[c][q.second]); o[c] = std::clamp(med(v), .75f, 1.3f); } return o;
	}
	static float med(std::vector<float> &v) { if (v.empty()) return 1; std::nth_element(v.begin(), v.begin() + v.size() / 2, v.end()); return v[v.size() / 2]; }
	bool shift(const cv::Mat &g, V2 &o) const                // has the camera or pad moved?
	{
		cv::Mat p; cv::cvtColor(plate, p, cv::COLOR_BGR2GRAY); cv::resize(p, p, {}, .5, .5, cv::INTER_AREA); std::vector<float> X, Y; cv::Mat win; cv::createHanningWindow(win, {96, 96}, CV_32F);
		for (auto &b : blocks) { cv::Rect r((b.x + b.width / 2) / 2 - 48, (b.y + b.height / 2) / 2 - 48, 96, 96); if ((r & cv::Rect(0, 0, g.cols, g.rows)) != r) continue; cv::Mat a, c; p(r).convertTo(a, CV_32F); g(r).convertTo(c, CV_32F); double q; auto d = cv::phaseCorrelate(a, c, win, &q); if (q > .35 && std::hypot(d.x, d.y) < 40) { X.push_back((float)d.x * 2); Y.push_back((float)d.y * 2); } }
		if (X.size() < 4) return false; o = {med(X), med(Y)}; return true;
	}
};

// Keeps the search window on the mouse from frame to frame.
struct Follower {
	Matcher &m; const double *A, *w; bool have = false; V2 x; double th = 0, om = 0; int miss = 0, lift = 0, behind = 0; V2 sum; static constexpr double OK = .58, NEAR_ = .42, WEAK = .54;
	std::future<Meas> job; V2 job_sum; Meas cand; V2 cand_sum; bool sure = false, stale = false;      // stale: found in a picture some time ago, the mouse may have moved on
	// ob: outline fit minus wheel fit, in the mouse's own axes
	std::function<Meas(const Frame &, V2, double, int, int)> outline; std::function<Meas(const Frame &)> anywhere; std::function<double(V2, double)> contrast; V2 ob, air, by_counts, flow; bool counted = false; int on = 0, soft = 0, tick = 0; double since = 0; static constexpr double SEEN = .15, HOLD = 2, FAINT = .9;   // seconds, not pictures: a faster computer must not give up sooner
	double away(double t) const { return miss ? t - since : 0; }      // how long nothing of it was seen
	Follower(Matcher &mm, const double *a, const double *ww) : m(mm), A(a), w(ww) {}
	~Follower() { if (job.valid()) job.wait(); }
	// Mouse lost: look for its colour and outline in the whole picture, at once.
	bool rescue(const cv::Mat &g, const std::shared_ptr<Frame> &f, Meas &q)
	{
		if (!anywhere) return false; Meas r = anywhere(*f); if (r.s < (have ? .03 : .10)) return false; if (have && away(f->t) < 1 && len(V2{r.x, r.y} - x) > 700) return false;      // seen a moment ago and now as far off as the pad is wide: another mouse
		Meas o = outline(*f, {r.x, r.y}, usual({r.x, r.y}, r.th), 6, pn < 90 || pe > 8 ? 16 : 8); if (banned({o.x, o.y})) return false; o.th = usual({o.x, o.y}, o.th);
		// where the mouse looks much like the pad, little evidence is normal: accept it within reach of the last place
		if (o.s < SEEN + .02 && !(have && away(f->t) < FAINT && o.s > .045 && contrast({o.x, o.y}, o.th) > .5 && len(V2{o.x, o.y} - x) < 260 + 60 * miss)) return false;
		V2 c = V2{o.x, o.y} - rot(o.th, ob); Meas z = m.local(g, c, o.th, nullptr, 20, 9, true); if (z.s >= OK && len(V2{z.x, z.y} - c) < 60 && m.colour_ok(*f, z)) { q = z; q.state = 0; } else { q = o; q.x = c.x; q.y = c.y; q.state = 4; }
		have = true; x = {q.x, q.y}; th = q.th; om = 0; miss = 0; lift = 2; soft = 1; cand = {}; return true;
	}
	// The arm turns around the elbow, so the angle of the mouse mostly follows from its place on the pad. Learned while the wheel is visible.
	cv::Matx33d pa = cv::Matx33d::zeros(); cv::Vec3d pb{0, 0, 0}; int pn = 0; double pe = 100;
	static cv::Vec3d at(V2 p) { return {1, (p.x - 800) / 500, (p.y - 600) / 500}; }
	double usual(V2 p, double other) const { if (pn < 90 || pe > 8) return other; cv::Vec3d c; cv::Matx33d a = pa + cv::Matx33d::diag({.02, .5, .5}); if (!cv::solve(a, pb, c, cv::DECOMP_CHOLESKY)) return other; return std::clamp(c.dot(at(p)), -50., 50.); }
	void learn_usual(V2 p, double a) { if (pn >= 90 || pn % 10 == 9) pe += .02 * (std::min(30., std::abs(usual(p, a) - a)) - pe); if (pn < 90) pe = 5; cv::Vec3d v = at(p); pa = pa * .995 + v * v.t(); pb = pb * .995 + v * a; pn++; }
	// The pad stands still: a "mouse" that stays put while the counts say it moves is a piece of the background. Avoid that place until the wheel is seen again.
	bool same = false;      // the camera sent the last picture once more: standing still in it means nothing
	double lead = 0, along = 0; V2 ban{-1e9, -1e9};
	bool follows(V2 d, V2 u) { double l = len(u); if (l < 3 || same) return true; lead += l; along += std::min(l, (d.x * u.x + d.y * u.y) / l); if (lead > 250) { bool ok = along > .35 * lead; lead = along = 0; if (!ok) { ban = x; return false; } } return true; }
	bool banned(V2 p) const { return len(p - ban) < 220; }
	void reset() { have = false; miss = lift = soft = 0; om = 0; cand = {}; last_g.release(); step = {}; }
	// A weak match counts once it has travelled with the mouse counts; hands and pad artwork that merely look alike do not.
	bool agrees(const Meas &q)
	{
		if (cand.k >= 0) {
			V2 v = rot((cand.th + q.th) / 2, move(sum - cand_sum)); double l = len(v), e = len(V2{q.x - cand.x, q.y - cand.y} - v); bool fit = e < 12 + .12 * l && std::abs(q.th - cand.th) < 10 + .02 * l;
			if (fit && l >= 50) { cand = {}; return true; } if (fit) return false;          // same thing, not enough movement yet
		}
		cand = q; cand_sum = sum; return false;
	}
	V2 move(V2 c) const { return {A[0] * c.x + A[1] * c.y, A[2] * c.x + A[3] * c.y}; }
	Meas find(const cv::Mat &g, const std::shared_ptr<Frame> &f, int n, const V2 *p, double t0)
	{
		sure = false;
		if (job.valid() && job.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
			Meas r = job.get();
			if (r.state == 5) { V2 v = rot(r.th, move(sum - job_sum)); r.x += v.x; r.y += v.y; r.s = OK + .06; sure = stale = true; cand = {}; ban = {-1e9, -1e9}; return r; }
			if (r.s >= WEAK) { V2 v = rot(r.th, move(sum - job_sum)); Meas q = m.local(g, {r.x + v.x, r.y + v.y}, r.th, nullptr, 40, 15); if (q.s >= WEAK && m.colour_ok(*f, q) && (q.s >= OK + .04 || agrees(q))) { sure = true; cand = {}; return q; } }
		}
		if (!job.valid() && (!p || miss % 8 == 5 || miss == 2)) { job_sum = sum; cv::Mat gg = g; job = std::async(std::launch::async, [this, gg, f] { return m.search(gg, *f, 4, nullptr, 0, false); }); }
		if (!p) return Meas{}; Meas q = m.search(g, *f, behind > 1 ? 1 : n, p, t0, true);
		if (q.s >= WEAK && q.s < OK + .04 && m.colour_ok(*f, q) && agrees(q)) sure = true; return q;
	}
	V2 guess; double guess_th = 0;
	// Where the counts put it in this picture; accept() keeps the books when the lines were found right there and follow() is not needed.
	void ahead(const cv::Mat &g, double t, V2 dc) { const double t1 = th + .7 * om; const V2 W0{w[0], w[1]}; by_new = x + rot((th + t1) / 2, move(dc)) + rot(t1, W0) - rot(th, W0); air_new = counted && miss == 0 ? x - by_counts : air * .5; if (carried(g, t, by_new - x, air_new)) air_new = moved - (by_new - x); guess = by_new; if (len(air_new) > 15) guess = guess + air_new; guess_th = t1; }
	void accept(V2 dc) { sum = sum + dc; air = air_new; by_counts = by_new; counted = true; flow = guess - x; lift = std::max(0, lift - 1); if (job.valid() && job.wait_for(std::chrono::seconds(0)) == std::future_status::ready) job.get(); }
	V2 by_new, air_new;
	V2 seen_air() const { return len(air_new) > 4 ? air_new : V2{}; }      // way in this picture that the counts do not know of
	// In the air there are no counts. What hand and mouse looked like in the last picture (without the pad: that stands still) is looked for in this one: so far they moved.
	cv::Mat last_g; V2 step, x_old; double seen_t = -1; bool moved_ok = false; V2 moved;
	void keep(const cv::Mat &g) { if (miss == 0 && have) { if (!same) step = last_g.empty() ? V2{} : x - x_old; x_old = x; last_g = g; } else last_g.release(); }
	bool carried(const cv::Mat &g, double t, V2 counts, V2 was)
	{
		if (!outline || !have || miss || last_g.empty()) return false; if (len(was) < 6 && !(len(step) > 8 && len(counts) < .6 * len(step))) return false; if (t == seen_t) return moved_ok; seen_t = t; moved_ok = false;
		const int N = 44, L = 20, B = 40, cx = cvRound(x.x / 4), cy = cvRound(x.y / 4); auto cut = [](const cv::Mat &half, cv::Rect r) { cv::Rect in(0, 0, half.cols / 2, half.rows / 2), k = r & in; cv::Mat o; if (k.area() < 1) return o; cv::resize(half(cv::Rect(k.x * 2, k.y * 2, k.width * 2, k.height * 2)), o, k.size(), 0, 0, cv::INTER_AREA); cv::copyMakeBorder(o, o, k.y - r.y, r.br().y - k.br().y, k.x - r.x, r.br().x - k.br().x, cv::BORDER_REPLICATE); return o; };
		const cv::Rect r(cx - N, cy - N, 2 * N, 2 * N + L), R(r.x - B, r.y - B, r.width + 2 * B, r.height + 2 * B), P(0, 0, m.bare.cols, m.bare.rows), rp = r & P; cv::Mat a = cut(last_g, r), b = cut(g, R), s, k; if (a.empty() || b.empty() || rp.area() < r.area() / 3) return false;
		cv::Mat pad; cv::copyMakeBorder(m.bare(rp), pad, rp.y - r.y, r.br().y - rp.br().y, rp.x - r.x, r.br().x - rp.br().x, cv::BORDER_REPLICATE); cv::GaussianBlur(a, s, {0, 0}, 1); k = cv::Mat::zeros(a.size(), CV_8U);
		for (int y = 0; y < a.rows; y++) for (int i = 0; i < a.cols; i++) { const float u = s.at<uchar>(y, i) + 10.f, v = pad.at<uchar>(y, i) + 10.f; k.at<uchar>(y, i) = a.at<uchar>(y, i) >= 45 && (u > 1.35f * v || v > 1.35f * u) ? 255 : 0; }
		cv::morphologyEx(k, k, cv::MORPH_OPEN, cv::Mat::ones(5, 5, CV_8U)); cv::Mat lb, st, ce; int n = cv::connectedComponentsWithStats(k, lb, st, ce), top = 0; for (int i = 1; i < n; i++) if (!top || st.at<int>(i, cv::CC_STAT_AREA) > st.at<int>(top, cv::CC_STAT_AREA)) top = i; if (!top || st.at<int>(top, cv::CC_STAT_AREA) < 250) return false;
		auto best = [](const cv::Mat &z, const cv::Mat &t, const cv::Mat &w, cv::Mat &o, cv::Point &l) { cv::matchTemplate(z, t, o, cv::TM_CCOEFF_NORMED, w); cv::patchNaNs(o, -1); for (int y = 0; y < o.rows; y++) for (int i = 0; i < o.cols; i++) if (!(std::abs(o.at<float>(y, i)) <= 1.01f)) o.at<float>(y, i) = -1; double v; cv::minMaxLoc(o, nullptr, &v, nullptr, &l); return v; };
		cv::Mat w, a2, b2, w2, o; cv::Mat(lb == top).convertTo(w, CV_32F, 1 / 255.); a.convertTo(a, CV_32F); b.convertTo(b, CV_32F); cv::resize(a, a2, {}, .5, .5, cv::INTER_AREA); cv::resize(b, b2, {}, .5, .5, cv::INTER_AREA); cv::resize(w, w2, {}, .5, .5, cv::INTER_AREA); w2 = w2 > .6; w2.convertTo(w2, CV_32F, 1 / 255.); if (cv::countNonZero(w2) < 50) return false;
		cv::Point l; best(b2, a2, w2, o, l); const cv::Rect f = cv::Rect(2 * l.x - 3, 2 * l.y - 3, a.cols + 6, a.rows + 6) & cv::Rect(0, 0, b.cols, b.rows); const cv::Point c = f.tl(); const double v = best(b(f), a, w, o, l); if (v < .85) return false;
		const double dx = l.x > 0 && l.x < o.cols - 1 ? para(o.at<float>(l.y, l.x - 1), v, o.at<float>(l.y, l.x + 1)) : 0, dy = l.y > 0 && l.y < o.rows - 1 ? para(o.at<float>(l.y - 1, l.x), v, o.at<float>(l.y + 1, l.x)) : 0; moved = {4 * (c.x + l.x - B + dx), 4 * (c.y + l.y - B + dy)}; return moved_ok = true;
	}
	void teach(const std::shared_ptr<Frame> &f, const Meas &q)
	{
		if (q.state == 0 && q.s >= .6) learn_usual(x, th);
		if (outline && q.state == 0 && q.s >= .62 && len(flow) < 30 && ++tick % 6 == 0) { Meas o = outline(*f, x, th, 4, 0); V2 e = rot(-th, V2{o.x, o.y} - x); if (o.s >= SEEN && len(e) < 90) { ob = ob + (e - ob) * std::max(.1, 1. / ++on); } }
	}
	Meas follow(const cv::Mat &g, const std::shared_ptr<Frame> &f, V2 dc)
	{
		sum = sum + dc; flow = {}; guess = x; guess_th = th; const bool lost = !have || away(f->t) > HOLD; if (lost) { counted = false; air = {}; }
		if (lost) {
			Meas q = find(g, f, 4, nullptr, 0); if (!sure && rescue(g, f, q)) return q; if (!sure) { if (!miss++) since = f->t; if (have) { q.x = x.x; q.y = x.y; q.th = th; } q.state = 2; q.k = -1; return q; }
			have = true; x = {q.x, q.y}; th = q.th; om = 0; miss = 0; q.state = 0; return q;
		}
		double t1 = th + .7 * om; V2 W0{w[0], w[1]}, pr = x + rot((th + t1) / 2, move(dc)) + rot(t1, W0) - rot(th, W0);
		// Carried through the air there are no counts: keep going the way the camera saw it move.
		if (counted && miss == 0) air = x - by_counts; else air = air * .5; if (carried(g, f->t, pr - x, air)) air = moved - (pr - x); by_counts = pr; counted = true; const bool flying = outline && len(air) > 15; if (flying) pr = pr + air; guess = pr; guess_th = t1; const V2 st = pr - x; double sp = len(st); flow = st; const V2 ker = st * (.55 / 2);
		const V2 *kp = sp > 9 ? &ker : nullptr; bool tight = miss == 0 && lift == 0 && sp < 30; const double u0 = miss || soft ? usual(pr, t1) : t1; // While the wheel is covered or blurred, the outline goes first and the wheel is only tried at the place it gives.
		const bool known = pn >= 90 && pe <= 8, shape_first = outline && (soft > 0 || sp > 30 || flying); Meas o; o.s = -9; const double uo = usual(pr, t1); auto by_outline = [&] { o = outline(*f, pr, uo, std::clamp(5 + miss + (int)(sp / 50), 5, 14), known ? 8 : 20); };
		if (shape_first) by_outline(); const bool skip = o.s >= SEEN; Meas q; q.s = -1; q.x = pr.x; q.y = pr.y; q.th = u0; if (!skip) q = m.local(g, pr, u0, kp, tight ? -36 : 0, miss < 4 ? 9 : 15, true);
		if (!skip && tight && (q.s < OK + .05 || len(V2{q.x, q.y} - pr) > 9)) q = m.local(g, pr, t1, kp, 0, 9, true); double d = len(V2{q.x, q.y} - pr), gate = 9 + .25 * sp + std::min(miss, 20); bool good = (q.s >= OK && d < gate) || (q.s >= NEAR_ && d < 5 + .12 * sp && std::abs(q.th - u0) < 6);
		if (!good && q.s >= OK + .05) { lift++; if (lift >= 2 || d < 90) good = true; } else if (good && d < gate) lift = std::max(0, lift - 1);
		bool ghost = false;
		if (!good && outline) {
			if (!shape_first) by_outline();
			if (o.s >= SEEN) {
				V2 c = V2{o.x, o.y} - rot(o.th, ob); double t2 = usual(c, t1 + .75 * std::clamp(o.th - t1, -16., 16.)); Meas r; r.s = -1; if (sp < (behind > 0 ? 60 : 100)) r = m.local(g, c, t2, kp, 0, known ? 6 : 12, true);   // smeared further than that the wheel is hardly ever found, and looking for it makes the next pictures late
				if (r.s >= NEAR_ && len(V2{r.x, r.y} - c) < 30) { q = r; good = true; if (len(V2{r.x, r.y} - pr) > gate) lift = std::max(lift, 2); }
				else {
					soft++; if (job.valid() || soft % 15 == 14) { Meas z = find(g, f, 0, nullptr, 0); if (sure) { q = z; good = true; lift = std::max(lift, 2); } }
					if (!good && !follows(c - x, by_counts - x)) { Meas z; have = false; if (rescue(g, f, z)) return z; q.state = 2; q.k = -1; return q; }
					if (!good && soft % 12 == 6 && anywhere) { Meas r2 = anywhere(*f); if (r2.s > o.s + .06 && len(V2{r2.x, r2.y} - V2{o.x, o.y}) > 150 && rescue(g, f, q)) return q; }
					if (!good) { q = o; q.x = c.x; q.y = c.y; q.th = t2; q.state = 4; x = c; th = t2; om *= .6; miss = 0; return q; }
				}
			} else if (rescue(g, f, q)) return q;
			else if (o.s < .08) ghost = outline(*f, pr, t1, 0, 0).s < -.02;          // the pad shows where the mouse should be
		}
		if (!good) { Meas r = outline ? find(g, f, 0, nullptr, 0) : find(g, f, 3, &pr, t1);    // with an outline to go by, the slow search runs in the background only
			 bool away = std::hypot(r.x - pr.x, r.y - pr.y) > 150; if (sure || (!outline && r.s >= OK + (away ? .04 : 0))) { q = r; good = true; lift = std::max(lift, 2); } }
		if (good) { om = miss == 0 ? std::clamp(q.th - th, -6., 6.) : 0; x = {q.x, q.y}; th = q.th; miss = soft = 0; q.state = lift >= 2 ? 3 : 0; lead = along = 0; if (q.s >= OK + .04) ban = {-1e9, -1e9};
			return q; }
		if (!miss++) since = f->t; om *= .6; x = {std::clamp(pr.x, 0., m.W - 1.), std::clamp(pr.y, 0., m.H - 1.)}; th = std::clamp(t1, -58., 58.); q.x = x.x; q.y = x.y; q.th = th; q.k = -1; q.state = away(f->t) <= HOLD && !ghost ? 1 : 2; return q;
	}
};
}
