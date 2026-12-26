// SPDX-License-Identifier: GPL-3.0-or-later
// Finds the mouse by colour and outline. Coarser than the wheel pattern, but it still works when the picture is
// blurred by a flick or a finger covers the wheel. Also tells when a guessed pose is plainly wrong.
#pragma once
#include "track.h"
namespace hc {
struct Shape {
	static constexpr int C = 8, HALF = 34, N = 2 * HALF + 1;       // cell in work px, template radius in cells
	struct Photo { cv::Mat al; V2 at, c; double th; }; struct Tpl { cv::Mat in, rim; };
	std::vector<Photo> ph; std::map<int, Tpl> cache; std::mutex mu; cv::Mat plate, lit, weight; int W = 0, H = 0; float area = 1; V2 mid; cv::Mat field, fine, seen;
	static float ss(float a, float b, float x) { x = std::clamp((x - a) / (b - a), 0.f, 1.f); return x * x * (3 - 2 * x); }
	static float norm(const cv::Vec3f &v) { return std::sqrt(v.dot(v)); }
	void init(const Profile &p, const Matcher &m)
	{
		ph.clear(); cache.clear(); halves.clear(); spectra.clear(); W = m.W / C; H = m.H / C; std::vector<cv::Vec3f> col; std::vector<float> top, bot;
		for (auto &e : p.ex) {
			cv::Mat im(e.img.h, e.img.w, CV_8UC4, (void *)e.img.d.data()); Photo q; cv::extractChannel(im, q.al, 3); cv::GaussianBlur(q.al, q.al, {0, 0}, 3); q.at = {e.ax, e.ay}; q.c = {e.cx, e.cy}; q.th = e.th; std::vector<float> v[3]; float a = 1e9f, b = -1e9f;
			for (int y = 0; y < im.rows; y += 4) for (int x = 0; x < im.cols; x += 4) { auto z = im.at<cv::Vec4b>(y, x); if (z[3] > 250) for (int i = 0; i < 3; i++) v[i].push_back(z[i]); if (z[3] > 128) { float u = (float)rot(-e.th, {x - e.cx, y - e.cy}).y; a = std::min(a, u); b = std::max(b, u); } }
			col.push_back({Matcher::med(v[0]), Matcher::med(v[1]), Matcher::med(v[2])}); top.push_back(a); bot.push_back(b); ph.push_back(q);
		}
		mid = {0, (Matcher::med(top) + Matcher::med(bot)) / 2}; cv::resize(m.plate, plate, {W, H}, 0, 0, cv::INTER_AREA); lit.create(H, W, CV_32FC3); weight.create(H, W, CV_32F); cv::Mat k; cv::resize(m.mask, k, {W, H}, 0, 0, cv::INTER_NEAREST);
		for (int y = 0; y < H; y++) for (int x = 0; x < W; x++) {   // how the mouse would look here, and how clearly the pad differs from it
			cv::Vec3f s(0, 0, 0); double n = 0; for (size_t i = 0; i < ph.size(); i++) { double w = std::exp(-(std::pow((x * C - ph[i].at.x) / 250, 2) + std::pow((y * C - ph[i].at.y) / 250, 2)) * .5) + 1e-9; s += col[i] * (float)w; n += w; } s *= (float)(1 / n); lit.at<cv::Vec3f>(y, x) = s;
			auto b = plate.at<cv::Vec3b>(y, x); weight.at<float>(y, x) = k.at<uchar>(y, x) ? -1.f : std::clamp((norm(cv::Vec3f(b[0], b[1], b[2]) - s) / 255 - .05f) / .15f, 0.f, 1.f);
		}
		field = cv::Mat(LY, LX, CV_32FC3, cv::Scalar::all(1)); seen = cv::Mat::zeros(LY, LX, CV_32F); fine = cv::Mat(H, W, CV_32FC3, cv::Scalar::all(1));
		area = (float)std::max(1., cv::sum(tpl((int)nearest({m.W / 2., m.H / 2.}, 0), 0).in)[0]);
	}
	void dark_again() { std::lock_guard<std::mutex> lock(mu); field = cv::Mat(LY, LX, CV_32FC3, cv::Scalar::all(1)); seen = cv::Mat::zeros(LY, LX, CV_32F); fine = cv::Mat(H, W, CV_32FC3, cv::Scalar::all(1)); }      // nothing known about the light
	cv::Mat light_now() { std::lock_guard<std::mutex> lock(mu); return fine; }
	// light in one part of the pad relative to the registered picture; false when something lies on it
	bool cell(const Matcher &m, const Frame &f, cv::Vec3f gain, int x, int y, cv::Vec3f &r) const
	{
		const double cw = m.W / (double)LX, ch = m.H / (double)LY; cv::Vec3f a(0, 0, 0), b(0, 0, 0), s[25], p[25]; int n = 0;
			for (int j = 0; j < 5; j++) for (int i = 0; i < 5; i++) { int u = std::min(m.W - 1, (int)((x + .1 + .2 * i) * cw)), v = std::min(m.H - 1, (int)((y + .1 + .2 * j) * ch)); if (m.mask.at<uchar>(v / 2, u / 2)) continue; s[n] = m.sample(f, u, v); auto z = m.plate.at<cv::Vec3b>(v, u); for (int c = 0; c < 3; c++) p[n][c] = z[c] * gain[c]; a += s[n]; b += p[n]; n++; }
			if (n < 12 || std::min({b[0], b[1], b[2]}) < 12.f * n) return false; r = cv::Vec3f(a[0] / b[0], a[1] / b[1], a[2] / b[2]); if (std::max({r[0], r[1], r[2]}) > 1.35f || std::min({r[0], r[1], r[2]}) < .72f) return false;
			std::vector<float> e; for (int i = 0; i < n; i++) e.push_back(norm(s[i] - p[i].mul(r))); if (Matcher::med(e) > 9) return false;      // something lies on the pad
			return true;
	}
	// First picture: a smooth surface through all parts that look like the pad. Hand and mouse do not fit it and drop out.
	void first_light(const Matcher &m, const Frame &f, cv::Vec3f gain)
	{
		std::vector<cv::Vec<double, 6>> B; std::vector<cv::Vec3f> R; auto base = [](double x, double y) { x = x / LX - .5; y = y / LY - .5; return cv::Vec<double, 6>(1, x, y, x * x, x * y, y * y); };
		for (int y = 0; y < (int)LY; y++) for (int x = 0; x < (int)LX; x++) { cv::Vec3f r; if (cell(m, f, gain, x, y, r)) { B.push_back(base(x, y)); R.push_back(r); } }
		if (B.size() < LX * LY / 4) return; cv::Mat o = field.clone(); std::vector<double> w(B.size(), 1); cv::Vec<double, 6> k[3];
		for (int it = 0; it < 12; it++) {
			cv::Matx<double, 6, 6> A = cv::Matx<double, 6, 6>::eye() * .05; cv::Vec<double, 6> g[3]; for (int c = 0; c < 3; c++) g[c][0] = .05; for (size_t i = 0; i < B.size(); i++) { A += w[i] * (B[i] * B[i].t()); for (int c = 0; c < 3; c++) g[c] += B[i] * (w[i] * R[i][c]); }
			for (int c = 0; c < 3; c++) cv::solve(A, g[c], k[c], cv::DECOMP_CHOLESKY); for (size_t i = 0; i < B.size(); i++) { double e = 0; for (int c = 0; c < 3; c++) e += std::pow(B[i].dot(k[c]) - R[i][c], 2); w[i] = 1 / (1 + e / (3 * .03 * .03)); }
		}
		for (int y = 0; y < (int)LY; y++) for (int x = 0; x < (int)LX; x++) for (int c = 0; c < 3; c++) o.at<cv::Vec3f>(y, x)[c] = (float)std::clamp(base(x, y).dot(k[c]), .7, 1.4);
		cv::Mat z; cv::resize(o, z, {W, H}, 0, 0, cv::INTER_LINEAR); field = o; seen.setTo(8); std::lock_guard<std::mutex> lock(mu); fine = z;
	}
	// Follows slow changes of the light, separately for each part of the pad. busy = middle of the mouse, or null when unknown.
	void learn_light(const Matcher &m, const Frame &f, cv::Vec3f gain, const V2 *busy)
	{
		if (!busy) return; double cw = m.W / (double)LX, ch = m.H / (double)LY; cv::Mat o = field.clone();
		for (int y = 0; y < (int)LY; y++) for (int x = 0; x < (int)LX; x++) {
			if (std::hypot((x + .5) * cw - busy->x, (y + .5) * ch - busy->y) < 360) continue; cv::Vec3f r; if (!cell(m, f, gain, x, y, r)) continue;
			auto &w = o.at<cv::Vec3f>(y, x); float &k = seen.at<float>(y, x), up = r[0] + r[1] + r[2] > w[0] + w[1] + w[2] ? std::max(.03f, .5f / ++k) : .0008f; w += (r - w) * up;       // an arm's shadow is not the light: darker counts slowly
		}
		cv::Mat z; cv::resize(o, z, {W, H}, 0, 0, cv::INTER_LINEAR); field = o; std::lock_guard<std::mutex> lock(mu); fine = z;
	}
	size_t nearest(V2 p, double th) const { size_t b = 0; double d = 1e9; for (size_t i = 0; i < ph.size(); i++) { double e = std::hypot((p.x - ph[i].at.x) / 350, (p.y - ph[i].at.y) / 350) + std::abs(th - ph[i].th) / 25; if (e < d) { d = e; b = i; } } return b; }
	const Tpl &tpl(int k, int a)              // entries never move once made
	{
		std::lock_guard<std::mutex> lock(mu); auto it = cache.find(k * 1000 + a); if (it != cache.end()) return it->second; const Photo &p = ph[k]; Tpl t; cv::Matx23d m; double g = (p.th - a) * D2R; V2 c = rot(a, mid);     // cell -> photo px
		m(0, 0) = m(1, 1) = cos(g) * C; m(0, 1) = -sin(g) * C; m(1, 0) = sin(g) * C; V2 o = rot(p.th - a, c - V2{HALF * (double)C, HALF * (double)C}); m(0, 2) = p.c.x + o.x; m(1, 2) = p.c.y + o.y;
		cv::warpAffine(p.al, t.in, m, {N, N}, cv::INTER_LINEAR | cv::WARP_INVERSE_MAP); t.in.convertTo(t.in, CV_32F, 1 / 255.); auto grow = [&](int r) { cv::Mat d; cv::dilate(t.in, d, cv::getStructuringElement(cv::MORPH_ELLIPSE, {2 * r + 1, 2 * r + 1})); return d; }; t.rim = grow(4) - grow(1); return cache[k * 1000 + a] = t;
	}
	struct Cell { float mouse, clear, shade; };
	Cell look(const Matcher &m, const Frame &f, cv::Vec3f gain, const cv::Mat &place, int X, int Y, double u, double v, int d) const
	{
			cv::Vec3f s = (m.sample(f, u - d, v - d) + m.sample(f, u + d, v - d) + m.sample(f, u - d, v + d) + m.sample(f, u + d, v + d)) * (.25f / 255), l = lit.at<cv::Vec3f>(Y, X) / 255, b; auto z = plate.at<cv::Vec3b>(Y, X); auto w = place.at<cv::Vec3f>(Y, X); for (int i = 0; i < 3; i++) { b[i] = z[i] / 255.f * gain[i] * w[i]; l[i] *= gain[i] * w[i]; }
			float k = s.dot(b) / std::max(b.dot(b), .01f), res = norm(s - b * k), diff = norm(s - b), hue = norm(s * (1 / std::max(norm(s), .05f)) - l * (1 / std::max(norm(l), .05f))), lum = (s[0] + s[1] + s[2]) / std::max(l[0] + l[1] + l[2], .05f);
			float sh = k < 1.05f ? (1 - ss(.03f, .07f, res)) * ss(.18f, .28f, k) : 0; Cell o; o.mouse = ss(.35f, .65f, (1 - ss(.03f, .09f, hue)) * ss(.45f, .62f, lum) * (1 - ss(1.7f, 2.4f, lum)) * ss(.05f, .12f, diff) * ss(.30f, .55f, diff / std::max(norm(l - b), .05f)) * (k < .97f ? 1 - sh : 1)); o.clear = 1 - ss(.03f, .08f, diff); o.shade = sh; return o;
	}
	// 0..1: is the bare mouse seen at this very point? .5 where the pad has about the same colour.
	double is_mouse(const Matcher &m, const Frame &f, cv::Vec3f gain, const cv::Mat &place, V2 p) const { const int X = (int)std::floor(p.x / C), Y = (int)std::floor(p.y / C); if (X < 0 || Y < 0 || X >= W || Y >= H) return .5; const double w = std::clamp(2. * weight.at<float>(Y, X), 0., 1.); return w > 0 ? w * look(m, f, gain, place, X, Y, p.x, p.y, 1).mouse + (1 - w) * .5 : .5; }
	// mouse = bare mouse seen here; sum = that minus pad seen here (a hand counts for neither)
	void classes(const Matcher &m, const Frame &f, cv::Vec3f gain, cv::Rect r, cv::Mat &mouse, cv::Mat &sum)
	{
		const cv::Mat place = light_now();
		cv::Mat clear(r.size(), CV_32F, 0.f), shade(r.size(), CV_32F, 0.f); mouse = cv::Mat::zeros(r.size(), CV_32F);
		const int parts = r.height > 40 ? 3 : 1; Matcher::each(parts, true, [&](size_t part) { for (int y = r.height * (int)part / parts; y < r.height * ((int)part + 1) / parts; y++) for (int x = 0; x < r.width; x++) {
			int X = x + r.x, Y = y + r.y; if (X < 0 || Y < 0 || X >= W || Y >= H || weight.at<float>(Y, X) < 0) continue; double u = X * C + C * .5, v = Y * C + C * .5;
			Cell c = look(m, f, gain, place, X, Y, u, v, 2); mouse.at<float>(y, x) = c.mouse; clear.at<float>(y, x) = c.clear; shade.at<float>(y, x) = c.shade;
		} });
		cv::Mat e = cv::Mat::ones(3, 3, CV_8U); cv::erode(clear, clear, e, {-1, -1}, 1, cv::BORDER_REPLICATE); cv::erode(shade, shade, e, {-1, -1}, 1, cv::BORDER_REPLICATE); sum = mouse.clone();
		for (int y = 0; y < r.height; y++) for (int x = 0; x < r.width; x++) { int X = x + r.x, Y = y + r.y; if (X >= 0 && Y >= 0 && X < W && Y < H && weight.at<float>(Y, X) > 0) sum.at<float>(y, x) -= weight.at<float>(Y, X) * std::max(clear.at<float>(y, x), .2f * shade.at<float>(y, x)); }
	}
	// Whole picture at half the resolution. Only a hint: the caller checks it on the next picture.
	Meas search(const Matcher &m, const Frame &f, cv::Vec3f gain)
	{
		Meas o; o.s = -9; const int h = HALF + 1; cv::Rect r(-h, -h, W + 2 * h, H + 2 * h); r.width &= ~1; r.height &= ~1; cv::Mat b, s; classes(m, f, gain, r, b, s); cv::resize(b, b, {}, .5, .5, cv::INTER_AREA); cv::resize(s, s, {}, .5, .5, cv::INTER_AREA); int n = N / 2 + 1;
		for (int k : m.coarse) for (int a = -45; a <= 45; a += 9) {
			Tpl t; { cv::Matx23d w(2, 0, .5, 0, 2, .5); const Tpl &z = tpl(k, a); cv::warpAffine(z.in, t.in, w, {n, n}, cv::INTER_LINEAR | cv::WARP_INVERSE_MAP); cv::warpAffine(z.rim, t.rim, w, {n, n}, cv::INTER_LINEAR | cv::WARP_INVERSE_MAP); }
			cv::Mat u, v; cv::matchTemplate(s, t.in, u, cv::TM_CCORR); cv::matchTemplate(b, t.rim, v, cv::TM_CCORR); u = (u - 1.5 * v) * (4 / area); double z; cv::Point l; cv::minMaxLoc(u, nullptr, &z, nullptr, &l); if (z <= o.s) continue;
			V2 w = V2{(r.x + 2 * l.x + HALF + 1.) * C, (r.y + 2 * l.y + HALF + 1.) * C} - rot(a, mid); o.s = z; o.x = w.x; o.y = w.y; o.th = a; o.k = k;
		}
		return o;
	}
	// The same search in a few ms, for use on the very picture where the mouse was lost: every second cell, one photo, fewer angles.
	// lean(p, a) = how much angle a is out of the ordinary at place p, in degrees.
	template<class L> Meas quick(const Matcher &m, const Frame &f, cv::Vec3f gain, L lean)
	{
		Meas o; o.s = -9; const int Q = 2 * C, n = N / 2 + 1, w = W / 2, h = H / 2, pad = n / 2 + 1; const cv::Mat place = light_now(); cv::Mat b = cv::Mat::zeros(h + 2 * pad, w + 2 * pad, CV_32F), s = b.clone();
		Matcher::each(6, true, [&](size_t part) { for (int y = h * (int)part / 6; y < h * ((int)part + 1) / 6; y++) for (int x = 0; x < w; x++) { int X = 2 * x + 1, Y = 2 * y + 1; float g = weight.at<float>(Y, X); if (g < 0) continue; Cell c = look(m, f, gain, place, X, Y, x * Q + C, y * Q + C, 4); b.at<float>(y + pad, x + pad) = c.mouse; s.at<float>(y + pad, x + pad) = c.mouse - g * std::max(c.clear, .2f * c.shade); } });
		const int k = m.coarse[0]; const Tpl *T[9]; for (int i = 0; i < 9; i++) T[i] = &half(k, -44 + 11 * i); Meas O[9];
		// all angles look at the same two pictures: these are transformed once, the templates only the first time
		const cv::Size z(cv::getOptimalDFTSize(s.cols), cv::getOptimalDFTSize(s.rows)); auto spec = [&](const cv::Mat &a) { cv::Mat p = cv::Mat::zeros(z, CV_32F), o; a.copyTo(p(cv::Rect(0, 0, a.cols, a.rows))); cv::dft(p, o, 0, a.rows); return o; };
		if (spectra.empty() || spec_size != z) { spec_size = z; spectra.clear(); for (int i = 0; i < 9; i++) spectra.push_back({spec(T[i]->in), spec(T[i]->rim)}); } cv::Mat fs, fb; Matcher::each(2, true, [&](size_t i) { (i ? fb : fs) = spec(i ? b : s); });
		Matcher::each(5, true, [&](size_t part) { for (int ai = (int)part; ai < 9; ai += 5) {
			const int a = -44 + 11 * ai; Meas &o = O[ai]; o.s = -9; cv::Mat u, v; cv::mulSpectrums(fs, spectra[ai].in, u, 0, true); cv::mulSpectrums(fb, spectra[ai].rim, v, 0, true); u -= 1.5 * v; cv::dft(u, u, cv::DFT_INVERSE | cv::DFT_REAL_OUTPUT | cv::DFT_SCALE, s.rows - n + 1); u = u(cv::Rect(0, 0, s.cols - n + 1, s.rows - n + 1)) * (4 / area); V2 r = rot(a, mid);
			for (int j = 0; j < u.rows; j++) for (int i = 0; i < u.cols; i++) { float z = u.at<float>(j, i); if (z <= o.s) continue; V2 q{(i + n / 2 - pad + .5) * Q - r.x, (j + n / 2 - pad + .5) * Q - r.y}; z -= .003f * (float)std::max(0., lean(q, a) - 8); if (z > o.s) { o.s = z; o.x = q.x; o.y = q.y; o.th = a; o.k = k; } }
		} });
		for (auto &z : O) if (z.s > o.s) o = z; return o;
	}
	// 0..1: how well a mouse at this place would stand out from the pad (0 also outside the picture)
	double contrast(V2 p, double th) const { V2 c = p + rot(th, mid); double w = 0; int n = 0; for (int y = -20; y <= 20; y += 4) for (int x = -10; x <= 10; x += 4, n++) { int X = (int)std::floor(c.x / C) + x, Y = (int)std::floor(c.y / C) + y; if (X >= 0 && Y >= 0 && X < W && Y < H) w += std::max(0.f, weight.at<float>(Y, X)); } return w / n; }
	std::map<int, Tpl> halves; std::vector<Tpl> spectra; cv::Size spec_size;
	const Tpl &half(int k, int a) { auto it = halves.find(k * 1000 + a); if (it != halves.end()) return it->second; const Tpl &z = tpl(k, a); Tpl t; int n = N / 2 + 1; cv::Matx23d w(2, 0, .5, 0, 2, .5); cv::warpAffine(z.in, t.in, w, {n, n}, cv::INTER_LINEAR | cv::WARP_INVERSE_MAP); cv::warpAffine(z.rim, t.rim, w, {n, n}, cv::INTER_LINEAR | cv::WARP_INVERSE_MAP); return halves[k * 1000 + a] = t; }
	// Best pose within rad cells of p. s = share of the outline explained; about 0.2 or more for a gripped mouse, near 0 elsewhere.
	Meas fit(const Matcher &m, const Frame &f, cv::Vec3f gain, V2 p, double th, int rad, int span, int step, double pen)
	{
		Meas o; o.k = (int)nearest(p, th); o.x = p.x; o.y = p.y; o.th = th; o.s = -9; int a0 = cvRound(th); V2 c = p + rot(a0, mid); int cx = (int)std::floor(c.x / C), cy = (int)std::floor(c.y / C), h = HALF + rad + 3; cv::Rect r(cx - h, cy - h, 2 * h + 1, 2 * h + 1); cv::Mat b, s; classes(m, f, gain, r, b, s);
		std::vector<int> A; for (int a = a0 - span; a <= a0 + span; a += step) if (std::abs(a) <= 60) A.push_back(a); std::vector<Meas> O(A.size(), o);
		Matcher::each(A.size(), true, [&](size_t ai) {
			const int a = A[ai]; Meas &o = O[ai]; const Tpl &t = tpl(o.k, a); V2 ca = p + rot(a, mid); int ix = (int)std::floor(ca.x / C) - r.x - HALF - rad, iy = (int)std::floor(ca.y / C) - r.y - HALF - rad; ix = std::clamp(ix, 0, r.width - N - 2 * rad); iy = std::clamp(iy, 0, r.height - N - 2 * rad);
			cv::Rect q(ix, iy, N + 2 * rad, N + 2 * rad); cv::Mat u, v; cv::matchTemplate(s(q), t.in, u, cv::TM_CCORR); cv::matchTemplate(b(q), t.rim, v, cv::TM_CCORR); u = (u - 1.5 * v) / area; double z; cv::Point l; cv::minMaxLoc(u, nullptr, &z, nullptr, &l); z -= pen * std::abs(a - th); if (z <= o.s) return;
			double dx = l.x > 0 && l.x < u.cols - 1 ? para(u.at<float>(l.y, l.x - 1), u.at<float>(l), u.at<float>(l.y, l.x + 1)) : 0, dy = l.y > 0 && l.y < u.rows - 1 ? para(u.at<float>(l.y - 1, l.x), u.at<float>(l), u.at<float>(l.y + 1, l.x)) : 0;
			V2 w = V2{(r.x + ix + l.x + dx + HALF + .5) * C, (r.y + iy + l.y + dy + HALF + .5) * C} - rot(a, mid); o.s = z; o.x = w.x; o.y = w.y; o.th = a;
		});
		for (auto &z : O) if (z.s > o.s) o = z; return o;
	}
};
}
