// SPDX-License-Identifier: GPL-3.0-or-later
// Position of the mouse in a blurred picture. While the wheel is clearly seen, this learns how mouse and hand look together
// from above (colour, what covers the pad, the shadow beside them). In a flick that picture is smeared along the motion,
// laid over the registered pad and shifted until it fits. It is learned relative to the wheel, so it has no offset of its own.
#pragma once
#include "shape.h"
#ifdef __AVX2__
#include <immintrin.h>
#endif
namespace hc {
struct Grip {
	static constexpr int B = 8, X0 = -23, X1 = 25, Y0 = -17, Y1 = 31, GW = X1 - X0, GH = Y1 - Y0;      // cell in work px; learned area around the anchor in cells
	static inline double TOL = .2, CT = .5, EXPO = .5, PA = .0004, MINN = 25, RATE = .02;
	cv::Mat look, shade; double n = 0;           // look: colour x cover, cover; shade: light left on the pad where it is not covered
	void init() { look = cv::Mat::zeros(GH, GW, CV_32FC4); shade = cv::Mat::zeros(GH, GW, CV_32FC2); n = 0; }
	bool ready() const { return n >= MINN; }
	struct View { int x0 = 0, y0 = 0; cv::Mat I, B, cap; };                 // picture and lit pad, both divided by the light
	void view(const Matcher &m, const Shape &S, const cv::Mat &place, const Frame &f, cv::Vec3f gain, cv::Rect r, View &o) const
	{
		static_assert(B == Shape::C); o.x0 = r.x; o.y0 = r.y; o.I = cv::Mat::zeros(r.size(), CV_32FC3); o.B = o.I.clone(); o.cap = o.I.clone();
		for (int y = 0; y < r.height; y++) for (int x = 0; x < r.width; x++) {
			const int X = x + r.x, Y = y + r.y; if (X < 1 || Y < 1 || X >= S.W - 1 || Y >= S.H - 1 || S.weight.at<float>(Y, X) < 0) continue; const double u = (X + .5) * B, v = (Y + .5) * B; auto &I = o.I.at<cv::Vec3f>(y, x), &P = o.B.at<cv::Vec3f>(y, x), &K = o.cap.at<cv::Vec3f>(y, x);
			cv::Vec3f s = (m.sample(f, u - 2, v - 2) + m.sample(f, u + 2, v - 2) + m.sample(f, u - 2, v + 2) + m.sample(f, u + 2, v + 2)) * (.25f / 255), g = place.at<cv::Vec3f>(Y, X); auto z = S.plate.at<cv::Vec3b>(Y, X);
			for (int c = 0; c < 3; c++) { float k = 1 / (gain[c] * g[c]); I[c] = s[c] * k; P[c] = z[c] / 255.f; K[c] = .985f * k; }
		}
	}
	static cv::Matx23d grid(V2 p, double th, int x0, int y0) { double c = cos(th * D2R), s = sin(th * D2R); V2 z = rot(th, {(X0 + .5) * B, (Y0 + .5) * B}); return {c, -s, (p.x + z.x) / B - .5 - x0, s, c, (p.y + z.y) / B - .5 - y0}; }
	// the lamp makes the mouse brighter in some places than in others, as the registered photos show
	static cv::Vec3f tint(const Shape &S, V2 p) { cv::Vec3f l = S.lit.at<cv::Vec3f>(std::clamp((int)p.y / Shape::C, 0, S.H - 1), std::clamp((int)p.x / Shape::C, 0, S.W - 1)) * (1 / 255.f); for (int c = 0; c < 3; c++) l[c] = std::max(l[c], .05f); return l; }
	void learn(const Matcher &m, const Shape &S, const cv::Mat &place, const Frame &f, cv::Vec3f gain, V2 p, double th)
	{
		const int R = 42; cv::Rect r((int)std::floor(p.x / B) - R, (int)std::floor(p.y / B) - R, 2 * R, 2 * R); View o; view(m, S, place, f, gain, r, o); cv::Matx23d A = grid(p, th, r.x, r.y); cv::Mat i, b, k; const int fl = cv::INTER_LINEAR | cv::WARP_INVERSE_MAP;
		cv::warpAffine(o.I, i, A, {GW, GH}, fl); cv::warpAffine(o.B, b, A, {GW, GH}, fl); cv::Mat ok; cv::extractChannel(o.cap, ok, 0); ok = (ok > 0) / 255; ok.convertTo(ok, CV_32F); cv::warpAffine(ok, k, A, {GW, GH}, fl); const cv::Vec3f tn = tint(S, p); double rate = std::max(RATE, 1 / (n + 1)); n++;
		for (int y = 0; y < GH; y++) for (int x = 0; x < GW; x++) {
			if (k.at<float>(y, x) < .99f) continue; const cv::Vec3f &s = i.at<cv::Vec3f>(y, x), &q = b.at<cv::Vec3f>(y, x); float l = std::clamp(s.dot(q) / std::max(q.dot(q), .003f), .15f, 1.1f), e = Shape::norm(s - q * l), a = Shape::ss(.03f, .10f, e); if (l < .3f) a = 1;
			auto &L = look.at<cv::Vec4f>(y, x); auto &H_ = shade.at<cv::Vec2f>(y, x); float t = (float)rate; for (int c = 0; c < 3; c++) L[c] += (s[c] / tn[c] * a - L[c]) * t; L[3] += (a - L[3]) * t; H_[0] += (l * (1 - a) - H_[0]) * t; H_[1] += (1 - a - H_[1]) * t;
		}
	}
	struct Cells { int n = 0; std::vector<float> r, g, b, k, w; };       // n x n cells around the anchor: predicted picture = colour + k x pad
	cv::Mat ready_k; double ready_n = -1;                                  // light left on the pad, ready for use
	void prepare() { if (ready_n == n) return; ready_n = n; ready_k.create(GH, GW, CV_32FC2); for (int y = 0; y < GH; y++) for (int x = 0; x < GW; x++) { auto L = look.at<cv::Vec4f>(y, x); auto H_ = shade.at<cv::Vec2f>(y, x); ready_k.at<cv::Vec2f>(y, x) = {(1 - L[3]) * (H_[1] > .02f ? H_[0] / H_[1] : 1), 1}; } }
	void make(double th, V2 v, cv::Vec3f tn, Cells &t) const              // turned by th and smeared by v
	{
		const int n = 2 * (41 + (int)(std::max(std::abs(v.x), std::abs(v.y)) / 2 / B)), N = std::max(1, (int)std::ceil(len(v) / (B * .7))); double c = cos(th * D2R), s = sin(th * D2R); const int fl = cv::INTER_LINEAR | cv::WARP_INVERSE_MAP; cv::Mat a = cv::Mat::zeros(n, n, CV_32FC4), b = cv::Mat::zeros(n, n, CV_32FC2), p, q, *P = N > 1 ? &p : &a, *Q = N > 1 ? &q : &b;
		cv::Matx23d A(c, s, 0, -s, c, 0); const double z = -n / 2 + .5; A(0, 2) = c * z + s * z - X0 - .5; A(1, 2) = -s * z + c * z - Y0 - .5; cv::warpAffine(look, *P, A, {n, n}, fl); cv::warpAffine(ready_k, *Q, A, {n, n}, fl);
		if (N > 1) for (int i = 0; i < N; i++) { double f = (i + .5) / N - .5; int dx = cvRound(v.x * f / B), dy = cvRound(v.y * f / B); cv::Rect d(std::max(0, dx), std::max(0, dy), n - std::abs(dx), n - std::abs(dy)), o(std::max(0, -dx), std::max(0, -dy), d.width, d.height); cv::add(a(d), p(o), a(d)); cv::add(b(d), q(o), b(d)); }
		t.n = n; for (auto *o : {&t.r, &t.g, &t.b, &t.k, &t.w}) o->assign(n * n, 0); const float u = 1.f / N;
		for (int y = 0, i = 0; y < n; y++) for (int x = 0; x < n; x++, i++) { auto K = b.at<cv::Vec2f>(y, x) * u; auto L = a.at<cv::Vec4f>(y, x) * u; t.b[i] = L[0] * tn[0]; t.g[i] = L[1] * tn[1]; t.r[i] = L[2] * tn[2]; t.k[i] = K[0] + 1 - K[1]; t.w[i] = K[1] < .5f ? 0.f : 1.f; }
	}
	struct Planes { int x0 = 0, y0 = 0, w = 0, h = 0; std::vector<float> s[3], b[3], c[3], ok; };
	static void split(const View &o, Planes &p)
	{
		p.x0 = o.x0; p.y0 = o.y0; p.w = o.I.cols; p.h = o.I.rows; const size_t n = (size_t)p.w * p.h; p.ok.resize(n); for (int c = 0; c < 3; c++) { p.s[c].resize(n); p.b[c].resize(n); p.c[c].resize(n); }
		size_t i = 0; for (int y = 0; y < p.h; y++) for (int x = 0; x < p.w; x++, i++) { auto &s = o.I.at<cv::Vec3f>(y, x), &b = o.B.at<cv::Vec3f>(y, x), &k = o.cap.at<cv::Vec3f>(y, x); p.ok[i] = k[0] > 0 ? 1.f : 0.f; for (int c = 0; c < 3; c++) { p.s[c][i] = std::min(s[c], k[c]); p.b[c][i] = b[c]; p.c[c][i] = k[c]; } }
	}
	// written so that the compiler turns the inner loop into SIMD: sums run down the columns
	static double score(const Planes &o, const Cells &t, int ix, int iy)
	{
		const float il = (float)(1 / (TOL * TOL)), ic = (float)(1 / (TOL * TOL * CT * CT)); const int n = t.n, X = ix - n / 2 - o.x0, Y = iy - n / 2 - o.y0, xa = std::max(0, -X), xb = std::min(n, o.w - X); if (n > 256 || xb <= xa) return 0; float z[256] = {}, w[256] = {};
		for (int y = std::max(0, -Y); y < n && y + Y < o.h; y++) {
			const size_t j = (size_t)y * n, i = (size_t)(y + Y) * o.w + X; const float *tb = &t.b[j], *tg = &t.g[j], *tr = &t.r[j], *tk = &t.k[j], *tw = &t.w[j], *s0 = o.s[0].data() + i, *s1 = o.s[1].data() + i, *s2 = o.s[2].data() + i, *b0 = o.b[0].data() + i, *b1 = o.b[1].data() + i, *b2 = o.b[2].data() + i, *c0 = o.c[0].data() + i, *c1 = o.c[1].data() + i, *c2 = o.c[2].data() + i, *ok = o.ok.data() + i; int x = xa;
#ifdef __AVX2__
			const __m256 L = _mm256_set1_ps(il / 3), K = _mm256_set1_ps(ic), one = _mm256_set1_ps(1), th = _mm256_set1_ps(1 / 3.f);
			for (; x + 8 <= xb; x += 8) {
				auto e = [&](const float *s, const float *b, const float *c, const float *q) { return _mm256_sub_ps(_mm256_loadu_ps(s + x), _mm256_min_ps(_mm256_loadu_ps(c + x), _mm256_add_ps(_mm256_mul_ps(_mm256_loadu_ps(b + x), _mm256_loadu_ps(tk + x)), _mm256_loadu_ps(q + x)))); };
				__m256 e0 = e(s0, b0, c0, tb), e1 = e(s1, b1, c1, tg), e2 = e(s2, b2, c2, tr), m = _mm256_add_ps(_mm256_add_ps(e0, e1), e2), mm = _mm256_mul_ps(m, m), a = _mm256_add_ps(_mm256_add_ps(_mm256_mul_ps(e0, e0), _mm256_mul_ps(e1, e1)), _mm256_mul_ps(e2, e2)), g = _mm256_mul_ps(_mm256_loadu_ps(tw + x), _mm256_loadu_ps(ok + x));
				__m256 q = _mm256_sub_ps(_mm256_sub_ps(one, _mm256_mul_ps(mm, L)), _mm256_mul_ps(_mm256_sub_ps(a, _mm256_mul_ps(mm, th)), K)); _mm256_storeu_ps(z + x, _mm256_add_ps(_mm256_loadu_ps(z + x), _mm256_mul_ps(g, _mm256_max_ps(q, _mm256_setzero_ps())))); _mm256_storeu_ps(w + x, _mm256_add_ps(_mm256_loadu_ps(w + x), g));
			}
#endif
			for (; x < xb; x++) { float e0 = s0[x] - std::min(c0[x], b0[x] * tk[x] + tb[x]), e1 = s1[x] - std::min(c1[x], b1[x] * tk[x] + tg[x]), e2 = s2[x] - std::min(c2[x], b2[x] * tk[x] + tr[x]), m = e0 + e1 + e2, q = 1 - m * m * il / 3 - (e0 * e0 + e1 * e1 + e2 * e2 - m * m / 3) * ic, g = tw[x] * ok[x]; z[x] += q > 0 ? q * g : 0; w[x] += g; }
		}
		float a = 0, b = 0; for (int x = xa; x < xb; x++) { a += z[x]; b += w[x]; } return b > 100 ? a / b : 0;
	}
	// s = share of the picture explained (0..1). p, th: first guess, v: motion during one picture, reach in px.
	// How long the shutter is open, as a share of the time between two pictures: now and then the next shorter or longer blur is tried as well,
	// and taken from then on if it explains the pictures better.
	int side = 1, votes[2] = {}; double sum[2] = {};
	double next_expo() const { return EXPO + .25 * side; }
	void vote(double now, double other) { const int i = side > 0; sum[i] += std::clamp(other - now, -.05, .05); if (++votes[i] >= 7) { if (sum[i] / votes[i] > .003) { EXPO = next_expo(); votes[0] = votes[1] = 0; sum[0] = sum[1] = 0; } else { votes[i] /= 2; sum[i] /= 2; } } side = -side; if (next_expo() < .2 || next_expo() > 1.05) side = -side; }
	Meas find(const Matcher &m, const Shape &S, const cv::Mat &place, const Frame &f, cv::Vec3f gain, V2 p, double th, V2 v, int reach, int span, double expo = 0)
	{
		if (expo <= 0) prepare(); const V2 b = v * ((expo > 0 ? expo : EXPO) * std::min(1., 1500 / (len(v) + 1))); Meas q; q.s = -9; q.x = p.x; q.y = p.y; q.th = th; const int cx = cvRound(p.x / B), cy = cvRound(p.y / B), rad = reach / B, R = 42 + (int)(std::max(std::abs(b.x), std::abs(b.y)) / 2 / B) + rad; View w; view(m, S, place, f, gain, {cx - R, cy - R, 2 * R, 2 * R}, w); Planes o; split(w, o); const cv::Vec3f tn = tint(S, p);
		std::vector<std::pair<double, double>> A; cv::Mat best; int bi = 0, bj = 0, ba = 0; double top = -1e9; const double st = span / 2.; const int d = 2 * rad + 1;
		auto turn = [&](double a) {
			if (std::abs(a) > 60) return; Cells t; make(a, b, tn, t); cv::Mat u = cv::Mat::ones(d, d, CV_64F) * -1; double k = -1; int ti = 0, tj = 0; auto at = [&](int i, int j) { if (i < 0 || j < 0 || i >= d || j >= d) return; double &z = u.at<double>(j, i); if (z >= 0) return; z = score(o, t, cx + i - rad, cy + j - rad); if (z > k) { k = z; ti = i; tj = j; } };
			for (int j = 0; j < d; j += 2) for (int i = 0; i < d; i += 2) at(i, j); for (int r = 0; r < 2; r++) { const int i = ti, j = tj; for (int y = -1; y <= 1; y++) for (int x = -1; x <= 1; x++) at(i + x, j + y); }      // every second place, then the neighbours of the best
			A.push_back({a, k - PA * (a - th) * (a - th)}); if (A.back().second > top) { top = A.back().second; best = u; bi = ti; bj = tj; ba = (int)A.size() - 1; q.s = k; }
		};
		for (double a = th - span; a <= th + span + 1e-9; a += st) turn(a); if (best.empty()) return q;
		auto sub = [&](double l, double c, double r) { return l >= 0 && r >= 0 ? para(l, c, r) : 0; }; const double pk = best.at<double>(bj, bi), dx = bi > 0 && bi < d - 1 ? sub(best.at<double>(bj, bi - 1), pk, best.at<double>(bj, bi + 1)) : 0, dy = bj > 0 && bj < d - 1 ? sub(best.at<double>(bj - 1, bi), pk, best.at<double>(bj + 1, bi)) : 0;
		q.x = (cx + bi - rad + dx) * B; q.y = (cy + bj - rad + dy) * B; q.th = A[ba].first + (ba > 0 && ba + 1 < (int)A.size() ? st * para(A[ba - 1].second, A[ba].second, A[ba + 1].second) : 0); return q;
	}
};
}
