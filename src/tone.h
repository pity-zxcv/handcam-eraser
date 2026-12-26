// SPDX-License-Identifier: GPL-3.0-or-later
// Brightness and contrast of the live picture against the registered pad. Cameras change both by themselves (exposure, haze, night mode);
// all comparisons are made with colours brought back to how they were when the mouse was registered.
#pragma once
#include "track.h"
#include <random>
namespace hc {
struct ToneFit {
	bool on = false; cv::Vec3f a{1, 1, 1}, b{0, 0, 0}; double ya = 1, yb = 0;      // live = a * registered + b, on = worth using; y: the same for grey
	static constexpr double START = 14, STOP = 7;      // off by so many grey levels from a mere change of brightness: start, stop
	std::mt19937 rng{7}; bool dim = false; cv::Vec3f a0{1, 1, 1}, b0{0, 0, 0};      // dim: the registered pictures have little contrast themselves and were stretched, so the live ones always are
	// Pad and mouse photographed in haze or poor light: spread their grey levels, for everything that compares pictures. The drawing keeps the originals.
	void open(Profile &p)
	{
		*this = ToneFit(); std::vector<int> h(256, 0); size_t n = 0; auto count = [&](const Bytes &b, bool pad, int step) { if (b.ch != 4) return; for (size_t i = 0; i + 3 < b.d.size(); i += 4 * step) if (pad ? b.d[i + 3] < 100 : b.d[i + 3] > 250) { h[(b.d[i] * 29 + b.d[i + 1] * 150 + b.d[i + 2] * 77) >> 8]++; n++; } };
		auto range = [&](double &lo, double &hi) { size_t s = 0; lo = -1; hi = 255; for (int i = 0; i < 256; i++) { s += h[i]; if (lo < 0 && s > n * .02) lo = i; if (s > n * .98) { hi = i; break; } } }; double lo, hi, lo2, hi2;
		count(p.plate, true, 7); if (n < 1000) return; range(lo, hi); std::fill(h.begin(), h.end(), 0); n = 0; for (auto &e : p.ex) count(e.img, false, 5); if (n < 1000) return; range(lo2, hi2); lo = std::min(lo, lo2); hi = std::max(hi, hi2); if (hi - lo > 130) return;
		const double k = std::min(3., 225 / std::max(1., hi - lo)), c = 15 - k * lo; auto put_ = [&](Bytes &b) { uchar t[256]; for (int i = 0; i < 256; i++) t[i] = cv::saturate_cast<uchar>(k * i + c); for (size_t i = 0; i + 3 < b.d.size(); i += 4) for (int j = 0; j < 3; j++) b.d[i + j] = t[b.d[i + j]]; };
		put_(p.plate); for (auto &e : p.ex) put_(e.img); dim = on = true; a0 = a = cv::Vec3f::all((float)(1 / k)); b0 = b = cv::Vec3f::all((float)(-c / k)); grey();
	}
	void grey() { ya = .114 * a[0] + .587 * a[1] + .299 * a[2]; yb = .114 * b[0] + .587 * b[1] + .299 * b[2]; }
	// live = out[0..2] * picture as registered + out[3..5]
	void share(float *o) const { for (int c = 0; c < 3; c++) { o[c] = a[c] / a0[c]; o[3 + c] = (b[c] - a[c] / a0[c] * b0[c]) / 255; } }
	// Hand and arm hide much of the pad: the line on which most of the visible points lie is taken. true = switched on or off
	bool update(const Matcher &m, const Frame &f)
	{
		struct P { cv::Vec3f p, s; }; std::vector<P> v; v.reserve(1300); constexpr int NX = 40, NY = 32;
		for (int j = 0; j < NY; j++) for (int i = 0; i < NX; i++) {
			const int x = (int)((i + .5) * m.W / NX), y = (int)((j + .5) * m.H / NY); if (x < 4 || y < 4 || x > m.W - 5 || y > m.H - 5 || m.mask.at<uchar>(y / 2, x / 2)) continue; cv::Vec3f p(0, 0, 0), s(0, 0, 0); float lo = 255, hi = 0;
			for (int k = 0; k < 4; k++) { const int u = x + (k & 1 ? 2 : -2), w = y + (k & 2 ? 2 : -2); const auto z = m.plate.at<cv::Vec3b>(w, u); lo = std::min<float>(lo, z[1]); hi = std::max<float>(hi, z[1]); s += m.sample(f, u, w); p += cv::Vec3f(z[0], z[1], z[2]); } if (hi - lo > 24) continue; v.push_back({p * .25f, s * .25f});
		}
		const int n = (int)v.size(); if (n < 150) return false; std::uniform_int_distribution<int> pick(0, n - 1); auto fits = [&](const P &q, const cv::Vec3f &A, const cv::Vec3f &B) { double e = 0; for (int c = 0; c < 3; c++) { const float x = q.s[c], z = std::clamp(A[c] * q.p[c] + B[c], 0.f, 255.f); e = std::max<double>(e, std::abs(x - z)); } return e < 11; };
		cv::Vec3f A = a, B = b; int top = 0; { int k = 0; for (auto &q : v) k += fits(q, A, B); top = k; }
		for (int it = 0; it < 160; it++) {
			const P &q = v[pick(rng)], &r = v[pick(rng)]; cv::Vec3f A1, B1; bool ok = true; for (int c = 0; c < 3 && ok; c++) { const float d = r.p[c] - q.p[c]; if (std::abs(d) < 25) { ok = false; break; } A1[c] = (r.s[c] - q.s[c]) / d; B1[c] = q.s[c] - A1[c] * q.p[c]; ok = A1[c] > .1f && A1[c] < 4 && std::abs(B1[c]) < 130; } if (!ok) continue;
			int k = 0; for (auto &q2 : v) k += fits(q2, A1, B1); if (k > top) top = k, A = A1, B = B1;
		}
		if (top < std::max(120, n * 3 / 10)) return false; double off = 0; cv::Vec3f G;
		for (int it = 0; it < 3; it++) {
			double sp[3] = {}, ss[3] = {}, pp[3] = {}, ps[3] = {}; int k = 0; for (auto &q : v) if (fits(q, A, B)) { bool cut = false; for (int c = 0; c < 3; c++) cut |= q.s[c] > 250 || q.s[c] < 3; if (cut) continue; k++; for (int c = 0; c < 3; c++) { sp[c] += q.p[c]; ss[c] += q.s[c]; pp[c] += (double)q.p[c] * q.p[c]; ps[c] += (double)q.p[c] * q.s[c]; } }
			if (k < 100) return false; off = 0; for (int c = 0; c < 3; c++) { const double var = pp[c] / k - sp[c] * sp[c] / k / k; if (var < 120) return false; A[c] = (float)((ps[c] / k - sp[c] * ss[c] / k / k) / var); B[c] = (float)((ss[c] - A[c] * sp[c]) / k); if (A[c] < .1f || A[c] > 4) return false; G[c] = (float)std::clamp(ps[c] / pp[c], .75, 1.3); const double mu = sp[c] / k, sd = 1.7 * std::sqrt(var); for (double x : {std::max(0., mu - sd), std::min(255., mu + sd)}) off = std::max(off, std::abs(A[c] * x + B[c] - G[c] * x)); }
		}
		const bool was = on; on = dim || off > (on ? STOP : START); if (!on) { a = {1, 1, 1}; b = {0, 0, 0}; } else { const float k = was ? .25f : 1; a += k * (A - a); b += k * (B - b); } grey(); return on != was;
	}
	void put(Frame &f) const { f.toned = on; if (!on) return; for (int c = 0; c < 3; c++) { f.ta[c] = 1 / a[c]; f.tb[c] = -b[c] / a[c]; } f.ya = 1 / ya; f.yb = -yb / ya; }
};
}
