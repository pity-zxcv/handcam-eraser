// SPDX-License-Identifier: GPL-3.0-or-later
// The mouse is stiff. One shape, how high each part of its rim lies (seen from the side it shifts by that much), the point straight under the camera
// and a slightly wrong place, angle and size per photo have to explain the outlines found in all photos. What does not fit is artwork or
// shadow that was taken for the rim: it loses its weight, and the other photos say where the rim is.
#pragma once
#include "track.h"
#include <numeric>
namespace hc {
struct Stiff {
	static constexpr int N = 180, HC = 24, HH = 7, HB = 4, A = 2 * HC - 1, B = 2 * HH - 1, C = 2 * HB - 1, G = A + B + C + 2;      // angles; harmonics of shape, height and bend; number of common values
	static constexpr double HAND = 1;      // a corrected outline is used in its photo as it is; for the common shape it counts like any other, so that one careless line does not bend the rest
	typedef std::vector<double> Ring;
	std::vector<double> R; std::vector<V2> at; std::vector<double> th; std::vector<Ring> u, fit, w; std::vector<char> fixed;      // R: radius that is 100 %; at, th: place (from the middle of the picture, work px) and angle of each photo; u: outline found, %; fit: the common one there; w: trust; fixed: drawn by the user
	std::vector<double> x; std::vector<V2> dir; cv::Mat bas;      // x: shape, height, bend, straight below, then dx, dy, angle, size for each photo

	struct Common { Ring c, h, b; std::vector<V2> n; V2 below; };
	Common common(const double *p) const
	{
		Common o; o.c.resize(N); o.h.resize(N); o.b.resize(N); o.n.resize(N); for (int i = 0; i < N; i++) { const double *b = bas.ptr<double>(i); for (int k = 0; k < A; k++) o.c[i] += b[k] * p[k]; for (int k = 0; k < B; k++) o.h[i] += 20 * b[k] * p[A + k]; for (int k = 0; k < C; k++) o.b[i] += 20 * b[k] * p[A + B + k]; }
		for (int i = 0; i < N; i++) { int a = (i + N - 2) % N, b = (i + 2) % N; V2 d = dir[b] * (R[b] * o.c[b] / 100) - dir[a] * (R[a] * o.c[a] / 100); double l = std::max(len(d), 1e-6); o.n[i] = {d.y / l, -d.x / l}; } o.below = {p[A + B + C] * 400, p[A + B + C + 1] * 400}; return o;
	}
	void see(const Common &m, int j, const double *q, double *out) const      // the common shape as photo j has to show it
	{
		const V2 v = rot(-th[j], at[j] - m.below) * .001; const double s = 1 + q[3] * .02, co = std::cos(q[2] * .025) * s, si = std::sin(q[2] * .025) * s; double an[N + 1], ra[N + 1];
		for (int i = 0; i < N; i++) { const double e = v.x * m.n[i].x + v.y * m.n[i].y; const V2 p = dir[i] * (R[i] * m.c[i] / 100) + v * m.h[i] + m.n[i] * (m.b[i] * e * e), z{co * p.x - si * p.y + q[0] * 3, si * p.x + co * p.y + q[1] * 3}; const double t = std::atan2(z.y, z.x) * N / (2 * CV_PI); an[i] = i + std::remainder(t - i, (double)N); ra[i] = len(z); }
		an[N] = an[0] + N; ra[N] = ra[0]; for (int i = 0; i < N; i++) out[i] = -1; for (int i = 0; i < N; i++) if (an[i + 1] > an[i] && an[i + 1] - an[i] < N / 4) for (int k = (int)std::ceil(an[i]); k <= an[i + 1]; k++) { int a = ((k % N) + N) % N; out[a] = std::max(out[a], (ra[i] + (ra[i + 1] - ra[i]) * (k - an[i]) / (an[i + 1] - an[i])) * 100 / R[a]); }
		for (int i = 0; i < N; i++) if (out[i] < 0) out[i] = ra[i] * 100 / R[i];
	}
	bool solve()
	{
		const int n = (int)u.size(), M = G + 4 * n; if (n < 3) return false; fixed.resize(n); dir.resize(N); bas.create(N, A, CV_64F); for (int i = 0; i < N; i++) { const double t = 2 * CV_PI * i / N; dir[i] = {std::cos(t), std::sin(t)}; for (int k = 0; k < A; k++) bas.at<double>(i, k) = !k ? 1 : k & 1 ? std::cos((k + 1) / 2 * t) : std::sin(k / 2 * t); }
		x.assign(M, 0.); { Ring m(N); for (int i = 0; i < N; i++) { std::vector<float> v; for (auto &r : u) v.push_back((float)r[i]); m[i] = Matcher::med(v); } for (int k = 0; k < A; k++) for (int i = 0; i < N; i++) x[k] += m[i] * bas.at<double>(i, k) * (k ? 2. : 1.) / N; } x[A] = -1.5;
		fit.assign(n, Ring(N)); w = fit; std::vector<double> pull(M, 0.), want(M, 0.); for (int k = 0; k < B; k++) pull[A + k] = k ? 10 : .05; want[A] = -1.5; for (int k = 0; k < C; k++) pull[A + B + k] = 4; pull[G - 2] = pull[G - 1] = 9; for (int k = G; k < M; k++) pull[k] = 9;
		auto cost = [&](const std::vector<double> &p, double sg, bool keep) { Common m = common(p.data()); std::vector<double> part(n); Matcher::each(n, true, [&](size_t j) { double o[N], s = 0; see(m, (int)j, &p[G + 4 * j], o); for (int i = 0; i < N; i++) { const double e = (u[j][i] - o[i]) / sg; s += (fixed[j] ? HAND : 1) * std::log1p(e * e); if (keep) fit[j][i] = o[i], w[j][i] = (fixed[j] ? HAND : 1) / (1 + e * e); } part[j] = s * sg * sg; }); double s = std::accumulate(part.begin(), part.end(), 0.); for (int k = 0; k < M; k++) s += pull[k] * (p[k] - want[k]) * (p[k] - want[k]); return s; };
		for (double sg : {8., 3., 1.}) {
			double lam = 1e-3, now = cost(x, sg, true); for (int it = 0; it < 30; it++) {
				const Common m = common(x.data()); std::vector<Common> mk(G); const double H = 1e-3; Matcher::each(G, true, [&](size_t k) { auto p = x; p[k] += H; mk[k] = common(p.data()); });
				std::vector<cv::Mat> JJ(n), Jy(n); Matcher::each(n, true, [&](size_t j) { cv::Mat J(N, G + 4, CV_64F), y(N, 1, CV_64F); double o[N], q[N]; const double *pj = &x[G + 4 * j]; see(m, (int)j, pj, o); for (int k = 0; k < G + 4; k++) { double pp[4] = {pj[0], pj[1], pj[2], pj[3]}; if (k >= G) pp[k - G] += H; see(k < G ? mk[k] : m, (int)j, pp, q); for (int i = 0; i < N; i++) J.at<double>(i, k) = (q[i] - o[i]) / H * std::sqrt(w[j][i]); } for (int i = 0; i < N; i++) y.at<double>(i) = (u[j][i] - o[i]) * std::sqrt(w[j][i]); cv::mulTransposed(J, JJ[j], true); Jy[j] = J.t() * y; });
				cv::Mat S = cv::Mat::zeros(M, M, CV_64F), y = cv::Mat::zeros(M, 1, CV_64F); auto id = [&](int j, int k) { return k < G ? k : k + 4 * j; }; for (int j = 0; j < n; j++) for (int a = 0; a < G + 4; a++) { y.at<double>(id(j, a)) += Jy[j].at<double>(a); for (int b = 0; b < G + 4; b++) S.at<double>(id(j, a), id(j, b)) += JJ[j].at<double>(a, b); } for (int k = 0; k < M; k++) S.at<double>(k, k) += pull[k], y.at<double>(k) += pull[k] * (want[k] - x[k]);
				bool better = false; double was = now; for (int t = 0; t < 6 && !better; t++) { cv::Mat Z = S.clone(), d; for (int k = 0; k < M; k++) Z.at<double>(k, k) *= 1 + lam, Z.at<double>(k, k) += 1e-9; if (!cv::solve(Z, y, d, cv::DECOMP_CHOLESKY)) { lam *= 10; continue; } auto p = x; for (int k = 0; k < M; k++) p[k] += d.at<double>(k); const double c = cost(p, sg, false); if (c < now) { x = p; now = c; lam = std::max(lam / 5, 1e-7); better = true; } else lam *= 6; }
				if (!better) break; cost(x, sg, true); if (was - now < 1e-4 * now) break;
			}
		}
		cost(x, 1, true); return true;
	}
	Ring shape() const { return common(x.data()).c; }
};
}
