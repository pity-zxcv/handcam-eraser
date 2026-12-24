// SPDX-License-Identifier: GPL-3.0-or-later
// Fuses camera measurements with Raw Input (extended Kalman filter + fixed-lag smoothing),
// and learns by itself how mouse counts map to pixels and how late the camera is.
#pragma once
#include "track.h"
namespace hc {
struct Calib {
	double A[4] = {}, w[2] = {15.7, -119.7}, b[2] = {}, lag = .045; int sure = 0, fits = 0;   /* sure: fits this session, fits: ever */ double err = 0;
	struct Row { double t, x, y, th; bool ok; }; std::deque<Row> h;
	void add(double t, const Meas &q, bool dup) { h.push_back({t, q.x, q.y, q.th, q.state == 0 && !dup}); if (h.size() > 1500) h.pop_front(); }
	// For each candidate delay solve [a -b; b a] and the sensor position w by robust least squares; keep the delay that fits best.
	bool fit(const RawView &raw)
	{
		const int N = 4; const double pw = std::min(1., .1 + .1 * fits);      // the sensor never moves inside the mouse, so hold on to what is known
		 struct Pair { double t0, t1, dx, dy, th0, th1; }; std::vector<Pair> P;
		for (size_t i = 0; i + N < h.size(); i++) { auto &a = h[i], &c = h[i + N]; if (a.ok && c.ok && c.t - a.t < .11 && c.t > a.t) P.push_back({a.t, c.t, c.x - a.x, c.y - a.y, a.th, c.th}); }
		std::vector<Pair> mv; for (auto &p : P) if (std::hypot(p.dx, p.dy) > 8 || len(raw.at(p.t1 - lag, false) - raw.at(p.t0 - lag, false)) > 60) mv.push_back(p);
		if (mv.size() < 90) return false; double total = 0; for (auto &p : mv) total += std::hypot(p.dx, p.dy); total /= mv.size();
		double best = 1e9, sol[4] = {}, L0 = sure > 1 ? lag - .012 : -.02, L1 = sure > 1 ? lag + .012 : .25, bl = 0; std::vector<std::pair<double, double>> cost; std::vector<double> res(mv.size());
		for (double L = L0; L <= L1 + 1e-9; L += .002) {
			std::vector<V2> c(mv.size()); for (size_t i = 0; i < mv.size(); i++) c[i] = rot((mv[i].th0 + mv[i].th1) / 2, raw.at(mv[i].t1 - L, false) - raw.at(mv[i].t0 - L, false));
			cv::Vec4d s(A[0], A[2], w[0], w[1]); std::vector<double> wt(mv.size(), 1.);
			for (int it = 0; it < 5; it++) {
				cv::Matx44d H = cv::Matx44d::zeros(); cv::Vec4d g(0, 0, 0, 0); H(0, 0) = H(1, 1) = 1e-3; H(2, 2) = H(3, 3) = pw; g[2] = pw * w[0]; g[3] = pw * w[1];
				for (size_t i = 0; i < mv.size(); i++) {
					double c0 = cos(mv[i].th0 * D2R), s0 = sin(mv[i].th0 * D2R), c1 = cos(mv[i].th1 * D2R), s1 = sin(mv[i].th1 * D2R), dc = c1 - c0, ds = s1 - s0;
					cv::Vec4d r1(c[i].x, -c[i].y, dc, -ds), r2(c[i].y, c[i].x, ds, dc); H += wt[i] * (r1 * r1.t() + r2 * r2.t()); g += wt[i] * (r1 * mv[i].dx + r2 * mv[i].dy);
				}
				cv::solve(H, g, s, cv::DECOMP_CHOLESKY);
				for (size_t i = 0; i < mv.size(); i++) { auto &p = mv[i]; V2 W{s[2], s[3]}, e = V2{s[0] * c[i].x - s[1] * c[i].y, s[1] * c[i].x + s[0] * c[i].y} + rot(p.th1, W) - rot(p.th0, W) - V2{p.dx, p.dy}; res[i] = len(e); wt[i] = 1 / (1 + res[i] * res[i] / 9); }
			}
			auto q = res; std::nth_element(q.begin(), q.begin() + q.size() / 2, q.end()); double m = q[q.size() / 2]; cost.push_back({L, m}); if (m < best) { best = m; bl = L; for (int i = 0; i < 4; i++) sol[i] = s[i]; }
		}
		err = best; double k = std::hypot(sol[0], sol[1]); size_t bi = 0; while (cost[bi].first != bl) bi++;
		if (best > .28 * total || bi == 0 || bi + 1 == cost.size() || k < .001 || k > 5) return false;
		bl += .002 * para(-cost[bi - 1].second, -cost[bi].second, -cost[bi + 1].second); double f = sure == 0 ? 1 : .25;
		if (std::hypot(sol[2], sol[3]) > 330) return false;
		lag += f * (bl - lag); double a = A[0] + f * (sol[0] - A[0]), b_ = A[2] + f * (sol[1] - A[2]); A[0] = A[3] = a; A[2] = b_; A[1] = -b_; for (int i = 0; i < 2; i++) w[i] += std::max(.05, 1. / (fits + 1)) * (sol[2 + i] - w[i]);
		// how much the hand turns the mouse as it moves (differs between people)
		double xx = 4000, xy = 0, yy = 4000, gx = 0, gy = 0, tt = 1e-9, ex = 0; for (auto &p : mv) { V2 u = raw.at(p.t1 - lag, false) - raw.at(p.t0 - lag, false); u = {A[0] * u.x + A[1] * u.y, A[2] * u.x + A[3] * u.y}; double d = p.th1 - p.th0; if (std::abs(d) > 25) continue; xx += u.x * u.x; xy += u.x * u.y; yy += u.y * u.y; gx += u.x * d; gy += u.y * d; tt += d * d; }
		double D = xx * yy - xy * xy, bx = (yy * gx - xy * gy) / D, by = (xx * gy - xy * gx) / D; ex = (bx * gx + by * gy) / tt; if (ex < .25) bx = by = 0;
		b[0] += f * (bx - b[0]); b[1] += f * (by - b[1]); sure++; fits++; return true;
	}
};

struct Fusion {
	struct Node { double t; cv::Vec4d X; cv::Matx44d P; V2 c; cv::Vec4d xp; cv::Matx44d pp, cross; bool prior; };
	std::deque<Node> h; double last_good = -1e9, last_exact = -1e9;
	struct Old { double t; int k; V2 z; double th; }; std::deque<Old> seen; double bias[MAXEX][3] = {}; double cnt[MAXEX] = {};
	void reset() { h.clear(); seen.clear(); }
	void push(double t, const Meas &q, bool dup, const Calib &C, const RawView &raw)
	{
		bool rough = q.state == 4, ok = (q.state == 0 || q.state == 3 || rough) && q.k >= 0 && !dup; V2 W{C.w[0], C.w[1]}, z; double zt = 0; if (ok) { zt = q.th - bias[q.k][2]; z = V2{q.x, q.y} - rot(zt, {bias[q.k][0], bias[q.k][1]}); }
		if (!h.empty() && (t <= h.back().t || t - last_good > .75)) reset(); V2 c = raw.at(t);
		if (h.empty()) { if (!ok) return; last_good = t; if (!rough) last_exact = t; V2 s = z - rot(zt, W); Node n{}; n.t = t; n.X = {s.x, s.y, zt, 0}; n.P = cv::Matx44d::diag({6, 6, 1, .08}); n.c = c; h.push_back(n); return; }
		const Node &o = h.back(); double dt = (t - o.t) * 60; V2 dc = c - o.c, u{C.A[0] * dc.x + C.A[1] * dc.y, C.A[2] * dc.x + C.A[3] * dc.y}; double sp = len(u), nz = C.sure ? sp : 45, rho = std::pow(.67, dt), da = C.b[0] * u.x + C.b[1] * u.y + rho * dt * o.X[3];
		V2 v = rot(o.X[2] + da / 2, u); Node n{}; n.t = t; n.c = c; n.prior = true; n.X = {o.X[0] + v.x, o.X[1] + v.y, o.X[2] + da, rho * o.X[3]}; cv::Matx44d F = cv::Matx44d::eye();
		F(0, 2) = -v.y * D2R; F(1, 2) = v.x * D2R; F(0, 3) = F(0, 2) * rho * dt / 2; F(1, 3) = F(1, 2) * rho * dt / 2; F(2, 3) = rho * dt; F(3, 3) = rho; n.cross = o.P * F.t(); double qp = std::pow(.35 + .05 * nz, 2), qa = std::pow(.04 + .018 * nz, 2), qw = std::pow(.04 + .022 * nz, 2);
		if (!C.sure) qp = 900; cv::Matx44d Q = cv::Matx44d::diag({qp, qp, qa + qw, qw}); Q(2, 3) = Q(3, 2) = qw; n.P = F * n.cross + Q; n.xp = n.X; n.pp = n.P;
		if (ok) {
			V2 r = rot(n.X[2], W); cv::Vec3d e(z.x - n.X[0] - r.x, z.y - n.X[1] - r.y, zt - n.X[2]); double sv = (rough ? q.s < .12 ? 20 : 7 : 1.3) + .1 * sp, st = (rough ? 5 : 1) + .04 * sp, d = std::hypot(e[0], e[1]);
			if (d > 12 + .25 * sp && (q.state == 3 || q.s >= .63 || (rough && d > 45))) { n.P += cv::Matx44d::diag({d * d, d * d, 16, 0}); n.pp = n.P; sv = rough ? 7 : 1.6; st = std::max(st, std::abs(e[2]) * .08); } else { sv *= std::hypot(1, d / (5 * sv)); st *= std::hypot(1, e[2] / (4 * st)); }
			cv::Matx34d Hm = cv::Matx34d::eye(); Hm(0, 2) = -r.y * D2R; Hm(1, 2) = r.x * D2R; cv::Matx43d B = n.P * Hm.t(); cv::Matx33d S = Hm * B + cv::Matx33d::diag({sv * sv, sv * sv, st * st}); cv::Matx43d K = B * S.inv(cv::DECOMP_CHOLESKY); n.X += K * e; n.P = n.P - K * B.t(); n.P = (n.P + n.P.t()) * .5; last_good = t; if (!rough) { last_exact = t; seen.push_back({t, q.k, {q.x, q.y}, q.th}); }
		}
		h.push_back(n); if (h.size() > 24) h.pop_front();
	}
	std::vector<cv::Vec4d> smooth() const
	{
		std::vector<cv::Vec4d> o(h.size()); if (h.empty()) return o; o.back() = h.back().X;
		for (size_t i = h.size() - 1; i > 0; i--) o[i - 1] = h[i - 1].X + h[i].cross * (h[i].pp.inv(cv::DECOMP_LU) * (o[i] - h[i].xp)); return o;
	}
	// Each photo has a small registration error; learn it slowly so switching photos does not make the mouse twitch.
	void learn(const std::vector<cv::Vec4d> &s, const Calib &C)
	{
		if (!C.sure || h.size() < 16) return; size_t i = h.size() - 9; while (!seen.empty() && seen.front().t < h[i].t - 1e-9) seen.pop_front(); if (seen.empty() || std::abs(seen.front().t - h[i].t) > 1e-9) return; Old o = seen.front(); double th = s[i][2]; V2 a = V2{s[i][0], s[i][1]} + rot(th, {C.w[0], C.w[1]});
		V2 e = rot(-th, o.z - a); double d[3] = {e.x, e.y, o.th - th}; cnt[o.k]++; if (std::hypot(d[0], d[1]) > 8 || std::abs(d[2]) > 6) return; double g = std::max(.0015, .3 / (cnt[o.k] + 20)), n = 0, m[3] = {}; for (int j = 0; j < 3; j++) bias[o.k][j] += g * std::clamp(d[j] - bias[o.k][j], -2., 2.);
		for (int k = 0; k < (int)MAXEX; k++) { n += cnt[k]; for (int j = 0; j < 3; j++) m[j] += cnt[k] * bias[k][j]; } for (int k = 0; k < (int)MAXEX; k++) if (cnt[k]) for (int j = 0; j < 3; j++) bias[k][j] -= m[j] / n;
	}
};
}
