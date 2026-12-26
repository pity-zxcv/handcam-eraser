// SPDX-License-Identifier: GPL-3.0-or-later
// Fuses camera measurements with Raw Input (extended Kalman filter + fixed-lag smoothing),
// and learns by itself how mouse counts map to pixels and how late the camera is.
#pragma once
#include "track.h"
namespace hc {
struct Calib {
	double A[4] = {}, w[2] = {15.7, -119.7}, b[2] = {}, lag = .045; int sure = 0, fits = 0;   /* sure: fits this session, fits: ever */ double err = 0;
	struct Row { double t, x, y, th; bool ok; }; std::deque<Row> h;
	void add(double t, const Meas &q, bool dup) { h.push_back({t, q.x, q.y, q.th, q.state == 0 && q.s >= .6 && !dup}); if (h.size() > 1500) h.pop_front(); }
	// For each candidate delay solve [a -b; b a] and the sensor position w by robust least squares; keep the delay that fits best.
	bool fit(const RawView &raw)
	{
		const double pw = std::min(1., .1 + .1 * fits);      // the sensor never moves inside the mouse, so hold on to what is known
		 struct Pair { double t0, t1, dx, dy, th0, th1; }; std::vector<Pair> P;
		for (size_t i = 0, j = 0; i < h.size(); i++) { while (j < h.size() && h[j].t < h[i].t + .058) j++; if (j == h.size()) break; auto &a = h[i], &c = h[j]; if (a.ok && c.ok && c.t - a.t < .14) P.push_back({a.t, c.t, c.x - a.x, c.y - a.y, a.th, c.th}); }
		std::vector<Pair> mv; for (auto &p : P) if (std::hypot(p.dx, p.dy) > 8 || len(raw.at(p.t1 - lag, false) - raw.at(p.t0 - lag, false)) > 60) mv.push_back(p);
		if (mv.size() < (h.size() > 1 && h.back().t - h.front().t > .024 * (h.size() - 1) ? 45u : 90u)) return false;      // a slow camera needs as long as a fast one, not as many pictures
		 double total = 0; for (auto &p : mv) total += std::hypot(p.dx, p.dy); total /= mv.size();
		double best = 1e9, close = 1e9, cl = lag, csol[4] = {}, sol[4] = {}, L0 = sure > 1 ? lag - .012 : -.02, L1 = sure > 1 ? lag + .012 : .25, bl = 0; std::vector<std::pair<double, double>> cost; std::vector<double> res(mv.size());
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
			auto q = res; std::nth_element(q.begin(), q.begin() + q.size() / 2, q.end()); double m = q[q.size() / 2]; cost.push_back({L, m}); if (std::abs(L - lag) <= .013 && m < close) { close = m; cl = L; for (int i = 0; i < 4; i++) csol[i] = s[i]; } if (m < best) { best = m; bl = L; for (int i = 0; i < 4; i++) sol[i] = s[i]; }
		}
		// swings that repeat can fit a quite different delay by chance: leave the known one only for something clearly better, and then fully
		const bool jump = (sure || fits > 2) && std::abs(bl - lag) > .013; if (jump && close < 1e8 && best > .7 * close) { best = close; bl = cl; for (int i = 0; i < 4; i++) sol[i] = csol[i]; }
		err = best; double k = std::hypot(sol[0], sol[1]); size_t bi = 0; while (cost[bi].first != bl) bi++;
		if (best > .28 * total || bi == 0 || bi + 1 == cost.size() || k < .001 || k > 5) return false;
		bl += .002 * para(-cost[bi - 1].second, -cost[bi].second, -cost[bi + 1].second); double f = sure == 0 || std::abs(bl - lag) > .015 ? 1 : .25;
		if (std::hypot(sol[2], sol[3]) > 330) return false;
		lag += f * (bl - lag); double a = A[0] + f * (sol[0] - A[0]), b_ = A[2] + f * (sol[1] - A[2]); A[0] = A[3] = a; A[2] = b_; A[1] = -b_; for (int i = 0; i < 2; i++) w[i] += std::max(.05, 1. / (fits + 1)) * (sol[2 + i] - w[i]);
		// how much the hand turns the mouse as it moves (differs between people)
		double xx = 4000, xy = 0, yy = 4000, gx = 0, gy = 0, tt = 1e-9, ex = 0; for (auto &p : mv) { V2 u = raw.at(p.t1 - lag, false) - raw.at(p.t0 - lag, false); u = {A[0] * u.x + A[1] * u.y, A[2] * u.x + A[3] * u.y}; double d = p.th1 - p.th0; if (std::abs(d) > 25) continue; xx += u.x * u.x; xy += u.x * u.y; yy += u.y * u.y; gx += u.x * d; gy += u.y * d; tt += d * d; }
		double D = xx * yy - xy * xy, bx = (yy * gx - xy * gy) / D, by = (xx * gy - xy * gx) / D; ex = (bx * gx + by * gy) / tt; if (ex < .25) bx = by = 0;
		b[0] += f * (bx - b[0]); b[1] += f * (by - b[1]); sure++; fits++; return true;
	}
};

struct Fusion {
	struct Node {
		double t; cv::Vec4d X; cv::Matx44d P; V2 c; cv::Vec4d xp; cv::Matx44d pp, cross; bool exact = false;
		V2 z; double zt = 0, sv = 0, st = 0; bool ok = false;      // measured anchor and angle, how far they are usually off
		double air = 0, doubt = 1, doubt_a = 1;                                 // px the counts were wrong by since the picture before (mouse in the air); how much worse than usual the measurement is
	};
	static inline double RG = 1, R0 = 7, RV = .1, RS = 0, RD = 25, RN = 5, QP = .05, EV = .1; static inline double F0 = 5, FS = 60, FV = .03, FT = 3; double rb[2][3] = {}, rn[2] = {};     // offsets of the two coarse ways to measure: outline, and smeared grip (s > 1)
	static inline double KEEP = .9, WA = 1.2, WS = .022, AA = .08, LA = .25, LV = .5, LS = .03;      // a wrist turns the mouse on the spot too, where there are no counts: how long a turn goes on, how suddenly it starts
	bool solid = false; std::deque<Node> h; double last_good = -1e9, last_exact = -1e9;
	struct Old { double t; int k; V2 z; double th; }; std::deque<Old> seen; double bias[MAXEX][3] = {}; double cnt[MAXEX] = {};
	void reset() { h.clear(); seen.clear(); }
	static inline double NU = 3, NM = 4, AMAX = 1e9, PASS = 2, SURE = .35;
	V2 moved(const Node &o, const Node &n, const Calib &C) const { V2 d = n.c - o.c; return {C.A[0] * d.x + C.A[1] * d.y, C.A[2] * d.x + C.A[3] * d.y}; }
	void advance(const Node &o, Node &n, const Calib &C) const
	{
		const double dt = (n.t - o.t) * 60; const V2 u = moved(o, n, C); const double sp = len(u), nz = C.sure ? sp : 45, rho = std::pow(KEEP, dt), da = C.b[0] * u.x + C.b[1] * u.y + rho * dt * o.X[3];
		V2 v = rot(o.X[2] + da / 2, u); n.X = {o.X[0] + v.x, o.X[1] + v.y, o.X[2] + da, rho * o.X[3]}; cv::Matx44d F = cv::Matx44d::eye();
		F(0, 2) = -v.y * D2R; F(1, 2) = v.x * D2R; F(0, 3) = F(0, 2) * rho * dt / 2; F(1, 3) = F(1, 2) * rho * dt / 2; F(2, 3) = rho * dt; F(3, 3) = rho; n.cross = o.P * F.t(); double qp = base(sp) + n.air * n.air, turn = std::min(n.air, 60.), qa = std::pow(AA + .018 * nz, 2) + std::pow(.03 * turn, 2), qw = std::pow(WA, 2) + std::pow(WS * nz, 2);
		if (!C.sure) qp = 900; cv::Matx44d Q = cv::Matx44d::diag({qp, qp, qa + qw, qw}); Q(2, 3) = Q(3, 2) = qw; n.P = F * n.cross + Q; n.xp = n.X; n.pp = n.P;
		if (!n.ok) return; const V2 W{C.w[0], C.w[1]}, r = rot(n.X[2], W); cv::Vec3d e(n.z.x - n.X[0] - r.x, n.z.y - n.X[1] - r.y, n.zt - n.X[2]);
		cv::Matx34d Hm = cv::Matx34d::eye(); Hm(0, 2) = -r.y * D2R; Hm(1, 2) = r.x * D2R; cv::Matx43d B = n.P * Hm.t(); cv::Matx33d S = Hm * B + cv::Matx33d::diag({n.sv * n.sv * n.doubt, n.sv * n.sv * n.doubt, n.st * n.st * n.doubt_a}); cv::Matx43d K = B * S.inv(cv::DECOMP_CHOLESKY); n.X += K * e; n.P = n.P - K * B.t(); n.P = (n.P + n.P.t()) * .5;
	}
	double off(size_t i) const { return std::sqrt(std::max(0., (h[i].P(0, 0) + h[i].P(1, 1)) / 2)); }
	static double base(double sp) { return std::pow(SURE + QP * sp, 2); }
	// Counts are exact while the mouse stands on the pad and worthless while it is in the air; a measurement is close or, now and then, far off. The pictures before
	// and after tell which: both are weighed again with what is left over once the whole window has been joined.
	void push(double t, const Meas &q, bool dup, const Calib &C, const RawView &raw)
	{
		bool rough = q.state == 4, ok = (q.state == 0 || q.state == 3 || rough) && q.k >= 0 && !dup; const V2 W{C.w[0], C.w[1]}; if (!h.empty() && (t <= h.back().t || t - last_good > .75)) reset();
		Node n{}; n.t = t; n.c = raw.at(t); n.ok = ok; const bool fit = rough && q.s > 1;
		if (ok) { static const double none[3] = {}; const bool line = solid && q.line; const double *b = rough ? rb[fit] : line ? none : bias[q.k]; n.zt = q.th - b[2]; n.z = V2{q.x, q.y} - rot(n.zt, {b[0], b[1]}); last_good = t; if (!rough) last_exact = t, n.exact = q.state == 0; }
		if (h.empty()) { if (!ok) return; V2 s = n.z - rot(n.zt, W); n.X = {s.x, s.y, n.zt, 0}; n.P = cv::Matx44d::diag({6, 6, 1, .08}); h.push_back(n); return; }
		const Node &o = h.back(); const double sp = len(moved(o, n, C));
		if (ok) {
			n.sv = fit ? F0 + FS * std::max(0., 1.75 - q.s) + FV * sp : rough ? (q.s < .12 ? 20 : R0 + RS * std::max(0., .3 - q.s)) + RV * sp : 1.3 + EV * sp + 30 * std::clamp(.7 - q.s, 0., .2); n.st = (fit ? FT : rough ? 5 : 1 + 15 * std::clamp(.7 - q.s, 0., .2)) + .04 * sp; if (solid && q.line) n.sv = LV + LS * sp + 30 * std::clamp(.7 - q.s, 0., .2), n.st = LA + .015 * sp + 4 * std::clamp(.7 - q.s, 0., .2); seen.push_back({t, solid && q.line ? -3 : fit ? -2 : rough ? -1 : q.k, {q.x, q.y}, q.th});
			// first guess: how far the camera saw it go against what the counts say
			int i = (int)h.size() - 1; while (i >= 0 && !h[i].ok) i--; if (i >= 0 && C.sure) { const Node &a = h[i]; V2 d = (n.z - rot(n.zt, W)) - (a.z - rot(a.zt, W)) - rot((a.zt + n.zt) / 2, moved(a, n, C)); double g = std::sqrt(std::max(0., len(d) * len(d) - 4 * (n.sv * n.sv + a.sv * a.sv))) / (double)(h.size() - i); n.air = std::min(AMAX, g); for (size_t j = i + 1; j < h.size(); j++) h[j].air = std::max(h[j].air, n.air); }
		}
		h.push_back(n); if (h.size() > 24) h.pop_front(); for (size_t i = 1; i < h.size(); i++) advance(h[i - 1], h[i], C); if (!C.sure) return;
		for (int k = 0; k < (int)PASS; k++) {
			auto s = smooth();
			for (size_t i = 1; i < h.size(); i++) {
				Node &a = h[i]; const V2 u = moved(h[i - 1], a, C); const double dt = (a.t - h[i - 1].t) * 60, th = (s[i][2] + s[i - 1][2]) / 2, qb = base(len(u)); V2 v = rot(th, u), d{s[i][0] - s[i - 1][0] - v.x, s[i][1] - s[i - 1][1] - v.y}; double w = std::max(1., (NU + (d.x * d.x + d.y * d.y) / qb) / (NU + 2)); a.air = std::sqrt(qb * (w - 1)); (void)dt;
				if (a.ok) { V2 r = rot(s[i][2], W), e{a.z.x - s[i][0] - r.x, a.z.y - s[i][1] - r.y}; double et = a.zt - s[i][2]; a.doubt = std::max(1., (NM + (e.x * e.x + e.y * e.y) / (a.sv * a.sv)) / (NM + 2)); a.doubt_a = std::max(1., (NM + et * et / (a.st * a.st)) / (NM + 1)); }
			}
			for (size_t i = 1; i < h.size(); i++) advance(h[i - 1], h[i], C);
		}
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
		V2 e = rot(-th, o.z - a); double d[3] = {e.x, e.y, o.th - th};
		if (o.k == -3) return;
		if (o.k < 0) {   // colour and outline alone sit a little to one side of the wheel pattern; learn it where the pattern was seen close by
			bool near_ = false; for (size_t j = i > (size_t)RN ? i - (size_t)RN : 0; j < h.size() && j <= i + (size_t)RN; j++) near_ |= h[j].exact; if (!near_ || std::hypot(d[0], d[1]) > 45 || std::abs(d[2]) > 25) return;
			const int c = o.k == -2; double g = RG * std::max(.02, 1 / (++rn[c] + 12)), *r = rb[c]; for (int j = 0; j < 3; j++) r[j] += g * std::clamp(d[j] - r[j], j < 2 ? -20. : -6., j < 2 ? 20. : 6.); return;
		}
		cnt[o.k]++; if (std::hypot(d[0], d[1]) > 8 || std::abs(d[2]) > 6) return; double g = std::max(.0015, .3 / (cnt[o.k] + 20)), n = 0, m[3] = {}; for (int j = 0; j < 3; j++) bias[o.k][j] += g * std::clamp(d[j] - bias[o.k][j], -2., 2.);
		for (int k = 0; k < (int)MAXEX; k++) { n += cnt[k]; for (int j = 0; j < 3; j++) m[j] += cnt[k] * bias[k][j]; } for (int k = 0; k < (int)MAXEX; k++) if (cnt[k]) for (int j = 0; j < 3; j++) bias[k][j] -= m[j] / n;
	}
};
}
