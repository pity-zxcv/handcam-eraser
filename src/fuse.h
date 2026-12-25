// SPDX-License-Identifier: GPL-3.0-or-later
// Makes the solid mouse from the registered photos: all photos, the camera and the heights of the lines are fitted together.
// Inside this file lengths are half work px.
#pragma once
#include "track.h"
#include "solid.h"
#include <random>
namespace hc {
struct Fuse {
	struct Pic { cv::Mat g; cv::Mat al; V2 org; };                   // gradient (x, y), opacity, place of the crop
	struct Pose3 { double x, y, th; };                               // th in radians
	struct Pt { double x, y, nx, ny, z, u, z0; bool in; };
	struct Cam { double f = 1200, a = 0, b = 0; };
	std::vector<Pic> F; std::vector<Pose3> P0, P; std::vector<Pt> p; Cam C; V2 mid; int ref = 0, N = 0; double med = 9; std::vector<double> qual; std::vector<int> seen;
	struct Lens { double R[9], f, cx, cy; Lens(const Cam &c, V2 m) : f(c.f), cx(m.x), cy(m.y) { Solid s; s.tx = c.a; s.ty = c.b; s.init(); std::copy(s.R, s.R + 9, R); } V2 see(double gx, double gy, double z) const { const double x = gx - cx, y = gy - cy, w = 1 / (1 + (R[6] * x + R[7] * y - R[8] * z) / f); return {(R[0] * x + R[1] * y - R[2] * z) * w + cx, (R[3] * x + R[4] * y - R[5] * z) * w + cy}; } };
	static V2 turn(double r, V2 v) { const double c = cos(r), s = sin(r); return {c * v.x - s * v.y, s * v.x + c * v.y}; }
	void init(const Profile &pr)
	{
		N = (int)pr.ex.size(); mid = {pr.W / 4., pr.H / 4.}; F.clear(); P0.clear();
		for (auto &e : pr.ex) { cv::Mat c(e.img.h, e.img.w, CV_8UC4, (void *)e.img.d.data()), h, g, gx, gy; c = c(cv::Rect(0, 0, c.cols & ~1, c.rows & ~1)); cv::resize(c, h, {}, .5, .5, cv::INTER_AREA); Pic q; cv::cvtColor(h, g, cv::COLOR_BGRA2GRAY); cv::extractChannel(h, q.al, 3); g.convertTo(g, CV_32F); cv::GaussianBlur(g, g, {0, 0}, 1); cv::Sobel(g, gx, CV_32F, 1, 0, 3, .125); cv::Sobel(g, gy, CV_32F, 0, 1, 3, .125); cv::Mat m[2] = {gx, gy}; cv::merge(m, 2, q.g); q.org = V2{e.ax - e.cx, e.ay - e.cy} * .5; F.push_back(q); P0.push_back({e.ax / 2., e.ay / 2., e.th * D2R}); }
	}
	std::vector<Pt> lines(int i) const                               // of one photo, laid flat into the mouse's axes
	{
		const Pic &q = F[i]; std::vector<Pt> o; const Pose3 &s = P[i]; auto add = [&](double x, double y, V2 n, bool in) { V2 a = turn(-s.th, V2{x, y} + q.org - V2{s.x, s.y}), b = turn(-s.th, n); o.push_back({a.x, a.y, b.x, b.y, in ? 55. : 25., 0, in ? 55. : 25., in}); };
		cv::Mat a, ax, ay, er; q.al.convertTo(a, CV_32F); cv::GaussianBlur(a, a, {0, 0}, 3); cv::Sobel(a, ax, CV_32F, 1, 0); cv::Sobel(a, ay, CV_32F, 0, 1); std::vector<std::vector<cv::Point>> cs; cv::findContours(q.al > 127, cs, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_NONE); if (cs.empty()) return o;
		auto &c = *std::max_element(cs.begin(), cs.end(), [](auto &u, auto &v) { return u.size() < v.size(); }); for (size_t k = 0; k < c.size(); k += 4) { V2 n{ax.at<float>(c[k]), ay.at<float>(c[k])}; double l = len(n); if (l > 1e-3) add(c[k].x, c[k].y, n * (1 / l), false); }
		cv::erode(q.al > 250, er, cv::Mat::ones(13, 13, CV_8U)); struct Q { float m; int x, y; }; std::vector<Q> v; auto mag = [&](int y, int x) { auto g = q.g.at<cv::Vec2f>(y, x); return std::hypot(g[0], g[1]); };
		for (int y = 3; y < er.rows - 3; y++) for (int x = 3; x < er.cols - 3; x++) if (er.at<uchar>(y, x)) { float m = mag(y, x); if (m <= 4) continue; auto g = q.g.at<cv::Vec2f>(y, x); int u = cvRound(g[0] / m), w = cvRound(g[1] / m); if (mag(y + w, x + u) <= m && mag(y - w, x - u) <= m) v.push_back({m, x, y}); }
		std::sort(v.begin(), v.end(), [](auto &a, auto &b) { return a.m > b.m; }); cv::Mat used = cv::Mat::zeros(er.size(), CV_8U); int n = 0; for (auto &z : v) { if (used.at<uchar>(z.y, z.x)) continue; cv::rectangle(used, {z.x - 2, z.y - 2}, {z.x + 2, z.y + 2}, 1, -1); auto g = q.g.at<cv::Vec2f>(z.y, z.x); add(z.x, z.y, V2{g[0], g[1]} * (1. / z.m), true); if (++n >= 300) break; } return o;
	}
	// The line of the photo next to a point of the model, along its normal.
	bool edge(const Pic &q, V2 c, V2 n, bool in, double r, double &d) const
	{
		const int m = (int)(4 * r) + 1; double v[96], s[96]; int b = 0; c = c - q.org; for (int i = 0; i < m; i++) {
			const double t = -r + .5 * i, x = c.x + n.x * t, y = c.y + n.y * t; const int X = (int)std::floor(x), Y = (int)std::floor(y); s[i] = v[i] = 0; if (X < 0 || Y < 0 || X + 1 >= q.g.cols || Y + 1 >= q.g.rows) { if (s[i] > s[b]) b = i; continue; }
			const float u = (float)(x - X), w = (float)(y - Y); const auto *A = q.g.ptr<cv::Vec2f>(Y) + X, *B = q.g.ptr<cv::Vec2f>(Y + 1) + X; cv::Vec2f g = (A[0] * (1 - u) + A[1] * u) * (1 - w) + (B[0] * (1 - u) + B[1] * u) * w; const double l2 = g[0] * g[0] + g[1] * g[1], l = std::sqrt(l2); double z = (g[0] * n.x + g[1] * n.y) / std::sqrt(l2 + 9); if (!in) z = std::abs(z); v[i] = z; s[i] = l > 1.5 ? z * std::sqrt(std::min(l, 20.)) * (1 - .35 * t * t / ((r + 1) * (r + 1))) : 0; if (s[i] > s[b]) b = i; }
		if (v[b] <= .75 || b == 0 || b == m - 1) return false; d = -r + .5 * b + .5 * std::clamp(.5 * (s[b - 1] - s[b + 1]) / std::min(s[b - 1] - 2 * s[b] + s[b + 1], -1e-6), -1., 1.); return true;
	}
	static V2 put(const Lens &L, const Pose3 &s, const Pt &q, double c, double sn) { const double x = q.x + q.nx * q.u, y = q.y + q.ny * q.u; return L.see(c * x - sn * y + s.x, sn * x + c * y + s.y, q.z); }
	double quality(int i, const Pose3 &s) const { Lens L(C, mid); const double c = cos(s.th), sn = sin(s.th); double a[2] = {}, d; int n[2] = {}; for (auto &q : p) { n[q.in]++; if (edge(F[i], put(L, s, q, c, sn), {c * q.nx - sn * q.ny, sn * q.nx + c * q.ny}, q.in, 2, d)) a[q.in] += std::exp(-d * d / 1.44); } return .5 * a[0] / std::max(1, n[0]) + .5 * a[1] / std::max(1, n[1]); }
	Pose3 fit(int i, Pose3 s) const
	{
		Lens L(C, mid); int n[2] = {}; for (auto &q : p) n[q.in]++; struct Row { double a, b, c, d, w; }; std::vector<Row> R;
		for (double r : {8., 6., 5., 4., 3., 3.}) {
			R.clear(); const double c = cos(s.th), sn = sin(s.th); for (auto &q : p) { V2 v = put(L, s, q, c, sn), m{c * q.nx - sn * q.ny, sn * q.nx + c * q.ny}; double d; if (edge(F[i], v, m, q.in, r, d)) { v = v - V2{s.x, s.y}; R.push_back({m.x, m.y, v.x * m.y - v.y * m.x, d, 1. / std::max(1, n[q.in])}); } }
			if (R.size() < 30) return s; cv::Vec3d z(0, 0, 0); const double sg = std::max(.7, r / 3); for (int k = 0; k < 5; k++) { cv::Matx33d H = cv::Matx33d::diag({1e-6, 1e-6, 1e-2}); cv::Vec3d g(0, 0, 0); for (auto &q : R) { double e = q.a * z[0] + q.b * z[1] + q.c * z[2] - q.d, w = 1 + e * e / (sg * sg); w = q.w / (w * w); cv::Vec3d J(q.a, q.b, q.c); H += w * (J * J.t()); g += w * q.d * J; } if (!cv::solve(H, g, z, cv::DECOMP_CHOLESKY)) return s; }
			s.x += z[0]; s.y += z[1]; s.th += z[2];
		}
		return s;
	}
	void search(double span, double step) { qual.assign(N, 0); for (int i = 0; i < N; i++) { Pose3 b = P[i]; double bq = -1; for (double a = -span; a <= span + .1; a += step) for (auto &o : {V2{0, 0}, V2{6, 0}, V2{-6, 0}, V2{0, 6}, V2{0, -6}}) { Pose3 s = fit(i, {P[i].x + o.x, P[i].y + o.y, P[i].th + a * D2R}); double q = quality(i, s); if (q > bq) bq = q, b = s; } P[i] = b; qual[i] = bq; } }
	// Camera, poses, heights and small shifts of the points at once; the points are eliminated first, each only touches two unknowns.
	void solve(double r, double loss)
	{
		struct Ob { int i, j; V2 t; double w; }; std::vector<Ob> O; std::vector<double> E; { Lens L(C, mid); for (int i = 0; i < N; i++) { const double c = cos(P[i].th), s = sin(P[i].th); for (int j = 0; j < (int)p.size(); j++) { auto &q = p[j]; V2 v = put(L, P[i], q, c, s), n{c * q.nx - s * q.ny, s * q.nx + c * q.ny}; double d; if (edge(F[i], v, n, q.in, r, d)) { O.push_back({i, j, v + n * d, 1 / (1 + d * d / (loss * loss))}); E.push_back(std::abs(d)); } } } }
		if (O.size() < 200) return; seen.assign(p.size(), 0); for (auto &o : O) seen[o.j]++; std::nth_element(E.begin(), E.begin() + E.size() / 2, E.end()); med = E[E.size() / 2];
		const int K = 3 + 3 * N, M = (int)p.size(); const Pose3 hold = P[ref]; auto res = [&](const Ob &o, const Lens &L, const Pose3 &s, const Pt &q) { const double c = cos(s.th), sn = sin(s.th); V2 v = put(L, s, q, c, sn) - o.t; return v.x * (c * q.nx - sn * q.ny) + v.y * (sn * q.nx + c * q.ny); };
		auto cost = [&](const Cam &c, const std::vector<Pose3> &s, const std::vector<Pt> &q) { Lens L(c, mid); double e = 0; for (auto &o : O) { double x = res(o, L, s[o.i], q[o.j]); e += o.w * x * x; } e += std::pow((c.f - 1200) / 200, 2) + std::pow(c.a / .15, 2) + std::pow(c.b / .15, 2); for (auto &x : q) e += std::pow((x.z - x.z0) / 12, 2) + std::pow(x.u / 3, 2); return e; };
		double lam = 1e-3, now = cost(C, P, p);
		for (int it = 0; it < 8; it++) {
			cv::Mat H = cv::Mat::zeros(K, K, CV_64F), g = cv::Mat::zeros(K, 1, CV_64F); struct B { double a = 0, b = 0, d = 0, g0 = 0, g1 = 0; }; std::vector<B> V(M); std::vector<double> W((size_t)M * K * 2, 0.); const Lens L0(C, mid), L1({C.f + 1, C.a, C.b}, mid), L2({C.f, C.a + 1e-4, C.b}, mid), L3({C.f, C.a, C.b + 1e-4}, mid);
			for (auto &o : O) { const Pose3 &s = P[o.i]; const Pt &q = p[o.j]; const double e = res(o, L0, s, q); Pose3 a = s, b = s, c = s; a.x += .01; b.y += .01; c.th += 1e-5; Pt u = q, z = q; u.u += .01; z.z += .01;
				const double J[6] = {res(o, L1, s, q) - e, (res(o, L2, s, q) - e) * 1e4, (res(o, L3, s, q) - e) * 1e4, (res(o, L0, a, q) - e) * 100, (res(o, L0, b, q) - e) * 100, (res(o, L0, c, q) - e) * 1e5}, U = (res(o, L0, s, u) - e) * 100, Z = (res(o, L0, s, z) - e) * 100; const int I[6] = {0, 1, 2, 3 + 3 * o.i, 4 + 3 * o.i, 5 + 3 * o.i}; double *w0 = &W[(size_t)o.j * K * 2], *w1 = w0 + K;
				for (int x = 0; x < 6; x++) { for (int y = 0; y < 6; y++) H.at<double>(I[x], I[y]) += o.w * J[x] * J[y]; g.at<double>(I[x]) -= o.w * J[x] * e; w0[I[x]] += o.w * J[x] * U; w1[I[x]] += o.w * J[x] * Z; } B &v = V[o.j]; v.a += o.w * U * U; v.b += o.w * U * Z; v.d += o.w * Z * Z; v.g0 -= o.w * U * e; v.g1 -= o.w * Z * e; }
			auto pr = [&](int k, double x, double sd) { H.at<double>(k, k) += 1 / (sd * sd); g.at<double>(k) -= x / (sd * sd); }; pr(0, C.f - 1200, 200); pr(1, C.a, .15); pr(2, C.b, .15); const int k0 = 3 + 3 * ref; pr(k0, P[ref].x - hold.x, 1e-3); pr(k0 + 1, P[ref].y - hold.y, 1e-3); pr(k0 + 2, P[ref].th - hold.th, 1e-6);
			for (int j = 0; j < M; j++) { V[j].a += 1 / 9.; V[j].g0 -= p[j].u / 9; V[j].d += 1 / 144.; V[j].g1 -= (p[j].z - p[j].z0) / 144; }
			bool good = false; for (int t = 0; t < 6 && !good; t++) {
				cv::Mat S = H.clone(), b = g.clone(), x; for (int k = 0; k < K; k++) S.at<double>(k, k) *= 1 + lam; struct I2 { double a, b, d; }; std::vector<I2> inv(M);
				for (int j = 0; j < M; j++) { const B &v = V[j]; const double a = v.a * (1 + lam), d = v.d * (1 + lam), D = a * d - v.b * v.b; I2 &q = inv[j] = {d / D, -v.b / D, a / D}; const double *w0 = &W[(size_t)j * K * 2], *w1 = w0 + K; for (int y = 0; y < K; y++) { if (w0[y] == 0 && w1[y] == 0) continue; const double e0 = w0[y] * q.a + w1[y] * q.b, e1 = w0[y] * q.b + w1[y] * q.d; double *R = S.ptr<double>(y); for (int k = 0; k < K; k++) R[k] -= e0 * w0[k] + e1 * w1[k]; b.at<double>(y) -= e0 * v.g0 + e1 * v.g1; } }
				if (!cv::solve(S, b, x, cv::DECOMP_CHOLESKY)) { lam *= 10; continue; } Cam c = C; c.f += x.at<double>(0); c.a += x.at<double>(1); c.b += x.at<double>(2); auto s = P; for (int i = 0; i < N; i++) { s[i].x += x.at<double>(3 + 3 * i); s[i].y += x.at<double>(4 + 3 * i); s[i].th += x.at<double>(5 + 3 * i); }
				auto q = p; for (int j = 0; j < M; j++) { double a = V[j].g0, d = V[j].g1; const double *w0 = &W[(size_t)j * K * 2], *w1 = w0 + K; for (int k = 0; k < K; k++) { a -= w0[k] * x.at<double>(k); d -= w1[k] * x.at<double>(k); } q[j].u += inv[j].a * a + inv[j].b * d; q[j].z += inv[j].b * a + inv[j].d * d; }
				double e = c.f > 200 ? cost(c, s, q) : 1e30; if (e < now) { good = true; C = c; P = s; p = q; const double gain = now - e; now = e; lam = std::max(1e-7, lam * .3); if (gain < 1e-5 * now) it = 99; } else lam *= 8;
			}
			if (!good) break;
		}
	}
	// Lines of all photos laid into the model; what several photos agree on stays.
	void gather()
	{
		auto old = p; for (auto &q : old) { q.x += q.nx * q.u; q.y += q.ny * q.u; } Lens L(C, mid); struct A { Pt q; int i; }; std::vector<A> X;
		for (int i = 0; i < N; i++) for (Pt q : lines(i)) {
			const Pose3 &s = P[i]; const V2 v = turn(s.th, {q.x, q.y}) + V2{s.x, s.y}; q.z = q.in ? 50 : 25; for (int k = 0; k < 3; k++) { V2 g = v; for (int j = 0; j < 12; j++) g = g - (L.see(g.x, g.y, q.z) - v); g = turn(-s.th, g - V2{s.x, s.y}); q.x = g.x; q.y = g.y; double a = 1e-9 * q.z, b = 1e-9; for (auto &o : old) if (o.in == q.in) { double w = std::exp(-((o.x - g.x) * (o.x - g.x) + (o.y - g.y) * (o.y - g.y)) / 128); a += w * o.z; b += w; } q.z = a / b; } X.push_back({q, i}); }
		std::vector<int> o(X.size()); std::iota(o.begin(), o.end(), 0); std::mt19937 rn(1); std::shuffle(o.begin(), o.end(), rn); std::vector<std::pair<int, Pt>> in, rim; const int need = std::max(3, (int)std::ceil(.35 * N));
		for (int k : o) { const Pt &q = X[k].q; auto near_ = [&](const Pt &a, double r, double c) { return a.in == q.in && (a.x - q.x) * (a.x - q.x) + (a.y - q.y) * (a.y - q.y) < r * r && a.nx * q.nx + a.ny * q.ny > c; }; bool dup = false; for (auto &a : q.in ? in : rim) if (near_(a.second, 3.2, .8)) { dup = true; break; } if (dup) continue; uint32_t who = 0; for (auto &a : X) if (near_(a.q, 3, .85)) who |= 1u << a.i; int v = 0; for (uint32_t w = who; w; w &= w - 1) v++; if (v >= need) (q.in ? in : rim).push_back({v, q}); }
		std::stable_sort(in.begin(), in.end(), [](auto &a, auto &b) { return a.first > b.first; }); if (in.size() > 300) in.resize(300); p.clear(); for (auto *l : {&in, &rim}) for (auto &a : *l) { p.push_back(a.second); auto &q = p.back(); q.u = 0; q.z0 = q.in ? 50 : 25; }
	}
	double mean() const { return qual.empty() ? 0 : std::accumulate(qual.begin(), qual.end(), 0.) / qual.size(); }
	bool run(int seed)
	{
		ref = seed; P = P0; C = Cam(); p = lines(ref); if (p.size() < 60) return false; search(12, 3); for (auto &a : {V2{6, 2}, V2{5, 1.5}, V2{4, 1}}) solve(a.x, a.y);
		for (int k = 0; k < 3; k++) { gather(); if (p.size() < 80) return false; search(k ? 6 : 8, 2); for (auto &a : {V2{5, 1.2}, V2{4, 1}, V2{3, .8}, V2{3, .6}}) solve(a.x, a.y); }
		std::vector<Pt> k; for (size_t j = 0; j < p.size(); j++) if (2 * seen[j] >= N) k.push_back(p[j]); p = k; if (p.size() < 80) return false; search(3, 1); solve(3, .6); solve(3, .6); for (int i = 0; i < N; i++) qual[i] = quality(i, P[i]); return true;
	}
	// Several starts: a wrong photo or two shows as a worse fit. false = the photos do not give one solid mouse, go on without.
	static bool build(const Profile &pr, Solid &out, bool say = false)
	{
		const int N = (int)pr.ex.size(); if (N < 5) return false; Fuse base; base.init(pr); std::vector<int> o(N); std::iota(o.begin(), o.end(), 0); auto far_ = [&](int i) { return len(V2{base.P0[i].x, base.P0[i].y} - base.mid) + 300 * std::abs(base.P0[i].th); }; std::sort(o.begin(), o.end(), [&](int a, int b) { return far_(a) < far_(b); });
		const int T = std::min(4, N); std::vector<Fuse> R(T, base); std::vector<char> ok(T); for (int t = 0; t < T; t += 2) { std::vector<std::thread> w; for (int k = t; k < std::min(T, t + 2); k++) w.emplace_back([&, k] { ok[k] = R[k].run(o[k]); }); for (auto &x : w) x.join(); }
		int b = -1; for (int k = 0; k < T; k++) { if (say) fprintf(stderr, "solid from %d: %s fit %.3f median %.3f px, camera %.0f %.1f %.1f, %zu points\n", o[k], ok[k] ? "ok" : "failed", R[k].mean(), R[k].med, R[k].C.f, R[k].C.a / D2R, R[k].C.b / D2R, R[k].p.size()); if (ok[k] && (b < 0 || R[k].mean() > R[b].mean())) b = k; }
		if (b < 0 || R[b].mean() < .6 || R[b].med > .4 || R[b].C.f < 350 || R[b].C.f > 4000) return false; Fuse &A = R[b]; std::vector<double> da; for (int i = 0; i < N; i++) da.push_back(A.P[i].th - A.P0[i].th); auto md = [](std::vector<double> v) { std::nth_element(v.begin(), v.begin() + v.size() / 2, v.end()); return v[v.size() / 2]; }; const double turn0 = md(da);
		for (auto &q : A.p) { q.x += q.nx * q.u; q.y += q.ny * q.u; } Solid S; S.f = 2 * A.C.f; S.tx = A.C.a; S.ty = A.C.b; S.cx = 2 * A.mid.x; S.cy = 2 * A.mid.y; S.init(); std::vector<double> ax, ay;
		// height of the shell as a smooth surface
		auto surface = [&](V2 c0, double (&h)[6]) { cv::Mat H = cv::Mat::eye(6, 6, CV_64F) * 1e-3, g = cv::Mat::zeros(6, 1, CV_64F), x; for (auto &q : A.p) { double a = (q.x * 2 - c0.x) * .01, b2 = (q.y * 2 - c0.y) * .01, v[6] = {1, a, b2, a * a, a * b2, b2 * b2}; for (int i = 0; i < 6; i++) { for (int j = 0; j < 6; j++) H.at<double>(i, j) += v[i] * v[j]; g.at<double>(i) += v[i] * q.z * 2; } } cv::solve(H, g, x, cv::DECOMP_CHOLESKY); for (int i = 0; i < 6; i++) h[i] = x.at<double>(i); };
		double h[6]; surface({0, 0}, h); const double za = std::clamp(h[0], 20., 220.); V2 c0; for (int k = 0; k < 3; k++) { ax.clear(); ay.clear(); for (int i = 0; i < N; i++) { V2 g = S.below({2 * A.P0[i].x, 2 * A.P0[i].y}, za), v = Fuse::turn(-A.P[i].th, g - V2{2 * A.P[i].x, 2 * A.P[i].y}); ax.push_back(v.x); ay.push_back(v.y); } c0 = {md(ax), md(ay)}; }   // where the photos have their anchor, in the axes of the model
		surface(c0, h); S.za = std::clamp(h[0], 20., 220.); h[0] = 0; for (auto &q : A.p) { V2 v = Fuse::turn(turn0, V2{q.x * 2, q.y * 2} - c0), n = Fuse::turn(turn0, {q.nx, q.ny}); S.p.push_back({(float)v.x, (float)v.y, (float)n.x, (float)n.y, (float)(2 * q.z), q.in ? 1u : 0u}); }
		A.p.clear(); for (auto &q : S.p) A.p.push_back({q.x * .5, q.y * .5, q.nx, q.ny, q.z * .5, 0, 0, q.in != 0}); surface({0, 0}, h); S.za = std::clamp(h[0], 20., 220.); h[0] = 0; std::copy(h, h + 6, S.h);
		for (int i = 0; i < N; i++) { V2 g = V2{2 * A.P[i].x, 2 * A.P[i].y} + Fuse::turn(A.P[i].th, c0); S.at.push_back({(float)g.x, (float)g.y, (float)((A.P[i].th - turn0) / D2R), (float)A.qual[i]}); if (say) fprintf(stderr, "  photo %d fit %.2f angle %.1f (registered %.1f)\n", i, A.qual[i], S.at.back().th, A.P0[i].th / D2R); }
		S.err = (float)A.med; S.key = Solid::sum(pr); out = S; return true;
	}
};
}
