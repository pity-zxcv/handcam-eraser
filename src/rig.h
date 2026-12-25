// SPDX-License-Identifier: GPL-3.0-or-later
// Lays the hand of a VRM model on the mouse: the grip is solved once, then the hand follows the mouse rigidly and the arm follows the hand.
// World: metres, x right and z down in the picture, y up towards the camera, origin on the pad in the middle of the picture.
#pragma once
#include "vrm.h"
namespace hc {
struct Grip { double size = 1, side = 0, back = 0, up = 0, tilt = 0, yaw = 0, elbow = .026; int kind = 0; };
struct Rig {
	struct Bend { double a[5] = {}; }; struct Tr { M3 r; V3 p; }; struct Sw { V3 cur, prev; bool have = false; };
	const Model *m = nullptr; Grip g; double k = 1, mw = .034, ml = .0625, mh = .040, half = .2; Bend bend[F_COUNT]; double tip_len[F_COUNT] = {}, press[2] = {}, err[F_COUNT] = {}; std::vector<Tr> tr; std::vector<int> swing_of; std::vector<Sw> sw; std::vector<float> bones; V3 wrist0; M3 hand0;
	// height of the mouse above the pad, a generic shape
	double top(double x, double z) const { double a = std::min(1., std::abs(x) / mw), o = .19 * ml, b = z + o, h = b < 0 ? .72 * std::pow(-b / (ml - o), 2.6) : std::pow(b / (ml + o), 2.2); return mh * std::sqrt(std::max(0., 1 - std::pow(a, 3.2))) * std::sqrt(std::max(0., 1 - h)); }
	void setup(const Model &model, const Grip &grip, double half_w, double half_l, double half_picture)
	{
		m = &model; g = grip; mw = half_w; ml = half_l; half = half_picture; tr.assign(m->nodes.size(), {}); swing_of.assign(m->nodes.size(), -1); sw.assign(m->swings.size(), {}); for (size_t i = 0; i < m->swings.size(); i++) swing_of[m->swings[i].node] = (int)i; bones.assign(m->skin.size() * 12, 0);
		auto P = [&](int n) { return m->nodes[n].rest.t; }; int tipmost = m->finger[F_MIDDLE][2]; double l = tipmost >= 0 ? len(P(tipmost) - P(m->hand)) * 1.18 : len(P(m->hand) - P(m->lower)) * .75; k = .184 * g.size / std::max(l, 1e-4);
		for (int f = 0; f < F_COUNT; f++) { auto &q = m->finger[f]; if (q[0] < 0) continue; double b = len(P(q[2]) - P(q[1])); tip_len[f] = b * .85; if (!m->nodes[q[2]].kids.empty()) { double c = len(P(m->nodes[q[2]].kids[0]) - P(q[2])); tip_len[f] = std::clamp(c, b * .7, b * 1.6); } }
		place(); solve();
	}
	static M3 basis(V3 dir, V3 up) { V3 x = unit(dir) * -1, z = unit(cross(x, up)); return {x, cross(z, x), z}; }   // T-pose: fingers along -X, back of the hand up
	static M3 euler(double x, double y, double z) { return about({1, 0, 0}, x) * about({0, 1, 0}, y) * about({0, 0, 1}, z); }
	M3 joint(int f, int j, const Bend &b) const { return f == F_THUMB ? j == 0 ? euler(b.a[0], b.a[1], b.a[2]) : euler(0, b.a[2 + j], 0) : j == 0 ? euler(0, b.a[0], b.a[1]) : euler(0, 0, b.a[1 + j]); }
	// Where the joints of a hand lie on a mouse, measured from a real grip: knuckle, middle joint, end joint, fingertip. x in half widths, z in half lengths of the mouse, height in mm.
	static const double (*pattern(int kind))[4][3]
	{
		static const double T[3][F_COUNT][4][3] = {
			{{{-.56, .80, 50}, {-.44, -.05, 55}, {-.47, -.41, 47}, {-.50, -.58, 0}}, {{.20, .90, 53}, {.46, -.13, 57}, {.48, -.48, 48}, {.44, -.62, 0}}, {{.82, .94, 47}, {1.16, .06, 43}, {1.10, -.24, 30}, {.96, -.38, 17}}, {{1.26, .99, 38}, {1.44, .30, 32}, {1.33, .12, 20}, {1.04, .02, 10}}, {{-.95, 1.20, 27}, {-1.42, .68, 27}, {-1.36, .24, 23}, {-.90, -.10, 18}}},
			{{{-.56, .74, 58}, {-.44, .06, 66}, {-.47, -.28, 52}, {-.50, -.44, 0}}, {{.20, .82, 61}, {.46, .00, 68}, {.48, -.34, 54}, {.44, -.48, 0}}, {{.82, .86, 54}, {1.18, .12, 48}, {1.10, -.14, 31}, {.96, -.26, 17}}, {{1.26, .92, 44}, {1.46, .34, 35}, {1.33, .20, 20}, {1.04, .12, 10}}, {{-.95, 1.14, 30}, {-1.44, .66, 30}, {-1.36, .24, 24}, {-.90, -.08, 18}}},
			{{{-.56, 1.12, 52}, {-.46, .28, 60}, {-.47, -.14, 50}, {-.50, -.36, 0}}, {{.20, 1.22, 55}, {.46, .22, 62}, {.48, -.20, 52}, {.44, -.40, 0}}, {{.82, 1.24, 49}, {1.18, .38, 44}, {1.10, .06, 30}, {.96, -.10, 17}}, {{1.26, 1.28, 40}, {1.46, .58, 32}, {1.33, .40, 20}, {1.04, .28, 10}}, {{-.95, 1.50, 27}, {-1.44, .96, 27}, {-1.36, .50, 23}, {-.90, .14, 18}}}};
		return T[std::clamp(kind, 0, 2)];
	}
	V3 want(int f, int j) const { auto &q = pattern(g.kind)[f][j]; double pad = .0052 * g.size, x = q[0] * mw, z = q[1] * ml, y = q[2] * .001; if (j == 3) { if (f < F_RING) y = top(x, z) + pad; else x += x < 0 ? -pad : pad; } return {x, y, z}; }
	// The hand itself: its knuckles go where the measured ones are; a hand with shorter fingers sits further forward.
	void place()
	{
		static const double tilt[3] = {-30, -36, -26}; const double d = .017453292519943295; double t = (tilt[std::clamp(g.kind, 0, 2)] + g.tilt) * d; auto P = [&](int n) { return m->nodes[n].rest.t; }; V3 goal{}, have{}; double n = 0, lack = 0;
		M3 y = about({0, 1, 0}, -(g.yaw + 18) * d); hand0 = basis(y * V3{0, -sin(t), -cos(t)}, y * (about({0, 0, -1}, 9 * d) * V3{0, cos(t), -sin(t)}));
		for (int f = 0; f < F_THUMB; f++) { auto &q = m->finger[f]; if (q[0] < 0) continue; V3 a = want(f, 0), b = want(f, 3), c = want(f, 1), e = want(f, 2); goal = goal + a; have = have + (P(q[0]) - P(m->hand)) * k; lack += len(c - a) + len(e - c) + len(b - e) - (len(P(q[1]) - P(q[0])) + len(P(q[2]) - P(q[1])) + tip_len[f]) * k; n++; }
		if (!n) { wrist0 = {.01, .03, ml + .06}; } else { goal = goal * (1 / n); goal.x -= .004; goal.z -= std::clamp(lack / n, -.02, .05); wrist0 = goal - hand0 * (have * (1 / n)); } wrist0 = wrist0 + V3{g.side, g.up, g.back};
	}
	void chain(int f, const Bend &b, V3 wrist, const M3 &hand, V3 out[4]) const
	{
		auto &q = m->finger[f]; auto P = [&](int n) { return m->nodes[n].rest.t; }; M3 r = hand; V3 p = wrist, last = P(m->hand); for (int j = 0; j < 3; j++) { p = p + r * ((P(q[j]) - last) * k); out[j] = p; last = P(q[j]); r = r * joint(f, j, b); } out[3] = p + r * (unit(P(q[2]) - P(q[1])) * (tip_len[f] * k));
	}
	// The thumb starts at a different place on every model: it leaves its own root outwards and bends back until its tip rests on the side of the mouse.
	void thumb(V3 w[4]) const
	{
		auto &q = m->finger[F_THUMB]; auto P = [&](int n) { return m->nodes[n].rest.t; }; const double l[3] = {len(P(q[1]) - P(q[0])) * k, len(P(q[2]) - P(q[1])) * k, tip_len[F_THUMB] * k}; const V3 root = wrist0 + hand0 * ((P(q[0]) - P(m->hand)) * k), tip = w[3]; double low = 1e9;
		const V3 bow[2] = {w[1], w[2]};
		for (double a = 0; a <= 1.15; a += .03) for (double b = -.5; b <= .3; b += .05) for (double e = -.95; e <= -.15; e += .05) {
			if (e > b) continue; const double t[3] = {a, b, e}; V3 c[4] = {root}; for (int j = 0; j < 3; j++) { double y = root.y + (tip.y - root.y) * (j + 1) / 3, dy = std::clamp(y - c[j].y, -.8 * l[j], .8 * l[j]), h = std::sqrt(l[j] * l[j] - dy * dy); c[j + 1] = c[j] + V3{-std::sin(t[j]) * h, dy, -std::cos(t[j]) * h}; }
			// tip on the mouse and as far forward as measured, joints clear of the mouse, an even bow rather than a hook
			const double v = 1.5 * std::abs(c[3].x - tip.x) + std::max(0., c[3].z - tip.z) + .6 * std::max(0., tip.z - c[3].z) + .5 * (std::abs(c[1].x - bow[0].x) + std::abs(c[2].x - bow[1].x)) + .008 * ((b + .1) * (b + .1) + (e + .45) * (e + .45));
			if (v < low) { low = v; for (int j = 0; j < 4; j++) w[j] = c[j]; }
		}
	}
	void solve()
	{
		const double pad = .0052 * g.size; static const double LF[4][2] = {{-.35, .35}, {-.55, 1.3}, {.12, 1.7}, {.05, .9}}, LT[5][2] = {{-1.1, 1.1}, {-1.1, 1.1}, {-1.1, 1.1}, {-.8, .15}, {-.9, .1}};
		for (int f = 0; f < F_COUNT; f++) {
			if (m->finger[f][0] < 0) continue; V3 w[4] = {want(f, 0), want(f, 1), want(f, 2), want(f, 3)}; if (f == F_THUMB) thumb(w); const double hold = f == F_THUMB ? .6 : f >= F_RING ? .5 : .22; const int n = f == F_THUMB ? 5 : 4; const double (*L)[2] = f == F_THUMB ? LT : LF; Bend b; if (f != F_THUMB) b.a[1] = .2, b.a[2] = .5, b.a[3] = .3; double dist = 0;
			auto cost = [&](const Bend &q) { V3 o[4]; chain(f, q, wrist0, hand0, o); double c = dist = len(o[3] - w[3]) * 1000; c += hold * len(o[1] - w[1]) * 1000 + hold * len(o[2] - w[2]) * 1000; if (f != F_THUMB) c += 2.5 * std::abs(q.a[3] - .55 * q.a[2]) + .8 * std::abs(q.a[0]); else for (double v : q.a) c += 1.2 * v * v; for (int j = 1; j < 3; j++) if (std::abs(o[j].x) < mw && std::abs(o[j].z) < ml) c += std::max(0., top(o[j].x, o[j].z) + pad - o[j].y) * 1500; for (int j = 1; j < 4; j++) c += std::max(0., pad - o[j].y) * 1500; return c; };
			Bend best; double low = 1e9; for (double s0 : {.5, .2}) { Bend q0 = b; double c = cost(q0); for (double s = s0; s > .002; s *= .65) for (int it = 0; it < 14; it++) for (int i = 0; i < n; i++) for (int d = -1; d <= 1; d += 2) { Bend q = q0; q.a[i] = std::clamp(q.a[i] + d * s, L[i][0], L[i][1]); double e = cost(q); if (e < c) c = e, q0 = q; } if (c < low) low = c, best = q0; } cost(best); bend[f] = best; err[f] = dist;
		}
	}
	// x, z: middle of the mouse; th: its angle in the picture, degrees clockwise
	// The back of the hand has weight: when the mouse is thrown sideways the wrist trails a little and swings back, turning about the fingers that hold the mouse.
	struct Sway {
		static constexpr double W = 24, PULL = .05, MOST = .003, EVEN = .04; bool have = false; double x = 0, z = 0, vx = 0, vz = 0, r = 0, v = 0;   // spring 1/s, share of the weight, limit in metres, evening out of the speed in s
		double step(double nx, double nz, double side_x, double side_z, double dt)
		{
			if (!have || dt > .1 || std::hypot(nx - x, nz - z) > .12) { have = true; x = nx; z = nz; vx = vz = r = v = 0; return 0; }
			if (dt < 1e-4) return MOST * std::tanh(r / MOST);
			const double k = 1 - std::exp(-dt / EVEN); double ux = vx + ((nx - x) / dt - vx) * k, uz = vz + ((nz - z) / dt - vz) * k, push = -PULL * ((ux - vx) * side_x + (uz - vz) * side_z); x = nx; z = nz; vx = ux; vz = uz; v += push;
			for (double left = dt; left > 1e-6;) { double h = std::min(left, .002); left -= h; v += (-W * W * r - 2 * W * v) * h; r += v * h; } return MOST * std::tanh(r / MOST);
		}
	} sway;
	void pose(double x, double z, double th, double dt)
	{
		const double d = .017453292519943295; M3 turn = about({0, 1, 0}, -th * d), hand = turn * hand0; V3 wrist = turn * wrist0 + V3{x, 0, z}; { V3 side = turn * V3{1, 0, 0}, pin = V3{x, wrist.y, z} + turn * V3{0, 0, -.012}; double r = sway.step(x, z, side.x, side.z, dt), l = std::max(.04, len(wrist - pin)); M3 q = about({0, 1, 0}, r / l); wrist = pin + q * (wrist - pin); hand = q * hand; } V3 up = hand.y; auto P = [&](int n) { return m->nodes[n].rest.t; };
		double a1 = len(P(m->lower) - P(m->upper)) * k, a2 = len(P(m->hand) - P(m->lower)) * k; // measured on a real desk: the elbow rests on one spot below the picture and the forearm swings around it
		V3 rest{g.elbow, .035, std::max(half + .155, wrist.z + .12)}, e = wrist + unit(rest - wrist) * a2, s = e + unit(V3{.35, .45, 1}) * a1;
		std::map<int, M3> set; set[m->upper] = basis(e - s, {0, 1, 0}); set[m->lower] = basis(wrist - e, up); set[m->hand] = hand;
		for (int n_ : m->order) {
			Tr &t = tr[n_]; int pa = m->nodes[n_].parent; if (n_ == m->upper) t.p = s; else { const Tr &q = tr[pa]; t.p = q.p + q.r * ((P(n_) - P(pa)) * k); t.r = q.r; } if (auto i = set.find(n_); i != set.end()) t.r = i->second;
			for (int f = 0; f < F_COUNT; f++) for (int j = 0; j < 3; j++) if (m->finger[f][j] == n_) { Bend b = bend[f]; if (f < 2) { b.a[1] += .07 * press[f]; b.a[2] += .05 * press[f]; } t.r = tr[pa].r * joint(f, j, b); }
			if (int q = swing_of[n_]; q >= 0) {
				const Swing &w = m->swings[q]; Sw &v = sw[q]; V3 ax = t.r * (P(w.next) - P(w.node)); double L = len(ax) * k; ax = unit(ax); if (!v.have || dt > .1 || len(v.cur - t.p) > .3) { v.cur = v.prev = t.p + ax * L; v.have = true; }
				for (double left = dt; left > 1e-5;) { double h = std::min(left, 1 / 60.); left -= h; V3 nx = v.cur + (v.cur - v.prev) * ((1 - w.drag) * h * 60) + ax * (w.stiff * h) + w.gdir * (w.grav * h); v.prev = v.cur; v.cur = t.p + unit(nx - t.p) * L;
					for (int c : w.hits) { const Ball &q = m->balls[c]; const Tr &o = tr[q.node]; V3 a = o.p + o.r * ((q.a - P(q.node)) * k), s2 = o.p + o.r * ((q.b - P(q.node)) * k) - a; double u = dot(s2, s2); V3 near_ = a + s2 * (u > 1e-12 ? std::clamp(dot(v.cur - a, s2) / u, 0., 1.) : 0.), out = v.cur - near_; double l = len(out), R = (q.r + w.r) * k; if (l < R && l > 1e-7) v.cur = t.p + unit(near_ + out * (R / l) - t.p) * L; } }
				t.r = between(ax, v.cur - t.p) * t.r;
			}
		}
		for (size_t i = 0; i < m->skin.size(); i++) { const Tr &t = tr[m->skin_node[i]]; const M4 &q = m->skin[i]; V3 r = P(m->skin_node[i]); M4 o{{t.r * q.r.x * k, t.r * q.r.y * k, t.r * q.r.z * k}, t.p + t.r * ((q.t - r) * k)}; float *b = &bones[i * 12]; const double v[12] = {o.r.x.x, o.r.y.x, o.r.z.x, o.t.x, o.r.x.y, o.r.y.y, o.r.z.y, o.t.y, o.r.x.z, o.r.y.z, o.r.z.z, o.t.z}; for (int c = 0; c < 12; c++) b[c] = (float)v[c]; }
	}
};
}
