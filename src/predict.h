// SPDX-License-Identifier: GPL-3.0-or-later
// Pose for the moment being displayed: newest camera estimate carried forward with Raw Input,
// while late camera corrections are eased in instead of jumping.
#pragma once
#include "shared.h"
#include <algorithm>
#include <cstring>
namespace hc {
constexpr double D2R = 0.017453292519943295;
struct V2 { double x = 0, y = 0; };
inline V2 operator+(V2 a, V2 b) { return {a.x + b.x, a.y + b.y}; }
inline V2 operator-(V2 a, V2 b) { return {a.x - b.x, a.y - b.y}; }
inline V2 operator*(V2 a, double k) { return {a.x * k, a.y * k}; }
inline double len(V2 a) { return std::hypot(a.x, a.y); }
inline V2 rot(double deg, V2 v) { double c = cos(deg * D2R), s = sin(deg * D2R); return {c * v.x - s * v.y, s * v.x + c * v.y}; }
struct Pose { double x = 0, y = 0, th = 0; };

// Cumulative counts at time t. Never interpolates across long silent gaps (mouse at rest or lifted).
// Windows delivers Raw Input to background programs about every 8 ms, so the newest packet is extended briefly.
struct RawView {
	const Head *h; uint64_t n;
	explicit RawView(const Head *p) : h(p), n(p->raw_n.load(std::memory_order_acquire)) {}
	const RawEv &e(uint64_t i) const { return h->raw[i % NRAW]; }
	V2 at(double t, bool extend = true) const
	{
		if (!n) return {};
		uint64_t lo = n > NRAW - 64 ? n - (NRAW - 64) : 0, hi = n;
		if (e(lo).t > t) return {e(lo).x, e(lo).y};
		while (hi - lo > 1) { uint64_t m = (lo + hi) / 2; (e(m).t <= t ? lo : hi) = m; }
		RawEv a = e(lo); V2 v{a.x, a.y};
		if (lo + 1 < n) {
			RawEv b = e(lo + 1); double g = b.t - a.t;
			if (g > 0 && g <= .020) v = v + V2{b.x - a.x, b.y - a.y} * ((t - a.t) / g);
		} else if (extend && lo > 0 && t - a.t <= .010) {
			RawEv b = e(lo - 1); double g = a.t - b.t;
			if (g >= .003 && g <= .015) v = v + V2{a.x - b.x, a.y - b.y} * (.75 * std::min(.008, t - a.t) / g);
		}
		return v;
	}
};

struct Display {
	// easing of late corrections, in px and 60 Hz frames: small ones gently, large ones (after a lift) quickly
	static inline double turn = 1, acc = 9, acc_far = 1, away = 12, vmax = 42, vfar = 1, gain = .60, smooth = .35;
	bool have = false; double prev = 0; Pose p; V2 base; double vel[3] = {};
	static V2 px(const Estimate &e, V2 c) { return {e.A[0] * c.x + e.A[1] * c.y, e.A[2] * c.x + e.A[3] * c.y}; }
	static Pose anchor(const Estimate &e, const Pose &q) { V2 a = rot(q.th, {e.w[0], e.w[1]}); return {q.x + a.x, q.y + a.y, q.th}; }
	// Sensor position and angle at any time covered by the counts, without easing.
	static Pose at(const Estimate &e, const RawView &raw, double target)
	{
		const State &L = e.s[e.n - 1]; Pose q;
		if (target >= L.t) {
			double t = L.t; V2 c{L.cx, L.cy}; q = {L.x, L.y, L.th};
			while (target - t > 1e-9) {
				double end = std::min(t + 1 / 60., target); V2 k = raw.at(end), u = px(e, k - c);
				double da = turn * (e.b[0] * u.x + e.b[1] * u.y); V2 v = rot(q.th + .5 * da, u); q.x += v.x; q.y += v.y; q.th += da; t = end; c = k;
			}
			// Carried through the air the counts stop. If the camera saw it move the same way twice, carry on like that.
			if (e.n >= 3) {
				V2 r[2]; for (int m = 0; m < 2; m++) { const State &b = e.s[e.n - 1 - m], &a = e.s[e.n - 2 - m]; V2 u = rot((a.th + b.th) / 2, px(e, {b.cx - a.cx, b.cy - a.cy})); r[m] = V2{b.x - a.x - u.x, b.y - a.y - u.y} * (1 / (60 * std::max(b.t - a.t, .001))); }
				double l0 = len(r[0]), l1 = len(r[1]); if (std::min(l0, l1) > 8 && r[0].x * r[1].x + r[0].y * r[1].y > .6 * l0 * l1) { double g = .8 * std::min(1., 1.3 * l1 / l0) * std::min((target - L.t) * 60, 2.5); q.x += r[0].x * g; q.y += r[0].y * g; }
			}
		} else {
			uint32_t i = e.n - 1; while (i > 0 && e.s[i - 1].t > target) i--;
			const State &b = e.s[i], &a = e.s[i ? i - 1 : 0]; double f = b.t > a.t ? std::max(0., (target - a.t) / (b.t - a.t)) : 1;
			q = {a.x + (b.x - a.x) * f, a.y + (b.y - a.y) * f, a.th + (b.th - a.th) * f};
		}
		return q;
	}
	// Returns false when there is nothing trustworthy to draw. out = anchor point and angle.
	bool step(const Estimate &e, const RawView &raw, double now, double target, Pose &out)
	{
		if (!e.n || now - e.last_good > .75 || target < e.s[0].t) { have = false; return false; }
		const State &L = e.s[e.n - 1]; Pose q = at(e, raw, target); V2 ct = raw.at(target);
		if (have && (target - prev > .05 || target < prev)) have = false;
		if (have && target > prev) {
			double dt = (target - prev) * 60; V2 u = px(e, ct - base); double da = e.b[0] * u.x + e.b[1] * u.y; V2 v = rot(p.th + .5 * da, u);
			Pose ex{p.x + v.x, p.y + v.y, p.th + da};
			if (L.t > target) {
				V2 back = px(e, V2{L.cx, L.cy} - ct), r = V2{L.x, L.y} - rot((L.th + q.th) * .5, back) - V2{q.x, q.y};
				if (len(r) > 18) { double k = std::min(1., 35 * (L.t - target)); q.x += r.x * k; q.y += r.y * k; }
			}
			double d[3] = {q.x - ex.x, q.y - ex.y, q.th - ex.th}, w[3] = {1, 1, 3.7};
			auto nrm = [&](const double *z) { return std::sqrt(z[0] * z[0] + z[1] * z[1] + w[2] * w[2] * z[2] * z[2]); };
			double l = nrm(d), big = std::max(0., l - away), lim = acc + acc_far * big, top = vmax + vfar * big, stop = std::sqrt(2 * lim * l + lim * lim * .25) - lim * .5, k = std::min(gain, std::min(stop, top) / (l + 1e-9)), g = 1 - std::pow(smooth, dt), dv[3];
			if (nrm(vel) > stop) g = 1;
			for (int i = 0; i < 3; i++) dv[i] = (d[i] * k - vel[i]) * g;
			double m = std::min(1., lim * dt / (nrm(dv) + 1e-9));
			for (int i = 0; i < 3; i++) vel[i] += dv[i] * m;
			q = {ex.x + dt * vel[0], ex.y + dt * vel[1], ex.th + dt * vel[2]};
		} else if (have) q = p;
		if (!have) vel[0] = vel[1] = vel[2] = 0;
		have = true; p = q; prev = target; base = ct; out = anchor(e, q); return true;
	}
};
// A drawn hand must never hop: the counts of the mouse give every step, and what the camera says about the place is joined in as an even line
// through the measurements before and after the shown moment.
struct Glide {
	static constexpr int PAST = 5, NEXT = 4; static inline double EASE = .3, WIDE = 2.2, FREE = .15, AIR0 = 6, AIR1 = 30, OFF = 12; bool have = false; double prev = 0, lift = 0; V2 p;
	// 1 where the mouse is carried through the air around time t, 0 where it stands on the pad
	static double flying(const Estimate &e, double t) { double a = 0; for (uint32_t i = 1; i < e.n; i++) if (e.s[i].t > t - .02 && e.s[i - 1].t < t + .02) a = std::max(a, e.s[i].air / std::max(.5, (e.s[i].t - e.s[i - 1].t) * 60)); return std::clamp((a - AIR0) / (AIR1 - AIR0), 0., 1.); }
	static double unsure(const Estimate &e, double t) { uint32_t i = e.n - 1; while (i > 0 && e.s[i - 1].t >= t) i--; return e.s[i].off; }
	Pose at(const Estimate &e, const RawView &raw, double t)
	{
		constexpr int N = PAST + NEXT + 1; Pose q[N]; V2 c[N], m[N], y[N]; double w0[N], w[N], th = 0, tw = 0; const int last = PAST + std::clamp((int)std::floor((e.s[e.n - 1].t - t) * 60 + .3), 0, NEXT);
		for (int i = 0; i <= last; i++) { double x = i - PAST, o = unsure(e, t + x / 60) / OFF, k = 1 / (1 + o * o); q[i] = Display::at(e, raw, t + x / 60); c[i] = raw.at(t + x / 60); w0[i] = w[i] = std::exp(-.5 * x * x / (WIDE * WIDE)) * std::sqrt(k); double a = std::exp(-.5 * x * x / (2.5 * 2.5)) * k; th += a * q[i].th; tw += a; }
		for (int i = 1; i <= last; i++) m[i] = m[i - 1] + rot((q[i].th + q[i - 1].th) / 2, Display::px(e, c[i] - c[i - 1]));
		for (int i = 0; i <= last; i++) y[i] = V2{q[i].x, q[i].y} - (m[i] - m[PAST]); V2 o = y[PAST];
		for (int it = 0; it < 4; it++) {
			double s0 = 0, s1 = 0, s2 = .09, r[N], z[N]; V2 a, b; for (int i = 0; i <= last; i++) { double x = i - PAST, k = w[i] * w[i]; s0 += k; s1 += k * x; s2 += k * x * x; a = a + y[i] * k; b = b + y[i] * (k * x); }
			double d = s0 * s2 - s1 * s1; if (!(d > 1e-9)) break; o = (a * s2 - b * s1) * (1 / d); V2 v = (b * s0 - a * s1) * (1 / d);
			for (int i = 0; i <= last; i++) z[i] = r[i] = len(y[i] - o - v * (i - PAST)); std::nth_element(z, z + (last + 1) / 2, z + last + 1); double sc = std::max(12., 1.5 * z[(last + 1) / 2]); for (int i = 0; i <= last; i++) w[i] = w0[i] / (1 + r[i] * r[i] / (sc * sc));
		}
		// In the air the counts say nothing: take the place from the camera alone, evened out over the neighbouring pictures.
		const double g = flying(e, t); if (g > 0) { V2 a; double k = 0; for (int i = PAST - 2; i <= std::min(last, PAST + 2); i++) { double x = i - PAST, b = std::exp(-.5 * x * x); a = a + V2{q[i].x, q[i].y} * b; k += b; } if (last >= PAST + 2) o = o + (a * (1 / k) - o) * g; else o = o + (V2{q[PAST].x, q[PAST].y} - o) * g; }
		const double ease = EASE + (FREE - EASE) * g, step = have ? std::max(0., t - prev) * 60 : 0; lift += (g - lift) * (1 - std::pow(.75, step));
		if (have && t > prev && t - prev < .05) { V2 u = p + rot((q[PAST].th + q[PAST - 1].th) / 2, Display::px(e, raw.at(t) - raw.at(prev))); o = u + (o - u) * (1 - std::pow(ease, step)); } else if (have && t == prev) o = p;
		have = true; prev = t; p = o; return {o.x, o.y, th / tw};
	}
};
}
