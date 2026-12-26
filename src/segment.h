// SPDX-License-Identifier: GPL-3.0-or-later
// Finds the mouse in a photo with MobileSAM (a neural network, run on the CPU by ONNX Runtime). Used during setup only:
// the runtime and the models are loaded when setup begins and released when it ends. Nothing leaves the computer.
// The hint is the difference to the empty pad, which holds the mouse and its shadow. The network is asked about many places
// inside it; the answer that looks most like a mouse from above, a rounded box about 1.85 times as long as wide, wins.
#pragma once
#include "track.h"
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#undef small
#include <filesystem>
#define ORT_API_MANUAL_INIT
#include <onnxruntime_c_api.h>
namespace hc {
using cv::Mat;
struct Cut { Mat logit; cv::Matx23d M; double like = 0, ratio = 0, score = 0, hw = 0, hl = 0, ang = 0; V2 c; bool ok = false, hand = false;        // hand: drawn by the user; logit 256 x 256, > 0: mouse; M: source px -> logit px; half sizes and centre in source px; ang: long axis, 0 = up, -90..90
	Mat mask(cv::Size z) const { Mat o; cv::Matx23d m = M; cv::warpAffine(logit, o, m, z, cv::INTER_CUBIC | cv::WARP_INVERSE_MAP, cv::BORDER_CONSTANT, -9); return o > 0; } };
class Segmenter {
	const OrtApi *A = nullptr; OrtEnv *env = nullptr; OrtSession *enc = nullptr, *dec = nullptr; OrtMemoryInfo *mi = nullptr; HMODULE dll = nullptr;
	static constexpr int G = 256; static constexpr double POW = 2.6;
	void chk(OrtStatus *s) const { if (s) { std::string e = A->GetErrorMessage(s); A->ReleaseStatus(s); throw std::runtime_error(e); } }
	struct Val { const OrtApi *A; OrtValue *v = nullptr; Val(const OrtApi *a) : A(a) {} Val(const Val &) = delete; ~Val() { if (v) A->ReleaseValue(v); } };
	struct Ans { Mat g; float s; };
	void wrap(Val &v, float *p, std::initializer_list<int64_t> d) const { size_t n = 1; for (auto x : d) n *= (size_t)x; chk(A->CreateTensorWithDataAsOrtValue(mi, p, n * 4, d.begin(), d.size(), ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT, &v.v)); }
	std::vector<Ans> ask(const OrtValue *emb, const std::vector<cv::Point2f> &p, std::vector<float> l) const
	{
		static std::vector<float> none(G * G, 0.f); float has = 0; Val a(A), b(A), c(A), d(A), o0(A), o1(A); wrap(a, (float *)p.data(), {1, (int64_t)p.size(), 2}); wrap(b, l.data(), {1, (int64_t)p.size()}); wrap(c, none.data(), {1, 1, G, G}); wrap(d, &has, {1});
		const char *in[] = {"emb", "pt", "lb", "mask", "has"}, *on[] = {"masks", "iou"}; const OrtValue *iv[] = {emb, a.v, b.v, c.v, d.v}; OrtValue *ov[2] = {}; chk(A->Run(dec, nullptr, in, iv, 5, on, 2, ov)); o0.v = ov[0]; o1.v = ov[1];
		float *m, *s; chk(A->GetTensorMutableData(ov[0], (void **)&m)); chk(A->GetTensorMutableData(ov[1], (void **)&s)); std::vector<Ans> r; for (int i = 1; i < 4; i++) r.push_back({Mat(G, G, CV_32F, m + i * G * G).clone(), s[i]}); return r;
	}
public:
	struct Look { double like = 0, r = 0, area = 0, cx = 0, cy = 0, hw = 0, hl = 0, ang = 0; };
	static Look look(const Mat &m)       // overlap with a rounded box of its own size and direction; 0 when cut off by the edge
	{
		Look k; Mat lb, st, ce; int n = cv::connectedComponentsWithStats(m, lb, st, ce), b = 0; for (int i = 1; i < n; i++) if (!b || st.at<int>(i, cv::CC_STAT_AREA) > st.at<int>(b, cv::CC_STAT_AREA)) b = i; k.area = cv::countNonZero(m); if (!b || st.at<int>(b, cv::CC_STAT_AREA) < 60) return k;
		auto mo = cv::moments(lb == b, true); double a = mo.m00, p = mo.mu20 / a, q = mo.mu11 / a, r = mo.mu02 / a, d = std::hypot((p - r) / 2, q), w1 = (p + r) / 2 + d, w0 = std::max((p + r) / 2 - d, 1e-3), an = .5 * std::atan2(2 * q, p - r); k.cx = mo.m10 / a; k.cy = mo.m01 / a; k.r = std::sqrt(w1 / w0); double hl = std::sqrt(w1) * 1.9, hw = std::sqrt(w0) * 1.9, c = std::cos(an), s = std::sin(an);
		std::vector<float> e(m.total()); for (int y = 0; y < m.rows; y++) for (int x = 0; x < m.cols; x++) { double u = (x - k.cx) * c + (y - k.cy) * s, v = -(x - k.cx) * s + (y - k.cy) * c; e[y * m.cols + x] = (float)(std::pow(std::abs(u / hl), POW) + std::pow(std::abs(v / hw), POW)); }
		auto f = e; size_t at = std::min((size_t)a, f.size() - 1); std::nth_element(f.begin(), f.begin() + at, f.end()); float lim = f[at]; int I = 0, U = 0; for (size_t i = 0; i < e.size(); i++) { bool x = e[i] <= lim, y = m.data[i] != 0; I += x && y; U += x || y; } double z = std::pow(lim, 1 / POW); k.hl = hl * z; k.hw = hw * z; k.ang = std::remainder(an / D2R + 90, 180);
		int x0 = st.at<int>(b, 0), y0 = st.at<int>(b, 1), w = st.at<int>(b, 2), h = st.at<int>(b, 3); k.like = x0 <= 1 || y0 <= 1 || x0 + w >= m.cols - 1 || y0 + h >= m.rows - 1 ? 0 : (double)I / std::max(U, 1); return k;
	}
	// An outline drawn by hand (source px) in the form the network gives it
	static Cut drawn(const std::vector<cv::Point2f> &p)
	{
		Cut R; if (p.size() < 8) return R; cv::Rect2f b = cv::boundingRect(p); const double side = std::max(b.width, b.height) * 1.6, q = G / side, ox = b.x + b.width / 2. - side / 2, oy = b.y + b.height / 2. - side / 2; const int F = 4; R.M = cv::Matx23d(q, 0, -ox * q - .5, 0, q, -oy * q - .5);
		std::vector<cv::Point> z; for (auto &k : p) z.push_back({cvRound(((k.x - ox) * q * F - .5) * 16), cvRound(((k.y - oy) * q * F - .5) * 16)}); Mat m = Mat::zeros(G * F, G * F, CV_8U), a, d; cv::fillPoly(m, std::vector<std::vector<cv::Point>>{z}, 255, cv::LINE_8, 4); cv::distanceTransform(m, a, cv::DIST_L2, 5); cv::distanceTransform(255 - m, d, cv::DIST_L2, 5); a -= d; cv::resize(a, a, {G, G}, 0, 0, cv::INTER_AREA); a *= 1.5 / F; R.logit = cv::min(cv::max(a, -9), 9);
		Look l = look(R.logit > 0); if (l.area < 200) return R; R.like = std::max(l.like, .95); R.ratio = l.r; R.score = 1; R.hw = l.hw / q; R.hl = l.hl / q; R.ang = l.ang; R.c = {(l.cx + .5) / q + ox, (l.cy + .5) / q + oy}; R.ok = R.hand = true; return R;
	}
	bool loaded() const { return dec != nullptr; }
	bool load(const std::filesystem::path &dir, std::string &err)
	{
		if (loaded()) return true; try {
			for (auto *n : {L"onnxruntime.dll", L"enc.onnx", L"dec.onnx"}) if (!std::filesystem::exists(dir / n)) throw std::runtime_error("missing file: " + (dir / n).u8string());
			dll = LoadLibraryExW((dir / L"onnxruntime.dll").c_str(), nullptr, LOAD_WITH_ALTERED_SEARCH_PATH); if (!dll) throw std::runtime_error("onnxruntime.dll: error " + std::to_string(GetLastError())); auto get = (const OrtApiBase *(ORT_API_CALL *)())GetProcAddress(dll, "OrtGetApiBase"); A = get ? get()->GetApi(ORT_API_VERSION) : nullptr; if (!A) throw std::runtime_error("onnxruntime.dll: wrong version");
			chk(A->CreateEnv(ORT_LOGGING_LEVEL_ERROR, "handcam", &env)); chk(A->DisableTelemetryEvents(env)); OrtSessionOptions *o; chk(A->CreateSessionOptions(&o)); int cores = (int)std::thread::hardware_concurrency(); chk(A->SetIntraOpNumThreads(o, std::clamp(cores / 3, 1, 4))); chk(A->SetInterOpNumThreads(o, 1)); chk(A->AddSessionConfigEntry(o, "session.intra_op.allow_spinning", "0"));
			chk(A->CreateSession(env, (dir / L"enc.onnx").c_str(), o, &enc)); chk(A->CreateSession(env, (dir / L"dec.onnx").c_str(), o, &dec)); A->ReleaseSessionOptions(o); chk(A->CreateCpuMemoryInfo(OrtArenaAllocator, OrtMemTypeDefault, &mi)); return true;
		} catch (const std::exception &e) { err = e.what(); close(); return false; }
	}
	void close() { if (A) { if (mi) A->ReleaseMemoryInfo(mi); if (dec) A->ReleaseSession(dec); if (enc) A->ReleaseSession(enc); if (env) A->ReleaseEnv(env); } mi = nullptr; dec = enc = nullptr; env = nullptr; A = nullptr; if (dll) FreeLibrary(dll); dll = nullptr; }
	~Segmenter() { close(); }

	// diff: small picture (240 wide) of what changed against the empty pad, only the thing that was put down
	Cut find(const Mat &im, const Mat &diff) const
	{
		Cut R; std::vector<cv::Point> nz, hu; cv::findNonZero(diff, nz); if (nz.size() < 20 || !loaded()) return R; cv::convexHull(nz, hu); Mat b = Mat::zeros(diff.size(), CV_8U); cv::fillConvexPoly(b, hu, 255); cv::Rect bb = cv::boundingRect(hu); const double k = (double)diff.cols / im.cols, side = std::max(bb.width, bb.height) / k * 1.6, q = 1024 / side, ox = (bb.x + bb.width / 2.) / k - side / 2, oy = (bb.y + bb.height / 2.) / k - side / 2;
		cv::Matx23d M(q, 0, -ox * q, 0, q, -oy * q); Mat cr; cv::warpAffine(im, cr, M, {1024, 1024}, q < 1 ? cv::INTER_AREA : cv::INTER_CUBIC, cv::BORDER_REPLICATE); std::vector<float> x(3 << 20); for (int i = 0; i < 1 << 20; i++) { const uchar *p = cr.data + i * 3; x[i] = p[2]; x[i + (1 << 20)] = p[1]; x[i + (2 << 20)] = p[0]; }
		Val in(A), emb(A); wrap(in, x.data(), {1, 3, 1024, 1024}); const char *a = "image", *o = "emb"; chk(A->Run(enc, nullptr, &a, (const OrtValue *const *)&in.v, 1, &o, 1, &emb.v));
		auto to = [&](double px, double py) { return cv::Point2f((float)((px / k - ox) * q), (float)((py / k - oy) * q)); }; const cv::Point2f p0 = to(bb.x, bb.y), p1 = to(bb.x + bb.width, bb.y + bb.height); const float L = (float)(std::max(bb.width, bb.height) / k * q);
		Mat in5, e5; cv::copyMakeBorder(b, e5, 1, 1, 1, 1, cv::BORDER_CONSTANT, 0); cv::erode(e5, in5, Mat::ones(5, 5, CV_8U)); in5 = in5(cv::Rect(1, 1, b.cols, b.rows)).clone(); std::vector<cv::Point> pi, pb; cv::findNonZero(b, pb); cv::findNonZero(in5, pi); if (pi.size() < 30) pi = pb;
		std::vector<cv::Point2f> P, S; cv::Point2f mid(0, 0); for (auto &p : pi) S.push_back(to(p.x + .5, p.y + .5)); for (auto &p : pb) mid += to(p.x + .5, p.y + .5) / (float)pb.size(); auto d2 = [](cv::Point2f a, cv::Point2f c) { a -= c; return a.dot(a); };
		{ size_t j = 0; for (size_t i = 1; i < S.size(); i++) if (d2(S[i], mid) < d2(S[j], mid)) j = i; P.push_back(S[j]); std::vector<float> dist_(S.size(), 1e30f); while (P.size() < 9) { j = 0; for (size_t i = 0; i < S.size(); i++) { dist_[i] = std::min(dist_[i], d2(S[i], P.back())); if (dist_[i] > dist_[j]) j = i; } P.push_back(S[j]); } }
		Mat pr; cv::warpAffine(b, pr, cv::Matx23d(q / k / 4, 0, -ox * q / 4, 0, q / k / 4, -oy * q / 4), {G, G}); pr = pr > 127; const double ar = cv::countNonZero(pr); struct Cand { double v; Look l; Ans a; }; std::vector<Cand> C;
		auto take = [&](std::vector<Ans> r) { for (auto &z : r) { Mat m = z.g > 0; double A0 = cv::countNonZero(m); if (A0 < .2 * ar || A0 > 1.15 * ar) continue; Look l = look(m); if (l.r < 1.3 || l.r > 2.6) continue; double out = cv::countNonZero(m & ~pr) / A0; C.push_back({z.s * .5 + 2 * l.like - std::max(0., out - .05) - .3 * std::max(0., std::abs(l.r - 1.85) - .25) + .1 * std::min(1., A0 / ar / .5), l, z}); } };
		take(ask(emb.v, {p0, p1}, {2, 3})); for (int i = 0; i < 4; i++) take(ask(emb.v, {p0, p1, P[i]}, {2, 3, 1})); for (auto &p : P) take(ask(emb.v, {p, {0, 0}}, {1, -1})); for (size_t i = 0; i < P.size(); i++) for (size_t j = 0; j < i; j++) { float d = std::sqrt(d2(P[i], P[j])); if (d > .15f * L && d < .45f * L) take(ask(emb.v, {P[i], P[j]}, {1, 1})); }
		if (C.empty()) return R; std::sort(C.begin(), C.end(), [](const Cand &a, const Cand &c) { return a.v > c.v; }); if (C.size() > 8) C.resize(8); auto iou = [](const Mat &a, const Mat &c) { return cv::countNonZero(a & c) / std::max(1., (double)cv::countNonZero(a | c)); };
		int w = 0; double top = -1; for (size_t i = 0; i < C.size(); i++) { double s = 0; for (auto &c : C) s += iou(C[i].a.g > 0, c.a.g > 0) / C.size(); if (C[i].v + .3 * s > top) { top = C[i].v + .3 * s; w = (int)i; } } Cand W = C[w];
		cv::Rect r = cv::boundingRect(W.a.g > 0); for (auto &z : ask(emb.v, {{r.x * 4.f, r.y * 4.f}, {r.br().x * 4.f, r.br().y * 4.f}, {(float)W.l.cx * 4, (float)W.l.cy * 4}}, {2, 3, 1})) if (iou(z.g > 0, W.a.g > 0) > .85) { Look l = look(z.g > 0); if (l.like + .5 * z.s > W.l.like + .5 * W.a.s) W = {0, l, z}; }
		R.logit = W.a.g; R.M = cv::Matx23d(q / 4, 0, -ox * q / 4 - .375, 0, q / 4, -oy * q / 4 - .375); double u = 4 / q; R.like = W.l.like; R.ratio = W.l.r; R.score = W.a.s; R.hw = W.l.hw * u; R.hl = W.l.hl * u; R.ang = W.l.ang; R.c = {(W.l.cx + .375) * u + ox, (W.l.cy + .375) * u + oy}; R.ok = true; return R;
	}
};
}
