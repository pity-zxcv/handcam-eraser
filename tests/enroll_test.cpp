// SPDX-License-Identifier: GPL-3.0-or-later
// Registration from BGRA frames on stdin: enroll_test W H FPS OUT.hcp [q0..q7] < frames
#define NOMINMAX
#include <windows.h>
#include <fcntl.h>
#include <io.h>
#include "../src/enroll.h"
#include <opencv2/imgcodecs.hpp>
using namespace hc;
int main(int c, char **v)
{
	_setmode(0, _O_BINARY); int w = atoi(v[1]), h = atoi(v[2]); double fps = atof(v[3]); static Head H; Enroller E; E.debug = true; cv::setNumThreads(1); if (c > 12) { H.quad_on = 1; for (int i = 0; i < 8; i++) H.quad[i] = (float)atof(v[5 + i]); } E.start(true, H); Frame f; f.w = w; f.h = h; f.fmt = 7; uint64_t n = 0; double worst = 0;
	for (;; n++) { f.P[0] = cv::Mat(h, w, CV_8UC4); size_t k = 0, z = (size_t)w * h * 4; while (k < z) { size_t r = fread(f.P[0].data + k, 1, z - k, stdin); if (!r) break; k += r; } if (k < z) break; f.t = n / fps; auto a = std::chrono::steady_clock::now(); E.frame(f, H); worst = std::max(worst, std::chrono::duration<double>(std::chrono::steady_clock::now() - a).count()); }
	std::string base = v[4]; E.hook = [&](const char *k, const cv::Mat &m) { cv::imwrite(base + "." + k + ".png", m); }; std::string cache = base + ".shots";
	if (n) { FILE *o = fopen(cache.c_str(), "wb"); int z = (int)E.shots.size(); fwrite(&z, 4, 1, o); auto put = [&](const cv::Mat &m) { int q[3] = {m.rows, m.cols, m.type()}; fwrite(q, 4, 3, o); fwrite(m.data, m.elemSize(), m.total(), o); }; put(E.plate); for (auto &s : E.shots) { put(s.img); put(s.mask); fwrite(&s.c, 8, 2, o); fwrite(&s.area, 8, 1, o); } fclose(o); }
	else if (FILE *o = fopen(cache.c_str(), "rb")) { int z; fread(&z, 4, 1, o); auto get = [&](cv::Mat &m) { int q[3]; fread(q, 4, 3, o); m.create(q[0], q[1], q[2]); fread(m.data, m.elemSize(), m.total(), o); }; get(E.plate); E.shots.resize(z); for (auto &s : E.shots) { get(s.img); get(s.mask); fread(&s.c, 8, 2, o); fread(&s.area, 8, 1, o); } fclose(o); }
	printf("%llu frames, slowest %.0f ms, %d shots, %s\n", n, worst * 1e3, (int)E.shots.size(), H.status); std::string er; auto a = std::chrono::steady_clock::now(); bool ok = E.finish(v[4], H, er); printf("%s in %.1f s %s\n", ok ? "OK" : "FAILED", std::chrono::duration<double>(std::chrono::steady_clock::now() - a).count(), er.c_str()); return !ok;
}
