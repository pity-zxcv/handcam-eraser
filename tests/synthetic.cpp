// SPDX-License-Identifier: GPL-3.0-or-later
// Registration on generated pictures: a patterned pad, a drawn mouse with a shadow, ten placements.
#include "../src/enroll.h"
#include <cstring>
using namespace hc;
static Mat shape(cv::Size z, V2 c, double th, double grow = 0)
{
	std::vector<cv::Point> p; for (int i = 0; i < 360; i++) { double t = i * D2R, k = std::pow(std::pow(std::abs(cos(t)) / (62 + grow), 2.6) + std::pow(std::abs(sin(t)) / (122 + grow), 2.6), -1 / 2.6); V2 q = c + rot(th, {cos(t) * k, sin(t) * k}); p.push_back({cvRound(q.x * 16), cvRound(q.y * 16)}); }
	Mat m = Mat::zeros(z, CV_8U); cv::fillPoly(m, std::vector<std::vector<cv::Point>>{p}, 255, cv::LINE_AA, 4); return m;
}
int main(int argc, char **argv)
{
	const char *kind = argc > 1 ? argv[1] : "white"; bool black = !strcmp(kind, "black"); double turn = !strcmp(kind, "rotated") ? 90 : 0; cv::Size z(1280, 720); cv::RNG g(7); cv::setNumThreads(1);
	Mat noise(z, CV_32FC3), a, b, pad; g.fill(noise, cv::RNG::NORMAL, 0, 1); cv::GaussianBlur(noise, a, {}, 25); cv::GaussianBlur(noise, b, {}, 3); pad = a * 1500 + b * 110 + cv::Scalar(130, 120, 110); auto camera = [&](const Mat &m) { Mat n(z, CV_32FC3), o; g.fill(n, cv::RNG::NORMAL, 0, 1.2); o = m + n; o.convertTo(o, CV_8U); return o; };
	Builder B; B.debug = true; B.plate = camera(pad); std::vector<V2> at; std::vector<double> an;
	for (int i = 0; i < 10; i++) {
		V2 c{230. + 205 * (i % 5) + g.uniform(-15, 15), 200. + 310 * (i / 5) + g.uniform(-15, 15)}; double th = turn + g.uniform(-28, 28); Mat m = shape(z, c, th), s, f, im = pad.clone(), k3, line = Mat::zeros(z, CV_8U); cv::GaussianBlur(shape(z, c + V2{16, 12}, th, 4), s, {}, 7); s.convertTo(f, CV_32F, -.55 / 255, 1); cv::merge(std::vector<Mat>{f, f, f}, k3); im = im.mul(k3);
		auto P = [&](double x, double y) { V2 q = c + rot(th, {x, y}); return cv::Point(cvRound(q.x * 16), cvRound(q.y * 16)); }; double body = black ? 34 : 205, gap = black ? 12 : 90; Mat top(z, CV_32FC3); for (int y = 0; y < z.height; y++) for (int x = 0; x < z.width; x++) { V2 q = rot(-th, V2{x - c.x, y - c.y}); float v = (float)(body * (1 - .0012 * std::abs(q.x) - .0006 * q.y)); top.at<cv::Vec3f>(y, x) = {v * 1.02f, v, v * .98f}; }
		cv::line(line, P(0, -120), P(0, -30), 255, 2, cv::LINE_AA, 4); cv::line(line, P(-58, -30), P(58, -30), 255, 2, cv::LINE_AA, 4); std::vector<cv::Point> w{P(-9, -95), P(9, -95), P(9, -62), P(-9, -62)}; cv::polylines(line, std::vector<std::vector<cv::Point>>{w}, true, 255, 2, cv::LINE_AA, 4); line.convertTo(f, CV_32F, 1 / 255.); cv::merge(std::vector<Mat>{f, f, f}, k3); top = top.mul(cv::Scalar::all(1) - k3) + k3 * gap;
		m.convertTo(f, CV_32F, 1 / 255.); cv::merge(std::vector<Mat>{f, f, f}, k3); im = im.mul(cv::Scalar::all(1) - k3) + top.mul(k3); Shot t; t.img = camera(im); t.c = c + V2{8, 6}; t.area = CV_PI * 70 * 130; cv::resize(shape(z, c + V2{8, 6}, th, 35), t.mask, {240, 135}, 0, 0, cv::INTER_AREA); t.mask = t.mask > 0; B.shots.push_back(t); at.push_back(c); an.push_back(th);
	}
	Profile p; if (!B.build(p)) { printf("FAILED: %s\n", B.err.c_str()); return 1; }
	double worst = 1; cv::Matx23d M(p.M); int n = 0; for (auto &e : p.ex) {
		cv::Matx23d I; cv::invertAffineTransform(M, I); V2 w = V2{e.ax, e.ay} + rot(e.th, {0, 120}), r{I(0, 0) * w.x + I(0, 1) * w.y + I(0, 2), I(1, 0) * w.x + I(1, 1) * w.y + I(1, 2)}; int k = 0; for (int i = 1; i < 10; i++) if (len(at[i] - r) < len(at[k] - r)) k = i;
		cv::Matx23d Q = M; Q(0, 2) -= e.ax - e.cx; Q(1, 2) -= e.ay - e.cy; Mat t, c(e.img.h, e.img.w, CV_8UC4, e.img.d.data()), al; cv::warpAffine(shape(z, at[k], an[k]), t, Q, c.size()); cv::extractChannel(c, al, 3); t = t > 127; al = al > 127; double iou = (double)cv::countNonZero(t & al) / cv::countNonZero(t | al); printf("photo at %.0f,%.0f: IoU %.3f\n", at[k].x, at[k].y, iou); worst = std::min(worst, iou); n++;
	}
	printf("%s: %d photos, worst IoU %.3f\n", kind, n, worst); return n >= 7 && worst > .93 ? 0 : 1;
}
