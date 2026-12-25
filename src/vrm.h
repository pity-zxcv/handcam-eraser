// SPDX-License-Identifier: GPL-3.0-or-later
// Reads the right arm of a VRM 0.x / 1.0 model: meshes, toon materials, bones and swinging parts. No OBS code in here.
// Files come from anywhere, so every index and offset is checked; errors are thrown as std::runtime_error.
#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>
namespace hc {
struct V3 { double x = 0, y = 0, z = 0; };
inline V3 operator+(V3 a, V3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline V3 operator-(V3 a, V3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline V3 operator*(V3 a, double k) { return {a.x * k, a.y * k, a.z * k}; }
inline double dot(V3 a, V3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline V3 cross(V3 a, V3 b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
inline double len(V3 a) { return std::sqrt(dot(a, a)); }
inline V3 unit(V3 a) { double l = len(a); return l > 1e-12 ? a * (1 / l) : V3{0, 1, 0}; }
struct M3 { V3 x{1, 0, 0}, y{0, 1, 0}, z{0, 0, 1}; };   // columns
inline V3 operator*(const M3 &m, V3 v) { return m.x * v.x + m.y * v.y + m.z * v.z; }
inline M3 operator*(const M3 &a, const M3 &b) { return {a * b.x, a * b.y, a * b.z}; }
inline M3 about(V3 u, double a) { double c = cos(a), s = sin(a), t = 1 - c; return {{t * u.x * u.x + c, t * u.x * u.y + s * u.z, t * u.x * u.z - s * u.y}, {t * u.x * u.y - s * u.z, t * u.y * u.y + c, t * u.y * u.z + s * u.x}, {t * u.x * u.z + s * u.y, t * u.y * u.z - s * u.x, t * u.z * u.z + c}}; }
inline M3 between(V3 a, V3 b) { a = unit(a); b = unit(b); V3 n = cross(a, b); double s = len(n), c = dot(a, b); if (s < 1e-9) return c > 0 ? M3{} : about(unit(cross(a, std::abs(a.x) < .8 ? V3{1, 0, 0} : V3{0, 1, 0})), 3.14159265358979); return about(n * (1 / s), std::atan2(s, c)); }
struct M4 { M3 r; V3 t; };   // affine
inline V3 operator*(const M4 &m, V3 v) { return m.r * v + m.t; }
inline M4 operator*(const M4 &a, const M4 &b) { return {a.r * b.r, a * b.t}; }

struct Json {
	enum T { Null, Bool, Num, Str, Arr, Obj } t = Null; double n = 0; std::string s; std::vector<Json> a; std::vector<std::pair<std::string, Json>> o;
	const Json &operator[](const char *k) const { static const Json none; for (auto &x : o) if (x.first == k) return x.second; return none; }
	const Json &operator[](size_t i) const { static const Json none; return i < a.size() ? a[i] : none; }
	const Json &operator[](int i) const { return (*this)[(size_t)(i < 0 ? ~0u : (unsigned)i)]; }
	explicit operator bool() const { return t != Null; }
	double num(double d = 0) const { return t == Num || t == Bool ? n : d; }
	int idx(int d = -1) const { return t == Num && n >= 0 && n < 1e9 ? (int)n : d; }
	static Json parse(const char *p, const char *e) { Json j = value(p, e, 0); return j; }
private:
	static void ws(const char *&p, const char *e) { while (p < e && (*p == ' ' || *p == '\n' || *p == '\r' || *p == '\t')) p++; }
	[[noreturn]] static void bad() { throw std::runtime_error("broken JSON"); }
	static std::string str(const char *&p, const char *e)
	{
		std::string r; for (p++; p < e && *p != '"'; p++) {
			if (*p != '\\') { r += *p; continue; } if (++p >= e) bad();
			switch (*p) { case 'n': r += '\n'; break; case 't': r += '\t'; break; case 'r': case 'b': case 'f': break;
			case 'u': { if (e - p < 5) bad(); unsigned c = (unsigned)strtoul(std::string(p + 1, 4).c_str(), nullptr, 16); p += 4; if (c >= 0xD800 && c < 0xDC00 && e - p > 6 && p[1] == '\\' && p[2] == 'u') { unsigned d = (unsigned)strtoul(std::string(p + 3, 4).c_str(), nullptr, 16); p += 6; c = 0x10000 + ((c - 0xD800) << 10) + ((d - 0xDC00) & 0x3FF); }
				if (c < 0x80) r += (char)c; else if (c < 0x800) { r += (char)(0xC0 | c >> 6); r += (char)(0x80 | (c & 63)); } else if (c < 0x10000) { r += (char)(0xE0 | c >> 12); r += (char)(0x80 | (c >> 6 & 63)); r += (char)(0x80 | (c & 63)); } else { r += (char)(0xF0 | c >> 18); r += (char)(0x80 | (c >> 12 & 63)); r += (char)(0x80 | (c >> 6 & 63)); r += (char)(0x80 | (c & 63)); } break; }
			default: r += *p; }
		}
		if (p >= e) bad(); p++; return r;
	}
	static Json value(const char *&p, const char *e, int depth)
	{
		ws(p, e); if (p >= e || depth > 64) bad(); Json j;
		if (*p == '{') { j.t = Obj; p++; ws(p, e); while (p < e && *p != '}') { if (*p != '"') bad(); std::string k = str(p, e); ws(p, e); if (p >= e || *p++ != ':') bad(); Json v = value(p, e, depth + 1); j.o.emplace_back(std::move(k), std::move(v)); ws(p, e); if (p < e && *p == ',') { p++; ws(p, e); } else if (p >= e || *p != '}') bad(); } if (p >= e) bad(); p++; }
		else if (*p == '[') { j.t = Arr; p++; ws(p, e); while (p < e && *p != ']') { j.a.push_back(value(p, e, depth + 1)); ws(p, e); if (p < e && *p == ',') { p++; ws(p, e); } else if (p >= e || *p != ']') bad(); } if (p >= e) bad(); p++; }
		else if (*p == '"') { j.t = Str; j.s = str(p, e); }
		else if (e - p >= 4 && !strncmp(p, "true", 4)) { j.t = Bool; j.n = 1; p += 4; } else if (e - p >= 5 && !strncmp(p, "false", 5)) { j.t = Bool; p += 5; } else if (e - p >= 4 && !strncmp(p, "null", 4)) p += 4;
		else { const char *q = p; while (q < e && strchr("+-0123456789.eE", *q) && *q) q++; if (q == p || q - p > 60) bad(); j.t = Num; j.n = strtod(std::string(p, q).c_str(), nullptr); p = q; }
		return j;
	}
};

enum Finger { F_INDEX, F_MIDDLE, F_RING, F_LITTLE, F_THUMB, F_COUNT };
struct Vert { float p[3], n[3], uv[2], j[4], w[4]; };
struct Mat { std::array<float, 3> lit{1, 1, 1}, shade{1, 1, 1}, line{0, 0, 0}, rim{0, 0, 0}, cap{0, 0, 0}; float shift = 0, toony = .9f, rim_pow = 5, rim_lift = 0, width = 0, cut = 0; bool both = false, blend = false; int tex = -1, shade_tex = -1, cap_tex = -1; };
struct Prim { std::vector<Vert> v; std::vector<uint32_t> i; int mat = 0; };
struct Swing { int node, next; double stiff, drag, grav; V3 gdir; double r = 0; std::vector<int> hits; };
struct Ball { int node; V3 a, b; double r; };   // what swinging parts must not enter: a sphere or a capsule, in the rest pose
struct Node { int parent = -1; std::vector<int> kids; M4 rest; };   // rest in model space, facing +Z, right arm along -X
struct Model {
	std::vector<Node> nodes; std::vector<int> order; std::vector<M4> skin; std::vector<int> skin_node;   // order: right upper arm first, parents before children
	std::vector<Prim> prims; std::vector<Mat> mats; std::vector<std::vector<uint8_t>> images; std::vector<int> tex_image;
	std::vector<Swing> swings; std::vector<Ball> balls; int upper = -1, lower = -1, hand = -1, finger[F_COUNT][3]; std::string title, author, license;
	void load(const std::string &path)
	{
		*this = {}; for (auto &f : finger) for (int &x : f) x = -1;
		std::ifstream f(std::filesystem::u8path(path), std::ios::binary | std::ios::ate); if (!f) throw std::runtime_error("cannot open the file"); size_t n = (size_t)f.tellg(); if (n < 28 || n > (400u << 20)) throw std::runtime_error("not a VRM file");
		std::vector<uint8_t> d(n); f.seekg(0); f.read((char *)d.data(), n); auto u32 = [&](size_t o) { uint32_t v; if (o + 4 > n) throw std::runtime_error("file is cut off"); memcpy(&v, &d[o], 4); return v; };
		if (memcmp(d.data(), "glTF", 4) || u32(4) != 2) throw std::runtime_error("not a VRM file"); size_t jl = u32(12), at = 20 + jl; if (at + 8 > n) throw std::runtime_error("file is cut off");
		g = Json::parse((char *)&d[20], (char *)&d[20] + jl); size_t bl = u32(at); if (at + 8 + bl > n) throw std::runtime_error("file is cut off"); bin = &d[at + 8]; bin_n = bl;
		for (auto &x : g["extensionsRequired"].a) if (x.s.find("draco") != std::string::npos || x.s.find("meshopt") != std::string::npos || x.s.find("basisu") != std::string::npos) throw std::runtime_error("compressed models are not supported (" + x.s + ")");
		v0 = !g["extensions"]["VRMC_vrm"]; if (v0 && !g["extensions"]["VRM"]) throw std::runtime_error("this is a glTF file without VRM data");
		read_nodes(); read_bones(); read_materials(); read_mesh(); read_swings(); g = {}; bin = nullptr;
	}
private:
	Json g; const uint8_t *bin = nullptr; size_t bin_n = 0; bool v0 = false; std::vector<char> keep;
	int node_ok(int i) const { return i >= 0 && i < (int)nodes.size() ? i : -1; }
	void read_nodes()
	{
		auto &N = g["nodes"].a; nodes.resize(N.size()); std::vector<M4> loc(N.size());
		for (size_t i = 0; i < N.size(); i++) {
			auto &x = N[i]; for (auto &c : x["children"].a) { int k = node_ok(c.idx()); if (k < 0 || k == (int)i || nodes[k].parent >= 0) throw std::runtime_error("broken bone tree"); nodes[k].parent = (int)i; nodes[i].kids.push_back(k); }
			if (auto &m = x["matrix"]; m.a.size() == 16) { auto c = [&](int k) { return V3{m[k].num(), m[k + 1].num(), m[k + 2].num()}; }; loc[i] = {{c(0), c(4), c(8)}, c(12)}; continue; }
			auto &t = x["translation"], &r = x["rotation"], &s = x["scale"]; double q[4] = {0, 0, 0, 1}; if (r.a.size() == 4) for (int k = 0; k < 4; k++) q[k] = r[k].num(); double l = std::sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]); if (l > 1e-9) for (double &v : q) v /= l; double X = q[0], Y = q[1], Z = q[2], W = q[3];
			M3 R{{1 - 2 * (Y * Y + Z * Z), 2 * (X * Y + Z * W), 2 * (X * Z - Y * W)}, {2 * (X * Y - Z * W), 1 - 2 * (X * X + Z * Z), 2 * (Y * Z + X * W)}, {2 * (X * Z + Y * W), 2 * (Y * Z - X * W), 1 - 2 * (X * X + Y * Y)}};
			if (s.a.size() == 3) R = {R.x * s[0].num(1), R.y * s[1].num(1), R.z * s[2].num(1)}; loc[i] = {R, {t[0].num(), t[1].num(), t[2].num()}};
		}
		M4 turn; if (v0) turn.r = {{-1, 0, 0}, {0, 1, 0}, {0, 0, -1}}; std::vector<int> st; size_t seen = 0; for (size_t i = 0; i < nodes.size(); i++) if (nodes[i].parent < 0) { nodes[i].rest = turn * loc[i]; st.push_back((int)i); }
		while (!st.empty()) { int i = st.back(); st.pop_back(); seen++; for (int k : nodes[i].kids) { nodes[k].rest = nodes[i].rest * loc[k]; st.push_back(k); } } if (seen != nodes.size()) throw std::runtime_error("broken bone tree");
	}
	void read_bones()
	{
		std::map<std::string, int> b; auto &h = g["extensions"][v0 ? "VRM" : "VRMC_vrm"]["humanoid"]["humanBones"]; if (v0) for (auto &x : h.a) b[x["bone"].s] = node_ok(x["node"].idx()); else for (auto &x : h.o) b[x.first] = node_ok(x.second["node"].idx());
		auto get = [&](const std::string &n) { auto i = b.find(n); return i == b.end() ? -1 : i->second; }; upper = get("rightUpperArm"); lower = get("rightLowerArm"); hand = get("rightHand"); if (upper < 0 || lower < 0 || hand < 0) throw std::runtime_error("the model has no right arm");
		const char *F[] = {"Index", "Middle", "Ring", "Little", "Thumb"}, *J[] = {"Proximal", "Intermediate", "Distal"}, *T[] = {"Metacarpal", "Proximal", "Distal"}; for (int f = 0; f < F_COUNT; f++) for (int j = 0; j < 3; j++) finger[f][j] = get(std::string("right") + F[f] + (f == F_THUMB && !v0 ? T[j] : J[j]));
		keep.assign(nodes.size(), 0); std::vector<int> st{upper}; while (!st.empty()) { int i = st.back(); st.pop_back(); keep[i] = 1; order.push_back(i); for (int k : nodes[i].kids) st.push_back(k); }
		if (!keep[lower] || !keep[hand]) throw std::runtime_error("the arm bones are not connected"); for (auto &f : finger) { for (int &x : f) if (x >= 0 && !keep[x]) x = -1; if (f[0] < 0 || f[1] < 0 || f[2] < 0) f[0] = f[1] = f[2] = -1; }
		auto &m = g["extensions"][v0 ? "VRM" : "VRMC_vrm"]["meta"]; title = m[v0 ? "title" : "name"].s; author = v0 ? m["author"].s : m["authors"][0].s; license = v0 ? m["licenseName"].s : m["creditNotation"].s;
	}
	struct View { const uint8_t *p = nullptr; size_t n = 0, stride = 0; int type = 0, comp = 0; bool norm = false; };
	View view(int i) const
	{
		auto &a = g["accessors"][(size_t)std::max(0, i)]; if (i < 0 || !a) return {}; if (a["sparse"]) throw std::runtime_error("sparse meshes are not supported"); auto &b = g["bufferViews"][(size_t)std::max(0, a["bufferView"].idx())]; if (!b) throw std::runtime_error("mesh data is missing");
		View v; const std::string &t = a["type"].s; v.comp = t == "SCALAR" ? 1 : t == "VEC2" ? 2 : t == "VEC3" ? 3 : t == "VEC4" ? 4 : t == "MAT4" ? 16 : 0; v.type = a["componentType"].idx(0); size_t e = (v.type == 5120 || v.type == 5121 ? 1 : v.type == 5122 || v.type == 5123 ? 2 : v.type == 5125 || v.type == 5126 ? 4 : 0) * v.comp;
		size_t o = (size_t)b["byteOffset"].num() + (size_t)a["byteOffset"].num(); v.n = (size_t)a["count"].num(); v.stride = (size_t)b["byteStride"].num(); if (!v.stride) v.stride = e; if (!e || v.n > (50u << 20) || v.stride > 4096 || o > bin_n || (v.n && o + (v.n - 1) * v.stride + e > bin_n)) throw std::runtime_error("mesh data is out of range"); v.p = bin + o; v.norm = a["normalized"].num() != 0; return v;
	}
	static double get(const View &v, size_t i, int c)
	{
		const uint8_t *p = v.p + i * v.stride; switch (v.type) { case 5126: { float f; memcpy(&f, p + c * 4, 4); return std::isfinite(f) ? f : 0; } case 5125: { uint32_t u; memcpy(&u, p + c * 4, 4); return u; } case 5123: { uint16_t u; memcpy(&u, p + c * 2, 2); return v.norm ? u / 65535. : u; } case 5121: return v.norm ? p[c] / 255. : p[c]; case 5122: { int16_t u; memcpy(&u, p + c * 2, 2); return v.norm ? u / 32767. : u; } case 5120: return v.norm ? (int8_t)p[c] / 127. : (int8_t)p[c]; } return 0;
	}
	void read_materials()
	{
		auto c3 = [](const Json &j, std::array<float, 3> d, bool gamma = false) { if (j.a.size() >= 3) for (int i = 0; i < 3; i++) { double v = std::clamp(j[i].num(), 0., 20.); d[i] = (float)(gamma ? std::pow(v, 2.2) : v); } return d; };
		for (auto &t : g["textures"].a) { int s = t["source"].idx(); if (s < 0) s = t["extensions"]["EXT_texture_webp"]["source"].idx(); tex_image.push_back(s); } images.resize(g["images"].a.size()); auto tx = [&](const Json &j) { int i = j.idx(); return i >= 0 && i < (int)tex_image.size() && tex_image[i] >= 0 && tex_image[i] < (int)images.size() ? tex_image[i] : -1; };
		for (size_t i = 0; i < g["materials"].a.size(); i++) {
			auto &m = g["materials"][i]; Mat o; auto &p = m["pbrMetallicRoughness"], &t = m["extensions"]["VRMC_materials_mtoon"]; o.lit = o.shade = c3(p["baseColorFactor"], o.lit); o.tex = o.shade_tex = tx(p["baseColorTexture"]["index"]); o.both = m["doubleSided"].num() != 0; o.blend = m["alphaMode"].s == "BLEND"; o.cut = m["alphaMode"].s == "MASK" ? (float)m["alphaCutoff"].num(.5) : o.blend ? .5f : 0;
			if (t) { o.shade = c3(t["shadeColorFactor"], {0, 0, 0}); o.shade_tex = tx(t["shadeMultiplyTexture"]["index"]); o.shift = (float)t["shadingShiftFactor"].num(); o.toony = (float)t["shadingToonyFactor"].num(.9); o.rim = c3(t["parametricRimColorFactor"], o.rim); o.rim_pow = (float)t["parametricRimFresnelPowerFactor"].num(5); o.rim_lift = (float)t["parametricRimLiftFactor"].num(); o.cap_tex = tx(t["matcapTexture"]["index"]); if (o.cap_tex >= 0) o.cap = c3(t["matcapFactor"], {1, 1, 1}); if (t["outlineWidthMode"].s.size() && t["outlineWidthMode"].s != "none") { o.width = (float)t["outlineWidthFactor"].num(); if (t["outlineWidthMode"].s == "screenCoordinates") o.width *= .3f; } o.line = c3(t["outlineColorFactor"], o.line); }
			else if (auto &q = g["extensions"]["VRM"]["materialProperties"][i]; q && q["shader"].s.find("MToon") != std::string::npos) {   // VRM 0.x: colours are stored in display values
				auto &v = q["vectorProperties"], &f = q["floatProperties"], &x = q["textureProperties"]; o.lit = c3(v["_Color"], o.lit, true); o.shade = c3(v["_ShadeColor"], o.lit, true); if (x["_MainTex"]) o.tex = tx(x["_MainTex"]); o.shade_tex = x["_ShadeTexture"] ? tx(x["_ShadeTexture"]) : o.tex; double sh = f["_ShadeShift"].num(), to = f["_ShadeToony"].num(.9), hi = to * sh + (1 - to), lo = sh; o.toony = (float)std::clamp((2 - (hi - lo)) / 2, 0., .999); o.shift = (float)(-(hi + lo) / 2);
				o.rim = c3(v["_RimColor"], o.rim, true); o.rim_pow = (float)f["_RimFresnelPower"].num(5); o.rim_lift = (float)f["_RimLift"].num(); if (f["_OutlineWidthMode"].num() > 0) o.width = (float)(f["_OutlineWidth"].num() * .01); o.line = c3(v["_OutlineColor"], o.line, true); o.cap_tex = tx(x["_SphereAdd"]); if (o.cap_tex >= 0) o.cap = {1, 1, 1}; if (f["_BlendMode"].num() == 1) o.cut = (float)f["_Cutoff"].num(.5); }
			o.toony = std::clamp(o.toony, 0.f, .995f); o.width = std::clamp(o.width, 0.f, .004f); mats.push_back(o);
		}
		if (mats.empty()) mats.push_back({});
	}
	void read_mesh()
	{
		std::map<std::pair<int, int>, int> used; auto joint = [&](int sk, int j) {   // compact list of the joints that move visible vertices
			auto k = std::make_pair(sk, j); if (auto i = used.find(k); i != used.end()) return i->second; auto &s = g["skins"][(size_t)sk]; int n = node_ok(s["joints"][(size_t)j].idx()); if (n < 0) throw std::runtime_error("broken skin"); M4 ib; View v = view(s["inverseBindMatrices"].idx()); if (v.p) { if (v.comp != 16 || (size_t)j >= v.n) throw std::runtime_error("broken skin"); auto c = [&](int q) { return V3{get(v, j, q), get(v, j, q + 1), get(v, j, q + 2)}; }; ib = {{c(0), c(4), c(8)}, c(12)}; }
			if (skin.size() >= 128) return 0; skin.push_back(nodes[n].rest * ib); skin_node.push_back(keep[n] ? n : upper); return used[k] = (int)skin.size() - 1; };
		size_t total = 0; for (auto &nd : g["nodes"].a) {
			int sk = nd["skin"].idx(), me = nd["mesh"].idx(); if (sk < 0 || me < 0) continue; auto &J = g["skins"][(size_t)sk]["joints"].a;
			for (auto &pr : g["meshes"][(size_t)me]["primitives"].a) {
				auto &A = pr["attributes"]; if (pr["mode"].num(4) != 4) continue; View P = view(A["POSITION"].idx()), N = view(A["NORMAL"].idx()), U = view(A["TEXCOORD_0"].idx()), Q = view(A["JOINTS_0"].idx()), W = view(A["WEIGHTS_0"].idx()), I = view(pr["indices"].idx()); if (!P.p || !Q.p || !W.p) continue;
				if (P.comp != 3 || Q.comp != 4 || W.comp != 4 || Q.n < P.n || W.n < P.n || (N.p && (N.comp != 3 || N.n < P.n)) || (U.p && (U.comp != 2 || U.n < P.n)) || (I.p && I.comp != 1)) throw std::runtime_error("broken mesh");
				std::vector<char> in(P.n); for (size_t i = 0; i < P.n; i++) { double s = 0; for (int c = 0; c < 4; c++) { size_t j = (size_t)get(Q, i, c); double w = get(W, i, c); if (w > 0 && j >= J.size()) throw std::runtime_error("broken skin"); int n = w > 0 ? node_ok(J[j].idx()) : -1; if (n >= 0 && keep[n]) s += w; } in[i] = s > .5; }
				Prim o; o.mat = std::clamp(pr["material"].idx(0), 0, (int)mats.size() - 1); std::vector<int> map(P.n, -1); size_t cnt = I.p ? I.n : P.n;
				for (size_t t = 0; t + 2 < cnt; t += 3) {
					size_t q[3]; bool ok = true; for (int c = 0; c < 3; c++) { q[c] = I.p ? (size_t)get(I, t + c, 0) : t + c; if (q[c] >= P.n) throw std::runtime_error("broken mesh"); ok = ok && in[q[c]]; } if (!ok) continue;
					for (size_t i : q) { if (map[i] < 0) { map[i] = (int)o.v.size(); Vert v{}; double sum = 0; for (int c = 0; c < 3; c++) { v.p[c] = (float)get(P, i, c); v.n[c] = N.p ? (float)get(N, i, c) : c == 1; } if (U.p) for (int c = 0; c < 2; c++) v.uv[c] = (float)get(U, i, c); for (int c = 0; c < 4; c++) { double w = get(W, i, c); if (w > 0) { v.j[c] = (float)joint(sk, (int)get(Q, i, c)); v.w[c] = (float)w; sum += w; } } for (float &w : v.w) w = (float)(w / std::max(sum, 1e-6)); o.v.push_back(v); } o.i.push_back((uint32_t)map[i]); }
				}
				if (!o.i.empty()) { total += o.i.size(); if (total > 9000000) throw std::runtime_error("the arm has too many polygons"); prims.push_back(std::move(o)); }
			}
		}
		if (prims.empty()) throw std::runtime_error("no mesh follows the right arm");
		for (auto &p : prims) { auto &m = mats[p.mat]; for (int i : {m.tex, m.shade_tex, m.cap_tex}) if (i >= 0 && images[i].empty()) { auto &b = g["bufferViews"][(size_t)std::max(0, g["images"][(size_t)i]["bufferView"].idx())]; size_t o = (size_t)b["byteOffset"].num(), n = (size_t)b["byteLength"].num(); if (!b || o > bin_n || n > bin_n - o) throw std::runtime_error("a texture is missing"); images[i].assign(bin + o, bin + o + n); } }
	}
	void read_swings()
	{
		auto vec = [](const Json &d) { return d.a.size() == 3 ? V3{d[0].num(), d[1].num(), d[2].num()} : V3{d["x"].num(), d["y"].num(), d["z"].num()}; }; std::vector<int> hits;
		auto ball = [&](int n, V3 a, V3 b, double r) { if (n < 0 || !keep[n] || balls.size() >= 256 || !(r >= 0 && r < 1) || !(len(a) < 10 && len(b) < 10)) return; const M4 &m = nodes[n].rest; double s = len(m.r * V3{1, 0, 0}); hits.push_back((int)balls.size()); balls.push_back({n, m.t + m.r * a, m.t + m.r * b, r * s}); };
		auto add = [&](int a, int b, const Json &j, const char *st, double sc) { if (a >= 0 && b >= 0 && keep[a] && len(nodes[b].rest.t - nodes[a].rest.t) > 1e-5) { auto &d = j["gravityDir"]; bool v = (bool)d["x"]; swings.push_back({a, b, std::clamp(j[st].num(1) * sc, 0., 50.), std::clamp(j["dragForce"].num(.5), 0., 1.), j["gravityPower"].num(), v ? V3{d["x"].num(), d["y"].num(), d["z"].num()} : d.a.size() == 3 ? V3{d[0].num(), d[1].num(), d[2].num()} : V3{0, -1, 0}, std::clamp(j["hitRadius"].num(), 0., .1), hits}); } };
		for (auto &s : g["extensions"]["VRMC_springBone"]["springs"].a) {
			hits.clear(); auto &X = g["extensions"]["VRMC_springBone"]; for (auto &q : s["colliderGroups"].a) for (auto &c : X["colliderGroups"][q.idx()]["colliders"].a) { auto &o = X["colliders"][c.idx()], &h = o["shape"], &p = h["sphere"], &u = h["capsule"]; int n = node_ok(o["node"].idx()); if (p["radius"]) ball(n, vec(p["offset"]), vec(p["offset"]), p["radius"].num()); else if (u["radius"]) ball(n, vec(u["offset"]), vec(u["tail"]), u["radius"].num()); }
			auto &J = s["joints"].a; for (size_t i = 0; i + 1 < J.size(); i++) add(node_ok(J[i]["node"].idx()), node_ok(J[i + 1]["node"].idx()), J[i], "stiffness", 1); }
		for (auto &b : g["extensions"]["VRM"]["secondaryAnimation"]["boneGroups"].a) {
			hits.clear(); auto &X = g["extensions"]["VRM"]["secondaryAnimation"]["colliderGroups"]; for (auto &q : b["colliderGroups"].a) for (auto &c : X[q.idx()]["colliders"].a) { V3 o = vec(c["offset"]); o.z = -o.z; ball(node_ok(X[q.idx()]["node"].idx()), o, o, c["radius"].num()); }
			for (auto &r : b["bones"].a) { std::vector<int> st{node_ok(r.idx())}; while (!st.empty()) { int i = st.back(); st.pop_back(); if (i < 0 || nodes[i].kids.empty()) continue; add(i, nodes[i].kids[0], b, "stiffiness", 1); for (int k : nodes[i].kids) st.push_back(k); } }
		}
	}
};
}
