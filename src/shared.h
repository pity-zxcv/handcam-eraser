// SPDX-License-Identifier: GPL-3.0-or-later
// Memory shared between the OBS filter (creates it) and the tracker process.
#pragma once
#include <cstdint>
#include <cmath>
#include <atomic>
namespace hc {
constexpr uint32_t MAGIC = 0x32434348, VERSION = 7, SLOTS = 12, SLOT_SIZE = 9u << 20, PIXELS = 512, MAXEX = 24, NHIST = 14, NRAW = 1u << 15, LX = 24, LY = 20;
enum Cmd : uint32_t { CMD_NONE, CMD_EMPTY, CMD_PLACE, CMD_FINISH, CMD_CANCEL };
enum Phase : uint32_t { P_NOPROFILE, P_RUN, P_EMPTY, P_PLACE, P_BUILD, P_ERROR };
struct RawEv { double t, x, y; };                       // seconds, cumulative counts
struct ClickEv { double t; uint32_t down; };            // left 1, right 2: buttons held from t on. Written only while a 3D hand with moving fingers is shown
struct State { double t, x, y, th, cx, cy, air, off; };  // capture time, sensor position (px), angle (deg), counts at t; px the counts missed since the state before (carried through the air); how far the position may be off, px
struct Estimate {
	uint32_t n, tracked;
	State s[NHIST];                                 // oldest first; smoothed
	double last_good, last_exact, lag;               // last_exact: wheel pattern seen, not just colour and outline
	double A[4], w[2], b[2];                        // counts->px, sensor->anchor, turn per px
	float gain[3], opacity, wt[MAXEX], bias[MAXEX][3];
	float tone[6];                                  // live picture = tone[0..2] * picture as registered + tone[3..5] (BGR, 0..1)
	float open, shift[2], spare;                    // exposure in seconds, 0 = not known; how far the camera has been knocked since the registration, work px
	float light[LX * LY * 4];                       // BGR brightness by place, relative to gain and to the registered pad
};
struct Head {
	uint32_t magic, version, slots, slot_size;
	std::atomic<uint64_t> frame_seq, tracker_beat, filter_beat, raw_n, est_seq;
	std::atomic<uint32_t> quit, phase, cmd, cmd_seq, cmd_ack, placed, profile_gen, flash;
	float quad[8]; uint32_t quad_on, forward;       // pass-through area in source pixels; front of the mouse: 0 auto, 1 up, 2 right, 3 down, 4 left
	char status[512], profile[520];                 // UTF-8
	Estimate est;
	RawEv raw[NRAW];
	std::atomic<uint32_t> want_clicks; std::atomic<uint64_t> click_n; ClickEv click[64];
	std::atomic<uint32_t> lang;                     // language chosen in the filter: 1 Japanese, 2 English; 0 not said (tests): that of Windows
};
struct Slot {
	std::atomic<uint64_t> seq;
	uint64_t ts; double t;
	uint32_t format, w, h, full_range, off[3], stride[3];
	float matrix[16], rmin[3], rmax[3];
};
constexpr uint32_t HEAD_SIZE = (uint32_t)((sizeof(Head) + 65535) / 65536 * 65536), TOTAL = HEAD_SIZE + SLOTS * SLOT_SIZE;
static_assert(sizeof(Slot) <= PIXELS);
template<class F> bool read_estimate(const Head *h, Estimate &o, F copy)
{
	for (int i = 0; i < 20; i++) {
		uint64_t a = h->est_seq.load(std::memory_order_acquire); if (a & 1) continue;
		copy(&o, &h->est, sizeof o); std::atomic_thread_fence(std::memory_order_acquire);
		if (h->est_seq.load(std::memory_order_relaxed) == a) return a != 0;
	}
	return false;
}
}
