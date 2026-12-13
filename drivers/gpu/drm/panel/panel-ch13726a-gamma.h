/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * CH13726A gamma bank (command page F0 52): the pure part of the AYN Thor's 120 Hz fix, kept
 * free of kernel headers so a host test can compile it.
 *
 * Register map from DarkLucario's Ayn-Thor-Bottom-Screen-120Hz-Fix (MIT): each colour has a
 * 34-tap 10-bit curve, red in B2-B4, green in B5-B7, blue in B8-BA (taps 0-11, 12-23, 24-33).
 * Every 4 taps pack into 5 bytes: one byte holding the four 2-bit MSBs (tap 0 in bits 1:0),
 * then the four low bytes. The last register's final group has only 2 taps: 3 bytes.
 */
#ifndef PANEL_CH13726A_GAMMA_H
#define PANEL_CH13726A_GAMMA_H

#define CH13726A_GAMMA_TAPS	34
#define CH13726A_GAMMA_MAX	1023

/* Taps held by each of a colour's three registers, and their payload lengths. */
static const unsigned char ch13726a_gamma_reg_taps[3] = { 12, 12, 10 };
static const unsigned char ch13726a_gamma_reg_len[3] = { 15, 15, 13 };

/*
 * The 120 Hz curve as a ratio to the 60 Hz one, per tap, in 1/10000ths (red, green, blue):
 * DarkLucario's tuning by eye (apply_120hz_fix.sh) divided by their panel's stock curve
 * (restore_60hz.sh). Applied to this panel's own curve, so a panel calibrated differently
 * keeps its differences.
 */
static const unsigned short ch13726a_gamma120_ratio[3][34] = {
	{ 0, 2090, 2169, 2319, 2533, 2820, 3176, 3562, 4017, 4465, 4926, 5360, 5757, 6123, 6403, 6619, 6748,
	  6803, 6814, 6845, 6899, 6973, 7070, 7163, 7289, 7400, 7524, 7630, 7739, 7818, 7904, 7954, 7987, 7995 },
	{ 0, 2115, 2174, 2294, 2520, 2810, 3153, 3556, 3960, 4409, 4861, 5288, 5695, 6049, 6328, 6536, 6673,
	  6726, 6741, 6765, 6835, 6905, 7003, 7113, 7234, 7365, 7479, 7602, 7722, 7810, 7888, 7951, 7986, 8003 },
	{ 0, 3142, 3167, 3255, 3477, 3722, 4018, 4373, 4746, 5130, 5538, 5906, 6257, 6561, 6820, 7010, 7124,
	  7164, 7170, 7188, 7228, 7286, 7342, 7414, 7497, 7574, 7665, 7740, 7810, 7878, 7924, 7970, 7990, 7995 },
};

/* The taps the tuning factors are anchored at (shadows, mid grey, white); a cubic blend between. */
static const unsigned char ch13726a_gamma_anchor[3] = { 1, 17, 33 };

static inline int ch13726a_gamma_packed_len(int ntaps)
{
	return ntaps / 4 * 5 + (ntaps % 4 ? 1 + ntaps % 4 : 0);
}

/* Packs ntaps taps into buf; returns the bytes written. */
static inline int ch13726a_gamma_pack(const unsigned short *taps, int ntaps, unsigned char *buf)
{
	int i, k, n = 0;

	for (i = 0; i < ntaps; i += 4) {
		int group = ntaps - i < 4 ? ntaps - i : 4;
		unsigned char msb = 0;

		for (k = 0; k < group; k++)
			msb |= ((taps[i + k] >> 8) & 0x3) << (2 * k);
		buf[n++] = msb;
		for (k = 0; k < group; k++)
			buf[n++] = taps[i + k] & 0xff;
	}
	return n;
}

/* Unpacks len bytes from buf into taps; returns the taps read. */
static inline int ch13726a_gamma_unpack(const unsigned char *buf, int len, unsigned short *taps)
{
	int i, k, n = 0;

	for (i = 0; i < len; i += 5) {
		int group = len - i < 5 ? len - i - 1 : 4;

		for (k = 0; k < group; k++)
			taps[n++] = (((buf[i] >> (2 * k)) & 0x3) << 8) | buf[i + 1 + k];
	}
	return n;
}

/* A readback is usable if tap 0 is black and the curve never falls. */
static inline int ch13726a_gamma_valid(const unsigned short *taps)
{
	int i;

	if (taps[0] != 0 || taps[CH13726A_GAMMA_TAPS - 1] == 0)
		return 0;
	for (i = 1; i < CH13726A_GAMMA_TAPS; i++)
		if (taps[i] < taps[i - 1] || taps[i] > CH13726A_GAMMA_MAX)
			return 0;
	return 1;
}

/* u*u*(3 - 2u) for u = num/den in [0, 1], in 1/65536ths: 0 at an anchor, 1 at the next. */
static inline long long ch13726a_gamma_ease(long long num, long long den)
{
	long long u = num * 65536 / den;

	return (u * u / 65536) * (3 * 65536 - 2 * u) / 65536;
}

/* Per-tap factors are clamped to this (permille): far past any useful value, and keeps the maths in 64 bits. */
#define CH13726A_GAMMA_TAP_MAX	4000

/*
 * The 120 Hz curve of one colour (0 red, 1 green, 2 blue) from the panel's own curve: the ratio
 * table, times tune[] (three permille factors at taps 1, 17 and 33, blended between), times
 * master (permille), times taps[i] (a permille factor per tap; NULL = all 1000). Tap 0 stays 0;
 * the result never falls and never passes 1023.
 */
static inline void ch13726a_gamma_scale(const unsigned short *in, int colour, const int *tune,
					int master, const int *taps, unsigned short *out)
{
	int i, seg = 0;

	out[0] = 0;
	for (i = 1; i < CH13726A_GAMMA_TAPS; i++) {
		long long f, v;

		if (seg == 0 && i > ch13726a_gamma_anchor[1])
			seg = 1;
		/* permille << 16 */
		f = tune[seg] * 65536LL + (long long)(tune[seg + 1] - tune[seg]) *
			ch13726a_gamma_ease(i - ch13726a_gamma_anchor[seg],
					    ch13726a_gamma_anchor[seg + 1] - ch13726a_gamma_anchor[seg]);
		v = (long long)in[i] * ch13726a_gamma120_ratio[colour][i] * f / 1000 * master / 1000;
		if (taps) {
			int t = taps[i] < 0 ? 0 : taps[i] > CH13726A_GAMMA_TAP_MAX ? CH13726A_GAMMA_TAP_MAX : taps[i];

			v = v * t / 1000;
		}
		v = (v + (10000LL << 15)) / (10000LL << 16);
		if (v > CH13726A_GAMMA_MAX)
			v = CH13726A_GAMMA_MAX;
		if (v < out[i - 1])
			v = out[i - 1];
		out[i] = v;
	}
}

#endif
