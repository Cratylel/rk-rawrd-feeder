/*
 * Optional auto exposure and grey-world white balance.
 *
 * Both are driven by about 6000 pixels read straight from the raw buffer after the ISP is done with it, not
 * by the ISP's statistics node: it costs nothing while AE/AWB are off, needs no measurement blocks switched on
 * in the ISP, no extra buffers or copies in the kernel, and works on linear data (pixel value ~ exposure x gain),
 * so one division tells how far off the exposure is.
 */
#include "feeder.h"
#include <math.h>
#include <unistd.h>

#define COLS 32
#define ROWS 24           /* row pairs, so a Bayer mosaic is sampled evenly */
#define INTERVAL_MS 100   /* one measurement per camera this often */

void raw_measure(const unsigned char *img, unsigned stride, int w, int h, int bpp, int bayer, double black12, struct meas *m)
{
	/* which of R Gr Gb B sits at (row & 1, col & 1), per Bayer order */
	static const unsigned char CH[4][4] = { { 0, 1, 2, 3 }, { 1, 0, 3, 2 }, { 2, 3, 0, 1 }, { 3, 2, 1, 0 } };
	const double full = (1 << bpp) - 1, black = black12 / (1 << (12 - bpp));
	const unsigned mask = (1u << bpp) - 1, hot = full * 0.98;
	double sum[4] = { 0 }; unsigned n = 0, clip = 0;
	const unsigned char *p[COLS];
	int off[COLS];

	for (int i = 0; i < COLS; i++) off[i] = ((w * i / COLS) & ~3) * bpp / 8;
	for (int r = 0; r < ROWS * 2; r++) {
		int y = ((h * (r | 1) / (ROWS * 2)) & ~1) + (r & 1);
		for (int i = 0; i < COLS; i++) {
			p[i] = img + (size_t)y * stride + off[i];
#ifdef __aarch64__   /* the ISP wrote this behind the cache's back; drop the lines before reading */
			__asm__ volatile("dc civac, %0" : : "r"(p[i]) : "memory");
			__asm__ volatile("dc civac, %0" : : "r"(p[i] + 7) : "memory");
#endif
		}
#ifdef __aarch64__
		__asm__ volatile("dsb sy" : : : "memory");
#endif
		for (int i = 0; i < COLS; i++) {
			uint64_t v;
			memcpy(&v, p[i], 8);   /* four pixels, packed little endian */
			for (int k = 0; k < 4; k++, v >>= bpp) {
				unsigned px = v & mask;
				sum[bayer < 0 ? 0 : CH[bayer][(r & 1) * 2 + (k & 1)]] += px;
				clip += px >= hot;
				n++;
			}
		}
	}
	double scale = 1 / (full - black), tot = 0;
	for (int i = 0; i < 4; i++) {
		tot += sum[i];
		m->ch[i] = bayer < 0 ? 0 : fmax(0, (sum[i] * 4 / n - black) * scale);
	}
	m->lin = fmax(0, (tot / n - black) * scale);
	m->clip = (double)clip / n;
	m->n = n;
}

/* Output level (0..255, after gamma) -> linear raw level 0..1 */
double ae_linear_target(const struct iq *q, double t)
{
	double y = t / 255 * 4095;
	if (!q->gamma_en || q->gamma_equ) return t / 255;
	for (int i = 1; i < 45; i++)
		if (q->gamma[i] >= y) {
			double d = q->gamma[i] - q->gamma[i - 1];
			return (GAMMA_X[i - 1] + (d > 0 ? (y - q->gamma[i - 1]) / d : 0) * (GAMMA_X[i] - GAMMA_X[i - 1])) / 4096;
		}
	return 1;
}

static double clampd(double v, double lo, double hi) { return v < lo ? lo : v > hi ? hi : v; }

/*
 * One step towards the target. Cannot oscillate: the picture answers in proportion to exposure x gain, each
 * step covers 60 % of the remaining (logarithmic) error and at most a factor of 2, the next measurement waits
 * until the step is visible, and within +-12 % of the target nothing moves at all.
 */
int ae_decide(double lin, double clip, double target, const struct ae_lim *l, int e, int g, int *conv, int *ne, int *ng)
{
	double err = log2(target / fmax(lin, 1e-4));
	if (clip > 0.25) err = fmin(err, -0.6);   /* a clipped mean understates how bright it is */
	*ne = e; *ng = g;
	if (fabs(err) < (*conv ? 0.17 : 0.06)) { *conv = 1; return 0; }
	double total = clampd((double)e * g * exp2(clampd(err * 0.6, -1, 1)),
			      (double)l->emin * l->gmin, (double)l->emax * l->gmax);
	/* exposure first, gain only for what exposure can't give: less noise */
	*ne = clampd(floor(total / l->gmin + 0.5), l->emin, l->emax);
	*ng = clampd(floor(total / *ne + 0.5), l->gmin, l->gmax);
	*conv = *ne == e && *ng == g;
	return !*conv;
}

/* Grey world, 20 % of the way per step. Gains never go below 1, or clipped highlights would turn coloured. */
int awb_decide(const double ch[4], double g[3])
{
	double r = ch[0], gr = (ch[1] + ch[2]) / 2, b = ch[3], want[3], lo;
	int moved = 0;
	if (r < 0.004 || gr < 0.004 || b < 0.004) return 0;   /* too dark to tell */
	want[0] = clampd(gr / r, 0.25, 4); want[1] = 1; want[2] = clampd(gr / b, 0.25, 4);
	lo = fmin(1, fmin(want[0], want[2]));
	for (int i = 0; i < 3; i++) {
		want[i] = fmin(want[i] / lo, 3.99);
		if (g[1] == 0) { moved = 1; continue; }
		if (fabs(want[i] / g[i] - 1) > 0.02) { g[i] += 0.2 * (want[i] - g[i]); moved = 1; }
	}
	if (g[1] == 0) memcpy(g, want, sizeof(want));
	return moved;
}

/* Cam thread, for a raw buffer the ISP has just released. */
void ae_frame(struct cam *c, int i, struct timeval ts)
{
	double t = now_ms();
	struct meas m;
	if (t - c->meas_ms < INTERVAL_MS) return;
	c->meas_ms = t;
	raw_measure(c->img[i], c->pix.bytesperline, c->w, c->h, c->f->bpp, c->f->bayer, Q.blc_en ? Q.blc[1] : 0, &m);
	m.ts_ms = ts.tv_sec * 1e3 + ts.tv_usec / 1e3;
	pthread_mutex_lock(&c->lk);
	c->m = m; c->m_new = 1;
	pthread_mutex_unlock(&c->lk);
	uint64_t one = 1;
	if (write(g_wake, &one, sizeof(one)) < 0) { /* the main loop wakes by itself soon enough */ }
}

static void ae_apply(struct cam *c, double lin, double clip, double target, int all)
{
	struct ae_lim l;
	int e = sensor_get(c, V4L2_CID_EXPOSURE), g = sensor_get(c, V4L2_CID_ANALOGUE_GAIN), ne, ng;
	if (e <= 0 || g <= 0 || sensor_range(c, V4L2_CID_EXPOSURE, &l.emin, &l.emax) || sensor_range(c, V4L2_CID_ANALOGUE_GAIN, &l.gmin, &l.gmax)) return;
	if (l.emin < 1) l.emin = 1;
	if (l.gmin < 1) l.gmin = 1;
	if (O.ae_max_exp >= l.emin && O.ae_max_exp < l.emax) l.emax = O.ae_max_exp;
	if (O.ae_max_gain >= l.gmin && O.ae_max_gain < l.gmax) l.gmax = O.ae_max_gain;
	if (!ae_decide(lin, clip, target, &l, e, g, &c->ae_conv, &ne, &ng)) return;
	for (int i = 0; i < ncam; i++) {
		struct cam *k = &C[i];
		if (k != c && !all) continue;
		if (ne != e || k != c) sensor_set(k, V4L2_CID_EXPOSURE, ne, "exposure");
		if (ng != g || k != c) sensor_set(k, V4L2_CID_ANALOGUE_GAIN, ng, "analogue_gain");
		k->ae_change_ms = now_ms();
		k->ae_steps++;
	}
	flog(L_DBG, c, "AE: level %.3f target %.3f clip %.0f%% -> exposure=%d gain=%d", lin, target, clip * 100, ne, ng);
}

/* Main thread, whenever a camera has measured. */
void ae_step(void)
{
	double lin = 0, clip = 0, target;
	int n = 0; struct cam *first = NULL;
	pthread_mutex_lock(&iq_lk);
	target = ae_linear_target(&Q, O.ae_target);
	pthread_mutex_unlock(&iq_lk);
	for (int i = 0; i < ncam; i++) {
		struct cam *c = &C[i];
		struct meas m;
		pthread_mutex_lock(&c->lk);
		m = c->m;
		int fresh = c->m_new;
		if (!O.sync) c->m_new = 0;
		pthread_mutex_unlock(&c->lk);
		if (!c->streaming) continue;
		/* a new setting is in the picture two frames later; one more to be sure */
		int valid = fresh && m.ts_ms > c->ae_change_ms + 3000 / c->fps;
		if (O.awb && fresh && c->f->bayer >= 0 && m.clip < 0.25) {
			pthread_mutex_lock(&iq_lk);
			if (awb_decide(m.ch, c->awb)) c->par_dirty = 1;
			pthread_mutex_unlock(&iq_lk);
		}
		if (!O.ae) continue;
		if (!O.sync) { if (valid) ae_apply(c, m.lin, m.clip, target, 0); continue; }
		if (c->stalled) continue;   /* it won't report; the others still need their exposure */
		if (!valid) return;   /* synchronized: decide once, on the average, when every running camera has reported */
		lin += m.lin; clip += m.clip; n++;
		if (!first) first = c;
	}
	if (!n) return;
	ae_apply(first, lin / n, clip / n, target, 1);
	for (int i = 0; i < ncam; i++) { pthread_mutex_lock(&C[i].lk); C[i].m_new = 0; pthread_mutex_unlock(&C[i].lk); }
}
