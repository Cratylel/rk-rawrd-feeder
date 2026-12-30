/* ISP parameters: built-in defaults, IQ files, and the conversion to the driver's ISP_V21 parameter block. */
#include "feeder.h"
#include <ctype.h>
#include <math.h>
#include <stdlib.h>

/* ---------------------------------------------------------------- a small JSON reader */
enum { J_NULL, J_NUM, J_STR, J_ARR, J_OBJ };
struct jn { int t; double num; char *key, *str; struct jn *child, *next; };
struct jp { const char *p, *end; int depth; const char *err; };

static void jfree(struct jn *n)
{
	while (n) { struct jn *x = n->next; jfree(n->child); free(n->key); free(n->str); free(n); n = x; }
}
static void jws(struct jp *s) { while (s->p < s->end && isspace((unsigned char)*s->p)) s->p++; }
static char *jstr(struct jp *s)
{
	const char *q = ++s->p;
	while (q < s->end && *q != '"') q += *q == '\\' ? 2 : 1;
	if (q >= s->end) { s->err = "unterminated string"; return NULL; }
	char *o = malloc(q - s->p + 1), *w = o;
	if (!o) { s->err = "out of memory"; return NULL; }
	for (; s->p < q; s->p++) { if (*s->p == '\\') s->p++; *w++ = *s->p; }
	*w = 0;
	s->p = q + 1;
	return o;
}
static struct jn *jval(struct jp *s)
{
	jws(s);
	struct jn *n = calloc(1, sizeof(*n)), **tail;
	if (!n) { s->err = "out of memory"; return NULL; }
	if (s->p >= s->end) { s->err = "unexpected end of file"; goto bad; }
	char ch = *s->p;
	if (ch == '{' || ch == '[') {
		char close = ch == '{' ? '}' : ']';
		n->t = ch == '{' ? J_OBJ : J_ARR;
		tail = &n->child;
		if (++s->depth > 64) { s->err = "nested too deeply"; goto bad; }
		s->p++; jws(s);
		if (s->p < s->end && *s->p == close) { s->p++; s->depth--; return n; }
		for (;;) {
			char *key = NULL;
			jws(s);
			if (n->t == J_OBJ) {
				if (s->p >= s->end || *s->p != '"') { s->err = "expected a key"; goto bad; }
				if (!(key = jstr(s))) goto bad;
				jws(s);
				if (s->p >= s->end || *s->p != ':') { free(key); s->err = "expected ':'"; goto bad; }
				s->p++;
			}
			struct jn *v = jval(s);
			if (!v) { free(key); goto bad; }
			v->key = key; *tail = v; tail = &v->next;
			jws(s);
			if (s->p < s->end && *s->p == ',') { s->p++; continue; }
			if (s->p < s->end && *s->p == close) { s->p++; s->depth--; return n; }
			s->err = "expected ',' or a closing bracket"; goto bad;
		}
	}
	if (ch == '"') { n->t = J_STR; if (!(n->str = jstr(s))) goto bad; return n; }
	size_t left = s->end - s->p;
	if (left >= 4 && !strncmp(s->p, "true", 4)) { n->t = J_NUM; n->num = 1; s->p += 4; return n; }
	if (left >= 5 && !strncmp(s->p, "false", 5)) { n->t = J_NUM; s->p += 5; return n; }
	if (left >= 4 && !strncmp(s->p, "null", 4)) { s->p += 4; return n; }
	char *e;
	n->t = J_NUM; n->num = strtod(s->p, &e);   /* the buffer is 0-terminated */
	if (e == s->p || !isfinite(n->num)) { s->err = "bad value"; goto bad; }
	s->p = e;
	return n;
bad:
	jfree(n);
	return NULL;
}

/* "a.b.c"; a number selects an array element */
static struct jn *jget(struct jn *n, const char *path)
{
	while (n && *path) {
		size_t l = strcspn(path, ".");
		struct jn *k = n->child;
		if (n->t == J_ARR) { for (int i = atoi(path); k && i > 0; i--) k = k->next; }
		else while (k && (!k->key || strlen(k->key) != l || strncmp(k->key, path, l))) k = k->next;
		n = k;
		path += l + (path[l] == '.');
	}
	return n;
}
static double jnum(struct jn *n, const char *path, double def)
{
	n = jget(n, path);
	return n && n->t == J_NUM ? n->num : def;
}
static int jarr(struct jn *n, const char *path, double *o, int max)
{
	int k = 0;
	n = jget(n, path);
	if (!n || n->t != J_ARR) return 0;
	for (n = n->child; n; n = n->next, k++) { if (n->t != J_NUM) return 0; if (k < max) o[k] = n->num; }
	return k;
}
static const char *jtext(struct jn *n, const char *path) { n = jget(n, path); return n && n->t == J_STR ? n->str : ""; }

/* ---------------------------------------------------------------- parameters */
const __u16 GAMMA_X[45] = { 0, 1, 2, 3, 4, 5, 6, 7, 8, 10, 12, 14, 16, 20, 24, 28, 32, 40, 48, 56, 64, 80, 96, 112, 128, 160, 192,
	224, 256, 320, 384, 448, 512, 640, 768, 896, 1024, 1280, 1536, 1792, 2048, 2560, 3072, 3584, 4096 };

static double clampd(double v, double lo, double hi) { return v < lo ? lo : v > hi ? hi : v; }

void iq_defaults(struct iq *q)
{
	/* 12-bit output curve taken from the OV9281 IQ file, at the ISP's fixed 45 x-positions */
	static const __u16 gamma[45] = {
		0, 6, 11, 17, 22, 28, 33, 39, 44, 55, 66, 77, 88, 109, 130, 150, 170, 210, 248, 286, 323, 393,
		460, 525, 586, 702, 809, 909, 1002, 1172, 1325, 1462, 1588, 1811, 2004, 2174, 2327, 2590, 2813,
		3006, 3177, 3467, 3708, 3915, 4095 };
	memset(q, 0, sizeof(*q));
	q->blc_en = 1;
	for (int i = 0; i < 4; i++) q->blc[i] = 256;
	q->gamma_en = 1;
	memcpy(q->gamma, gamma, sizeof(gamma));
	q->awb[0] = q->awb[1] = q->awb[2] = 1;
	q->ccm[0] = q->ccm[4] = q->ccm[8] = 1;
	q->ccm_y[0] = 38; q->ccm_y[1] = 75; q->ccm_y[2] = 15; q->ccm_bound = 8;
	for (int i = 0; i < 17; i++) q->ccm_alp[i] = i * 64;
	q->brightness = q->contrast = q->saturation = q->hue = 128;
}

void iq_overrides(struct iq *q)
{
	if (O.blc >= 0) { q->blc_en = O.blc > 0; for (int i = 0; i < 4; i++) q->blc[i] = O.blc; }
	if (!O.gamma) q->gamma_en = 0;
}

static void set_cproc(struct iq *q, struct jn *n)
{
	q->brightness = clampd(jnum(n, "brightness", q->brightness), 0, 255);
	q->contrast = clampd(jnum(n, "contrast", q->contrast), 0, 255);
	q->saturation = clampd(jnum(n, "saturation", q->saturation), 0, 255);
	q->hue = clampd(jnum(n, "hue", q->hue), 0, 255);
}
static int set_gamma(struct iq *q, struct jn *n, const char *path)
{
	double v[45];
	if (jarr(n, path, v, 45) != 45) return -1;
	for (int i = 0; i < 45; i++) q->gamma[i] = clampd(v[i] + 0.5, 0, 4095);
	return 0;
}

/* The LSC grid is 16x16 cells, symmetric, so the 8 sizes cover half the image. */
static void lsc_sizes(__u16 *s, struct jn *n, const char *path, int full)
{
	double v[8]; int sum = 0, half = full / 2;
	if (jarr(n, path, v, 8) == 8) for (int i = 0; i < 8; i++) sum += s[i] = clampd(v[i], 0, 4095);
	if (sum != half) for (int i = 0; i < 8; i++) s[i] = half / 8 + (i < half % 8);
}

static int load_rkaiq(struct iq *q, struct jn *s, int w, int h, int gain, int force)
{
	static const char *CH[4] = { "red", "greenR", "greenB", "blue" }, *BL[4] = { "R", "Gr", "Gb", "B" };
	struct jn *m;
	double v[289]; char p[96], res[24];
	int k = 0, n;

	if ((m = jget(s, "ablc_calib.BlcTuningPara"))) {
		double iso = 50.0 * (gain ? gain : 16) / 16, best = 1e18;
		n = jarr(m, "BLC_Data.ISO", v, 289);
		for (int i = 0; i < n && i < 289; i++) if (fabs(v[i] - iso) < best) { best = fabs(v[i] - iso); k = i; }
		q->blc_en = force || jnum(m, "enable", 0);
		for (int i = 0; i < 4; i++) {
			snprintf(p, sizeof(p), "BLC_Data.%s_Channel.%d", BL[i], k);
			q->blc[i] = clampd(lround(jnum(m, p, q->blc[i])), 0, 4095);
		}
	}
	if ((m = jget(s, "agamma_calib_v10.GammaTuningPara"))) {
		q->gamma_en = force || jnum(m, "Gamma_en", 0);
		if (set_gamma(q, m, "Gamma_curve")) return -1;
		q->gamma_off = clampd(jnum(m, "Gamma_out_offset", 0), 0, 4095);
		q->gamma_equ = !strcmp(jtext(m, "Gamma_out_segnum"), "GAMMATYPE_EQU");
	}
	if ((m = jget(s, "ccm_calib"))) {
		struct jn *t = jget(m, "TuningPara.matrixAll");
		const char *illu = jtext(m, "TuningPara.illu_estim.default_illu");
		q->ccm_en = force || jnum(m, "control.enable", 0);
		for (t = t ? t->child : NULL; t; t = t->next) if (!strcmp(jtext(t, "illumination"), illu) && jnum(t, "saturation", 0) == 100) break;
		if (t && jarr(t, "ccMatrix", v, 9) == 9) memcpy(q->ccm, v, sizeof(q->ccm));
		else q->ccm_en = 0;
		if (t && jarr(t, "ccOffsets", v, 3) == 3) memcpy(q->ccm_off, v, sizeof(q->ccm_off));
		if (jarr(m, "lumaCCM.rgb2y_para", v, 3) == 3) for (int i = 0; i < 3; i++) q->ccm_y[i] = clampd(v[i], 0, 2047);
		if (jarr(m, "lumaCCM.y_alpha_curve", v, 17) == 17 || jarr(m, "lumaCCM.gain_yalp_curve.0.y_alpha_curve", v, 17) == 17)
			for (int i = 0; i < 17; i++) q->ccm_alp[i] = clampd(v[i], 0, 1024);
		q->ccm_bound = clampd(jnum(m, "lumaCCM.low_bound_pos_bit", 8), 0, 15);
	}
	if ((m = jget(s, "lsc_v2"))) {
		struct jn *t = jget(m, "tbl.tableAll"), *r = jget(m, "common.resolutionAll");
		snprintf(res, sizeof(res), "%dx%d", w, h);
		for (t = t ? t->child : NULL; t && strcmp(jtext(t, "resolution"), res); t = t->next) ;
		for (r = r ? r->child : NULL; r && strcmp(jtext(r, "name"), res); r = r->next) ;
		q->lsc_en = t && (force || jnum(m, "common.enable", 0));
		for (int c = 0; t && c < 4; c++) {
			snprintf(p, sizeof(p), "lsc_samples_%s.uCoeff", CH[c]);
			if (jarr(t, p, v, 289) != 289) { q->lsc_en = 0; break; }
			for (int i = 0; i < 289; i++) q->lsc[c][i] = clampd(v[i], 0, 8191);
		}
		lsc_sizes(q->lsc_sx, r, "lsc_sect_size_x", w);
		lsc_sizes(q->lsc_sy, r, "lsc_sect_size_y", h);
	}
	if ((m = jget(s, "cproc.param"))) { q->cproc_en = force || jnum(m, "enable", 0); set_cproc(q, m); }
	return 0;
}

static int load_simple(struct iq *q, struct jn *r)
{
	struct jn *n; double v[9], g;
	int known = 0;
	if ((n = jget(r, "blc"))) {
		known++;
		if (n->t == J_NUM) v[0] = v[1] = v[2] = v[3] = n->num;
		else if (jarr(r, "blc", v, 4) != 4) return -1;
		for (int i = 0; i < 4; i++) q->blc[i] = clampd(v[i], 0, 4095);
		q->blc_en = q->blc[0] || q->blc[1] || q->blc[2] || q->blc[3];
	}
	if ((n = jget(r, "gamma"))) {
		known++;
		if (n->t == J_NUM) q->gamma_en = n->num != 0;
		else if (set_gamma(q, r, "gamma")) return -1;
		else q->gamma_en = 1;
	}
	if ((g = jnum(r, "gamma_power", 0)) > 0) {
		known++;
		for (int i = 0; i < 45; i++) q->gamma[i] = 4095 * pow(GAMMA_X[i] / 4096.0, 1 / g) + 0.5;
		q->gamma_en = 1;
	}
	if (jget(r, "ccm")) {
		known++;
		if (jarr(r, "ccm", v, 9) != 9) return -1;
		memcpy(q->ccm, v, sizeof(q->ccm)); q->ccm_en = 1;
	}
	if (jget(r, "awb_gain")) {
		known++;
		if (jarr(r, "awb_gain", v, 3) != 3) return -1;
		for (int i = 0; i < 3; i++) q->awb[i] = clampd(v[i], 0.1, 15);
		q->awb_en = 1;
	}
	if ((n = jget(r, "cproc"))) { known++; set_cproc(q, n); q->cproc_en = 1; }
	return known ? 0 : -1;
}

int iq_load(const char *path, struct iq *q, int w, int h, int gain, int force, char *msg, size_t n)
{
	FILE *f = fopen(path, "re");
	char *b = NULL;
	struct iq t = *q;
	int ret = -1;
	if (!f) { snprintf(msg, n, "%s: %s", path, strerror(errno)); return -1; }
	const size_t max = 8u << 20;
	if (!(b = malloc(max + 1))) { fclose(f); snprintf(msg, n, "out of memory"); return -1; }
	size_t len = fread(b, 1, max + 1, f);
	fclose(f);
	if (!len || len > max) { snprintf(msg, n, "%s: empty, unreadable or too big", path); free(b); return -1; }
	b[len] = 0;
	struct jp s = { b, b + len, 0, NULL };
	struct jn *r = jval(&s);
	if (!r) { snprintf(msg, n, "%s: JSON error at byte %zu: %s", path, (size_t)(s.p - b), s.err); goto out; }
	if (jget(r, "main_scene")) {
		struct jn *sc = jget(r, "main_scene.0.sub_scene.0.scene_isp21");
		int iw = jnum(r, "sensor_calib.resolution.width", w), ih = jnum(r, "sensor_calib.resolution.height", h);
		if (!sc) { snprintf(msg, n, "%s: no scene_isp21 (IQ file for another ISP generation)", path); goto out; }
		if (load_rkaiq(&t, sc, w, h, gain, force)) { snprintf(msg, n, "%s: malformed gamma curve", path); goto out; }
		if (iw != w || ih != h) flog(L_WARN, NULL, "IQ file is for %dx%d, the sensor runs %dx%d", iw, ih, w, h);
	} else if (load_simple(&t, r)) {
		snprintf(msg, n, "%s: neither an rkaiq IQ file nor a valid feeder config", path); goto out;
	}
	*q = t;
	snprintf(msg, n, "%s: BLC %s, gamma %s, AWB gain %s, CCM %s, LSC %s, CPROC %s", path, t.blc_en ? "on" : "off", t.gamma_en ? "on" : "off",
		 t.awb_en ? "on" : "off", t.ccm_en ? "on" : "off", t.lsc_en ? "on" : "off", t.cproc_en ? "on" : "off");
	ret = 0;
out:
	jfree(r);
	free(b);
	return ret;
}

/* Prints what is in effect, in the format --iq reads (except LSC, which only rkaiq files can carry). */
void iq_dump(FILE *f, const struct iq *q)
{
	const int on = q->blc_en;
	fprintf(f, "{\n  \"blc\": [%d, %d, %d, %d],\n  \"gamma\": ", on ? q->blc[0] : 0, on ? q->blc[1] : 0, on ? q->blc[2] : 0, on ? q->blc[3] : 0);
	if (!q->gamma_en) fprintf(f, "false");
	else for (int i = 0; i < 45; i++) fprintf(f, "%s%d%s", i ? ", " : "[", q->gamma[i], i == 44 ? "]" : "");
	if (q->awb_en) fprintf(f, ",\n  \"awb_gain\": [%.4f, %.4f, %.4f]", q->awb[0], q->awb[1], q->awb[2]);
	if (q->ccm_en) {
		fprintf(f, ",\n  \"ccm\": ");
		for (int i = 0; i < 9; i++) fprintf(f, "%s%.5f%s", i ? ", " : "[", q->ccm[i], i == 8 ? "]" : "");
	}
	if (q->cproc_en) fprintf(f, ",\n  \"cproc\": { \"brightness\": %d, \"contrast\": %d, \"saturation\": %d, \"hue\": %d }",
				 q->brightness, q->contrast, q->saturation, q->hue);
	if (q->lsc_en) fprintf(f, ",\n  \"lsc_loaded\": true");
	fprintf(f, "\n}\n");
}

/* awb: gains from the AWB loop, or NULL. Grey sensors never get debayer, AWB or CCM. */
void iq_fill(const struct iq *q, const struct fmt_desc *fd, const double *awb, struct isp21_isp_params_cfg *p)
{
	const __u64 all = ISP2X_MODULE_DPCC | ISP2X_MODULE_BLS | ISP2X_MODULE_SDG | ISP2X_MODULE_LSC |
		ISP2X_MODULE_AWB_GAIN | ISP2X_MODULE_DEBAYER | ISP2X_MODULE_CCM | ISP2X_MODULE_GOC |
		ISP2X_MODULE_CPROC | ISP2X_MODULE_IE | ISP2X_MODULE_DRC | ISP2X_MODULE_GIC | ISP2X_MODULE_DHAZ |
		ISP2X_MODULE_3DLUT | ISP2X_MODULE_LDCH | ISP2X_MODULE_YNR | ISP2X_MODULE_CNR | ISP2X_MODULE_SHARP |
		ISP2X_MODULE_BAYNR | ISP2X_MODULE_BAY3D | ISP2X_MODULE_RAWAE0 | ISP2X_MODULE_RAWAE1 |
		ISP2X_MODULE_RAWAE2 | ISP2X_MODULE_RAWAE3 | ISP2X_MODULE_RAWHIST0 | ISP2X_MODULE_RAWHIST1 |
		ISP2X_MODULE_RAWHIST2 | ISP2X_MODULE_RAWHIST3 | ISP2X_MODULE_RAWAWB | ISP2X_MODULE_RAWAF;
	const int colour = fd && fd->bayer >= 0;
	__u64 on = 0;

	memset(p, 0, sizeof(*p));
	p->module_en_update = all;      /* everything not in module_ens is switched off */
	if (q->blc_en) {
		struct isp2x_bls_fixed_val *b = &p->others.bls_cfg.fixed_val;
		b->r = q->blc[0]; b->gr = q->blc[1]; b->gb = q->blc[2]; b->b = q->blc[3];
		on |= ISP2X_MODULE_BLS;
	}
	if (q->gamma_en) {
		memcpy(p->others.gammaout_cfg.gamma_y, q->gamma, sizeof(q->gamma));
		p->others.gammaout_cfg.offset = q->gamma_off;
		p->others.gammaout_cfg.equ_segm = q->gamma_equ;
		on |= ISP2X_MODULE_GOC;
	}
	if (q->lsc_en) {
		struct isp2x_lsc_cfg *l = &p->others.lsc_cfg;
		memcpy(l->r_data_tbl, q->lsc[0], sizeof(q->lsc[0])); memcpy(l->gr_data_tbl, q->lsc[1], sizeof(q->lsc[1]));
		memcpy(l->gb_data_tbl, q->lsc[2], sizeof(q->lsc[2])); memcpy(l->b_data_tbl, q->lsc[3], sizeof(q->lsc[3]));
		for (int i = 0; i < 8; i++) {
			l->x_size_tbl[i] = q->lsc_sx[i]; l->y_size_tbl[i] = q->lsc_sy[i];
			l->x_grad_tbl[i] = q->lsc_sx[i] ? (32768 + q->lsc_sx[i] / 2) / q->lsc_sx[i] : 0;
			l->y_grad_tbl[i] = q->lsc_sy[i] ? (32768 + q->lsc_sy[i] / 2) / q->lsc_sy[i] : 0;
		}
		on |= ISP2X_MODULE_LSC;
	}
	if (q->cproc_en) {
		struct isp2x_cproc_cfg *c = &p->others.cproc_cfg;
		c->brightness = q->brightness - 128; c->hue = q->hue - 128;   /* signed registers */
		c->contrast = q->contrast; c->sat = q->saturation;
		c->c_out_range = c->y_in_range = c->y_out_range = 1;
		on |= ISP2X_MODULE_CPROC;
	}
	if (colour) {
		struct isp2x_debayer_cfg *d = &p->others.debayer_cfg;
		*d = (struct isp2x_debayer_cfg){ .filter_c_en = 1, .filter_g_en = 1, .thed1 = 6, .thed0 = 3, .dist_scale = 8, .max_ratio = 4,
			.clip_en = 1, .filter1_coe1 = 2, .filter1_coe2 = -6, .filter1_coe3 = 0, .filter1_coe4 = 6, .filter1_coe5 = -2,
			.filter2_coe1 = 2, .filter2_coe2 = -4, .filter2_coe3 = 4, .filter2_coe4 = -4, .filter2_coe5 = 2,
			.hf_offset = 1, .gain_offset = 4, .offset = 1, .shift_num = 2, .order_max = 5, .order_min = 2 };
		on |= ISP2X_MODULE_DEBAYER;
		const double *g = awb ? awb : q->awb_en ? q->awb : NULL;
		if (g) {
			struct isp21_awb_gain_cfg *a = &p->others.awb_gain_cfg;
			__u16 r = clampd(g[0] * 256 + 0.5, 1, 1023), gr = clampd(g[1] * 256 + 0.5, 1, 1023), b = clampd(g[2] * 256 + 0.5, 1, 1023);
			a->gain0_red = a->gain1_red = a->gain2_red = r;
			a->gain0_blue = a->gain1_blue = a->gain2_blue = b;
			a->gain0_green_r = a->gain0_green_b = a->gain1_green_r = a->gain1_green_b = a->gain2_green_r = a->gain2_green_b = gr;
			on |= ISP2X_MODULE_AWB_GAIN;
		}
		if (q->ccm_en) {
			struct isp21_ccm_cfg *c = &p->others.ccm_cfg;
			__s16 k[9];
			/* 1.0 = 128; the hardware adds the identity itself, so 1 comes off the diagonal */
			for (int i = 0; i < 9; i++) k[i] = lround(clampd((q->ccm[i] - (i % 4 == 0)) * 128, -1024, 1023));
			c->coeff0_r = k[0]; c->coeff1_r = k[1]; c->coeff2_r = k[2]; c->offset_r = q->ccm_off[0];
			c->coeff0_g = k[3]; c->coeff1_g = k[4]; c->coeff2_g = k[5]; c->offset_g = q->ccm_off[1];
			c->coeff0_b = k[6]; c->coeff1_b = k[7]; c->coeff2_b = k[8]; c->offset_b = q->ccm_off[2];
			c->coeff0_y = q->ccm_y[0]; c->coeff1_y = q->ccm_y[1]; c->coeff2_y = q->ccm_y[2];
			for (int i = 0; i < 17; i++) c->alp_y[i] = q->ccm_alp[i];
			c->bound_bit = q->ccm_bound;
			on |= ISP2X_MODULE_CCM;
		}
	}
	p->module_ens = p->module_cfg_update = on;
	/* CSM: the driver's full-range BT.601 default is used. */
}
