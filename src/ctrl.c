/*
 * Control socket: a Unix stream socket, one text command per line. Every reply is zero or more lines of data
 * followed by a line starting with "OK" or "ERR". README.md documents the commands. The same binary is the client
 * ("rk-rawrd-feeder ctl ..."); socat or a few lines of Python work just as well.
 */
#include "feeder.h"
#include <grp.h>
#include <math.h>
#include <poll.h>
#include <stdarg.h>
#include <stdlib.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <unistd.h>

#define MAXCL 16
struct client { int fd, sub; size_t len; char buf[512]; unsigned seen[MAXCAM]; };
static struct client CL[MAXCL];
static int lfd = -1;
static char spath[108];
static pthread_t cth;
static const char HELP[] =
	"ping\n"
	"health                      ok | idle | degraded | failed, with the reason\n"
	"stats [json]                counters, rates and latency per camera\n"
	"cams                        cameras and their device nodes\n"
	"get [NAME] [CAM]            exposure gain vblank fps blc gamma ae ae_target ae_max_exposure ae_max_gain awb sync_exposure trigger\n"
	"set NAME VALUE [CAM]        same names; without CAM: all cameras\n"
	"frames [N] [CAM]            newest N frames (default 10)\n"
	"pairs [N]                   newest N frames of the first two cameras matched by timestamp\n"
	"subscribe | unsubscribe     one \"frame ...\" line per frame from now on\n"
	"params                      ISP parameters in effect, in --iq format\n"
	"reload                      read the --iq file again\n"
	"reset capture|readback [CAM]\n"
	"test stall-readback|hang MS [CAM]   (only with --test-hooks)\n";

static struct cam *cam_by_vir(const char *s)
{
	char *e; long v = strtol(s, &e, 10);
	for (int i = 0; i < ncam && *s && !*e; i++) if (C[i].c->vir == v) return &C[i];
	return NULL;
}

/* ---------------------------------------------------------------- stats */
static int cmpf(const void *a, const void *b) { float x = *(const float *)a, y = *(const float *)b; return (x > y) - (x < y); }

struct snap { double fps, age_ms, p50, p95, p99, max; struct frec last; struct meas m; const char *state; };
static void snapshot(struct cam *c, struct snap *s)
{
	float l[NREC]; unsigned n, k = 0;
	double t = now_ms();
	memset(s, 0, sizeof(*s));
	pthread_mutex_lock(&c->lk);
	n = c->nlat < NREC ? c->nlat : NREC;
	memcpy(l, c->lat, n * sizeof(*l));
	unsigned nr = c->nrec < NREC ? c->nrec : NREC;
	if (nr) s->last = c->rec[(c->nrec - 1) % NREC];
	uint64_t oldest = s->last.ts_ns;
	for (unsigned i = 1; i < nr; i++) {   /* rate over the last second of this session */
		struct frec *f = &c->rec[(c->nrec - 1 - i) % NREC];
		if (f->session != s->last.session || f->ts_ns > oldest || s->last.ts_ns - f->ts_ns > 1000000000ull) break;
		oldest = f->ts_ns; k = i;
	}
	s->m = c->m;
	pthread_mutex_unlock(&c->lk);
	s->age_ms = nr ? t - s->last.ts_ns / 1e6 : -1;
	if (k && c->streaming && s->age_ms < 1000) s->fps = k * 1e9 / (s->last.ts_ns - oldest);
	if (n) {
		qsort(l, n, sizeof(*l), cmpf);
		s->p50 = l[n / 2]; s->p95 = l[n * 95 / 100]; s->p99 = l[n * 99 / 100]; s->max = l[n - 1];
	}
	s->state = !c->streaming ? "idle" : c->wedged ? "wedged" : c->stalled ? "stalled" : "streaming";
}

static void stats(FILE *f, int json)
{
	double up = (now_ms() - g_t0) / 1e3;
	if (json) fprintf(f, "{\"uptime_s\":%.1f,\"ioctl_timeouts\":%u,\"ae\":%d,\"awb\":%d,\"sync_exposure\":%d,\"cams\":[", up, g_ioctl_timeouts, O.ae, O.awb, O.sync);
	else fprintf(f, "feeder uptime_s=%.1f ioctl_timeouts=%u ae=%d awb=%d sync_exposure=%d\n", up, g_ioctl_timeouts, O.ae, O.awb, O.sync);
	for (int i = 0; i < ncam; i++) {
		struct cam *c = &C[i];
		struct snap s;
		snapshot(c, &s);
#define N(name, fmt, v) fprintf(f, json ? ",\"" name "\":" fmt : " " name "=" fmt, v)
		if (json) fprintf(f, "%s{\"cam\":%d,\"state\":\"%s\"", i ? "," : "", c->c->vir, s.state);
		else fprintf(f, "cam=%d state=%s", c->c->vir, s.state);
		N("fps", "%.2f", s.fps); N("frames", "%llu", c->frames); N("gaps", "%llu", c->gaps); N("seqback", "%llu", c->seqback);
		N("drops", "%llu", c->drops); N("err", "%llu", c->errbufs); N("overruns", "%llu", c->overruns); N("stalls", "%llu", c->stalls);
		N("restarts", "%llu", c->restarts); N("readback_resets", "%llu", c->rd_resets); N("i2c_errors", "%llu", c->i2c_err);
		N("sensor_resets", "%llu", c->sensor_resets); N("sessions", "%llu", c->sessions); N("params_sent", "%llu", c->params_sent);
		N("ae_steps", "%llu", c->ae_steps);
		N("isp_ms_p50", "%.2f", s.p50); N("isp_ms_p95", "%.2f", s.p95); N("isp_ms_p99", "%.2f", s.p99); N("isp_ms_max", "%.2f", s.max);
		N("last_id", "%u", s.last.id); N("last_ts_ns", "%llu", (unsigned long long)s.last.ts_ns); N("last_age_ms", "%.1f", s.age_ms);
		N("exposure", "%d", sensor_get(c, V4L2_CID_EXPOSURE)); N("gain", "%d", sensor_get(c, V4L2_CID_ANALOGUE_GAIN));
		if (s.m.n && (O.ae || O.awb)) { N("raw_level", "%.4f", s.m.lin); N("clipped", "%.4f", s.m.clip); }
		fputs(json ? "}" : "\n", f);
#undef N
	}
	if (json) fputs("]}\n", f);
}

/* 0 fine, 1 failed */
static int health(FILE *f)
{
	int worst = 0, streaming = 0;
	char why[256] = "";
	for (int i = 0; i < ncam; i++) {
		struct cam *c = &C[i];
		struct snap s;
		int lvl = 0; const char *w = "";
		snapshot(c, &s);
		if (!c->streaming) { if (c->wedge_sessions) { lvl = 1; w = "ISP was wedged, waiting for a clean session"; } }
		else {
			streaming++;
			if (c->wedged) { lvl = 2; w = "ISP wedged, restart the app's stream"; }
			else if (c->stalled) { lvl = c->cap_fail > 3 ? 2 : 1; w = "no frames"; }
			else if (!O.trigger && s.age_ms < 3000 && s.age_ms >= 0 && c->got_frame && s.fps < 0.8 * c->fps && now_ms() - c->ae_change_ms > 3000) { lvl = 1; w = "low frame rate"; }
		}
		if (lvl) { size_t n = strlen(why); snprintf(why + n, sizeof(why) - n, " cam%d: %s;", c->c->vir, w); }
		if (lvl > worst) worst = lvl;
	}
	fprintf(f, "%s%s\n", worst == 2 ? "failed" : worst ? "degraded" : streaming ? "ok" : "idle", why);
	return worst == 2;
}

/* ---------------------------------------------------------------- frames */
static void frame_line(FILE *f, struct cam *c, const struct frec *r)
{
	fprintf(f, "frame cam=%d id=%u seq=%u ts_ns=%llu session=%u\n", c->c->vir, r->id, r->seq, (unsigned long long)r->ts_ns, r->session);
}
static unsigned copy_recs(struct cam *c, struct frec *o, unsigned *total)   /* oldest first */
{
	pthread_mutex_lock(&c->lk);
	unsigned n = c->nrec < NREC ? c->nrec : NREC;
	for (unsigned i = 0; i < n; i++) o[i] = c->rec[(c->nrec - n + i) % NREC];
	if (total) *total = c->nrec;
	pthread_mutex_unlock(&c->lk);
	return n;
}
static void pairs(FILE *f, unsigned want)
{
	struct frec a[NREC], b[NREC];
	unsigned na = copy_recs(&C[0], a, NULL), nb = copy_recs(&C[1], b, NULL), j = 0;
	double max_us = 600e3 / fmin(C[0].fps, C[1].fps);   /* free-running sensors are up to half a frame apart; beyond that a frame is missing */
	unsigned n = 0; struct { struct frec a, b; double d; } p[NREC];
	for (unsigned i = 0; i < na; i++) {
		if (a[i].session != a[na - 1].session) continue;
		while (j + 1 < nb && llabs((long long)(b[j + 1].ts_ns - a[i].ts_ns)) <= llabs((long long)(b[j].ts_ns - a[i].ts_ns))) j++;
		if (j >= nb) break;
		double d = (double)(long long)(b[j].ts_ns - a[i].ts_ns) / 1e3;
		if (fabs(d) > max_us || (n && p[n - 1].b.ts_ns == b[j].ts_ns)) continue;
		p[n].a = a[i]; p[n].b = b[j]; p[n++].d = d;
	}
	for (unsigned i = n > want ? n - want : 0; i < n; i++)
		fprintf(f, "pair id%d=%u id%d=%u ts%d_ns=%llu ts%d_ns=%llu dt_us=%.1f\n", C[0].c->vir, p[i].a.id, C[1].c->vir, p[i].b.id,
			C[0].c->vir, (unsigned long long)p[i].a.ts_ns, C[1].c->vir, (unsigned long long)p[i].b.ts_ns, p[i].d);
}

/* ---------------------------------------------------------------- get / set */
static int onoff(const char *v, int *o)
{
	if (!strcmp(v, "on") || !strcmp(v, "1") || !strcmp(v, "true")) return *o = 1, 0;
	if (!strcmp(v, "off") || !strcmp(v, "0") || !strcmp(v, "false")) return *o = 0, 0;
	return -1;
}

static void get(FILE *f, const char *name, struct cam *only, int *hits)
{
#define G(n) (!name || !strcmp(name, n))
#define P(...) do { fprintf(f, __VA_ARGS__); ++*hits; } while (0)
	for (int i = 0; i < ncam; i++) {
		struct cam *c = &C[i];
		int lo = 0, hi = 0, v = c->c->vir;
		if (only && c != only) continue;
		if (G("exposure")) { sensor_range(c, V4L2_CID_EXPOSURE, &lo, &hi); P("exposure cam=%d value=%d min=%d max=%d\n", v, sensor_get(c, V4L2_CID_EXPOSURE), lo, hi); }
		if (G("gain")) { sensor_range(c, V4L2_CID_ANALOGUE_GAIN, &lo, &hi); P("gain cam=%d value=%d min=%d max=%d\n", v, sensor_get(c, V4L2_CID_ANALOGUE_GAIN), lo, hi); }
		if (G("vblank")) { sensor_range(c, V4L2_CID_VBLANK, &lo, &hi); P("vblank cam=%d value=%d min=%d max=%d\n", v, sensor_get(c, V4L2_CID_VBLANK), lo, hi); }
		if (G("fps")) P("fps cam=%d value=%.2f\n", v, c->fps);
		if (G("trigger")) P("trigger cam=%d value=%s supported=%d\n", v, c->trig_ctrl && sensor_get(c, c->trig_ctrl) == 1 ? "external" : "internal", !!c->trig_ctrl);
		if (G("awb")) P("awb cam=%d value=%s gains=%.3f,%.3f,%.3f\n", v, O.awb ? "on" : "off", c->awb[0], c->awb[1], c->awb[2]);
	}
	if (G("ae")) P("ae value=%s\n", O.ae ? "on" : "off");
	if (G("ae_target")) P("ae_target value=%.0f\n", O.ae_target);
	if (G("ae_max_exposure")) P("ae_max_exposure value=%d\n", O.ae_max_exp);
	if (G("ae_max_gain")) P("ae_max_gain value=%d\n", O.ae_max_gain);
	if (G("sync_exposure")) P("sync_exposure value=%s\n", O.sync ? "on" : "off");
	if (G("blc")) P("blc value=%d\n", Q.blc_en ? Q.blc[1] : 0);
	if (G("gamma")) P("gamma value=%s\n", Q.gamma_en ? "on" : "off");
#undef G
#undef P
}

/* NULL or what is wrong */
static const char *set(const char *name, const char *val, struct cam *only)
{
	char *e; int b, r = 0;
	double v = strtod(val, &e);
	int isnum = e != val && !*e && isfinite(v) && fabs(v) < 1e9;
	const int exp = !strcmp(name, "exposure"), gain = !strcmp(name, "gain"), vbl = !strcmp(name, "vblank");

	if (exp || gain || vbl) {
		__u32 id = exp ? V4L2_CID_EXPOSURE : gain ? V4L2_CID_ANALOGUE_GAIN : V4L2_CID_VBLANK;
		if (!isnum) return "expected a number";
		if (O.ae && !vbl) return "AE is on; set ae off first";
		for (int i = 0; i < ncam; i++) {
			struct cam *c = &C[i]; int lo, hi;
			if (only && c != only) continue;
			if (sensor_range(c, id, &lo, &hi)) return "the sensor has no such control";
			if (v < lo || v > hi) return "out of range (see get)";
			if (vbl) { r |= sensor_set_fps(c, c->vts_ref * c->fps_ref / (c->h + v)); continue; }
			r |= sensor_apply(c, id, v, name);
			if (O.sync) break;
		}
		return r ? strerror(errno) : NULL;
	}
	if (!strcmp(name, "fps")) {
		if (!isnum || v < 1 || v > 1000) return "expected 1..1000";
		for (int i = 0; i < ncam; i++) if (!only || only == &C[i]) r |= sensor_set_fps(&C[i], v);
		return r ? strerror(errno) : NULL;
	}
	if (!strcmp(name, "trigger")) {
		int ext = !strcmp(val, "external");
		if (!ext && strcmp(val, "internal")) return "expected internal or external";
		for (int i = 0; i < ncam; i++) if (sensor_trigger(&C[i], ext)) return "this sensor driver has no trigger control";
		O.trigger = ext;
		return NULL;
	}
	if (!strcmp(name, "ae") || !strcmp(name, "awb")) {
		if (onoff(val, &b)) return "expected on or off";
		if (b && O.mode == MODE_ONLINE) return "not possible in --mode online";
		if (name[1] == 'e') { for (int i = 0; i < ncam; i++) C[i].ae_conv = 0; O.ae = b; return NULL; }
		int colour = 0;
		for (int i = 0; i < ncam; i++) colour |= C[i].f->bayer >= 0;
		if (b && !colour) return "grey sensor, nothing to balance";
		O.awb = b;
		params_changed();
		return NULL;
	}
	if (!strcmp(name, "sync_exposure")) {
		if (onoff(val, &b)) return "expected on or off";
		if (b) sensor_sync(1);
		O.sync = b;
		return NULL;
	}
	if (!strcmp(name, "ae_target")) { if (!isnum || v < 1 || v > 250) return "expected 1..250"; O.ae_target = v; return NULL; }
	if (!strcmp(name, "ae_max_exposure")) { if (!isnum || v < 0) return "expected a number, 0 = sensor limit"; O.ae_max_exp = v; return NULL; }
	if (!strcmp(name, "ae_max_gain")) { if (!isnum || v < 0) return "expected a number, 0 = sensor limit"; O.ae_max_gain = v; return NULL; }
	if (!strcmp(name, "blc")) {
		if (!isnum || v < 0 || v > 4095) return "expected 0..4095";
		O.blc = v;
		pthread_mutex_lock(&iq_lk); iq_overrides(&Q); pthread_mutex_unlock(&iq_lk);
		params_changed();
		return NULL;
	}
	if (!strcmp(name, "gamma")) {
		if (onoff(val, &b)) return "expected on or off";
		O.gamma = b;
		pthread_mutex_lock(&iq_lk); Q.gamma_en = b; pthread_mutex_unlock(&iq_lk);
		params_changed();
		return NULL;
	}
	return "unknown name";
}

/* ---------------------------------------------------------------- commands */
static void command(struct client *cl, char *line, FILE *f)
{
	char *a[6] = { 0 }, *sp, msg[512];
	int n = 0;
	for (char *t = strtok_r(line, " \t\r", &sp); t && n < 6; t = strtok_r(NULL, " \t\r", &sp)) a[n++] = t;
	if (!n) return;
#define CMD(s) !strcmp(a[0], s)
#define CAMARG(k) struct cam *c = NULL; if (a[k] && !(c = cam_by_vir(a[k]))) { fprintf(f, "ERR no camera %s\n", a[k]); return; }
	if (CMD("ping")) ;
	else if (CMD("help")) fputs(HELP, f);
	else if (CMD("health")) { if (health(f)) { fputs("ERR failed\n", f); return; } }
	else if (CMD("stats")) stats(f, a[1] && !strcmp(a[1], "json"));
	else if (CMD("cams")) { for (int i = 0; i < ncam; i++) topo_print(f, C[i].c, 1); }
	else if (CMD("get")) {
		CAMARG(2) int hits = 0;
		get(f, a[1], c, &hits);
		if (!hits) { fputs("ERR unknown name\n", f); return; }
	}
	else if (CMD("set")) {
		if (n < 3) { fputs("ERR usage: set NAME VALUE [CAM]\n", f); return; }
		CAMARG(3)
		const char *bad = set(a[1], a[2], c);
		if (bad) { fprintf(f, "ERR %s\n", bad); return; }
		logc(c, "control: set %s %s", a[1], a[2]);
	}
	else if (CMD("frames")) {
		CAMARG(2)
		unsigned want = a[1] ? strtoul(a[1], NULL, 10) : 10;
		for (int i = 0; i < ncam; i++) {
			struct frec r[NREC];
			if (c && c != &C[i]) continue;
			unsigned k = copy_recs(&C[i], r, NULL);
			for (unsigned j = k > want ? k - want : 0; j < k; j++) frame_line(f, &C[i], &r[j]);
		}
	}
	else if (CMD("pairs")) {
		if (ncam < 2) { fputs("ERR needs two cameras\n", f); return; }
		pairs(f, a[1] ? strtoul(a[1], NULL, 10) : 10);
	}
	else if (CMD("subscribe")) {
		if (!cl->sub) { cl->sub = 1; __atomic_add_fetch(&g_subs, 1, __ATOMIC_RELAXED); }
		for (int i = 0; i < ncam; i++) { pthread_mutex_lock(&C[i].lk); cl->seen[i] = C[i].nrec; pthread_mutex_unlock(&C[i].lk); }
	}
	else if (CMD("unsubscribe")) { if (cl->sub) { cl->sub = 0; __atomic_sub_fetch(&g_subs, 1, __ATOMIC_RELAXED); } }
	else if (CMD("params")) { pthread_mutex_lock(&iq_lk); iq_dump(f, &Q); pthread_mutex_unlock(&iq_lk); }
	else if (CMD("reload")) {
		struct iq q;
		if (!O.iq) { fputs("ERR started without --iq\n", f); return; }
		iq_defaults(&q);
		if (iq_load(O.iq, &q, C[0].w, C[0].h, sensor_get(&C[0], V4L2_CID_ANALOGUE_GAIN), O.iq_force, msg, sizeof(msg))) { fprintf(f, "ERR %s\n", msg); return; }
		iq_overrides(&q);
		pthread_mutex_lock(&iq_lk); Q = q; pthread_mutex_unlock(&iq_lk);
		params_changed();
		logc(NULL, "%s", msg);
		fprintf(f, "%s\n", msg);
	}
	else if (CMD("reset")) {
		CAMARG(2)
		int cap = a[1] && !strcmp(a[1], "capture");
		if (!cap && (!a[1] || strcmp(a[1], "readback"))) { fputs("ERR usage: reset capture|readback [CAM]\n", f); return; }
		if (O.mode != MODE_READBACK) { fputs("ERR only in readback mode\n", f); return; }
		unsigned m = 0;
		for (int i = 0; i < ncam; i++) if ((!c || c == &C[i]) && C[i].streaming) m |= 1u << i;
		if (!m) { fputs("ERR not streaming\n", f); return; }
		__atomic_fetch_or(cap ? &g_kick : &g_kick_rd, m, __ATOMIC_RELAXED);
	}
	else if (CMD("test")) {
		CAMARG(3)
		int ms = a[2] ? atoi(a[2]) : 0;
		if (!O.hooks) { fputs("ERR start the feeder with --test-hooks\n", f); return; }
		if (ms <= 0 || ms > 600000 || (strcmp(a[1], "stall-readback") && strcmp(a[1], "hang"))) { fputs("ERR usage: test stall-readback|hang MS [CAM]\n", f); return; }
		for (int i = 0; i < ncam; i++) {
			if (c && c != &C[i]) continue;
			if (a[1][0] == 'h') C[i].hang_ms = ms; else C[i].hold_trigger_until = now_ms() + ms;
		}
	}
	else { fputs("ERR unknown command, try help\n", f); return; }
	fputs("OK\n", f);
}

static void drop(struct client *cl)
{
	close(cl->fd);
	if (cl->sub) __atomic_sub_fetch(&g_subs, 1, __ATOMIC_RELAXED);
	cl->fd = -1; cl->sub = 0; cl->len = 0;
}

/* Never wait for a client: one that doesn't read its replies is dropped, a slow subscriber too. */
static void reply(struct client *cl, const char *b, size_t n)
{
	while (n) {
		ssize_t r = send(cl->fd, b, n, MSG_NOSIGNAL | MSG_DONTWAIT);
		if (r <= 0) { if (r < 0 && errno == EINTR) continue; drop(cl); return; }
		b += r; n -= r;
	}
}

static void serve(struct client *cl)
{
	ssize_t r = recv(cl->fd, cl->buf + cl->len, sizeof(cl->buf) - 1 - cl->len, MSG_DONTWAIT);
	if (r <= 0) { if (r == 0 || (errno != EAGAIN && errno != EINTR)) drop(cl); return; }
	cl->len += r;
	for (char *nl; cl->fd >= 0 && (nl = memchr(cl->buf, '\n', cl->len)); ) {
		char line[sizeof(cl->buf)], *out = NULL; size_t n = nl - cl->buf, on = 0;
		memcpy(line, cl->buf, n); line[n] = 0;
		cl->len -= n + 1;
		memmove(cl->buf, nl + 1, cl->len);
		FILE *f = open_memstream(&out, &on);
		if (!f) { drop(cl); return; }
		command(cl, line, f);
		fclose(f);
		reply(cl, out, on);
		free(out);
	}
	if (cl->fd >= 0 && cl->len == sizeof(cl->buf) - 1) { reply(cl, "ERR line too long\n", 18); cl->len = 0; }
}

static void push_frames(void)
{
	for (int k = 0; k < MAXCL; k++) {
		struct client *cl = &CL[k];
		if (cl->fd < 0 || !cl->sub) continue;
		char *out = NULL; size_t on = 0;
		FILE *f = open_memstream(&out, &on);
		if (!f) return;
		for (int i = 0; i < ncam; i++) {
			struct frec r[NREC]; unsigned total, n = copy_recs(&C[i], r, &total), neu = total - cl->seen[i];
			if (neu > n) neu = n;
			for (unsigned j = n - neu; j < n; j++) frame_line(f, &C[i], &r[j]);
			cl->seen[i] = total;
		}
		fclose(f);
		if (on) reply(cl, out, on);
		free(out);
	}
}

static void *ctrl_thread(void *arg)
{
	(void)arg;
	thr_register("control");
	while (!g_stop) {
		struct pollfd p[MAXCL + 2] = { { lfd, POLLIN, 0 }, { g_subfd, POLLIN, 0 } };
		for (int i = 0; i < MAXCL; i++) p[i + 2] = (struct pollfd){ CL[i].fd, POLLIN, 0 };
		thr_beat();
		if (poll(p, MAXCL + 2, 500) <= 0) continue;
		for (int i = 0; i < MAXCL; i++) if (CL[i].fd >= 0 && p[i + 2].revents) serve(&CL[i]);
		if (p[1].revents) {
			uint64_t junk;
			if (read(g_subfd, &junk, sizeof(junk)) == sizeof(junk)) push_frames();
		}
		if (p[0].revents) {
			int fd = accept4(lfd, NULL, NULL, SOCK_CLOEXEC | SOCK_NONBLOCK), i = 0;
			while (i < MAXCL && CL[i].fd >= 0) i++;
			if (fd >= 0 && i == MAXCL) close(fd);
			else if (fd >= 0) { memset(&CL[i], 0, sizeof(CL[i])); CL[i].fd = fd; }
		}
	}
	thr_done();
	return NULL;
}

static int sock_addr(const char *path, struct sockaddr_un *a)
{
	memset(a, 0, sizeof(*a));
	a->sun_family = AF_UNIX;
	if (strlen(path) >= sizeof(a->sun_path)) { fprintf(stderr, "socket path too long: %s\n", path); return -1; }
	strcpy(a->sun_path, path);
	return socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0);
}

int ctrl_start(const char *path)
{
	struct sockaddr_un a;
	struct stat st;
	for (int i = 0; i < MAXCL; i++) CL[i].fd = -1;
	if ((lfd = sock_addr(path, &a)) < 0) return -1;
	snprintf(spath, sizeof(spath), "%s", path);
	if (!strcmp(path, DEF_SOCK)) mkdir("/run/rk-rawrd-feeder", 0755);   /* systemd's RuntimeDirectory= does it otherwise */
	if (!lstat(path, &st)) {   /* left behind by a crash? only ever remove a socket nobody answers on */
		int t = socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0);
		if (!S_ISSOCK(st.st_mode) || !connect(t, (struct sockaddr *)&a, sizeof(a))) {
			flog(L_ERR, NULL, "%s: %s", path, S_ISSOCK(st.st_mode) ? "another feeder is listening there" : "exists and is not a socket");
			close(t);
			return -1;
		}
		close(t);
		unlink(path);
	}
	mode_t um = umask(0117);   /* srw-rw---- */
	int r = bind(lfd, (struct sockaddr *)&a, sizeof(a));
	umask(um);
	if (r || listen(lfd, 8)) { flog(L_ERR, NULL, "%s: %s", path, strerror(errno)); return -1; }
	struct group *g = getgrnam("video");   /* whoever may use the cameras may control them */
	if (g && chown(path, -1, g->gr_gid)) flog(L_WARN, NULL, "%s: can't give it to group video: %s", path, strerror(errno));
	if (pthread_create(&cth, NULL, ctrl_thread, NULL)) return -1;
	logc(NULL, "control socket %s", path);
	return 0;
}

void ctrl_stop(void)
{
	if (cth) pthread_join(cth, NULL);
	if (cth && lfd >= 0) unlink(spath);
}

/* ---------------------------------------------------------------- client */
int ctl_main(int argc, char **argv)
{
	const char *path = DEF_SOCK;
	struct sockaddr_un a;
	char line[512] = "";
	if (argc >= 2 && !strcmp(argv[0], "-s")) { path = argv[1]; argc -= 2; argv += 2; }
	if (!argc) { fputs(HELP, stdout); return 2; }
	for (int i = 0; i < argc; i++) {
		size_t n = strlen(line);
		if (n + strlen(argv[i]) + 3 > sizeof(line)) { fprintf(stderr, "command too long\n"); return 2; }
		snprintf(line + n, sizeof(line) - n, "%s%s", i ? " " : "", argv[i]);
	}
	int sub = !strcmp(argv[0], "subscribe"), fd = sock_addr(path, &a);
	strcat(line, "\n");
	if (fd < 0 || connect(fd, (struct sockaddr *)&a, sizeof(a)) || send(fd, line, strlen(line), MSG_NOSIGNAL) < 0) {
		fprintf(stderr, "%s: %s\n", path, strerror(errno));
		return 2;
	}
	FILE *f = fdopen(fd, "r");
	char b[65536];
	setvbuf(stdout, NULL, _IOLBF, 0);
	while (f && fgets(b, sizeof(b), f)) {
		if (!strncmp(b, "ERR", 3)) { fputs(b, stderr); return 1; }
		if (!strcmp(b, "OK\n")) { if (sub) continue; return 0; }
		fputs(b, stdout);
	}
	return sub ? 0 : 2;
}
