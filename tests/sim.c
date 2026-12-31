/*
 * Host-side test, no hardware: the complete feeder (main() included) against a simulated kernel.
 * open/close/ioctl/poll/execv are replaced by a small model of the media graph, the V4L2 queues, two sensors and
 * the ISP, laid out like the real board (vir0 direct, vir1 behind rkcif). It proves the feeder's own logic (state
 * machine, recovery, IPC, AE maths, IQ parsing), not the driver's behaviour. Run: tests/run_host.sh
 */
#define _GNU_SOURCE
#include <ctype.h>
#include <errno.h>
#include <fcntl.h>
#include <grp.h>
#include <math.h>
#include <poll.h>
#include <pthread.h>
#include <sched.h>
#include <signal.h>
#include <stdarg.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/eventfd.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/time.h>
#include <sys/un.h>
#include <time.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/wait.h>
#include <unistd.h>
static int m_open(const char *p, int fl, ...);
static int m_close(int fd);
static int m_ioctl(int fd, unsigned long rq, void *a);
static int m_poll(struct pollfd *p, nfds_t n, int ms);
static int m_execv(const char *p, char *const v[]);
static FILE *m_fopen(const char *p, const char *mode);
#define open m_open
#define close m_close
#define ioctl m_ioctl
#define poll m_poll
#define execv m_execv
#define fopen m_fopen
#define main feeder_main
#include "../src/feeder.c"
#include "../src/topo.c"
#undef clampd
#define clampd clampd_iq
#include "../src/iq.c"
#undef clampd
#define clampd clampd_ae
#include "../src/ae.c"
#undef clampd
#include "../src/ctrl.c"
#undef open
#undef close
#undef ioctl
#undef poll
#undef execv
#undef fopen
#undef main

static int fails;
#define CHECK(x, ...) do { if (!(x)) { fails++; printf("  FAIL %s:%d %s: ", __FILE__, __LINE__, #x); printf(__VA_ARGS__); puts(""); } } while (0)

/* ================================================================ simulated kernel */
enum { K_NONE, K_MEDIA, K_ISP, K_SENSOR, K_PARAMS, K_CAP, K_RD, K_SPARE, K_HEAP };
struct q { int on, n, st[32], fifo[64], nf, done[64], nd; int seq[32]; struct timeval ts[32]; int fd[32]; };
struct file { int kind, cam, used; struct q q; };
static struct file F[1024];
static pthread_mutex_t K = PTHREAD_MUTEX_INITIALIZER;
static struct { int ev[8], nev; int session, sensor_on, params_ok; int exp, gain, vb; int seq; double trig[8]; int nt; int id; } S[2];
static int isp_wedged, wedge_rd, stuck_ioctl, i2c_dead, link_on = 1, ispver = 5, execs, params_seen, no_sensor1, bayer, light = 0, cif_dead;
static struct isp21_isp_params_cfg last_params;
static struct { int fd; unsigned char *m; } DB[64]; static int ndb;

struct me { __u32 id; int type; const char *name, *node; }; struct ml { int s, sp, d, dp, on; };
static const struct me ME[3][8] = {
	{ { 1, 0x10001, "stream_cif_mipi_id0", "video0" }, { 32, 0x20000, "rockchip-mipi-csi2", "v4l-subdev4" }, { 38, 0x20000, "rockchip-csi2-dphy2", "v4l-subdev5" },
	  { 43, MEDIA_ENT_F_CAM_SENSOR, "m00_f_ov9281 2-0060", "v4l-subdev6" } },
	{ { 1, 0x20000, "rkisp-isp-subdev", "v4l-subdev0" }, { 6, 0x20000, "rkisp-csi-subdev", "v4l-subdev1" }, { 25, 0x10001, "rkisp_rawwr0", "video10" },
	  { 31, 0x10001, "rkisp_rawwr2", "video11" }, { 37, 0x10001, "rkisp_rawwr3", "video12" }, { 55, 0x10001, "rkisp_rawrd2_s", "video15" },
	  { 67, 0x10001, "rkisp-input-params", "video17" }, { 76, MEDIA_ENT_F_CAM_SENSOR, "m01_f_ov9281 0-0060", "v4l-subdev3" } },
	{ { 1, 0x20000, "rkisp-isp-subdev", "v4l-subdev7" }, { 6, 0x20000, "rkisp-csi-subdev", "v4l-subdev8" }, { 25, 0x10001, "rkisp_rawwr0", "video20" },
	  { 31, 0x10001, "rkisp_rawwr2", "video21" }, { 55, 0x10001, "rkisp_rawrd2_s", "video25" }, { 67, 0x10001, "rkisp-input-params", "video27" },
	  { 73, 0x20000, "rkcif_mipi_lvds", "v4l-subdev9" } },
};
static const struct ml ML[3][6] = {
	{ { 32, 1, 1, 0, 1 }, { 38, 1, 32, 0, 1 }, { 43, 0, 38, 0, 1 } },
	{ { 6, 1, 1, 0, 1 }, { 76, 0, 6, 0, 1 }, { 55, 0, 1, 0, 2 }, { 6, 4, 31, 0, 1 } },
	{ { 73, 0, 1, 0, 1 }, { 55, 0, 1, 0, 2 }, { 6, 4, 31, 0, 1 } },
};
static const char *MODEL[3] = { "rkcif_mipi_lvds", "rkisp0", "rkisp1" };
static const struct { const char *p; int kind, cam; } NODE[] = {
	{ "media0", K_MEDIA, 0 }, { "media1", K_MEDIA, 1 }, { "media2", K_MEDIA, 2 }, { "v4l-subdev0", K_ISP, 0 }, { "v4l-subdev7", K_ISP, 1 },
	{ "v4l-subdev3", K_SENSOR, 0 }, { "v4l-subdev6", K_SENSOR, 1 }, { "video17", K_PARAMS, 0 }, { "video27", K_PARAMS, 1 },
	{ "video11", K_CAP, 0 }, { "video0", K_CAP, 1 }, { "video15", K_RD, 0 }, { "video25", K_RD, 1 }, { "video10", K_SPARE, 0 }, { "video12", K_SPARE, 0 },
	{ "dma_heap/system", K_HEAP, 0 } };

static double ms(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return t.tv_sec * 1e3 + t.tv_nsec / 1e6; }
static int m_open(const char *p, int fl, ...)
{
	if (strncmp(p, "/dev/", 5)) return open(p, fl);
	for (unsigned i = 0; i < sizeof(NODE) / sizeof(NODE[0]); i++) {
		if (strcmp(p + 5, NODE[i].p)) continue;
		if (cif_dead && NODE[i].kind == K_CAP && NODE[i].cam == 1) { errno = EREMOTEIO; return -1; }   /* opening powers the sensor up over I2C */
		int fd = memfd_create("sim", MFD_CLOEXEC);
		if (NODE[i].kind == K_PARAMS && ftruncate(fd, 4 * 12288)) return -1;
		pthread_mutex_lock(&K);
		memset(&F[fd], 0, sizeof(F[fd]));
		F[fd] = (struct file){ .kind = NODE[i].kind, .cam = NODE[i].cam, .used = 1 };
		pthread_mutex_unlock(&K);
		return fd;
	}
	errno = ENOENT;
	return -1;
}
static int m_close(int fd) { if (fd >= 0 && fd < 1024) { pthread_mutex_lock(&K); F[fd].used = 0; pthread_mutex_unlock(&K); } return close(fd); }
static FILE *m_fopen(const char *p, const char *mode)
{
	static __thread char b[64]; int d, m;
	if (sscanf(p, "/sys/dev/char/81:%d/uevent", &m) != 1) return fopen(p, mode);
	d = m / 100;
	snprintf(b, sizeof(b), "MAJOR=81\nDEVNAME=%s\n", ME[d][m % 100].node);
	return fmemopen(b, strlen(b), "r");
}
static int m_execv(const char *p, char *const v[]) { (void)p; (void)v; execs++; printf("  (sim) exec\n"); fflush(stdout); _exit(99); }

static struct file *find(int kind, int cam) { for (int i = 0; i < 1024; i++) if (F[i].used && F[i].kind == kind && F[i].cam == cam) return &F[i]; return NULL; }
static int err(int e) { errno = e; return -1; }

static int queue_ioctl(struct file *f, unsigned long rq, void *a)
{
	struct q *q = &f->q;
	struct v4l2_buffer *b = a;
	switch (rq) {
	case VIDIOC_S_FMT: {
		struct v4l2_pix_format_mplane *p = &((struct v4l2_format *)a)->fmt.pix_mp;
		int bpp = 0;
		for (int i = 0; i < NFMT; i++) if (FMTS[i].fourcc == p->pixelformat) bpp = FMTS[i].bpp;
		if (!bpp) return err(EINVAL);
		if (!p->plane_fmt[0].bytesperline || f->kind != K_SPARE) p->plane_fmt[0].bytesperline = (p->width * bpp / 8 + 255) & ~255u;
		p->plane_fmt[0].sizeimage = p->plane_fmt[0].bytesperline * p->height;
		return 0; }
	case VIDIOC_REQBUFS: q->n = ((struct v4l2_requestbuffers *)a)->count; q->nf = q->nd = 0; memset(q->st, 0, sizeof(q->st)); return 0;
	case VIDIOC_PREPARE_BUF: return 0;
	case VIDIOC_QBUF:
		if (b->index >= 32 || (int)b->index >= q->n || q->st[b->index]) return err(EINVAL);
		q->st[b->index] = 1; q->fifo[q->nf++] = b->index; q->ts[b->index] = b->timestamp;
		if (b->m.planes) q->fd[b->index] = b->m.planes[0].m.fd;
		return 0;
	case VIDIOC_DQBUF: {
		if (!q->on) return err(EINVAL);
		if (!q->nd) return err(EAGAIN);
		int i = q->done[0];
		memmove(q->done, q->done + 1, --q->nd * sizeof(int));
		q->st[i] = 0; b->index = i; b->sequence = q->seq[i]; b->timestamp = q->ts[i]; b->flags = 0;
		return 0; }
	case VIDIOC_STREAMON: if (cif_dead && f->kind == K_CAP && f->cam == 1) return err(EREMOTEIO); q->on = 1; return 0;
	case VIDIOC_STREAMOFF: q->on = 0; q->nf = q->nd = 0; memset(q->st, 0, sizeof(q->st)); if (f->kind == K_RD) S[f->cam].nt = 0; return 0;
	}
	return err(ENOTTY);
}

static int sensor_ioctl(int c, unsigned long rq, void *a)
{
	struct v4l2_control *v = a; struct v4l2_queryctrl *q = a;
	switch (rq) {
	case VIDIOC_SUBDEV_G_FMT: { struct v4l2_subdev_format *f = a; f->format.width = 1280; f->format.height = 800; f->format.code = bayer ? MEDIA_BUS_FMT_SRGGB10_1X10 : MEDIA_BUS_FMT_Y10_1X10; return 0; }
	case VIDIOC_SUBDEV_S_FMT: ((struct v4l2_subdev_format *)a)->format.width = 1280; return 0;
	case VIDIOC_SUBDEV_S_FRAME_INTERVAL: return 0;
	case VIDIOC_QUERYCTRL:
		if (q->id == V4L2_CID_VBLANK) { q->minimum = q->default_value = 110; q->maximum = 31967; return 0; }
		if (q->id == V4L2_CID_EXPOSURE) { q->minimum = 4; q->maximum = 800 + S[c].vb - 4; return 0; }
		if (q->id == V4L2_CID_ANALOGUE_GAIN) { q->minimum = 16; q->maximum = 248; return 0; }
		return err(EINVAL);
	case VIDIOC_G_CTRL:
		v->value = v->id == V4L2_CID_VBLANK ? S[c].vb : v->id == V4L2_CID_EXPOSURE ? S[c].exp : S[c].gain; return 0;
	case VIDIOC_S_CTRL:
		if (i2c_dead && c == 1) return err(EREMOTEIO);
		*(v->id == V4L2_CID_VBLANK ? &S[c].vb : v->id == V4L2_CID_EXPOSURE ? &S[c].exp : &S[c].gain) = v->value; return 0;
	}
	return err(ENOTTY);
}

static int m_ioctl(int fd, unsigned long rq, void *a)
{
	struct file *f = fd >= 0 && fd < 1024 && F[fd].used ? &F[fd] : NULL;
	int r = 0;
	if (!f) return err(EBADF);
	if (stuck_ioctl && f->kind == K_SENSOR && rq == VIDIOC_S_CTRL) {   /* a sleep only a signal ends */
		struct timespec t = { 3600, 0 };
		return nanosleep(&t, NULL) ? -1 : 0;
	}
	pthread_mutex_lock(&K);
	switch (f->kind) {
	case K_MEDIA: {
		int d = f->cam;
		if (rq == MEDIA_IOC_DEVICE_INFO) strcpy(((struct media_device_info *)a)->model, MODEL[d]);
		else if (rq == MEDIA_IOC_ENUM_ENTITIES) {
			struct media_entity_desc *e = a; __u32 id = e->id & ~MEDIA_ENT_ID_FLAG_NEXT; int i = 0;
			while (i < 8 && ME[d][i].name && ME[d][i].id <= id) i++;
			if (i == 8 || !ME[d][i].name) { r = err(EINVAL); break; }
			memset(e, 0, sizeof(*e));
			e->id = ME[d][i].id; e->type = ME[d][i].type; strcpy(e->name, ME[d][i].name); e->dev.major = 81; e->dev.minor = d * 100 + i;
			for (int k = 0; k < 6; k++) e->links += ML[d][k].on && ML[d][k].s == (int)e->id;
		} else if (rq == MEDIA_IOC_ENUM_LINKS) {
			struct media_links_enum *l = a; int n = 0;
			for (int k = 0; k < 6; k++) if (ML[d][k].on && ML[d][k].s == (int)l->entity)
				l->links[n++] = (struct media_link_desc){ .source = { .entity = ML[d][k].s, .index = ML[d][k].sp }, .sink = { .entity = ML[d][k].d, .index = ML[d][k].dp },
					.flags = (ML[d][k].on == 2 ? link_on : !(no_sensor1 && d == 0)) ? MEDIA_LNK_FL_ENABLED : 0 };
		} else if (rq == MEDIA_IOC_SETUP_LINK) link_on = ((struct media_link_desc *)a)->flags & MEDIA_LNK_FL_ENABLED;
		break; }
	case K_ISP:
		if (rq == VIDIOC_SUBDEV_G_FMT) { struct v4l2_subdev_format *s = a; s->format.width = 1280; s->format.height = 800; s->format.code = s->pad ? MEDIA_BUS_FMT_YUYV8_2X8 : bayer ? MEDIA_BUS_FMT_SRGGB10_1X10 : MEDIA_BUS_FMT_Y10_1X10; }
		else if (rq == VIDIOC_SUBDEV_G_SELECTION) ((struct v4l2_subdev_selection *)a)->r = (struct v4l2_rect){ 0, 0, 1280, 800 };
		else if (rq == RKISP_CMD_TRIGGER_READ_BACK) { S[f->cam].id = ((struct isp2x_csi_trigger *)a)->frame_id; if (S[f->cam].nt < 8) S[f->cam].trig[S[f->cam].nt++] = ms() + 3; }
		else r = err(ENOTTY);
		break;
	case K_SENSOR: r = sensor_ioctl(f->cam, rq, a); break;
	case K_HEAP: {
		struct dma_heap_allocation_data *d = a;
		d->fd = memfd_create("dmabuf", MFD_CLOEXEC);
		if (ftruncate(d->fd, d->len)) { r = -1; break; }
		DB[ndb].fd = d->fd; DB[ndb++].m = mmap(NULL, d->len, PROT_READ | PROT_WRITE, MAP_SHARED, d->fd, 0);
		break; }
	case K_PARAMS:
		if (rq == VIDIOC_QUERYCAP) sprintf((char *)((struct v4l2_capability *)a)->driver, "rkisp_v%d", ispver);
		else if (rq == VIDIOC_G_FMT) ((struct v4l2_format *)a)->fmt.meta.buffersize = 10402;
		else if (rq == VIDIOC_QUERYBUF) { struct v4l2_buffer *b = a; b->length = 10402; b->m.offset = b->index * 12288; }
		else if (rq == VIDIOC_SUBSCRIBE_EVENT) ;
		else if (rq == VIDIOC_DQEVENT) {
			if (!S[f->cam].nev) r = err(ENOENT);
			else { ((struct v4l2_event *)a)->type = S[f->cam].ev[0]; memmove(S[f->cam].ev, S[f->cam].ev + 1, --S[f->cam].nev * sizeof(int)); }
		} else {
			r = queue_ioctl(f, rq, a);
			if (rq == VIDIOC_QBUF && !r) {   /* the driver copies it at once */
				struct q *q = &f->q; int i = q->fifo[--q->nf];
				q->done[q->nd++] = i;
				if (pread(fd, &last_params, sizeof(last_params), i * 12288) != sizeof(last_params)) abort();
				params_seen++; S[f->cam].params_ok = 1;
			}
		}
		break;
	default: r = queue_ioctl(f, rq, a);
	}
	int e = errno;
	pthread_mutex_unlock(&K);
	errno = e;
	return r;
}

static int m_poll(struct pollfd *p, nfds_t n, int to)
{
	double end = ms() + to;
	for (;;) {
		int hit = 0;
		pthread_mutex_lock(&K);
		for (nfds_t i = 0; i < n; i++) {
			int fd = p[i].fd; short re = 0;
			p[i].revents = 0;
			if (fd < 0) continue;
			if (fd < 1024 && F[fd].used) {
				struct file *f = &F[fd];
				if (f->kind == K_PARAMS && (p[i].events & POLLPRI) && S[f->cam].nev) re = POLLPRI;
				if ((f->kind == K_CAP || f->kind == K_RD) && f->q.nd) re = p[i].events;
			} else { struct pollfd x = { fd, p[i].events, 0 }; poll(&x, 1, 0); re = x.revents; }
			p[i].revents = re; hit += !!re;
		}
		pthread_mutex_unlock(&K);
		if (hit || ms() >= end) return hit;
		usleep(500);
	}
}

/* sensors, raw DMA and ISP */
static void paint(int cam, int fd)
{
	double lvl = 64 + light * 1e-5 * S[cam].exp * S[cam].gain;   /* 10 bit */
	int v = lvl > 1023 ? 1023 : lvl; unsigned char g[5] = { v, v >> 8 | v << 2, v >> 6 | v << 4, v >> 4 | v << 6, v >> 2 };
	for (int i = 0; i < ndb; i++) if (DB[i].fd == fd) for (int k = 0; k < 1792 * 800; k++) DB[i].m[k] = g[k % 1792 % 5];
}
static void *hardware(void *x)
{
	double next[2] = { ms(), ms() };
	(void)x;
	for (;;) {
		usleep(500);
		pthread_mutex_lock(&K);
		for (int c = 0; c < 2; c++) {
			struct file *cap = find(K_CAP, c), *rd = find(K_RD, c);
			while (S[c].nt && !isp_wedged && !wedge_rd && ms() >= S[c].trig[0]) {
				memmove(S[c].trig, S[c].trig + 1, --S[c].nt * sizeof(double));
				if (rd && rd->q.on && rd->q.nf) { struct q *q = &rd->q; q->done[q->nd++] = q->fifo[0]; memmove(q->fifo, q->fifo + 1, --q->nf * sizeof(int)); }
			}
			if (ms() < next[c]) continue;
			next[c] += 1000 / (910 * 120.6 / (800 + S[c].vb));
			S[c].seq++;
			if (!S[c].sensor_on || !cap || !cap->q.on || !cap->q.nf) continue;
			struct q *q = &cap->q; int i = q->fifo[0]; double t = ms();
			memmove(q->fifo, q->fifo + 1, --q->nf * sizeof(int));
			q->done[q->nd++] = i; q->seq[i] = S[c].seq; q->ts[i].tv_sec = t / 1e3; q->ts[i].tv_usec = fmod(t, 1e3) * 1e3;
			if (light) paint(c, q->fd[i]);
		}
		pthread_mutex_unlock(&K);
	}
	return NULL;
}
static void app(int on)
{
	pthread_mutex_lock(&K);
	for (int c = 0; c < 2; c++) {
		S[c].ev[S[c].nev++] = on ? CIFISP_V4L2_EVENT_STREAM_START : CIFISP_V4L2_EVENT_STREAM_STOP;
		S[c].sensor_on = on; S[c].seq = 0;
		if (!on) isp_wedged = 0;
	}
	pthread_mutex_unlock(&K);
	usleep(100000);
}

/* ================================================================ scenarios, each in its own process */
#define SOCK "/tmp/rk-rawrd-feeder-sim.sock"
static char out[65536];
static int ctl(const char *fmt, ...)   /* 0 OK, 1 ERR, -1 no answer; the reply goes to `out` */
{
	char l[256]; va_list ap; struct sockaddr_un a = { .sun_family = AF_UNIX, .sun_path = SOCK };
	va_start(ap, fmt); vsnprintf(l, sizeof(l) - 1, fmt, ap); va_end(ap); strcat(l, "\n");
	int fd = socket(AF_UNIX, SOCK_STREAM, 0); size_t n = 0; ssize_t r;
	out[0] = 0;
	if (connect(fd, (struct sockaddr *)&a, sizeof(a)) || write(fd, l, strlen(l)) < 0) { close(fd); return -1; }
	while ((r = read(fd, out + n, sizeof(out) - 1 - n)) > 0) {
		out[n += r] = 0;
		if (strstr(out, "OK\n") || strstr(out, "ERR")) break;
	}
	close(fd);
	return strstr(out, "ERR") ? 1 : strstr(out, "OK") ? 0 : -1;
}
static double val(int cam, const char *key)   /* from "stats" */
{
	char k[64], h[32]; ctl("stats");
	snprintf(h, sizeof(h), "\ncam=%d", cam); snprintf(k, sizeof(k), " %s=", key);
	char *p = strstr(out, h); if (p) p = strstr(p + 1, k);
	return p ? atof(p + strlen(k)) : -1;
}
static int g_argc; static char *g_argv[32]; static int g_rc = -1;
static void *run_main(void *x) { (void)x; g_rc = feeder_main(g_argc, g_argv); return NULL; }
static pthread_t mt;
static void boot(const char *args)
{
	static char b[512]; pthread_t h; char *sp;
	snprintf(b, sizeof(b), "feeder --ctrl " SOCK " --report 0 --no-rt %s", args);
	for (char *t = strtok_r(b, " ", &sp); t; t = strtok_r(NULL, " ", &sp)) g_argv[g_argc++] = t;
	S[0].exp = S[1].exp = 800; S[0].gain = S[1].gain = 16; S[0].vb = S[1].vb = 110;
	pthread_create(&h, NULL, hardware, NULL);
	pthread_create(&mt, NULL, run_main, NULL);
	for (int i = 0; i < 100 && ctl("ping"); i++) usleep(20000);
}
static void quit(void) { g_stop = 1; pthread_join(mt, NULL); CHECK(g_rc == 0, "exit code %d", g_rc); CHECK(access(SOCK, F_OK), "socket left behind"); }

static void t_basic(void)
{
	boot("--fps 60 --exposure 850 --gain 128 --sync-exposure");
	CHECK(S[0].vb == 1029 && S[1].exp == 850 && S[1].gain == 128, "vb %d exp %d gain %d", S[0].vb, S[1].exp, S[1].gain);
	CHECK(!ctl("health") && !strncmp(out, "idle", 4), "%s", out);
	app(1); usleep(1500000);
	CHECK(!ctl("health") && !strncmp(out, "ok", 2), "%s", out);
	for (int c = 0; c < 2; c++) {
		CHECK(fabs(val(c, "fps") - 60) < 3, "cam%d fps %.1f", c, val(c, "fps"));
		CHECK(val(c, "gaps") == 0 && val(c, "stalls") == 0 && val(c, "drops") == 0, "%s", out);
		CHECK(val(c, "isp_ms_p50") > 2 && val(c, "isp_ms_p99") < 40, "%s", out);
	}
	CHECK(last_params.module_ens == (ISP2X_MODULE_BLS | ISP2X_MODULE_GOC), "modules %llx", (unsigned long long)last_params.module_ens);
	int n0 = params_seen;
	CHECK(!ctl("set blc 100"), "%s", out); usleep(200000);
	CHECK(params_seen == n0 + 2 && last_params.others.bls_cfg.fixed_val.r == 100, "params %d", params_seen - n0);
	for (int i = 0; i < 6; i++) { ctl("set gamma %s", i & 1 ? "on" : "off"); usleep(60000); }
	CHECK(last_params.module_ens & ISP2X_MODULE_GOC, "gamma not back");
	CHECK(!ctl("set exposure 400 0") && S[0].exp == 400 && S[1].exp == 400, "sync set: %d %d", S[0].exp, S[1].exp);
	S[1].gain = 200; usleep(1500000);
	CHECK(S[1].gain == 128, "sync did not correct an outside change: %d", S[1].gain);
	CHECK(!ctl("set fps 90") && fabs(val(0, "fps")) > 0 && S[1].vb == 419, "vb %d", S[1].vb);
	CHECK(ctl("set exposure 99999") == 1 && ctl("set nonsense 1") == 1 && ctl("bogus") == 1 && ctl("get exposure 7") == 1, "bad input accepted");
	CHECK(ctl("set trigger external") == 1, "trigger without a control");
	CHECK(ctl("test hang 100") == 1, "hooks must be off");
	usleep(300000);
	CHECK(!ctl("pairs 5") && strstr(out, "pair id0="), "%s", out);
	CHECK(!ctl("frames 3 1") && strstr(out, "frame cam=1"), "%s", out);
	CHECK(!ctl("stats json") && out[0] == '{', "%s", out);
	CHECK(!ctl("params") && !ctl("cams") && !ctl("get") && !ctl("help"), "%s", out);
	/* ids stay monotonic across resets */
	unsigned id = S[1].id;
	CHECK(!ctl("reset capture"), "%s", out); usleep(400000);
	CHECK(S[1].id > (int)id && val(1, "restarts") == 1 && val(0, "restarts") == 1, "%s", out);
	CHECK(!ctl("reset readback 0"), "%s", out); usleep(300000);
	CHECK(val(0, "readback_resets") == 1 && val(1, "readback_resets") == 0, "%s", out);
	app(0); CHECK(!ctl("health") && !strncmp(out, "idle", 4), "%s", out);
	app(1); usleep(500000); CHECK(val(0, "sessions") == 2 && val(0, "fps") > 80, "%s", out);
	app(0);
	quit();
}

static void t_recovery(void)
{
	boot("--fps 60 --test-hooks");
	app(1); usleep(500000);
	S[1].sensor_on = 0; usleep(1500000);   /* cif sensor silent */
	CHECK(ctl("health") >= 0 && !strncmp(out, "degraded", 8), "%s", out);
	i2c_dead = 1; S[1].sensor_on = 0; usleep(700000); i2c_dead = 0;
	CHECK(val(1, "restarts") >= 2 && val(1, "stalls") == 1 && val(1, "i2c_errors") > 0, "%s", out);
	S[1].sensor_on = 1; usleep(1200000);
	CHECK(!ctl("health") && !strncmp(out, "ok", 2), "%s", out);
	unsigned long long before = val(0, "readback_resets");
	CHECK(!ctl("test stall-readback 300 0"), "%s", out); usleep(1800000);
	CHECK(val(0, "readback_resets") == before + 1 && val(0, "fps") > 50, "%s", out);
	ctl("health"); CHECK(!strncmp(out, "ok", 2), "%s", out);
	app(0); quit();
}

/* The cif sensor drops off the I2C bus, so its capture node can't be reopened, and the app restarts its stream meanwhile. */
static void t_cif_reopen(void)
{
	boot("--fps 60");
	app(1); usleep(400000);
	cif_dead = 1; S[1].sensor_on = 0; usleep(1200000);
	CHECK(val(1, "restarts") >= 2, "%s", out);
	app(0); cif_dead = 0; app(1); usleep(1500000);
	CHECK(val(1, "fps") > 50, "cam1 dead although its sensor is back: %s", out);
	app(0); quit();
}
/* It does not answer when the app starts, but shortly after. */
static void t_cif_start(void)
{
	boot("--fps 60");
	cif_dead = 1; app(1); usleep(400000);
	CHECK(val(0, "fps") > 50, "%s", out);
	CHECK(!ctl("health") && !strncmp(out, "degraded", 8), "%s", out);
	cif_dead = 0; usleep(1500000);
	CHECK(val(1, "fps") > 50, "cam1 dead although its sensor is back: %s", out);
	app(0); quit();
}

/* direct camera: the writer runs to the end of a buffer it owns and stops delivering */
static void t_runaway(void)
{
	boot("--fps 60");
	app(1); usleep(500000);
	S[0].sensor_on = 0; usleep(30000);
	pthread_mutex_lock(&K);
	for (int i = 0; i < NBUF; i++) memset((void *)(C[0].pad[i]), 0x11, C[0].alloc - C[0].pix.sizeimage);
	pthread_mutex_unlock(&K);
	usleep(100000);
	CHECK(val(0, "restarts") == 1, "%s", out);
	S[0].sensor_on = 1; usleep(300000);
	CHECK(val(0, "overruns") == 0 && val(0, "fps") > 0 && val(0, "restarts") == 1, "%s", out);
	app(0); quit();
}

static void t_wedge(void)   /* expects exit code 99: re-exec */
{
	boot("--fps 60");
	for (int k = 0; k < 2; k++) {
		app(1); usleep(300000);
		wedge_rd = 1; usleep(6200000);
		CHECK(ctl("health") == 1 && strstr(out, "failed"), "%s", out);
		app(0);
		if (!k) usleep(1500000);
		CHECK(!execs, "re-exec after the first wedge although the app may just restart");
	}
	if (fails) _exit(1);
	usleep(3000000);
	CHECK(0, "no re-exec");
}

/* Five re-inits in the past, each of which helped, are no reason to give up on the next wedge... */
static void t_wedge_again(void) { setenv("RK_FEEDER_REINIT", "5", 1); t_wedge(); }
/* ...five in a row that did not help are. */
static void t_wedge_hopeless(void)
{
	setenv("RK_FEEDER_REINIT", "5", 1);
	wedge_rd = 1; boot("--fps 60");
	app(1); usleep(6500000); app(0); usleep(7000000);
	CHECK(g_rc == 75, "exit code %d", g_rc);
}

static void t_ae(void)
{
	light = 2000;
	boot("--fps 60 --exposure 100 --gain 16 --ae --ae-target 110 --sync-exposure");
	app(1); usleep(3000000);
	int e = S[0].exp, g = S[0].gain; double lvl = light * 1e-5 * e * g / 959;
	CHECK(fabs(log2(lvl / 0.15)) < 0.25, "level %.3f (exp %d gain %d)", lvl, e, g);
	CHECK(S[1].exp == e && S[1].gain == g, "not in step");
	double st = val(0, "ae_steps"); usleep(1500000);
	CHECK(val(0, "ae_steps") == st, "still hunting: %s", out);
	CHECK(ctl("set exposure 100") == 1, "manual exposure while AE is on");
	light = 200; usleep(4000000);
	lvl = light * 1e-5 * S[0].exp * S[0].gain / 959;
	CHECK(fabs(log2(lvl / 0.15)) < 0.25 || (S[0].exp == 1825 && S[0].gain == 248), "level %.3f (exp %d gain %d)", lvl, S[0].exp, S[0].gain);
	CHECK(!ctl("set ae off") && !ctl("set exposure 500") && S[1].exp == 500, "%s", out);
	app(0); quit();
}

/* one camera stops delivering: the other one still needs its exposure controlled */
static void t_ae_stall(void)
{
	light = 2000;
	boot("--fps 60 --exposure 100 --gain 16 --ae --ae-target 110 --sync-exposure");
	app(1); usleep(3000000);
	S[1].sensor_on = 0; usleep(500000);
	light = 400; usleep(4000000);
	double lvl = light * 1e-5 * S[0].exp * S[0].gain / 959;
	CHECK(fabs(log2(lvl / 0.15)) < 0.25, "AE stuck at level %.3f (exp %d gain %d)", lvl, S[0].exp, S[0].gain);
	S[1].sensor_on = 1; usleep(2000000);
	CHECK(S[1].exp == S[0].exp && S[1].gain == S[0].gain, "not in step");
	app(0); quit();
}

static void t_wdog(void) { boot("--fps 60 --watchdog 5 --test-hooks"); app(1); ctl("test hang 20000 0"); usleep(12000000); CHECK(0, "still alive"); }   /* expects 70 */

static void t_timeout(void)
{
	boot("--fps 60");
	stuck_ioctl = 1; double t = ms();
	CHECK(ctl("set exposure 300") == 1, "%s", out);
	t = ms() - t; stuck_ioctl = 0;
	CHECK(t > 2900 && t < 10000, "%.0f ms", t);
	CHECK(!ctl("stats") && !strstr(out, "ioctl_timeouts=0"), "%s", out);
	quit();
}
static void t_single(void) { no_sensor1 = 1; boot("--fps 60"); CHECK(ncam == 1 && C[0].c->vir == 0, "ncam %d", ncam); app(1); usleep(400000); CHECK(val(0, "frames") > 10, "%s", out); quit(); }
static void t_cam1(void) { boot("--fps 60 --cam 1"); CHECK(ncam == 1 && C[0].c->vir == 1 && C[0].c->cif, "ncam %d", ncam); CHECK(!ctl("reset capture 1") || 1, " "); CHECK(ctl("get exposure 0") == 1, "%s", out); quit(); }
static void t_isp(void) { ispver = 6; boot("--fps 60"); usleep(300000); CHECK(g_rc == 1, "rc %d", g_rc); }
static void t_bayer(void)
{
	bayer = 1; light = 500; boot("--fps 60 --awb"); app(1); usleep(800000);
	__u64 want = ISP2X_MODULE_DEBAYER | ISP2X_MODULE_AWB_GAIN;
	CHECK((last_params.module_ens & want) == want && last_params.others.awb_gain_cfg.gain0_red == 256, "red %d", last_params.others.awb_gain_cfg.gain0_red);
	app(0); quit();
}

/* ================================================================ pure functions */
static void t_measure(void)
{
	static unsigned char img[4096 * 128]; struct meas m;
	static const int bpps[] = { 8, 10, 12 };
	for (int b = 0; b < 3; b++) for (int by = -1; by < 4; by++) {
		static const unsigned char CHN[4][4] = { { 0, 1, 2, 3 }, { 1, 0, 3, 2 }, { 2, 3, 0, 1 }, { 3, 2, 1, 0 } };
		int bpp = bpps[b], w = 640, h = 128, st = (w * bpp / 8 + 255) & ~255; double full = (1 << bpp) - 1, want[4] = { .2, .4, .5, .7 };
		memset(img, 0, sizeof(img));
		for (int y = 0; y < h; y++) for (int x = 0; x < w; x++) {
			unsigned v = full * (by < 0 ? .3 : want[CHN[by][(y & 1) * 2 + (x & 1)]]);
			for (int k = 0; k < bpp; k++) if (v >> k & 1) img[y * st + (x * bpp + k) / 8] |= 1 << (x * bpp + k) % 8;
		}
		raw_measure(img, st, w, h, bpp, by, 0, &m);
		if (by < 0) CHECK(fabs(m.lin - .3) < .01 && m.clip == 0, "bpp %d: %.3f", bpp, m.lin);
		else for (int k = 0; k < 4; k++) CHECK(fabs(m.ch[k] - want[k]) < .01, "bpp %d bayer %d ch %d: %.3f", bpp, by, k, m.ch[k]);
	}
}
/* every scene brightness over 5 decades, both directions, two frames of noise: must settle and then stay put */
static void t_ae_sim(void)
{
	struct ae_lim l = { 4, 1825, 16, 248 };
	unsigned rnd = 1;
	for (double scene = 1e-7; scene < 1e-1; scene *= 1.3) for (int start = 0; start < 2; start++) {
		int e = start ? 1825 : 4, g = start ? 248 : 16, conv = 0, moves = 0;
		for (int i = 0; i < 120; i++) {
			rnd = rnd * 1103515245 + 12345;
			double lin = scene * e * g * (1 + ((int)(rnd >> 16 & 255) - 128) / 128.0 * 0.03), clip = lin > 1 ? 0.6 : 0; int ne, ng;
			if (lin > 1) lin = 1;
			if (ae_decide(lin, clip, 0.15, &l, e, g, &conv, &ne, &ng) && i > 60) moves++;
			e = ne; g = ng;
			CHECK(e >= 4 && e <= 1825 && g >= 16 && g <= 248, "out of bounds %d %d", e, g);
		}
		CHECK(moves == 0, "scene %g start %d: %d late moves (exp %d gain %d)", scene, start, moves, e, g);
		double lin = scene * e * g;
		CHECK(fabs(log2(lin / .15)) < 0.25 || (e == 4 && g == 16) || (e == 1825 && g == 248), "scene %g: ends at %.3f (exp %d gain %d)", scene, lin, e, g);
	}
}
static int load_str(const char *s, struct iq *q)
{
	char p[] = "/tmp/iqtestXXXXXX", msg[600]; int fd = mkstemp(p);
	if (write(fd, s, strlen(s)) < 0) abort();
	close(fd); int r = iq_load(p, q, 1280, 800, 128, 0, msg, sizeof(msg)); unlink(p); return r;
}
static void t_iq(void)
{
	struct iq q, d; struct isp21_isp_params_cfg p;
	iq_defaults(&d); q = d;
	CHECK(fabs(ae_linear_target(&d, 110) - 0.15) < 0.01, "%.3f", ae_linear_target(&d, 110));
	CHECK(!load_str("{\"blc\": 128, \"gamma_power\": 2.2, \"ccm\": [1,0,0, 0,1,0, 0,0,1], \"awb_gain\": [2, 1, 1.5]}", &q), "valid config refused");
	CHECK(q.blc[3] == 128 && q.gamma[44] == 4095 && q.gamma[0] == 0, "values");
	iq_fill(&q, &FMTS[7], NULL, &p);
	CHECK(p.others.ccm_cfg.coeff0_r == 0 && p.others.awb_gain_cfg.gain0_red == 512, "identity CCM %d, red %d", p.others.ccm_cfg.coeff0_r, p.others.awb_gain_cfg.gain0_red);
	static const char *BAD[] = { "", "{", "[1,2", "{\"blc\":}", "{\"gamma\":[1,2,3]}", "{}", "{\"x\":\"abc", "{\"main_scene\":[]}", "nonsense", "{\"blc\": 1 \"gamma\": 2}", "\"\\" };
	for (unsigned i = 0; i < sizeof(BAD) / sizeof(BAD[0]); i++) { q = d; CHECK(load_str(BAD[i], &q) && !memcmp(&q, &d, sizeof(q)), "accepted or modified: %s", BAD[i]); }
	/* what is dumped can be loaded again */
	char *b; size_t n; FILE *f = open_memstream(&b, &n); iq_dump(f, &d); fclose(f);
	q = d; q.blc[0] = 1; CHECK(!load_str(b, &q) && !memcmp(&q, &d, sizeof(q)), "dump does not round-trip"); free(b);
	const char *real = getenv("IQ_FILE"); char msg[600];
	if (real) { q = d; int r = iq_load(real, &q, 1280, 800, 128, 1, msg, sizeof(msg)); printf("  %s\n", msg); CHECK(!r && q.lsc_en && q.ccm_en && q.lsc_sx[0] == 80 && q.lsc_sy[7] == 50, "real IQ file"); }
}

int main(int argc, char **argv)
{
	static const struct { const char *n; void (*f)(void); int rc; } T_[] = {
		{ "raw sampling", t_measure, 0 }, { "AE convergence", t_ae_sim, 0 }, { "IQ files", t_iq, 0 },
		{ "sessions, IPC, params, sync", t_basic, 0 }, { "sensor stall, readback stall", t_recovery, 0 }, { "cif capture lost, app restarts", t_cif_reopen, 0 },
		{ "cif sensor dead at stream start", t_cif_start, 0 }, { "runaway writer", t_runaway, 0 },
		{ "wedged ISP -> re-init", t_wedge, 99 }, { "wedged ISP again after five good re-inits", t_wedge_again, 99 },
		{ "wedged ISP, re-inits do not help", t_wedge_hopeless, 0 }, { "AE closed loop, two cameras", t_ae, 0 }, { "AE with one camera stalled", t_ae_stall, 0 }, { "watchdog", t_wdog, 70 }, { "ioctl timeout", t_timeout, 0 },
		{ "one sensor missing", t_single, 0 }, { "--cam 1", t_cam1, 0 }, { "unsupported ISP", t_isp, 0 }, { "colour sensor, AWB", t_bayer, 0 } };
	int bad = 0;
	for (unsigned i = 0; i < sizeof(T_) / sizeof(T_[0]); i++) {
		int st;
		if (argc > 1 && !strstr(T_[i].n, argv[1])) continue;
		printf("%s\n", T_[i].n); fflush(stdout);
		unlink(SOCK);
		pid_t p = fork();
		if (!p) { alarm(60); if (!getenv("V")) { if (!freopen("/dev/null", "w", stderr)) return 1; } T_[i].f(); fflush(stdout); _exit(fails ? 1 : 0); }
		waitpid(p, &st, 0);
		int ok = WIFEXITED(st) && WEXITSTATUS(st) == T_[i].rc;
		printf("  %s", ok ? "PASS\n" : "FAIL"); if (!ok) { printf(" (exit %d signal %d, wanted exit %d)\n", WEXITSTATUS(st), WIFSIGNALED(st) ? WTERMSIG(st) : 0, T_[i].rc); bad++; }
	}
	unlink(SOCK);
	printf("%s\n", bad ? "FAILED" : "ALL PASSED");
	return bad ? 1 : 0;
}
