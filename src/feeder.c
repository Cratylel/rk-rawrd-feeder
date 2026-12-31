/*
 * rk-rawrd-feeder - minimal replacement for rkaiq_3A_server on Rockchip ISP_V21 (RK3566/RK3568).
 *
 * When sensors share the ISP, every path runs in "readback" mode:
 *
 *   sensor -> dphy -> csi -> rkisp_rawwr2 (DDR) -> [feeder] -> rkisp_rawrd2 -> ISP -> main/selfpath   ("direct")
 *   sensor -> dphy -> csi2 host -> rkcif (DDR)  -> [feeder] -> rkisp_rawrd2 -> ISP -> main/selfpath   ("cif")
 *
 * Per camera the feeder
 *   1. waits for the driver's STREAM_START event (sent when an app does STREAMON on main/selfpath),
 *   2. queues ONE static params buffer (the driver blocks the app's STREAMON until it arrives;
 *      registers are cached per virtual ISP, so nothing has to be re-sent per frame),
 *   3. moves every raw buffer: DQBUF capture -> QBUF rawrd2 (dma-buf, zero copy) ->
 *      RKISP_CMD_TRIGGER_READ_BACK, and hands it back to capture when the ISP is done with it,
 *   4. tears down on STREAM_STOP.
 * Exposure/gain/fps are plain sensor V4L2 controls and can be changed at any time by any process
 * (v4l2-ctl -d /dev/v4l-subdevN -c exposure=...), or through the control socket (ctrl.c). AE/AWB are
 * optional (ae.c). Threads: one per camera, main (AE, reports), control socket, watchdog.
 */
#include "feeder.h"
#include <fcntl.h>
#include <poll.h>
#include <sched.h>
#include <stdarg.h>
#include <stddef.h>
#include <stdlib.h>
#include <sys/eventfd.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <time.h>
#include <unistd.h>
#include <linux/dma-heap.h>

/*
 * A 1280x800 raw frame is 1433600 bytes, exactly 350 pages, and the kernel's own buffers are exactly that
 * big. When the MIPI link glitches (packet/CRC error, lost frame end) the ISP's raw writer runs past
 * the end, hits an unmapped IOVA, and the IOMMU fault repeats forever ("Page fault at 0xffd5e000":
 * buffer base 0xffc00000 + 0x15e000). That is the "ISP stall". So allocate the buffers ourselves with
 * room for more than one extra frame; a canary in the padding tells us when it happened.
 */
#define RAW_MIN (4u << 20)
#define CANARY 0x5afec0de12345678ull
#define CANARY_STEP 65536
/*
 * A worse glitch on a direct camera (no rkcif in front, the ISP's own raw writer takes the MIPI data)
 * loses the frame end for good. The writer then never stops: it runs linearly up the IOVA space, through
 * our other raw buffers and the driver's 2048000-byte dummy buffer that sits right above them, until the
 * first unmapped page ("Page fault at 0xfedf4400"). The IOMMU stalls the write and retries forever, which
 * wedges the ISP for all cameras, and the fault interrupts (3 console lines each, all on CPU0) take
 * the board down with it. So:
 *   - map_basin() puts 128 MB of harmless mappings (one buffer, mapped many times) directly above our
 *     raw buffers: 1.5 s of runaway at 60 fps, 0.7 s at 120. restart_capture() resets the writer long before.
 *   - Until our capture queue starts, the writer runs into the driver's own dummy buffer. That is one page
 *     mapped over and over, sized from the largest format set on any linked ISP video node, so a big
 *     format on the unused rawwr3 node enlarges it (set_dummy_size()).
 * All of these stay mapped for as long as the feeder runs. Never unmap a direct camera's raw buffers between
 * app sessions: if it restarts while another camera keeps the ISP running, the driver starts the raw writer on
 * the address of the previous session.
 */
#define BASIN_BYTES (128u << 20)
/*
 * Mapping the dummy costs the app's STREAMON about 0.6 ms per MB. What has to fit is what a runaway writes from
 * the sensor start until restart_capture("no first frame") stops it: 100 ms + 3 frames, plus margin for our own
 * start-up and the stop. The 260 ms margin gives 66 MB at 120 fps, the size that was soak-tested there, and the
 * same time (not the same bytes) at lower rates: 35 MB at 60 fps.
 */
#define DUMMY_MS(fps) (360 + 3000 / (fps))
#define MAX_INFLIGHT 2    /* raw frames handed to the ISP at once; beyond that drop, don't queue latency */
#define STALL_MS 800      /* above the ~530 ms a normal STREAMOFF takes */
#define WEDGE_TRIES 3     /* readback resets in a row without a single frame: the ISP itself is stuck */
#define MAX_REINIT 5

static const struct fmt_desc FMTS[] = {
	{ "Y8", V4L2_PIX_FMT_GREY, MEDIA_BUS_FMT_Y8_1X8, 8, -1 }, { "Y10", V4L2_PIX_FMT_Y10, MEDIA_BUS_FMT_Y10_1X10, 10, -1 },
	{ "Y12", V4L2_PIX_FMT_Y12, MEDIA_BUS_FMT_Y12_1X12, 12, -1 },
	{ "RGGB8", V4L2_PIX_FMT_SRGGB8, MEDIA_BUS_FMT_SRGGB8_1X8, 8, 0 }, { "GRBG8", V4L2_PIX_FMT_SGRBG8, MEDIA_BUS_FMT_SGRBG8_1X8, 8, 1 },
	{ "GBRG8", V4L2_PIX_FMT_SGBRG8, MEDIA_BUS_FMT_SGBRG8_1X8, 8, 2 }, { "BGGR8", V4L2_PIX_FMT_SBGGR8, MEDIA_BUS_FMT_SBGGR8_1X8, 8, 3 },
	{ "RGGB10", V4L2_PIX_FMT_SRGGB10, MEDIA_BUS_FMT_SRGGB10_1X10, 10, 0 }, { "GRBG10", V4L2_PIX_FMT_SGRBG10, MEDIA_BUS_FMT_SGRBG10_1X10, 10, 1 },
	{ "GBRG10", V4L2_PIX_FMT_SGBRG10, MEDIA_BUS_FMT_SGBRG10_1X10, 10, 2 }, { "BGGR10", V4L2_PIX_FMT_SBGGR10, MEDIA_BUS_FMT_SBGGR10_1X10, 10, 3 },
	{ "RGGB12", V4L2_PIX_FMT_SRGGB12, MEDIA_BUS_FMT_SRGGB12_1X12, 12, 0 }, { "GRBG12", V4L2_PIX_FMT_SGRBG12, MEDIA_BUS_FMT_SGRBG12_1X12, 12, 1 },
	{ "GBRG12", V4L2_PIX_FMT_SGBRG12, MEDIA_BUS_FMT_SGBRG12_1X12, 12, 2 }, { "BGGR12", V4L2_PIX_FMT_SBGGR12, MEDIA_BUS_FMT_SBGGR12_1X12, 12, 3 },
};
#define NFMT ((int)(sizeof(FMTS) / sizeof(FMTS[0])))

struct opts O = { .fps = 60, .blc = -1, .gamma = 1, .report = 10, .rt = 1, .ae_target = 110, .wd_sec = 10 };
static struct cam_cfg CFG[MAXCAM];
struct cam C[MAXCAM];
int ncam;
struct iq Q;
pthread_mutex_t iq_lk = PTHREAD_MUTEX_INITIALIZER;
int g_wake = -1, g_subs, g_subfd = -1;
double g_t0;
struct rl g_rl;
volatile unsigned g_ioctl_timeouts;
volatile sig_atomic_t g_stop;
/* Test hooks: SIGUSR1 exercises the raw capture reset, SIGUSR2 the readback reset (bit per camera). */
volatile unsigned g_kick, g_kick_rd;

static void on_sig(int s)
{
	if (s == SIGUSR1) __atomic_store_n(&g_kick, ~0u, __ATOMIC_RELAXED);
	else if (s == SIGUSR2) __atomic_store_n(&g_kick_rd, ~0u, __ATOMIC_RELAXED);
	else if (s == SIGTERM || s == SIGINT) g_stop = 1;
	/* anything else is the watchdog interrupting an ioctl: getting here was the point */
}

double now_ms(void)
{
	struct timespec t;
	clock_gettime(CLOCK_MONOTONIC, &t);
	return t.tv_sec * 1e3 + t.tv_nsec / 1e6;
}

/* ---------------------------------------------------------------- log */
void flog(int lvl, struct cam *c, const char *fmt, ...)
{
	static const char *LV[] = { "error", "warn", "info", "debug" };
	char b[512];
	va_list ap;
	if (lvl == L_DBG && !O.verbose) return;
	va_start(ap, fmt);
	vsnprintf(b, sizeof(b), fmt, ap);
	va_end(ap);
	const char *who = c ? c->c->name : "feeder";
	if (!O.log_json) { fprintf(stderr, "[%.3f] %s: %s\n", now_ms() / 1e3, who, b); return; }
	char e[1100], *w = e;
	for (const char *p = b; *p; p++) {
		if (*p == '"' || *p == '\\') *w++ = '\\';
		*w++ = (unsigned char)*p < 32 ? ' ' : *p;
	}
	*w = 0;
	fprintf(stderr, "{\"t\":%.3f,\"level\":\"%s\",\"src\":\"%s\",\"msg\":\"%s\"}\n", now_ms() / 1e3, LV[lvl], who, e);
}

int rl_ok(struct rl *r, unsigned burst, double ms, char *note, size_t n)
{
	double t = now_ms();
	note[0] = 0;
	if (t - r->t0 >= ms) {
		if (r->supp) snprintf(note, n, " (+%u more like this)", r->supp);
		r->t0 = t; r->n = 0; r->supp = 0;
	}
	if (r->n < burst) { r->n++; return 1; }
	r->supp++;
	return 0;
}

/* ---------------------------------------------------------------- threads, ioctls, watchdog */
static struct thr T[MAXCAM + 4];
static __thread struct thr *me;
static pthread_mutex_t thr_lk = PTHREAD_MUTEX_INITIALIZER;

struct thr *thr_register(const char *name)
{
	pthread_mutex_lock(&thr_lk);
	for (int i = 0; i < MAXCAM + 4 && !me; i++)
		if (!T[i].used) {
			me = &T[i];
			me->name = name; me->th = pthread_self(); me->beat = now_ms(); me->op_since = 0;
			me->used = 1;
		}
	pthread_mutex_unlock(&thr_lk);
	return me;
}
void thr_beat(void) { if (me) me->beat = now_ms(); }
void thr_done(void)
{
	pthread_mutex_lock(&thr_lk);
	if (me) me->used = 0;
	pthread_mutex_unlock(&thr_lk);
	me = NULL;
}

/*
 * No ioctl may sleep for ever. The watchdog interrupts one that takes longer than IOCTL_MS with a signal and it
 * returns ETIMEDOUT here. A wait inside the driver that ignores signals can't be interrupted by anyone; the
 * thread then misses its heartbeat and the watchdog ends the process.
 */
int xioctl_n(int fd, unsigned long req, void *arg, const char *name)
{
	double t0 = now_ms();
	int r;
	if (me) { me->op = name; me->op_since = t0; }
	for (;;) {
		r = ioctl(fd, req, arg);
		if (r >= 0 || errno != EINTR) break;
		if (now_ms() - t0 > IOCTL_MS) { __atomic_add_fetch(&g_ioctl_timeouts, 1, __ATOMIC_RELAXED); errno = ETIMEDOUT; break; }
	}
	if (me) me->op_since = 0;
	return r;
}

/* systemd's notification protocol, without libsystemd */
static void sd_notify(const char *msg)
{
	const char *p = getenv("NOTIFY_SOCKET");
	struct sockaddr_un a = { .sun_family = AF_UNIX };
	if (!p || !*p || strlen(p) >= sizeof(a.sun_path)) return;
	strcpy(a.sun_path, p);
	socklen_t len = offsetof(struct sockaddr_un, sun_path) + strlen(p);
	if (a.sun_path[0] == '@') a.sun_path[0] = 0;
	int fd = socket(AF_UNIX, SOCK_DGRAM | SOCK_CLOEXEC, 0);
	if (fd < 0) return;
	if (sendto(fd, msg, strlen(msg), MSG_NOSIGNAL, (struct sockaddr *)&a, len) < 0) { /* not our problem */ }
	close(fd);
}

static volatile int g_wd_quit;
static void *watchdog_thread(void *arg)
{
	double pinged = 0, stop_ms = 0;
	(void)arg;
	while (!g_wd_quit) {
		usleep(200000);
		double t = now_ms();
		const struct thr *bad = NULL;
		if (g_stop && !stop_ms) stop_ms = t;
		pthread_mutex_lock(&thr_lk);
		for (int i = 0; i < MAXCAM + 4; i++) {
			struct thr *h = &T[i];
			if (!h->used) continue;
			double since = h->op_since;
			if (since && t - since > IOCTL_MS) pthread_kill(h->th, SIGRTMIN);
			if (!g_stop && t - h->beat > O.wd_sec * 1e3) bad = h;
		}
		pthread_mutex_unlock(&thr_lk);
		if (bad || (stop_ms && t - stop_ms > O.wd_sec * 1e3)) {
			double since = bad ? bad->op_since : 0;
			if (bad) flog(L_ERR, NULL, "WATCHDOG: thread %s made no progress for %d s%s%s, exiting", bad->name, O.wd_sec,
				      since ? ", stuck in " : "", since ? bad->op : "");
			else flog(L_ERR, NULL, "WATCHDOG: shutdown did not finish in %d s, exiting", O.wd_sec);
			_exit(70);
		}
		if (t - pinged > 1000) { sd_notify("WATCHDOG=1"); pinged = t; }
	}
	return NULL;
}

/* ---------------------------------------------------------------- ISP */
/* Driver name is "rkisp_v5" for ISP_V21 (version number / 16). The params layout differs in every generation. */
static int check_isp(struct cam *c, int fd)
{
	struct v4l2_capability cap = { 0 };
	struct v4l2_format f = { .type = V4L2_BUF_TYPE_META_OUTPUT };
	int v = 0;
	if (TRY(c, fd, VIDIOC_QUERYCAP, &cap) < 0) return -1;
	if (sscanf((char *)cap.driver, "rkisp_v%d", &v) != 1 || v != 5) {
		const char *n = v == 1 ? "ISP_V1x" : v == 4 ? "ISP_V20" : v == 6 ? "ISP_V30" : v > 6 ? "ISP_V32 or later" : "unknown";
		flog(L_ERR, c, "unsupported ISP: driver \"%s\" (%s). Only ISP_V21 (RK3566/RK3568, driver \"rkisp_v5\") is supported", cap.driver, n);
		return -1;
	}
	if (!xioctl(fd, VIDIOC_G_FMT, &f) && ((f.fmt.meta.buffersize + 4095) & ~4095u) < sizeof(struct isp21_isp_params_cfg)) {
		flog(L_ERR, c, "unsupported ISP driver: params are %u bytes, expected about %zu", f.fmt.meta.buffersize, sizeof(struct isp21_isp_params_cfg));
		return -1;
	}
	flog(L_DBG, c, "ISP_V21, driver %u.%u.%u", cap.version >> 16, cap.version >> 8 & 255, cap.version & 255);
	return 0;
}

static int setup_isp_formats(struct cam *c)
{
	const __u32 W = c->w, H = c->h;
	struct v4l2_subdev_format f = { .which = V4L2_SUBDEV_FORMAT_ACTIVE, .pad = 0 };
	if (TRY(c, c->isp, VIDIOC_SUBDEV_G_FMT, &f) < 0) return -1;
	if (f.format.code != c->f->mbus || f.format.width != W || f.format.height != H) {
		f.format.code = c->f->mbus; f.format.width = W; f.format.height = H;
		f.format.field = V4L2_FIELD_NONE;
		if (TRY(c, c->isp, VIDIOC_SUBDEV_S_FMT, &f) < 0) return -1;
		logc(c, "isp sink set to %s %ux%u", c->f->name, W, H);
	}
	struct v4l2_subdev_selection s = { .which = V4L2_SUBDEV_FORMAT_ACTIVE, .pad = 0, .target = V4L2_SEL_TGT_CROP };
	if (!xioctl(c->isp, VIDIOC_SUBDEV_G_SELECTION, &s) && (s.r.width != W || s.r.height != H || s.r.left || s.r.top)) {
		s.r = (struct v4l2_rect){ 0, 0, W, H };
		if (TRY(c, c->isp, VIDIOC_SUBDEV_S_SELECTION, &s) < 0) return -1;
	}
	memset(&f, 0, sizeof(f)); f.which = V4L2_SUBDEV_FORMAT_ACTIVE; f.pad = 2;
	if (TRY(c, c->isp, VIDIOC_SUBDEV_G_FMT, &f) < 0) return -1;
	if (f.format.code != MEDIA_BUS_FMT_YUYV8_2X8) {
		f.format.code = MEDIA_BUS_FMT_YUYV8_2X8;
		if (TRY(c, c->isp, VIDIOC_SUBDEV_S_FMT, &f) < 0) return -1;
	}
	return 0;
}

/* ---------------------------------------------------------------- sensor */
int sensor_get(struct cam *c, __u32 id)
{
	struct v4l2_control ct = { .id = id };
	return xioctl(c->sen, VIDIOC_G_CTRL, &ct) < 0 ? -1 : ct.value;
}
int sensor_set(struct cam *c, __u32 id, int v, const char *n)
{
	struct v4l2_control ct = { .id = id, .value = v };
	if (xioctl(c->sen, VIDIOC_S_CTRL, &ct) == 0) return 0;
	int e = errno;
	if (e == EIO || e == EREMOTEIO || e == ENXIO || e == ETIMEDOUT) c->i2c_err++;   /* what I2C controllers return */
	logrl(L_ERR, c, &c->rl_ioctl, 10, 5000, "set %s=%d: %s", n, v, strerror(e));
	errno = e;
	return -1;
}
int sensor_range(struct cam *c, __u32 id, int *min, int *max)
{
	struct v4l2_queryctrl q = { .id = id };
	if (xioctl(c->sen, VIDIOC_QUERYCTRL, &q) < 0) return -1;
	*min = q.minimum; *max = q.maximum;
	return 0;
}
int sensor_apply(struct cam *c, __u32 id, int v, const char *n)
{
	int r = 0;
	for (int i = 0; i < ncam; i++) {
		if (&C[i] != c && !O.sync) continue;
		if (sensor_set(&C[i], id, v, n)) r = -1;
		C[i].ae_change_ms = now_ms();
	}
	return r;
}

int sensor_set_fps(struct cam *c, double fps)
{
	int lo, hi;
	if (sensor_range(c, V4L2_CID_VBLANK, &lo, &hi)) return -1;
	double vb = c->vts_ref * c->fps_ref / fps + 0.5;
	vb = vb < c->h + lo ? lo : vb > c->h + hi ? hi : (int)vb - c->h;
	if (vb - lo < 0.015 * (c->h + lo)) vb = lo;   /* asking for 120 means as fast as it goes, 120.6 */
	if (sensor_set(c, V4L2_CID_VBLANK, vb, "vblank")) return -1;
	c->fps = c->vts_ref * c->fps_ref / (c->h + vb);
	c->dummy_dirty = 1;
	c->ae_change_ms = now_ms();
	return 0;
}

/* Our own exposure/gain, or that of the first camera, on all the others. */
void sensor_sync(int adopt)
{
	static const struct { __u32 id; const char *n; } K[] = { { V4L2_CID_EXPOSURE, "exposure" }, { V4L2_CID_ANALOGUE_GAIN, "analogue_gain" } };
	for (int k = 0; k < 2; k++) {
		int want = sensor_get(&C[0], K[k].id);
		for (int i = 1; i < ncam && want >= 0; i++) {
			int v = sensor_get(&C[i], K[k].id);
			if (v < 0 || v == want) continue;
			if (!adopt) logc(&C[i], "sync: %s was %d, set to %d like %s", K[k].n, v, want, C[0].c->name);
			sensor_set(&C[i], K[k].id, want, K[k].n);
		}
	}
}

/* Some OV9281 drivers offer a "Trigger Mode" menu (0 internal, 1 external); the number is not standardized. */
static int find_trigger_ctrl(struct cam *c)
{
	struct v4l2_queryctrl q = { .id = V4L2_CTRL_FLAG_NEXT_CTRL };
	while (!xioctl(c->sen, VIDIOC_QUERYCTRL, &q)) {
		if (q.type == V4L2_CTRL_TYPE_MENU && !strcasecmp((char *)q.name, "Trigger Mode")) return q.id;
		q.id |= V4L2_CTRL_FLAG_NEXT_CTRL;
	}
	return 0;
}
int sensor_trigger(struct cam *c, int ext)
{
	if (!c->trig_ctrl) {
		if (ext) flog(L_ERR, c, "external trigger: this sensor driver has no \"Trigger Mode\" control");
		return ext ? -1 : 0;
	}
	return sensor_set(c, c->trig_ctrl, ext, "trigger_mode");   /* the driver applies it at the next stream start */
}

static int setup_sensor_format(struct cam *c)
{
	struct v4l2_subdev_format f = { .which = V4L2_SUBDEV_FORMAT_ACTIVE };
	if (TRY(c, c->sen, VIDIOC_SUBDEV_G_FMT, &f) < 0) return -1;
	__u32 code = O.fmt ? O.fmt->mbus : f.format.code, w = O.width ? (__u32)O.width : f.format.width, h = O.height ? (__u32)O.height : f.format.height;
	if (code != f.format.code || w != f.format.width || h != f.format.height) {
		f.format.code = code; f.format.width = w; f.format.height = h; f.format.field = V4L2_FIELD_NONE;
		if (TRY(c, c->sen, VIDIOC_SUBDEV_S_FMT, &f) < 0) return -1;
		if (f.format.code != code || f.format.width != w || f.format.height != h) {
			flog(L_ERR, c, "%s can't do %s %ux%u (offers %ux%u, bus format 0x%x)", c->c->sensor_name, O.fmt ? O.fmt->name : "", w, h,
			     f.format.width, f.format.height, f.format.code);
			return -1;
		}
	}
	for (int i = 0; i < NFMT; i++) if (FMTS[i].mbus == code) c->f = &FMTS[i];
	if (!c->f) { flog(L_ERR, c, "sensor bus format 0x%x is not a supported raw format", code); return -1; }
	c->w = w; c->h = h;
	return 0;
}

static int setup_sensor(struct cam *c)
{
	const int ov9281 = strstr(c->c->sensor_name, "ov9281") != NULL;
	/* OV9281: 120 fps mode; lower rates by stretching vertical blanking (short readout, less skew). */
	struct v4l2_subdev_frame_interval fi = { .interval = { 1000, ov9281 ? 120000 : (int)(O.fps * 1000) } };
	if (ov9281) fi.interval = (struct v4l2_fract){ 1, 120 };
	if (xioctl(c->sen, VIDIOC_SUBDEV_S_FRAME_INTERVAL, &fi) < 0)
		logc(c, "S_FRAME_INTERVAL: %s%s", strerror(errno), errno == EBUSY ? " (sensor already streaming)" : "");
	struct v4l2_queryctrl qv = { .id = V4L2_CID_VBLANK };
	if (xioctl(c->sen, VIDIOC_QUERYCTRL, &qv) < 0) { flog(L_ERR, c, "sensor timing controls missing"); return -1; }
	if (ov9281) {
		/* The driver's hblank/pixel_rate don't describe the real line time; vblank at its
		 * minimum in this mode is the 120.6 fps timing, so scale the frame length from that. */
		c->vts_ref = c->h + qv.minimum; c->fps_ref = 120.6;
	} else {
		if (xioctl(c->sen, VIDIOC_SUBDEV_G_FRAME_INTERVAL, &fi) < 0 || !fi.interval.numerator || !fi.interval.denominator) {
			flog(L_ERR, c, "sensor reports no frame interval"); return -1;
		}
		c->vts_ref = c->h + qv.default_value; c->fps_ref = (double)fi.interval.denominator / fi.interval.numerator;
	}
	c->fps = O.fps;
	sensor_set_fps(c, O.fps);
	if (O.exposure) sensor_set(c, V4L2_CID_EXPOSURE, O.exposure, "exposure");
	if (O.gain) sensor_set(c, V4L2_CID_ANALOGUE_GAIN, O.gain, "analogue_gain");
	c->trig_ctrl = find_trigger_ctrl(c);
	if (sensor_trigger(c, O.trigger)) return -1;
	logc(c, "sensor: vblank=%d (~%.1f fps) exposure=%d gain=%d", sensor_get(c, V4L2_CID_VBLANK), c->fps,
	     sensor_get(c, V4L2_CID_EXPOSURE), sensor_get(c, V4L2_CID_ANALOGUE_GAIN));
	return 0;
}

/*
 * Frames stopped and capture resets don't bring them back: does the sensor still answer? The control framework
 * skips writes that change nothing, so move exposure by one line and back. For a cif camera a capture reset
 * already power-cycles the sensor and reloads all its registers. A direct camera's sensor belongs to the app's
 * running pipeline; the one thing we can do is the vendor's standby/streaming toggle, if the driver has it.
 */
static void sensor_recover(struct cam *c)
{
	unsigned long long before = c->i2c_err;
	int e = sensor_get(c, V4L2_CID_EXPOSURE), lo, hi;
	if (e > 0 && !sensor_range(c, V4L2_CID_EXPOSURE, &lo, &hi)) {
		sensor_set(c, V4L2_CID_EXPOSURE, e < hi ? e + 1 : e - 1, "exposure");
		sensor_set(c, V4L2_CID_EXPOSURE, e, "exposure");
	}
	if (c->i2c_err != before) flog(L_ERR, c, "the sensor does not answer on I2C");
	if (c->c->cif || c->quick_unsup) return;
	__u32 on = 0;
	int r = xioctl(c->sen, RKMODULE_SET_QUICK_STREAM, &on);
	if (r < 0 && (errno == ENOTTY || errno == EINVAL)) {
		c->quick_unsup = 1;
		flog(L_WARN, c, "the sensor driver has no stream toggle; if frames don't return, the app has to restart its stream");
		return;
	}
	usleep(5000);
	on = 1;
	r = xioctl(c->sen, RKMODULE_SET_QUICK_STREAM, &on);
	c->sensor_resets++;
	flog(L_WARN, c, "sensor stream toggled (%s)", r < 0 ? strerror(errno) : "ok");
}

/* ---------------------------------------------------------------- ISP params */
#define PAR V4L2_BUF_TYPE_META_OUTPUT
static int params_fill_buf(struct cam *c, struct v4l2_buffer *b)
{
	if (TRY(c, c->params, VIDIOC_QUERYBUF, b) < 0) return -1;
	/* Driver quirk: it sizes the buffer as isp2x_isp_params_cfg (10402 bytes) but reads
	 * isp21_isp_params_cfg (10475). The allocation is whole pages, so the tail is really there. */
	if (((b->length + 4095) & ~4095u) < sizeof(struct isp21_isp_params_cfg)) { logc(c, "params buffer too small (%u)", b->length); return -1; }
	void *m = mmap(NULL, b->length, PROT_READ | PROT_WRITE, MAP_SHARED, c->params, b->m.offset);
	if (m == MAP_FAILED) { logc(c, "params mmap: %s", strerror(errno)); return -1; }
	pthread_mutex_lock(&iq_lk);
	iq_fill(&Q, c->f, O.awb && c->awb[1] ? c->awb : NULL, m);
	pthread_mutex_unlock(&iq_lk);
	munmap(m, b->length);
	b->bytesused = b->length;
	return 0;
}

static int params_start(struct cam *c)
{
	struct v4l2_requestbuffers rb = { .count = 2, .type = PAR, .memory = V4L2_MEMORY_MMAP };
	struct v4l2_buffer b = { .index = 0, .type = PAR, .memory = V4L2_MEMORY_MMAP };
	int type = PAR;
	c->par_dirty = 0;
	if (TRY(c, c->params, VIDIOC_REQBUFS, &rb) < 0 || params_fill_buf(c, &b)) return -1;
	/* STREAMON before QBUF: the driver only wakes the app's blocked STREAMON from the QBUF path. The
	 * other order loses that wakeup about half the time and costs its full 1 s timeout. */
	if (TRY(c, c->params, VIDIOC_STREAMON, &type) < 0) return -1;
	c->par_busy[0] = 1; c->par_busy[1] = 0;
	c->params_sent++;
	return TRY(c, c->params, VIDIOC_QBUF, &b);
}

/* New parameters while streaming. The driver takes a buffer with frame_id 0 at the next frame. */
static void params_update(struct cam *c)
{
	struct v4l2_buffer d = { .type = PAR, .memory = V4L2_MEMORY_MMAP };
	while (!xioctl(c->params, VIDIOC_DQBUF, &d)) if (d.index < 2) c->par_busy[d.index] = 0;
	int i = !c->par_busy[0] ? 0 : !c->par_busy[1] ? 1 : -1;
	if (i < 0) return;   /* both still queued: try again on the next round */
	struct v4l2_buffer b = { .index = i, .type = PAR, .memory = V4L2_MEMORY_MMAP };
	c->par_dirty = 0;
	if (params_fill_buf(c, &b) || TRY(c, c->params, VIDIOC_QBUF, &b) < 0) return;
	c->par_busy[i] = 1;
	c->params_sent++;
}
void params_changed(void) { for (int i = 0; i < ncam; i++) C[i].par_dirty = 1; }

static void params_stop(struct cam *c)
{
	int type = PAR;
	struct v4l2_requestbuffers rb = { .count = 0, .type = PAR, .memory = V4L2_MEMORY_MMAP };
	xioctl(c->params, VIDIOC_STREAMOFF, &type);
	xioctl(c->params, VIDIOC_REQBUFS, &rb);  /* a fresh REQBUFS re-arms "first params" for the next start */
}

/* ---------------------------------------------------------------- raw buffer plumbing */
#define CAP V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE
#define OUT V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE

static struct v4l2_format raw_fmt(const struct cam *c, int type)
{
	struct v4l2_format f = { .type = type };
	f.fmt.pix_mp.width = c->w; f.fmt.pix_mp.height = c->h; f.fmt.pix_mp.field = V4L2_FIELD_NONE;
	f.fmt.pix_mp.pixelformat = c->f->fourcc; f.fmt.pix_mp.num_planes = 1;
	return f;
}

/* Size of the driver's dummy buffer; it is allocated at the app's first STREAMON. on=0: driver default again. */
static void set_dummy_size(struct cam *c, int on)
{
	c->dummy_dirty = 0;
	if (!c->c->spare3[0] || O.mode != MODE_READBACK) return;
	double bytes = O.dummy_mb ? O.dummy_mb * 1048576.0 : (double)c->pix.sizeimage * c->fps * DUMMY_MS(c->fps) / 1000;
	unsigned stride = on ? ((unsigned)(bytes / c->h) + 255) & ~255u : 0;
	struct v4l2_format f = raw_fmt(c, CAP);
	int fd = open(c->c->spare3, O_RDWR | O_CLOEXEC | O_NONBLOCK);
	if (fd < 0) { logc(c, "%s: %s", c->c->spare3, strerror(errno)); return; }
	f.fmt.pix_mp.plane_fmt[0].bytesperline = stride;
	if (!TRY(c, fd, VIDIOC_S_FMT, &f) && stride && f.fmt.pix_mp.plane_fmt[0].bytesperline != stride)
		flog(L_WARN, c, "WARNING: dummy buffer size not accepted (stride %u)", f.fmt.pix_mp.plane_fmt[0].bytesperline);
	else if (stride) flog(L_DBG, c, "driver dummy buffer: %.0f MB", (double)stride * c->h / 1048576);
	close(fd);
}

/* Clean+invalidate one line by address (allowed from EL0), far cheaper than a whole-buffer sync ioctl. */
static inline void flush_line(volatile void *p)
{
#ifdef __aarch64__
	__asm__ volatile("dc civac, %0\n\tdsb sy" : : "r"(p) : "memory");
#else
	(void)p;
#endif
}
static void canary_set(struct cam *c, int i)
{
	for (unsigned o = 0; o < c->alloc - c->pix.sizeimage; o += CANARY_STEP) {
		volatile __u64 *p = (volatile __u64 *)(c->pad[i] + o);
		*p = CANARY;
		flush_line(p);
	}
}
/* bytes written past the frame (rounded to CANARY_STEP), 0 if none */
static unsigned canary_check(struct cam *c, int i)
{
	unsigned hit = 0;
	for (unsigned o = 0; o < c->alloc - c->pix.sizeimage; o += CANARY_STEP) {
		volatile __u64 *p = (volatile __u64 *)(c->pad[i] + o);
		flush_line(p);
		if (*p == CANARY) break;
		hit = o + CANARY_STEP;
	}
	return hit;
}

/*
 * Did the raw writer run away? True if a buffer it owns was written all the way to its far end, more than
 * a whole frame past the frame. Unlike "no frames for a while" this can't be confused with a normal sensor stop.
 */
static int runaway(struct cam *c)
{
	const unsigned last = (c->alloc - c->pix.sizeimage - 1) / CANARY_STEP * CANARY_STEP;
	for (int i = 0; i < NBUF; i++) {
		volatile __u64 *p = (volatile __u64 *)(c->pad[i] + last);
		if (c->own[i] != IN_CAP) continue;
		flush_line(p);
		if (*p != CANARY) return 1;
	}
	return 0;
}

static int reqbufs(struct cam *c, int fd, int type, unsigned count)
{
	struct v4l2_requestbuffers rb = { .count = count, .type = type, .memory = V4L2_MEMORY_DMABUF };
	if (TRY(c, fd, VIDIOC_REQBUFS, &rb) < 0) return -1;
	if (rb.count != count) { logc(c, "got %u buffers, want %u", rb.count, count); return -1; }
	return 0;
}

/* Attach and map a buffer on a queue without queueing it. */
static int map_buf(struct cam *c, int fd, int type, int index, int dmabuf)
{
	struct v4l2_plane p = { .m.fd = dmabuf, .length = c->alloc };
	struct v4l2_buffer b = { .type = type, .memory = V4L2_MEMORY_DMABUF, .index = index, .m.planes = &p, .length = 1 };
	return TRY(c, fd, VIDIOC_PREPARE_BUF, &b);
}

/*
 * Direct cameras only. The kernel places every new mapping directly below the previous one, so mapping the basin
 * first and raw buffers 0..NBUF-1 next gives (top down) basin, buf 0, buf 1, ... The queue that holds the
 * basin mappings is never started.
 */
static int map_basin(struct cam *c, int heap)
{
	struct dma_heap_allocation_data d = { .len = c->alloc, .fd_flags = O_RDWR | O_CLOEXEC };
	struct v4l2_format f = raw_fmt(c, CAP);
	int maps = BASIN_BYTES / c->alloc;
	if (!c->c->spare0[0]) return 0;
	if (maps < 2) maps = 2;
	if ((c->basin = open(c->c->spare0, O_RDWR | O_CLOEXEC | O_NONBLOCK)) < 0) { logc(c, "%s: %s", c->c->spare0, strerror(errno)); return -1; }
	if (TRY(c, c->basin, VIDIOC_S_FMT, &f) < 0 || reqbufs(c, c->basin, CAP, maps) < 0) return -1;
	if (TRY(c, heap, DMA_HEAP_IOCTL_ALLOC, &d) < 0) return -1;
	for (int i = 0; i < maps; i++) if (map_buf(c, c->basin, CAP, i, d.fd) < 0) { close(d.fd); return -1; }
	close(d.fd);   /* the queue keeps its own references */
	for (int i = 0; i < NBUF; i++) if (map_buf(c, c->cap, CAP, i, c->dmabuf[i]) < 0) return -1;
	return 0;
}

static int raw_setup(struct cam *c)
{
	struct v4l2_format f = raw_fmt(c, CAP);
	if (TRY(c, c->cap, VIDIOC_S_FMT, &f) < 0) return -1;
	if ((int)f.fmt.pix_mp.width != c->w || (int)f.fmt.pix_mp.height != c->h || f.fmt.pix_mp.pixelformat != c->f->fourcc) {
		flog(L_ERR, c, "raw capture format %s %dx%d rejected", c->f->name, c->w, c->h); return -1;
	}
	c->pix = f.fmt.pix_mp.plane_fmt[0];
	if (c->pix.bytesperline * 8 >= (unsigned)c->w * 16 && c->f->bpp != 8) {
		flog(L_ERR, c, "raw frames are not in the packed layout (stride %u)", c->pix.bytesperline); return -1;
	}
	struct v4l2_format o = { .type = OUT };
	o.fmt.pix_mp = f.fmt.pix_mp;
	o.fmt.pix_mp.quantization = 0;
	if (TRY(c, c->rd, VIDIOC_S_FMT, &o) < 0) return -1;
	if (o.fmt.pix_mp.plane_fmt[0].bytesperline != c->pix.bytesperline ||
	    o.fmt.pix_mp.plane_fmt[0].sizeimage > c->pix.sizeimage) {
		flog(L_ERR, c, "stride mismatch: capture %u/%u, readback %u/%u", c->pix.bytesperline, c->pix.sizeimage,
		     o.fmt.pix_mp.plane_fmt[0].bytesperline, o.fmt.pix_mp.plane_fmt[0].sizeimage);
		return -1;
	}
	c->alloc = (c->pix.sizeimage / 2 * 5 + (1u << 20) - 1) & ~((1u << 20) - 1);
	if (c->alloc < RAW_MIN) c->alloc = RAW_MIN;
	if (reqbufs(c, c->cap, CAP, NBUF) < 0) return -1;
	int heap = open("/dev/dma_heap/system", O_RDWR | O_CLOEXEC);
	if (heap < 0) { flog(L_ERR, c, "/dev/dma_heap/system: %s", strerror(errno)); return -1; }
	/* the padding starts on the page after the image */
	const unsigned po = (c->pix.sizeimage + 4095) & ~4095u;
	for (int i = 0; i < NBUF; i++) {
		struct dma_heap_allocation_data d = { .len = c->alloc, .fd_flags = O_RDWR | O_CLOEXEC };
		if (TRY(c, heap, DMA_HEAP_IOCTL_ALLOC, &d) < 0) { close(heap); return -1; }
		c->dmabuf[i] = d.fd;
		unsigned char *p = mmap(NULL, c->alloc - po, PROT_READ | PROT_WRITE, MAP_SHARED, d.fd, po);
		c->img[i] = mmap(NULL, po, PROT_READ, MAP_SHARED, d.fd, 0);
		if (p == MAP_FAILED || c->img[i] == MAP_FAILED) { logc(c, "raw buffer mmap: %s", strerror(errno)); close(heap); return -1; }
		c->pad[i] = p;
	}
	c->pix.sizeimage = po;   /* from here on "the image" ends where the padding begins */
	for (int i = 0; i < NBUF; i++) canary_set(c, i);
	int r = map_basin(c, heap);
	close(heap);
	return r < 0 ? r : reqbufs(c, c->rd, OUT, NBUF);
}

static int q_cap(struct cam *c, int i)
{
	struct v4l2_plane p = { .m.fd = c->dmabuf[i], .length = c->alloc };
	struct v4l2_buffer b = { .type = CAP, .memory = V4L2_MEMORY_DMABUF, .index = i, .m.planes = &p, .length = 1 };
	int r = TRY(c, c->cap, VIDIOC_QBUF, &b);
	c->own[i] = r < 0 ? NONE : IN_CAP;
	return r;
}

/* Everything not on the readback queue goes (back) to capture. */
static int q_cap_all(struct cam *c)
{
	int r = 0;
	for (int i = 0; i < NBUF; i++) {
		if (c->own[i] == IN_RD) continue;
		canary_set(c, i);
		if (q_cap(c, i) < 0) r = -1;
	}
	return r;
}

/* Buffer index i is the same memory on both queues, so vb2 keeps the ISP mapping across frames. */
static int q_rd(struct cam *c, int i, struct timeval ts)
{
	struct v4l2_plane p = { .m.fd = c->dmabuf[i], .length = c->alloc, .bytesused = c->pix.sizeimage };
	struct v4l2_buffer b = { .type = OUT, .memory = V4L2_MEMORY_DMABUF, .index = i, .m.planes = &p, .length = 1,
				 .timestamp = ts, .field = V4L2_FIELD_NONE };
	int r = TRY(c, c->rd, VIDIOC_QBUF, &b);
	if (!r) c->own[i] = IN_RD;
	return r;
}

/*
 * Stop a queue after taking back every finished buffer. "stop_streaming operation is leaving buf ... in active
 * state" is the kernel's complaint about buffers the *driver* lost: they are not finished, so no DQBUF can fetch
 * them, and any way of stopping (close() too) runs the same check. rkcif loses buffers when its DMA wedges, so on
 * a cif camera the warning can still appear once per "no frames" reset. It is harmless: vb2 takes the buffers back.
 */
static void drain_off(int fd, int type)
{
	for (int i = 0; i < 2 * NBUF; i++) {
		struct v4l2_plane p = { 0 };
		struct v4l2_buffer b = { .type = type, .memory = V4L2_MEMORY_DMABUF, .m.planes = &p, .length = 1 };
		if (xioctl(fd, VIDIOC_DQBUF, &b) < 0) break;
	}
	xioctl(fd, VIDIOC_STREAMOFF, &type);
}

/* ---------------------------------------------------------------- sessions */
static void note_frame(struct cam *c, uint32_t id, uint32_t seq, uint64_t ns)
{
	pthread_mutex_lock(&c->lk);
	c->rec[c->nrec++ % NREC] = (struct frec){ id, seq, ns, (unsigned)c->sessions };
	pthread_mutex_unlock(&c->lk);
	if (g_subs) { uint64_t one = 1; if (write(g_subfd, &one, sizeof(one)) < 0) { /* the reader polls anyway */ } }
}

static int cam_start(struct cam *c)
{
	int t;
	logc(c, "stream start");
	c->inflight = 0; c->have_seq = c->got_frame = 0; c->stalled = 0; c->seq_base = 0; c->last_id = 0; c->retry_ms = c->retry_rd_ms = 0; c->rebase = 0;
	c->rd_fail = c->cap_fail = 0; c->wedged = 0;
	/* Params first: the app's STREAMON holds the ISP device lock until these arrive. */
	if (params_start(c) < 0) return -1;
	memset(c->own, 0, sizeof(c->own));
	c->sessions++;
	if (O.mode == MODE_READBACK) {
		t = OUT;
		if (TRY(c, c->rd, VIDIOC_STREAMON, &t) < 0) return -1;
		t = CAP;
		if (q_cap_all(c) < 0 || TRY(c, c->cap, VIDIOC_STREAMON, &t) < 0) {   /* direct: waits for the app's STREAMON to finish */
			/* cif: the node may be lost since a failed reset, or the sensor not answer right now. The driver announces the
			 * stream only once, so go on: check_stall() reopens the node until frames come. */
			if (!c->c->cif) return -1;
			flog(L_WARN, c, "raw capture did not start, retrying");
		}
	}
	c->last_cap_ms = now_ms();
	c->streaming = 1;
	logc(c, "running");
	return 0;
}

static void cam_stop(struct cam *c)
{
	params_stop(c);     /* first: the driver waits for it (up to 1 s) */
	if (O.mode == MODE_READBACK) { drain_off(c->cap, CAP); drain_off(c->rd, OUT); }
	c->streaming = 0; c->stalled = 0; c->inflight = 0;
	c->idle_since = now_ms();
	logc(c, "stream stop (frames=%llu gaps=%llu seqback=%llu drops=%llu err=%llu overruns=%llu stalls=%llu restarts=%llu)",
	     c->frames, c->gaps, c->seqback, c->drops, c->errbufs, c->overruns, c->stalls, c->restarts);
}

/* returns 1 if a buffer was handled, 0 if none was ready */
static int pump_rd(struct cam *c)
{
	struct v4l2_plane p = { 0 };
	struct v4l2_buffer b = { .type = OUT, .memory = V4L2_MEMORY_DMABUF, .m.planes = &p, .length = 1 };
	if (xioctl(c->rd, VIDIOC_DQBUF, &b) < 0) return 0;
	double lat = now_ms() - c->trig_ms[b.index];
	if (lat > c->lat_max) c->lat_max = lat;
	pthread_mutex_lock(&c->lk);
	c->lat[c->nlat++ % NREC] = lat;
	pthread_mutex_unlock(&c->lk);
	c->inflight--;
	c->oldest_rd_ms = now_ms();
	c->own[b.index] = NONE;
	c->rd_fail = c->wedge_sessions = 0;
	c->wedged = 0;
	if (O.ae || O.awb) ae_frame(c, b.index, b.timestamp);
	q_cap(c, b.index);
	return 1;
}

static int pump_cap(struct cam *c)
{
	struct v4l2_plane p = { 0 };
	struct v4l2_buffer b = { .type = CAP, .memory = V4L2_MEMORY_DMABUF, .m.planes = &p, .length = 1 };
	if (xioctl(c->cap, VIDIOC_DQBUF, &b) < 0) return 0;
	c->own[b.index] = NONE;
	c->last_cap_ms = now_ms();
	c->cap_fail = 0;
	if (b.flags & V4L2_BUF_FLAG_ERROR) { c->errbufs++; q_cap(c, b.index); return 1; }
	unsigned over = canary_check(c, b.index);
	if (over) {
		c->overruns++;
		logrl(L_WARN, c, &c->rl_over, 3, 10000, "raw DMA OVERRUN: up to %u bytes past the frame, seq %u (absorbed, frame dropped)", over, b.sequence);
		canary_set(c, b.index);
	}
	int step = c->have_seq ? (int)(b.sequence - c->last_seq) : 1;
	if (step > 1) c->gaps += step - 1;
	else if (step < 1) c->seqback++;   /* sequence repeated or went back */
	c->have_seq = c->got_frame = 1; c->last_seq = b.sequence;
	if (over) { q_cap(c, b.index); return 1; }
	if (c->inflight >= MAX_INFLIGHT) { c->drops++; q_cap(c, b.index); return 1; }

	__u64 ns = (__u64)b.timestamp.tv_sec * 1000000000ull + (__u64)b.timestamp.tv_usec * 1000ull;
	if (c->rebase) { c->seq_base = c->last_id + 1 - b.sequence; c->rebase = 0; }
	struct isp2x_csi_trigger tg = {
		.sof_timestamp = ns, .frame_timestamp = ns, .frame_id = c->last_id = c->seq_base + b.sequence, .times = 0, .mode = T_START_X1,
	};
	/* Order matters: the readback address must be queued before the trigger that consumes it. */
	if (q_rd(c, b.index, b.timestamp) < 0) { c->errbufs++; q_cap(c, b.index); return 1; }
	if (!c->inflight++) c->oldest_rd_ms = c->last_cap_ms;
	c->trig_ms[b.index] = c->last_cap_ms;
	if (c->hold_trigger_until > c->last_cap_ms) return 1;   /* test hook: the ISP never sees this frame */
	TRY(c, c->isp, RKISP_CMD_TRIGGER_READ_BACK, &tg);
	c->frames++;
	note_frame(c, tg.frame_id, b.sequence, ns);
	return 1;
}

/* Capture-side queue setup, also needed again after reopening the node. */
static int cap_open_queue(struct cam *c)
{
	struct v4l2_format f = raw_fmt(c, CAP);
	struct v4l2_requestbuffers rb = { .count = NBUF, .type = CAP, .memory = V4L2_MEMORY_DMABUF };
	if ((c->cap = open(c->c->rawcap, O_RDWR | O_CLOEXEC | O_NONBLOCK)) < 0) {
		logc(c, "reopen %s: %s", c->c->rawcap, strerror(errno)); return -1;
	}
	if (TRY(c, c->cap, VIDIOC_S_FMT, &f) < 0 || TRY(c, c->cap, VIDIOC_REQBUFS, &rb) < 0) return -1;
	return 0;
}

/*
 * Raw capture resets. Buffers still on the readback queue stay there; pump_rd() hands them to the new
 * capture queue when the ISP is done. The driver waits at most 500 ms for a frame end in STREAMOFF.
 *
 * cif: a bad enough MIPI glitch wedges the rkcif DMA for good ("csi bandwidth lack"): frame starts still
 * arrive, frame ends never do. STREAMOFF/STREAMON does not help, because on this chip the driver only
 * resets the block when it powers up. We are its only user, so closing the node powers it down and
 * reopening resets it. The ISP side and the app keep streaming and see a short gap.
 *
 * direct: the raw writer is part of the running ISP, so only the writer itself is cycled.
 */
static void restart_capture(struct cam *c, const char *why)
{
	int t = CAP, ok = 1;
	double t0 = now_ms();
	c->restarts++;
	drain_off(c->cap, CAP);
	double off = now_ms();
	for (int i = 0; i < NBUF; i++) if (c->own[i] == IN_CAP) c->own[i] = NONE;
	if (c->c->cif) {
		if (c->cap >= 0) close(c->cap);
		ok = cap_open_queue(c) == 0;
	}
	ok = ok && q_cap_all(c) == 0;
	ok = ok && TRY(c, c->cap, VIDIOC_STREAMON, &t) == 0;
	c->rebase = 1;
	c->have_seq = 0;
	c->last_cap_ms = c->retry_ms = now_ms();
	logrl(ok ? L_WARN : L_ERR, c, &c->rl_reset, 20, 10000, "%s: raw capture reset %s in %.0f ms (stop %.0f)", why, ok ? "done" : "FAILED", c->retry_ms - t0, off - t0);
}

/* The ISP stopped returning readback buffers: drop what is queued there (the driver also forgets the
 * pending triggers) and start over. If the ISP itself is wedged, only the app's STREAMOFF resets it. */
static void restart_readback(struct cam *c, const char *why)
{
	int t = OUT;
	double t0 = now_ms();
	c->rd_resets++;
	xioctl(c->rd, VIDIOC_STREAMOFF, &t);
	TRY(c, c->rd, VIDIOC_STREAMON, &t);
	for (int i = 0; i < NBUF; i++) if (c->own[i] == IN_RD) { c->own[i] = NONE; q_cap(c, i); }
	c->inflight = 0;
	c->retry_rd_ms = now_ms();
	flog(L_WARN, c, "%s: readback reset in %.0f ms", why, c->retry_rd_ms - t0);
}

static int take_kick(volatile unsigned *k, int bit) { return __atomic_fetch_and(k, ~(1u << bit), __ATOMIC_RELAXED) >> bit & 1; }

static void check_stall(struct cam *c)
{
	double t = now_ms(), fps = c->fps;
	int is_cif = c->c->cif;
	/* a cif camera's sensor is ours alone, so silence is always a fault; a direct one's stops ~530 ms before STREAM_STOP */
	double lim = is_cif ? (fps < 50 ? 5000.0 / fps : 100) : STALL_MS > 5000.0 / fps ? STALL_MS : 5000.0 / fps;
	/* with an external trigger, silence just means nobody pulled it */
	int no_cap = !O.trigger && t - c->last_cap_ms > lim;
	int no_isp = c->inflight && t - c->oldest_rd_ms > STALL_MS;
	if ((no_cap || no_isp) && !c->stalled) {
		c->stalled = 1; c->stalls++;
		logrl(L_WARN, c, &c->rl_stall, 20, 10000, "STALL: %s%s (last seq %u, inflight %d)", no_cap ? "no raw frames " : "",
		      no_isp ? "ISP not finishing readback" : "", c->last_seq, c->inflight);
	} else if (!no_cap && !no_isp && !c->cap_fail && !c->rd_fail && c->stalled) {   /* a reset alone doesn't count, a frame does */
		c->stalled = 0;
		logrl(L_INFO, c, &c->rl_stall, 20, 10000, "stall cleared");
	}
	/* direct: silence alone may be the app stopping the sensor, so before STALL_MS look for a runaway, or for
	 * a session that never got its first frame (the writer may be running through the driver's dummy). */
	double quiet = t - c->last_cap_ms, frame = 1000.0 / fps;
	if (take_kick(&g_kick, c->idx)) restart_capture(c, "requested");
	else if (!is_cif && quiet > 3.5 * frame && runaway(c)) restart_capture(c, "RUNAWAY raw writer");
	else if (!is_cif && !O.trigger && !c->got_frame && quiet > 100 + 3 * frame && t - c->retry_ms > 500) restart_capture(c, "no first frame");
	else if (no_cap && t - c->retry_ms > (is_cif ? 500 : 2000)) {
		restart_capture(c, "no frames");
		if (++c->cap_fail >= 2) sensor_recover(c);
	}
	if (take_kick(&g_kick_rd, c->idx)) restart_readback(c, "requested");
	else if (no_isp && t - c->retry_rd_ms > 2000) {
		restart_readback(c, "ISP stuck");
		if (++c->rd_fail >= WEDGE_TRIES && !c->wedged) {
			c->wedged = 1; c->wedge_sessions++;
			flog(L_ERR, c, "ISP WEDGED: %d readback resets did not help, the app has to restart its stream", c->rd_fail);
		}
	}
}

static void *cam_thread(void *arg)
{
	struct cam *c = arg;
	thr_register(c->c->name);
	while (!g_stop) {
		struct pollfd pf[3] = { { c->ev, POLLPRI, 0 }, { c->cap, POLLIN, 0 }, { c->rd, POLLOUT, 0 } };
		const int online = O.mode == MODE_ONLINE;
		thr_beat();
		if (c->hang_ms) { int ms = c->hang_ms; c->hang_ms = 0; logc(c, "test hook: hanging for %d ms", ms); usleep(ms * 1000); }
		if (online) { pf[1] = (struct pollfd){ c->isp, POLLPRI, 0 }; pf[2].fd = -1; }
		/* poll() on an idle vb2 queue returns POLLERR at once, so only watch it when it can deliver */
		if (!c->inflight) pf[2].fd = -1;
		int r = poll(pf, c->streaming ? 3 : 1, c->streaming ? 20 : 200);
		if (r < 0) {
			if (errno == EINTR) continue;
			flog(L_ERR, c, "poll: %s", strerror(errno)); usleep(100000); continue;
		}
		if (r > 0 && (pf[0].revents & POLLPRI)) {
			struct v4l2_event e;
			while (!xioctl(c->ev, VIDIOC_DQEVENT, &e)) {
				if (e.type == CIFISP_V4L2_EVENT_STREAM_START) {
					if (c->streaming) cam_stop(c);
					if (cam_start(c) < 0) { flog(L_ERR, c, "start failed"); cam_stop(c); }
				} else if (e.type == CIFISP_V4L2_EVENT_STREAM_STOP) {
					cam_stop(c);
				}
				memset(&e, 0, sizeof(e));
			}
			continue;
		}
		if (!c->streaming) {
			if (c->dummy_dirty && now_ms() - c->idle_since > 500) set_dummy_size(c, 1);
			continue;
		}
		if (c->par_dirty) params_update(c);
		if (online) {   /* the kernel moves the frames; count them */
			struct v4l2_event e;
			while (!xioctl(c->isp, VIDIOC_DQEVENT, &e)) {
				if (e.type != V4L2_EVENT_FRAME_SYNC) continue;
				uint32_t s = e.u.frame_sync.frame_sequence;
				if (c->have_seq && s > c->last_seq + 1) c->gaps += s - c->last_seq - 1;
				c->have_seq = 1; c->last_seq = s; c->frames++; c->last_cap_ms = now_ms();
				note_frame(c, s, s, (uint64_t)e.timestamp.tv_sec * 1000000000ull + e.timestamp.tv_nsec);
			}
			int quiet = now_ms() - c->last_cap_ms > (c->fps < 6 ? 5000 / c->fps : STALL_MS) && !O.trigger;
			if (quiet && !c->stalled) { c->stalls++; flog(L_WARN, c, "STALL: no frames"); }
			c->stalled = quiet;
			continue;
		}
		if (r > 0) {
			int n = 0;
			while (c->inflight && pump_rd(c)) n++;
			while (pump_cap(c)) n++;
			if (!n) usleep(1000);   /* POLLERR during teardown: don't spin */
		}
		check_stall(c);
	}
	if (c->streaming) cam_stop(c);
	thr_done();
	return NULL;
}

static int cam_open(struct cam *c, const struct cam_cfg *cfg, int idx)
{
	pthread_mutexattr_t pi;
	memset(c, 0, sizeof(*c));
	c->c = cfg; c->idx = idx;
	c->isp = c->ev = c->params = c->cap = c->rd = c->basin = c->sen = -1;
	pthread_mutexattr_init(&pi);
	pthread_mutexattr_setprotocol(&pi, PTHREAD_PRIO_INHERIT);   /* the cam thread is realtime, the readers are not */
	pthread_mutex_init(&c->lk, &pi);
#define OPEN(var, path, fl) if ((c->var = open(path, O_RDWR | O_CLOEXEC | (fl))) < 0) { \
		flog(L_ERR, c, "%s: %s", path[0] ? path : #var " node missing", strerror(errno)); return -1; }
	int fd = open(cfg->params, O_RDWR | O_CLOEXEC | O_NONBLOCK);
	if (fd < 0) { flog(L_ERR, c, "%s: %s", cfg->params, strerror(errno)); return -1; }
	int bad = check_isp(c, fd);
	close(fd);
	if (bad) return -1;
	OPEN(sen, cfg->sensor_sd, 0);
	if (setup_sensor_format(c)) return -1;
	OPEN(isp, cfg->isp_sd, O_NONBLOCK);
	const int rb = O.mode == MODE_READBACK;
	if (!rb && cfg->cif) { flog(L_ERR, c, "--mode online: a camera behind rkcif always needs readback on ISP_V21"); return -1; }
	int l = topo_readback_link(cfg, rb);
	if (l < 0) { flog(L_ERR, c, "can't set up the rawrd2 -> isp link: %s", strerror(errno)); return -1; }
	if (l) logc(c, "%s rawrd2 -> isp link", rb ? "enabled" : "disabled");
	if (setup_isp_formats(c)) return -1;
	OPEN(ev, cfg->params, O_NONBLOCK);
	OPEN(params, cfg->params, O_NONBLOCK);
	if (rb) {
		OPEN(cap, cfg->rawcap, O_NONBLOCK);
		OPEN(rd, cfg->rawrd, O_NONBLOCK);
	}
	if (setup_isp_formats(c)) return -1;   /* powering up the pipeline may have reset them from the sensor */
	if (setup_sensor(c) || (rb && raw_setup(c))) return -1;
	set_dummy_size(c, 1);
	struct v4l2_event_subscription s = { .type = V4L2_EVENT_FRAME_SYNC };
	if (!rb && TRY(c, c->isp, VIDIOC_SUBSCRIBE_EVENT, &s) < 0) return -1;
	s.type = CIFISP_V4L2_EVENT_STREAM_START;
	if (TRY(c, c->ev, VIDIOC_SUBSCRIBE_EVENT, &s) < 0) return -1;
	s.type = CIFISP_V4L2_EVENT_STREAM_STOP;
	return TRY(c, c->ev, VIDIOC_SUBSCRIBE_EVENT, &s);
}

/* ---------------------------------------------------------------- main */
static void usage(int rc)
{
	fprintf(rc ? stderr : stdout,
		"rk-rawrd-feeder [options]              start it before the camera app; it keeps running across app restarts\n"
		"rk-rawrd-feeder ctl [-s SOCKET] CMD    talk to a running feeder (\"ctl help\" lists the commands)\n"
		"\n"
		"sensor    --fps N  --exposure LINES  --gain N (OV9281: 16..248)  --trigger internal|external\n"
		"          --width N --height N --format Y8|Y10|Y12|{RGGB,GRBG,GBRG,BGGR}{8,10,12}   (default: what the sensor is set to)\n"
		"cameras   --cam N[,N...] or --cams MASK (default: all with a sensor)  --list  --mode readback|online\n"
		"3A        --ae  --ae-target 0..255 (110)  --ae-max-exposure LINES  --ae-max-gain N  --awb  --sync-exposure\n"
		"image     --blc N (256)  --no-gamma  --iq FILE  --iq-force (ignore the file's enable flags)  --dump-params\n"
		"control   --ctrl [PATH] (default path " DEF_SOCK ")\n"
		"running   --report SEC (10, 0 = off)  --log text|json  --verbose  --no-rt  --watchdog SEC (10)  --dummy-mb N  --test-hooks\n");
	exit(rc);
}

static int num(const char *v, int lo, int hi)
{
	char *e;
	long n = strtol(v, &e, 0);
	if (e == v || *e || n < lo || n > hi) { fprintf(stderr, "bad number \"%s\" (%d..%d)\n", v, lo, hi); exit(2); }
	return n;
}

static int g_list, g_dump;
static void parse(int argc, char **argv)
{
	for (int i = 1; i < argc; i++) {
		const char *a = argv[i], *v = i + 1 < argc ? argv[i + 1] : NULL;
		if (!strcmp(a, "--no-gamma")) { O.gamma = 0; continue; }
		if (!strcmp(a, "--no-rt")) { O.rt = 0; continue; }
		if (!strcmp(a, "--ae")) { O.ae = 1; continue; }
		if (!strcmp(a, "--awb")) { O.awb = 1; continue; }
		if (!strcmp(a, "--sync-exposure")) { O.sync = 1; continue; }
		if (!strcmp(a, "--iq-force")) { O.iq_force = 1; continue; }
		if (!strcmp(a, "--verbose")) { O.verbose = 1; continue; }
		if (!strcmp(a, "--test-hooks")) { O.hooks = 1; continue; }
		if (!strcmp(a, "--list")) { g_list = 1; continue; }
		if (!strcmp(a, "--dump-params")) { g_dump = 1; continue; }
		if (!strcmp(a, "--help") || !strcmp(a, "-h")) usage(0);
		if (!strcmp(a, "--ctrl")) { O.ctrl = v && v[0] != '-' ? argv[++i] : DEF_SOCK; continue; }
		if (!v) usage(2);
		i++;
		if (!strcmp(a, "--fps")) O.fps = atof(v);
		else if (!strcmp(a, "--exposure")) O.exposure = num(v, 0, 1 << 24);
		else if (!strcmp(a, "--gain")) O.gain = num(v, 0, 1 << 24);
		else if (!strcmp(a, "--blc")) O.blc = num(v, 0, 4095);
		else if (!strcmp(a, "--cam")) {
			O.cams = 0;
			for (const char *p = v; *p; p++) {
				if (*p >= '0' && *p < '0' + MAXCAM) O.cams |= 1u << (*p - '0');
				else if (*p != ',') usage(2);
			}
			if (!O.cams) usage(2);
		}
		else if (!strcmp(a, "--cams")) O.cams = num(v, 1, (1 << MAXCAM) - 1);
		else if (!strcmp(a, "--report")) O.report = num(v, 0, 86400);
		else if (!strcmp(a, "--width")) O.width = num(v, 32, 8192);
		else if (!strcmp(a, "--height")) O.height = num(v, 32, 8192);
		else if (!strcmp(a, "--format")) {
			if (!strcasecmp(v, "GREY")) v = "Y8";
			for (int k = 0; k < NFMT; k++) if (!strcasecmp(v, FMTS[k].name)) O.fmt = &FMTS[k];
			if (!O.fmt) {
				fprintf(stderr, "--format %s: not a raw sensor format. NV12 and other output formats are chosen by the app on the mainpath/selfpath node\n", v);
				exit(2);
			}
		}
		else if (!strcmp(a, "--mode") && !strcmp(v, "readback")) O.mode = MODE_READBACK;
		else if (!strcmp(a, "--mode") && !strcmp(v, "online")) O.mode = MODE_ONLINE;
		else if (!strcmp(a, "--trigger") && !strcmp(v, "internal")) O.trigger = 0;
		else if (!strcmp(a, "--trigger") && !strcmp(v, "external")) O.trigger = 1;
		else if (!strcmp(a, "--log") && !strcmp(v, "text")) O.log_json = 0;
		else if (!strcmp(a, "--log") && !strcmp(v, "json")) O.log_json = 1;
		else if (!strcmp(a, "--ae-target")) O.ae_target = num(v, 1, 250);
		else if (!strcmp(a, "--ae-max-exposure")) O.ae_max_exp = num(v, 1, 1 << 24);
		else if (!strcmp(a, "--ae-max-gain")) O.ae_max_gain = num(v, 1, 1 << 24);
		else if (!strcmp(a, "--iq")) O.iq = v;
		else if (!strcmp(a, "--watchdog")) O.wd_sec = num(v, 5, 3600);
		else if (!strcmp(a, "--dummy-mb")) O.dummy_mb = num(v, 4, 256);
		else usage(2);
	}
	if (!(O.fps >= 1 && O.fps <= 1000)) usage(2);
	if (O.mode == MODE_ONLINE && (O.ae || O.awb)) { fprintf(stderr, "--ae/--awb need the raw frames, which --mode online never shows us\n"); exit(2); }
}

static int load_iq(int w, int h)
{
	char msg[512];
	iq_defaults(&Q);
	if (O.iq) {
		if (iq_load(O.iq, &Q, w, h, O.gain, O.iq_force, msg, sizeof(msg))) { flog(L_ERR, NULL, "%s", msg); return -1; }
		logc(NULL, "%s", msg);
	}
	iq_overrides(&Q);
	return 0;
}

/*
 * The ISP stayed wedged even though the app restarted its stream. Closing every node powers the ISP down, and
 * powering up resets it, so once all streams are stopped replace ourselves with a fresh process image. (Unbinding
 * the driver through sysfs is no option: rkisp never gives back a virtual ISP's slot, so a rebound rkisp-vir0
 * becomes device 2 and slot 0 stays a NULL pointer that several loops in the driver dereference.)
 */
static int reinit_due(double t)
{
	int wedged = 0; double idle = 1e9;
	for (int i = 0; i < ncam; i++) {
		if (C[i].streaming) return 0;
		if (C[i].wedge_sessions > wedged) wedged = C[i].wedge_sessions;
		if (t - C[i].idle_since < idle) idle = t - C[i].idle_since;
	}
	return wedged >= 2 ? idle > 1000 : wedged ? idle > 5000 : 0;
}

int main(int argc, char **argv)
{
	int rc = 0, reinit = 0, nfound;
	double last, sync_ms = 0;
	unsigned long long pf[MAXCAM] = { 0 };
	pthread_t wd;

	if (argc > 1 && !strcmp(argv[1], "ctl")) return ctl_main(argc - 2, argv + 2);
	parse(argc, argv);
	struct sigaction sa = { .sa_handler = on_sig };
	sigaction(SIGINT, &sa, NULL);
	sigaction(SIGTERM, &sa, NULL);
	sigaction(SIGUSR1, &sa, NULL);
	sigaction(SIGUSR2, &sa, NULL);
	sigaction(SIGRTMIN, &sa, NULL);
	signal(SIGPIPE, SIG_IGN);

	if (g_dump) {
		if (load_iq(O.width ? O.width : 1280, O.height ? O.height : 800)) return 1;
		iq_dump(stdout, &Q);
		return 0;
	}
	g_t0 = now_ms();
	nfound = topo_discover(CFG, MAXCAM);
	if (g_list) { topo_print(stdout, CFG, nfound); return nfound > 0 ? 0 : 1; }
	if (nfound <= 0) { flog(L_ERR, NULL, "no rkisp media device found"); return 1; }

	g_wake = eventfd(0, EFD_CLOEXEC | EFD_NONBLOCK);
	g_subfd = eventfd(0, EFD_CLOEXEC | EFD_NONBLOCK);
	thr_register("main");
	if (pthread_create(&wd, NULL, watchdog_thread, NULL)) return 1;

	unsigned seen = 0;
	for (int i = 0; i < nfound; i++) {
		if (O.cams && !(O.cams >> CFG[i].vir & 1)) continue;
		if (!CFG[i].sensor_sd[0] || !CFG[i].rawcap[0]) {
			flog(O.cams ? L_ERR : L_INFO, NULL, "%s: no sensor linked%s", CFG[i].name, O.cams ? "" : ", skipped");
			if (O.cams) return 1;
			continue;
		}
		seen |= 1u << CFG[i].vir;
		if (cam_open(&C[ncam], &CFG[i], ncam)) return 1;
		ncam++;
		thr_beat();
	}
	if (!ncam || (O.cams & ~seen)) { flog(L_ERR, NULL, "camera not found (wanted mask 0x%x, have 0x%x); try --list", O.cams, seen); return 1; }
	if (load_iq(C[0].w, C[0].h)) return 1;
	if (O.sync) sensor_sync(1);
	for (int i = 0; i < ncam; i++)
		if (O.awb && C[i].f->bayer < 0) flog(L_WARN, &C[i], "--awb: %s is a grey format, nothing to balance", C[i].f->name);
	for (int i = 0; i < ncam; i++) {
		if (pthread_create(&C[i].th, NULL, cam_thread, &C[i])) return 1;
		struct sched_param sp = { .sched_priority = 20 };
		if (O.rt && pthread_setschedparam(C[i].th, SCHED_FIFO, &sp))
			logc(&C[i], "no realtime priority (not root, no CAP_SYS_NICE?)");
	}
	if (O.ctrl && ctrl_start(O.ctrl)) { g_stop = 1; rc = 1; }
	if (!rc) { logc(NULL, "ready"); sd_notify("READY=1"); }
	last = now_ms();
	while (!g_stop) {
		struct pollfd w = { g_wake, POLLIN, 0 };
		uint64_t junk;
		poll(&w, 1, 200);
		if (read(g_wake, &junk, sizeof(junk)) < 0) { /* nothing pending */ }
		thr_beat();
		double t = now_ms();
		if (O.ae || O.awb) ae_step();
		if (O.sync && t - sync_ms > 1000) { sync_ms = t; sensor_sync(0); }   /* someone else may have used v4l2-ctl */
		if (reinit_due(t)) { reinit = 1; g_stop = 1; break; }
		if (!O.report || t - last < O.report * 1000.0) continue;
		for (int i = 0; i < ncam; i++) {
			struct cam *c = &C[i];
			if (!c->streaming) { pf[i] = c->frames; continue; }
			logc(c, "%.2f fps frames=%llu gaps=%llu seqback=%llu drops=%llu err=%llu overruns=%llu stalls=%llu restarts=%llu isp_max=%.1fms",
			     (c->frames - pf[i]) * 1000.0 / (t - last), c->frames, c->gaps, c->seqback, c->drops, c->errbufs,
			     c->overruns, c->stalls, c->restarts, c->lat_max);
			pf[i] = c->frames; c->lat_max = 0;
		}
		last = t;
	}
	if (!reinit) sd_notify("STOPPING=1");
	for (int i = 0; i < ncam; i++) pthread_join(C[i].th, NULL);
	if (O.ctrl) ctrl_stop();
	if (reinit) {
		char n[12];
		int k = getenv("RK_FEEDER_REINIT") ? atoi(getenv("RK_FEEDER_REINIT")) + 1 : 1;
		for (int i = 0; i < ncam; i++) if (C[i].nlat) k = 1;   /* the ISP has worked since the last one: count anew */
		if (k > MAX_REINIT) { flog(L_ERR, NULL, "the ISP is still wedged after %d re-initializations, giving up", MAX_REINIT); return 75; }
		snprintf(n, sizeof(n), "%d", k);
		setenv("RK_FEEDER_REINIT", n, 1);
		flog(L_WARN, NULL, "re-initializing to reset the ISP (attempt %d)", k);
		execv("/proc/self/exe", argv);
		flog(L_ERR, NULL, "exec: %s", strerror(errno));
		return 75;
	}
	for (int i = 0; i < ncam; i++) set_dummy_size(&C[i], 0);   /* driver default again */
	g_wd_quit = 1;
	pthread_join(wd, NULL);
	return rc;
}
