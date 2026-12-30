/*
 * feeder - minimal replacement for rkaiq_3A_server on RK3566 (ISP_V21), dual OV9281.
 *
 * On this SoC, with two sensors sharing the ISP, BOTH paths run in "readback" mode:
 *
 *   vir0: dphy1 -> csi -> rkisp_rawwr2 (DDR) -> [feeder] -> rkisp_rawrd2 -> ISP -> main/selfpath
 *   vir1: dphy2 -> csi2 host -> rkcif video0 (DDR) -> [feeder] -> rkisp_rawrd2 -> ISP -> main/selfpath
 *
 * Per camera the feeder
 *   1. waits for the driver's STREAM_START event (sent when an app does STREAMON on main/selfpath),
 *   2. queues ONE static params buffer (the driver blocks the app's STREAMON until it arrives;
 *      registers are cached per virtual ISP, so nothing has to be re-sent per frame),
 *   3. moves every raw buffer: DQBUF capture -> QBUF rawrd2 (dma-buf, zero copy) ->
 *      RKISP_CMD_TRIGGER_READ_BACK, and hands it back to capture when the ISP is done with it,
 *   4. tears down on STREAM_STOP.
 * No statistics, no AE/AWB: exposure/gain/fps are plain sensor V4L2 controls and can be changed
 * at any time by any process (v4l2-ctl -d /dev/v4l-subdevN -c exposure=...).
 */
#define _GNU_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <pthread.h>
#include <sched.h>
#include <signal.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>
#define BIT_ULL(n) (1ULL << (n))   /* used by the Rockchip headers, kernel-internal */
#include <linux/dma-heap.h>
#include <linux/media.h>
#include <linux/v4l2-subdev.h>
#include <linux/videodev2.h>
#include <linux/rk-isp1-config.h>
#include <linux/rk-isp21-config.h>

#ifndef V4L2_BUF_TYPE_META_OUTPUT   /* toolchain headers predate it (enum value in kernels >= 4.20) */
#define V4L2_BUF_TYPE_META_OUTPUT 14
#endif

#define W 1280
#define H 800
#define NBUF 6            /* raw buffers per camera */
/*
 * A raw frame is 1433600 bytes, exactly 350 pages, and the kernel's own buffers are exactly that
 * big. When the MIPI link glitches (packet/CRC error, lost frame end) the ISP's raw writer runs past
 * the end, hits an unmapped IOVA, and the IOMMU fault repeats forever ("Page fault at 0xffd5e000":
 * buffer base 0xffc00000 + 0x15e000). That is the "ISP stall". So allocate the buffers ourselves with
 * room for more than one extra frame; a canary in the padding tells us when it happened.
 */
#define RAW_ALLOC (4u << 20)
#define CANARY 0x5afec0de12345678ull
#define CANARY_STEP 65536
/*
 * A worse glitch on vir0 (which has no rkcif in front, the ISP's own raw writer takes the MIPI data)
 * loses the frame end for good. The writer then never stops: it runs linearly up the IOVA space, through
 * our other raw buffers and the driver's 2048000-byte dummy buffer that sits right above them, until the
 * first unmapped page ("Page fault at 0xfedf4400"). The IOMMU stalls the write and retries forever, which
 * wedges the ISP for both cameras, and the fault interrupts (3 console lines each, all on CPU0) take
 * the board down with it. So:
 *   - map_basin() puts 128 MB of harmless mappings (one 4 MB buffer, mapped 32 times) directly above our
 *     raw buffers: 1.5 s of runaway at 60 fps, 0.7 s at 120. restart_capture() resets the writer long before.
 *   - Until our capture queue starts, the writer runs into the driver's own dummy buffer. That is one page
 *     mapped over and over, sized from the largest format set on any linked ISP video node, so a big
 *     format on the unused rawwr3 node enlarges it (set_dummy_size()).
 * All of these stay mapped for as long as the feeder runs. Never unmap the vir0 raw buffers between app
 * sessions: if vir0 restarts while vir1 keeps the ISP running, the driver starts the raw writer on the
 * address of the previous session.
 */
#define BASIN_MAPS 32          /* x RAW_ALLOC */
#define DUMMY_STRIDE 83712u    /* x 800 lines = 67 MB; costs ~50 ms once at the app's STREAMON */
#define MAX_INFLIGHT 2    /* raw frames handed to the ISP at once; beyond that drop, don't queue latency */
#define STALL_MS 800    /* above the ~530 ms a normal STREAMOFF takes */

struct cam_cfg {
	const char *name, *media, *isp_sd, *sensor_sd, *params, *rawcap, *rawrd;
	const char *spare0, *spare3;   /* unused raw writer nodes (rawwr0, rawwr3) of an ISP fed by MIPI directly */
};
static const struct cam_cfg CFG[2] = {
	{ "vir0", "/dev/media1", "/dev/v4l-subdev0", "/dev/v4l-subdev3", "/dev/video17", "/dev/video11", "/dev/video15", "/dev/video10", "/dev/video12" },
	{ "vir1", "/dev/media2", "/dev/v4l-subdev7", "/dev/v4l-subdev6", "/dev/video27", "/dev/video0",  "/dev/video25", NULL, NULL },
};

static struct { double fps; int exposure, gain, blc, gamma, report, rt; unsigned cams; } O = {
	.fps = 60, .exposure = 0, .gain = 0, .blc = 256, .gamma = 1, .report = 10, .rt = 1, .cams = 3,
};
static volatile sig_atomic_t g_stop;
/* Test hooks: SIGUSR1 exercises the raw capture reset, SIGUSR2 the readback reset (bit per camera). */
static volatile sig_atomic_t g_kick, g_kick_rd;
static void on_sig(int s) { if (s == SIGUSR1) g_kick = 3; else if (s == SIGUSR2) g_kick_rd = 3; else g_stop = 1; }

enum owner { NONE, IN_CAP, IN_RD };   /* which queue holds a raw buffer; NONE = ours, to be requeued */

struct cam {
	const struct cam_cfg *c;
	int isp, ev, params, cap, rd, basin;
	int dmabuf[NBUF];
	unsigned char *pad[NBUF];  /* CPU view of the padding only; the image itself is never touched */
	struct v4l2_plane_pix_format pix;
	int streaming;
	/* tracking */
	enum owner own[NBUF];
	int inflight;
	double last_cap_ms, oldest_rd_ms;
	uint32_t last_seq, seq_base, last_id; int have_seq, got_frame;   /* got_frame: in this session; frame ids stay monotonic across a restart */
	double retry_ms, retry_rd_ms; int rebase;
	int stalled;
	/* counters (read by the reporter thread; approximate is fine) */
	volatile unsigned long long frames, gaps, drops, errbufs, stalls, overruns, seqback, restarts, sessions;
	volatile double lat_max;   /* raw frame done -> rawrd buffer released by ISP */
	double trig_ms[NBUF];
	pthread_t th;
};
static struct cam C[2];

static double now_ms(void)
{
	struct timespec t;
	clock_gettime(CLOCK_MONOTONIC, &t);
	return t.tv_sec * 1e3 + t.tv_nsec / 1e6;
}

static void logc(struct cam *c, const char *fmt, ...)
{
	char b[512];
	va_list ap;
	va_start(ap, fmt);
	vsnprintf(b, sizeof(b), fmt, ap);
	va_end(ap);
	fprintf(stderr, "[%.3f] %s: %s\n", now_ms() / 1e3, c ? c->c->name : "feeder", b);
}

static int xioctl(int fd, unsigned long req, void *arg)
{
	int r;
	do r = ioctl(fd, req, arg); while (r < 0 && errno == EINTR);
	return r;
}
#define TRY(c, fd, req, arg) ({ int _r = xioctl(fd, req, arg); \
	if (_r < 0) { logc(c, "%s failed: %s", #req, strerror(errno)); } \
	_r; })

/* ---------------------------------------------------------------- media graph */
static int find_entity(int m, const char *name, struct media_entity_desc *out)
{
	__u32 id = 0;
	for (;;) {
		memset(out, 0, sizeof(*out));
		out->id = id | MEDIA_ENT_ID_FLAG_NEXT;
		if (xioctl(m, MEDIA_IOC_ENUM_ENTITIES, out) < 0) return -1;
		if (!strcmp(out->name, name)) return 0;
		id = out->id;
	}
}

/* rawrd2 -> isp must be enabled: it selects manual (userspace) readback triggering. */
static int enable_readback_link(struct cam *c)
{
	struct media_entity_desc rd, isp;
	int m = open(c->c->media, O_RDWR | O_CLOEXEC), ret = -1;
	if (m < 0) { logc(c, "%s: %s", c->c->media, strerror(errno)); return -1; }
	if (find_entity(m, "rkisp_rawrd2_s", &rd) || find_entity(m, "rkisp-isp-subdev", &isp)) {
		logc(c, "ISP entities not found on %s", c->c->media);
		goto out;
	}
	struct media_link_desc l[16];
	struct media_links_enum le = { .entity = rd.id, .links = l };
	if (rd.links > 16) goto out;
	if (TRY(c, m, MEDIA_IOC_ENUM_LINKS, &le) < 0) goto out;
	for (int i = 0; i < rd.links; i++) {
		if (l[i].sink.entity != isp.id) continue;
		if (l[i].flags & MEDIA_LNK_FL_ENABLED) { ret = 0; goto out; }
		l[i].flags |= MEDIA_LNK_FL_ENABLED;
		ret = TRY(c, m, MEDIA_IOC_SETUP_LINK, &l[i]);
		if (!ret) logc(c, "enabled rawrd2 -> isp link");
	}
out:
	close(m);
	return ret;
}

static int setup_isp_formats(struct cam *c)
{
	struct v4l2_subdev_format f = { .which = V4L2_SUBDEV_FORMAT_ACTIVE, .pad = 0 };
	if (TRY(c, c->isp, VIDIOC_SUBDEV_G_FMT, &f) < 0) return -1;
	if (f.format.code != MEDIA_BUS_FMT_Y10_1X10 || f.format.width != W || f.format.height != H) {
		f.format.code = MEDIA_BUS_FMT_Y10_1X10; f.format.width = W; f.format.height = H;
		f.format.field = V4L2_FIELD_NONE;
		if (TRY(c, c->isp, VIDIOC_SUBDEV_S_FMT, &f) < 0) return -1;
		logc(c, "isp sink set to Y10 %dx%d", W, H);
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
static int set_ctrl(struct cam *c, int fd, __u32 id, int v, const char *n)
{
	struct v4l2_control ct = { .id = id, .value = v };
	if (xioctl(fd, VIDIOC_S_CTRL, &ct) < 0) { logc(c, "set %s=%d: %s", n, v, strerror(errno)); return -1; }
	return 0;
}
static int get_ctrl(int fd, __u32 id)
{
	struct v4l2_control ct = { .id = id };
	return xioctl(fd, VIDIOC_G_CTRL, &ct) < 0 ? -1 : ct.value;
}

/* 120 fps sensor mode; lower rates by stretching vertical blanking (short readout, less skew). */
static int setup_sensor(struct cam *c)
{
	int fd = open(c->c->sensor_sd, O_RDWR | O_CLOEXEC);
	if (fd < 0) { logc(c, "%s: %s", c->c->sensor_sd, strerror(errno)); return -1; }
	struct v4l2_subdev_frame_interval fi = { .interval = { 1, 120 } };
	if (xioctl(fd, VIDIOC_SUBDEV_S_FRAME_INTERVAL, &fi) < 0)
		logc(c, "S_FRAME_INTERVAL 1/120: %s%s", strerror(errno), errno == EBUSY ? " (sensor already streaming)" : "");
	int hb = get_ctrl(fd, V4L2_CID_HBLANK);
	struct v4l2_ext_control ec = { .id = V4L2_CID_PIXEL_RATE };
	struct v4l2_ext_controls ecs = { .which = V4L2_CTRL_WHICH_CUR_VAL, .count = 1, .controls = &ec };
	struct v4l2_queryctrl qv = { .id = V4L2_CID_VBLANK };
	if (hb < 0 || xioctl(fd, VIDIOC_G_EXT_CTRLS, &ecs) < 0 || xioctl(fd, VIDIOC_QUERYCTRL, &qv) < 0) {
		logc(c, "sensor timing controls missing"); close(fd); return -1;
	}
	/* The driver's hblank/pixel_rate don't describe the real line time; vblank at its
	 * minimum in this mode is the 120.6 fps timing, so scale the frame length from that. */
	int vts120 = H + qv.minimum;
	int vb = O.fps >= 119 ? qv.minimum : (int)(vts120 * 120.6 / O.fps + 0.5) - H;
	set_ctrl(c, fd, V4L2_CID_VBLANK, vb, "vblank");
	if (O.exposure) set_ctrl(c, fd, V4L2_CID_EXPOSURE, O.exposure, "exposure");
	if (O.gain) set_ctrl(c, fd, V4L2_CID_ANALOGUE_GAIN, O.gain, "analogue_gain");
	logc(c, "sensor: vblank=%d (~%.1f fps) exposure=%d gain=%d", get_ctrl(fd, V4L2_CID_VBLANK),
	     vts120 * 120.6 / (H + vb), get_ctrl(fd, V4L2_CID_EXPOSURE), get_ctrl(fd, V4L2_CID_ANALOGUE_GAIN));
	close(fd);
	return 0;
}

/* ---------------------------------------------------------------- static ISP params */
static void fill_params(struct isp21_isp_params_cfg *p)
{
	/* 12-bit output curve taken from the OV9281 IQ file, at the ISP's fixed 45 x-positions */
	static const __u16 gamma[ISP2X_GAMMA_OUT_MAX_SAMPLES] = {
		0, 6, 11, 17, 22, 28, 33, 39, 44, 55, 66, 77, 88, 109, 130, 150, 170, 210, 248, 286, 323, 393,
		460, 525, 586, 702, 809, 909, 1002, 1172, 1325, 1462, 1588, 1811, 2004, 2174, 2327, 2590, 2813,
		3006, 3177, 3467, 3708, 3915, 4095 };
	const __u64 all = ISP2X_MODULE_DPCC | ISP2X_MODULE_BLS | ISP2X_MODULE_SDG | ISP2X_MODULE_LSC |
		ISP2X_MODULE_AWB_GAIN | ISP2X_MODULE_DEBAYER | ISP2X_MODULE_CCM | ISP2X_MODULE_GOC |
		ISP2X_MODULE_CPROC | ISP2X_MODULE_IE | ISP2X_MODULE_DRC | ISP2X_MODULE_GIC | ISP2X_MODULE_DHAZ |
		ISP2X_MODULE_3DLUT | ISP2X_MODULE_LDCH | ISP2X_MODULE_YNR | ISP2X_MODULE_CNR | ISP2X_MODULE_SHARP |
		ISP2X_MODULE_BAYNR | ISP2X_MODULE_BAY3D | ISP2X_MODULE_RAWAE0 | ISP2X_MODULE_RAWAE1 |
		ISP2X_MODULE_RAWAE2 | ISP2X_MODULE_RAWAE3 | ISP2X_MODULE_RAWHIST0 | ISP2X_MODULE_RAWHIST1 |
		ISP2X_MODULE_RAWHIST2 | ISP2X_MODULE_RAWHIST3 | ISP2X_MODULE_RAWAWB | ISP2X_MODULE_RAWAF;

	memset(p, 0, sizeof(*p));
	p->module_en_update = all;      /* everything not in module_ens is switched off */
	if (O.blc) {
		struct isp2x_bls_fixed_val *b = &p->others.bls_cfg.fixed_val;
		b->r = b->gr = b->gb = b->b = O.blc;
		p->module_ens |= ISP2X_MODULE_BLS;
		p->module_cfg_update |= ISP2X_MODULE_BLS;
	}
	if (O.gamma) {
		memcpy(p->others.gammaout_cfg.gamma_y, gamma, sizeof(gamma));
		p->module_ens |= ISP2X_MODULE_GOC;
		p->module_cfg_update |= ISP2X_MODULE_GOC;
	}
	/* Debayer stays off (grey sensor); CSM: the driver's full-range BT.601 default is used. */
}

static int params_start(struct cam *c)
{
	struct v4l2_requestbuffers rb = { .count = 2, .type = V4L2_BUF_TYPE_META_OUTPUT, .memory = V4L2_MEMORY_MMAP };
	struct v4l2_buffer b = { .index = 0, .type = V4L2_BUF_TYPE_META_OUTPUT, .memory = V4L2_MEMORY_MMAP };
	int type = V4L2_BUF_TYPE_META_OUTPUT;
	if (TRY(c, c->params, VIDIOC_REQBUFS, &rb) < 0 || TRY(c, c->params, VIDIOC_QUERYBUF, &b) < 0) return -1;
	/* Driver quirk: it sizes the buffer as isp2x_isp_params_cfg (10402 bytes) but reads
	 * isp21_isp_params_cfg (10475). The allocation is whole pages, so the tail is really there. */
	if (((b.length + 4095) & ~4095u) < sizeof(struct isp21_isp_params_cfg)) { logc(c, "params buffer too small (%u)", b.length); return -1; }
	void *m = mmap(NULL, b.length, PROT_READ | PROT_WRITE, MAP_SHARED, c->params, b.m.offset);
	if (m == MAP_FAILED) { logc(c, "params mmap: %s", strerror(errno)); return -1; }
	fill_params(m);
	munmap(m, b.length);
	b.bytesused = b.length;
	/* STREAMON before QBUF: the driver only wakes the app's blocked STREAMON from the QBUF path. The
	 * other order loses that wakeup about half the time and costs its full 1 s timeout. */
	if (TRY(c, c->params, VIDIOC_STREAMON, &type) < 0) return -1;
	return TRY(c, c->params, VIDIOC_QBUF, &b);
}

static void params_stop(struct cam *c)
{
	int type = V4L2_BUF_TYPE_META_OUTPUT;
	struct v4l2_requestbuffers rb = { .count = 0, .type = V4L2_BUF_TYPE_META_OUTPUT, .memory = V4L2_MEMORY_MMAP };
	xioctl(c->params, VIDIOC_STREAMOFF, &type);
	xioctl(c->params, VIDIOC_REQBUFS, &rb);  /* a fresh REQBUFS re-arms "first params" for the next start */
}

/* Size of the driver's dummy buffer; it is allocated at the app's first STREAMON. 0 = driver default. */
static void set_dummy_size(struct cam *c, unsigned stride)
{
	struct v4l2_format f = { .type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE };
	if (!c->c->spare3) return;
	int fd = open(c->c->spare3, O_RDWR | O_CLOEXEC);
	if (fd < 0) { logc(c, "%s: %s", c->c->spare3, strerror(errno)); return; }
	f.fmt.pix_mp.width = W; f.fmt.pix_mp.height = H; f.fmt.pix_mp.field = V4L2_FIELD_NONE;
	f.fmt.pix_mp.pixelformat = V4L2_PIX_FMT_Y10; f.fmt.pix_mp.num_planes = 1;
	f.fmt.pix_mp.plane_fmt[0].bytesperline = stride;
	if (!TRY(c, fd, VIDIOC_S_FMT, &f) && stride && f.fmt.pix_mp.plane_fmt[0].bytesperline != stride)
		logc(c, "WARNING: dummy buffer size not accepted (stride %u)", f.fmt.pix_mp.plane_fmt[0].bytesperline);
	close(fd);
}

/* ---------------------------------------------------------------- raw buffer plumbing */
#define CAP V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE
#define OUT V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE

/* Clean+invalidate one line by address (allowed from EL0), far cheaper than a whole-buffer sync ioctl. */
static inline void flush_line(volatile void *p)
{
	__asm__ volatile("dc civac, %0\n\tdsb sy" : : "r"(p) : "memory");
}
static void canary_set(struct cam *c, int i)
{
	for (unsigned o = 0; o < RAW_ALLOC - c->pix.sizeimage; o += CANARY_STEP) {
		volatile __u64 *p = (volatile __u64 *)(c->pad[i] + o);
		*p = CANARY;
		flush_line(p);
	}
}
/* bytes written past the frame (rounded to CANARY_STEP), 0 if none */
static unsigned canary_check(struct cam *c, int i)
{
	unsigned hit = 0;
	for (unsigned o = 0; o < RAW_ALLOC - c->pix.sizeimage; o += CANARY_STEP) {
		volatile __u64 *p = (volatile __u64 *)(c->pad[i] + o);
		flush_line(p);
		if (*p == CANARY) break;
		hit = o + CANARY_STEP;
	}
	return hit;
}

/*
 * Did the raw writer run away? True if a buffer it owns was written all the way to its far end, more than
 * 2.6 MB past the frame. Unlike "no frames for a while" this can't be confused with a normal sensor stop.
 */
static int runaway(struct cam *c)
{
	const unsigned last = (RAW_ALLOC - c->pix.sizeimage - 1) / CANARY_STEP * CANARY_STEP;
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
	struct v4l2_plane p = { .m.fd = dmabuf, .length = RAW_ALLOC };
	struct v4l2_buffer b = { .type = type, .memory = V4L2_MEMORY_DMABUF, .index = index, .m.planes = &p, .length = 1 };
	return TRY(c, fd, VIDIOC_PREPARE_BUF, &b);
}

/*
 * vir0 only. The kernel places every new mapping directly below the previous one, so mapping the basin
 * first and raw buffers 0..NBUF-1 next gives (top down) basin, buf 0, buf 1, ... The queue that holds the
 * basin mappings is never started.
 */
static int map_basin(struct cam *c, int heap)
{
	struct dma_heap_allocation_data d = { .len = RAW_ALLOC, .fd_flags = O_RDWR | O_CLOEXEC };
	struct v4l2_format f = { .type = CAP };
	if (!c->c->spare0) return 0;
	if ((c->basin = open(c->c->spare0, O_RDWR | O_CLOEXEC)) < 0) { logc(c, "%s: %s", c->c->spare0, strerror(errno)); return -1; }
	f.fmt.pix_mp.width = W; f.fmt.pix_mp.height = H; f.fmt.pix_mp.field = V4L2_FIELD_NONE;
	f.fmt.pix_mp.pixelformat = V4L2_PIX_FMT_Y10; f.fmt.pix_mp.num_planes = 1;
	if (TRY(c, c->basin, VIDIOC_S_FMT, &f) < 0 || reqbufs(c, c->basin, CAP, BASIN_MAPS) < 0) return -1;
	if (TRY(c, heap, DMA_HEAP_IOCTL_ALLOC, &d) < 0) return -1;
	for (int i = 0; i < BASIN_MAPS; i++) if (map_buf(c, c->basin, CAP, i, d.fd) < 0) return -1;
	close(d.fd);   /* the queue keeps its own references */
	for (int i = 0; i < NBUF; i++) if (map_buf(c, c->cap, CAP, i, c->dmabuf[i]) < 0) return -1;
	return 0;
}

static int raw_setup(struct cam *c)
{
	struct v4l2_format f = { .type = CAP };
	f.fmt.pix_mp.width = W; f.fmt.pix_mp.height = H; f.fmt.pix_mp.field = V4L2_FIELD_NONE;
	f.fmt.pix_mp.pixelformat = V4L2_PIX_FMT_Y10; f.fmt.pix_mp.num_planes = 1;
	if (TRY(c, c->cap, VIDIOC_S_FMT, &f) < 0) return -1;
	if (f.fmt.pix_mp.width != W || f.fmt.pix_mp.height != H || f.fmt.pix_mp.pixelformat != V4L2_PIX_FMT_Y10) {
		logc(c, "raw capture format rejected"); return -1;
	}
	c->pix = f.fmt.pix_mp.plane_fmt[0];
	struct v4l2_format o = { .type = OUT };
	o.fmt.pix_mp = f.fmt.pix_mp;
	o.fmt.pix_mp.quantization = 0;
	if (TRY(c, c->rd, VIDIOC_S_FMT, &o) < 0) return -1;
	if (o.fmt.pix_mp.plane_fmt[0].bytesperline != c->pix.bytesperline ||
	    o.fmt.pix_mp.plane_fmt[0].sizeimage > c->pix.sizeimage) {
		logc(c, "stride mismatch: capture %u/%u, readback %u/%u", c->pix.bytesperline, c->pix.sizeimage,
		     o.fmt.pix_mp.plane_fmt[0].bytesperline, o.fmt.pix_mp.plane_fmt[0].sizeimage);
		return -1;
	}
	if (reqbufs(c, c->cap, CAP, NBUF) < 0) return -1;
	int heap = open("/dev/dma_heap/system", O_RDWR | O_CLOEXEC);
	if (heap < 0) { logc(c, "/dev/dma_heap/system: %s", strerror(errno)); return -1; }
	for (int i = 0; i < NBUF; i++) {
		struct dma_heap_allocation_data d = { .len = RAW_ALLOC, .fd_flags = O_RDWR | O_CLOEXEC };
		if (TRY(c, heap, DMA_HEAP_IOCTL_ALLOC, &d) < 0) { close(heap); return -1; }
		c->dmabuf[i] = d.fd;
		c->pad[i] = mmap(NULL, RAW_ALLOC - c->pix.sizeimage, PROT_READ | PROT_WRITE, MAP_SHARED, d.fd, c->pix.sizeimage);
		if (c->pad[i] == MAP_FAILED) { logc(c, "pad mmap: %s", strerror(errno)); close(heap); return -1; }
		canary_set(c, i);
	}
	int r = map_basin(c, heap);
	close(heap);
	return r < 0 ? r : reqbufs(c, c->rd, OUT, NBUF);
}

static int q_cap(struct cam *c, int i)
{
	struct v4l2_plane p = { .m.fd = c->dmabuf[i], .length = RAW_ALLOC };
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
	struct v4l2_plane p = { .m.fd = c->dmabuf[i], .length = RAW_ALLOC, .bytesused = c->pix.sizeimage };
	struct v4l2_buffer b = { .type = OUT, .memory = V4L2_MEMORY_DMABUF, .index = i, .m.planes = &p, .length = 1,
				 .timestamp = ts, .field = V4L2_FIELD_NONE };
	int r = TRY(c, c->rd, VIDIOC_QBUF, &b);
	if (!r) c->own[i] = IN_RD;
	return r;
}

static int cam_start(struct cam *c)
{
	int t;
	logc(c, "stream start");
	c->inflight = 0; c->have_seq = c->got_frame = 0; c->stalled = 0; c->seq_base = 0; c->last_id = 0; c->retry_ms = c->retry_rd_ms = 0; c->rebase = 0;
	/* Params first: the app's STREAMON holds the ISP device lock until these arrive. */
	if (params_start(c) < 0) return -1;
	t = OUT;
	memset(c->own, 0, sizeof(c->own));
	if (TRY(c, c->rd, VIDIOC_STREAMON, &t) < 0) return -1;
	if (q_cap_all(c) < 0) return -1;
	t = CAP;
	if (TRY(c, c->cap, VIDIOC_STREAMON, &t) < 0) return -1;   /* vir0: waits for the app's STREAMON to finish */
	c->streaming = 1; c->sessions++;
	c->last_cap_ms = now_ms();
	logc(c, "running");
	return 0;
}

static void cam_stop(struct cam *c)
{
	int t;
	params_stop(c);     /* first: the driver waits for it (up to 1 s) */
	t = CAP; xioctl(c->cap, VIDIOC_STREAMOFF, &t);
	t = OUT; xioctl(c->rd, VIDIOC_STREAMOFF, &t);
	c->streaming = 0; c->inflight = 0;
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
	c->inflight--;
	c->oldest_rd_ms = now_ms();
	c->own[b.index] = NONE;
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
	if (b.flags & V4L2_BUF_FLAG_ERROR) { c->errbufs++; q_cap(c, b.index); return 1; }
	unsigned over = canary_check(c, b.index);
	if (over) {
		c->overruns++;
		logc(c, "raw DMA OVERRUN: up to %u bytes past the frame, seq %u (absorbed, frame dropped)", over, b.sequence);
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
	TRY(c, c->isp, RKISP_CMD_TRIGGER_READ_BACK, &tg);
	c->frames++;
	return 1;
}

/* Capture-side queue setup, also needed again after reopening the node. */
static int cap_open_queue(struct cam *c)
{
	struct v4l2_format f = { .type = CAP };
	struct v4l2_requestbuffers rb = { .count = NBUF, .type = CAP, .memory = V4L2_MEMORY_DMABUF };
	if ((c->cap = open(c->c->rawcap, O_RDWR | O_CLOEXEC | O_NONBLOCK)) < 0) {
		logc(c, "reopen %s: %s", c->c->rawcap, strerror(errno)); return -1;
	}
	f.fmt.pix_mp.width = W; f.fmt.pix_mp.height = H; f.fmt.pix_mp.field = V4L2_FIELD_NONE;
	f.fmt.pix_mp.pixelformat = V4L2_PIX_FMT_Y10; f.fmt.pix_mp.num_planes = 1;
	if (TRY(c, c->cap, VIDIOC_S_FMT, &f) < 0 || TRY(c, c->cap, VIDIOC_REQBUFS, &rb) < 0) return -1;
	return 0;
}

/*
 * Raw capture resets. Buffers still on the readback queue stay there; pump_rd() hands them to the new
 * capture queue when the ISP is done. The driver waits at most 500 ms for a frame end in STREAMOFF.
 *
 * vir1: a bad enough MIPI glitch wedges the rkcif DMA for good ("csi bandwidth lack"): frame starts still
 * arrive, frame ends never do. STREAMOFF/STREAMON does not help, because on this chip the driver only
 * resets the block when it powers up. We are its only user, so closing the node powers it down and
 * reopening resets it. The ISP side and the app keep streaming and see a short gap.
 *
 * vir0: the raw writer is part of the running ISP, so only the writer itself is cycled.
 */
static void restart_capture(struct cam *c, const char *why)
{
	int t = CAP, ok = 1;
	double t0 = now_ms();
	c->restarts++;
	xioctl(c->cap, VIDIOC_STREAMOFF, &t);
	double off = now_ms();
	for (int i = 0; i < NBUF; i++) if (c->own[i] == IN_CAP) c->own[i] = NONE;
	if (c->c == &CFG[1]) {
		close(c->cap);
		ok = cap_open_queue(c) == 0;
	}
	ok = ok && q_cap_all(c) == 0;
	ok = ok && TRY(c, c->cap, VIDIOC_STREAMON, &t) == 0;
	c->rebase = 1;
	c->have_seq = 0;
	c->last_cap_ms = c->retry_ms = now_ms();
	logc(c, "%s: raw capture reset %s in %.0f ms (stop %.0f)", why, ok ? "done" : "FAILED", c->retry_ms - t0, off - t0);
}

/* The ISP stopped returning readback buffers: drop what is queued there (the driver also forgets the
 * pending triggers) and start over. If the ISP itself is wedged, only the app's STREAMOFF resets it. */
static void restart_readback(struct cam *c, const char *why)
{
	int t = OUT;
	double t0 = now_ms();
	xioctl(c->rd, VIDIOC_STREAMOFF, &t);
	TRY(c, c->rd, VIDIOC_STREAMON, &t);
	for (int i = 0; i < NBUF; i++) if (c->own[i] == IN_RD) { c->own[i] = NONE; q_cap(c, i); }
	c->inflight = 0;
	c->retry_rd_ms = now_ms();
	logc(c, "%s: readback reset in %.0f ms (if this repeats, the app has to restart its stream)", why, c->retry_rd_ms - t0);
}

static void check_stall(struct cam *c)
{
	double t = now_ms();
	int is_cif = c->c == &CFG[1], bit = 1 << is_cif;
	/* vir1's sensor is ours alone, so silence is always a fault; vir0's stops ~530 ms before STREAM_STOP */
	double lim = is_cif ? (O.fps < 50 ? 5000.0 / O.fps : 100) : STALL_MS;
	int no_cap = t - c->last_cap_ms > lim;
	int no_isp = c->inflight && t - c->oldest_rd_ms > STALL_MS;
	if ((no_cap || no_isp) && !c->stalled) {
		c->stalled = 1; c->stalls++;
		logc(c, "STALL: %s%s (last seq %u, inflight %d)", no_cap ? "no raw frames " : "",
		     no_isp ? "ISP not finishing readback" : "", c->last_seq, c->inflight);
	} else if (!no_cap && !no_isp && c->stalled) {
		c->stalled = 0;
		logc(c, "stall cleared");
	}
	/* vir0: silence alone may be the app stopping the sensor, so before STALL_MS look for a runaway, or for
	 * a session that never got its first frame (the writer may be running through the driver's dummy). */
	double quiet = t - c->last_cap_ms, frame = 1000.0 / O.fps;
	if (g_kick & bit) { g_kick &= ~bit; restart_capture(c, "requested"); }
	else if (!is_cif && quiet > 3.5 * frame && runaway(c)) restart_capture(c, "RUNAWAY raw writer");
	else if (!is_cif && !c->got_frame && quiet > 100 + 3 * frame && t - c->retry_ms > 500) restart_capture(c, "no first frame");
	else if (no_cap && t - c->retry_ms > (is_cif ? 500 : 2000)) restart_capture(c, "no frames");
	if ((g_kick_rd & bit) || (no_isp && t - c->retry_rd_ms > 2000)) {
		restart_readback(c, g_kick_rd & bit ? "requested" : "ISP stuck");
		g_kick_rd &= ~bit;
	}
}

static void *cam_thread(void *arg)
{
	struct cam *c = arg;
	while (!g_stop) {
		struct pollfd pf[3] = { { c->ev, POLLPRI, 0 }, { c->cap, POLLIN, 0 }, { c->rd, POLLOUT, 0 } };
		/* poll() on an idle vb2 queue returns POLLERR at once, so only watch it when it can deliver */
		if (!c->inflight) pf[2].fd = -1;
		int r = poll(pf, c->streaming ? 3 : 1, c->streaming ? 20 : 200);
		if (r < 0 && errno != EINTR) { logc(c, "poll: %s", strerror(errno)); break; }
		if (r > 0 && (pf[0].revents & POLLPRI)) {
			struct v4l2_event e;
			while (!xioctl(c->ev, VIDIOC_DQEVENT, &e)) {
				if (e.type == CIFISP_V4L2_EVENT_STREAM_START) {
					if (c->streaming) cam_stop(c);
					if (cam_start(c) < 0) { logc(c, "start failed"); cam_stop(c); }
				} else if (e.type == CIFISP_V4L2_EVENT_STREAM_STOP) {
					cam_stop(c);
				}
			}
			continue;
		}
		if (!c->streaming) continue;
		if (r > 0) {
			int n = 0;
			while (c->inflight && pump_rd(c)) n++;
			while (pump_cap(c)) n++;
			if (!n) usleep(1000);   /* POLLERR during teardown: don't spin */
		}
		check_stall(c);
	}
	if (c->streaming) cam_stop(c);
	return NULL;
}

static int cam_open(struct cam *c, const struct cam_cfg *cfg)
{
	memset(c, 0, sizeof(*c));
	c->c = cfg;
#define OPEN(var, path, fl) if ((c->var = open(path, O_RDWR | O_CLOEXEC | (fl))) < 0) { \
		logc(c, "%s: %s", path, strerror(errno)); return -1; }
	OPEN(isp, cfg->isp_sd, 0);
	if (enable_readback_link(c) || setup_isp_formats(c)) return -1;
	set_dummy_size(c, DUMMY_STRIDE);
	OPEN(ev, cfg->params, O_NONBLOCK);
	OPEN(params, cfg->params, 0);
	OPEN(cap, cfg->rawcap, O_NONBLOCK);
	OPEN(rd, cfg->rawrd, O_NONBLOCK);
	if (setup_sensor(c) || raw_setup(c)) return -1;
	struct v4l2_event_subscription s = { .type = CIFISP_V4L2_EVENT_STREAM_START };
	if (TRY(c, c->ev, VIDIOC_SUBSCRIBE_EVENT, &s) < 0) return -1;
	s.type = CIFISP_V4L2_EVENT_STREAM_STOP;
	return TRY(c, c->ev, VIDIOC_SUBSCRIBE_EVENT, &s);
}

static void usage(void)
{
	fprintf(stderr,
		"feeder [--fps N] [--exposure LINES] [--gain 16..248] [--blc N] [--no-gamma]\n"
		"       [--cam 0|1] [--report SEC] [--no-rt]\n"
		"Start it before the camera app; it keeps running across app restarts.\n");
	exit(2);
}

int main(int argc, char **argv)
{
	for (int i = 1; i < argc; i++) {
		const char *a = argv[i];
		if (!strcmp(a, "--no-gamma")) { O.gamma = 0; continue; }
		if (!strcmp(a, "--no-rt")) { O.rt = 0; continue; }
		if (i + 1 >= argc) usage();
		const char *v = argv[++i];
		if (!strcmp(a, "--fps")) O.fps = atof(v);
		else if (!strcmp(a, "--exposure")) O.exposure = atoi(v);
		else if (!strcmp(a, "--gain")) O.gain = atoi(v);
		else if (!strcmp(a, "--blc")) O.blc = atoi(v);
		else if (!strcmp(a, "--cam")) O.cams = 1u << (atoi(v) & 1);
		else if (!strcmp(a, "--report")) O.report = atoi(v);
		else usage();
	}
	if (O.fps < 5 || O.fps > 121) usage();
	struct sigaction sa = { .sa_handler = on_sig };
	sigaction(SIGINT, &sa, NULL);
	sigaction(SIGTERM, &sa, NULL);
	sigaction(SIGUSR1, &sa, NULL);
	sigaction(SIGUSR2, &sa, NULL);

	for (int i = 0; i < 2; i++)
		if ((O.cams >> i & 1) && cam_open(&C[i], &CFG[i])) return 1;
	for (int i = 0; i < 2; i++) {
		if (!(O.cams >> i & 1)) continue;
		if (pthread_create(&C[i].th, NULL, cam_thread, &C[i])) return 1;
		struct sched_param sp = { .sched_priority = 20 };
		if (O.rt && pthread_setschedparam(C[i].th, SCHED_FIFO, &sp))
			logc(&C[i], "no realtime priority (not root?)");
	}
	logc(NULL, "ready");
	double last = now_ms();
	unsigned long long pf[2] = { 0 };
	while (!g_stop) {
		usleep(200000);
		double t = now_ms();
		if (!O.report || t - last < O.report * 1000.0) continue;
		for (int i = 0; i < 2; i++) {
			struct cam *c = &C[i];
			if (!(O.cams >> i & 1) || !c->streaming) { pf[i] = c->frames; continue; }
			logc(c, "%.2f fps frames=%llu gaps=%llu seqback=%llu drops=%llu err=%llu overruns=%llu stalls=%llu restarts=%llu isp_max=%.1fms",
			     (c->frames - pf[i]) * 1000.0 / (t - last), c->frames, c->gaps, c->seqback, c->drops, c->errbufs,
			     c->overruns, c->stalls, c->restarts, c->lat_max);
			pf[i] = c->frames; c->lat_max = 0;
		}
		last = t;
	}
	for (int i = 0; i < 2; i++) if (O.cams >> i & 1) pthread_join(C[i].th, NULL);
	for (int i = 0; i < 2; i++) if (O.cams >> i & 1) set_dummy_size(&C[i], 0);   /* driver default again */
	return 0;
}
