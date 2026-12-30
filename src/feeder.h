/* Shared declarations of rk-rawrd-feeder. See feeder.c for how the thing works. */
#ifndef FEEDER_H
#define FEEDER_H
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include <errno.h>
#include <pthread.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <sys/time.h>
#define BIT_ULL(n) (1ULL << (n))   /* used by the Rockchip headers, kernel-internal */
#include <linux/media.h>
#include <linux/v4l2-subdev.h>
#include <linux/videodev2.h>
#include <linux/rk-isp1-config.h>
#include <linux/rk-isp21-config.h>
#ifndef V4L2_BUF_TYPE_META_OUTPUT   /* toolchain headers predate it (enum value in kernels >= 4.20) */
#define V4L2_BUF_TYPE_META_OUTPUT 14
#endif

#define MAXCAM 8
#define NBUF 6            /* raw buffers per camera */
#define NREC 256          /* frame records kept per camera */
#define IOCTL_MS 3000     /* no ioctl may sleep longer than this; the driver's own waits are <= 1 s */
#define DEF_SOCK "/run/rk-rawrd-feeder/ctrl.sock"

/* ---- options */
enum { MODE_READBACK, MODE_ONLINE };
struct fmt_desc { const char *name; __u32 fourcc, mbus; int bpp, bayer; };   /* bayer: -1 grey, 0 RGGB, 1 GRBG, 2 GBRG, 3 BGGR */
struct opts {
	double fps, ae_target;
	int exposure, gain, blc, gamma, report, rt, mode, width, height, ae, awb, sync, trigger, dummy_mb, wd_sec;
	int ae_max_exp, ae_max_gain, iq_force, hooks, log_json, verbose;
	unsigned cams;                 /* bit per rkisp-virN; 0 = every one that has a sensor */
	const struct fmt_desc *fmt;
	const char *ctrl, *iq;
};
extern struct opts O;

/* ---- topology (topo.c) */
struct cam_cfg {
	char name[16];                 /* "vir0" */
	int vir;                       /* N of rkisp-virN; also the camera number in the CLI and the IPC */
	int cif;                       /* 1: raw frames come from rkcif, 0: from the ISP's own raw writer */
	char media[32], isp_sd[32], params[32], stats[32], rawcap[32], rawrd[32], mainpath[32], selfpath[32];
	char spare0[32], spare3[32];   /* unused raw writer nodes (rawwr0, rawwr3) of an ISP fed by MIPI directly */
	char sensor_sd[32], sensor_name[32], input[32];
};
int topo_discover(struct cam_cfg *out, int max);
void topo_print(FILE *f, const struct cam_cfg *g, int n);
int topo_readback_link(const struct cam_cfg *g, int enable);   /* 0 ok, 1 changed, -1 error */

/* ---- ISP parameters (iq.c) */
struct iq {
	int blc_en, blc[4];            /* 12-bit scale; R Gr Gb B */
	int gamma_en, gamma_equ, gamma_off; __u16 gamma[45];
	int awb_en; double awb[3];
	int ccm_en, ccm_bound; double ccm[9], ccm_off[3]; int ccm_y[3], ccm_alp[17];
	int lsc_en; __u16 lsc[4][289], lsc_sx[8], lsc_sy[8];
	int cproc_en, brightness, contrast, saturation, hue;   /* 128 = neutral */
};
extern const __u16 GAMMA_X[45];
void iq_defaults(struct iq *q);
/* rkaiq IQ JSON (scene_isp21) or this project's small format; keeps *q unchanged on error */
int iq_load(const char *path, struct iq *q, int w, int h, int gain, int force, char *msg, size_t n);
void iq_overrides(struct iq *q);       /* --blc, --no-gamma */
void iq_dump(FILE *f, const struct iq *q);
void iq_fill(const struct iq *q, const struct fmt_desc *fd, const double *awb, struct isp21_isp_params_cfg *p);

/* ---- log */
enum { L_ERR, L_WARN, L_INFO, L_DBG };
struct rl { double t0; unsigned n, supp; };
struct cam;
void flog(int lvl, struct cam *c, const char *fmt, ...) __attribute__((format(printf, 3, 4)));
#define logc(c, ...) flog(L_INFO, c, __VA_ARGS__)
/* At most `burst` messages per `ms`; the next one that gets through says how many were left out. */
int rl_ok(struct rl *r, unsigned burst, double ms, char *note, size_t n);
#define logrl(lvl, c, r, burst, ms, fmt, ...) do { char _n[48]; \
	if (rl_ok(r, burst, ms, _n, sizeof(_n))) flog(lvl, c, fmt "%s", ##__VA_ARGS__, _n); } while (0)

/* ---- threads and ioctls */
struct thr {                       /* what the watchdog needs to know about a thread */
	const char *name; pthread_t th; volatile int used;
	volatile double beat, op_since; const char *volatile op;
};
struct thr *thr_register(const char *name);
void thr_beat(void);
void thr_done(void);
double now_ms(void);
int xioctl_n(int fd, unsigned long req, void *arg, const char *name);
#define xioctl(fd, req, arg) xioctl_n(fd, req, arg, #req)
#define TRY(c, fd, req, arg) ({ int _r = xioctl(fd, req, arg); \
	if (_r < 0) { int _e = errno; logrl(L_ERR, c, (c) ? &(c)->rl_ioctl : &g_rl, 10, 5000, "%s failed: %s", #req, strerror(_e)); errno = _e; } \
	_r; })
extern struct rl g_rl;
extern volatile sig_atomic_t g_stop;
extern volatile unsigned g_ioctl_timeouts;

/* ---- cameras */
enum owner { NONE, IN_CAP, IN_RD };   /* which queue holds a raw buffer; NONE = ours, to be requeued */
struct frec { uint32_t id, seq; uint64_t ts_ns; unsigned session; };
struct meas { double lin, clip, ch[4], ts_ms; unsigned n; };   /* 0..1 above black; ch: R Gr Gb B */

struct cam {
	const struct cam_cfg *c;
	const struct fmt_desc *f;
	int idx, w, h;
	double fps;                    /* what the sensor is set to */
	double vts_ref, fps_ref;       /* frame length <-> rate calibration */
	int isp, ev, params, cap, rd, basin, sen;
	int dmabuf[NBUF];
	unsigned alloc;                /* size of each raw buffer, more than the image: see RAW_MIN */
	unsigned char *pad[NBUF];      /* CPU view of the padding */
	const unsigned char *img[NBUF];/* read-only view of the image, only touched by AE/AWB */
	struct v4l2_plane_pix_format pix;
	volatile int streaming, stalled, wedged;
	/* tracking, cam thread only */
	enum owner own[NBUF];
	int inflight;
	double last_cap_ms, oldest_rd_ms;
	uint32_t last_seq, seq_base, last_id; int have_seq, got_frame;   /* got_frame: in this session; frame ids stay monotonic across a restart */
	double retry_ms, retry_rd_ms; int rebase, cap_fail;
	volatile int rd_fail, wedge_sessions;
	double trig_ms[NBUF];
	int par_busy[2]; double idle_since;
	volatile int par_dirty, dummy_dirty;
	int quick_unsup;
	/* counters (read by other threads; approximate is fine) */
	volatile unsigned long long frames, gaps, drops, errbufs, stalls, overruns, seqback, restarts, rd_resets, sessions, i2c_err, sensor_resets, params_sent, ae_steps;
	volatile double lat_max;       /* raw frame done -> rawrd buffer released by ISP */
	struct rl rl_over, rl_ioctl, rl_stall, rl_reset;
	/* shared, under lk */
	pthread_mutex_t lk;
	struct frec rec[NREC]; unsigned nrec;    /* nrec counts up for ever, index % NREC */
	float lat[NREC]; unsigned nlat;
	struct meas m; int m_new;
	/* sensor and AE */
	int trig_ctrl;                 /* control id, 0 if the driver has none */
	double ae_change_ms, meas_ms; int ae_conv;
	double awb[3];                 /* running AWB gains R,G,B; awb[1]==0: not valid */
	/* test hooks */
	volatile double hold_trigger_until; volatile int hang_ms;
	pthread_t th;
};
extern struct cam C[MAXCAM];
extern int ncam;
extern struct iq Q;
extern pthread_mutex_t iq_lk;
extern int g_wake, g_subs, g_subfd;
extern volatile unsigned g_kick, g_kick_rd;
extern double g_t0;

/* sensor */
int sensor_get(struct cam *c, __u32 id);
int sensor_set(struct cam *c, __u32 id, int v, const char *name);
int sensor_range(struct cam *c, __u32 id, int *min, int *max);
int sensor_set_fps(struct cam *c, double fps);
int sensor_trigger(struct cam *c, int external);
int sensor_apply(struct cam *c, __u32 id, int v, const char *name);   /* this camera, or all with --sync-exposure */
void sensor_sync(int adopt);
void params_changed(void);

/* ae.c */
void raw_measure(const unsigned char *img, unsigned stride, int w, int h, int bpp, int bayer, double black12, struct meas *m);
struct ae_lim { int emin, emax, gmin, gmax; };
int ae_decide(double lin, double clip, double target, const struct ae_lim *l, int e, int g, int *conv, int *ne, int *ng);
double ae_linear_target(const struct iq *q, double target255);
int awb_decide(const double ch[4], double g[3]);
void ae_frame(struct cam *c, int i, struct timeval ts);
void ae_step(void);

/* ctrl.c */
int ctrl_start(const char *path);
void ctrl_stop(void);
int ctl_main(int argc, char **argv);
#endif
