/* camtest - stream NV12 from ISP mainpaths and check rate, gaps, latency and brightness. */
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>
#include <linux/videodev2.h>
#define T V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE
#define NB 6
struct cam { const char *dev; int fd; unsigned char *m[NB]; size_t len; unsigned long long n, gaps, err; unsigned last;
	int have; double lts, imin, imax, lat, latmax, t0, t1, maxdq, ldq; int save; double y; unsigned long long ny; };
static volatile sig_atomic_t stop; static void sg(int s) { (void)s; stop = 1; }
static double now(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return t.tv_sec * 1e3 + t.tv_nsec / 1e6; }
static int W = 1280, H = 800;

static int opn(struct cam *c)
{
	if ((c->fd = open(c->dev, O_RDWR | O_NONBLOCK)) < 0) { perror(c->dev); return -1; }
	struct v4l2_format f = { .type = T };
	f.fmt.pix_mp.width = W; f.fmt.pix_mp.height = H; f.fmt.pix_mp.pixelformat = V4L2_PIX_FMT_NV12;
	if (ioctl(c->fd, VIDIOC_S_FMT, &f) < 0) { perror("S_FMT"); return -1; }
	struct v4l2_requestbuffers r = { .count = NB, .type = T, .memory = V4L2_MEMORY_MMAP };
	if (ioctl(c->fd, VIDIOC_REQBUFS, &r) < 0) { perror("REQBUFS"); return -1; }
	for (int i = 0; i < NB; i++) {
		struct v4l2_plane p = { 0 };
		struct v4l2_buffer b = { .type = T, .memory = V4L2_MEMORY_MMAP, .index = i, .m.planes = &p, .length = 1 };
		if (ioctl(c->fd, VIDIOC_QUERYBUF, &b) < 0) { perror("QUERYBUF"); return -1; }
		c->len = p.length;
		c->m[i] = mmap(0, p.length, PROT_READ, MAP_SHARED, c->fd, p.m.mem_offset);
		if (c->m[i] == MAP_FAILED) { perror("mmap"); return -1; }
		if (ioctl(c->fd, VIDIOC_QBUF, &b) < 0) { perror("QBUF"); return -1; }
	}
	int t = T; double a = now();
	if (ioctl(c->fd, VIDIOC_STREAMON, &t) < 0) { perror("STREAMON"); return -1; }
	printf("%s STREAMON ok in %.0f ms\n", c->dev, now() - a);
	return 0;
}

int main(int argc, char **argv)
{
	double dur = 10; const char *pre = NULL; struct cam c[4] = { 0 }; int n = 0; double rep = 0;
	for (int i = 1; i < argc; i++) {
		if (!strcmp(argv[i], "-t")) dur = atof(argv[++i]);
		else if (!strcmp(argv[i], "-o")) pre = argv[++i];
		else if (!strcmp(argv[i], "-r")) rep = atof(argv[++i]);
		else if (!strcmp(argv[i], "-s")) sscanf(argv[++i], "%dx%d", &W, &H);
		else if (n < 4) c[n++].dev = argv[i];
	}
	signal(SIGINT, sg); signal(SIGTERM, sg);
	setvbuf(stdout, NULL, _IOLBF, 0);
	for (int i = 0; i < n; i++) if (opn(&c[i])) return 1;
	double st = now(), lr = st; int rc = 0;
	while (!stop && now() - st < dur * 1000) {
		struct pollfd p[4];
		for (int i = 0; i < n; i++) p[i] = (struct pollfd){ c[i].fd, POLLIN, 0 };
		poll(p, n, 200);
		for (int i = 0; i < n; i++) for (;;) {
			struct cam *k = &c[i];
			struct v4l2_plane pl = { 0 };
			struct v4l2_buffer b = { .type = T, .memory = V4L2_MEMORY_MMAP, .m.planes = &pl, .length = 1 };
			if (ioctl(k->fd, VIDIOC_DQBUF, &b) < 0) break;
			double d = now(), ts = b.timestamp.tv_sec * 1e3 + b.timestamp.tv_usec / 1e3;
			if (b.flags & V4L2_BUF_FLAG_ERROR) k->err++;
			if (d - st > 1000) {            /* skip start-up */
				if (k->have) {
					k->gaps += b.sequence - k->last - 1;
					double iv = ts - k->lts;
					if (!k->imin || iv < k->imin) k->imin = iv;
					if (iv > k->imax) k->imax = iv;
					if (d - k->ldq > k->maxdq) k->maxdq = d - k->ldq;
				} else k->t0 = ts;
				k->have = 1; k->last = b.sequence; k->lts = k->t1 = ts; k->ldq = d; k->n++;
				k->lat += d - ts; if (d - ts > k->latmax) k->latmax = d - ts;
				if (k->n % 30 == 0) {
					unsigned long s = 0, q = 0;
					for (int y = 0; y < H; y += 16) for (int x = 0; x < W; x += 16) { s += k->m[b.index][y * W + x]; q++; }
					k->y += (double)s / q; k->ny++;
				}
				if (pre && !k->save && k->n > 60) {
					char fn[256]; snprintf(fn, sizeof(fn), "%s%d.nv12", pre, i);
					FILE *f = fopen(fn, "wb");
					if (f) { fwrite(k->m[b.index], 1, k->len, f); fclose(f); }
					k->save = 1;
				}
			}
			ioctl(k->fd, VIDIOC_QBUF, &b);
		}
		if (rep && now() - lr > rep * 1000) {
			lr = now();
			for (int i = 0; i < n; i++) printf("t=%.0f %s n=%llu gaps=%llu maxdq=%.1fms age=%.0fms\n", (lr - st) / 1e3,
				c[i].dev, c[i].n, c[i].gaps, c[i].maxdq, lr - c[i].ldq);
		}
	}
	for (int i = 0; i < n; i++) {
		struct cam *k = &c[i];
		double tail = now() - k->ldq;
		printf("%s frames=%llu fps=%.2f gaps=%llu err=%llu ts_interval[min/max]=%.2f/%.2f ms max_dq_gap=%.1f ms "
		       "latency[avg/max]=%.2f/%.2f ms luma=%.1f last_frame_age=%.0f ms\n", k->dev, k->n,
		       k->n > 1 ? (k->n - 1) * 1e3 / (k->t1 - k->t0) : 0, k->gaps, k->err, k->imin, k->imax, k->maxdq,
		       k->n ? k->lat / k->n : 0, k->latmax, k->ny ? k->y / k->ny : 0, tail);
		if (k->n < 2 || tail > 500) rc = 3;
	}
	for (int i = 0; i < n; i++) { int t = T; double a = now(); ioctl(c[i].fd, VIDIOC_STREAMOFF, &t);
		printf("%s STREAMOFF in %.0f ms\n", c[i].dev, now() - a); }
	return rc;
}
