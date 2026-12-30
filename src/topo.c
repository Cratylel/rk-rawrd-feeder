/* Find the camera pipelines in the media graph. Nothing here depends on /dev numbering. */
#include "feeder.h"
#include <fcntl.h>
#include <stdlib.h>
#include <unistd.h>

#define MAXENT 128
#define MAXLINK 512
struct ent { __u32 id; int type, major, minor; char name[32]; };
struct lnk { __u32 src, sink; int src_pad, sink_pad; __u32 flags; };
struct graph { char dev[32], model[32], driver[16]; struct ent e[MAXENT]; int ne; struct lnk l[MAXLINK]; int nl; };

static int graph_read(const char *dev, struct graph *g)
{
	int m = open(dev, O_RDWR | O_CLOEXEC);
	if (m < 0) return -1;
	struct media_device_info di = { 0 };
	memset(g, 0, sizeof(*g));
	snprintf(g->dev, sizeof(g->dev), "%s", dev);
	if (!xioctl(m, MEDIA_IOC_DEVICE_INFO, &di)) {
		snprintf(g->model, sizeof(g->model), "%.31s", di.model);
		snprintf(g->driver, sizeof(g->driver), "%.15s", di.driver);
	}
	__u32 id = 0;
	while (g->ne < MAXENT) {
		struct media_entity_desc d = { .id = id | MEDIA_ENT_ID_FLAG_NEXT };
		if (xioctl(m, MEDIA_IOC_ENUM_ENTITIES, &d) < 0) break;
		id = d.id;
		struct ent *e = &g->e[g->ne++];
		e->id = d.id; e->type = d.type; e->major = d.dev.major; e->minor = d.dev.minor;
		snprintf(e->name, sizeof(e->name), "%s", d.name);
		if (!d.links) continue;
		struct media_link_desc *l = calloc(d.links, sizeof(*l));
		struct media_links_enum le = { .entity = d.id, .links = l };
		if (l && !xioctl(m, MEDIA_IOC_ENUM_LINKS, &le))   /* outgoing links only */
			for (int i = 0; i < d.links && g->nl < MAXLINK; i++)
				g->l[g->nl++] = (struct lnk){ l[i].source.entity, l[i].sink.entity, l[i].source.index, l[i].sink.index, l[i].flags };
		free(l);
	}
	close(m);
	return 0;
}

static struct ent *by_name(struct graph *g, const char *n)
{
	for (int i = 0; i < g->ne; i++) if (!strcmp(g->e[i].name, n)) return &g->e[i];
	return NULL;
}
static struct ent *by_id(struct graph *g, __u32 id)
{
	for (int i = 0; i < g->ne; i++) if (g->e[i].id == id) return &g->e[i];
	return NULL;
}

static void devnode(const struct ent *e, char *out, size_t n)
{
	char p[64], b[256];
	out[0] = 0;
	if (!e || !e->major) return;
	snprintf(p, sizeof(p), "/sys/dev/char/%d:%d/uevent", e->major, e->minor);
	FILE *f = fopen(p, "re");
	if (!f) return;
	while (fgets(b, sizeof(b), f)) {
		b[strcspn(b, "\n")] = 0;
		if (!strncmp(b, "DEVNAME=", 8)) snprintf(out, n, "/dev/%.24s", b + 8);
	}
	fclose(f);
}

/* Follow enabled links against the data flow until a sensor turns up. */
static struct ent *upstream_sensor(struct graph *g, __u32 id, int depth)
{
	struct ent *e = by_id(g, id);
	if (e && e->type == MEDIA_ENT_F_CAM_SENSOR) return e;
	if (depth > 8) return NULL;
	for (int i = 0; i < g->nl; i++)
		if (g->l[i].sink == id && (g->l[i].flags & MEDIA_LNK_FL_ENABLED)) {
			struct ent *r = upstream_sensor(g, g->l[i].src, depth + 1);
			if (r) return r;
		}
	return NULL;
}

static int digits(const char *s)
{
	size_t n = strlen(s);
	while (n && s[n - 1] >= '0' && s[n - 1] <= '9') n--;
	return s[n] ? atoi(s + n) : -1;
}

static int by_vir(const void *a, const void *b) { return ((const struct cam_cfg *)a)->vir - ((const struct cam_cfg *)b)->vir; }

int topo_discover(struct cam_cfg *out, int max)
{
	struct graph *g = calloc(32, sizeof(*g));
	int n = 0, ng = 0;
	if (!g) return -1;
	for (int i = 0; i < 32; i++) {
		char p[32];
		snprintf(p, sizeof(p), "/dev/media%d", i);
		if (!graph_read(p, &g[ng])) ng++;
		else if (errno == EACCES) flog(L_ERR, NULL, "%s: permission denied (root, or the video group: see README)", p);
	}
	for (int i = 0; i < ng && n < max; i++) {
		struct graph *v = &g[i];
		struct ent *isp = by_name(v, "rkisp-isp-subdev"), *csi = by_name(v, "rkisp-csi-subdev"), *sensor = NULL, *cap = NULL;
		if (!isp) continue;
		struct cam_cfg *k = &out[n];
		memset(k, 0, sizeof(*k));
		k->vir = digits(v->model);
		if (k->vir < 0) k->vir = n;
		snprintf(k->name, sizeof(k->name), "vir%d", k->vir);
		snprintf(k->media, sizeof(k->media), "%s", v->dev);
		devnode(isp, k->isp_sd, sizeof(k->isp_sd));
		devnode(by_name(v, "rkisp-input-params"), k->params, sizeof(k->params));
		devnode(by_name(v, "rkisp-statistics"), k->stats, sizeof(k->stats));
		devnode(by_name(v, "rkisp_rawrd2_s"), k->rawrd, sizeof(k->rawrd));
		devnode(by_name(v, "rkisp_mainpath"), k->mainpath, sizeof(k->mainpath));
		devnode(by_name(v, "rkisp_selfpath"), k->selfpath, sizeof(k->selfpath));
		for (int j = 0; j < v->nl && !sensor; j++) {
			struct lnk *l = &v->l[j];
			struct ent *src = by_id(v, l->src);
			if (l->sink != isp->id || l->sink_pad != 0 || !(l->flags & MEDIA_LNK_FL_ENABLED) || !src) continue;
			if (src == csi) {
				sensor = upstream_sensor(v, csi->id, 0);
				if (!sensor) continue;
				cap = by_name(v, "rkisp_rawwr2");
				devnode(by_name(v, "rkisp_rawwr0"), k->spare0, sizeof(k->spare0));
				devnode(by_name(v, "rkisp_rawwr3"), k->spare3, sizeof(k->spare3));
			} else if (!strncmp(src->name, "rkcif", 5)) {
				/* the subdev is named after the capture device, which has a media device of its own */
				for (int m = 0; m < ng && !sensor; m++) {
					if (strcmp(g[m].model, src->name) && !by_name(&g[m], "stream_cif_mipi_id0")) continue;
					if (strcmp(g[m].model, src->name) && strncmp(src->name, g[m].model, strlen(g[m].model))) continue;
					cap = by_name(&g[m], "stream_cif_mipi_id0");
					if (cap) sensor = upstream_sensor(&g[m], cap->id, 0);
				}
				k->cif = 1;
			}
			if (sensor) snprintf(k->input, sizeof(k->input), "%s", src->name);
		}
		if (sensor) {
			devnode(sensor, k->sensor_sd, sizeof(k->sensor_sd));
			snprintf(k->sensor_name, sizeof(k->sensor_name), "%s", sensor->name);
		}
		devnode(cap, k->rawcap, sizeof(k->rawcap));
		n++;
	}
	free(g);
	qsort(out, n, sizeof(*out), by_vir);
	return n;
}

void topo_print(FILE *f, const struct cam_cfg *g, int n)
{
	for (int i = 0; i < n; i++, g++) {
		fprintf(f, "cam %d (%s, %s): %s\n", g->vir, g->name, g->media, g->sensor_sd[0] ? g->sensor_name : "no sensor linked");
		if (!g->sensor_sd[0]) continue;
		fprintf(f, "  input %s, raw frames %s -> %s\n", g->input, g->rawcap, g->rawrd);
		fprintf(f, "  sensor %s  isp %s  params %s  stats %s\n", g->sensor_sd, g->isp_sd, g->params, g->stats);
		fprintf(f, "  application opens: mainpath %s, selfpath %s\n", g->mainpath, g->selfpath);
	}
}

/* rawrd2 -> isp enabled selects manual (userspace) readback triggering; disabled, the kernel moves the frames. */
int topo_readback_link(const struct cam_cfg *k, int enable)
{
	struct graph *g = calloc(1, sizeof(*g));
	int ret = -1;
	if (!g || graph_read(k->media, g)) goto out;
	struct ent *rd = by_name(g, "rkisp_rawrd2_s"), *isp = by_name(g, "rkisp-isp-subdev");
	if (!rd || !isp) goto out;
	for (int i = 0; i < g->nl; i++) {
		struct lnk *l = &g->l[i];
		if (l->src != rd->id || l->sink != isp->id) continue;
		if (!!(l->flags & MEDIA_LNK_FL_ENABLED) == !!enable) { ret = 0; break; }
		struct media_link_desc d = { .source = { .entity = l->src, .index = l->src_pad, .flags = MEDIA_PAD_FL_SOURCE },
			.sink = { .entity = l->sink, .index = l->sink_pad, .flags = MEDIA_PAD_FL_SINK },
			.flags = (l->flags & ~MEDIA_LNK_FL_ENABLED) | (enable ? MEDIA_LNK_FL_ENABLED : 0) };
		int m = open(k->media, O_RDWR | O_CLOEXEC);
		if (m >= 0) { ret = xioctl(m, MEDIA_IOC_SETUP_LINK, &d) < 0 ? -1 : 1; int e = errno; close(m); errno = e; }
		break;
	}
out:
	free(g);
	return ret;
}
