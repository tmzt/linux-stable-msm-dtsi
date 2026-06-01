/*
 * drm-test: minimal /dev/dri/card0 modesetter for HTC Speedy MSM7x30
 * bring-up. Opens the first DRM card, queries the primary plane's
 * advertised pixel format (no hardcoded format -- whatever the kernel
 * driver says it can scan out, we honour), allocates a matching dumb
 * buffer, fills it with a solid color (red by default; argv[1] picks
 * a different one), and pushes it via DRM_IOCTL_MODE_SETCRTC.
 *
 * Usage: drm-test [r|g|b|w|k|stripes]
 *
 * Static-linked so it lives in the initramfs and runs from the busybox
 * shell without libdrm.
 */

#include <errno.h>
#include <fcntl.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/time.h>
#include <unistd.h>

#include <drm/drm.h>
#include <drm/drm_mode.h>
#include <drm/drm_fourcc.h>

#define die(msg) do { perror(msg); exit(1); } while (0)

static const char *fourcc_str(uint32_t f, char out[5])
{
	out[0] = f       & 0xff;
	out[1] = (f>>8)  & 0xff;
	out[2] = (f>>16) & 0xff;
	out[3] = (f>>24) & 0xff;
	out[4] = 0;
	return out;
}

/* Per supported format, return bpp + the encoded color value for one of the
 * canonical solid fills (r/g/b/w/k). Returns 0 if format isn't handled. */
struct fmt_handler {
	uint32_t fourcc;
	uint32_t bpp;
	uint32_t (*encode)(char c);   /* 'r'|'g'|'b'|'w'|'k' -> color value */
};

static uint32_t enc_rgb565(char c)
{
	switch (c) {
	case 'r': return 0xF800;
	case 'g': return 0x07E0;
	case 'b': return 0x001F;
	case 'w': return 0xFFFF;
	case 'k': return 0x0000;
	}
	return 0xFFFF;
}
static uint32_t enc_bgr565(char c)
{
	/* Same bit positions, just swap r<->b for "logical" color name. */
	switch (c) {
	case 'r': return 0x001F;
	case 'g': return 0x07E0;
	case 'b': return 0xF800;
	case 'w': return 0xFFFF;
	case 'k': return 0x0000;
	}
	return 0xFFFF;
}
static uint32_t enc_xrgb8888(char c)
{
	switch (c) {
	case 'r': return 0x00ff0000;
	case 'g': return 0x0000ff00;
	case 'b': return 0x000000ff;
	case 'w': return 0x00ffffff;
	case 'k': return 0x00000000;
	}
	return 0x00ffffff;
}

static const struct fmt_handler fmt_table[] = {
	{ DRM_FORMAT_RGB565,   16, enc_rgb565   },
	{ DRM_FORMAT_BGR565,   16, enc_bgr565   },
	{ DRM_FORMAT_XRGB8888, 32, enc_xrgb8888 },
};
#define FMT_TABLE_LEN (sizeof(fmt_table) / sizeof(fmt_table[0]))

int main(int argc, char **argv)
{
	int fd, i, j;
	char fcc[5];

	fd = open("/dev/dri/card0", O_RDWR | O_CLOEXEC);
	if (fd < 0)
		die("open /dev/dri/card0");

	/* Universal planes capability -- needed for GETPLANERESOURCES to include
	 * the primary plane of drm_simple_display_pipe. */
	struct drm_set_client_cap cap = {
		.capability = DRM_CLIENT_CAP_UNIVERSAL_PLANES,
		.value      = 1,
	};
	if (ioctl(fd, DRM_IOCTL_SET_CLIENT_CAP, &cap) < 0)
		die("SET_CLIENT_CAP universal_planes");

	/* --- enumerate CRTCs / connectors / encoders -------------------- */

	struct drm_mode_card_res res = { 0 };
	if (ioctl(fd, DRM_IOCTL_MODE_GETRESOURCES, &res) < 0)
		die("GETRESOURCES probe");
	printf("drm: %u fbs, %u crtcs, %u connectors, %u encoders\n",
	       res.count_fbs, res.count_crtcs, res.count_connectors,
	       res.count_encoders);

	uint32_t fb_ids[4]={0}, crtc_ids[4]={0}, conn_ids[4]={0}, enc_ids[4]={0};
	res.fb_id_ptr        = (uintptr_t)fb_ids;
	res.crtc_id_ptr      = (uintptr_t)crtc_ids;
	res.connector_id_ptr = (uintptr_t)conn_ids;
	res.encoder_id_ptr   = (uintptr_t)enc_ids;
	if (res.count_crtcs > 4)      res.count_crtcs = 4;
	if (res.count_connectors > 4) res.count_connectors = 4;
	if (res.count_encoders > 4)   res.count_encoders = 4;
	if (res.count_fbs > 4)        res.count_fbs = 4;
	if (ioctl(fd, DRM_IOCTL_MODE_GETRESOURCES, &res) < 0)
		die("GETRESOURCES");

	if (!res.count_connectors || !res.count_crtcs) {
		fprintf(stderr, "no crtc/connector\n"); return 1;
	}

	/* --- two-pass GETCONNECTOR: probe then fetch ------------------- */

	struct drm_mode_modeinfo modes[8] = { 0 };
	struct drm_mode_get_connector probe = { .connector_id = conn_ids[0] };
	if (ioctl(fd, DRM_IOCTL_MODE_GETCONNECTOR, &probe) < 0)
		die("GETCONNECTOR (probe)");
	printf("probe: connector %u: %u modes, connected=%u\n",
	       conn_ids[0], probe.count_modes, probe.connection);
	if (!probe.count_modes) {
		fprintf(stderr, "no modes after probe\n"); return 1;
	}

	uint32_t enc_props[8]={0}, prop_vals[8]={0};
	struct drm_mode_get_connector c = {
		.connector_id     = conn_ids[0],
		.modes_ptr        = (uintptr_t)modes,
		.props_ptr        = (uintptr_t)enc_props,
		.prop_values_ptr  = (uintptr_t)prop_vals,
		.encoders_ptr     = (uintptr_t)enc_ids,
		.count_modes      = (probe.count_modes < 8 ? probe.count_modes : 8),
		.count_props      = 8,
		.count_encoders   = 4,
	};
	if (ioctl(fd, DRM_IOCTL_MODE_GETCONNECTOR, &c) < 0)
		die("GETCONNECTOR (fetch)");

	struct drm_mode_modeinfo *m = &modes[0];
	uint32_t w = m->hdisplay, h = m->vdisplay;
	printf("mode: %ux%u @%u Hz \"%s\"\n", w, h, m->vrefresh, m->name);

	/* --- query primary plane formats ------------------------------ */

	struct drm_mode_get_plane_res pres = { 0 };
	if (ioctl(fd, DRM_IOCTL_MODE_GETPLANERESOURCES, &pres) < 0)
		die("GETPLANERESOURCES probe");
	uint32_t plane_ids[8] = {0};
	if (pres.count_planes > 8) pres.count_planes = 8;
	pres.plane_id_ptr = (uintptr_t)plane_ids;
	if (ioctl(fd, DRM_IOCTL_MODE_GETPLANERESOURCES, &pres) < 0)
		die("GETPLANERESOURCES");
	printf("planes: %u\n", pres.count_planes);
	if (!pres.count_planes) {
		fprintf(stderr, "no planes\n"); return 1;
	}

	uint32_t plane_formats[16] = {0};
	struct drm_mode_get_plane gp_probe = { .plane_id = plane_ids[0] };
	if (ioctl(fd, DRM_IOCTL_MODE_GETPLANE, &gp_probe) < 0)
		die("GETPLANE probe");
	if (gp_probe.count_format_types > 16) gp_probe.count_format_types = 16;
	struct drm_mode_get_plane gp = {
		.plane_id           = plane_ids[0],
		.format_type_ptr    = (uintptr_t)plane_formats,
		.count_format_types = gp_probe.count_format_types,
	};
	if (ioctl(fd, DRM_IOCTL_MODE_GETPLANE, &gp) < 0)
		die("GETPLANE");

	printf("plane %u advertises %u format(s):", plane_ids[0], gp.count_format_types);
	for (i = 0; i < (int)gp.count_format_types; i++)
		printf(" %s", fourcc_str(plane_formats[i], fcc));
	printf("\n");

	/* Pick the first advertised format we know how to encode. */
	const struct fmt_handler *fh = NULL;
	for (i = 0; i < (int)gp.count_format_types && !fh; i++) {
		for (j = 0; j < (int)FMT_TABLE_LEN; j++) {
			if (fmt_table[j].fourcc == plane_formats[i]) {
				fh = &fmt_table[j];
				break;
			}
		}
	}
	if (!fh) {
		fprintf(stderr, "no advertised format handled by this test\n");
		return 1;
	}
	printf("using format %s, bpp=%u\n", fourcc_str(fh->fourcc, fcc), fh->bpp);

	/* --- allocate dumb buffer, mmap, fill ------------------------- */

	struct drm_mode_create_dumb cd = {
		.width  = w,
		.height = h,
		.bpp    = fh->bpp,
	};
	if (ioctl(fd, DRM_IOCTL_MODE_CREATE_DUMB, &cd) < 0)
		die("CREATE_DUMB");
	printf("dumb buffer: handle=%u pitch=%u size=%llu\n",
	       cd.handle, cd.pitch, (unsigned long long)cd.size);

	struct drm_mode_map_dumb md = { .handle = cd.handle };
	if (ioctl(fd, DRM_IOCTL_MODE_MAP_DUMB, &md) < 0)
		die("MAP_DUMB");

	void *buf = mmap(NULL, cd.size, PROT_READ | PROT_WRITE,
	                 MAP_SHARED, fd, md.offset);
	if (buf == MAP_FAILED)
		die("mmap");

	const char *which = argc > 1 ? argv[1] : "r";

	if (fh->bpp == 16) {
		uint16_t *p = (uint16_t *)buf;
		uint32_t pitch_px = cd.pitch / 2;
		if (!strcmp(which, "stripes")) {
			uint32_t band_h = h / 4;
			for (j = 0; j < (int)h; j++) {
				char k = j < (int)band_h        ? 'r' :
					 j < 2*(int)band_h      ? 'g' :
					 j < 3*(int)band_h      ? 'b' : 'w';
				uint16_t v = fh->encode(k);
				for (i = 0; i < (int)w; i++)
					p[j * pitch_px + i] = v;
			}
		} else {
			uint16_t v = fh->encode(which[0]);
			for (uint32_t k = 0; k < cd.size / 2; k++)
				p[k] = v;
		}
	} else if (fh->bpp == 32) {
		uint32_t *p = (uint32_t *)buf;
		uint32_t pitch_px = cd.pitch / 4;
		if (!strcmp(which, "stripes")) {
			uint32_t band_h = h / 4;
			for (j = 0; j < (int)h; j++) {
				char k = j < (int)band_h        ? 'r' :
					 j < 2*(int)band_h      ? 'g' :
					 j < 3*(int)band_h      ? 'b' : 'w';
				uint32_t v = fh->encode(k);
				for (i = 0; i < (int)w; i++)
					p[j * pitch_px + i] = v;
			}
		} else {
			uint32_t v = fh->encode(which[0]);
			for (uint32_t k = 0; k < cd.size / 4; k++)
				p[k] = v;
		}
	}
	printf("filled %u bytes (%s) %s\n",
	       (unsigned)cd.size, which, fourcc_str(fh->fourcc, fcc));

	/* --- ADDFB2 with explicit fourcc ----------------------------- */

	struct drm_mode_fb_cmd2 fb2 = {
		.width        = w,
		.height       = h,
		.pixel_format = fh->fourcc,
		.handles      = { cd.handle, 0, 0, 0 },
		.pitches      = { cd.pitch,  0, 0, 0 },
		.offsets      = { 0, 0, 0, 0 },
	};
	if (ioctl(fd, DRM_IOCTL_MODE_ADDFB2, &fb2) < 0)
		die("ADDFB2");
	printf("fb_id=%u\n", fb2.fb_id);

	/* --- SETCRTC ------------------------------------------------- */

	struct drm_mode_crtc sc = {
		.crtc_id            = crtc_ids[0],
		.fb_id              = fb2.fb_id,
		.set_connectors_ptr = (uintptr_t)&conn_ids[0],
		.count_connectors   = 1,
		.mode               = *m,
		.mode_valid         = 1,
	};
	if (ioctl(fd, DRM_IOCTL_MODE_SETCRTC, &sc) < 0)
		die("SETCRTC");
	printf("SETCRTC ok: crtc=%u fb=%u\n", sc.crtc_id, sc.fb_id);

	munmap(buf, cd.size);

	/* --- swap mode -----------------------------------------------------
	 * Allocate a SECOND fb (filled blue), then alternate fb_id via
	 * repeated SETCRTC for N iterations. Each SETCRTC drives one DRM
	 * atomic commit -> one pipe_update on the kernel side, so this is
	 * a tight commit-path stress / latency test. Counts iterations and
	 * reports the total elapsed wall time so we can compute swap rate. */
	if (!strcmp(which, "swap") && fh->bpp == 16) {
		unsigned int count = argc > 2 ? (unsigned int)atoi(argv[2]) : 60;
		struct drm_mode_create_dumb cd2 = {
			.width = w, .height = h, .bpp = fh->bpp,
		};
		struct drm_mode_map_dumb md2;
		struct drm_mode_fb_cmd2 fb2b;
		void *buf2;
		uint16_t *p2;
		struct timeval t0, t1;
		double secs;
		uint16_t blue = fh->encode('b');
		uint32_t fbs[2], k;
		unsigned int it;

		if (ioctl(fd, DRM_IOCTL_MODE_CREATE_DUMB, &cd2) < 0)
			die("swap: CREATE_DUMB 2");
		md2 = (struct drm_mode_map_dumb){ .handle = cd2.handle };
		if (ioctl(fd, DRM_IOCTL_MODE_MAP_DUMB, &md2) < 0)
			die("swap: MAP_DUMB 2");
		buf2 = mmap(NULL, cd2.size, PROT_READ | PROT_WRITE,
		            MAP_SHARED, fd, md2.offset);
		if (buf2 == MAP_FAILED)
			die("swap: mmap 2");
		p2 = (uint16_t *)buf2;
		for (k = 0; k < cd2.size / 2; k++)
			p2[k] = blue;
		munmap(buf2, cd2.size);

		fb2b = (struct drm_mode_fb_cmd2){
			.width        = w,
			.height       = h,
			.pixel_format = fh->fourcc,
			.handles      = { cd2.handle, 0, 0, 0 },
			.pitches      = { cd2.pitch,  0, 0, 0 },
			.offsets      = { 0, 0, 0, 0 },
		};
		if (ioctl(fd, DRM_IOCTL_MODE_ADDFB2, &fb2b) < 0)
			die("swap: ADDFB2 2");

		fbs[0] = fb2.fb_id;
		fbs[1] = fb2b.fb_id;
		printf("swap: %u iterations, fb_ids = %u (current) <-> %u (blue)\n",
		       count, fbs[0], fbs[1]);

		gettimeofday(&t0, NULL);
		for (it = 0; it < count; it++) {
			sc.fb_id = fbs[(it + 1) & 1];
			if (ioctl(fd, DRM_IOCTL_MODE_SETCRTC, &sc) < 0)
				die("swap: SETCRTC");
		}
		gettimeofday(&t1, NULL);
		secs = (t1.tv_sec - t0.tv_sec) +
		       (t1.tv_usec - t0.tv_usec) / 1e6;
		printf("swap: %u iterations in %.3f s -> %.1f swaps/s, %.1f ms/swap\n",
		       count, secs, count / secs, (secs * 1000) / count);

		close(fd);
		return 0;
	}

	printf("scanout active, sleeping 5s (panel should show %s)\n", which);
	sleep(5);

	close(fd);
	return 0;
}
