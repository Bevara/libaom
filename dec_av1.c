/*
 *			GPAC - Multimedia Framework C SDK
 *
 *  This file is part of GPAC / AV1 video decoder filter
 *  based on libaom (https://aomedia.googlesource.com/aom/)
 *
 *  Pairs with a demuxer (e.g. webmdmx) that provides framed AV1
 *  temporal units (one or more OBUs per packet, low-overhead
 *  bitstream format) - this filter does not parse a container itself.
 */

#include <gpac/filters.h>
#include <gpac/constants.h>
#include <string.h>

#include <aom/aom_decoder.h>
#include <aom/aomdx.h>

typedef struct
{
	GF_FilterPid *ipid, *opid;

	aom_codec_ctx_t codec;
	Bool codec_ready;

	u32 width, height;
	Bool is_playing;
	/* a still picture is written as RGB, see av1dec_reconfigure_output */
	Bool to_rgb;
} GF_AV1DecCtx;

static GF_Err av1dec_configure_pid(GF_Filter *filter, GF_FilterPid *pid, Bool is_remove)
{
	GF_AV1DecCtx *ctx = (GF_AV1DecCtx *)gf_filter_get_udta(filter);

	if (is_remove)
	{
		if (ctx->opid)
		{
			gf_filter_pid_remove(ctx->opid);
			ctx->opid = NULL;
		}
		if (ctx->codec_ready)
		{
			aom_codec_destroy(&ctx->codec);
			ctx->codec_ready = GF_FALSE;
		}
		ctx->ipid = NULL;
		return GF_OK;
	}
	if (!gf_filter_pid_check_caps(pid))
		return GF_NOT_SUPPORTED;

	ctx->ipid = pid;

	if (!ctx->opid)
	{
		ctx->opid = gf_filter_pid_new(filter);
	}

	gf_filter_pid_copy_properties(ctx->opid, ctx->ipid);
	gf_filter_pid_set_property(ctx->opid, GF_PROP_PID_CODECID, &PROP_UINT(GF_CODECID_RAW));
	gf_filter_pid_set_property(ctx->opid, GF_PROP_PID_PIXFMT, &PROP_UINT(GF_PIXEL_YUV));

	if (!ctx->codec_ready)
	{
		aom_codec_err_t res = aom_codec_dec_init(&ctx->codec, aom_codec_av1_dx(), NULL, 0);
		if (res != AOM_CODEC_OK)
		{
			GF_LOG(GF_LOG_ERROR, GF_LOG_CODEC, ("[AV1Dec] Failed to init libaom decoder: %s\n", aom_codec_error(&ctx->codec)));
			return GF_IO_ERR;
		}
		ctx->codec_ready = GF_TRUE;
	}

	return GF_OK;
}

static Bool av1dec_process_event(GF_Filter *filter, const GF_FilterEvent *evt)
{
	GF_AV1DecCtx *ctx = (GF_AV1DecCtx *)gf_filter_get_udta(filter);
	switch (evt->base.type)
	{
	case GF_FEVT_PLAY:
		ctx->is_playing = GF_TRUE;
		return GF_FALSE;
	case GF_FEVT_STOP:
		ctx->is_playing = GF_FALSE;
		return GF_FALSE;
	default:
		return GF_FALSE;
	}
}

/* YUV is what the decoder gives and what an encoder takes. An image is written
 * from RGB, and the session has nothing to convert one to the other: an AVIF
 * ended on "No suitable filter to adapt caps between pid ... in filter av1dec
 * to filter writegen". The session calls this only because the two formats are
 * also in the capabilities, with GF_CAPFLAG_RECONFIG.
 *
 * Done here and not by a converter filter: with rgb2yuv loaded before such a
 * converter, the session never ended. */
static GF_Err av1dec_reconfigure_output(GF_Filter *filter, GF_FilterPid *pid)
{
	const GF_PropertyValue *p;
	GF_AV1DecCtx *ctx = (GF_AV1DecCtx *)gf_filter_get_udta(filter);

	if (ctx->opid != pid)
		return GF_BAD_PARAM;

	p = gf_filter_pid_caps_query(pid, GF_PROP_PID_CODECID);
	if (p && (p->value.uint != GF_CODECID_RAW))
		return GF_NOT_SUPPORTED;

	p = gf_filter_pid_caps_query(pid, GF_PROP_PID_PIXFMT);
	if (!p)
		return GF_OK;
	if ((p->value.uint != GF_PIXEL_RGB) && (p->value.uint != GF_PIXEL_YUV))
		return GF_NOT_SUPPORTED;

	ctx->to_rgb = (p->value.uint == GF_PIXEL_RGB) ? GF_TRUE : GF_FALSE;
	/* the stride depends on it: the next picture announces its size again */
	ctx->width = ctx->height = 0;
	gf_filter_pid_set_property(ctx->opid, GF_PROP_PID_PIXFMT, &PROP_UINT(p->value.uint));
	return GF_OK;
}

#define AV1DEC_CLIP(_v) ((u8)(((_v) < 0) ? 0 : (((_v) > 255) ? 255 : (_v))))

/* A sample brought to 8 bits, rounded: libaom gives 10 and 12-bit pictures, and
 * 8-bit ones too when built so, as 16-bit samples. */
static u32 av1dec_sample(const aom_image_t *img, int plane, u32 x, u32 y)
{
	const u8 *row = img->planes[plane] + (size_t)y * img->stride[plane];
	u32 v, shift;

	if (!(img->fmt & AOM_IMG_FMT_HIGHBITDEPTH))
		return row[x];
	v = ((const u16 *)row)[x];
	shift = (img->bit_depth > 8) ? img->bit_depth - 8 : 0;
	if (shift)
		v = (v + (1 << (shift - 1))) >> shift;
	return (v > 255) ? 255 : v;
}

/* The matrix and the range are those of the stream; BT.601 when it does not
 * say, as for a still picture. */
static void av1dec_write_rgb(const aom_image_t *img, u32 w, u32 h, u8 *dst)
{
	u32 x, y;
	Float kr = 0.299f, kb = 0.114f, kg, y_scale, c_scale, unit = 1;
	Bool high = (img->fmt & AOM_IMG_FMT_HIGHBITDEPTH) ? GF_TRUE : GF_FALSE;
	Bool full = (img->range == AOM_CR_FULL_RANGE) ? GF_TRUE : GF_FALSE;
	Bool identity = (img->mc == AOM_CICP_MC_IDENTITY) ? GF_TRUE : GF_FALSE;
	Float y_off, c_off;

	if (img->mc == AOM_CICP_MC_BT_709) { kr = 0.2126f; kb = 0.0722f; }
	else if (img->mc == AOM_CICP_MC_BT_2020_NCL) { kr = 0.2627f; kb = 0.0593f; }
	kg = 1 - kr - kb;

	/* the levels of the stream, 0 to 1023 for 10 bits, brought to 0..255 once
	 * converted: rounding the samples first would lose what they add */
	if (high && (img->bit_depth > 8))
		unit = (Float)(1 << (img->bit_depth - 8));
	y_off = full ? 0 : 16 * unit;
	c_off = 128 * unit;
	y_scale = full ? 255.0f / (256 * unit - 1) : 255.0f / (219 * unit);
	c_scale = full ? 255.0f / (256 * unit - 1) : 255.0f / (224 * unit);

	for (y = 0; y < h; y++)
	{
		const u8 *py = img->planes[AOM_PLANE_Y] + (size_t)y * img->stride[AOM_PLANE_Y];
		const u8 *pu = img->planes[AOM_PLANE_U] + (size_t)(y >> img->y_chroma_shift) * img->stride[AOM_PLANE_U];
		const u8 *pv = img->planes[AOM_PLANE_V] + (size_t)(y >> img->y_chroma_shift) * img->stride[AOM_PLANE_V];

		for (x = 0; x < w; x++)
		{
			u32 cx = x >> img->x_chroma_shift;
			Float l = high ? ((const u16 *)py)[x] : py[x];
			Float u = high ? ((const u16 *)pu)[cx] : pu[cx];
			Float v = high ? ((const u16 *)pv)[cx] : pv[cx];
			s32 r, g, b;

			l = (l - y_off) * y_scale;
			if (identity)
			{
				/* the planes are G, B and R, all with the range of Y */
				r = (s32)((v - y_off) * y_scale + 0.5f);
				g = (s32)(l + 0.5f);
				b = (s32)((u - y_off) * y_scale + 0.5f);
			}
			else
			{
				u = (u - c_off) * c_scale;
				v = (v - c_off) * c_scale;
				r = (s32)(l + 2 * (1 - kr) * v + 0.5f);
				g = (s32)(l - (2 * (1 - kr) * kr * v + 2 * (1 - kb) * kb * u) / kg + 0.5f);
				b = (s32)(l + 2 * (1 - kb) * u + 0.5f);
			}
			*dst++ = AV1DEC_CLIP(r);
			*dst++ = AV1DEC_CLIP(g);
			*dst++ = AV1DEC_CLIP(b);
		}
	}
}

static void av1dec_send_frame(GF_AV1DecCtx *ctx, const aom_image_t *img, u64 cts)
{
	GF_FilterPacket *dst_pck;
	u8 *output;
	u32 y, c;
	u32 w = img->d_w;
	u32 h = img->d_h;
	/* what leaves as YUV is 8-bit 4:2:0, whatever the stream holds */
	Bool as_is = (!(img->fmt & AOM_IMG_FMT_HIGHBITDEPTH) && img->x_chroma_shift && img->y_chroma_shift) ? GF_TRUE : GF_FALSE;
	u32 x;
	u32 cw = (w + 1) >> 1;
	u32 ch = (h + 1) >> 1;
	u32 y_size = w * h;
	u32 c_size = cw * ch;
	u32 out_size = ctx->to_rgb ? 3 * y_size : y_size + 2 * c_size;

	if ((w != ctx->width) || (h != ctx->height))
	{
		ctx->width = w;
		ctx->height = h;
		gf_filter_pid_set_property(ctx->opid, GF_PROP_PID_WIDTH, &PROP_UINT(w));
		gf_filter_pid_set_property(ctx->opid, GF_PROP_PID_HEIGHT, &PROP_UINT(h));
		gf_filter_pid_set_property(ctx->opid, GF_PROP_PID_STRIDE, &PROP_UINT(ctx->to_rgb ? 3 * w : w));
		/* the colour description of the sequence header, which the container
		 * need not repeat; libaom's numbers are the property's */
		if ((img->cp != AOM_CICP_CP_UNSPECIFIED) || (img->tc != AOM_CICP_TC_UNSPECIFIED) || (img->mc != AOM_CICP_MC_UNSPECIFIED))
		{
			gf_filter_pid_set_property(ctx->opid, GF_PROP_PID_COLR_PRIMARIES, &PROP_UINT(img->cp));
			gf_filter_pid_set_property(ctx->opid, GF_PROP_PID_COLR_TRANSFER, &PROP_UINT(img->tc));
			gf_filter_pid_set_property(ctx->opid, GF_PROP_PID_COLR_MX, &PROP_UINT(img->mc));
			gf_filter_pid_set_property(ctx->opid, GF_PROP_PID_COLR_RANGE, &PROP_BOOL((img->range == AOM_CR_FULL_RANGE) ? GF_TRUE : GF_FALSE));
		}
	}

	dst_pck = gf_filter_pck_new_alloc(ctx->opid, out_size, &output);
	if (!dst_pck) return;

	if (ctx->to_rgb)
	{
		av1dec_write_rgb(img, w, h, output);
		gf_filter_pck_set_cts(dst_pck, cts);
		gf_filter_pck_set_sap(dst_pck, GF_FILTER_SAP_1);
		gf_filter_pck_send(dst_pck);
		return;
	}

	if (!as_is)
	{
		u32 sx = 1 - img->x_chroma_shift, sy = 1 - img->y_chroma_shift;

		for (y = 0; y < h; y++)
			for (x = 0; x < w; x++)
				*output++ = (u8)av1dec_sample(img, AOM_PLANE_Y, x, y);
		for (c = AOM_PLANE_U; c <= AOM_PLANE_V; c++)
			for (y = 0; y < ch; y++)
				for (x = 0; x < cw; x++)
					*output++ = (u8)av1dec_sample(img, c, x << sx, y << sy);

		gf_filter_pck_set_cts(dst_pck, cts);
		gf_filter_pck_set_sap(dst_pck, GF_FILTER_SAP_1);
		gf_filter_pck_send(dst_pck);
		return;
	}

	for (y = 0; y < h; y++)
	{
		memcpy(output + y * w, img->planes[AOM_PLANE_Y] + y * img->stride[AOM_PLANE_Y], w);
	}
	output += y_size;

	for (c = AOM_PLANE_U; c <= AOM_PLANE_V; c++)
	{
		for (y = 0; y < ch; y++)
		{
			memcpy(output + y * cw, img->planes[c] + y * img->stride[c], cw);
		}
		output += c_size;
	}

	gf_filter_pck_set_cts(dst_pck, cts);
	gf_filter_pck_set_sap(dst_pck, GF_FILTER_SAP_1);
	gf_filter_pck_send(dst_pck);
}

static void av1dec_flush_frames(GF_AV1DecCtx *ctx, u64 cts)
{
	aom_codec_iter_t iter = NULL;
	aom_image_t *img;
	while ((img = aom_codec_get_frame(&ctx->codec, &iter)) != NULL)
	{
		av1dec_send_frame(ctx, img, cts);
	}
}

static GF_Err av1dec_process(GF_Filter *filter)
{
	GF_FilterPacket *pck;
	u8 *data;
	u32 size;
	u64 cts;
	aom_codec_err_t res;
	GF_AV1DecCtx *ctx = (GF_AV1DecCtx *)gf_filter_get_udta(filter);

	pck = gf_filter_pid_get_packet(ctx->ipid);
	if (!pck)
	{
		if (gf_filter_pid_is_eos(ctx->ipid))
		{
			gf_filter_pid_set_eos(ctx->opid);
			return GF_EOS;
		}
		return GF_OK;
	}
	data = (u8 *)gf_filter_pck_get_data(pck, &size);
	if (!data)
	{
		gf_filter_pid_drop_packet(ctx->ipid);
		return GF_IO_ERR;
	}
	cts = gf_filter_pck_get_cts(pck);

	res = aom_codec_decode(&ctx->codec, data, size, NULL);
	gf_filter_pid_drop_packet(ctx->ipid);

	if (res != AOM_CODEC_OK)
	{
		GF_LOG(GF_LOG_WARNING, GF_LOG_CODEC, ("[AV1Dec] Failed to decode frame: %s\n", aom_codec_error(&ctx->codec)));
		return GF_OK;
	}

	av1dec_flush_frames(ctx, cts);

	return GF_OK;
}

static void av1dec_finalize(GF_Filter *filter)
{
	GF_AV1DecCtx *ctx = (GF_AV1DecCtx *)gf_filter_get_udta(filter);
	if (ctx->codec_ready)
	{
		aom_codec_destroy(&ctx->codec);
		ctx->codec_ready = GF_FALSE;
	}
}

static const GF_FilterCapability AV1DecCaps[] =
	{
		CAP_UINT(GF_CAPS_INPUT, GF_PROP_PID_STREAM_TYPE, GF_STREAM_VISUAL),
		CAP_UINT(GF_CAPS_INPUT, GF_PROP_PID_CODECID, GF_CODECID_AV1),
		CAP_BOOL(GF_CAPS_INPUT_EXCLUDED, GF_PROP_PID_UNFRAMED, GF_TRUE),
		CAP_UINT(GF_CAPS_OUTPUT, GF_PROP_PID_STREAM_TYPE, GF_STREAM_VISUAL),
		CAP_UINT(GF_CAPS_OUTPUT, GF_PROP_PID_CODECID, GF_CODECID_RAW),
		/* { code, val, name, flags }: what av1dec_reconfigure_output can give */
		{GF_PROP_PID_PIXFMT, {GF_PROP_UINT, {.uint = GF_PIXEL_YUV}}, NULL,
		 GF_CAPFLAG_IN_BUNDLE | GF_CAPFLAG_OUTPUT | GF_CAPFLAG_RECONFIG},
		{GF_PROP_PID_PIXFMT, {GF_PROP_UINT, {.uint = GF_PIXEL_RGB}}, NULL,
		 GF_CAPFLAG_IN_BUNDLE | GF_CAPFLAG_OUTPUT | GF_CAPFLAG_RECONFIG},
};

GF_FilterRegister AV1DecoderRegister = {
	.name = "av1dec",
	GF_FS_SET_DESCRIPTION("AV1 video decoder")
		GF_FS_SET_HELP("This filter decodes AV1 video elementary streams using libaom.")
			.private_size = sizeof(GF_AV1DecCtx),
	SETCAPS(AV1DecCaps),
	.configure_pid = av1dec_configure_pid,
	.reconfigure_output = av1dec_reconfigure_output,
	.process = av1dec_process,
	.process_event = av1dec_process_event,
	.finalize = av1dec_finalize,
};

const GF_FilterRegister * EMSCRIPTEN_KEEPALIVE av1dec_register(GF_FilterSession *session)
{
	return &AV1DecoderRegister;
}

#include "filter_register.h"
__attribute__((constructor))
void register_av1dec(void) {
    gf_filter_auto_register("av1dec", av1dec_register);
}
