/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2025 Ayrton Muñoz
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY THE AUTHOR AND CONTRIBUTORS ``AS IS'' AND
 * ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
 * PURPOSE ARE DISCLAIMED.  IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR ANY
 * DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS
 * OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
 * HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT,
 * STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 */

#include <sys/param.h>
#include <sys/bus.h>
#include <sys/condvar.h>
#include <sys/kernel.h>
#include <sys/lock.h>
#include <sys/malloc.h>
#include <sys/module.h>
#include <sys/mutex.h>
#include <sys/sglist.h>
#include <sys/systm.h>

#include <machine/bus.h>

#include <dev/sound/pcm/sound.h>
#include <dev/virtio/sound/virtio_snd.h>
#include <dev/virtio/virtio.h>
#include <dev/virtio/virtqueue.h>

#include "channel_if.h"
#include "mixer_if.h"
#include "virtio_bus_if.h"
#include "virtio_if.h"

#define VTSND_NUM_QUEUES	4
#define VTSND_CONTROLQ		0
#define VTSND_EVENTQ		1
#define VTSND_TXQ		2
#define VTSND_RXQ		3
#define VTSND_TX_INFLIGHT	2

#define VTSND_S_OK		0x8000
#define VTSND_R_PCM_INFO	0x0100
#define VTSND_R_PCM_SET_PARAMS	0x0101
#define VTSND_R_PCM_PREPARE	0x0102
#define VTSND_R_PCM_RELEASE	0x0103
#define VTSND_R_PCM_START	0x0104
#define VTSND_R_PCM_STOP	0x0105

#define VTSND_RATE_5512		0
#define VTSND_RATE_8000		1
#define VTSND_RATE_11025	2
#define VTSND_RATE_16000	3
#define VTSND_RATE_22050	4
#define VTSND_RATE_32000	5
#define VTSND_RATE_44100	6
#define VTSND_RATE_48000	7
#define VTSND_RATE_64000	8
#define VTSND_RATE_88200	9
#define VTSND_RATE_96000	10
#define VTSND_RATE_176400	11
#define VTSND_RATE_192000	12
#define VTSND_RATE_384000	13
#define VTSND_RATE_COUNT	14

#define VTSND_FMT_S16		5
#define VTSND_FMT_S24		15
#define VTSND_FMT_S32		17

#define vtsnd_modern(_sc)	(((_sc)->features & VIRTIO_F_VERSION_1) != 0)
#define vtsnd_htog32(_sc, _v)	virtio_htog32(vtsnd_modern(_sc), (_v))
#define vtsnd_htog64(_sc, _v)	virtio_htog64(vtsnd_modern(_sc), (_v))
#define vtsnd_gtoh32(_sc, _v)	virtio_gtoh32(vtsnd_modern(_sc), (_v))
#define vtsnd_gtoh64(_sc, _v)	virtio_gtoh64(vtsnd_modern(_sc), (_v))

struct vtsnd_query_info {
	uint32_t code;
	uint32_t start_id;
	uint32_t count;
	uint32_t size;
};

struct vtsnd_pcm_info {
	uint32_t hdr;
	uint32_t features;
	uint64_t formats;
	uint64_t rates;
	uint8_t direction;
	uint8_t channels_min;
	uint8_t channels_max;
	uint8_t padding[5];
};

struct vtsnd_pcm_hdr {
	uint32_t code;
	uint32_t stream_id;
};

struct vtsnd_pcm_set_params {
	struct vtsnd_pcm_hdr hdr;
	uint32_t buffer_bytes;
	uint32_t period_bytes;
	uint32_t features;
	uint8_t channels;
	uint8_t format;
	uint8_t rate;
	uint8_t padding;
};

struct vtsnd_pcm_xfer {
	uint32_t stream_id;
};

struct vtsnd_pcm_status {
	uint32_t status;
	uint32_t latency_bytes;
};

struct vtsnd_device_config {
	uint32_t jacks;
	uint32_t streams;
	uint32_t chmaps;
	uint32_t controls;
};

struct vtsnd_stream {
	uint32_t id;
	uint64_t formats;
	uint64_t rates;
};

struct vtsnd_softc;
struct vtsnd_channel;

enum vtsnd_stream_state {
	VTSND_STREAM_RELEASED,
	VTSND_STREAM_PREPARED,
	VTSND_STREAM_RUNNING,
	VTSND_STREAM_DRAINING,
};

struct vtsnd_tx {
	struct vtsnd_channel *channel;
	struct sglist sg;
	struct sglist_seg segs[3];
	struct vtsnd_pcm_xfer hdr;
	struct vtsnd_pcm_status status;
	uint32_t epoch;
};

struct vtsnd_channel {
	struct vtsnd_softc *sc;
	struct snd_dbuf *buf;
	struct pcm_channel *pcm;
	struct mtx lock;
	struct cv drained;
	struct pcmchan_caps caps;
	uint32_t formats[4];
	uint32_t stream_id;
	uint32_t rate_min;
	uint32_t rate_max;
	uint32_t rate;
	uint32_t format;
	uint32_t ptr;
	uint32_t epoch;
	uint32_t inflight;
	uint32_t queued;
	enum vtsnd_stream_state state;
	bool params_changed;
};

struct vtsnd_softc {
	struct snddev_info pcm;
	device_t dev;
	uint64_t features;
	bus_dma_tag_t dma_tag;
	struct virtqueue *queues[VTSND_NUM_QUEUES];
	struct mtx control_lock;
	struct mtx tx_lock;
	struct vtsnd_stream *streams;
	struct vtsnd_channel **channels;
	uint32_t stream_count;
	uint32_t channel_count;
	uint32_t next_channel;
	bool pcm_initialized;
	bool queues_allocated;
};

static const uint32_t vtsnd_rates[VTSND_RATE_COUNT] = {
	5512, 8000, 11025, 16000, 22050, 32000, 44100,
	48000, 64000, 88200, 96000, 176400, 192000, 384000
};

static struct virtio_feature_desc vtsnd_feature_desc[] = {
	{ 0, NULL }
};

VIRTIO_SIMPLE_PNPINFO(virtio_snd, VIRTIO_ID_SOUND, "VirtIO Sound Adapter");

static int	vtsnd_probe(device_t);
static int	vtsnd_attach(device_t);
static int	vtsnd_detach(device_t);
static int	vtsnd_setup_features(struct vtsnd_softc *);
static int	vtsnd_alloc_virtqueues(struct vtsnd_softc *);
static int	vtsnd_query_streams(struct vtsnd_softc *, uint32_t);
static int	vtsnd_query_info(struct vtsnd_softc *, uint32_t,
		    struct vtsnd_pcm_info *);
static int	vtsnd_control_request(struct vtsnd_softc *, void *,
		    size_t, void *, size_t);
static int	vtsnd_stream_request(struct vtsnd_channel *, uint32_t);
static int	vtsnd_stream_stop(struct vtsnd_channel *);
static int	vtsnd_set_params(struct vtsnd_channel *);
static int	vtsnd_tx_start(struct vtsnd_channel *);
static int	vtsnd_tx_submit(struct vtsnd_channel *, struct vtsnd_tx *,
		    bool);
static void	vtsnd_tx_intr(void *);

static void *
vtsnd_channel_init(kobj_t obj, void *devinfo, struct snd_dbuf *buf,
    struct pcm_channel *pcm, int dir)
{
	struct vtsnd_softc *sc;
	struct vtsnd_stream *stream;
	struct vtsnd_channel *channel;
	unsigned int i, min_rate, max_rate;
	size_t bufsz;

	sc = devinfo;
	if (sc->next_channel >= sc->stream_count)
		return (NULL);
	stream = &sc->streams[sc->next_channel];
	channel = malloc(sizeof(*channel), M_DEVBUF, M_WAITOK | M_ZERO);
	channel->sc = sc;
	channel->buf = buf;
	channel->pcm = pcm;
	channel->stream_id = stream->id;
	channel->state = VTSND_STREAM_RELEASED;
	channel->rate = VTSND_RATE_48000;
	channel->format = SND_FORMAT(AFMT_S32_LE, 2, 0);
	channel->params_changed = true;
	mtx_init(&channel->lock, device_get_nameunit(sc->dev), "vtsnd channel",
	    MTX_DEF);
	cv_init(&channel->drained, "vtsnd drained");

	min_rate = VTSND_RATE_COUNT;
	max_rate = 0;
	for (i = 0; i < VTSND_RATE_COUNT; i++) {
		if ((stream->rates & (1ULL << i)) == 0)
			continue;
		min_rate = MIN(min_rate, i);
		max_rate = i;
	}
	if (min_rate == VTSND_RATE_COUNT) {
		device_printf(sc->dev, "stream %u has no supported sample rates\n",
		    stream->id);
		goto fail;
	}

	channel->rate_min = vtsnd_rates[min_rate];
	channel->rate_max = vtsnd_rates[max_rate];
	channel->caps.minspeed = channel->rate_min;
	channel->caps.maxspeed = channel->rate_max;
	channel->caps.fmtlist = channel->formats;
	channel->formats[0] = 0;
	i = 0;
	if (stream->formats & (1ULL << VTSND_FMT_S32))
		channel->formats[i++] = SND_FORMAT(AFMT_S32_LE, 2, 0);
	if (stream->formats & (1ULL << VTSND_FMT_S24))
		channel->formats[i++] = SND_FORMAT(AFMT_S24_LE, 2, 0);
	if (stream->formats & (1ULL << VTSND_FMT_S16))
		channel->formats[i++] = SND_FORMAT(AFMT_S16_LE, 2, 0);
	channel->formats[i] = 0;

	bufsz = pcm_getbuffersize(sc->dev, 2 * 1024, 32 * 1024, 64 * 1024);
	if (sndbuf_alloc(buf, sc->dma_tag, BUS_DMA_ZERO, bufsz) != 0) {
		device_printf(sc->dev, "cannot allocate DMA buffer for stream %u\n",
		    stream->id);
		goto fail;
	}

	sc->channels[sc->next_channel++] = channel;
	sc->channel_count++;
	return (channel);

fail:
	cv_destroy(&channel->drained);
	mtx_destroy(&channel->lock);
	free(channel, M_DEVBUF);
	return (NULL);
}

static int
vtsnd_channel_free(kobj_t obj, void *data)
{
	struct vtsnd_channel *channel;
	struct vtsnd_softc *sc;
	uint32_t i;

	channel = data;
	sc = channel->sc;

	mtx_lock(&channel->lock);
	(void)vtsnd_stream_stop(channel);
	while (channel->inflight != 0)
		cv_wait(&channel->drained, &channel->lock);
	mtx_unlock(&channel->lock);

	for (i = 0; i < sc->channel_count; i++) {
		if (sc->channels[i] == channel) {
			sc->channels[i] = NULL;
			break;
		}
	}
	cv_destroy(&channel->drained);
	mtx_destroy(&channel->lock);
	free(channel, M_DEVBUF);
	return (0);
}

static int
vtsnd_channel_setformat(kobj_t obj, void *data, uint32_t format)
{
	struct vtsnd_channel *channel;
	unsigned int i;

	channel = data;
	for (i = 0; channel->formats[i] != 0; i++) {
		if (format == channel->formats[i]) {
			mtx_lock(&channel->lock);
			if (channel->format != format) {
				channel->format = format;
				channel->params_changed = true;
			}
			mtx_unlock(&channel->lock);
			return (0);
		}
	}
	return (EINVAL);
}

static uint32_t
vtsnd_channel_setspeed(kobj_t obj, void *data, uint32_t speed)
{
	struct vtsnd_channel *channel;
	uint32_t bounded, selected;
	uint64_t best_delta, delta;
	unsigned int i;

	channel = data;
	bounded = MIN(MAX(speed, channel->rate_min), channel->rate_max);
	selected = vtsnd_rates[0];
	best_delta = UINT64_MAX;
	for (i = 0; i < VTSND_RATE_COUNT; i++) {
		delta = (vtsnd_rates[i] > bounded) ?
		    vtsnd_rates[i] - bounded : bounded - vtsnd_rates[i];
		if (delta < best_delta) {
			selected = vtsnd_rates[i];
			best_delta = delta;
		}
	}

	mtx_lock(&channel->lock);
	if (channel->rate != selected) {
		channel->rate = selected;
		channel->params_changed = true;
	}
	mtx_unlock(&channel->lock);
	return (selected);
}

static uint32_t
vtsnd_channel_setblocksize(kobj_t obj, void *data, uint32_t blocksize)
{
	struct vtsnd_channel *channel;

	channel = data;
	return (channel->buf->blksz);
}

static int
vtsnd_channel_trigger(kobj_t obj, void *data, int go)
{
	struct vtsnd_channel *channel;
	int error;

	channel = data;
	if (!PCMTRIG_COMMON(go))
		return (0);

	mtx_lock(&channel->lock);
	error = 0;
	switch (go) {
	case PCMTRIG_START:
		error = vtsnd_stream_stop(channel);
		if (error != 0)
			break;
		if (channel->params_changed) {
			error = vtsnd_set_params(channel);
			if (error != 0)
				break;
			channel->params_changed = false;
		}
		error = vtsnd_stream_request(channel, VTSND_R_PCM_PREPARE);
		if (error != 0)
			break;
		channel->state = VTSND_STREAM_PREPARED;
		error = vtsnd_tx_start(channel);
		if (error != 0) {
			(void)vtsnd_stream_stop(channel);
			break;
		}
		error = vtsnd_stream_request(channel, VTSND_R_PCM_START);
		if (error == 0)
			channel->state = VTSND_STREAM_RUNNING;
		break;
	case PCMTRIG_STOP:
	case PCMTRIG_ABORT:
		if (channel->queued == 0)
			error = vtsnd_stream_stop(channel);
		else if (channel->state == VTSND_STREAM_RUNNING)
			channel->state = VTSND_STREAM_DRAINING;
		break;
	default:
		break;
	}
	mtx_unlock(&channel->lock);
	return (error);
}

static uint32_t
vtsnd_channel_getptr(kobj_t obj, void *data)
{
	struct vtsnd_channel *channel;
	uint32_t ptr;

	channel = data;
	mtx_lock(&channel->lock);
	ptr = channel->ptr;
	mtx_unlock(&channel->lock);
	return (ptr);
}

static struct pcmchan_caps *
vtsnd_channel_getcaps(kobj_t obj, void *data)
{
	struct vtsnd_channel *channel;

	channel = data;
	return (&channel->caps);
}

static kobj_method_t vtsnd_channel_methods[] = {
	KOBJMETHOD(channel_init, vtsnd_channel_init),
	KOBJMETHOD(channel_free, vtsnd_channel_free),
	KOBJMETHOD(channel_setformat, vtsnd_channel_setformat),
	KOBJMETHOD(channel_setspeed, vtsnd_channel_setspeed),
	KOBJMETHOD(channel_setblocksize, vtsnd_channel_setblocksize),
	KOBJMETHOD(channel_trigger, vtsnd_channel_trigger),
	KOBJMETHOD(channel_getptr, vtsnd_channel_getptr),
	KOBJMETHOD(channel_getcaps, vtsnd_channel_getcaps),
	KOBJMETHOD_END
};

CHANNEL_DECLARE(vtsnd_channel);

static int
vtsnd_mixer_init(struct snd_mixer *mixer)
{
	struct vtsnd_softc *sc;

	sc = mix_getdevinfo(mixer);
	pcm_setflags(sc->dev, pcm_getflags(sc->dev) | SD_F_SOFTPCMVOL);
	mix_setdevs(mixer, SOUND_MASK_PCM | SOUND_MASK_VOLUME |
	    SOUND_MASK_RECLEV);
	mix_setrecdevs(mixer, SOUND_MASK_RECLEV);
	return (0);
}

static int
vtsnd_mixer_set(struct snd_mixer *mixer, unsigned dev, unsigned left,
    unsigned right)
{
	return (0);
}

static uint32_t
vtsnd_mixer_setrecsrc(struct snd_mixer *mixer, uint32_t src)
{
	return (src == SOUND_MASK_RECLEV ? src : 0);
}

static kobj_method_t vtsnd_mixer_methods[] = {
	KOBJMETHOD(mixer_init, vtsnd_mixer_init),
	KOBJMETHOD(mixer_set, vtsnd_mixer_set),
	KOBJMETHOD(mixer_setrecsrc, vtsnd_mixer_setrecsrc),
	KOBJMETHOD_END
};

MIXER_DECLARE(vtsnd_mixer);

static int
vtsnd_setup_features(struct vtsnd_softc *sc)
{

	sc->features = virtio_negotiate_features(sc->dev, VIRTIO_F_VERSION_1);
	return (virtio_finalize_features(sc->dev));
}

static int
vtsnd_alloc_virtqueues(struct vtsnd_softc *sc)
{
	struct vq_alloc_info info[VTSND_NUM_QUEUES];
	const char *name;

	name = device_get_nameunit(sc->dev);
	VQ_ALLOC_INFO_INIT(&info[VTSND_CONTROLQ], 0, NULL, sc,
	    &sc->queues[VTSND_CONTROLQ], "%s control", name);
	VQ_ALLOC_INFO_INIT(&info[VTSND_EVENTQ], 0, NULL, sc,
	    &sc->queues[VTSND_EVENTQ], "%s event", name);
	VQ_ALLOC_INFO_INIT(&info[VTSND_TXQ], 0, vtsnd_tx_intr, sc,
	    &sc->queues[VTSND_TXQ], "%s tx", name);
	VQ_ALLOC_INFO_INIT(&info[VTSND_RXQ], 0, NULL, sc,
	    &sc->queues[VTSND_RXQ], "%s rx", name);

	return (virtio_alloc_virtqueues(sc->dev, VTSND_NUM_QUEUES, info));
}

static int
vtsnd_control_request(struct vtsnd_softc *sc, void *request,
    size_t request_len, void *response, size_t response_len)
{
	struct sglist sg;
	struct sglist_seg segs[2];
	void *cookie;
	int error;

	sglist_init(&sg, nitems(segs), segs);
	error = sglist_append(&sg, request, request_len);
	if (error == 0)
		error = sglist_append(&sg, response, response_len);
	if (error != 0)
		return (error);

	mtx_lock(&sc->control_lock);
	error = virtqueue_enqueue(sc->queues[VTSND_CONTROLQ], &sg, &sg, 1, 1);
	if (error == 0) {
		virtqueue_notify(sc->queues[VTSND_CONTROLQ]);
		cookie = virtqueue_poll(sc->queues[VTSND_CONTROLQ], NULL);
		if (cookie != &sg)
			error = EIO;
	}
	mtx_unlock(&sc->control_lock);
	return (error);
}

static int
vtsnd_query_info(struct vtsnd_softc *sc, uint32_t num_streams,
    struct vtsnd_pcm_info *info)
{
	struct vtsnd_query_info req;
	struct sglist sg;
	struct sglist_seg segs[3];
	uint32_t status;
	void *cookie;
	int error;

	req.code = vtsnd_htog32(sc, VTSND_R_PCM_INFO);
	req.start_id = 0;
	req.count = vtsnd_htog32(sc, num_streams);
	req.size = vtsnd_htog32(sc, sizeof(*info));
	status = 0;

	sglist_init(&sg, nitems(segs), segs);
	error = sglist_append(&sg, &req, sizeof(req));
	if (error == 0)
		error = sglist_append(&sg, &status, sizeof(status));
	if (error == 0 && num_streams != 0)
		error = sglist_append(&sg, info,
		    num_streams * sizeof(*info));
	if (error != 0)
		return (error);

	mtx_lock(&sc->control_lock);
	error = virtqueue_enqueue(sc->queues[VTSND_CONTROLQ], &sg, &sg, 1,
	    num_streams == 0 ? 1 : 2);
	if (error == 0) {
		virtqueue_notify(sc->queues[VTSND_CONTROLQ]);
		cookie = virtqueue_poll(sc->queues[VTSND_CONTROLQ], NULL);
		if (cookie != &sg)
			error = EIO;
		else if (vtsnd_gtoh32(sc, status) != VTSND_S_OK)
			error = ENXIO;
	}
	mtx_unlock(&sc->control_lock);
	if (error != 0)
		return (error);

	for (uint32_t i = 0; i < num_streams; i++) {
		info[i].hdr = vtsnd_gtoh32(sc, info[i].hdr);
		info[i].features = vtsnd_gtoh32(sc, info[i].features);
		info[i].formats = vtsnd_gtoh64(sc, info[i].formats);
		info[i].rates = vtsnd_gtoh64(sc, info[i].rates);
	}
	return (0);
}

static int
vtsnd_query_streams(struct vtsnd_softc *sc, uint32_t count)
{
	struct vtsnd_pcm_info *info;
	size_t size;
	uint32_t i, noutput, out;
	int error;

	if (count > PCM_MAXCHANS)
		return (EOVERFLOW);
	if (count == 0)
		return (ENXIO);
	size = count * sizeof(*info);
	info = malloc(size, M_DEVBUF, M_WAITOK | M_ZERO);
	error = vtsnd_query_info(sc, count, info);
	if (error != 0)
		goto out;

	noutput = 0;
	for (i = 0; i < count; i++) {
		if (info[i].direction == 0)
			noutput++;
	}
	if (noutput == 0) {
		error = ENXIO;
		goto out;
	}

	sc->streams = mallocarray(noutput, sizeof(*sc->streams), M_DEVBUF,
	    M_WAITOK | M_ZERO);
	sc->channels = mallocarray(noutput, sizeof(*sc->channels), M_DEVBUF,
	    M_WAITOK | M_ZERO);
	sc->stream_count = noutput;
	for (i = 0, out = 0; i < count; i++) {
		if (info[i].direction != 0)
			continue;
		sc->streams[out].id = i;
		sc->streams[out].formats = info[i].formats;
		sc->streams[out].rates = info[i].rates;
		out++;
	}
	error = 0;
out:
	free(info, M_DEVBUF);
	return (error);
}

static int
vtsnd_stream_request(struct vtsnd_channel *channel, uint32_t code)
{
	struct vtsnd_pcm_hdr req;
	uint32_t status;
	int error;

	req.code = vtsnd_htog32(channel->sc, code);
	req.stream_id = vtsnd_htog32(channel->sc, channel->stream_id);
	status = 0;
	error = vtsnd_control_request(channel->sc, &req, sizeof(req), &status,
	    sizeof(status));
	if (error == 0 && vtsnd_gtoh32(channel->sc, status) != VTSND_S_OK)
		error = EINVAL;
	return (error);
}

static int
vtsnd_stream_stop(struct vtsnd_channel *channel)
{
	int error;

	if (channel->state == VTSND_STREAM_RUNNING ||
	    channel->state == VTSND_STREAM_DRAINING) {
		channel->state = VTSND_STREAM_PREPARED;
		error = vtsnd_stream_request(channel, VTSND_R_PCM_STOP);
		if (error != 0)
			return (error);
	}
	if (channel->state == VTSND_STREAM_PREPARED) {
		channel->state = VTSND_STREAM_RELEASED;
		error = vtsnd_stream_request(channel, VTSND_R_PCM_RELEASE);
		if (error != 0)
			return (error);
	}
	return (0);
}

static int
vtsnd_set_params(struct vtsnd_channel *channel)
{
	struct vtsnd_pcm_set_params req;
	uint32_t status;
	int i, error;

	req.hdr.code = vtsnd_htog32(channel->sc, VTSND_R_PCM_SET_PARAMS);
	req.hdr.stream_id = vtsnd_htog32(channel->sc, channel->stream_id);
	req.buffer_bytes = vtsnd_htog32(channel->sc, channel->buf->bufsize);
	req.period_bytes = vtsnd_htog32(channel->sc, channel->buf->blksz);
	req.features = 0;
	req.channels = 2;
	req.padding = 0;
	req.format = VTSND_FMT_S32;
	if (channel->format == SND_FORMAT(AFMT_S24_LE, 2, 0))
		req.format = VTSND_FMT_S24;
	else if (channel->format == SND_FORMAT(AFMT_S16_LE, 2, 0))
		req.format = VTSND_FMT_S16;
	for (i = 0; i < VTSND_RATE_COUNT; i++) {
		if (vtsnd_rates[i] == channel->rate)
			break;
	}
	if (i == VTSND_RATE_COUNT)
		return (EINVAL);
	req.rate = i;
	status = 0;
	error = vtsnd_control_request(channel->sc, &req, sizeof(req), &status,
	    sizeof(status));
	if (error == 0 && vtsnd_gtoh32(channel->sc, status) != VTSND_S_OK)
		error = EINVAL;
	return (error);
}

static int
vtsnd_tx_submit(struct vtsnd_channel *channel, struct vtsnd_tx *tx,
    bool new_tx)
{
	struct snd_dbuf *buf;
	bus_addr_t offset;
	int error;

	buf = channel->buf;
	if (buf->bufsize == 0 || buf->blksz == 0 ||
	    buf->blksz > buf->bufsize)
		return (EINVAL);

	tx->channel = channel;
	tx->epoch = channel->epoch;
	tx->hdr.stream_id = vtsnd_htog32(channel->sc, channel->stream_id);
	tx->status.status = 0;
	tx->status.latency_bytes = 0;
	sglist_init(&tx->sg, nitems(tx->segs), tx->segs);
	error = sglist_append(&tx->sg, &tx->hdr, sizeof(tx->hdr));
	if (error == 0) {
		offset = (channel->ptr +
		    channel->queued * buf->blksz) % buf->bufsize;
		error = sglist_append_phys(&tx->sg,
		    (vm_paddr_t)(buf->buf_addr + offset), buf->blksz);
	}
	if (error == 0)
		error = sglist_append(&tx->sg, &tx->status, sizeof(tx->status));
	if (error != 0)
		return (error);

	mtx_lock(&channel->sc->tx_lock);
	error = virtqueue_enqueue(channel->sc->queues[VTSND_TXQ], tx,
	    &tx->sg, 2, 1);
	if (error == 0) {
		channel->queued++;
		if (new_tx)
			channel->inflight++;
		device_printf(channel->sc->dev,
        "TX SUBMIT: stream=%u queued=%u inflight=%u epoch=%u\n",
        channel->stream_id, channel->queued,
        channel->inflight, tx->epoch);
		virtqueue_notify(channel->sc->queues[VTSND_TXQ]);
		device_printf(channel->sc->dev,
    "TX NOTIFIED: stream=%u\n", channel->stream_id);
	}
	mtx_unlock(&channel->sc->tx_lock);
	return (error);
}

static int
vtsnd_tx_start(struct vtsnd_channel *channel)
{
	struct vtsnd_tx *tx;
	int error;

	channel->epoch++;
	channel->queued = 0;
	channel->ptr = 0;
	while (channel->queued < VTSND_TX_INFLIGHT) {
		tx = malloc(sizeof(*tx), M_DEVBUF, M_NOWAIT | M_ZERO);
		if (tx == NULL)
			return (ENOMEM);
		error = vtsnd_tx_submit(channel, tx, true);
		if (error != 0) {
			free(tx, M_DEVBUF);
			return (error);
		}
	}
	return (0);
}

static void
vtsnd_tx_intr(void *arg)
{
	struct vtsnd_softc *sc;
	struct vtsnd_channel *channel;
	struct vtsnd_tx *tx;
	bool current, resubmitted;

	sc = arg;
	device_printf(sc->dev, "TX INTERRUPT FIRED\n");
	
	for (;;) {
		mtx_lock(&sc->tx_lock);
		tx = virtqueue_dequeue(sc->queues[VTSND_TXQ], NULL);
		mtx_unlock(&sc->tx_lock);
		if (tx == NULL)
			break;

		device_printf(sc->dev,
    "TX COMPLETE: stream=%u status=%#x latency=%u epoch=%u\n",
    tx->channel->stream_id,
    vtsnd_gtoh32(sc, tx->status.status),
    vtsnd_gtoh32(sc, tx->status.latency_bytes),
    tx->epoch);

		channel = tx->channel;
		mtx_lock(&channel->lock);
		current = tx->epoch == channel->epoch &&
		    channel->state == VTSND_STREAM_RUNNING;
		if (tx->epoch == channel->epoch) {
			channel->queued--;
			if (current)
				channel->ptr = (channel->ptr +
				    channel->buf->blksz) % channel->buf->bufsize;
		}
		mtx_unlock(&channel->lock);

		if (current)
			chn_intr(channel->pcm);

		mtx_lock(&channel->lock);
		resubmitted = current && tx->epoch == channel->epoch &&
		    channel->state == VTSND_STREAM_RUNNING &&
		    vtsnd_tx_submit(channel, tx, false) == 0;
		if (!resubmitted) {
			channel->inflight--;
			cv_broadcast(&channel->drained);
			if (channel->state == VTSND_STREAM_DRAINING &&
			    channel->queued == 0)
				(void)vtsnd_stream_stop(channel);
		}
		mtx_unlock(&channel->lock);
		if (!resubmitted)
			free(tx, M_DEVBUF);
	}
}

static int
vtsnd_probe(device_t dev)
{

	return (VIRTIO_SIMPLE_PROBE(dev, virtio_snd));
}

int
vtsnd_device_probe(device_t dev)
{

	return (vtsnd_probe(dev));
}

static int
vtsnd_attach(device_t dev)
{
	struct vtsnd_softc *sc;
	struct vtsnd_device_config config;
	char status[SND_STATUSLEN];
	uint32_t count;
	int error;

	sc = device_get_softc(dev);
	sc->dev = dev;
	mtx_init(&sc->control_lock, device_get_nameunit(dev),
	    "vtsnd control", MTX_DEF);
	mtx_init(&sc->tx_lock, device_get_nameunit(dev), "vtsnd tx", MTX_DEF);
	virtio_set_feature_desc(dev, vtsnd_feature_desc);

	error = vtsnd_setup_features(sc);
	if (error != 0) {
		device_printf(dev, "cannot setup features\n");
		goto fail;
	}
	error = bus_dma_tag_create(bus_get_dma_tag(dev), PAGE_SIZE, 0,
	    BUS_SPACE_MAXADDR, BUS_SPACE_MAXADDR, NULL, NULL, 64 * 1024, 1,
	    64 * 1024, 0, NULL, NULL, &sc->dma_tag);
	if (error != 0) {
		device_printf(dev, "cannot create DMA tag\n");
		goto fail;
	}
	error = vtsnd_alloc_virtqueues(sc);
	if (error != 0) {
		device_printf(dev, "cannot allocate virtqueues\n");
		goto fail;
	}
	sc->queues_allocated = true;
	error = virtio_setup_intr(dev, INTR_TYPE_MISC);
	virtqueue_enable_intr(sc->queues[VTSND_TXQ]);
	if (error != 0) {
		device_printf(dev, "cannot setup interrupt\n");
		goto fail;
	}

	virtio_read_device_config(dev, 0, &config, sizeof(config));
	count = vtsnd_gtoh32(sc, config.streams);
	error = vtsnd_query_streams(sc, count);
	if (error != 0) {
		device_printf(dev, "cannot query PCM streams: %d\n", error);
		goto fail;
	}

	pcm_setflags(dev, pcm_getflags(dev) | SD_F_MPSAFE);
	pcm_init(dev, sc);
	sc->pcm_initialized = true;
	for (uint32_t i = 0; i < sc->stream_count; i++) {
		error = pcm_addchan(dev, PCMDIR_PLAY, &vtsnd_channel_class, sc);
		if (error != 0) {
			device_printf(dev, "cannot add playback channel\n");
			goto fail;
		}
	}

	snprintf(status, sizeof(status), "on %s",
	    device_get_nameunit(device_get_parent(dev)));
	error = pcm_register(dev, status);
	if (error != 0) {
		device_printf(dev, "cannot register PCM device\n");
		goto fail;
	}
	error = mixer_init(dev, &vtsnd_mixer_class, sc);
	if (error != 0) {
		device_printf(dev, "cannot initialize mixer\n");
		goto fail;
	}
	return (0);

fail:
	if (sc->pcm_initialized)
		(void)pcm_unregister(dev);
	if (sc->queues_allocated)
		virtio_stop(dev);
	if (sc->dma_tag != NULL)
		bus_dma_tag_destroy(sc->dma_tag);
	free(sc->channels, M_DEVBUF);
	free(sc->streams, M_DEVBUF);
	mtx_destroy(&sc->tx_lock);
	mtx_destroy(&sc->control_lock);
	return (error);
}

static int
vtsnd_detach(device_t dev)
{
	struct vtsnd_softc *sc;
	int error;

	sc = device_get_softc(dev);
	error = pcm_unregister(dev);
	if (error != 0)
		return (error);
	virtio_stop(dev);
	bus_dma_tag_destroy(sc->dma_tag);
	free(sc->channels, M_DEVBUF);
	free(sc->streams, M_DEVBUF);
	mtx_destroy(&sc->tx_lock);
	mtx_destroy(&sc->control_lock);
	return (0);
}

static device_method_t vtsnd_methods[] = {
	DEVMETHOD(device_probe,		vtsnd_probe),
	DEVMETHOD(device_attach,	vtsnd_attach),
	DEVMETHOD(device_detach,	vtsnd_detach),
	DEVMETHOD_END
};

static driver_t vtsnd_driver = {
	"pcm",
	vtsnd_methods,
	sizeof(struct vtsnd_softc)
};

VIRTIO_DRIVER_MODULE(virtio_snd, vtsnd_driver, NULL, NULL);
MODULE_VERSION(virtio_snd, 1);
MODULE_DEPEND(virtio_snd, virtio, 1, 1, 1);
MODULE_DEPEND(virtio_snd, sound, SOUND_MINVER, SOUND_PREFVER, SOUND_MAXVER);
