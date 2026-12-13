/*
 * MPEG Media Transport Protocol (MMTP) parser, as defined in ISO/IEC 23008-1.
 * Copyright (c) 2025 SuperFashi G.K.
 * Copyright (c) 2026 Rainbaby
 *
 * This file is part of FFmpeg.
 *
 * FFmpeg is free software; you can redistribute it and/or
 * modify it under the terms of the GNU Lesser General Public
 * License as published by the Free Software Foundation; either
 * version 2.1 of the License, or (at your option) any later version.
 *
 * FFmpeg is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
 * Lesser General Public License for more details.
 *
 * You should have received a copy of the GNU Lesser General Public
 * License along with FFmpeg; if not, write to the Free Software
 * Foundation, Inc., 51 Franklin Street, Fifth Floor, Boston, MA 02110-1301 USA
 */

#include <string.h>

#include "libavcodec/bytestream.h"
#include "libavcodec/hevc/hevc.h"
#include "libavutil/avassert.h"
#include "libavutil/intreadwrite.h"
#include "libavutil/mem.h"
#include "libavformat/avformat.h"
#include "libavformat/internal.h"
#include "libavformat/mmtp.h"
#include "libavformat/packet_internal.h"
#include "reader.h"

/* payload_type, ARIB STD-B60 Table 6-6 */
enum {
    PAYLOAD_TYPE_MPU        = 0x00,
    PAYLOAD_TYPE_SIGNALLING = 0x02,
};

/* extension_type of the multi-type header extension */
enum {
    MULTI_TYPE_HEADER_EXTENSION = 0x0000,
};

/* message_id */
enum {
    PA_MESSAGE_ID        = 0x0000,
    ARIB_MESSAGE_ID_BASE = 0x8000,
};

/* table_id */
enum {
    MMT_PACKAGE_TABLE_ID = 0x20,
};

/* descriptor_tag */
enum {
    MPU_TIMESTAMP_DESCRIPTOR = 0x0001,
};

/* Real flows carry a few fragmented signalling packet_ids, and messages of a
 * few kilobytes: no table in them has a length of more than 16 bits. */
#define MAX_SIGNALLING_ASSEMBLERS   32
#define MAX_SIGNALLING_MESSAGE_SIZE (1 << 20)

/* MPUs whose timestamps a stream caches: they are sent from 2.7 s before the
 * decoding time of an MPU until 1 s after it (ARIB TR-B39 Vol. 7, 5.4.2), and
 * an audio MPU of three AAC frames lasts 64 ms */
#define MAX_TIMESTAMP_DESCRIPTORS   64

/* An AAC frame has at most 8191 bytes, and TTML documents are a few
 * kilobytes. An access unit larger than an uncompressed 8K picture is not
 * one. */
#define MAX_MFU_SIZE                (1 << 20)
#define MAX_AU_SIZE                 (64 << 20)

/* fragmentation_indicator, ARIB STD-B60 Table 6-3 */
enum FragmentationIndicator {
    NOT_FRAGMENTED  = 0,
    FIRST_FRAGMENT  = 1,
    MIDDLE_FRAGMENT = 2,
    LAST_FRAGMENT   = 3,
};

/* fragment_type, ARIB STD-B60 Table 6-2: MPU metadata (0) and movie fragment
 * metadata (1) are not read */
enum {
    MPU_FRAGMENT_MFU = 2,
};

/**
 * Reassembly of the fragmented data units of one packet_id, and the check of
 * its packet sequence numbers.
 */
typedef struct FragmentAssembler {
    uint16_t                  packet_id; ///< the packet_id it serves
    struct FragmentAssembler *next;      ///< next assembler of the flow

    uint8_t *data;               ///< the unit being reassembled
    size_t   size, cap;          ///< bytes used and allocated
    int64_t  pos;                ///< position of its first fragment
    int      max_size;           ///< a larger unit is dropped

    uint32_t last_seq;           ///< packet_sequence_number of the last packet

    enum {
        FRAG_INIT = 0,           ///< nothing read since the start or a reset
        FRAG_NOT_STARTED,        ///< between units
        FRAG_IN_FRAGMENT,        ///< a first fragment was read
        FRAG_SKIP,               ///< the rest of this unit is dropped
    } state;                     ///< where the reassembly stands
} FragmentAssembler;

void ff_mmtp_set_flavor(MMTPContext *ctx, enum MMTPFlavor flavor)
{
    static const char *const names[] = {
        [MMTP_FLAVOR_UNKNOWN] = "ISO/IEC 23008-1",
        [MMTP_FLAVOR_ARIB]    = "ARIB STD-B60",
    };

    if (ctx->flavor != MMTP_FLAVOR_UNKNOWN || flavor == MMTP_FLAVOR_UNKNOWN)
        return;
    ctx->flavor = flavor;
    av_log(ctx->s, AV_LOG_VERBOSE, "flow %d: %s signalling\n",
           ctx->flow_id, names[flavor]);
}

int ff_mmtp_skip_descriptor(MMTPContext *ctx, GetByteContext *gbc)
{
    /* bytes of descriptor_length for tags 0x0000 to 0x000C, ISO/IEC
     * 23008-1:2023 10.5 and Table 103; 0x0005 has an XML syntax only */
    static const uint8_t length_size[] = { 2, 1, 2, 4, 2, 0, 2, 2, 1, 1, 2, 2, 4 };
    unsigned tag, size, length;

    if (bytestream2_get_bytes_left(gbc) < 2)
        return AVERROR_INVALIDDATA;
    tag = bytestream2_get_be16u(gbc);

    if (tag < FF_ARRAY_ELEMS(length_size))
        size = length_size[tag];
    else if (tag <= 0x3FFF)
        size = 1;
    else if (tag <= 0x6FFF)
        size = 2;
    else if (tag <= 0x7FFF)
        size = 4;
    else if (ctx->flavor == MMTP_FLAVOR_ARIB)        // private tags:
        size = tag <= 0xEFFF ? 1 : 2;                // ARIB STD-B60 Table 4-10
    else
        size = 0;
    if (!size) {
        av_log(ctx->s, AV_LOG_TRACE, "descriptor 0x%04x has no known length, "
               "skipping the rest of the loop\n", tag);
        bytestream2_skipu(gbc, bytestream2_get_bytes_left(gbc));
        return 0;
    }
    if (bytestream2_get_bytes_left(gbc) < size)
        return AVERROR_INVALIDDATA;
    length = size == 1 ? bytestream2_get_byteu(gbc) :
             size == 2 ? bytestream2_get_be16u(gbc) : bytestream2_get_be32u(gbc);
    av_log(ctx->s, AV_LOG_TRACE, "skipping descriptor 0x%04x\n", tag);

    if (bytestream2_get_bytes_left(gbc) < length)
        return AVERROR_INVALIDDATA;
    bytestream2_skipu(gbc, length);
    return 0;
}

/** Find the stream of a packet_id, NULL if the flow has none for it. */
static MMTPStream *find_stream(MMTPContext *ctx, uint16_t packet_id)
{
    for (MMTPStream *ms = ctx->streams; ms; ms = ms->next)
        if (ms->packet_id == packet_id)
            return ms;
    return NULL;
}

AVProgram *ff_mmtp_find_program(MMTPContext *ctx, int service_id)
{
    for (int i = 0; i < ctx->nb_packages; i++)
        if (ctx->packages[i].service_id == service_id)
            return ctx->packages[i].program;
    return NULL;
}

static int program_exists(AVFormatContext *s, int id)
{
    for (unsigned i = 0; i < s->nb_programs; i++)
        if (s->programs[i]->id == id)
            return 1;
    return 0;
}

/**
 * Get the program of a package of the flow, creating it if needed. For its
 * id see ff_mmtp_parse_open().
 */
static AVProgram *get_program(MMTPContext *ctx, int service_id)
{
    AVFormatContext *s       = ctx->s;
    AVProgram       *program = ff_mmtp_find_program(ctx, service_id);
    int              id      = service_id;

    if (program)
        return program;
    av_assert0(ctx->nb_packages < MMTP_MAX_PACKAGES);
    if (id < 0 || program_exists(s, id))
        for (id = 0x10000 + ctx->flow_id; program_exists(s, id); id++)
            ;
    program = av_new_program(s, id);
    if (!program)
        return NULL;
    if (service_id >= 0)
        program->program_num = service_id;
    ctx->packages[ctx->nb_packages].service_id = service_id;
    ctx->packages[ctx->nb_packages].program    = program;
    ctx->nb_packages++;
    return program;
}

/**
 * Find a stream by packet_id, creating it if needed, and put it into the
 * program of the package whose MPT names it.
 *
 * @param service_id that of the package, -1 if it has none
 * @return the stream, or NULL: on allocation failure, or in a scan when
 *         there is none of that media type
 */
static MMTPStream *get_stream(MMTPContext *ctx, uint16_t packet_id,
                              int service_id, enum AVMediaType type)
{
    MMTPStream *ms = find_stream(ctx, packet_id);
    AVProgram  *program;
    AVStream   *st;

    /* a scan is not to change what a stream is either: an MPT that names it
     * as an asset of another kind, as a damaged one can, is not followed */
    if (ctx->parse_flags & MMTP_PARSE_SCAN)
        return ms && ms->st->codecpar->codec_type == type ? ms : NULL;

    program = get_program(ctx, service_id);
    if (!program)
        return NULL;
    if (ms)
        return av_program_add_stream_index2(ctx->s, program->id,
                                            ms->st->index) < 0 ? NULL : ms;
    ms = av_mallocz(sizeof(*ms));
    if (!ms)
        return NULL;
    st = avformat_new_stream(ctx->s, NULL);
    if (!st) {
        av_free(ms);
        return NULL;
    }
    if (av_program_add_stream_index2(ctx->s, program->id, st->index) < 0) {
        ff_remove_stream(ctx->s, st);
        av_free(ms);
        return NULL;
    }
    st->id = packet_id;
    /* until an MPU extended timestamp descriptor gives the timescale */
    avpriv_set_pts_info(st, 64, 1, 90000);

    ms->st        = st;
    ms->packet_id = packet_id;
    ms->pos       = -1;
    ms->untimed_pos = -1;
    ms->ttml_tmd  = -1;
    ms->ttml_reference = AV_NOPTS_VALUE;
    ms->next      = ctx->streams;
    ctx->streams  = ms;
    return ms;
}

/** The MPU sequence number that entry i of a timestamp cache starts with. */
static uint32_t entry_seq(const uint8_t *base, size_t elem_size, int i)
{
    return *(const uint32_t *)(base + i * elem_size);
}

/**
 * Move entry i of a timestamp cache to its end: the entries are kept in the
 * order they were last announced in.
 */
static void *announced_last(uint8_t *base, int nb, size_t elem_size, int i)
{
    uint8_t *elem = base + i * elem_size, *last = base + (nb - 1) * elem_size;
    uint8_t  tmp[FFMAX(sizeof(MMTPTimestamp), sizeof(MMTPExtTimestamp))];

    av_assert0(elem_size <= sizeof(tmp));
    if (elem != last) {
        memcpy(tmp, elem, elem_size);
        memmove(elem, elem + elem_size, last - elem);
        memcpy(last, tmp, elem_size);
    }
    return last;
}

void *ff_mmtp_timestamp_slot(void *array, int *nb, size_t elem_size,
                             uint32_t mpu_seq, uint32_t current)
{
    uint8_t *base;

    memcpy(&base, array, sizeof(base));
    for (int i = 0; i < *nb; i++)
        if (entry_seq(base, elem_size, i) == mpu_seq)
            return announced_last(base, *nb, elem_size, i);
    if (*nb < MAX_TIMESTAMP_DESCRIPTORS) {
        /* not av_dynarray2_add(): it frees the array on failure, and the
         * elements may own memory; a new element is zeroed */
        uint8_t *tmp = av_realloc_array(base, *nb + 1, elem_size);
        if (!tmp)
            return NULL;
        memcpy(array, &tmp, sizeof(tmp));
        memset(tmp + *nb * elem_size, 0, elem_size);
        return tmp + (*nb)++ * elem_size;
    }
    /* the one announced longest ago: sequence numbers may start again, so
     * their distance says nothing */
    return announced_last(base, *nb, elem_size,
                          entry_seq(base, elem_size, 0) == current);
}

/**
 * Parse an MPU timestamp descriptor, ARIB STD-B60 Table 7-31: the presentation
 * time of the first AU, in presentation order, of each MPU it lists.
 */
static int parse_mpu_timestamp_descriptor(MMTPContext *ctx, MMTPStream *ms,
                                          GetByteContext *gbc)
{
    GetByteContext d;
    unsigned       length;

    bytestream2_skipu(gbc, 2);
    length = bytestream2_get_byteu(gbc);
    if (bytestream2_get_bytes_left(gbc) < length)
        return AVERROR_INVALIDDATA;
    bytestream2_init(&d, gbc->buffer, length);
    bytestream2_skipu(gbc, length);

    while (bytestream2_get_bytes_left(&d) >= 12) {
        uint32_t       mpu_seq = bytestream2_get_be32u(&d);
        uint64_t       ntp     = bytestream2_get_be64u(&d);
        int64_t        time    = ff_mmtp_ntp_time(ntp);
        MMTPTimestamp *slot;

        if (!ntp)   // not known (RFC 4330, 3)
            continue;
        ctx->ref_time = time;
        /* also for an MPU with a lower number than the one being read: the
         * numbers may start again at 0 (ARIB TR-B39 Vol. 4, 34.1.3.2) */
        slot = ff_mmtp_timestamp_slot(&ms->timestamps, &ms->nb_timestamps,
                                      sizeof(*slot), mpu_seq, ms->mpu_seq);
        if (!slot)
            return AVERROR(ENOMEM);
        slot->seq_num           = mpu_seq;
        slot->presentation_time = time;
    }
    return 0;
}

/**
 * Presentation time of an MPU from its MPU timestamp descriptor, in the
 * stream time base, or AV_NOPTS_VALUE if it has not been signalled.
 */
static int64_t mpu_presentation_time(const MMTPStream *ms, uint32_t mpu_seq)
{
    const AVRational tb = ms->st->time_base;

    for (int i = 0; i < ms->nb_timestamps; i++)
        if (ms->timestamps[i].seq_num == mpu_seq)
            return av_rescale(ms->timestamps[i].presentation_time,
                              tb.den, 1000000LL * tb.num);
    return AV_NOPTS_VALUE;
}

int64_t ff_mmtp_delivery_time(const MMTPContext *ctx, const MMTPStream *ms)
{
    const AVRational tb = ms->st->time_base;
    int64_t          ref, time;

    if (ctx->ref_time == AV_NOPTS_VALUE)
        return AV_NOPTS_VALUE;
    /* in units of 1 / 65536 s since 1900, like the timestamp, which is the
     * low 32 bits of the time nearest to the reference */
    ref  = av_rescale(ctx->ref_time + (int64_t)NTP_OFFSET_US, 1 << 16, 1000000);
    time = ref + (int32_t)(ctx->timestamp - (uint32_t)ref);
    time = av_rescale(time, 1000000, 1 << 16) - (int64_t)NTP_OFFSET_US;
    return av_rescale(time, tb.den, 1000000LL * tb.num);
}

/**
 * Find the MPU extended timestamp descriptor entry of an MPU.
 *
 * @return the entry, or NULL if none has been read
 */
static const MMTPExtTimestamp *find_ext_timestamp(const MMTPStream *ms,
                                                  uint32_t mpu_seq)
{
    for (int i = 0; i < ms->nb_ext_timestamps; i++)
        if (ms->ext_timestamps[i].seq_num == mpu_seq)
            return &ms->ext_timestamps[i];
    return NULL;
}

/**
 * Whether the timestamps of the current MPU are known. The presentation time
 * is that of the first AU in presentation order, which video, as it may
 * reorder, can only place with the MPU extended timestamp descriptor.
 */
static int mpu_timed(const MMTPStream *ms)
{
    if (mpu_presentation_time(ms, ms->mpu_seq) == AV_NOPTS_VALUE)
        return 0;
    return ms->st->codecpar->codec_type != AVMEDIA_TYPE_VIDEO ||
           find_ext_timestamp(ms, ms->mpu_seq);
}

/**
 * Get the timestamps of an access unit of an MPU from the MPU timestamp
 * descriptor (the first AU in presentation order) and the MPU extended
 * timestamp descriptor (ARIB STD-B60 Table 7-82).
 *
 * @param au       its index in decoding order, or MMTP_AU_MPU_TIME
 * @param[out] pts AV_NOPTS_VALUE if it is not known
 * @param[out] dts AV_NOPTS_VALUE if it is not known
 */
static void au_timestamps(MMTPStream *ms, uint32_t mpu_seq, int au,
                          int64_t *pts, int64_t *dts)
{
    const MMTPExtTimestamp *ext;
    int64_t                 time, t;

    *pts = *dts = AV_NOPTS_VALUE;
    time = mpu_presentation_time(ms, mpu_seq);
    if (time == AV_NOPTS_VALUE)
        return;
    if (au == MMTP_AU_MPU_TIME) {
        *pts = *dts = time;
        return;
    }
    ext = find_ext_timestamp(ms, mpu_seq);
    if (!ext) {
        if (!au && ms->st->codecpar->codec_type != AVMEDIA_TYPE_VIDEO)
            *pts = time;
        return;
    }
    if (au >= ext->num_of_au || (au > 0 && !ext->au_timing))
        return;

    t = time - ext->decoding_time_offset;
    for (int j = 0; j < au; j++)
        t += ext->au[j].pts_offset;
    *dts = t;
    *pts = t + ext->au[au].dts_pts_offset;
}

/**
 * Time the held AUs and queue them. Those of an MPU before the current one
 * had no timestamps when it ended: audio is counted back from the first AU of
 * the current MPU, video may have had its timestamps repeated by an MPT
 * since. One that still has none is queued without, or dropped as in
 * queue_au().
 *
 * @param all if zero, AUs that may still be timed stay held
 */
static int release_held(MMTPContext *ctx, MMTPStream *ms, int all)
{
    const MMTPExtTimestamp *ext   = find_ext_timestamp(ms, ms->mpu_seq);
    AVPacket               *pkt   = ctx->pkt;
    int64_t                 start = AV_NOPTS_VALUE;
    int                     video = ms->st->codecpar->codec_type == AVMEDIA_TYPE_VIDEO;
    int                     wait  = !all && !mpu_timed(ms);
    int                     ret;

    if (ms->held_base && !video && ext && ext->au_timing && ext->num_of_au &&
        ext->au[0].pts_offset) {
        start = mpu_presentation_time(ms, ms->mpu_seq);
        if (start != AV_NOPTS_VALUE)
            start -= ext->decoding_time_offset;
    }

    while (ms->held.head && !(wait && (!video || !ms->held_base))) {
        int au, timed;

        ff_packet_list_get(&ms->held, pkt);
        au = pkt->pts;
        ms->nb_held--;
        if (ms->held_base) {
            uint32_t mpu_seq = pkt->dts;

            pkt->pts = pkt->dts = AV_NOPTS_VALUE;
            if (video && au >= 0)
                au_timestamps(ms, mpu_seq, au, &pkt->pts, &pkt->dts);
            else if (start != AV_NOPTS_VALUE)
                pkt->pts = pkt->dts = start - ms->held_base *
                                              ext->au[0].pts_offset;
            ms->held_base--;
        } else {
            pkt->pts = pkt->dts = AV_NOPTS_VALUE;
            if (au >= 0)
                au_timestamps(ms, ms->mpu_seq, au, &pkt->pts, &pkt->dts);
        }
        timed = pkt->dts != AV_NOPTS_VALUE || pkt->pts != AV_NOPTS_VALUE;
        if (!timed && ms->was_timed) {
            /* one that lost its index is not reported: reading the input
             * before it would not time it */
            if (au >= 0)
                ms->untimed_pos = pkt->pos;
            av_packet_unref(pkt);
            continue;
        }
        ms->was_timed |= timed;
        if ((ret = ff_packet_list_put(ctx->queue, pkt, NULL, 0)) < 0) {
            av_packet_unref(pkt);
            return ret;
        }
    }
    return 0;
}

/** Parse one descriptor of the descriptor loop of an asset in the MPT. */
static int parse_asset_descriptor(MMTPContext *ctx, MMTPStream *ms,
                                  GetByteContext *gbc)
{
    unsigned tag;

    if (bytestream2_get_bytes_left(gbc) < 3)
        return AVERROR_INVALIDDATA;
    tag = bytestream2_peek_be16u(gbc);
    if (tag == MPU_TIMESTAMP_DESCRIPTOR)
        return parse_mpu_timestamp_descriptor(ctx, ms, gbc);
    if (tag >= 0x8000 && ctx->flavor == MMTP_FLAVOR_ARIB)
        return ff_mmtp_arib_parse_asset_descriptor(ctx, ms, gbc);
    return ff_mmtp_skip_descriptor(ctx, gbc);
}

/**
 * Parse an MMT_general_location_info().
 *
 * @return the packet_id of a location in this flow (type 0), -1 for a location
 *         elsewhere, or AVERROR_INVALIDDATA
 */
static int parse_location(GetByteContext *gbc)
{
    /* bytes before the packet_id (types 0 to 2) or in total (3 and 4) */
    static const uint8_t skip[] = { 0, 4 + 4 + 2, 16 + 16 + 2, 2 + 2 + 2,
                                    16 + 16 + 2 + 2 };
    unsigned type;

    if (bytestream2_get_bytes_left(gbc) < 1)
        return AVERROR_INVALIDDATA;
    type = bytestream2_get_byteu(gbc);
    if (type == 5 || type == 6) {                     // a URL, or private data
        int      size = type == 5 ? 1 : 2;
        unsigned length;

        if (bytestream2_get_bytes_left(gbc) < size)
            return AVERROR_INVALIDDATA;
        length = size == 1 ? bytestream2_get_byteu(gbc) : bytestream2_get_be16u(gbc);
        if (bytestream2_get_bytes_left(gbc) < length)
            return AVERROR_INVALIDDATA;
        bytestream2_skipu(gbc, length);
        return -1;
    }
    if (type >= FF_ARRAY_ELEMS(skip))
        return AVERROR_INVALIDDATA;
    if (bytestream2_get_bytes_left(gbc) < skip[type] + (type <= 2 ? 2 : 0))
        return AVERROR_INVALIDDATA;
    bytestream2_skipu(gbc, skip[type]);
    if (type == 0)
        return bytestream2_get_be16u(gbc);
    if (type <= 2)
        bytestream2_skipu(gbc, 2);
    return -1;
}

/** Skip n bytes if they are all there, and return whether they were. */
static int skip_exact(GetByteContext *gbc, unsigned n)
{
    if (bytestream2_get_bytes_left(gbc) < n)
        return 0;
    bytestream2_skipu(gbc, n);
    return 1;
}

/**
 * Walk an MPT body with ARIB STD-B60's 8-bit asset_id_length (ISO/IEC 23008-1
 * has 32 bits) and report whether it ends exactly at its length.
 * parse_mmt_package_table() relies on this walk for every length in it.
 */
static int mpt_has_arib_layout(GetByteContext gbc)
{
    if (!skip_exact(&gbc, 1) || bytestream2_get_bytes_left(&gbc) < 1 ||
        !skip_exact(&gbc, bytestream2_get_byteu(&gbc)) ||          // MMT_package_id
        bytestream2_get_bytes_left(&gbc) < 2 ||
        !skip_exact(&gbc, bytestream2_get_be16u(&gbc)) ||          // MPT_descriptors
        bytestream2_get_bytes_left(&gbc) < 1)
        return 0;
    for (unsigned n = bytestream2_get_byteu(&gbc); n > 0; n--) {
        if (!skip_exact(&gbc, 5) || bytestream2_get_bytes_left(&gbc) < 1 ||
            !skip_exact(&gbc, bytestream2_get_byteu(&gbc)) ||      // asset_id
            !skip_exact(&gbc, 4) || bytestream2_get_bytes_left(&gbc) < 1)
            return 0;
        /* asset_clock_relation_flag: an id, then a flag and a timescale */
        if (bytestream2_get_byteu(&gbc) & 1) {
            if (bytestream2_get_bytes_left(&gbc) < 2)
                return 0;
            bytestream2_skipu(&gbc, 1);
            if (bytestream2_get_byteu(&gbc) & 1 && !skip_exact(&gbc, 4))
                return 0;
        }
        if (bytestream2_get_bytes_left(&gbc) < 1)
            return 0;
        for (unsigned locations = bytestream2_get_byteu(&gbc);
             locations > 0; locations--)
            if (parse_location(&gbc) == AVERROR_INVALIDDATA)
                return 0;
        if (bytestream2_get_bytes_left(&gbc) < 2 ||
            !skip_exact(&gbc, bytestream2_get_be16u(&gbc)))        // asset descriptors
            return 0;
    }
    return bytestream2_get_bytes_left(&gbc) == 0;
}

void ff_mmtp_set_codec(MMTPStream *ms, enum AVMediaType type, enum AVCodecID id)
{
    AVCodecParameters *par = ms->st->codecpar;

    par->codec_type = type;
    par->codec_id   = id;
    /* packets are whole access units; the codec parser only reads headers */
    ffstream(ms->st)->need_parsing = id == AV_CODEC_ID_HEVC ||
                                     id == AV_CODEC_ID_AAC_LATM ?
                                     AVSTREAM_PARSE_HEADERS : AVSTREAM_PARSE_NONE;
    ms->supported = id == AV_CODEC_ID_HEVC || id == AV_CODEC_ID_AAC_LATM ||
                    id == AV_CODEC_ID_TTML;
}

/**
 * Take the streams that the MPT of a package no longer lists out of its
 * program, as a new PMT does in MPEG-TS.
 */
static void drop_unlisted(MMTPContext *ctx, int service_id,
                          const int *listed, int nb_listed)
{
    AVProgram *program = ff_mmtp_find_program(ctx, service_id);
    unsigned   n       = 0;

    if (!program)
        return;
    for (unsigned i = 0; i < program->nb_stream_indexes; i++) {
        int j = 0;

        while (j < nb_listed && listed[j] != program->stream_index[i])
            j++;
        if (j < nb_listed)
            program->stream_index[n++] = program->stream_index[i];
    }
    program->nb_stream_indexes = n;
}

/**
 * Parse an MMT package table, ARIB STD-B60 Table 7-6: a stream for each asset
 * of a known type carried in this flow, in the program of its package. A flow
 * can carry several packages, each with its MPT (STD-B60 7.3.3.2).
 */
static int parse_mmt_package_table(MMTPContext *ctx, GetByteContext *gbc)
{
    GetByteContext t;
    unsigned       length;
    int            arib_layout, service_id;
    int            listed[UINT8_MAX], nb_listed = 0;

    if (bytestream2_get_bytes_left(gbc) < 4)
        return AVERROR_INVALIDDATA;
    bytestream2_skipu(gbc, 2);
    length = bytestream2_get_be16u(gbc);
    if (bytestream2_get_bytes_left(gbc) < length)
        return AVERROR_INVALIDDATA;
    bytestream2_init(&t, gbc->buffer, length);
    bytestream2_skipu(gbc, length);

    arib_layout = mpt_has_arib_layout(t);
    if (arib_layout)
        ff_mmtp_set_flavor(ctx, MMTP_FLAVOR_ARIB);
    if (ctx->flavor != MMTP_FLAVOR_ARIB || !arib_layout) {
        /* MPTs with the 32-bit asset_id_length of ISO/IEC 23008-1 are not
         * read yet */
        av_log(ctx->s, AV_LOG_VERBOSE, "skipping an MPT without the ARIB layout\n");
        return 0;
    }

    bytestream2_skipu(&t, 1);                         // reserved, MPT_mode
    /* the low 16 bits of the MMT_package_id are the service_id */
    length     = bytestream2_get_byteu(&t);
    service_id = length >= 2 ? AV_RB16(t.buffer + length - 2) : -1;
    if (ctx->nb_packages == MMTP_MAX_PACKAGES &&
        !(ctx->parse_flags & MMTP_PARSE_SCAN) &&
        !ff_mmtp_find_program(ctx, service_id)) {
        if (!ctx->warned_packages)
            av_log(ctx->s, AV_LOG_WARNING,
                   "more than %d packages in a flow, ignoring new ones\n",
                   MMTP_MAX_PACKAGES);
        ctx->warned_packages = 1;
        return 0;
    }
    bytestream2_skipu(&t, length);
    bytestream2_skipu(&t, bytestream2_get_be16u(&t)); // MPT_descriptors

    for (unsigned n = bytestream2_get_byteu(&t); n > 0; n--) {
        GetByteContext d;
        MMTPStream    *ms = NULL;
        uint32_t       asset_type;
        int            packet_id = -1;

        bytestream2_skipu(&t, 5);                     // identifier_type, asset_id_scheme
        bytestream2_skipu(&t, bytestream2_get_byteu(&t));
        asset_type = bytestream2_get_le32u(&t);
        /* the clock fields of ISO/IEC 23008-1 Table 29, present by the
         * semantics of asset_clock_relation_flag in ARIB STD-B60 too */
        if (bytestream2_get_byteu(&t) & 1) {
            bytestream2_skipu(&t, 1);                 // asset_clock_relation_id
            if (bytestream2_get_byteu(&t) & 1)        // asset_timescale_flag
                bytestream2_skipu(&t, 4);
        }

        /* keep the first location in this flow; others may follow it */
        for (unsigned locations = bytestream2_get_byteu(&t);
             locations > 0; locations--) {
            int ret = parse_location(&t);
            if (ret >= 0 && packet_id < 0)
                packet_id = ret;
        }

        length = bytestream2_get_be16u(&t);
        bytestream2_init(&d, t.buffer, length);
        bytestream2_skipu(&t, length);

        if (packet_id < 0)
            continue;

        switch (asset_type) {
        /* not 'hvc1': its parameter sets are in the MPU metadata, not read */
        case MKTAG('h', 'e', 'v', '1'):
            ms = get_stream(ctx, packet_id, service_id, AVMEDIA_TYPE_VIDEO);
            if (ms && ms->st->codecpar->codec_id != AV_CODEC_ID_HEVC)
                ff_mmtp_set_codec(ms, AVMEDIA_TYPE_VIDEO, AV_CODEC_ID_HEVC);
            break;
        case MKTAG('m', 'p', '4', 'a'):
            ms = get_stream(ctx, packet_id, service_id, AVMEDIA_TYPE_AUDIO);
            /* ARIB STD-B60 sends an AudioMuxElement; the MH-audio component
             * descriptor can still name another coding */
            if (ms && ms->st->codecpar->codec_id == AV_CODEC_ID_NONE)
                ff_mmtp_set_codec(ms, AVMEDIA_TYPE_AUDIO, AV_CODEC_ID_AAC_LATM);
            break;
        case MKTAG('s', 't', 'p', 'p'):
            ms = get_stream(ctx, packet_id, service_id, AVMEDIA_TYPE_SUBTITLE);
            if (ms)
                ms->st->codecpar->codec_type = AVMEDIA_TYPE_SUBTITLE;
            break;
        default:
            continue;
        }
        if (!ms) {
            if (ctx->parse_flags & MMTP_PARSE_SCAN)
                continue;
            return AVERROR(ENOMEM);
        }
        listed[nb_listed++] = ms->st->index;
        ms->st->codecpar->codec_tag = asset_type;

        while (bytestream2_get_bytes_left(&d) > 0) {
            int ret = parse_asset_descriptor(ctx, ms, &d);
            if (ret < 0)
                return ret;
        }
        if (ms->held.head) {
            int ret = release_held(ctx, ms, 0);
            if (ret < 0)
                return ret;
        }
    }
    if (!(ctx->parse_flags & MMTP_PARSE_SCAN))
        drop_unlisted(ctx, service_id, listed, nb_listed);
    return 0;
}

/** Parse one table of a PA message. Only the MPT is read. */
static int parse_table(MMTPContext *ctx, GetByteContext *gbc)
{
    unsigned table_id, length;

    if (bytestream2_get_bytes_left(gbc) < 4)
        return AVERROR_INVALIDDATA;
    table_id = bytestream2_peek_byteu(gbc);
    if (table_id == MMT_PACKAGE_TABLE_ID)
        return parse_mmt_package_table(ctx, gbc);

    /* table_id, version, length: the header every PA table starts with;
     * nothing else carried in PA messages is needed for demuxing */
    bytestream2_skipu(gbc, 2);
    length = bytestream2_get_be16u(gbc);
    if (bytestream2_get_bytes_left(gbc) < length)
        return AVERROR_INVALIDDATA;
    bytestream2_skipu(gbc, length);
    return 0;
}

/**
 * Parse a PA message, ARIB STD-B60 Table 7-1: the list of its tables, then the
 * tables themselves.
 */
static int parse_pa_message(MMTPContext *ctx, GetByteContext *gbc)
{
    GetByteContext m;
    uint32_t       length;
    unsigned       nb_tables;

    if (bytestream2_get_bytes_left(gbc) < 7)
        return AVERROR_INVALIDDATA;
    bytestream2_skipu(gbc, 3);                        // message_id, version
    length = bytestream2_get_be32u(gbc);
    if (bytestream2_get_bytes_left(gbc) < length)
        return AVERROR_INVALIDDATA;
    bytestream2_init(&m, gbc->buffer, length);
    bytestream2_skipu(gbc, length);

    if (bytestream2_get_bytes_left(&m) < 1)
        return AVERROR_INVALIDDATA;
    nb_tables = bytestream2_get_byteu(&m);
    if (bytestream2_get_bytes_left(&m) < nb_tables * 4)
        return AVERROR_INVALIDDATA;
    bytestream2_skipu(&m, nb_tables * 4);             // table_id, version, length

    while (bytestream2_get_bytes_left(&m) > 0) {
        int ret = parse_table(ctx, &m);
        if (ret < 0)
            return ret;
    }
    return 0;
}

/** Parse one whole signalling message, dispatched by its message_id. */
static int parse_signalling_message(MMTPContext *ctx, GetByteContext *gbc,
                                    int64_t pos)
{
    unsigned message_id;

    if (bytestream2_get_bytes_left(gbc) < 2)
        return AVERROR_INVALIDDATA;
    message_id = bytestream2_peek_be16u(gbc);
    if (message_id == PA_MESSAGE_ID)
        return parse_pa_message(ctx, gbc);
    if (message_id >= ARIB_MESSAGE_ID_BASE)
        return ff_mmtp_arib_parse_message(ctx, gbc);
    return 0;
}

/**
 * Append a fragment to the unit being reassembled. A unit that would grow past
 * max_size is dropped, and the rest of its fragments are skipped.
 */
static int append_data(FragmentAssembler *frag, const uint8_t *data, size_t size)
{
    if (frag->size + size > frag->max_size) {
        frag->size  = 0;
        frag->state = FRAG_SKIP;
        return AVERROR_INVALIDDATA;
    }
    if (frag->cap < frag->size + size) {
        size_t   cap = FFMAX(frag->size + size, frag->cap ? frag->cap * 2 : 1024);
        uint8_t *buf;

        cap = FFMIN(cap, frag->max_size);
        buf = av_realloc(frag->data, cap);
        if (!buf)
            return AVERROR(ENOMEM);
        frag->data = buf;
        frag->cap  = cap;
    }
    memcpy(frag->data + frag->size, data, size);
    frag->size += size;
    return 0;
}

/**
 * Follow the packet sequence numbers of a packet_id.
 *
 * @return 1 if a packet was lost, and the unit being reassembled is dropped
 *         then; 0 if not, or for the first packet
 */
static int check_sequence(MMTPContext *ctx, FragmentAssembler *frag,
                          uint32_t seq_num)
{
    int lost = 0;

    if (frag->state == FRAG_INIT) {
        frag->state = FRAG_SKIP;
    } else if (seq_num != frag->last_seq + 1) {
        lost = 1;
        av_log(ctx->s, AV_LOG_WARNING,
               "packet_id 0x%04x: packet sequence number jump %u -> %u%s\n",
               frag->packet_id, frag->last_seq, seq_num,
               frag->size ? ", dropping a partial unit" : "");
        frag->size  = 0;
        frag->state = FRAG_SKIP;
    }
    frag->last_seq = seq_num;
    return lost;
}

/** Parser of a whole data unit, for assemble(). */
typedef int (*UnitParser)(MMTPContext *ctx, GetByteContext *gbc, int64_t pos);

/**
 * Hand a whole data unit to parse: at once when it is not fragmented, else
 * when its last fragment has arrived.
 *
 * @param frag may be NULL, and fragmented units are skipped then
 */
static int assemble(MMTPContext *ctx, FragmentAssembler *frag,
                    enum FragmentationIndicator indicator,
                    const uint8_t *data, int size, UnitParser parse)
{
    GetByteContext gbc;
    int            ret;

    switch (indicator) {
    case NOT_FRAGMENTED:
        if (frag) {
            frag->size  = 0;
            frag->state = FRAG_NOT_STARTED;
        }
        bytestream2_init(&gbc, data, size);
        return parse(ctx, &gbc, ctx->pos);
    case FIRST_FRAGMENT:
        if (!frag)
            return 0;
        frag->size  = 0;
        frag->pos   = ctx->pos;
        frag->state = FRAG_IN_FRAGMENT;
        return append_data(frag, data, size);
    case MIDDLE_FRAGMENT:
    case LAST_FRAGMENT:
        if (!frag || frag->state != FRAG_IN_FRAGMENT)
            return 0;
        if ((ret = append_data(frag, data, size)) < 0 || indicator == MIDDLE_FRAGMENT)
            return ret;
        bytestream2_init(&gbc, frag->data, frag->size);
        ret = parse(ctx, &gbc, frag->pos);
        frag->size  = 0;
        frag->state = FRAG_NOT_STARTED;
        return ret;
    }
    return AVERROR_INVALIDDATA;
}

/** Find the assembler of a packet_id, NULL if it has none. */
static FragmentAssembler *find_assembler(MMTPContext *ctx, uint16_t packet_id)
{
    for (FragmentAssembler *frag = ctx->assembler; frag; frag = frag->next)
        if (frag->packet_id == packet_id)
            return frag;
    return NULL;
}

/** Add an assembler for a packet_id that drops units above max_size. */
static FragmentAssembler *new_assembler(MMTPContext *ctx, uint16_t packet_id,
                                        int max_size)
{
    FragmentAssembler *frag = av_mallocz(sizeof(*frag));

    if (!frag)
        return NULL;
    frag->packet_id = packet_id;
    frag->max_size  = max_size;
    frag->next      = ctx->assembler;
    ctx->assembler  = frag;
    return frag;
}

/**
 * Get the assembler of the signalling packet being parsed, creating it for
 * the first fragment of a PA message or of a message in the private range,
 * for at most MAX_SIGNALLING_ASSEMBLERS packet_ids.
 *
 * @param[out] frag the assembler, or NULL if the packet_id gets none
 * @return 0, also without an assembler, or AVERROR(ENOMEM)
 */
static int signalling_assembler(MMTPContext *ctx, FragmentAssembler **frag,
                                enum FragmentationIndicator indicator,
                                GetByteContext *gbc)
{
    unsigned message_id;

    if ((*frag = find_assembler(ctx, ctx->current_pid)) ||
        indicator != FIRST_FRAGMENT)
        return 0;
    /* a first fragment too short to name its message may start any */
    if (bytestream2_get_bytes_left(gbc) >= 2) {
        message_id = bytestream2_peek_be16u(gbc);
        if (message_id != PA_MESSAGE_ID && message_id < ARIB_MESSAGE_ID_BASE)
            return 0;
    }
    if (ctx->nb_signalling_assemblers >= MAX_SIGNALLING_ASSEMBLERS) {
        if (!ctx->warned_assemblers) {
            av_log(ctx->s, AV_LOG_WARNING, "too many fragmented signalling "
                   "packet_ids, ignoring 0x%04x\n", ctx->current_pid);
            ctx->warned_assemblers = 1;
        }
        return 0;
    }
    *frag = new_assembler(ctx, ctx->current_pid, MAX_SIGNALLING_MESSAGE_SIZE);
    if (!*frag)
        return AVERROR(ENOMEM);
    ctx->nb_signalling_assemblers++;
    return 0;
}

/**
 * Parse the payload of a signalling packet: one message, which may be
 * fragmented, or an aggregation of whole messages.
 */
static int parse_signalling_messages(MMTPContext *ctx, uint32_t seq_num,
                                     GetByteContext *gbc)
{
    FragmentAssembler          *frag;
    enum FragmentationIndicator indicator;
    int                         length_extension, aggregation, ret;

    if (bytestream2_get_bytes_left(gbc) < 2)
        return AVERROR_INVALIDDATA;
    indicator        = bytestream2_peek_byteu(gbc) >> 6;
    length_extension = bytestream2_peek_byteu(gbc) >> 1 & 1;
    aggregation      = bytestream2_peek_byteu(gbc) & 1;
    bytestream2_skipu(gbc, 2);                        // flags, fragment_counter

    if ((ret = signalling_assembler(ctx, &frag, indicator, gbc)) < 0)
        return ret;
    if (frag)
        check_sequence(ctx, frag, seq_num);

    if (!aggregation)
        return assemble(ctx, frag, indicator, gbc->buffer,
                        bytestream2_get_bytes_left(gbc), parse_signalling_message);
    if (indicator != NOT_FRAGMENTED)
        return AVERROR_INVALIDDATA;

    while (bytestream2_get_bytes_left(gbc) > 0) {
        uint32_t length;

        if (bytestream2_get_bytes_left(gbc) < (length_extension ? 4 : 2))
            return AVERROR_INVALIDDATA;
        length = length_extension ? bytestream2_get_be32u(gbc)
                                  : bytestream2_get_be16u(gbc);
        if (bytestream2_get_bytes_left(gbc) < length)
            return AVERROR_INVALIDDATA;
        ret = assemble(ctx, frag, NOT_FRAGMENTED, gbc->buffer, length,
                       parse_signalling_message);
        if (ret < 0)
            return ret;
        bytestream2_skipu(gbc, length);
    }
    return 0;
}

/** Fill pkt with prefix_size bytes of prefix and size bytes of gbc. */
static int new_packet(AVPacket *pkt, const uint8_t *prefix, int prefix_size,
                      GetByteContext *gbc, int size)
{
    int ret = av_new_packet(pkt, prefix_size + size);

    if (ret < 0)
        return ret;
    if (prefix_size)
        memcpy(pkt->data, prefix, prefix_size);
    bytestream2_get_bufferu(gbc, pkt->data + prefix_size, size);
    return 0;
}

/** Move pkt to list, or unreference it on failure. */
static int put_packet(MMTPStream *ms, PacketList *list, AVPacket *pkt,
                      int64_t pts, int64_t dts)
{
    int ret;

    pkt->stream_index = ms->st->index;
    pkt->pts          = pts;
    pkt->dts          = dts;
    pkt->pos          = ms->pos;
    ret = ff_packet_list_put(list, pkt, NULL, 0);
    if (ret < 0)
        av_packet_unref(pkt);
    return ret;
}

int ff_mmtp_queue_packet(MMTPContext *ctx, MMTPStream *ms,
                         GetByteContext *gbc, int size,
                         int64_t pts, int64_t dts)
{
    int ret = new_packet(ctx->pkt, NULL, 0, gbc, size);

    if (ret < 0)
        return ret;
    return put_packet(ms, ctx->queue, ctx->pkt, pts, dts);
}

/**
 * Queue pkt as an access unit of the current MPU. AUs whose MPU timestamps
 * are not known yet are held, at most MMTP_MAX_AU of them, until an MPT
 * brings them or, for audio, a later MPU has some, see keep_held(). Once the
 * stream has been timed, an AU that cannot be is dropped: libavformat would
 * extrapolate its timestamps or take them from another stream.
 *
 * @param pkt taken over, also on failure
 * @param au  its index in decoding order, MMTP_AU_MPU_TIME, or -1 for no
 *            timestamps
 */
static int queue_au(MMTPContext *ctx, MMTPStream *ms, AVPacket *pkt, int au)
{
    int64_t pts = AV_NOPTS_VALUE, dts = AV_NOPTS_VALUE;
    int     timed = mpu_timed(ms), ret;

    if (au < 0 && ms->was_timed) {
        av_packet_unref(pkt);
        return 0;
    }
    if (ms->held.head || (au >= 0 && !timed)) {
        if ((ret = put_packet(ms, &ms->held, pkt, au, ms->mpu_seq)) < 0)
            return ret;
        /* video of the MPU before waits for the next MPT, see keep_held() */
        if (++ms->nb_held <= MMTP_MAX_AU &&
            (!timed || (ms->held_base &&
                        ms->st->codecpar->codec_type == AVMEDIA_TYPE_VIDEO)))
            return 0;
        return release_held(ctx, ms, 1);
    }
    if (au >= 0)
        au_timestamps(ms, ms->mpu_seq, au, &pts, &dts);
    if (pts == AV_NOPTS_VALUE && dts == AV_NOPTS_VALUE && ms->was_timed) {
        ms->untimed_pos = ms->pos;
        av_packet_unref(pkt);
        return 0;
    }
    ms->was_timed |= pts != AV_NOPTS_VALUE || dts != AV_NOPTS_VALUE;
    return put_packet(ms, ctx->queue, pkt, pts, dts);
}

int ff_mmtp_queue_au(MMTPContext *ctx, MMTPStream *ms,
                     GetByteContext *gbc, int size, int au)
{
    int ret = new_packet(ctx->pkt, NULL, 0, gbc, size);

    if (ret < 0)
        return ret;
    return queue_au(ctx, ms, ctx->pkt, au);
}

/**
 * Append to the access unit being assembled. One that would grow past
 * MAX_AU_SIZE is dropped, and nal_data_unit() skips the rest of it.
 */
static int append_au(MMTPStream *ms, const uint8_t *data, int size)
{
    if (size > MAX_AU_SIZE - ms->au_size) {
        av_freep(&ms->au);
        ms->au_size  = ms->au_cap = 0;
        ms->au_open  = 0;
        ms->nal_open = 0;
        return AVERROR_INVALIDDATA;
    }
    if (ms->au_cap < ms->au_size + size) {
        /* a new buffer starts small, not at the size of the previous AU:
         * that may be a key picture still queued */
        int      cap = FFMIN(FFMAX3(ms->au_size + size, 2 * ms->au_cap, 16384),
                             MAX_AU_SIZE);
        uint8_t *buf = av_realloc(ms->au, cap + AV_INPUT_BUFFER_PADDING_SIZE);
        if (!buf)
            return AVERROR(ENOMEM);
        ms->au     = buf;
        ms->au_cap = cap;
    }
    memcpy(ms->au + ms->au_size, data, size);
    ms->au_size += size;
    return 0;
}

/** Drop a NAL unit whose fragments did not all arrive. */
static void drop_nal(MMTPStream *ms)
{
    if (!ms->nal_open)
        return;
    ms->au_size  = ms->nal_start;
    ms->au_vcl   = ms->nal_prev_vcl;
    ms->nal_open = 0;
}

/**
 * Note that a part of the MPU being read is missing: the unit being
 * reassembled is dropped, and the AU indices that follow may be off.
 */
static void mark_lost(MMTPStream *ms, FragmentAssembler *frag)
{
    frag->size        = 0;
    frag->state       = FRAG_SKIP;
    ms->au_index_lost = 1;
    drop_nal(ms);
    /* the slices that follow may be those of a later picture */
    if (!ms->au_vcl)
        ms->au_untimed = 1;
}

/**
 * Queue the access unit being assembled, if any; its buffer becomes the
 * packet's. Its timestamps are looked up only now: the MPT that carries them
 * may arrive while a large picture is still being received.
 */
static int flush_au(MMTPContext *ctx, MMTPStream *ms)
{
    AVPacket *pkt = ctx->pkt;
    int64_t   pos = ms->pos;
    int       ret;

    if (!ms->au_open)
        return 0;
    ms->au_open = 0;
    drop_nal(ms);
    if (!ms->au_vcl) {                                // e.g. cut off at the end
        ms->au_size = 0;
        return 0;
    }
    /* the packet takes the buffer: give back slack of more than a quarter */
    if (ms->au_cap - ms->au_size > ms->au_size / 4) {
        uint8_t *buf = av_realloc(ms->au, ms->au_size + AV_INPUT_BUFFER_PADDING_SIZE);
        if (buf) {
            ms->au     = buf;
            ms->au_cap = ms->au_size;
        }
    }
    memset(ms->au + ms->au_size, 0, AV_INPUT_BUFFER_PADDING_SIZE);
    if ((ret = av_packet_from_data(pkt, ms->au, ms->au_size)) < 0) {
        ms->au_size = 0;
        return ret;
    }
    ms->au      = NULL;
    ms->au_size = ms->au_cap = 0;

    ms->pos = ms->au_pos;
    /* after a packet loss the index may be off: no timestamps then */
    ret = queue_au(ctx, ms, pkt, ms->au_untimed ? -1 : ms->au_index);
    ms->pos = pos;
    return ret;
}

int ff_mmtp_flush(MMTPContext *ctx)
{
    for (MMTPStream *ms = ctx->streams; ms; ms = ms->next) {
        int ret = flush_au(ctx, ms);
        if (ret < 0 || (ret = release_held(ctx, ms, 1)) < 0)
            return ret;
    }
    return 0;
}

/**
 * Whether a NAL unit starts an access unit, as in H.265 7.4.2.4.4. Broadcasts
 * leave the sample_number and offset fields of the MFU header at 0, so they
 * cannot mark the boundaries.
 *
 * @param[out] vcl whether the NAL unit has a VCL type
 */
static int hevc_starts_au(MMTPStream *ms, const uint8_t *nal, int size, int *vcl)
{
    int type;

    *vcl = 0;
    if (size < 1)
        return 0;
    type = nal[0] >> 1 & 0x3F;
    *vcl = type < HEVC_NAL_VPS;
    if (size < 3)
        return 0;
    if (*vcl) {
        /* first_slice_segment_in_pic_flag */
        int first = ms->in_sample && (nal[2] & 0x80);
        ms->in_sample = 1;
        return first;
    }
    if (type == HEVC_NAL_AUD ||
        (ms->in_sample &&
         (type <= HEVC_NAL_PPS || type == HEVC_NAL_SEI_PREFIX ||
          (type >= HEVC_NAL_RSV_NVCL41 && type <= HEVC_NAL_RSV_NVCL44) ||
          (type >= HEVC_NAL_UNSPEC48 && type <= HEVC_NAL_UNSPEC55)))) {
        ms->in_sample = 0;
        return 1;
    }
    return 0;
}

/**
 * Append an MFU that is a NAL unit, or a fragment of one, straight to the
 * access unit, with a 4-byte start code in place of its length. A first
 * fragment must hold the three bytes hevc_starts_au() reads, the only
 * codec-dependent part.
 */
static int nal_data_unit(MMTPContext *ctx, MMTPStream *ms, FragmentAssembler *frag,
                         enum FragmentationIndicator indicator,
                         const uint8_t *data, int size)
{
    static const uint8_t start_code[4] = { 0, 0, 0, 1 };

    uint32_t nal_size;
    int      ret;

    switch (indicator) {
    case NOT_FRAGMENTED:
    case FIRST_FRAGMENT: {
        int starts_au, vcl;

        drop_nal(ms);
        frag->state = FRAG_NOT_STARTED;
        if (size < 4)
            return AVERROR_INVALIDDATA;
        nal_size = AV_RB32(data);
        data += 4;
        size -= 4;
        if (indicator == NOT_FRAGMENTED ? nal_size != size
                                        : nal_size <= size || size < 3)
            return AVERROR_INVALIDDATA;
        ms->pos = ctx->pos;
        /* the first unit of an MPU starts its first AU; hevc_starts_au() is
         * called for it all the same, to keep its state */
        starts_au = hevc_starts_au(ms, data, size, &vcl);
        if (starts_au || !ms->started_mpu) {
            if ((ret = flush_au(ctx, ms)) < 0)
                return ret;
            ms->au_index   = ms->au_count++;
            ms->au_untimed = ms->au_index_lost;
            ms->au_vcl     = 0;
            ms->au_pos     = ctx->pos;
            ms->au_open    = 1;
        }
        ms->started_mpu = 1;
        /* the rest of an AU that append_au() dropped */
        if (!ms->au_open)
            return 0;
        ms->nal_start    = ms->au_size;
        ms->nal_size     = nal_size;
        ms->nal_prev_vcl = ms->au_vcl;
        if ((ret = append_au(ms, start_code, sizeof(start_code))) < 0 ||
            (ret = append_au(ms, data, size)) < 0)
            return ret;
        ms->au_vcl |= vcl;
        if (indicator == FIRST_FRAGMENT) {
            ms->nal_open = 1;
            frag->state  = FRAG_IN_FRAGMENT;
        }
        return 0;
    }
    case MIDDLE_FRAGMENT:
    case LAST_FRAGMENT: {
        uint32_t left;

        if (frag->state != FRAG_IN_FRAGMENT || !ms->nal_open)
            return 0;
        left = ms->nal_size - (ms->au_size - ms->nal_start - sizeof(start_code));
        if (indicator == LAST_FRAGMENT ? size != left : size > left) {
            drop_nal(ms);
            frag->state = FRAG_NOT_STARTED;
            return AVERROR_INVALIDDATA;
        }
        if ((ret = append_au(ms, data, size)) < 0)
            return ret;
        if (indicator == LAST_FRAGMENT) {
            ms->nal_open = 0;
            frag->state  = FRAG_NOT_STARTED;
        }
        return 0;
    }
    }
    return AVERROR_INVALIDDATA;
}

/**
 * Consume one whole MFU: each AAC frame gets a LOAS header, and TTML goes to
 * the ARIB part.
 */
static int consume_mfu(MMTPContext *ctx, GetByteContext *gbc, int64_t pos)
{
    MMTPStream *ms = find_stream(ctx, ctx->current_pid);

    if (!ms)
        return 0;
    ms->pos = pos;

    switch (ms->st->codecpar->codec_id) {
    case AV_CODEC_ID_AAC_LATM: {
        uint8_t loas[3];
        int     size = bytestream2_get_bytes_left(gbc), au, ret;

        if (size >= 1 << 13)
            return AVERROR_INVALIDDATA;
        /* AudioSyncStream(): the syncword 0x2B7, then 13 bits of length */
        loas[0] = 0x56;
        loas[1] = 0xE0 | size >> 8;
        loas[2] = size;
        au = ms->au_count++;
        if ((ret = new_packet(ctx->pkt, loas, sizeof(loas), gbc, size)) < 0)
            return ret;
        return queue_au(ctx, ms, ctx->pkt, ms->au_index_lost ? -1 : au);
    }
    case AV_CODEC_ID_TTML:
        return ff_mmtp_arib_parse_subtitle_mfu(ctx, ms, gbc);
    }
    return 0;
}

/**
 * Parse a data unit or a fragment of one. Each starts with a header: for timed
 * media movie_fragment_sequence_number, sample_number, offset, priority and
 * dependency_counter; for non-timed media item_id.
 */
static int parse_data_unit(MMTPContext *ctx, MMTPStream *ms, FragmentAssembler *frag,
                           enum FragmentationIndicator indicator, int timed,
                           const uint8_t *data, int size)
{
    int header = timed ? 14 : 4;

    /* no non-timed media is read; in an MPU of a stream it is as much of a
     * gap as a packet that was lost */
    if (size < header || !timed) {
        mark_lost(ms, frag);
        return timed ? AVERROR_INVALIDDATA : 0;
    }
    if (ms->st->codecpar->codec_id == AV_CODEC_ID_HEVC)
        return nal_data_unit(ctx, ms, frag, indicator, data + header, size - header);
    return assemble(ctx, frag, indicator, data + header, size - header, consume_mfu);
}

/**
 * Whether the AUs held when an MPU ends without timestamps can wait on.
 * Video of one MPU waits for the next MPT: timestamps may be repeated until
 * 1 s after the decoding time (ARIB TR-B39 Vol. 7, 5.4.2). Audio waits for
 * the next MPU, to be counted back from it by release_held(), as long as
 * none was lost.
 *
 * @param next    the sequence number of the MPU that starts
 * @param seq_num the packet sequence number of its first packet
 */
static int keep_held(const MMTPStream *ms, const FragmentAssembler *frag,
                     uint32_t next, uint32_t seq_num)
{
    if (!ms->held.head)
        return 0;
    if (ms->st->codecpar->codec_type == AVMEDIA_TYPE_VIDEO)
        return !ms->held_base;
    return ms->st->codecpar->codec_type == AVMEDIA_TYPE_AUDIO &&
           ms->nb_held == ms->held_base + ms->au_count &&
           !ms->au_index_lost && next == ms->mpu_seq + 1 &&
           frag->state != FRAG_INIT && seq_num == frag->last_seq + 1;
}

/**
 * Whether the caller wants no packets of a stream: it is discarded itself,
 * or, as for a PID in MPEG-TS, every program that has it is.
 */
static int stream_discarded(const MMTPContext *ctx, const MMTPStream *ms)
{
    int used = 0, discarded = 0;

    if (ms->st->discard >= AVDISCARD_ALL)
        return 1;
    for (int i = 0; i < ctx->nb_packages; i++) {
        const AVProgram *program = ctx->packages[i].program;

        for (unsigned j = 0; j < program->nb_stream_indexes; j++) {
            if (program->stream_index[j] != ms->st->index)
                continue;
            if (program->discard == AVDISCARD_ALL)
                discarded = 1;
            else
                used = 1;
        }
    }
    return discarded && !used;
}

/**
 * Parse an MPU payload, ARIB STD-B60 Table 6-1: its header, then one data unit
 * or an aggregation of them.
 */
static int parse_mpu(MMTPContext *ctx, uint32_t seq_num, GetByteContext *gbc)
{
    FragmentAssembler          *frag;
    MMTPStream                 *ms = find_stream(ctx, ctx->current_pid);
    enum FragmentationIndicator indicator;
    uint32_t                    mpu_seq;
    unsigned                    length;
    int                         timed, aggregation, fragment_type, new_mpu = 0, ret;

    if (!ms || !ms->supported || stream_discarded(ctx, ms))
        return 0;
    if (!(frag = find_assembler(ctx, ctx->current_pid)) &&
        !(frag = new_assembler(ctx, ctx->current_pid, MAX_MFU_SIZE)))
        return AVERROR(ENOMEM);

    if (bytestream2_get_bytes_left(gbc) < 8)
        return AVERROR_INVALIDDATA;
    length = bytestream2_get_be16u(gbc);
    if (length != bytestream2_get_bytes_left(gbc))
        return AVERROR_INVALIDDATA;
    fragment_type = bytestream2_peek_byteu(gbc) >> 4;
    timed         = bytestream2_peek_byteu(gbc) >> 3 & 1;
    indicator     = bytestream2_peek_byteu(gbc) >> 1 & 3;
    aggregation   = bytestream2_peek_byteu(gbc) & 1;
    bytestream2_skipu(gbc, 2);                        // flags, fragment_counter
    mpu_seq = bytestream2_get_be32u(gbc);

    if (aggregation && indicator != NOT_FRAGMENTED)
        return AVERROR_INVALIDDATA;
    if (fragment_type != MPU_FRAGMENT_MFU)
        return 0;
    if (frag->state == FRAG_INIT && !ctx->is_rap)
        return 0;                                     // wait for a random access point

    if (frag->state == FRAG_INIT || mpu_seq != ms->mpu_seq) {
        if (frag->state != FRAG_INIT && mpu_seq != ms->mpu_seq + 1)
            av_log(ctx->s, AV_LOG_WARNING, "packet_id 0x%04x: MPU sequence "
                   "number jump %u -> %u\n", ms->packet_id, ms->mpu_seq, mpu_seq);
        /* an AU never spans MPUs, and the timestamps of the old one may be
         * evicted once mpu_seq moves on */
        if ((ret = flush_au(ctx, ms)) < 0)
            return ret;
        if (keep_held(ms, frag, mpu_seq, seq_num))
            ms->held_base = ms->nb_held;
        else if ((ret = release_held(ctx, ms, 1)) < 0)
            return ret;
        ms->mpu_seq       = mpu_seq;
        ms->au_count      = 0;
        ms->au_index_lost = 0;
        ms->started_mpu   = 0;
        ms->in_sample     = 0;
        new_mpu           = 1;
    }

    /* packets lost before the first packet of an MPU, which has the RAP
     * flag (ARIB STD-B60 6.4.1.1), leave the AU indices of that MPU intact */
    if (check_sequence(ctx, frag, seq_num) && !(new_mpu && ctx->is_rap))
        mark_lost(ms, frag);

    if (!aggregation)
        return parse_data_unit(ctx, ms, frag, indicator, timed, gbc->buffer,
                               bytestream2_get_bytes_left(gbc));

    while (bytestream2_get_bytes_left(gbc) > 0) {
        if (bytestream2_get_bytes_left(gbc) < 2)
            return AVERROR_INVALIDDATA;
        length = bytestream2_get_be16u(gbc);
        if (bytestream2_get_bytes_left(gbc) < length)
            return AVERROR_INVALIDDATA;
        ret = parse_data_unit(ctx, ms, frag, NOT_FRAGMENTED, timed, gbc->buffer, length);
        if (ret < 0)
            return ret;
        bytestream2_skipu(gbc, length);
    }
    return 0;
}

MMTPContext *ff_mmtp_parse_open(AVFormatContext *s, int flow_id,
                                PacketList *queue)
{
    MMTPContext *ctx = av_mallocz(sizeof(*ctx));

    if (!ctx)
        return NULL;
    ctx->pkt = av_packet_alloc();
    if (!ctx->pkt) {
        av_free(ctx);
        return NULL;
    }
    ctx->s          = s;
    ctx->flow_id    = flow_id;
    ctx->ref_time   = AV_NOPTS_VALUE;
    ctx->queue      = queue;
    return ctx;
}

int ff_mmtp_parse_packet(MMTPContext *ctx, const uint8_t *buf, int size,
                         int64_t pos, int flags)
{
    GetByteContext gbc;
    uint32_t       seq_num;
    int            version, packet_counter, fec_type, extension, payload_type;

    bytestream2_init(&gbc, buf, size);
    if (bytestream2_get_bytes_left(&gbc) < 12)
        return AVERROR_INVALIDDATA;

    version        = bytestream2_peek_byteu(&gbc) >> 6;
    packet_counter = bytestream2_peek_byteu(&gbc) >> 5 & 1;
    fec_type       = bytestream2_peek_byteu(&gbc) >> 3 & 3;
    extension      = bytestream2_peek_byteu(&gbc) >> 1 & 1;
    ctx->is_rap    = bytestream2_peek_byteu(&gbc) & 1;
    /* version 1, the QoS header of ISO/IEC 23008-1 9.2, is not supported
     * yet; each packet is judged alone, as one header may be damaged */
    if (version) {
        if (version == 1 && !ctx->warned_version1) {
            avpriv_report_missing_feature(ctx->s, "MMTP version 1 (QoS header)");
            ctx->warned_version1 = 1;
        }
        return AVERROR_INVALIDDATA;
    }
    /* FEC repair packets carry no media, and a source packet ends with a
     * 32-bit source_FEC_payload_ID (ISO/IEC 23008-1 Table 8, Figure 8) */
    if (fec_type >= 2)
        return 0;
    if (fec_type == 1) {
        if (size < 12 + 4)
            return AVERROR_INVALIDDATA;
        bytestream2_init(&gbc, buf, size - 4);
    }
    bytestream2_skipu(&gbc, 1);
    payload_type     = bytestream2_get_byteu(&gbc) & 0x3F;
    ctx->current_pid = bytestream2_get_be16u(&gbc);
    ctx->timestamp   = bytestream2_get_be32u(&gbc);
    seq_num          = bytestream2_get_be32u(&gbc);
    ctx->pos         = pos;
    ctx->parse_flags = flags;

    if (packet_counter)
        bytestream2_skip(&gbc, 4);
    if (extension) {
        GetByteContext ext;
        unsigned       type, length;

        if (bytestream2_get_bytes_left(&gbc) < 4)
            return AVERROR_INVALIDDATA;
        type   = bytestream2_get_be16u(&gbc);
        length = bytestream2_get_be16u(&gbc);
        if (bytestream2_get_bytes_left(&gbc) < length)
            return AVERROR_INVALIDDATA;
        bytestream2_init(&ext, gbc.buffer, length);
        bytestream2_skipu(&gbc, length);
        if (type == MULTI_TYPE_HEADER_EXTENSION &&
            payload_type == PAYLOAD_TYPE_MPU && ff_mmtp_arib_is_scrambled(&ext)) {
            if (!ctx->warned_scrambled) {
                av_log(ctx->s, AV_LOG_WARNING, "packet_id 0x%04x is scrambled, "
                       "its payload is skipped\n", ctx->current_pid);
                ctx->warned_scrambled = 1;
            }
            return 0;
        }
    }

    switch (payload_type) {
    case PAYLOAD_TYPE_MPU:
        if (flags & MMTP_PARSE_SIGNALLING_ONLY)
            return 0;
        return parse_mpu(ctx, seq_num, &gbc);
    case PAYLOAD_TYPE_SIGNALLING:
        return parse_signalling_messages(ctx, seq_num, &gbc);
    }
    return 0;
}

void ff_mmtp_reset_state(MMTPContext *ctx, int seek)
{
    for (FragmentAssembler *frag = ctx->assembler; frag; frag = frag->next) {
        frag->state = FRAG_INIT;
        frag->size  = 0;
    }
    /* The timestamp caches are kept: they are keyed by MPU sequence number,
     * and a seek fills them with the MPUs around its target. */
    for (MMTPStream *ms = ctx->streams; ms; ms = ms->next) {
        ms->mpu_seq           = 0;
        ms->au_count          = 0;
        ms->au_index_lost     = 0;
        /* after a seek a timed stream stays so, and its AUs that cannot be
         * timed are dropped, see queue_au() */
        if (!seek)
            ms->was_timed     = 0;
        ff_packet_list_free(&ms->held);
        ms->nb_held           = 0;
        ms->held_base         = 0;
        ms->started_mpu       = 0;
        ms->in_sample         = 0;
        ms->pos               = -1;
        ms->untimed_pos       = -1;
        ms->ttml_reference    = AV_NOPTS_VALUE;
        ms->au_open           = 0;
        ms->au_size           = 0;
        ms->nal_open          = 0;
    }
}

void ff_mmtp_set_reference_time(MMTPContext *ctx, int64_t time)
{
    ctx->ref_time = time;
}

int64_t ff_mmtp_untimed_pos(const MMTPContext *ctx, int stream_index)
{
    int64_t pos = -1;

    for (const MMTPStream *ms = ctx->streams; ms; ms = ms->next)
        if (stream_index < 0 || ms->st->index == stream_index)
            pos = FFMAX(pos, ms->untimed_pos);
    return pos;
}

void ff_mmtp_parse_close(MMTPContext **pctx)
{
    MMTPContext *ctx = *pctx;

    if (!ctx)
        return;
    for (FragmentAssembler *frag = ctx->assembler, *next; frag; frag = next) {
        next = frag->next;
        av_free(frag->data);
        av_free(frag);
    }
    for (MMTPStream *ms = ctx->streams, *next; ms; ms = next) {
        next = ms->next;
        av_free(ms->timestamps);
        for (int i = 0; i < ms->nb_ext_timestamps; i++)
            av_free(ms->ext_timestamps[i].au);
        av_free(ms->ext_timestamps);
        av_free(ms->au);
        ff_packet_list_free(&ms->held);
        av_free(ms);
    }
    av_packet_free(&ctx->pkt);
    av_freep(pctx);
}
