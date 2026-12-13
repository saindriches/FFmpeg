/*
 * MMT/TLV demuxer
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

/**
 * @file
 * TLV packets (ITU-R BT.1869, also specified in ARIB STD-B32) carry IP
 * packets, optionally with compressed headers. Japanese broadcasting sends
 * MMTP over UDP in them, so each UDP flow is handed to an MMTP parser, which
 * groups the streams of each MMT package it finds there into a program.
 */

#include <string.h>

#include "libavutil/intreadwrite.h"
#include "libavutil/mem.h"
#include "avformat.h"
#include "avio_internal.h"
#include "demux.h"
#include "internal.h"
#include "mmtp.h"
#include "packet_internal.h"

#define TLV_SYNC 0x7F

enum {
    TLV_IPV4_PACKET               = 0x01,
    TLV_IPV6_PACKET               = 0x02,
    TLV_COMPRESSED_IP_PACKET      = 0x03,
    TLV_TRANSMISSION_CONTROL      = 0xFE,
    TLV_NULL_PACKET               = 0xFF,
};

/* CID_header_type, ITU-R BT.1869 Table 4 */
enum {
    CID_FULL_HEADER_IPV4_UDP       = 0x20,
    CID_COMPRESSED_HEADER_IPV4_UDP = 0x21,
    CID_FULL_HEADER_IPV6_UDP       = 0x60,
    CID_COMPRESSED_HEADER_IPV6_UDP = 0x61,
};

#define UDP_PROTOCOL 17
#define NTP_PORT     123

/* bounds on what the input can make the demuxer keep */
#define MAX_HELD     32
#define MAX_FLOWS    256

/* bytes one resync() call searches: more for the first packet after the
 * demuxer moved the input, which may be inside the largest TLV packet */
#define RESYNC_WINDOW 4096
#define MAX_RESYNC    (65536 + RESYNC_WINDOW)

/* how far a timestamp search steps back for the timestamps of an MPU, first
 * sent up to 2.7 s before its decoding time (ARIB TR-B39 Vol. 7, 5.4.2): the
 * first step, and a limit above 2.7 s of the fastest TLV stream, 113 Mbit/s */
#define SEARCH_BACK     (64 << 10)
#define MAX_SEARCH_BACK (64 << 20)

/* bytes at the end of the file read for the duration, the short tail first */
#define TAIL_SCAN_MIN (8 << 20)
#define TAIL_SCAN_MAX (32 << 20)

/**
 * One MMTP flow: the datagrams of one compressed IP context, or of one pair of
 * UDP endpoints.
 */
typedef struct TLVFlow {
    int            context_id;   ///< compressed IP context, -1 for uncompressed IP packets
    uint8_t        key[36];      ///< uncompressed IP packets: both addresses and both ports
    int            key_size;     ///< bytes of key in use
    MMTPContext   *mmtp;         ///< its MMTP parser
    struct TLVFlow *next;        ///< next flow of the list
} TLVFlow;

/** Private data of the demuxer. */
typedef struct TLVContext {
    TLVFlow   *flows;            ///< all flows, the newest first
    int        nb_flows;         ///< at most MAX_FLOWS
    int        next_flow_id;     ///< counts the flows of uncompressed IP packets
    PacketList queue;            ///< packets the flows have completed
    int64_t    queue_end;        ///< input position after the queued packets
    PacketList held;             ///< timed subtitles read before the origin
    int        nb_held;          ///< packets in held, at most MAX_HELD

    int64_t  last_pos;           ///< start of the next TLV packet, -1 to resync
    int64_t  peek_pos;           ///< position of the header in peek, -1 if none
    uint8_t  peek[4];            ///< header of the next TLV packet, read ahead
    int64_t  resync_from;        ///< next byte to try after damage, or -1
    int      resync_size;        ///< bytes one resync() call searches
    int      resync_fails;       ///< resync() calls in a row without a packet
    int      warned_ipv4_cid;    ///< compressed IPv4 headers were reported
    int      warned_flows;       ///< the limit on flows was reported
    int      parse_flags;        ///< MMTP_PARSE_* flags of read_queued()
    int      flushed;            ///< end of the input reached, flows flushed
    int64_t  read_limit;         ///< if nonzero, read_queued() stops at this position

    uint8_t *buf;                ///< payload of the TLV packet being read
    int      buf_size;           ///< allocated size of buf

    int64_t  first_pts;          ///< time origin: Unix time in microseconds
} TLVContext;

/** Whether type is a known TLV packet_type. */
static int tlv_valid_type(uint8_t type)
{
    return type == TLV_IPV4_PACKET || type == TLV_IPV6_PACKET ||
           type == TLV_COMPRESSED_IP_PACKET ||
           type == TLV_TRANSMISSION_CONTROL || type == TLV_NULL_PACKET;
}

/**
 * Score the input by the share of sync bytes that start a plausible TLV
 * packet.
 */
static int mmttlv_probe(const AVProbeData *p)
{
    int processed = 0, recognized = 0;

    for (int i = 0; i + 4 < p->buf_size && processed < 100;) {
        int type, length;

        if (p->buf[i] != TLV_SYNC) {
            i++;
            continue;
        }
        processed++;
        type   = p->buf[i + 1];
        length = AV_RB16(p->buf + i + 2);
        i += 4;

        if (type == TLV_COMPRESSED_IP_PACKET) {
            if (length < 3 || i + 2 >= p->buf_size)
                continue;
            switch (p->buf[i + 2]) {
            case CID_FULL_HEADER_IPV4_UDP:
            case CID_COMPRESSED_HEADER_IPV4_UDP:
            case CID_FULL_HEADER_IPV6_UDP:
            case CID_COMPRESSED_HEADER_IPV6_UDP:
                recognized++;
                i += length;
            }
        } else if (type == TLV_IPV4_PACKET) {
            /* version and total_length must match the TLV packet */
            if (length < 20 || i + 4 > p->buf_size || p->buf[i] >> 4 != 4 ||
                AV_RB16(p->buf + i + 2) != length)
                continue;
            recognized++;
            i += length;
        } else if (type == TLV_IPV6_PACKET) {
            /* version and payload_length must match the TLV packet */
            if (length < 40 || i + 6 > p->buf_size || p->buf[i] >> 4 != 6 ||
                AV_RB16(p->buf + i + 4) != length - 40)
                continue;
            recognized++;
            i += length;
        } else if (type == TLV_NULL_PACKET) {
            int j;

            for (j = i; j < i + length && j < p->buf_size; j++)
                if (p->buf[j] != 0xFF)
                    break;
            if (j < i + length && j < p->buf_size)
                continue;
            recognized++;
            i += length;
        }
    }
    return recognized * AVPROBE_SCORE_MAX / FFMAX(processed, 10);
}

/**
 * Find the flow of a packet or create it.
 *
 * @param context_id that of a compressed IP header, or -1 to find the flow
 *                   by key
 * @param key        both addresses and both ports of an uncompressed IP packet
 * @param[out] pflow the flow, or NULL if a scan or MAX_FLOWS allows no new one
 */
static int get_flow(AVFormatContext *s, int context_id, const uint8_t *key,
                    int key_size, int flags, TLVFlow **pflow)
{
    TLVContext *tlv = s->priv_data;
    TLVFlow    *flow;
    int         id;

    *pflow = NULL;
    for (flow = tlv->flows; flow; flow = flow->next) {
        if (context_id >= 0 ? flow->context_id == context_id :
            flow->context_id < 0 && flow->key_size == key_size &&
            !memcmp(flow->key, key, key_size)) {
            *pflow = flow;
            return 0;
        }
    }

    if (flags & MMTP_PARSE_SCAN)
        return 0;
    if (tlv->nb_flows >= MAX_FLOWS) {
        if (!tlv->warned_flows)
            av_log(s, AV_LOG_WARNING, "more than %d flows, ignoring new ones\n",
                   MAX_FLOWS);
        tlv->warned_flows = 1;
        return 0;
    }
    flow = av_mallocz(sizeof(*flow));
    if (!flow)
        return AVERROR(ENOMEM);
    /* context_ids have 12 bits */
    id = context_id >= 0 ? context_id : 0x1000 + tlv->next_flow_id++;
    flow->mmtp = ff_mmtp_parse_open(s, id, &tlv->queue);
    if (!flow->mmtp) {
        av_free(flow);
        return AVERROR(ENOMEM);
    }
    flow->context_id = context_id;
    if (key)
        memcpy(flow->key, key, key_size);
    flow->key_size = key_size;
    flow->next = tlv->flows;
    tlv->flows = flow;
    tlv->nb_flows++;
    *pflow = flow;
    return 0;
}

/**
 * Hand the payload of a UDP datagram to the MMTP parser of its flow.
 * Datagrams to the NTP port are skipped.
 *
 * @param addr the source and the destination address, addr_size bytes each
 * @param udp  the UDP header and what follows it, size bytes in all
 */
static int feed_udp(AVFormatContext *s, const uint8_t *addr, int addr_size,
                    const uint8_t *udp, int size, int64_t pos, int flags)
{
    TLVFlow    *flow;
    uint8_t     key[36];
    int         length, ret;

    if (size < 8)
        return AVERROR_INVALIDDATA;
    length = AV_RB16(udp + 4);
    if (length < 8 || length > size)
        return AVERROR_INVALIDDATA;
    if (AV_RB16(udp + 2) == NTP_PORT)
        return 0;
    /* a flow is identified by both endpoints */
    memcpy(key, addr, 2 * addr_size);
    memcpy(key + 2 * addr_size, udp, 4);
    if ((ret = get_flow(s, -1, key, 2 * addr_size + 4, flags, &flow)) < 0 || !flow)
        return ret;
    return ff_mmtp_parse_packet(flow->mmtp, udp + 8, length - 8, pos, flags);
}

/**
 * Read an uncompressed IPv4 or IPv6 packet. Only unfragmented UDP is read;
 * its payload goes to the flow of its addresses and ports.
 */
static int read_ip_packet(AVFormatContext *s, const uint8_t *buf, int size,
                          int version, int64_t pos, int flags)
{
    int header;

    if (version == 4) {
        if (size < 20 || buf[0] >> 4 != 4)
            return AVERROR_INVALIDDATA;
        header = (buf[0] & 0xF) * 4;
        if (header < 20 || header > size)
            return AVERROR_INVALIDDATA;
        if (buf[9] != UDP_PROTOCOL || AV_RB16(buf + 6) & 0x3FFF)  // or a fragment
            return 0;
        return feed_udp(s, buf + 12, 4, buf + header, size - header, pos, flags);
    }
    if (size < 40 || buf[0] >> 4 != 6)
        return AVERROR_INVALIDDATA;
    /* extension headers are not followed */
    if (buf[6] != UDP_PROTOCOL)
        return 0;
    return feed_udp(s, buf + 8, 16, buf + 40, size - 40, pos, flags);
}

/**
 * Read a header compressed IP packet. Its context identifies the flow; what
 * follows the full or the compressed header is the UDP payload.
 */
static int read_compressed_ip_packet(AVFormatContext *s, const uint8_t *buf,
                                     int size, int64_t pos, int flags)
{
    TLVContext *tlv = s->priv_data;
    TLVFlow    *flow;
    int         context_id, ret;

    if (size < 3)
        return AVERROR_INVALIDDATA;
    context_id = AV_RB16(buf) >> 4;

    switch (buf[2]) {
    case CID_FULL_HEADER_IPV6_UDP:
        /* IPv6 header without payload_length, UDP header without length
         * and checksum */
        if (size < 3 + 38 + 4)
            return AVERROR_INVALIDDATA;
        buf  += 3 + 38 + 4;
        size -= 3 + 38 + 4;
        break;
    case CID_COMPRESSED_HEADER_IPV6_UDP:
        /* no header bytes: they are those of the context's full header */
        buf  += 3;
        size -= 3;
        break;
    case CID_FULL_HEADER_IPV4_UDP:
    case CID_COMPRESSED_HEADER_IPV4_UDP:
        if (!tlv->warned_ipv4_cid) {
            avpriv_report_missing_feature(s, "Compressed IPv4 headers");
            tlv->warned_ipv4_cid = 1;
        }
        return 0;
    default:
        return AVERROR_INVALIDDATA;
    }

    if ((ret = get_flow(s, context_id, NULL, 0, flags, &flow)) < 0 || !flow)
        return ret;
    return ff_mmtp_parse_packet(flow->mmtp, buf, size, pos, flags);
}

/**
 * Forget what was read but not returned yet.
 *
 * @param seek as for ff_mmtp_reset_state()
 */
static void reset_flows(AVFormatContext *s, int seek)
{
    TLVContext *tlv = s->priv_data;

    for (TLVFlow *flow = tlv->flows; flow; flow = flow->next)
        ff_mmtp_reset_state(flow->mmtp, seek);
    ff_packet_list_free(&tlv->queue);
    ff_packet_list_free(&tlv->held);
    tlv->nb_held = 0;
    tlv->flushed = 0;
}

/**
 * The position of the next TLV packet to read. After a packet whose
 * successor's header was kept, the input is 4 bytes past it.
 */
static int64_t next_pos(AVFormatContext *s)
{
    TLVContext *tlv = s->priv_data;
    int64_t     pos = avio_tell(s->pb);

    return tlv->last_pos >= 0 && tlv->peek_pos == tlv->last_pos &&
           pos == tlv->last_pos + 4 ? tlv->last_pos : pos;
}

/**
 * Read the four bytes that follow a TLV packet, with the input at its end.
 *
 * @return 1 if they are the header of another packet, 0 if not, AVERROR_EOF
 *         if the input ends before them, or another negative error code
 */
static int next_header(AVIOContext *pb, uint8_t *header)
{
    int ret = avio_read(pb, header, 4);

    if (ret < 4)
        return ret < 0 && ret != AVERROR_EOF ? ret : AVERROR_EOF;
    return header[0] == TLV_SYNC && tlv_valid_type(header[1]);
}

/* bytes from the payload of a packet through the header after its successor,
 * read to tell whether the header of the successor is damaged */
#define NEXT_PACKET_SPAN(length) ((length) + 4 + UINT16_MAX + 4)

/**
 * Tell whether a packet that no header follows is whole all the same, the
 * damage being in the sync byte or the type of the next header: its length
 * then still leads to a header. The input is at the payload of the packet
 * and stays there; the caller has ensured that it can go back over
 * NEXT_PACKET_SPAN(length) bytes.
 *
 * @param length that of the packet
 * @param next   the four bytes after the packet
 * @return 1 if so, 0 if not, or a negative error code
 */
static int next_header_damaged(AVIOContext *pb, int length, const uint8_t *next)
{
    int64_t pos  = avio_tell(pb);
    int     skip = length + 4 + AV_RB16(next + 2), ret;
    uint8_t header[4];

    /* with neither the sync byte nor the type right, these are not the
     * bytes of a header */
    if (next[0] != TLV_SYNC && !tlv_valid_type(next[1]))
        return 0;
    ret = avio_skip(pb, skip) >= 0 && next_header(pb, header) > 0;
    if (avio_seek(pb, pos, SEEK_SET) < 0)
        return AVERROR_EOF;
    return ret;
}

/**
 * Find the next TLV packet: a sync byte and a known packet_type, confirmed
 * by what follows where its length says: another header, also one that
 * next_header_damaged() accepts, or the end of the input. 0x7F is common
 * inside payloads.
 *
 * @return 0 with the input at the packet, FFERROR_REDO if none starts in the
 *         bytes searched, which have been skipped, or another negative error
 *         code
 */
static int resync(AVFormatContext *s)
{
    TLVContext  *tlv   = s->priv_data;
    AVIOContext *pb    = s->pb;
    int64_t      start = avio_tell(pb), pos;
    uint8_t      header[4], next[4];
    int          ret;

    for (pos = start; pos - start < tlv->resync_size; pos++) {
        int length;

        if (avio_seek(pb, pos, SEEK_SET) < 0)
            return AVERROR_EOF;
        if ((ret = ffio_ensure_seekback(pb, 4)) < 0)
            return ret;
        if ((ret = avio_read(pb, header, 4)) != 4)
            return ret < 0 && ret != AVERROR_EOF ? ret : AVERROR_EOF;
        if (header[0] != TLV_SYNC || !tlv_valid_type(header[1]))
            continue;

        length = AV_RB16(header + 2);
        if (avio_seek(pb, pos, SEEK_SET) < 0)
            return AVERROR_EOF;
        if ((ret = ffio_ensure_seekback(pb, 4 + length + 4)) < 0)
            return ret;
        /* a length that reaches past the end is not that of a packet */
        if (avio_skip(pb, 4 + length) < 0)
            continue;
        ret = next_header(pb, next);
        if (ret == AVERROR_EOF) {
            /* the last packet has no successor. A seek past the end does
             * not prove its payload exists, so check against the size; on
             * an unseekable input the skip has read the payload. */
            ret = !(pb->seekable & AVIO_SEEKABLE_NORMAL) ||
                  avio_size(pb) >= pos + 4 + length;
        } else if (!ret) {
            /* asked for at pos: on an unseekable input nothing before the
             * place of the request can be read again */
            if (avio_seek(pb, pos, SEEK_SET) < 0)
                return AVERROR_EOF;
            ret = ffio_ensure_seekback(pb, 4 + NEXT_PACKET_SPAN(length));
            if (ret < 0)
                return ret;
            avio_skip(pb, 4);
            ret = next_header_damaged(pb, length, next);
        }
        if (ret < 0)
            return ret;
        if (ret) {
            if (avio_seek(pb, pos, SEEK_SET) < 0)
                return AVERROR_EOF;
            tlv->last_pos     = pos;
            tlv->resync_fails = 0;
            /* the wider window is only for the first packet after a move */
            tlv->resync_size  = RESYNC_WINDOW;
            /* past damaged data the MMTP sequence numbers show what was
             * lost; after a move of the input no partial unit carries over */
            if (start != tlv->resync_from)
                reset_flows(s, 1);
            tlv->resync_from = -1;
            return 0;
        }
    }
    if (avio_seek(pb, pos, SEEK_SET) < 0)
        return AVERROR_EOF;
    if (start == tlv->resync_from)
        tlv->resync_from = pos;
    /* a long run of damaged data is skipped, not fatal */
    if (++tlv->resync_fails == 32)
        av_log(s, AV_LOG_WARNING, "no TLV packet found in %d bytes at %"PRId64"\n",
               32 * tlv->resync_size, start);
    return FFERROR_REDO;
}

/**
 * Have the next read_tlv_packet() call search for a packet from pos on.
 *
 * @return FFERROR_REDO, or AVERROR_EOF if the input cannot be moved there
 */
static int search_from(AVFormatContext *s, int64_t pos)
{
    TLVContext *tlv = s->priv_data;

    if (avio_seek(s->pb, pos, SEEK_SET) < 0)
        return AVERROR_EOF;
    tlv->last_pos    = -1;
    tlv->resync_from = pos;
    return FFERROR_REDO;
}

/**
 * Read one TLV packet and feed its payload to the flows. A malformed payload
 * is dropped and is no error. A packet is used only if what follows it
 * confirms its length, as in resync().
 *
 * @param flags MMTP_PARSE_* flags
 * @return 0, FFERROR_REDO if the input has to be resynchronized first, or
 *         another negative error code
 */
static int read_tlv_packet(AVFormatContext *s, int flags)
{
    TLVContext  *tlv = s->priv_data;
    AVIOContext *pb  = s->pb;
    uint8_t      header[4], next[4];
    int64_t      pos = avio_tell(pb);
    int          length, ret;

    if (pos < 0)
        return pos;
    if (tlv->last_pos >= 0 && tlv->peek_pos == tlv->last_pos &&
        pos == tlv->last_pos + 4) {
        /* the header was read as the successor of the last packet */
        memcpy(header, tlv->peek, 4);
        pos = tlv->last_pos;
    } else {
        if (pos != tlv->last_pos && (ret = resync(s)) < 0)
            return ret;
        pos = tlv->last_pos;
        if ((ret = ffio_ensure_seekback(pb, 4)) < 0)
            return ret;
        if ((ret = ffio_read_size(pb, header, 4)) < 0)
            return avio_feof(pb) ? AVERROR_EOF : ret;
        /* a packet may start within these four bytes */
        if (header[0] != TLV_SYNC || !tlv_valid_type(header[1]))
            return search_from(s, pos + 1);
    }
    tlv->peek_pos = -1;
    length        = AV_RB16(header + 2);
    if (length > tlv->buf_size) {
        uint8_t *buf = av_realloc(tlv->buf, length);
        if (!buf)
            return AVERROR(ENOMEM);
        tlv->buf      = buf;
        tlv->buf_size = length;
    }
    if ((ret = ffio_ensure_seekback(pb, length + 4)) < 0)
        return ret;
    /* the input may end within the packet, or the length is damaged and
     * whole packets follow */
    if ((ret = ffio_read_size(pb, tlv->buf, length)) < 0)
        return avio_feof(pb) ? search_from(s, pos + 4) : ret;
    ret = next_header(pb, next);
    if (ret > 0) {
        /* kept for the next call: seeking back to it can leave the buffer
         * of a seekable input */
        memcpy(tlv->peek, next, 4);
        tlv->peek_pos = pos + 4 + length;
    } else if (!ret) {
        if (avio_seek(pb, pos + 4, SEEK_SET) < 0)
            return AVERROR_EOF;
        if ((ret = ffio_ensure_seekback(pb, NEXT_PACKET_SPAN(length))) < 0 ||
            (ret = next_header_damaged(pb, length, next)) < 0)
            return ret;
        /* the next packet may start within this one; the sequence numbers
         * show what was lost */
        if (!ret)
            return search_from(s, pos + 4);
    } else if (ret != AVERROR_EOF) {
        return ret;
    }
    tlv->last_pos = pos + 4 + length;
    if (tlv->peek_pos < 0 && avio_seek(pb, tlv->last_pos, SEEK_SET) < 0)
        return AVERROR_EOF;

    switch (header[1]) {
    case TLV_IPV4_PACKET:
        ret = read_ip_packet(s, tlv->buf, length, 4, pos, flags);
        break;
    case TLV_IPV6_PACKET:
        ret = read_ip_packet(s, tlv->buf, length, 6, pos, flags);
        break;
    case TLV_COMPRESSED_IP_PACKET:
        ret = read_compressed_ip_packet(s, tlv->buf, length, pos, flags);
        break;
    default:                                          // null and transmission control
        ret = 0;
    }

    /* a malformed payload costs only its own TLV packet */
    if (ret == AVERROR_INVALIDDATA) {
        av_log(s, AV_LOG_DEBUG, "dropping a malformed TLV packet at %"PRId64"\n", pos);
        ret = 0;
    }
    return ret;
}

/** Return the next queued packet, reading TLV packets until one is complete. */
static int read_queued(AVFormatContext *s, AVPacket *pkt)
{
    TLVContext *tlv = s->priv_data;

    /* the input was moved: what is queued belongs to the old position */
    if (tlv->queue.head && avio_tell(s->pb) != tlv->queue_end)
        reset_flows(s, 1);

    while (!tlv->queue.head) {
        int ret;

        if (tlv->read_limit && next_pos(s) >= tlv->read_limit)
            return AVERROR_EOF;
        ret = read_tlv_packet(s, tlv->parse_flags);
        if (ret == AVERROR_EOF && !tlv->flushed) {
            tlv->flushed = 1;
            for (TLVFlow *flow = tlv->flows; flow; flow = flow->next)
                if ((ret = ff_mmtp_flush(flow->mmtp)) < 0)
                    return ret;
            continue;
        }
        if (ret < 0 && ret != FFERROR_REDO)
            return ret;
    }
    tlv->queue_end = avio_tell(s->pb);
    return ff_packet_list_get(&tlv->queue, pkt);
}

/**
 * Make the timestamp of pkt, a time since the Unix epoch, the time origin of
 * the output.
 */
static void set_origin(AVFormatContext *s, const AVPacket *pkt)
{
    TLVContext *tlv = s->priv_data;

    tlv->first_pts = av_rescale_q(pkt->pts, s->streams[pkt->stream_index]->time_base,
                                  AV_TIME_BASE_Q);
    s->start_time_realtime = tlv->first_pts;
}

/**
 * Read a packet and take the time origin from the first timed one, so that
 * the absolute MMT times start near zero. Subtitles can be timed long before
 * the media: those read before audio or video are held back, and give the
 * origin only when MAX_HELD are held or the input ends.
 */
static int read_timed(AVFormatContext *s, AVPacket *pkt)
{
    TLVContext *tlv = s->priv_data;
    int         ret;

    for (;;) {
        if (tlv->held.head && tlv->first_pts != AV_NOPTS_VALUE) {
            tlv->nb_held--;
            return ff_packet_list_get(&tlv->held, pkt);
        }
        ret = read_queued(s, pkt);
        /* only subtitles were timed; the scan limit at open is no end */
        if (ret == AVERROR_EOF && tlv->held.head &&
            !(tlv->read_limit && next_pos(s) >= tlv->read_limit)) {
            set_origin(s, &tlv->held.head->pkt);
            continue;
        }
        if (ret < 0 || tlv->first_pts != AV_NOPTS_VALUE || pkt->pts == AV_NOPTS_VALUE)
            return ret;
        if (s->streams[pkt->stream_index]->codecpar->codec_type !=
            AVMEDIA_TYPE_SUBTITLE) {
            set_origin(s, pkt);
            return 0;
        }
        if ((ret = ff_packet_list_put(&tlv->held, pkt, NULL, 0)) < 0) {
            av_packet_unref(pkt);
            return ret;
        }
        if (++tlv->nb_held >= MAX_HELD)
            set_origin(s, &tlv->held.head->pkt);
    }
}

/** Read a packet and count its timestamps from the time origin. */
static int mmttlv_read_packet(AVFormatContext *s, AVPacket *pkt)
{
    TLVContext *tlv = s->priv_data;
    int         ret = read_timed(s, pkt);

    if (ret < 0)
        return ret;
    if (tlv->first_pts != AV_NOPTS_VALUE) {
        AVRational tb     = s->streams[pkt->stream_index]->time_base;
        int64_t    offset = av_rescale_q(tlv->first_pts, AV_TIME_BASE_Q, tb);

        /* a crafted timescale can put the difference out of range */
        if (pkt->pts != AV_NOPTS_VALUE)
            pkt->pts = av_sat_sub64(pkt->pts, offset);
        if (pkt->dts != AV_NOPTS_VALUE)
            pkt->dts = av_sat_sub64(pkt->dts, offset);
    }
    return 0;
}

/** Call ff_mmtp_set_reference_time() for every flow. */
static void set_reference_time(AVFormatContext *s, int64_t time)
{
    TLVContext *tlv = s->priv_data;

    for (TLVFlow *flow = tlv->flows; flow; flow = flow->next)
        ff_mmtp_set_reference_time(flow->mmtp, time);
}

/**
 * Read from pos to the end of the file for the durations: an audio or video
 * stream gets the distance from its first timestamp to its latest one. No
 * streams are created.
 *
 * @param pos_limit   the size of the file
 * @param first       the first timestamp of each stream, nb_first entries
 * @param[in,out] sub the latest subtitle timestamp, which may be far from
 *                    the media
 * @return the latest audio or video timestamp, or AV_NOPTS_VALUE; both are
 *         in AV_TIME_BASE units, counted from the time origin
 */
static int64_t scan_end_time(AVFormatContext *s, int64_t pos, int64_t pos_limit,
                             const int64_t *first, int nb_first, int64_t *sub)
{
    TLVContext *tlv   = s->priv_data;
    AVPacket   *pkt   = av_packet_alloc();
    int64_t     end   = AV_NOPTS_VALUE;
    int         flags = tlv->parse_flags;

    if (!pkt || avio_seek(s->pb, pos, SEEK_SET) < 0) {
        av_packet_free(&pkt);
        return AV_NOPTS_VALUE;
    }
    tlv->last_pos    = -1;
    tlv->resync_size = MAX_RESYNC;
    tlv->parse_flags = flags | MMTP_PARSE_SCAN;
    reset_flows(s, 0);
    set_reference_time(s, AV_NOPTS_VALUE);

    /* through the end of the file, where the last access units come out; a
     * file that is growing is read up to the size it had */
    while (next_pos(s) <= pos_limit) {
        int ret = mmttlv_read_packet(s, pkt);

        if (ret == AVERROR_INVALIDDATA)
            continue;
        if (ret < 0)
            break;
        if (tlv->last_pos > pos_limit) {
            av_packet_unref(pkt);
            break;
        }
        if (pkt->pts != AV_NOPTS_VALUE) {
            AVStream *st = s->streams[pkt->stream_index];
            int       i  = pkt->stream_index;
            int64_t   ts = av_rescale_q(pkt->pts, st->time_base, AV_TIME_BASE_Q);

            if (st->codecpar->codec_type == AVMEDIA_TYPE_SUBTITLE) {
                *sub = FFMAX(*sub, ts);
            } else {
                end = FFMAX(end, ts);   // AV_NOPTS_VALUE is the least value
                if (i < nb_first && first[i] != AV_NOPTS_VALUE &&
                    pkt->pts > first[i])
                    st->duration = FFMAX(st->duration,
                                         av_sat_sub64(pkt->pts, first[i]));
            }
        }
        av_packet_unref(pkt);
    }
    av_packet_free(&pkt);
    tlv->resync_size = RESYNC_WINDOW;
    tlv->parse_flags = flags;
    return end;
}

/**
 * A seekable input is read in up to three passes and rewound: for the
 * signalling of the flows that start within probesize, for the time origin
 * and the first timestamp of each stream, and near its end for the
 * durations. On other inputs the streams appear as they are read.
 */
static int mmttlv_read_header(AVFormatContext *s)
{
    TLVContext *tlv   = s->priv_data;
    int64_t     allow = s->probesize, file_size, start = avio_tell(s->pb), pos;
    int64_t    *first = NULL;
    AVPacket   *pkt;
    int         nb_first, left = 0, ret;

    tlv->last_pos     = -1;
    tlv->peek_pos     = -1;
    tlv->resync_from  = -1;
    tlv->resync_size  = RESYNC_WINDOW;
    tlv->first_pts    = AV_NOPTS_VALUE;
    s->ctx_flags     |= AVFMTCTX_NOHEADER;

    if (!(s->pb->seekable & AVIO_SEEKABLE_NORMAL))
        return 0;

    /* find the streams from the signalling, of every flow that starts
     * within probesize */
    while (allow > 0) {
        int64_t cur = next_pos(s);

        ret = read_tlv_packet(s, MMTP_PARSE_SIGNALLING_ONLY);
        if (ret == AVERROR_EOF)
            break;
        if (ret < 0 && ret != FFERROR_REDO)
            return ret;
        allow -= next_pos(s) - cur;
    }
    if (!s->nb_streams)
        goto rewind;

    /* within probesize: scrambled media yields no packets at all */
    if ((pos = avio_seek(s->pb, start, SEEK_SET)) < 0)
        return pos;
    tlv->last_pos = -1;
    reset_flows(s, 0);
    /* the pass above left the time of where it ended as the reference */
    set_reference_time(s, AV_NOPTS_VALUE);
    nb_first = s->nb_streams;
    pkt      = av_packet_alloc();
    first    = av_malloc_array(nb_first, sizeof(*first));
    if (!pkt || !first) {
        av_packet_free(&pkt);
        av_free(first);
        return AVERROR(ENOMEM);
    }
    /* the first timestamp of each stream: AV_NOPTS_VALUE until its first
     * packet, INT64_MAX if that one has none */
    for (int i = 0; i < nb_first; i++) {
        first[i] = AV_NOPTS_VALUE;
        left    += s->streams[i]->codecpar->codec_type != AVMEDIA_TYPE_SUBTITLE;
    }
    tlv->read_limit = av_sat_add64(start, s->probesize);
    while (tlv->first_pts == AV_NOPTS_VALUE || left > 0) {
        int i;

        ret = mmttlv_read_packet(s, pkt);
        if (ret == AVERROR_INVALIDDATA)
            continue;
        if (ret < 0)
            break;
        i = pkt->stream_index;
        if (i < nb_first && first[i] == AV_NOPTS_VALUE) {
            first[i] = pkt->pts != AV_NOPTS_VALUE ? pkt->pts : INT64_MAX;
            left    -= s->streams[i]->codecpar->codec_type != AVMEDIA_TYPE_SUBTITLE;
        }
        av_packet_unref(pkt);
    }
    tlv->read_limit = 0;
    av_packet_free(&pkt);
    if (ret < 0 && ret != AVERROR_EOF) {
        av_free(first);
        return ret;
    }

    /* a short tail first, a longer one if it had no timestamp after the
     * origin */
    if (tlv->first_pts != AV_NOPTS_VALUE && (file_size = avio_size(s->pb)) > 0) {
        int64_t end = AV_NOPTS_VALUE, sub = AV_NOPTS_VALUE;
        int     known = 0;

        for (int64_t tail = TAIL_SCAN_MIN; tail <= TAIL_SCAN_MAX; tail *= 4) {
            end = scan_end_time(s, FFMAX(start, file_size - tail), file_size,
                                first, nb_first, &sub);
            if (end > 0 || tail >= file_size - start)
                break;
        }
        /* libavformat derives the duration of the file from those of the
         * streams; if no stream has one, count from the origin */
        for (int i = 0; i < nb_first; i++)
            known |= s->streams[i]->duration != AV_NOPTS_VALUE;
        if (end == AV_NOPTS_VALUE)
            end = sub;
        if (!known && end > 0)
            s->duration = end;
    }

rewind:
    av_free(first);
    if ((pos = avio_seek(s->pb, start, SEEK_SET)) < 0)
        return pos;
    tlv->last_pos = -1;
    reset_flows(s, 0);
    /* at the start of the input the reference time is the time origin */
    set_reference_time(s, tlv->first_pts);
    return 0;
}

static int mmttlv_read_close(AVFormatContext *s)
{
    TLVContext *tlv = s->priv_data;

    for (TLVFlow *flow = tlv->flows, *next; flow; flow = next) {
        next = flow->next;
        ff_mmtp_parse_close(&flow->mmtp);
        av_free(flow);
    }
    tlv->flows = NULL;
    ff_packet_list_free(&tlv->queue);
    ff_packet_list_free(&tlv->held);
    av_freep(&tlv->buf);
    return 0;
}

/**
 * Whether a parser dropped an access unit of the stream at or after pos for
 * want of timestamps.
 */
static int untimed_from(AVFormatContext *s, int stream_index, int64_t pos)
{
    TLVContext *tlv = s->priv_data;

    for (TLVFlow *flow = tlv->flows; flow; flow = flow->next)
        if (ff_mmtp_untimed_pos(flow->mmtp, stream_index) >= pos)
            return 1;
    return 0;
}

/**
 * Get the DTS of the first access unit that a read from *pos returns with
 * one, the first of an MPU.
 *
 * The timestamps of what follows *pos may have been sent in front of it. The
 * input in front of *pos is then read for them, from further back each time,
 * and the read from *pos is done again. A search needs that only at the end
 * of the input, as a later unit serves it as well.
 *
 * @param[in,out] pos the position to search from; set to that of the access
 *                    unit found
 * @param pos_limit   the position from which no further packet is read
 * @param exact       nonzero if the unit at *pos itself is wanted; the first
 *                    read then keeps the reference time the caller set
 * @return the DTS, or AV_NOPTS_VALUE if none was found
 */
static int64_t read_timestamp(AVFormatContext *s, int stream_index,
                              int64_t *pos, int64_t pos_limit, int exact)
{
    TLVContext *tlv   = s->priv_data;
    AVPacket   *pkt   = av_packet_alloc();
    int64_t     first = ffformatcontext(s)->data_offset;
    int64_t     ts    = AV_NOPTS_VALUE;
    int         flags = tlv->parse_flags;

    if (!pkt)
        return AV_NOPTS_VALUE;
    tlv->resync_size = MAX_RESYNC;
    /* like the duration scan, the search must not change the stream set */
    tlv->parse_flags = flags | MMTP_PARSE_SCAN;

    for (int64_t back = 0; ts == AV_NOPTS_VALUE && back <= MAX_SEARCH_BACK;
         back = back ? 2 * back : SEARCH_BACK) {
        int64_t from = FFMAX(*pos - back, first);
        int     ret  = 0, untimed = 0;

        if (avio_seek(s->pb, from, SEEK_SET) < 0)
            break;
        tlv->last_pos = -1;
        reset_flows(s, 1);
        /* at the start of the input a read has the time origin for a
         * reference */
        if (back || !exact)
            set_reference_time(s, from <= first ? tlv->first_pts : AV_NOPTS_VALUE);

        if (back) {
            while (next_pos(s) < *pos) {
                ret = mmttlv_read_packet(s, pkt);
                if (ret < 0 && ret != AVERROR_INVALIDDATA)
                    break;
                av_packet_unref(pkt);
            }
            /* what was read stays known; the units start at *pos, as after
             * a seek to it */
            if (avio_seek(s->pb, *pos, SEEK_SET) < 0)
                break;
            tlv->last_pos = -1;
            reset_flows(s, 1);
        }

        while (next_pos(s) < pos_limit && !((back || exact) && untimed)) {
            ret = mmttlv_read_packet(s, pkt);
            if (ret == AVERROR_INVALIDDATA)
                continue;
            if (ret < 0)
                break;
            if (pkt->pos >= *pos &&
                (stream_index < 0 || pkt->stream_index == stream_index)) {
                if (pkt->dts != AV_NOPTS_VALUE && !(exact && pkt->pos > *pos)) {
                    *pos = pkt->pos;
                    ts   = pkt->dts;
                    av_packet_unref(pkt);
                    break;
                }
                untimed = 1;
            }
            av_packet_unref(pkt);
            untimed |= untimed_from(s, stream_index, *pos);
        }
        untimed |= untimed_from(s, stream_index, *pos);
        if (!untimed)
            break;
        /* a search reads back only at the end of the input */
        if (!back && !exact && ret != AVERROR_EOF &&
            next_pos(s) < avio_size(s->pb))
            break;
        /* nothing precedes the start of the input, but the first read may
         * have met the timestamps after the unit */
        if (back && from <= first)
            break;
    }
    av_packet_free(&pkt);
    tlv->resync_size = RESYNC_WINDOW;
    tlv->parse_flags = flags;
    return ts;
}

/** Get the DTS of an access unit for ff_seek_frame_binary(). */
static int64_t mmttlv_read_timestamp(AVFormatContext *s, int stream_index,
                                     int64_t *pos, int64_t pos_limit)
{
    return read_timestamp(s, stream_index, pos, pos_limit, 0);
}

/**
 * The time a DTS of a stream stands for, for set_reference_time().
 *
 * @return the time, or AV_NOPTS_VALUE if it is not known
 */
static int64_t reference_time(const TLVContext *tlv, const AVStream *st,
                              int64_t dts)
{
    if (tlv->first_pts == AV_NOPTS_VALUE || dts == AV_NOPTS_VALUE)
        return AV_NOPTS_VALUE;
    return av_sat_add64(tlv->first_pts,
                        av_rescale_q(dts, st->time_base, AV_TIME_BASE_Q));
}

/**
 * Seek with ff_seek_frame_binary() and tell the parsers the time it landed
 * on.
 */
static int mmttlv_read_seek(AVFormatContext *s, int stream_index,
                            int64_t target_ts, int flags)
{
    TLVContext *tlv = s->priv_data;
    AVStream   *st  = s->streams[stream_index];
    int         ret = ff_seek_frame_binary(s, stream_index, target_ts, flags);
    int64_t     pos = avio_tell(s->pb);
    int64_t     dts = ret < 0 ? AV_NOPTS_VALUE : ffstream(st)->cur_dts;
    int64_t     ret64;

    /* the time the search landed on, if it did */
    set_reference_time(s, reference_time(tlv, st, dts));
    if (ret < 0)
        return ret;
    /* Later probes of the search may have pushed the timestamps of the unit
     * it landed on out of the parsers' caches: read it again, with what
     * precedes it if needed. */
    if (read_timestamp(s, stream_index, &(int64_t){ pos },
                       INT64_MAX, 1) == AV_NOPTS_VALUE) {
        /* damaged input: land on the first unit a read from there returns */
        dts = read_timestamp(s, stream_index, &pos, INT64_MAX, 0);
        if (dts == AV_NOPTS_VALUE)
            return AVERROR_INVALIDDATA;
        avpriv_update_cur_dts(s, st, dts);
    }
    ret64 = avio_seek(s->pb, pos, SEEK_SET);
    if (ret64 < 0)
        return ret64;
    set_reference_time(s, reference_time(tlv, st, dts));
    /* the caller reads from there, as after any move of the input */
    tlv->last_pos     = -1;
    tlv->resync_size  = MAX_RESYNC;
    tlv->resync_fails = 0;
    reset_flows(s, 1);
    return 0;
}

const FFInputFormat ff_mmttlv_demuxer = {
    .p.name         = "mmttlv",
    .p.long_name    = NULL_IF_CONFIG_SMALL("MMT/TLV (MPEG Media Transport over ITU-R BT.1869 TLV)"),
    .p.flags        = AVFMT_SHOW_IDS | AVFMT_NOBINSEARCH | AVFMT_NOGENSEARCH,
    .priv_data_size = sizeof(TLVContext),
    .flags_internal = FF_INFMT_FLAG_INIT_CLEANUP,
    .read_probe     = mmttlv_probe,
    .read_header    = mmttlv_read_header,
    .read_packet    = mmttlv_read_packet,
    .read_close     = mmttlv_read_close,
    .read_timestamp = mmttlv_read_timestamp,
    .read_seek      = mmttlv_read_seek,
};
