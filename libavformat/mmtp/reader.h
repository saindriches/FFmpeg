/*
 * MPEG Media Transport Protocol (MMTP) parser, shared internals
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

#ifndef AVFORMAT_MMTP_READER_H
#define AVFORMAT_MMTP_READER_H

#include <limits.h>
#include <stdint.h>

#include "libavcodec/bytestream.h"
#include "libavformat/avformat.h"
#include "libavformat/internal.h"
#include "libavformat/mmtp.h"
#include "libavformat/packet_internal.h"

/**
 * What an MMTP flow carries on top of ISO/IEC 23008-1: private message ids,
 * table ids and descriptor tags, and some syntax (asset_id_length in the MPT).
 */
enum MMTPFlavor {
    MMTP_FLAVOR_UNKNOWN, ///< not known yet: such a flow has no streams
    MMTP_FLAVOR_ARIB,    ///< ARIB STD-B60
};

/** AUs a stream may hold back for MPU timestamps (an MPU times at most 255) */
#define MMTP_MAX_AU                    0x100
/** Packages of one flow that get a program, a bound for damaged input */
#define MMTP_MAX_PACKAGES              8
/** AU index for a packet timed with the MPU presentation time as such */
#define MMTP_AU_MPU_TIME               INT_MAX

/** The presentation time of one MPU, from an MPU timestamp descriptor. */
typedef struct MMTPTimestamp {
    uint32_t seq_num;           ///< MPU sequence number
    int64_t  presentation_time; ///< microseconds since the Unix epoch
} MMTPTimestamp;

/** The timing of one access unit, in units of the stream time base. */
typedef struct MMTPAUTiming {
    uint16_t dts_pts_offset; ///< its PTS minus its DTS
    uint16_t pts_offset;     ///< how long it is shown, taken as the DTS interval
} MMTPAUTiming;

/** AU timing of one MPU, from an MPU extended timestamp descriptor. */
typedef struct MMTPExtTimestamp {
    uint32_t      seq_num;      ///< MPU sequence number
    /** the MPU presentation time minus the DTS of its first AU */
    uint16_t      decoding_time_offset;
    uint8_t       num_of_au;    ///< AUs the descriptor lists
    uint8_t       au_timing;    ///< 0 if only the first AU can be timed
    MMTPAUTiming *au;           ///< num_of_au entries
    unsigned      au_alloc;     ///< allocated size of au, for av_fast_malloc()
} MMTPExtTimestamp;

/** One asset of a flow, with the state of its reassembly and timing. */
typedef struct MMTPStream {
    AVStream *st;               ///< its stream
    uint16_t  packet_id;        ///< the packet_id that carries it
    int       supported;        ///< media is emitted for this asset

    int               nb_timestamps;     ///< entries in timestamps
    MMTPTimestamp    *timestamps;        ///< cached MPU timestamp descriptors
    int               nb_ext_timestamps; ///< entries in ext_timestamps
    MMTPExtTimestamp *ext_timestamps;    ///< cached extended descriptors

    uint32_t mpu_seq;          ///< MPU the packets being read belong to
    int      au_count;         ///< AUs started in it
    int      started_mpu;      ///< video: a NAL unit of this MPU has been read
    int      in_sample;        ///< video: state of hevc_starts_au()

    /* video access unit being assembled from its NAL units, straight from
     * the MFUs; the buffer becomes the packet's */
    uint8_t *au;               ///< with AV_INPUT_BUFFER_PADDING_SIZE more allocated
    int      au_size, au_cap;  ///< bytes used and allocated
    int      nal_open;         ///< a fragmented NAL unit is being received
    int      nal_start;        ///< its offset in au
    uint32_t nal_size;         ///< its size
    int      nal_prev_vcl;     ///< au_vcl before it
    int      au_open;          ///< an AU is being assembled
    int      au_vcl;           ///< the AU holds a slice
    int      au_index;         ///< decoding order index of the AU in its MPU

    int      au_index_lost;    ///< a loss in this MPU, AU indices may be off
    int      au_untimed;       ///< the AU being assembled gets no timestamps
    int      was_timed;        ///< a timed AU was queued; a reset for a seek keeps it
    PacketList held;           ///< AUs waiting for the timestamp of their MPU, each
                               ///< with its AU index in pts and its MPU in dts
    int      nb_held;          ///< packets in held, at most MMTP_MAX_AU
    int      held_base;        ///< those of them from MPUs before the current one
    int64_t  au_pos;           ///< position of the AU being assembled
    int64_t  pos;              ///< position of the data unit being read
    int64_t  untimed_pos;      ///< see ff_mmtp_untimed_pos()

    int      ttml_tmd;         ///< ARIB time control mode, -1 if unknown
    int      ttml_compressed;  ///< ARIB compression type, nonzero if compressed
    int64_t  ttml_reference;   ///< ARIB reference start time in microseconds
                               ///< since the Unix epoch, or AV_NOPTS_VALUE

    struct MMTPStream *next;   ///< next stream of the flow
} MMTPStream;

/** A package of a flow that has a program. */
typedef struct MMTPPackage {
    int        service_id;     ///< from the MMT_package_id, -1 if it has none
    AVProgram *program;        ///< the program of its assets
} MMTPPackage;

struct MMTPContext {
    AVFormatContext *s;         ///< the demuxer context
    int              flow_id;   ///< as given to ff_mmtp_parse_open()
    MMTPPackage      packages[MMTP_MAX_PACKAGES]; ///< in the order found
    int              nb_packages;        ///< entries in packages
    int              warned_packages;    ///< their limit was reported
    PacketList      *queue;     ///< where completed packets go
    AVPacket        *pkt;       ///< scratch packet

    enum MMTPFlavor  flavor;             ///< set by ff_mmtp_set_flavor()
    struct FragmentAssembler *assembler; ///< one per packet_id that needs it
    MMTPStream      *streams;            ///< the assets of the flow
    int              nb_signalling_assemblers; ///< for signalling packet_ids
    int              warned_scrambled;   ///< scrambled media was reported
    int              warned_version1;    ///< MMTP version 1 was reported
    int              warned_assemblers;  ///< the assembler limit was reported
    int64_t          ref_time;           ///< see ff_mmtp_set_reference_time()

    /* valid for the duration of one ff_mmtp_parse_packet() call */
    uint16_t current_pid;      ///< packet_id of the packet
    uint8_t  is_rap;           ///< its RAP flag
    uint32_t timestamp;        ///< delivery time, a short-format NTP timestamp
    int64_t  pos;              ///< position of its carrier packet
    int      parse_flags;      ///< MMTP_PARSE_*
};

/** Latch the flavor of a flow on its first decisive evidence. */
void ff_mmtp_set_flavor(MMTPContext *ctx, enum MMTPFlavor flavor);

/**
 * Skip one descriptor using the length width of its tag. A tag of unknown
 * width ends the descriptor loop: the rest of gbc is skipped.
 *
 * @return 0, or AVERROR_INVALIDDATA if the descriptor does not fit in gbc
 */
int ff_mmtp_skip_descriptor(MMTPContext *ctx, GetByteContext *gbc);

/**
 * Find the program of a package of the flow by its service_id.
 * @return the program, or NULL if no MPT of the flow has made one for it
 */
AVProgram *ff_mmtp_find_program(MMTPContext *ctx, int service_id);

/** Set the codec of an asset, and with it whether its media is read. */
void ff_mmtp_set_codec(MMTPStream *ms, enum AVMediaType type, enum AVCodecID id);

/**
 * Find the cache slot for an MPU in an array of timestamp descriptor
 * entries, each starting with its uint32_t MPU sequence number: the entry
 * holding mpu_seq, else a new zeroed one, else the entry announced longest
 * ago that is not that of current, the MPU being read. It becomes the last
 * of the array.
 *
 * @param array pointer to the pointer to the entries, of whatever type
 * @return the entry, or NULL on allocation failure
 */
void *ff_mmtp_timestamp_slot(void *array, int *nb, size_t elem_size,
                             uint32_t mpu_seq, uint32_t current);

/**
 * Convert a 64-bit NTP timestamp to microseconds since the Unix epoch. Its
 * seconds wrap in 2036: as in RFC 4330, a value with the top bit clear is
 * a time after that.
 */
static inline int64_t ff_mmtp_ntp_time(uint64_t ntp)
{
    int64_t time = ff_parse_ntp_time(ntp) - NTP_OFFSET_US;

    return ntp >> 63 ? time : time + (INT64_C(1000000) << 32);
}

/**
 * Delivery time of the packet being parsed, in the stream time base,
 * completed against MMTPContext.ref_time.
 *
 * @return the time, or AV_NOPTS_VALUE as long as there is no reference
 */
int64_t ff_mmtp_delivery_time(const MMTPContext *ctx, const MMTPStream *ms);

/**
 * Queue a packet holding size bytes of gbc, timestamped with pts/dts.
 *
 * @return 0 on success, a negative error code on failure
 */
int ff_mmtp_queue_packet(MMTPContext *ctx, MMTPStream *ms,
                         GetByteContext *gbc, int size,
                         int64_t pts, int64_t dts);

/**
 * Queue a packet holding size bytes of gbc as access unit au of the current
 * MPU. It is held while the timestamps of the MPU are not known.
 *
 * @param au decoding order index, -1 for no timestamps, or MMTP_AU_MPU_TIME
 * @return 0 on success, a negative error code on failure
 */
int ff_mmtp_queue_au(MMTPContext *ctx, MMTPStream *ms,
                     GetByteContext *gbc, int size, int au);

/* ARIB STD-B60, implemented in arib.c */

/** Parse an MPT asset descriptor in the ARIB private range (0x8000 and up). */
int ff_mmtp_arib_parse_asset_descriptor(MMTPContext *ctx, MMTPStream *ms,
                                        GetByteContext *gbc);

/**
 * Parse a signalling message in the ARIB private range (message_id 0x8000
 * and up).
 */
int ff_mmtp_arib_parse_message(MMTPContext *ctx, GetByteContext *gbc);

/**
 * Whether a multi-type header extension (extension_type 0x0000) marks the
 * payload as scrambled.
 */
int ff_mmtp_arib_is_scrambled(GetByteContext *gbc);

/** Parse an ARIB subtitle MFU and queue the TTML document it carries. */
int ff_mmtp_arib_parse_subtitle_mfu(MMTPContext *ctx, MMTPStream *ms,
                                    GetByteContext *gbc);

#endif /* AVFORMAT_MMTP_READER_H */
