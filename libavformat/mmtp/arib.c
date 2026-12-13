/*
 * MPEG Media Transport Protocol (MMTP) parser: ARIB STD-B60 signalling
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
#include "libavutil/crc.h"
#include "libavutil/dict.h"
#include "libavutil/intreadwrite.h"
#include "libavutil/mem.h"
#include "libavformat/avformat.h"
#include "libavformat/internal.h"
#include "reader.h"

/* message_id, ARIB STD-B60 Table 4-6 */
enum {
    M2_SECTION_MESSAGE_ID = 0x8000,
};

/* table_id, ARIB STD-B60 Table 4-8 */
enum {
    MH_EIT_PF_ACTUAL_TABLE_ID = 0x8B,
    MH_SDT_ACTUAL_TABLE_ID    = 0x9F,
};

/* descriptor_tag, ARIB STD-B60 Table 4-10 */
enum {
    VIDEO_COMPONENT_DESCRIPTOR        = 0x8010,
    MH_AUDIO_COMPONENT_DESCRIPTOR     = 0x8014,
    MH_SERVICE_DESCRIPTOR             = 0x8019,
    MH_DATA_COMPONENT_DESCRIPTOR      = 0x8020,
    MPU_EXTENDED_TIMESTAMP_DESCRIPTOR = 0x8026,
    MH_SHORT_EVENT_DESCRIPTOR         = 0xF001,
};

/* time control modes (TMD), ARIB STD-B60 Table 9-7 */
enum {
    TMD_REFERENCE_START_TIME = 0x2,
    TMD_MPU_TIMESTAMP_ORIGIN = 0x3,
    TMD_MPU_TIMESTAMP        = 0x8,
};

/* stream_content (ARIB STD-B60 Table 7-57) and stream_type (ISO/IEC 13818-1)
 * of the MH-audio component descriptor */
enum {
    STREAM_CONTENT_AAC = 0x3,
    STREAM_CONTENT_ALS = 0x4,
    STREAM_TYPE_LATM   = 0x11,   // LATM/LOAS stream format
    STREAM_TYPE_RAW    = 0x1C,   // data stream format
};

/**
 * Split off the body of a descriptor with an 8-bit length.
 *
 * @param gbc       at the descriptor_tag; moved past the descriptor
 * @param[out] body the bytes that follow the descriptor_length
 */
static int descriptor_body(GetByteContext *gbc, GetByteContext *body)
{
    unsigned length;

    bytestream2_skipu(gbc, 2);
    length = bytestream2_get_byteu(gbc);
    if (bytestream2_get_bytes_left(gbc) < length)
        return AVERROR_INVALIDDATA;
    bytestream2_init(body, gbc->buffer, length);
    bytestream2_skipu(gbc, length);
    return 0;
}

/**
 * Set a metadata entry, or delete it when value is NULL.
 *
 * @param value with AV_DICT_DONT_STRDUP_VAL in flags it is taken over in all
 *              cases
 * @return 1 if the entry changed, 0 if not, or a negative error code
 */
static int update_metadata(AVDictionary **meta, const char *key, char *value,
                           int flags)
{
    const AVDictionaryEntry *cur = av_dict_get(*meta, key, NULL, 0);
    int                      ret;

    if (cur ? value && !strcmp(cur->value, value) : !value) {
        if (flags & AV_DICT_DONT_STRDUP_VAL)
            av_free(value);
        return 0;
    }
    ret = av_dict_set(meta, key, value, flags);
    return ret < 0 ? ret : 1;
}

/** Set the language of a stream from its ISO 639-2 code. */
static int set_language(AVStream *st, GetByteContext *gbc)
{
    char language[4];
    int  ret;

    if (bytestream2_get_bytes_left(gbc) < 3)
        return AVERROR_INVALIDDATA;
    bytestream2_get_bufferu(gbc, language, 3);
    language[3] = '\0';
    ret = update_metadata(&st->metadata, "language", language, 0);
    if (ret > 0)
        st->event_flags |= AVSTREAM_EVENT_FLAG_METADATA_UPDATED;
    return FFMIN(ret, 0);
}

/**
 * Parse a video component descriptor, ARIB STD-B60 Table 7-47: only the
 * language.
 */
static int parse_video_component_descriptor(MMTPStream *ms, GetByteContext *d)
{
    /* video_resolution .. video_transfer_characteristics, reserved */
    if (bytestream2_get_bytes_left(d) < 5)
        return AVERROR_INVALIDDATA;
    bytestream2_skipu(d, 5);
    return set_language(ms->st, d);
}

/** Parse an MH-audio component descriptor, ARIB STD-B60 Table 7-56. */
static int parse_mh_audio_component_descriptor(MMTPStream *ms, GetByteContext *d)
{
    AVStream *st = ms->st;
    unsigned  stream_content, stream_type, flags;
    char     *title = NULL;
    int       ret, text_length;

    if (bytestream2_get_bytes_left(d) < 10)
        return AVERROR_INVALIDDATA;
    stream_content = bytestream2_get_byteu(d) & 0xF;
    bytestream2_skipu(d, 3);                          // component_type, component_tag
    stream_type = bytestream2_get_byteu(d);
    bytestream2_skipu(d, 1);                          // simulcast_group_tag
    flags = bytestream2_get_byteu(d);
    /* a second language code follows with ES_multi_lingual_flag */
    if (bytestream2_get_bytes_left(d) < (flags & 0x80 ? 6 : 3))
        return AVERROR_INVALIDDATA;
    if ((ret = set_language(st, d)) < 0)
        return ret;
    if (flags & 0x80)
        bytestream2_skipu(d, 3);

    /* only LATM is read, see ff_mmtp_set_codec() */
    if (stream_content == STREAM_CONTENT_AAC && stream_type == STREAM_TYPE_LATM)
        ff_mmtp_set_codec(ms, AVMEDIA_TYPE_AUDIO, AV_CODEC_ID_AAC_LATM);
    else if (stream_content == STREAM_CONTENT_AAC &&
             stream_type == STREAM_TYPE_RAW)
        ff_mmtp_set_codec(ms, AVMEDIA_TYPE_AUDIO, AV_CODEC_ID_AAC);
    else if (stream_content == STREAM_CONTENT_ALS)
        ff_mmtp_set_codec(ms, AVMEDIA_TYPE_AUDIO, AV_CODEC_ID_MP4ALS);

    st->disposition &= ~AV_DISPOSITION_DEFAULT;
    if (flags & 0x40)                                 // main_component_flag
        st->disposition |= AV_DISPOSITION_DEFAULT;

    text_length = bytestream2_get_bytes_left(d);
    if (text_length > 0 && !(title = av_strndup(d->buffer, text_length)))
        return AVERROR(ENOMEM);
    /* the title can change from one event to the next */
    if ((ret = update_metadata(&st->metadata, "title", title,
                               AV_DICT_DONT_STRDUP_VAL)) > 0)
        st->event_flags |= AVSTREAM_EVENT_FLAG_METADATA_UPDATED;
    return FFMIN(ret, 0);
}

/** Parse an Additional_Arib_Subtitle_Info(), ARIB STD-B60 Table 9-3. */
static int parse_additional_arib_subtitle_info(MMTPContext *ctx, MMTPStream *ms,
                                               GetByteContext *d)
{
    unsigned flags, format;
    int      ret;

    if (bytestream2_get_bytes_left(d) < 8)
        return AVERROR_INVALIDDATA;
    bytestream2_skipu(d, 1);                          // subtitle_tag
    flags = bytestream2_get_byteu(d);                 // version and flags
    if (ctx->parse_flags & MMTP_PARSE_SCAN)
        bytestream2_skipu(d, 3);                      // a scan leaves the language alone
    else if ((ret = set_language(ms->st, d)) < 0)
        return ret;
    format       = bytestream2_get_byteu(d) >> 2 & 0xF;
    ms->ttml_tmd = bytestream2_get_byteu(d) >> 4;     // TMD, DMF
    /* resolution, compression_type: only 0 is plain XML, which is what
     * AV_CODEC_ID_TTML stands for */
    ms->ttml_compressed = bytestream2_get_byteu(d) & 0xF;
    if (flags & 0x08) {
        if (bytestream2_get_bytes_left(d) < 4)
            return AVERROR_INVALIDDATA;
        bytestream2_skipu(d, 4);                      // start_mpu_sequence_number
    }
    ms->ttml_reference = AV_NOPTS_VALUE;
    if (ms->ttml_tmd == TMD_REFERENCE_START_TIME) {
        uint64_t ntp;

        /* zero means that it is not known (RFC 4330), and a time before
         * 1970 is not that of a broadcast */
        if (bytestream2_get_bytes_left(d) < 9)
            return AVERROR_INVALIDDATA;
        ntp = bytestream2_get_be64u(d);
        bytestream2_skipu(d, 1);                      // its leap indicator
        if (ntp && ff_mmtp_ntp_time(ntp) >= 0)
            ms->ttml_reference = ff_mmtp_ntp_time(ntp);
    }
    if (!(ctx->parse_flags & MMTP_PARSE_SCAN)) {
        AVDictionary *tmp       = NULL;
        char         *reference = NULL;

        if (ms->ttml_reference != AV_NOPTS_VALUE) {
            ret = ff_dict_set_timestamp(&tmp, "reference_start_time",
                                        ms->ttml_reference);
            if (ret < 0)
                return ret;
            reference = av_dict_get(tmp, "reference_start_time", NULL, 0)->value;
        }
        ret = update_metadata(&ms->st->metadata, "reference_start_time",
                              reference, 0);
        av_dict_free(&tmp);
        if (ret < 0)
            return ret;
        if (ret > 0)
            ms->st->event_flags |= AVSTREAM_EVENT_FLAG_METADATA_UPDATED;
    }

    if (format == 0 && !ms->ttml_compressed)
        ff_mmtp_set_codec(ms, AVMEDIA_TYPE_SUBTITLE, AV_CODEC_ID_TTML);
    return 0;
}

/** Parse an MH-data component descriptor, ARIB STD-B60 Table 7-73. */
static int parse_mh_data_component_descriptor(MMTPContext *ctx, MMTPStream *ms,
                                              GetByteContext *d)
{
    if (bytestream2_get_bytes_left(d) < 2)
        return AVERROR_INVALIDDATA;
    if (bytestream2_get_be16u(d) == 0x0020)           // data_component_id: subtitles
        return parse_additional_arib_subtitle_info(ctx, ms, d);
    return 0;
}

/** Parse an MPU extended timestamp descriptor, ARIB STD-B60 Table 7-82. */
static int parse_mpu_extended_timestamp_descriptor(MMTPStream *ms, GetByteContext *d)
{
    unsigned pts_offset_type, default_pts_offset = 0;
    unsigned flags;

    if (bytestream2_get_bytes_left(d) < 1)
        return AVERROR_INVALIDDATA;
    flags           = bytestream2_get_byteu(d);
    pts_offset_type = flags >> 1 & 3;
    if (flags & 1) {
        uint32_t timescale;

        if (bytestream2_get_bytes_left(d) < 4)
            return AVERROR_INVALIDDATA;
        timescale = bytestream2_get_be32u(d);
        if (!timescale || timescale > INT_MAX)
            return AVERROR_INVALIDDATA;
        if (ms->st->time_base.num != 1 || ms->st->time_base.den != timescale)
            avpriv_set_pts_info(ms->st, 64, 1, timescale);
    }
    if (pts_offset_type == 1) {
        if (bytestream2_get_bytes_left(d) < 2)
            return AVERROR_INVALIDDATA;
        default_pts_offset = bytestream2_get_be16u(d);
    }

    while (bytestream2_get_bytes_left(d) > 0) {
        MMTPExtTimestamp *ext;
        uint32_t          mpu_seq;
        uint16_t          decoding_time_offset;
        unsigned          num_of_au;

        if (bytestream2_get_bytes_left(d) < 8)
            return AVERROR_INVALIDDATA;
        mpu_seq = bytestream2_get_be32u(d);
        bytestream2_skipu(d, 1);                      // leap indicator
        decoding_time_offset = bytestream2_get_be16u(d);
        num_of_au            = bytestream2_get_byteu(d);
        if (bytestream2_get_bytes_left(d) < num_of_au * (pts_offset_type == 2 ? 4 : 2))
            return AVERROR_INVALIDDATA;

        ext = ff_mmtp_timestamp_slot(&ms->ext_timestamps,
                                     &ms->nb_ext_timestamps, sizeof(*ext),
                                     mpu_seq, ms->mpu_seq);
        if (!ext)
            return AVERROR(ENOMEM);
        av_fast_malloc(&ext->au, &ext->au_alloc, num_of_au * sizeof(*ext->au));
        if (!ext->au && num_of_au) {
            ext->num_of_au = 0;
            return AVERROR(ENOMEM);
        }
        ext->seq_num              = mpu_seq;
        ext->decoding_time_offset = decoding_time_offset;
        ext->num_of_au            = num_of_au;
        /* types 0 (an interval the descriptor does not give) and 3 (not
         * defined) time the first AU only */
        ext->au_timing            = pts_offset_type == 1 || pts_offset_type == 2;
        for (unsigned i = 0; i < num_of_au; i++) {
            ext->au[i].dts_pts_offset = bytestream2_get_be16u(d);
            ext->au[i].pts_offset     = pts_offset_type == 2 ?
                                        bytestream2_get_be16u(d) :
                                        default_pts_offset;
        }
    }
    return 0;
}

int ff_mmtp_arib_parse_asset_descriptor(MMTPContext *ctx, MMTPStream *ms,
                                        GetByteContext *gbc)
{
    GetByteContext d;
    unsigned       tag = bytestream2_peek_be16u(gbc);
    int            ret;

    switch (tag) {
    case VIDEO_COMPONENT_DESCRIPTOR:
    case MH_AUDIO_COMPONENT_DESCRIPTOR:
        /* they describe the stream, which a scan is not to change */
        if (ctx->parse_flags & MMTP_PARSE_SCAN)
            return ff_mmtp_skip_descriptor(ctx, gbc);
        break;
    case MH_DATA_COMPONENT_DESCRIPTOR:
    case MPU_EXTENDED_TIMESTAMP_DESCRIPTOR:
        break;
    default:
        return ff_mmtp_skip_descriptor(ctx, gbc);
    }
    if ((ret = descriptor_body(gbc, &d)) < 0)
        return ret;

    switch (tag) {
    case VIDEO_COMPONENT_DESCRIPTOR:
        return parse_video_component_descriptor(ms, &d);
    case MH_AUDIO_COMPONENT_DESCRIPTOR:
        return parse_mh_audio_component_descriptor(ms, &d);
    case MH_DATA_COMPONENT_DESCRIPTOR:
        return parse_mh_data_component_descriptor(ctx, ms, &d);
    default:
        return parse_mpu_extended_timestamp_descriptor(ms, &d);
    }
}

/**
 * Find the program of a service, to set its metadata.
 *
 * @param scan whether a scan for timestamps may set this metadata too
 * @return the program, or NULL if there is none or a scan is to leave it alone
 */
static AVProgram *metadata_program(MMTPContext *ctx, int service_id, int scan)
{
    if (ctx->parse_flags & MMTP_PARSE_SCAN && !scan)
        return NULL;
    return ff_mmtp_find_program(ctx, service_id);
}

/**
 * Parse an MH-short event descriptor, ARIB STD-B60 Table 7-45: the language,
 * name and text of the event, as program metadata.
 */
static int parse_mh_short_event_descriptor(MMTPContext *ctx, AVProgram *program,
                                           GetByteContext *gbc)
{
    AVDictionary **meta = &program->metadata;
    GetByteContext d;
    char           language[4];
    char          *name, *text;
    unsigned       length;
    int            ret, changed;

    bytestream2_skipu(gbc, 2);
    length = bytestream2_get_be16u(gbc);
    if (bytestream2_get_bytes_left(gbc) < length)
        return AVERROR_INVALIDDATA;
    bytestream2_init(&d, gbc->buffer, length);
    bytestream2_skipu(gbc, length);

    if (bytestream2_get_bytes_left(&d) < 4)
        return AVERROR_INVALIDDATA;
    bytestream2_get_bufferu(&d, language, 3);
    language[3] = '\0';
    length = bytestream2_get_byteu(&d);
    if (bytestream2_get_bytes_left(&d) < length + 2)
        return AVERROR_INVALIDDATA;
    name = av_strndup(d.buffer, length);
    bytestream2_skipu(&d, length);
    length = bytestream2_get_be16u(&d);
    if (!name)
        return AVERROR(ENOMEM);
    if (bytestream2_get_bytes_left(&d) < length) {
        av_free(name);
        return AVERROR_INVALIDDATA;
    }
    text = av_strndup(d.buffer, length);
    if (!text) {
        av_free(name);
        return AVERROR(ENOMEM);
    }

    /* the present event is replaced when it ends */
    if ((ret = update_metadata(meta, "language", language, 0)) < 0) {
        av_free(name);
        av_free(text);
        return ret;
    }
    changed = ret;
    if ((ret = update_metadata(meta, "title", name, AV_DICT_DONT_STRDUP_VAL)) < 0) {
        av_free(text);
        return ret;
    }
    changed |= ret;
    if ((ret = update_metadata(meta, "description", text, AV_DICT_DONT_STRDUP_VAL)) < 0)
        return ret;
    if (changed | ret)
        ctx->s->event_flags |= AVFMT_EVENT_FLAG_METADATA_UPDATED;
    return 0;
}

/**
 * Parse an MH-EIT, ARIB STD-B60 Table 7-18: the present event of a service of
 * this flow gives its program the language, title and description.
 */
static int parse_mh_eit(MMTPContext *ctx, GetByteContext *gbc)
{
    AVProgram *program;
    unsigned   service_id, flags, section_number;

    if (bytestream2_get_bytes_left(gbc) < 11)
        return AVERROR_INVALIDDATA;
    service_id     = bytestream2_get_be16u(gbc);
    flags          = bytestream2_get_byteu(gbc);      // version, current_next_indicator
    section_number = bytestream2_get_byteu(gbc);
    /* last_section_number .. last_table_id */
    bytestream2_skipu(gbc, 7);
    /* the event is that of the place read, which a scan is away from */
    if (section_number != 0 || !(flags & 1) ||
        !(program = metadata_program(ctx, service_id, 0)))
        return 0;

    while (bytestream2_get_bytes_left(gbc) > 0) {
        GetByteContext d;
        unsigned       length;

        /* event_id, start_time, duration, running_status .. loop length */
        if (bytestream2_get_bytes_left(gbc) < 12)
            return AVERROR_INVALIDDATA;
        bytestream2_skipu(gbc, 10);
        length = bytestream2_get_be16u(gbc) & 0xFFF;
        if (bytestream2_get_bytes_left(gbc) < length)
            return AVERROR_INVALIDDATA;
        bytestream2_init(&d, gbc->buffer, length);
        bytestream2_skipu(gbc, length);

        while (bytestream2_get_bytes_left(&d) > 0) {
            int ret;

            if (bytestream2_get_bytes_left(&d) < 4)
                return AVERROR_INVALIDDATA;
            if (bytestream2_peek_be16u(&d) == MH_SHORT_EVENT_DESCRIPTOR)
                ret = parse_mh_short_event_descriptor(ctx, program, &d);
            else
                ret = ff_mmtp_skip_descriptor(ctx, &d);
            if (ret < 0)
                return ret;
        }
    }
    return 0;
}

/**
 * Parse an MH-service descriptor, ARIB STD-B60 Table 7-69: the provider and
 * the name of the service, as the program metadata MPEG-TS has for them.
 */
static int parse_mh_service_descriptor(MMTPContext *ctx, AVProgram *program,
                                       GetByteContext *gbc)
{
    static const char *const keys[] = { "service_provider", "service_name" };
    GetByteContext d;
    const uint8_t *text[FF_ARRAY_ELEMS(keys)];
    unsigned       length[FF_ARRAY_ELEMS(keys)];
    int            ret;

    if ((ret = descriptor_body(gbc, &d)) < 0)
        return ret;

    bytestream2_skip(&d, 1);                          // service_type
    /* read both names before setting either */
    for (int i = 0; i < FF_ARRAY_ELEMS(keys); i++) {
        if (bytestream2_get_bytes_left(&d) < 1)
            return AVERROR_INVALIDDATA;
        length[i] = bytestream2_get_byteu(&d);
        if (bytestream2_get_bytes_left(&d) < length[i])
            return AVERROR_INVALIDDATA;
        text[i] = d.buffer;
        bytestream2_skipu(&d, length[i]);
    }
    for (int i = 0; i < FF_ARRAY_ELEMS(keys); i++) {
        char *value = NULL;

        if (length[i]) {
            value = av_strndup(text[i], length[i]);
            if (!value)
                return AVERROR(ENOMEM);
        }
        ret = update_metadata(&program->metadata, keys[i], value,
                              AV_DICT_DONT_STRDUP_VAL);
        if (ret < 0)
            return ret;
        if (ret > 0)
            ctx->s->event_flags |= AVFMT_EVENT_FLAG_METADATA_UPDATED;
    }
    return 0;
}

/**
 * Parse an MH-SDT, ARIB STD-B60 Table 7-23, of this TLV stream: the entries
 * of the services of this flow.
 */
static int parse_mh_sdt(MMTPContext *ctx, GetByteContext *gbc)
{
    if (bytestream2_get_bytes_left(gbc) < 8)
        return AVERROR_INVALIDDATA;
    bytestream2_skipu(gbc, 2);                        // tlv_stream_id
    if (!(bytestream2_get_byteu(gbc) & 1))            // current_next_indicator
        return 0;
    /* section_number .. reserved_future_use */
    bytestream2_skipu(gbc, 5);

    while (bytestream2_get_bytes_left(gbc) > 0) {
        AVProgram     *program;
        GetByteContext d;
        unsigned       service_id, length;

        /* service_id, EIT flags, running_status .. loop length */
        if (bytestream2_get_bytes_left(gbc) < 5)
            return AVERROR_INVALIDDATA;
        service_id = bytestream2_get_be16u(gbc);
        bytestream2_skipu(gbc, 1);
        length = bytestream2_get_be16u(gbc) & 0xFFF;
        if (bytestream2_get_bytes_left(gbc) < length)
            return AVERROR_INVALIDDATA;
        bytestream2_init(&d, gbc->buffer, length);
        bytestream2_skipu(gbc, length);
        /* the service is the same wherever in the file the table is read */
        program = metadata_program(ctx, service_id, 1);
        if (!program)
            continue;

        while (bytestream2_get_bytes_left(&d) > 0) {
            int ret;

            if (bytestream2_get_bytes_left(&d) < 3)
                return AVERROR_INVALIDDATA;
            if (bytestream2_peek_be16u(&d) == MH_SERVICE_DESCRIPTOR)
                ret = parse_mh_service_descriptor(ctx, program, &d);
            else
                ret = ff_mmtp_skip_descriptor(ctx, &d);
            if (ret < 0)
                return ret;
        }
    }
    return 0;
}

/* STD-B60 Table 6-8: a list of header extensions. Type 0x0001 (Table 6-9)
 * holds the scramble control bits of STD-B61: 10 or 11 if scrambled. */
int ff_mmtp_arib_is_scrambled(GetByteContext *gbc)
{
    while (bytestream2_get_bytes_left(gbc) >= 4) {
        unsigned type   = bytestream2_get_be16u(gbc);
        unsigned length = bytestream2_get_be16u(gbc);

        if (bytestream2_get_bytes_left(gbc) < length)
            return 0;
        if ((type & 0x7FFF) == 0x0001 && length >= 1)
            return (bytestream2_peek_byteu(gbc) >> 3 & 3) >= 2;
        bytestream2_skipu(gbc, length);
        if (type & 0x8000)
            break;
    }
    return 0;
}

/* M2 section message: one MPEG-2 style section with a CRC_32 */
int ff_mmtp_arib_parse_message(MMTPContext *ctx, GetByteContext *gbc)
{
    GetByteContext table;
    const uint8_t *section;
    unsigned       length, section_length, table_id;

    if (bytestream2_peek_be16u(gbc) != M2_SECTION_MESSAGE_ID)
        return 0;
    if (bytestream2_get_bytes_left(gbc) < 5)
        return AVERROR_INVALIDDATA;
    bytestream2_skipu(gbc, 3);                        // message_id, version
    length = bytestream2_get_be16u(gbc);
    if (length < 3 || bytestream2_get_bytes_left(gbc) < length)
        return AVERROR_INVALIDDATA;
    section        = gbc->buffer;
    table_id       = section[0];
    section_length = AV_RB16(section + 1) & 0xFFF;
    if (section_length < 4 || section_length + 3 > length)
        return AVERROR_INVALIDDATA;
    if (av_crc(av_crc_get_table(AV_CRC_32_IEEE), UINT32_MAX,
               section, section_length + 3))
        return AVERROR_INVALIDDATA;
    ff_mmtp_set_flavor(ctx, MMTP_FLAVOR_ARIB);

    /* tables of a service that has no program yet are ignored */
    bytestream2_init(&table, section + 3, section_length - 4);
    if (table_id == MH_EIT_PF_ACTUAL_TABLE_ID)
        return parse_mh_eit(ctx, &table);
    if (table_id == MH_SDT_ACTUAL_TABLE_ID)
        return parse_mh_sdt(ctx, &table);
    return 0;
}

/**
 * Give a TTML document its reference time as packet metadata: the stream tag
 * is that of the place read last, which is ahead of buffered packets.
 */
static int add_reference(AVPacket *pkt, int64_t time)
{
    AVDictionary *dict = NULL;
    uint8_t      *data;
    size_t        size;
    int           ret;

    ret = ff_dict_set_timestamp(&dict, "reference_start_time", time);
    if (ret < 0)
        return ret;
    data = av_packet_pack_dictionary(dict, &size);
    av_dict_free(&dict);
    if (!data)
        return AVERROR(ENOMEM);
    ret = av_packet_add_side_data(pkt, AV_PKT_DATA_STRINGS_METADATA,
                                  data, size);
    if (ret < 0)
        av_free(data);
    return ret;
}

/* Subtitle MFU, ARIB STD-B60 Table 9-1 */
int ff_mmtp_arib_parse_subtitle_mfu(MMTPContext *ctx, MMTPStream *ms,
                                    GetByteContext *gbc)
{
    unsigned subsample_number, last_subsample_number, flags;
    uint32_t data_size;
    int64_t  time;
    int      length_ext, ret;

    if (bytestream2_get_bytes_left(gbc) < 7)
        return AVERROR_INVALIDDATA;
    /* subtitle_tag, subtitle_sequence_number */
    bytestream2_skipu(gbc, 2);
    subsample_number      = bytestream2_get_byteu(gbc);
    last_subsample_number = bytestream2_get_byteu(gbc);
    flags                 = bytestream2_get_byteu(gbc);
    length_ext            = flags >> 3 & 1;
    /* data_type: only TTML documents, and those only uncompressed */
    if (flags >> 4 || ms->ttml_compressed)
        return 0;
    if (bytestream2_get_bytes_left(gbc) < (length_ext ? 4 : 2))
        return AVERROR_INVALIDDATA;
    data_size = length_ext ? bytestream2_get_be32u(gbc) : bytestream2_get_be16u(gbc);
    /* subsample_info_list_flag: a list of the other subsamples follows */
    if (subsample_number == 0 && last_subsample_number > 0 && flags & 0x04)
        bytestream2_skip(gbc, last_subsample_number * (length_ext ? 5 : 3));
    if (bytestream2_get_bytes_left(gbc) < data_size)
        return AVERROR_INVALIDDATA;

    if (ms->ttml_tmd == TMD_MPU_TIMESTAMP_ORIGIN || ms->ttml_tmd == TMD_MPU_TIMESTAMP)
        return ff_mmtp_queue_au(ctx, ms, gbc, data_size, MMTP_AU_MPU_TIME);
    /* The other modes time a document by its own time codes or not at all:
     * the time it was sent keeps it in its place among the access units. */
    time = ff_mmtp_delivery_time(ctx, ms);
    ret  = ff_mmtp_queue_packet(ctx, ms, gbc, data_size, time, time);
    if (ret < 0 || ms->ttml_reference == AV_NOPTS_VALUE)
        return ret;
    return add_reference(&ctx->queue->tail->pkt, ms->ttml_reference);
}
