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

#ifndef AVFORMAT_MMTP_H
#define AVFORMAT_MMTP_H

#include <stdint.h>

#include "avformat.h"
#include "packet_internal.h"

/*
 * ISO/IEC 23008-1 terms: a package is what MPEG-TS calls a program, an asset
 * one of its components. The MPT (MMT package table), sent in the PA message,
 * lists the assets, as a PMT does. An MPU (media processing unit) is a run of
 * access units (AUs) of one asset, an MFU (media fragment unit) one data unit
 * of it, such as a NAL unit or an AAC frame.
 */

/**
 * Parser state of one MMTP flow. The caller feeds it one MMTP packet (the
 * payload of one UDP datagram) at a time.
 */
typedef struct MMTPContext MMTPContext;

/** Only parse signalling messages, skipping media. */
#define MMTP_PARSE_SIGNALLING_ONLY 1

/**
 * The packets are read to find timestamps, away from where the caller reads:
 * no streams or programs are created, and nothing that describes the place
 * read (stream metadata, the streams of a program) is changed.
 */
#define MMTP_PARSE_SCAN            2

/**
 * Open a parser for one MMTP flow.
 *
 * @param s       the demuxer context the flow's streams are created in
 * @param flow_id a number below 0x10000 that tells the flow from the others;
 *                a program whose service_id cannot be its id gets the first
 *                free id from 0x10000 + flow_id on
 * @param queue   the list completed packets are appended to
 * @return a new context, or NULL on allocation failure
 */
MMTPContext *ff_mmtp_parse_open(AVFormatContext *s, int flow_id,
                                PacketList *queue);

/**
 * Parse one MMTP packet and append the AVPackets it completes to the queue.
 *
 * @param pos   byte position of the carrier packet; media that starts in it
 *              gets this position
 * @param flags MMTP_PARSE_* flags
 * @return 0, AVERROR_INVALIDDATA if the packet was malformed and has been
 *         dropped, or another negative error code
 */
int ff_mmtp_parse_packet(MMTPContext *ctx, const uint8_t *buf, int size,
                         int64_t pos, int flags);

/**
 * At the end of the input, queue the access units being assembled and those
 * held for the timestamps of their MPU.
 */
int ff_mmtp_flush(MMTPContext *ctx);

/**
 * Forget what was read but not queued, when the input was moved. The MPU
 * timestamps read so far and the reference time are kept.
 *
 * @param seek nonzero if streams that were timed stay so, their untimed
 *             access units being dropped; zero for a read that stands for
 *             itself, from the start of the input or over its end
 */
void ff_mmtp_reset_state(MMTPContext *ctx, int seek);

/**
 * Set the time that the 32-bit delivery times of the MMTP packet headers,
 * which wrap every 18.2 hours, are completed against. It follows the MPU
 * presentation times as they are read, so it has to be set when the input
 * was moved.
 *
 * @param time microseconds since the Unix epoch, or AV_NOPTS_VALUE if it is
 *             not known: delivery times then give no timestamps until an MPU
 *             presentation time is read
 */
void ff_mmtp_set_reference_time(MMTPContext *ctx, int64_t time);

/**
 * Get the position of the last access unit dropped since
 * ff_mmtp_reset_state() for want of the timestamps of its MPU, as when they
 * were sent before the place the read began.
 *
 * @param stream_index the stream, or a negative number for the greatest
 *                     position among all streams
 * @return the position, or -1 if none was dropped
 */
int64_t ff_mmtp_untimed_pos(const MMTPContext *ctx, int stream_index);

/** Free a parser and set *ctx to NULL. */
void ff_mmtp_parse_close(MMTPContext **ctx);

#endif /* AVFORMAT_MMTP_H */
