// SPDX-License-Identifier: GPL-2.0-or-later
/* Offline BR/EDR analysis for known 4 MS/s CS8 lab recordings.
 * Bluetooth Core Vol 2, Part B sections 6.3 through 6.5 and 7.1 through 7.6.
 *
 * Headers are decoded for every packet. Basic Rate ACL payloads (DM1, DH1,
 * DM3, DH3, DM5, DH5) are demodulated, FEC 2/3 corrected where used,
 * dewhitened and CRC checked. Only payloads whose CRC passes are written,
 * marked as plaintext. An encrypted payload fails the CRC, because
 * encryption covers the CRC, and so does an EDR payload, which this GFSK
 * demodulator cannot read. Those packets stay header-only.
 */
#include <inttypes.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static uint64_t syncword(uint32_t lap)
{
    uint64_t pn = UINT64_C(0x83848d96bbcc54fc);
    uint64_t barker = lap & 0x800000 ? 0x13 : 0x2c;
    uint64_t info = ((barker << 24) | lap) << 34;
    uint64_t rem = (info ^ pn) & (UINT64_MAX << 34);
    for (int i = 63; i >= 34; --i)
        if ((rem >> i) & 1)
            rem ^= UINT64_C(0x585713da9) << (i - 34);
    return info | ((rem ^ pn) & ((UINT64_C(1) << 34) - 1));
}

static unsigned hec(unsigned h, unsigned uap)
{
    for (int i = 0; i < 10; i++) {
        unsigned fb = ((uap >> 7) ^ (h >> i)) & 1;
        uap = ((uap << 1) & 255) ^ (fb ? 0xa7 : 0);
    }
    unsigned result = 0;
    for (int i = 0; i < 8; i++)
        result |= ((uap >> i) & 1) << (7 - i);
    return result;
}

static unsigned whitening(unsigned state)
{
    unsigned mask = 0;
    for (int i = 0; i < 18; i++) {
        unsigned bit = state & 1;
        mask |= bit << i;
        state = (state >> 1) ^ (bit ? 0x44 : 0);
    }
    return mask;
}

/* Advance the whitening LFSR by n bits and return the mask, LSB first. */
static unsigned whiten_bits(unsigned *state, int n)
{
    unsigned mask = 0;
    for (int i = 0; i < n; i++) {
        unsigned bit = *state & 1;
        mask |= bit << i;
        *state = (*state >> 1) ^ (bit ? 0x44 : 0);
    }
    return mask;
}

static FILE *pcap;
static unsigned channel, lt, central, found, accepted;
static void le(FILE *file, uint32_t v, unsigned bytes)
{
    while (bytes--) {
        fputc(v & 255, file);
        v >>= 8;
    }
}

static void emit(int64_t sample, unsigned errors, unsigned corrections,
                 unsigned header, const uint8_t *payload, unsigned plen,
                 unsigned pcorr)
{
    uint64_t us = (sample + 2) / 4;
    unsigned type = (header >> 3) & 15;
    printf("%" PRId64 ",%" PRIu64 ",%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u\n",
           sample, us, errors, corrections, lt, type, (header >> 7) & 1,
           (header >> 8) & 1, (header >> 9) & 1, header >> 10,
           plen ? payload[0] & 3 : 0, plen, plen ? pcorr : 0);
    if (!pcap)
        return;
    le(pcap, us / 1000000, 4);
    le(pcap, us % 1000000, 4);
    le(pcap, 22 + plen, 4);
    le(pcap, 22 + plen, 4);
    fputc(channel, pcap);
    le(pcap, 0x8181, 2); /* No calibrated signal or noise. */
    fputc(errors, pcap);
    fputc(plen ? 0x30 : 0x0f, pcap); /* ACL, Basic Rate GFSK, or unknown. */
    fputc(plen ? (pcorr > 255 ? 255 : pcorr) : corrections, pcap);
    le(pcap, 0, 2);
    le(pcap, central & 0xffffff, 4);
    le(pcap, central, 4);
    le(pcap, header, 4);
    /* Dewhitened, known LAP/UAP, HEC checked and passed. With a payload,
     * its CRC was checked and passed and it is plaintext. */
    le(pcap, plen ? 0xfb9 : 0x391, 2);
    if (plen)
        fwrite(payload, 1, plen, pcap);
}

static int near_sync(uint64_t diff)
{
    /* d_min=14, accept no more than six sync bit errors. */
    for (int i = 0; i < 6 && diff; i++)
        diff &= diff - 1;
    return !diff;
}

/* Sliding one-symbol sum of the IQ phase discriminator at all four phases. */
#define RING 16384 /* samples, longer than a DH5 packet at 4 MS/s */
static int disc[RING];
static int sym(int64_t start) { return disc[(start + 3) & (RING - 1)]; }

/* Payload bits start after 4 preamble, 64 sync, 4 trailer, 54 header. */
#define PAYLOAD_BIT 122

struct format {
    unsigned header_bytes, max_len, fec;
};

/* Basic Rate ACL types with a CRC. Index is the packet type. */
static const struct format formats[16] = {
    [3] = {1, 17, 1},   /* DM1 */
    [4] = {1, 27, 0},   /* DH1 */
    [10] = {2, 121, 1}, /* DM3 */
    [11] = {2, 183, 0}, /* DH3 */
    [14] = {2, 224, 1}, /* DM5 */
    [15] = {2, 339, 0}, /* DH5 */
};

static unsigned coded_bits(const struct format *f)
{
    unsigned info = (f->header_bytes + f->max_len + 2) * 8;
    return f->fec ? (info + 9) / 10 * 15 : info;
}

/* (15,10) shortened Hamming code, g(D) = D^5 + D^4 + D^2 + 1. Parity bits
 * follow the ten information bits, highest register bit first. Corrects
 * one bit error per block. Returns 0 for an uncorrectable block. */
static unsigned hamming_parity(const uint8_t *bits)
{
    unsigned reg = 0;
    for (int i = 0; i < 10; i++) {
        unsigned fb = bits[i] ^ ((reg >> 4) & 1);
        reg = ((reg << 1) & 31) ^ (fb ? 0x15 : 0);
    }
    return reg;
}

static int hamming_fix(uint8_t *block, unsigned *corrections)
{
    unsigned rx = 0;
    for (int i = 0; i < 5; i++)
        rx |= (unsigned)block[10 + i] << (4 - i);
    if (hamming_parity(block) == rx)
        return 1;
    for (int k = 0; k < 15; k++) {
        block[k] ^= 1;
        unsigned p = 0;
        for (int i = 0; i < 5; i++)
            p |= (unsigned)block[10 + i] << (4 - i);
        if (hamming_parity(block) == p) {
            ++*corrections;
            return 1;
        }
        block[k] ^= 1;
    }
    return 0;
}

static unsigned bitval(const uint8_t *b, int n)
{
    unsigned v = 0;
    for (int i = 0; i < n; i++)
        v |= (unsigned)b[i] << i;
    return v;
}

/* Demodulate, correct, dewhiten and CRC check one payload starting at bit
 * PAYLOAD_BIT after sync sample s. Returns the byte count written to out
 * (payload header, body and CRC) or 0. */
static unsigned demod_payload(int64_t s, unsigned seed, unsigned type,
                              unsigned uap, uint8_t *out, unsigned *corr)
{
    const struct format *f = &formats[type];
    static uint8_t raw[2760], info[2760];
    unsigned ncoded = coded_bits(f);
    static const int offsets[] = {0, -1, 1, -2, 2};
    for (unsigned o = 0; o < sizeof(offsets) / sizeof(*offsets); o++) {
        unsigned fixes = 0, ninfo = 0;
        int bad = 0;
        for (unsigned k = 0; k < ncoded; k++)
            raw[k] = sym(s + offsets[o] + 4 * (PAYLOAD_BIT + k)) > 0;
        if (f->fec) {
            for (unsigned k = 0; k + 15 <= ncoded; k += 15) {
                if (!hamming_fix(raw + k, &fixes))
                    bad = 1;
                memcpy(info + ninfo, raw + k, 10);
                ninfo += 10;
            }
        } else {
            memcpy(info, raw, ncoded);
            ninfo = ncoded;
        }
        unsigned state = seed;
        whiten_bits(&state, 18);
        for (unsigned k = 0; k < ninfo; k++)
            info[k] ^= whiten_bits(&state, 1);
        unsigned llid = bitval(info, 2);
        unsigned len = f->header_bytes == 1 ? bitval(info + 3, 5)
                                            : bitval(info + 3, 10);
        if (!llid || !len || len > f->max_len)
            continue;
        unsigned nbits = (f->header_bytes + len + 2) * 8;
        /* An uncorrectable block only matters inside the packet. */
        if (bad && f->fec) {
            bad = 0;
            for (unsigned k = 0; k * 10 < nbits; k++) {
                if (!hamming_fix(raw + 15 * k, &fixes))
                    bad = 1;
            }
            if (bad)
                continue;
        }
        unsigned crc = 0, r = uap;
        for (int i = 0; i < 8; i++)
            crc |= ((r >> i) & 1) << (7 - i);
        crc <<= 8;
        for (unsigned k = 0; k < nbits; k++)
            crc = (crc >> 1) ^ (((info[k] ^ crc) & 1) ? 0x8408 : 0);
        if (crc)
            continue;
        for (unsigned k = 0; k < nbits / 8; k++)
            out[k] = bitval(info + 8 * k, 8);
        *corr = fixes;
        return nbits / 8;
    }
    return 0;
}

/* Packets wait here until their payload has been received, so output
 * stays in time order. */
struct job {
    int64_t time, sync, ready;
    unsigned errors, corrections, header, seed;
};
static struct job jobs[64];
static unsigned job_head, job_tail;
static unsigned payloads, uap_global;
static unsigned rejected_quality, rejected_ambiguous, rejected_hec;

static void run_jobs(int64_t now, int flush)
{
    static uint8_t payload[2 + 339 + 2];
    while (job_head != job_tail) {
        struct job *j = &jobs[job_head % 64];
        if (!flush && now < j->ready)
            return;
        unsigned type = (j->header >> 3) & 15, plen = 0, pcorr = 0;
        if (formats[type].max_len && now >= j->ready)
            plen = demod_payload(j->sync, j->seed, type, uap_global, payload,
                                 &pcorr);
        payloads += plen != 0;
        emit(j->time, j->errors, j->corrections, j->header, payload, plen,
             pcorr);
        job_head++;
    }
}

static void queue(int64_t time, int64_t sync, unsigned errors,
                  unsigned corrections, unsigned header, unsigned seed)
{
    unsigned type = (header >> 3) & 15;
    if (job_tail - job_head == 64)
        run_jobs(0, 1);
    jobs[job_tail++ % 64] = (struct job){
        time, sync,
        formats[type].max_len
            ? sync + 4 * (PAYLOAD_BIT + coded_bits(&formats[type])) + 16
            : 0,
        errors, corrections, header, seed};
}

/* Whitening is initialised from CLK6..CLK1 of the central clock, which
 * advances by one every 625 us slot. In this register order the seed is
 * 1 | reverse6(CLK6..1) << 1. */
static int have_anchor;
static int64_t anchor_time;
static unsigned anchor_clk, clock_assisted;

static unsigned rev6(unsigned v)
{
    unsigned r = 0;
    for (int i = 0; i < 6; i++)
        r |= ((v >> i) & 1) << (5 - i);
    return r;
}

static void clock_anchor(int64_t time, unsigned seed)
{
    have_anchor = 1;
    anchor_time = time;
    anchor_clk = rev6(seed >> 1);
}

static unsigned predicted_seed(int64_t time)
{
    if (!have_anchor)
        return 0;
    int64_t dt = time - anchor_time; /* samples, 2500 per slot */
    int64_t slots = (dt + (dt >= 0 ? 1250 : -1250)) / 2500;
    int64_t residual = dt - slots * 2500;
    if (residual < -120 || residual > 120) /* 30 us */
        return 0;
    return 1 | rev6((unsigned)((anchor_clk + slots) & 63)) << 1;
}

static void decode(int64_t t, uint64_t target, unsigned uap)
{
    int best = -1000000000;
    unsigned raw = 0, errors = 0, corrections = 0;
    int64_t time = 0, sync = 0;
    for (int phase = -4; phase <= 4; phase++) {
        int64_t s = t + phase;
        int score = 0, err = 0;
        for (int i = 0; i < 64; i++) {
            int v = sym(s + i * 4);
            if (!((target >> i) & 1))
                v = -v;
            if (v <= 0)
                err++;
            score += v;
        }
        if (score <= best)
            continue;
        best = score;
        errors = err;
        time = s - 16;
        sync = s;
        raw = corrections = 0;
        for (int i = 0; i < 18; i++) {
            int n = 0;
            for (int j = 0; j < 3; j++)
                n += sym(s + 4 * (68 + 3 * i + j)) > 0;
            corrections += n == 1 || n == 2;
            raw |= (unsigned)(n >= 2) << i;
        }
    }
    found++;
    /* The sync word already matched with at most six errors at some phase,
     * which random noise practically never does. Header bits are checked by
     * the HEC below. */
    if (errors > 12) {
        rejected_quality++;
        return;
    }
    int strong = errors <= 6 && corrections <= 6;
    /* Whitening is not encryption. The 8-bit HEC may pass multiple
     * candidates. Require the supplied logical transport address too. */
    unsigned n = 0, h = 0, seed_found = 0;
    if (strong) {
        for (unsigned seed = 1; seed < 128; seed += 2) {
            unsigned candidate = raw ^ whitening(seed);
            if ((candidate & 7) == lt &&
                hec(candidate, uap) == (candidate >> 10)) {
                n++;
                h = candidate;
                seed_found = seed;
            }
        }
    }
    if (n == 1) {
        clock_anchor(time, seed_found);
        queue(time, sync, errors, corrections, h, seed_found);
        accepted++;
        return;
    }
    /* Weak or ambiguous header: use the whitening seed predicted from the
     * central clock, which must also put the packet on a slot boundary. */
    unsigned seed = predicted_seed(time);
    if (seed) {
        unsigned candidate = raw ^ whitening(seed);
        if ((candidate & 7) == lt && hec(candidate, uap) == (candidate >> 10)) {
            clock_anchor(time, seed);
            queue(time, sync, errors, corrections, candidate, seed);
            accepted++;
            clock_assisted++;
            return;
        }
    }
    if (n)
        rejected_ambiguous++;
    else if (!strong)
        rejected_quality++;
    else
        rejected_hec++;
}

int main(int argc, char **argv)
{
    if (argc != 5 && argc != 6) {
        fprintf(stderr,
                "usage: %s file.cs8 UAP_LAP_HEX LT_ADDR RF_CHANNEL "
                "[headers.pcap] >headers.csv\n"
                "4 MS/s signed IQ, known link, fixed RF channel 0..78; address "
                "is 8 hex digits without separators\n",
                argv[0]);
        return 2;
    }
    if (strlen(argv[2]) != 8 ||
        strspn(argv[2], "0123456789abcdefABCDEF") != 8 ||
        strlen(argv[3]) != 1 || argv[3][0] < '1' || argv[3][0] > '7' ||
        !*argv[4] || strlen(argv[4]) > 2 ||
        strspn(argv[4], "0123456789") != strlen(argv[4]) ||
        atoi(argv[4]) > 78) {
        fprintf(stderr, "Invalid UAP/LAP, LT_ADDR or RF channel\n");
        return 2;
    }
    central = strtoul(argv[2], NULL, 16);
    uap_global = central >> 24;
    lt = atoi(argv[3]);
    channel = atoi(argv[4]);
    uint64_t target = syncword(central & 0xffffff), shift[4] = {0};
    fprintf(stderr, "sync=%016" PRIx64 "\n", target);
    FILE *f = fopen(argv[1], "rb");
    if (!f) {
        perror(argv[1]);
        return 1;
    }
    if (argc == 6) {
        pcap = fopen(argv[5], "wbx");
        if (!pcap) {
            perror(argv[5]);
            fclose(f);
            return 1;
        }
        le(pcap, 0xa1b2c3d4, 4);
        le(pcap, 2, 2);
        le(pcap, 4, 2);
        le(pcap, 0, 4);
        le(pcap, 0, 4);
        le(pcap, 65535, 4);
        le(pcap, 255, 4); /* LINKTYPE_BLUETOOTH_BREDR_BB */
    }
    puts("sample,time_us,sync_errors,fec_corrections,lt_addr,type,flow,arqn,"
         "seqn,hec,llid,payload_bytes,payload_fec_corrections");
    int64_t t = 0, pending = -1;
    int8_t iq[65536];
    int a = 0, b = 0, cross[4] = {0}, sum = 0;
    size_t count;
    while ((count = fread(iq, 1, sizeof(iq), f))) {
        if (count & 1) {
            fprintf(stderr, "Truncated IQ pair\n");
            if (pcap)
                fclose(pcap);
            fclose(f);
            return 1;
        }
        count /= 2;
        for (size_t j = 0; j < count; j++, t++) {
            int x = iq[2 * j], y = iq[2 * j + 1], k = t & 3;
            sum -= cross[k];
            cross[k] = a * y - b * x;
            sum += cross[k];
            a = x;
            b = y;
            disc[t & (RING - 1)] = sum;
            shift[k] = (shift[k] >> 1) | ((uint64_t)(sum > 0) << 63);
            if (pending >= 0 && t >= pending + 496) {
                decode(pending, target, central >> 24);
                pending = -1;
            }
            run_jobs(t, 0);
            if (t >= 275 && pending < 0 && near_sync(shift[k] ^ target))
                pending = t - 255;
        }
    }
    run_jobs(t, 1);
    int failed = ferror(f) || fflush(stdout) != 0 || ferror(stdout);
    fclose(f);
    if (pcap && fclose(pcap))
        failed = 1;
    fprintf(stderr, "%u sync matches, %u accepted headers, %u CRC-valid payloads\n",
            found, accepted, payloads);
    fprintf(stderr, "%u headers accepted with the predicted clock\n", clock_assisted);
    fprintf(stderr, "rejected: %u sync/FEC quality, %u HEC fail, %u ambiguous whitening\n",
            rejected_quality, rejected_hec, rejected_ambiguous);
    if (failed) {
        fprintf(stderr, "I/O error\n");
        return 1;
    }
    return accepted ? 0 : 3;
}
