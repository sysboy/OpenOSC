// USB PD decoder (src/decode/protocols/usb_pd.cpp) on a synthesized CC line: BMC at 300 kbit/s (or the
// rate given), a transition at each bit's start and one more in the middle of a 1; 64 bits of preamble,
// an ordered set, 4b5b symbols sent LSB first, the low nibble of each byte first, the CRC-32 of header
// and data least significant byte first, then EOP (USB PD r3.2 §5).
#include "openosc/decode/export/csv_stream.hpp"
#include "openosc/decode/protocols/usb_pd.hpp"
#include "openosc/decode/table_text.hpp"
#include "openosc/update/crc32.hpp"
#include <unity.h>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

using namespace openosc;
using namespace openosc::decoding;
using namespace openosc::decoding::protocols;

namespace {
ResultSet result;
// 4b5b (Table 5.1): the five bits, the first sent in bit 0.
constexpr uint8_t Data5b[16] = {0x1E, 0x09, 0x14, 0x15, 0x0A, 0x0B, 0x0E, 0x0F, 0x12, 0x13, 0x16, 0x17, 0x1A, 0x1B, 0x1C, 0x1D};
constexpr uint8_t S1 = 0x18, S2 = 0x11, S3 = 0x06, R1 = 0x07, R2 = 0x19, Eop = 0x0D;
constexpr uint8_t Sop[4] = {S1, S1, S1, S2}, SopPrime[4] = {S1, S1, S3, S3}, SopDoublePrime[4] = {S1, S3, S1, S3};
constexpr uint8_t Hard[4] = {R1, R1, R1, R2}, Cable[4] = {R1, S1, R1, S3};

uint16_t header(unsigned type, unsigned objects, unsigned id, bool source, bool dfp = false, unsigned revision = 2) {
    return uint16_t(type | (dfp ? 1u << 5 : 0u) | revision << 6 | (source ? 1u << 8 : 0u) | id << 9 | objects << 12);
}
uint32_t fixedPdo(unsigned mv, unsigned ma) { return (mv / 50u) << 10 | (ma / 10u); }
uint32_t ppsPdo(unsigned minMv, unsigned maxMv, unsigned ma) { return 3u << 30 | (maxMv / 100u) << 17 | (minMv / 100u) << 8 | (ma / 50u); }
uint32_t fixedRdo(unsigned position, unsigned opMa, unsigned maxMa) { return position << 28 | (opMa / 10u) << 10 | (maxMa / 10u); }
uint32_t ppsRdo(unsigned position, unsigned mv, unsigned ma) { return position << 28 | (mv / 20u) << 9 | (ma / 50u); }

// The CC line as levels a point apart; `bit` points a bit (not whole, as at a real rate).
struct Line {
    std::vector<uint8_t> levels;
    double bitPoints = 1e7 / 300000.0; // 10 MS/s, 300 kbit/s.
    double at = 0;
    uint8_t level = 0;
    int flip = -1;          // A preamble bit sent wrong (its position), or none.
    double releaseUs = -1;  // Type-C Rp: the transmitter lets CC rise to its idle (high) this long after EOP.
    void hold(double points) { // Hold the level for `points`, rounded on the sample grid.
        at += points;
        while (levels.size() < size_t(std::llround(at))) levels.push_back(level);
    }
    void idle(double us = 50) { hold(us * 1e-6 * 3e5 * bitPoints); }
    void bit(unsigned value) {
        level ^= 1;
        if (value) { hold(bitPoints / 2); level ^= 1; hold(bitPoints / 2); }
        else hold(bitPoints);
    }
    void symbol(uint8_t code) { for (unsigned i = 0; i < 5; ++i) bit(code >> i & 1u); }
    void preamble(unsigned bits = 64) { for (unsigned i = 64 - bits; i < 64; ++i) bit((i & 1u) ^ (int(i) == flip ? 1u : 0u)); }
    void set(const uint8_t *k) { for (unsigned i = 0; i < 4; ++i) symbol(k[i]); }
    void byte(uint8_t b) { symbol(Data5b[b & 15u]); symbol(Data5b[b >> 4]); }
    // Preamble, the ordered set, the bytes, their CRC (or `crc`), EOP, then the line released.
    void packet(const uint8_t *k, const std::vector<uint8_t> &bytes, bool goodCrc = true, unsigned preambleBits = 64) {
        preamble(preambleBits);
        set(k);
        for (uint8_t b : bytes) byte(b);
        uint32_t crc = Crc32::compute(bytes.data(), bytes.size());
        if (!goodCrc) crc ^= 1;
        for (unsigned i = 0; i < 4; ++i) byte(uint8_t(crc >> 8 * i));
        symbol(Eop);
        end();
    }
    void end() { // §5.8.1: the transmitter ends low (an edge when the last bit ended high), then lets go.
        if (level) { level = 0; hold(bitPoints / 4); }
        if (releaseUs >= 0) { hold(releaseUs * 1e-6 * 3e5 * bitPoints); level = 1; }
    }
    void message(const uint8_t *k, uint16_t h, const std::vector<uint32_t> &objects = {}, bool goodCrc = true) {
        std::vector<uint8_t> bytes = {uint8_t(h), uint8_t(h >> 8)};
        for (uint32_t o : objects) for (unsigned i = 0; i < 4; ++i) bytes.push_back(uint8_t(o >> 8 * i));
        packet(k, bytes, goodCrc);
    }
    uint32_t points() const { return uint32_t(levels.size()); }
    std::vector<Transition> transitions() const {
        std::vector<Transition> out;
        for (uint32_t i = 1; i < levels.size(); ++i)
            if (levels[i] != levels[i - 1]) out.push_back({i, levels[i], 0});
        return out;
    }
};
void decode(const Line &line, uint32_t fs = 10000000, uint32_t from = 0, bool valid = false) {
    UsbPdDecoder decoder;
    const Rational rate{fs, 1};
    TEST_ASSERT_TRUE(decoder.configure(rate));
    RecordKey key;
    key.valid = valid;
    result.reset(key, 0, Protocol::UsbPd);
    result.samplesPerSecond = rate;
    decoder.start(result, line.levels[from]);
    std::vector<Transition> t;
    for (auto x : line.transitions()) if (x.index > from) { x.index -= from; t.push_back(x); }
    decoder.feed(t.data(), unsigned(t.size()), result);
    decoder.finish(line.points() - from, result);
}
constexpr uint16_t Problems = uint16_t(ErrorFlags | NotChecked | FsLow | DecodeEvent::Cut);
void assertMessage(unsigned index, unsigned sop, uint16_t h, unsigned objects) {
    const auto &e = result.event(index);
    TEST_ASSERT_EQUAL_HEX8(UsbPdMessage, e.kind);
    TEST_ASSERT_TRUE(UsbPdDecoder::headerKnown(e));
    TEST_ASSERT_EQUAL_HEX16(h, UsbPdDecoder::header(e));
    TEST_ASSERT_EQUAL_UINT(sop, UsbPdDecoder::sop(e));
    TEST_ASSERT_EQUAL_UINT(2 + 4 * objects, e.count);
    TEST_ASSERT_EQUAL_HEX16(0, e.flags & Problems);
    uint32_t rx = 0, calc = 0;
    TEST_ASSERT_TRUE(UsbPdDecoder::crc(result, e, rx, calc));
    TEST_ASSERT_EQUAL_HEX32(calc, rx);
}
// A typical contract: Source_Capabilities, GoodCRC, Request, GoodCRC, Accept, GoodCRC, PS_RDY.
Line contract(double bitPoints = 1e7 / 300000.0) {
    Line line;
    line.bitPoints = bitPoints;
    line.idle();
    line.message(Sop, header(1, 3, 0, true, true), {fixedPdo(5000, 3000), fixedPdo(9000, 3000), ppsPdo(3300, 11000, 3000)});
    line.idle(30);
    line.message(Sop, header(1, 0, 0, false));
    line.idle(30);
    line.message(Sop, header(2, 1, 0, false), {fixedRdo(2, 3000, 3000)});
    line.idle(30);
    line.message(Sop, header(1, 0, 0, true, true));
    line.idle(30);
    line.message(Sop, header(3, 0, 1, true, true));
    line.idle(30);
    line.message(Sop, header(6, 0, 2, true, true));
    line.idle();
    return line;
}
} // namespace

void setUp() {}
void tearDown() {}

void test_contract_messages() {
    decode(contract());
    TEST_ASSERT_EQUAL_UINT(6, result.count());
    assertMessage(0, UsbPdDecoder::SopPlain, header(1, 3, 0, true, true), 3);
    assertMessage(1, UsbPdDecoder::SopPlain, header(1, 0, 0, false), 0);
    assertMessage(2, UsbPdDecoder::SopPlain, header(2, 1, 0, false), 1);
    assertMessage(5, UsbPdDecoder::SopPlain, header(6, 0, 2, true, true), 0);
    uint32_t pdo = 0;
    TEST_ASSERT_TRUE(UsbPdDecoder::object(result, result.event(0), 1, pdo));
    TEST_ASSERT_EQUAL_HEX32(fixedPdo(9000, 3000), pdo);
    TEST_ASSERT_EQUAL_STRING("Src_Cap", UsbPdDecoder::messageName(UsbPdDecoder::header(result.event(0))));
    TEST_ASSERT_EQUAL_STRING("PS_RDY", UsbPdDecoder::messageName(UsbPdDecoder::header(result.event(5))));
    // The bit time measured: 33.3 points.
    TEST_ASSERT_UINT32_WITHIN(16, 533, UsbPdDecoder::bitQ4(result.event(0)));
}
void test_bit_rate_tolerance() {
    for (const double rate : {270000.0, 285000.0, 315000.0, 330000.0}) {
        decode(contract(1e7 / rate));
        TEST_ASSERT_EQUAL_UINT(6, result.count());
        for (unsigned i = 0; i < 6; ++i) TEST_ASSERT_EQUAL_HEX16(0, result.event(i).flags & Problems);
    }
}
void test_low_sample_rate() { // 2 MS/s: 6.7 points a bit, decoded and flagged.
    Line line = contract(2e6 / 300000.0);
    decode(line, 2000000);
    TEST_ASSERT_EQUAL_UINT(6, result.count());
    TEST_ASSERT_TRUE(result.event(0).flags & FsLow);
    TEST_ASSERT_FALSE(result.event(0).flags & (ErrorFlags | NotChecked));
    UsbPdDecoder d;
    TEST_ASSERT_FALSE(d.configure(Rational{1000000, 1})); // 3.3 points a bit.
    TEST_ASSERT_TRUE(d.configure(Rational{1200000, 1}));
}
void test_ordered_sets_and_resets() {
    Line line;
    line.idle();
    line.message(SopPrime, header(1, 0, 0, false));
    line.idle(30);
    line.message(SopDoublePrime, header(1, 0, 0, true));
    line.idle(30);
    line.preamble(); line.set(Hard); line.idle(30);
    line.preamble(); line.set(Cable); line.idle();
    decode(line);
    TEST_ASSERT_EQUAL_UINT(4, result.count());
    assertMessage(0, UsbPdDecoder::SopPrime, header(1, 0, 0, false), 0);
    assertMessage(1, UsbPdDecoder::SopDoublePrime, header(1, 0, 0, true), 0);
    TEST_ASSERT_EQUAL_HEX8(UsbPdReset, result.event(2).kind);
    TEST_ASSERT_EQUAL_UINT(UsbPdDecoder::HardReset, UsbPdDecoder::resetKind(result.event(2)));
    TEST_ASSERT_EQUAL_HEX8(UsbPdReset, result.event(3).kind);
    TEST_ASSERT_EQUAL_UINT(UsbPdDecoder::CableReset, UsbPdDecoder::resetKind(result.event(3)));
}
void test_three_of_four_k_codes() { // §5.4: one K-code of the SOP received wrong still starts the packet.
    const uint8_t damaged[4] = {S1, S1, R1, S2};
    Line line;
    line.idle();
    line.message(damaged, header(3, 0, 4, true));
    line.idle();
    decode(line);
    TEST_ASSERT_EQUAL_UINT(1, result.count());
    assertMessage(0, UsbPdDecoder::SopPlain, header(3, 0, 4, true), 0);
    // Three of SOP and three of SOP''_Debug: not known which, so no packet starts.
    const uint8_t tied[4] = {S1, R2, S1, S2};
    Line other;
    other.idle();
    other.message(tied, header(3, 0, 4, true));
    other.idle();
    decode(other);
    TEST_ASSERT_EQUAL_UINT(1, result.count());
    TEST_ASSERT_EQUAL_HEX8(UsbPdFragment, result.event(0).kind);
}
// Every ordered set with one K-code replaced by every other 5-bit code (§5.4: three of four K-codes
// suffice). Expected: the set that has four of them; else the only set with three; else (two sets with
// three) a fragment. Nothing else: no other set, no start out of alignment, no packet lost.
void test_every_damaged_ordered_set() {
    const uint8_t dbg1[4] = {S1, R2, R2, S3}, dbg2[4] = {S1, R2, S3, S2};
    const uint8_t *sets[7] = {Sop, SopPrime, SopDoublePrime, dbg1, dbg2, Hard, Cable};
    const uint16_t h = header(3, 0, 1, true);
    unsigned ties = 0;
    for (unsigned s = 0; s < 7; ++s)
        for (unsigned p = 0; p < 4; ++p)
            for (unsigned c = 0; c < 32; ++c) {
                uint8_t k[4];
                std::memcpy(k, sets[s], 4);
                if (k[p] == c) continue;
                k[p] = uint8_t(c);
                int expect = -1;
                unsigned best = 0, atBest = 0;
                for (unsigned t = 0; t < 7; ++t) {
                    unsigned n = 0;
                    for (unsigned i = 0; i < 4; ++i) n += k[i] == sets[t][i];
                    if (n > best) { best = n; atBest = 1; expect = int(t); }
                    else if (n == best) ++atBest;
                }
                if (best < 3 || atBest > 1) expect = -1;
                Line line;
                line.idle();
                if (s < 5) line.message(k, h);
                else { line.preamble(); line.set(k); line.end(); }
                line.idle();
                decode(line);
                char where[48];
                std::snprintf(where, sizeof where, "set %u K%u -> %02X", s, p, c);
                TEST_ASSERT_EQUAL_UINT_MESSAGE(1, result.count(), where);
                const auto &e = result.event(0);
                if (expect < 0) { ++ties; TEST_ASSERT_EQUAL_HEX8_MESSAGE(UsbPdFragment, e.kind, where); continue; }
                if (expect < 5) {
                    TEST_ASSERT_EQUAL_HEX8_MESSAGE(UsbPdMessage, e.kind, where);
                    TEST_ASSERT_EQUAL_UINT_MESSAGE(unsigned(expect), UsbPdDecoder::sop(e), where);
                    if (s < 5) {
                        TEST_ASSERT_EQUAL_HEX16_MESSAGE(h, UsbPdDecoder::header(e), where);
                        TEST_ASSERT_EQUAL_HEX16_MESSAGE(0, e.flags & Problems, where);
                    }
                } else {
                    TEST_ASSERT_EQUAL_HEX8_MESSAGE(UsbPdReset, e.kind, where);
                    TEST_ASSERT_EQUAL_UINT_MESSAGE(expect == 5 ? UsbPdDecoder::HardReset : UsbPdDecoder::CableReset,
                                                   UsbPdDecoder::resetKind(e), where);
                }
            }
    TEST_ASSERT_LESS_THAN_UINT(80, ties);
}
// One preamble bit received wrong anywhere (the preamble is there to let the receiver settle): the
// message is still found.
void test_preamble_bit_errors() {
    for (int flip : {0, 1, 12, 40, 55, 61, 62, 63}) {
        Line line;
        line.flip = flip;
        line.idle();
        line.message(Sop, header(3, 0, 1, true));
        line.idle();
        decode(line);
        char where[16];
        std::snprintf(where, sizeof where, "bit %d", flip);
        TEST_ASSERT_EQUAL_UINT_MESSAGE(1, result.count(), where);
        TEST_ASSERT_EQUAL_HEX8_MESSAGE(UsbPdMessage, result.event(0).kind, where);
        TEST_ASSERT_EQUAL_HEX16_MESSAGE(0, result.event(0).flags & Problems, where);
    }
}
// Extended messages (§6.2.1.2): the 2-byte extended header, chunked (padded to whole data objects, the
// count in the header) or unchunked (the data size alone, up to 260 bytes).
uint16_t extHeader(unsigned size, bool chunked, unsigned chunk = 0, bool request = false) {
    return uint16_t(size | (request ? 1u << 10 : 0u) | chunk << 11 | (chunked ? 1u << 15 : 0u));
}
// The burst's first two bits received wrong together with one K-code (§5.4): still the message.
void test_start_bit_and_k_code_errors() {
    for (int flip : {0, 1}) {
        for (unsigned damaged = 0; damaged < 4; ++damaged) {
            uint8_t k[4] = {Sop[0], Sop[1], Sop[2], Sop[3]};
            k[damaged] = Data5b[9];
            Line line;
            line.flip = flip;
            line.idle();
            line.preamble();
            line.set(k);
            const uint16_t h = header(3, 0, 1, true);
            const uint8_t bytes[2] = {uint8_t(h), uint8_t(h >> 8)};
            for (uint8_t b : bytes) line.byte(b);
            const uint32_t crc = Crc32::compute(bytes, 2);
            for (unsigned i = 0; i < 4; ++i) line.byte(uint8_t(crc >> 8 * i));
            line.symbol(Eop);
            line.end();
            line.idle();
            decode(line);
            char where[24];
            std::snprintf(where, sizeof where, "bit %d K%u", flip, damaged);
            TEST_ASSERT_EQUAL_UINT_MESSAGE(1, result.count(), where);
            TEST_ASSERT_EQUAL_HEX8_MESSAGE(UsbPdMessage, result.event(0).kind, where);
            TEST_ASSERT_EQUAL_UINT_MESSAGE(UsbPdDecoder::SopPlain, UsbPdDecoder::sop(result.event(0)), where);
            TEST_ASSERT_EQUAL_HEX16_MESSAGE(0, result.event(0).flags & Problems, where);
        }
    }
}
// A record that begins inside a burst: bits of no preamble, then the end of one, so the ordered set can
// land 64 (or 65) bits after the record's first bit. The message starts at the preamble's run, not at
// the record's first edge, for every such length.
void test_cut_start_is_the_preamble() {
    for (unsigned noise = 17; noise <= 23; ++noise) {
        Line line;
        line.hold(5);
        // ... 1 1 0 0: pairs, no alternating run; the last two the opposite of the preamble's first bit.
        for (unsigned i = 0; i < noise; ++i) line.bit(((noise - 1 - i) >> 1 & 1u) ^ (1u - (noise & 1u)));
        const uint32_t preamble = line.points();
        line.preamble(64 - noise); // Its bit `noise` first: the ordered set 64 bits after the first edge.
        line.set(Sop);
        const uint16_t h = header(3, 0, 1, true);
        const uint8_t bytes[2] = {uint8_t(h), uint8_t(h >> 8)};
        for (uint8_t b : bytes) line.byte(b);
        const uint32_t crc = Crc32::compute(bytes, 2);
        for (unsigned i = 0; i < 4; ++i) line.byte(uint8_t(crc >> 8 * i));
        line.symbol(Eop);
        line.end();
        line.idle();
        decode(line);
        char where[16];
        std::snprintf(where, sizeof where, "noise %u", noise);
        TEST_ASSERT_EQUAL_UINT_MESSAGE(1, result.count(), where);
        TEST_ASSERT_EQUAL_HEX8_MESSAGE(UsbPdMessage, result.event(0).kind, where);
        TEST_ASSERT_TRUE_MESSAGE(result.event(0).flags & DecodeEvent::Cut, where);
        TEST_ASSERT_UINT32_WITHIN_MESSAGE(uint32_t(1.1 * line.bitPoints), preamble, result.event(0).first, where);
    }
}
// A long message cut after its 257th byte: no CRC on either row, and the first row does not send the
// reader to the CONT row for it. The CSV names a CRC model only where it has a state.
void test_long_message_cut_before_crc() {
    const uint16_t mh = uint16_t(header(7, 0, 2, true) | 1u << 15), me = extHeader(260, false);
    std::vector<uint8_t> big = {uint8_t(mh), uint8_t(mh >> 8), uint8_t(me), uint8_t(me >> 8)};
    for (unsigned i = 0; i < 260; ++i) big.push_back(uint8_t(i));
    Line line;
    line.idle();
    line.packet(Sop, big);
    line.idle();
    line.levels.resize(uint32_t(50e-6 * 1e7) + uint32_t((84 + 257 * 10 + 3) * line.bitPoints));
    decode(line, 10000000, 0, true);
    TEST_ASSERT_EQUAL_UINT(2, result.count());
    TEST_ASSERT_TRUE(UsbPdDecoder::continues(result.event(0)));
    TEST_ASSERT_TRUE(result.event(0).flags & NotChecked);
    Settings settings;
    settings.protocol = Protocol::UsbPd;
    TableText::Line text;
    TEST_ASSERT_TRUE(TableText::detail(result, 0, settings, 6, text));
    TEST_ASSERT_EQUAL_STRING("CRC not received", text);
    TEST_ASSERT_TRUE(TableText::detail(result, 1, settings, 6, text));
    TEST_ASSERT_EQUAL_STRING("CRC not received", text);
    // A whole long message: crc_model and crc_state both on the CONT row only.
    Line whole;
    whole.idle();
    whole.packet(Sop, big);
    whole.idle();
    decode(whole, 10000000, 0, true);
    result.status = DecodeStatus::Done;
    result.samples = result.processed = whole.points();
    exporting::DecodeCsvStream stream;
    exporting::CsvContext context;
    context.lines[0].role = "CC";
    context.lineCount = 1;
    TEST_ASSERT_TRUE(stream.begin(result, context));
    std::string csv;
    uint8_t chunk[64];
    for (size_t n; (n = stream.read(chunk, sizeof chunk)) != 0;) csv.append(reinterpret_cast<const char *>(chunk), n);
    TEST_ASSERT_TRUE(stream.done());
    size_t models = 0;
    for (size_t at = 0; (at = csv.find(",crc32,", at)) != std::string::npos; ++at) ++models;
    TEST_ASSERT_EQUAL_UINT_MESSAGE(1, models, csv.c_str());
    TEST_ASSERT_NOT_NULL(std::strstr(csv.c_str(), ",crc32,ok,"));
}
// Every Detail line fits its 43 columns whole: a failed CRC with the bit rate, the longest headers.
void test_detail_lines_fit() {
    Line line;
    line.idle();
    const uint8_t doublePrimeDebug[4] = {S1, R2, S3, S2};
    line.message(doublePrimeDebug, header(3, 0, 7, true), {}, false); // Bad CRC.
    line.idle(30);
    const uint16_t h = uint16_t(header(17, 1, 7, true, true) | 1u << 15), eh = extHeader(511, true, 15, true);
    line.packet(Sop, {uint8_t(h), uint8_t(h >> 8), uint8_t(eh), uint8_t(eh >> 8), 0, 0});
    line.idle();
    decode(line);
    TEST_ASSERT_EQUAL_UINT(2, result.count());
    Settings settings;
    settings.protocol = Protocol::UsbPd;
    TableText::Line text;
    TEST_ASSERT_TRUE(TableText::detail(result, 0, settings, 6, text));
    TEST_ASSERT_EQUAL_STRING_LEN("CRC bad rx ", text, 11);
    TEST_ASSERT_EQUAL_UINT(33, std::strlen(text));
    TEST_ASSERT_TRUE(TableText::detail(result, 0, settings, 7, text));
    TEST_ASSERT_NOT_NULL_MESSAGE(std::strstr(text, "kbit/s CC CH1"), text);
    TEST_ASSERT_TRUE(TableText::detail(result, 1, settings, 5, text));
    TEST_ASSERT_EQUAL_STRING("SOP rev 3.x id 7 Source DFP", text);
    TEST_ASSERT_TRUE(TableText::detail(result, 1, settings, 8, text));
    TEST_ASSERT_EQUAL_STRING("chunk 15 request, data size 511", text);
}
// Type-C with a 1.5 A or 3.0 A Rp: CC idles above the threshold. The transmitter drives low after EOP
// (tHoldLowBMC) and releases CC up to tEndDriveBMC (23 us) later; the next packet may follow 25 us after
// the last bit (tInterFrameGap), so the release edge may come 5 us (1.5 bit) before its preamble.
void test_idle_high_release_edges() {
    for (const double release : {1.0, 3.0, 8.0, 20.0, 23.0}) {
        Line line;
        line.level = 1;
        line.releaseUs = release;
        line.idle();
        line.message(Sop, header(1, 1, 0, true, true), {fixedPdo(5000, 3000)});
        line.idle(25 - release);
        const uint32_t second = line.points();
        line.message(Sop, header(1, 0, 0, false));
        line.idle(25 - release);
        line.message(Sop, header(6, 0, 1, true));
        line.idle();
        decode(line);
        char where[16];
        std::snprintf(where, sizeof where, "%.0f us", release);
        TEST_ASSERT_EQUAL_UINT_MESSAGE(3, result.count(), where);
        for (unsigned i = 0; i < 3; ++i) {
            TEST_ASSERT_EQUAL_HEX8_MESSAGE(UsbPdMessage, result.event(i).kind, where);
            TEST_ASSERT_EQUAL_HEX16_MESSAGE(0, result.event(i).flags & (Problems | SyncError), where);
        }
        TEST_ASSERT_UINT32_WITHIN_MESSAGE(2, second, result.event(1).first, where); // Its preamble, not the release.
        TEST_ASSERT_UINT32_WITHIN_MESSAGE(10, 533, UsbPdDecoder::bitQ4(result.event(1)), where);
    }
}
// A record that ends just after a whole packet (its last bit ended low, no edge after it) is not cut.
void test_record_ends_after_packet() {
    // A message whose EOP ends low: no edge after its last bit, which began at the last edge (end() then
    // adds none: the line is a whole bit low after it, not the quarter bit end() holds after its own edge).
    Line line;
    uint32_t lastEdge = 0;
    unsigned id = 0;
    for (; id < 8; ++id) {
        line = Line();
        line.idle();
        line.message(Sop, header(3, 0, id, true));
        for (const auto &t : line.transitions()) lastEdge = t.index;
        if (line.points() - lastEdge > uint32_t(0.9 * line.bitPoints)) break;
    }
    TEST_ASSERT_TRUE(id < 8);
    // 1.5 bit times after that edge: the bit is whole (the edge after it is 0.25 overdue).
    line.levels.resize(lastEdge + uint32_t(1.5 * line.bitPoints));
    decode(line);
    TEST_ASSERT_EQUAL_UINT(1, result.count());
    TEST_ASSERT_EQUAL_HEX16(0, result.event(0).flags & Problems);
    // 1.1 bit times: the record may end inside that bit, which would be a 1. Cut.
    line.levels.resize(lastEdge + uint32_t(1.1 * line.bitPoints));
    decode(line);
    TEST_ASSERT_EQUAL_UINT(1, result.count());
    TEST_ASSERT_TRUE(result.event(0).flags & DecodeEvent::Cut);
}
// A pulse far shorter than half a bit inside a packet (ringing) is reported, and does not drag the bit
// time estimate.
void test_glitch_inside_packet() {
    Line line;
    line.idle();
    line.message(Sop, header(1, 1, 0, true, true), {fixedPdo(5000, 3000)});
    line.idle();
    const uint32_t at = 500 + uint32_t(100.25 * line.bitPoints); // Inside a data bit (after 84 + 16 bits).
    line.levels[at] ^= 1; line.levels[at + 1] ^= 1;
    decode(line);
    TEST_ASSERT_EQUAL_UINT(1, result.count());
    TEST_ASSERT_TRUE(result.event(0).flags & (SyncError | CheckFailed | Framing));
}
void test_slowest_sample_rate() { // 1.2 MS/s: 4 points a bit.
    Line line = contract(1.2e6 / 300000.0);
    decode(line, 1200000);
    TEST_ASSERT_EQUAL_UINT(6, result.count());
    for (unsigned i = 0; i < 6; ++i) TEST_ASSERT_FALSE(result.event(i).flags & (ErrorFlags | NotChecked));
}
// EPR_Source_Capabilities' 36 bytes of data (9 PDOs): SPR 1..7 with unused positions 0 (§6.5.15.1), PDO 7
// split between chunk 0 (26 bytes) and chunk 1, then EPR 8 (28 V, `ma8`) and 9. Chunk `n`, message ID `id`.
std::vector<uint8_t> eprChunk(unsigned n, unsigned id, unsigned ma8 = 5000) {
    const uint32_t eprAvs = 3u << 30 | 1u << 28 | (28000u / 100u) << 17 | (15000u / 100u) << 8 | 140u;
    std::vector<uint8_t> data;
    for (uint32_t pdo : {fixedPdo(5000, 3000), fixedPdo(9000, 3000), fixedPdo(15000, 3000), fixedPdo(20000, 5000), 0u, 0u,
                         ppsPdo(3300, 21000, 5000), fixedPdo(28000, ma8), eprAvs})
        for (unsigned i = 0; i < 4; ++i) data.push_back(uint8_t(pdo >> 8 * i));
    const unsigned from = n * 26u, length = data.size() - from < 26u ? unsigned(data.size()) - from : 26u;
    const unsigned objects = (2u + length + 3u) / 4u;
    const uint16_t h = uint16_t(header(17, objects, id, true) | 1u << 15), e = extHeader(unsigned(data.size()), true, n);
    std::vector<uint8_t> bytes = {uint8_t(h), uint8_t(h >> 8), uint8_t(e), uint8_t(e >> 8)};
    bytes.insert(bytes.end(), data.begin() + from, data.begin() + from + length);
    while (bytes.size() < 2u + 4u * objects) bytes.push_back(0); // Padding: the last chunk only.
    return bytes;
}
void test_extended_messages() {
    // Status (type 2), chunked, 7 bytes of data: 2 + 7 + 3 padding = 3 data objects.
    std::vector<uint8_t> status = {0, 0, 0, 0};
    const uint16_t sh = uint16_t(header(2, 3, 0, true) | 1u << 15), se = extHeader(7, true);
    status = {uint8_t(sh), uint8_t(sh >> 8), uint8_t(se), uint8_t(se >> 8), 25, 0, 0, 0, 0, 0, 0, 0, 0, 0};
    // EPR_Source_Capabilities (17), chunk 0: extended header and 26 bytes of data, 7 data objects.
    std::vector<uint8_t> epr = eprChunk(0, 1);
    // An unchunked Manufacturer_Info (7) of the most data: 260 bytes, 268 on the wire.
    const uint16_t mh = uint16_t(header(7, 0, 2, true) | 1u << 15), me = extHeader(260, false);
    std::vector<uint8_t> big = {uint8_t(mh), uint8_t(mh >> 8), uint8_t(me), uint8_t(me >> 8)};
    for (unsigned i = 0; i < 260; ++i) big.push_back(uint8_t(i));
    // Vendor_Defined_Extended is type 30 (Table 6.53).
    const uint16_t vh = uint16_t(header(30, 1, 3, true) | 1u << 15), ve = extHeader(2, true);
    std::vector<uint8_t> vdm = {uint8_t(vh), uint8_t(vh >> 8), uint8_t(ve), uint8_t(ve >> 8), 0xAA, 0x55};
    Line line;
    line.idle();
    for (const auto *bytes : {&status, &epr, &big, &vdm}) { line.packet(Sop, *bytes); line.idle(30); }
    // An extended message without its extended header: framing.
    const uint16_t bh = uint16_t(header(2, 0, 4, true) | 1u << 15);
    line.packet(Sop, {uint8_t(bh), uint8_t(bh >> 8)});
    line.idle();
    decode(line);
    TEST_ASSERT_EQUAL_UINT(6, result.count()); // The 264 bytes in two rows.
    for (unsigned i = 0; i < 5; ++i) {
        TEST_ASSERT_EQUAL_HEX8(UsbPdMessage, result.event(i).kind);
        TEST_ASSERT_FALSE(result.event(i).flags & (ErrorFlags | NotChecked | DecodeEvent::Cut | Truncated));
    }
    TEST_ASSERT_EQUAL_STRING("Status", UsbPdDecoder::messageName(sh));
    TEST_ASSERT_EQUAL_STRING("VDM_Ext", UsbPdDecoder::messageName(vh));
    TEST_ASSERT_NULL(UsbPdDecoder::messageName(uint16_t(header(19, 1, 0, true) | 1u << 15)));
    // 264 bytes: the first 255, then a CONT segment of the same group with the other 9 and the CRC.
    const auto &first = result.event(2), &rest = result.event(3);
    TEST_ASSERT_TRUE(UsbPdDecoder::continues(first));
    TEST_ASSERT_FALSE(UsbPdDecoder::crcCompared(first));
    TEST_ASSERT_EQUAL_UINT(255, first.count);
    TEST_ASSERT_TRUE(rest.flags & DecodeEvent::Continued);
    TEST_ASSERT_EQUAL_UINT(9, rest.count);
    TEST_ASSERT_EQUAL_UINT8(groupOf(first), groupOf(rest));
    TEST_ASSERT_EQUAL_UINT32(first.last, rest.first);
    TEST_ASSERT_EQUAL_UINT8(251, result.pool(uint16_t(rest.payload))[0]); // Byte 256: data byte 251.
    uint32_t rx = 0, calc = 0;
    TEST_ASSERT_TRUE(UsbPdDecoder::crc(result, rest, rx, calc));
    TEST_ASSERT_EQUAL_HEX32(calc, rx);
    TEST_ASSERT_EQUAL_UINT(0, UsbPdDecoder::objects(result, rest));
    TEST_ASSERT_TRUE(result.event(5).flags & Framing);
    uint32_t pdo = 0;
    TEST_ASSERT_EQUAL_UINT(6, UsbPdDecoder::objects(result, result.event(1)));
    TEST_ASSERT_TRUE(UsbPdDecoder::object(result, result.event(1), 3, pdo));
    TEST_ASSERT_EQUAL_HEX32(fixedPdo(20000, 5000), pdo);
    Settings settings;
    settings.protocol = Protocol::UsbPd;
    TableText::Line text;
    TEST_ASSERT_TRUE(TableText::detail(result, 0, settings, 8, text)); // Header, CRC, bit rate, then this.
    TEST_ASSERT_EQUAL_STRING("chunk 0, data size 7", text);
    TEST_ASSERT_TRUE(TableText::detail(result, 2, settings, 8, text));
    TEST_ASSERT_EQUAL_STRING("unchunked, data size 260", text);
    TEST_ASSERT_TRUE(TableText::detail(result, 2, settings, 6, text));
    TEST_ASSERT_EQUAL_STRING("CRC in the CONT row after it", text);
    TEST_ASSERT_TRUE(TableText::detail(result, 3, settings, 5, text));
    TEST_ASSERT_EQUAL_STRING("bytes 256-264 of the message", text);
    TEST_ASSERT_TRUE(TableText::detail(result, 3, settings, 6, text));
    TEST_ASSERT_NOT_NULL_MESSAGE(std::strstr(text, " ok"), text);
    TEST_ASSERT_EQUAL_STRING("CONT", TableText::code(result, 3)); // Not an error: "ok" and "CONT".
    bool dump = false; // The CONT row's hex dump numbers its bytes from 255 (0-based in the message).
    for (unsigned n = 5; TableText::detail(result, 3, settings, n, text); ++n) dump = dump || !std::strncmp(text, "255", 3);
    TEST_ASSERT_TRUE(dump);
    TEST_ASSERT_EQUAL_STRING("ok", TableText::code(result, 2));
    char label[16];
    TableText::label(result, 2, label, sizeof label);
    TEST_ASSERT_EQUAL_STRING("Mfr_Info", label);
    TableText::label(result, 3, label, sizeof label);
    TEST_ASSERT_EQUAL_STRING("+Mfr_Info", label);
    TEST_ASSERT_TRUE(TableText::detail(result, 1, settings, 12, text));
    TEST_ASSERT_EQUAL_STRING("PDO4 20V 5A", text);
    TEST_ASSERT_TRUE(TableText::detail(result, 1, settings, 13, text));
    TEST_ASSERT_EQUAL_STRING("PDO5 empty", text); // An unused SPR position (§6.5.15.1).
    TableText::row(result, 1, TableText::unit(result), false, text);
    TEST_ASSERT_NULL_MESSAGE(std::strstr(text, "empty"), text); // Left out of the row.
}
// A chunked EPR_Source_Capabilities exchange (§6.2.1.2.2): chunk 0, the Sink's request for chunk 1,
// chunk 1. A later Request finds its PDO in either chunk, or split across both.
void test_epr_capabilities_in_chunks() {
    const uint16_t rh = uint16_t(header(17, 1, 1, false) | 1u << 15), re = extHeader(0, true, 1, true);
    Line line;
    line.idle();
    line.packet(Sop, eprChunk(0, 1));
    line.idle(30);
    line.packet(Sop, {uint8_t(rh), uint8_t(rh >> 8), uint8_t(re), uint8_t(re >> 8), 0, 0});
    line.idle(30);
    line.packet(Sop, eprChunk(1, 2));
    line.idle(30);
    for (uint32_t rdo : {fixedRdo(8, 5000, 5000), 7u << 28 | (9000u / 20u) << 9 | (3000u / 50u), fixedRdo(3, 3000, 3000)}) {
        line.message(Sop, header(2, 1, 0, false), {rdo});
        line.idle(30);
    }
    decode(line);
    TEST_ASSERT_EQUAL_UINT(6, result.count());
    for (unsigned i = 0; i < 6; ++i) TEST_ASSERT_EQUAL_HEX16(0, result.event(i).flags & Problems);
    TEST_ASSERT_EQUAL_UINT(0, UsbPdDecoder::objects(result, result.event(1))); // The request for chunk 1.
    TEST_ASSERT_EQUAL_HEX32(fixedPdo(28000, 5000), UsbPdDecoder::requestedPdo(result, 3));             // Chunk 1.
    TEST_ASSERT_EQUAL_HEX32(ppsPdo(3300, 21000, 5000), UsbPdDecoder::requestedPdo(result, 4));          // Split.
    TEST_ASSERT_EQUAL_HEX32(fixedPdo(15000, 3000), UsbPdDecoder::requestedPdo(result, 5));              // Chunk 0.
    TEST_ASSERT_EQUAL_UINT(0, UsbPdDecoder::requestedPdo(result, 2)); // Not a Request.
    // Chunk 1's EPR PDOs, from its first whole one (PDO 8); the chunk in the row.
    TEST_ASSERT_EQUAL_UINT(2, UsbPdDecoder::objects(result, result.event(2)));
    TEST_ASSERT_EQUAL_UINT(7, UsbPdDecoder::firstObject(result, result.event(2)));
    uint32_t pdo = 0;
    TEST_ASSERT_TRUE(UsbPdDecoder::object(result, result.event(2), 0, pdo));
    TEST_ASSERT_EQUAL_HEX32(fixedPdo(28000, 5000), pdo);
    Settings settings;
    settings.protocol = Protocol::UsbPd;
    TableText::Line text;
    TEST_ASSERT_TRUE(TableText::detail(result, 2, settings, 9, text));
    TEST_ASSERT_EQUAL_STRING("PDO8 28V 5A", text);
    TableText::row(result, 2, TableText::unit(result), false, text);
    TEST_ASSERT_NOT_NULL_MESSAGE(std::strstr(text, "EPR_Src_Cap c1~"), text); // 20 columns: the PDOs in Detail.
    TableText::row(result, 1, TableText::unit(result), false, text);
    TEST_ASSERT_NOT_NULL_MESSAGE(std::strstr(text, "EPR_Src_Cap req c1"), text);
    TEST_ASSERT_TRUE(TableText::detail(result, 1, settings, 8, text));
    TEST_ASSERT_EQUAL_STRING("chunk 1 request, data size 0", text);
    // New capabilities (28 V 3 A) whose chunk 0 was received with a bad CRC: not the older ones (5 A),
    // nor older chunks spliced with newer.
    Line stale;
    stale.idle();
    stale.packet(Sop, eprChunk(0, 1));
    stale.idle(30);
    stale.packet(Sop, eprChunk(1, 2));
    stale.idle(30);
    stale.packet(Sop, eprChunk(0, 3, 3000), false);
    stale.idle(30);
    stale.packet(Sop, eprChunk(1, 4, 3000));
    stale.idle(30);
    for (uint32_t rdo : {fixedRdo(8, 3000, 3000), 7u << 28 | (9000u / 20u) << 9 | (3000u / 50u)}) {
        stale.message(Sop, header(2, 1, 0, false), {rdo});
        stale.idle(30);
    }
    // Then chunk 0 again, received whole: a retry; with chunk 1 after it, the new capabilities are known.
    stale.packet(Sop, eprChunk(0, 5, 3000));
    stale.idle(30);
    stale.packet(Sop, eprChunk(1, 6, 3000));
    stale.idle(30);
    stale.packet(Sop, eprChunk(1, 6, 3000)); // A retry of chunk 1: its MessageID.
    stale.idle(30);
    stale.message(Sop, header(2, 1, 0, false), {fixedRdo(8, 3000, 3000)});
    stale.idle();
    decode(stale);
    TEST_ASSERT_EQUAL_UINT(10, result.count());
    TEST_ASSERT_EQUAL_HEX32(0, UsbPdDecoder::requestedPdo(result, 4));
    TEST_ASSERT_EQUAL_HEX32(0, UsbPdDecoder::requestedPdo(result, 5));
    TEST_ASSERT_EQUAL_HEX32(fixedPdo(28000, 3000), UsbPdDecoder::requestedPdo(result, 9));
    // New capabilities whose chunk 0 was not captured at all: chunk 1 of the older ones before it (another
    // MessageID) is not taken for a retry, nor their chunk 0 spliced in for the split PDO 7.
    Line missing;
    missing.idle();
    missing.packet(Sop, eprChunk(0, 1));
    missing.idle(30);
    missing.packet(Sop, eprChunk(1, 2));
    missing.idle(30);
    missing.packet(Sop, eprChunk(1, 4, 3000));
    missing.idle(30);
    for (uint32_t rdo : {fixedRdo(8, 3000, 3000), 7u << 28 | (9000u / 20u) << 9 | (3000u / 50u)}) {
        missing.message(Sop, header(2, 1, 0, false), {rdo});
        missing.idle(30);
    }
    decode(missing);
    TEST_ASSERT_EQUAL_UINT(5, result.count());
    TEST_ASSERT_EQUAL_HEX32(0, UsbPdDecoder::requestedPdo(result, 3));
    TEST_ASSERT_EQUAL_HEX32(0, UsbPdDecoder::requestedPdo(result, 4));
    // Chunk 0 cut after its CRC, before EOP: the CRC is checked, and not taken for data (nor a PDO 7).
    Line cut;
    cut.idle();
    cut.packet(Sop, eprChunk(0, 1));
    cut.levels.resize(uint32_t(50e-6 * 1e7) + uint32_t((84 + 34 * 10 + 2) * cut.bitPoints));
    decode(cut);
    TEST_ASSERT_EQUAL_UINT(1, result.count());
    const auto &e = result.event(0);
    TEST_ASSERT_TRUE(e.flags & DecodeEvent::Cut);
    TEST_ASSERT_FALSE(e.flags & (CheckFailed | NotChecked));
    TEST_ASSERT_EQUAL_UINT(30, e.count);
    TEST_ASSERT_EQUAL_UINT(6, UsbPdDecoder::objects(result, e));
    // Chunked with no data object (not allowed) and no EOP: not checked over the header alone.
    const uint16_t bh = uint16_t(header(2, 0, 0, true) | 1u << 15), be = extHeader(4, true);
    Line bad;
    bad.idle();
    bad.preamble();
    bad.set(Sop);
    for (uint8_t b : {uint8_t(bh), uint8_t(bh >> 8), uint8_t(be), uint8_t(be >> 8), uint8_t(0x12), uint8_t(0x34)}) bad.byte(b);
    bad.end();
    bad.idle();
    decode(bad);
    TEST_ASSERT_EQUAL_UINT(1, result.count());
    TEST_ASSERT_TRUE(result.event(0).flags & NotChecked);
}
// Retries (§6.6.1) in a capabilities exchange: a damaged attempt replaced by a whole one with its
// MessageID is passed over; a damaged message of another MessageID ends the search (not known).
void test_capabilities_retries() {
    const uint16_t rh = uint16_t(header(17, 1, 1, false) | 1u << 15), re = extHeader(0, true, 1, true);
    const std::vector<uint8_t> requestChunk = {uint8_t(rh), uint8_t(rh >> 8), uint8_t(re), uint8_t(re >> 8), 0, 0};
    const uint32_t request8 = fixedRdo(8, 3000, 3000);
    struct Packet {
        std::vector<uint8_t> bytes;
        bool good;
    };
    auto run = [&](std::initializer_list<Packet> packets) {
        Line line;
        line.idle();
        for (const auto &p : packets) { line.packet(Sop, p.bytes, p.good); line.idle(30); }
        line.message(Sop, header(2, 1, 0, false), {request8});
        line.idle();
        decode(line);
        TEST_ASSERT_EQUAL_UINT(packets.size() + 1, result.count());
        return UsbPdDecoder::requestedPdo(result, result.count() - 1);
    };
    const uint32_t pdo8 = fixedPdo(28000, 5000);
    // Chunk 1 damaged, then its retry whole: known.
    TEST_ASSERT_EQUAL_HEX32(pdo8, run({{eprChunk(0, 0), true}, {eprChunk(1, 1), false}, {eprChunk(1, 1), true}}));
    // The Sink's Request Chunk (MessageID 1) damaged, then retried; the Source's chunks (2, 3) whole: known.
    TEST_ASSERT_EQUAL_HEX32(pdo8, run({{eprChunk(0, 2), true}, {requestChunk, false}, {requestChunk, true}, {eprChunk(1, 3), true}}));
    // A whole chunk 0, then its retry damaged (the GoodCRC lost, say): known from the first.
    TEST_ASSERT_EQUAL_HEX32(pdo8, run({{eprChunk(0, 0), true}, {eprChunk(1, 1), true}, {eprChunk(1, 1), false}}));
    // Chunk 1 damaged with no retry: not known.
    TEST_ASSERT_EQUAL_HEX32(0, run({{eprChunk(0, 0), true}, {eprChunk(1, 1), false}}));
    // An unchunked EPR_Source_Capabilities, then chunk 1 of another (its chunk 0 not captured): not
    // known, the unchunked one's bytes not taken for chunk 0's.
    std::vector<uint8_t> unchunked = eprChunk(0, 0);
    const std::vector<uint8_t> chunk1 = eprChunk(1, 1);
    unchunked.resize(4 + 26);
    unchunked.insert(unchunked.end(), chunk1.begin() + 4, chunk1.begin() + 4 + 10);
    const uint16_t uh = uint16_t(header(17, 0, 0, true) | 1u << 15), ue = extHeader(36, false);
    unchunked[0] = uint8_t(uh); unchunked[1] = uint8_t(uh >> 8); unchunked[2] = uint8_t(ue); unchunked[3] = uint8_t(ue >> 8);
    TEST_ASSERT_EQUAL_HEX32(pdo8, run({{unchunked, true}}));
    TEST_ASSERT_EQUAL_HEX32(0, run({{unchunked, true}, {eprChunk(1, 2, 3000), true}}));
    // Source_Capabilities: a newer one damaged (another MessageID) hides the older.
    const auto srcCap = [](unsigned id, unsigned ma) {
        const uint16_t h = header(1, 2, id, true, true);
        std::vector<uint8_t> bytes = {uint8_t(h), uint8_t(h >> 8)};
        for (uint32_t pdo : {fixedPdo(5000, 3000), fixedPdo(9000, ma)})
            for (unsigned i = 0; i < 4; ++i) bytes.push_back(uint8_t(pdo >> 8 * i));
        return bytes;
    };
    Line line;
    line.idle();
    line.packet(Sop, srcCap(1, 3000));
    line.idle(30);
    line.packet(Sop, srcCap(2, 2000), false);
    line.idle(30);
    line.message(Sop, header(2, 1, 0, false), {fixedRdo(2, 2000, 2000)});
    line.idle();
    decode(line);
    TEST_ASSERT_EQUAL_UINT(3, result.count());
    TEST_ASSERT_EQUAL_HEX32(0, UsbPdDecoder::requestedPdo(result, 2));
}
// The storage running out after a long message's first segment: it stays, cut, with no CONT promised.
void test_long_message_at_storage_end() {
    const uint16_t mh = uint16_t(header(7, 0, 2, true) | 1u << 15), me = extHeader(260, false);
    std::vector<uint8_t> big = {uint8_t(mh), uint8_t(mh >> 8), uint8_t(me), uint8_t(me >> 8)};
    for (unsigned i = 0; i < 260; ++i) big.push_back(uint8_t(i));
    Line line;
    line.idle();
    line.packet(Sop, big);
    line.idle();
    UsbPdDecoder decoder;
    const Rational rate{10000000, 1};
    TEST_ASSERT_TRUE(decoder.configure(rate));
    result.reset(RecordKey{}, 0, Protocol::UsbPd);
    result.samplesPerSecond = rate;
    DecodeEvent filler; // Leaves the pool room for 255 bytes and a few: not for the rest and the CRC.
    filler.kind = UsbPdFragment;
    filler.payload = result.reserve(ResultSet::Pool - 255 - 10);
    TEST_ASSERT_NOT_EQUAL(0xFFFF, filler.payload);
    filler.count = 1;
    TEST_ASSERT_TRUE(result.append(filler));
    decoder.start(result, line.levels[0]);
    const auto t = line.transitions();
    decoder.feed(t.data(), unsigned(t.size()), result);
    decoder.finish(line.points(), result);
    TEST_ASSERT_EQUAL_UINT(2, result.count());
    const auto &e = result.event(1);
    TEST_ASSERT_EQUAL_UINT(255, e.count);
    TEST_ASSERT_FALSE(UsbPdDecoder::continues(e));
    TEST_ASSERT_TRUE(e.flags & DecodeEvent::Cut);
    TEST_ASSERT_TRUE(e.flags & Truncated);
    TEST_ASSERT_TRUE(e.flags & NotChecked);
    TEST_ASSERT_FALSE(e.flags & CheckFailed);
    Settings settings;
    settings.protocol = Protocol::UsbPd;
    TableText::Line text;
    TEST_ASSERT_TRUE(TableText::detail(result, 1, settings, 6, text));
    TEST_ASSERT_EQUAL_STRING("CRC not received", text);
}
// Requests for every kind of supply (§6.4.2), EPR_Request with the PDO it carries, and a Request whose
// capabilities came before a Hard Reset (or were not captured): its PDO is not known.
void test_requests() {
    const uint32_t sprAvs = 3u << 30 | 2u << 28 | (3000u / 10u) << 10 | (2250u / 10u);
    char t[40];
    UsbPdDecoder::rdoText(4u << 28 | (12000u / 25u) << 9 | (2000u / 50u), sprAvs, t, sizeof t);
    TEST_ASSERT_EQUAL_STRING("#4 12V 2A", t);
    UsbPdDecoder::rdoText(4u << 28 | (12000u / 25u) << 9 | (2000u / 50u), 3u << 30 | 3u << 28, t, sizeof t);
    TEST_ASSERT_EQUAL_STRING("#4 ? 4003C028", t); // A reserved APDO: not read.
    UsbPdDecoder::rdoText(fixedRdo(2, 3000, 3000), 0, t, sizeof t);
    TEST_ASSERT_EQUAL_STRING("#2 ? 2004B12C", t);  // The PDO not known.
    const uint32_t eprAvs = 3u << 30 | 1u << 28 | (28000u / 100u) << 17 | (15000u / 100u) << 8 | 140u;
    Line line;
    line.idle();
    line.message(Sop, header(1, 2, 0, true, true), {fixedPdo(5000, 3000), fixedPdo(9000, 3000)});
    line.idle(30);
    line.message(Sop, header(9, 2, 1, false), {8u << 28 | (24000u / 25u) << 9 | (5000u / 50u), eprAvs});
    line.idle(30);
    line.preamble(); line.set(Hard); line.end(); line.idle(30);
    line.message(Sop, header(2, 1, 0, false), {fixedRdo(2, 3000, 3000)});
    line.idle();
    decode(line);
    TEST_ASSERT_EQUAL_UINT(4, result.count());
    TableText::Line text;
    TableText::row(result, 1, TableText::unit(result), false, text);
    TEST_ASSERT_NOT_NULL_MESSAGE(std::strstr(text, "EPR_Req #8 24V 5A"), text);
    TableText::row(result, 3, TableText::unit(result), false, text);
    TEST_ASSERT_NOT_NULL_MESSAGE(std::strstr(text, "Request #2 ?"), text); // Not the capabilities before the reset.
}
// A Src_Cap cut by the record after one PDO: the Detail shows the PDO it has, no empty lines.
void test_cut_message_detail() {
    Line line;
    line.idle();
    line.message(Sop, header(1, 7, 0, true, true), {fixedPdo(5000, 3000), fixedPdo(9000, 3000), fixedPdo(12000, 3000),
                                                     fixedPdo(15000, 3000), fixedPdo(20000, 3000), 0, 0});
    line.levels.resize(500 + uint32_t((84 + 10 * 6 + 5) * line.bitPoints)); // Header and one PDO.
    decode(line);
    TEST_ASSERT_EQUAL_UINT(1, result.count());
    TEST_ASSERT_TRUE(result.event(0).flags & DecodeEvent::Cut);
    Settings settings;
    settings.protocol = Protocol::UsbPd;
    TableText::Line text;
    TEST_ASSERT_TRUE(TableText::detail(result, 0, settings, 8, text));
    TEST_ASSERT_EQUAL_STRING("PDO1 5V 3A", text);
    unsigned more = 0; // The lines after it (quality, data): none blank.
    for (unsigned line = 9; TableText::detail(result, 0, settings, line, text); ++line, ++more)
        TEST_ASSERT_NOT_EQUAL(0, std::strlen(text));
    TEST_ASSERT_NOT_EQUAL(0, more);
}
void test_crc_and_length_errors() {
    Line line;
    line.idle();
    line.message(Sop, header(3, 0, 1, true), {}, false); // Bad CRC.
    line.idle(30);
    // A header that says one data object, with two sent: the CRC falls elsewhere and EOP comes late.
    line.packet(Sop, {uint8_t(header(1, 1, 2, true)), uint8_t(header(1, 1, 2, true) >> 8), 1, 2, 3, 4, 5, 6, 7, 8});
    line.idle();
    decode(line);
    TEST_ASSERT_EQUAL_UINT(2, result.count());
    TEST_ASSERT_TRUE(result.event(0).flags & CheckFailed);
    TEST_ASSERT_EQUAL_STRING("CRC", TableText::code(result.event(0)));
    TEST_ASSERT_TRUE(result.event(1).flags & Framing);
}
void test_record_edges() {
    Line line;
    line.idle();
    line.message(Sop, header(3, 0, 1, true));
    line.idle(30);
    const uint32_t second = line.points();
    line.message(Sop, header(4, 0, 2, true));
    line.idle();
    // Begins 20 bits into the second message's preamble, ends inside its data: cut at both ends.
    Line cut = line;
    cut.levels.resize(second + uint32_t(100 * line.bitPoints));
    decode(cut, 10000000, second + uint32_t(20 * line.bitPoints));
    TEST_ASSERT_EQUAL_UINT(1, result.count());
    const auto &e = result.event(0);
    TEST_ASSERT_EQUAL_HEX8(UsbPdMessage, e.kind);
    TEST_ASSERT_TRUE(e.flags & DecodeEvent::Cut);
    TEST_ASSERT_TRUE(e.flags & NotChecked);
    // From the middle of the first message's preamble to the end: it decodes, flagged Cut at its start.
    decode(line, 10000000, uint32_t(10.5 * line.bitPoints) + uint32_t(50e-6 * 1e7));
    TEST_ASSERT_EQUAL_UINT(2, result.count());
    TEST_ASSERT_EQUAL_HEX16(header(3, 0, 1, true), UsbPdDecoder::header(result.event(0)));
    TEST_ASSERT_FALSE(result.event(0).flags & (ErrorFlags | NotChecked));
    TEST_ASSERT_TRUE(result.event(0).flags & DecodeEvent::Cut);
    assertMessage(1, UsbPdDecoder::SopPlain, header(4, 0, 2, true), 0);
    // A Hard Reset whose preamble began before the record: Cut as well.
    Line reset;
    reset.idle();
    reset.preamble();
    reset.set(Hard);
    reset.end();
    reset.idle();
    decode(reset, 10000000, uint32_t(50e-6 * 1e7) + uint32_t(10.5 * reset.bitPoints));
    TEST_ASSERT_EQUAL_UINT(1, result.count());
    TEST_ASSERT_EQUAL_HEX8(UsbPdReset, result.event(0).kind);
    TEST_ASSERT_TRUE(result.event(0).flags & DecodeEvent::Cut);
}
void test_polarity_and_noise() {
    Line line = contract();
    for (auto &l : line.levels) l ^= 1; // BMC does not depend on the polarity.
    decode(line);
    TEST_ASSERT_EQUAL_UINT(6, result.count());
    assertMessage(0, UsbPdDecoder::SopPlain, header(1, 3, 0, true, true), 3);
    Line noise; // A burst of 1s without an ordered set: a fragment.
    noise.idle();
    for (unsigned i = 0; i < 40; ++i) noise.bit(1);
    noise.idle();
    decode(noise);
    TEST_ASSERT_EQUAL_UINT(1, result.count());
    TEST_ASSERT_EQUAL_HEX8(UsbPdFragment, result.event(0).kind);
    TEST_ASSERT_TRUE(result.event(0).flags & SyncError);
    Line attach; // One edge (a CC level change): nothing.
    attach.idle(); attach.level = 1; attach.idle();
    decode(attach);
    TEST_ASSERT_EQUAL_UINT(0, result.count());
}
void test_pdo_and_rdo_text() {
    char t[40];
    UsbPdDecoder::pdoText(fixedPdo(5000, 3000), t, sizeof t);
    TEST_ASSERT_EQUAL_STRING("5V 3A", t);
    UsbPdDecoder::pdoText(fixedPdo(20000, 2250), t, sizeof t);
    TEST_ASSERT_EQUAL_STRING("20V 2.25A", t);
    UsbPdDecoder::pdoText(ppsPdo(3300, 21000, 5000), t, sizeof t);
    TEST_ASSERT_EQUAL_STRING("PPS 3.3-21V 5A", t);
    UsbPdDecoder::pdoText(2u << 30 | (12000u / 50u) << 20 | (5000u / 50u) << 10 | 200u, t, sizeof t);
    TEST_ASSERT_EQUAL_STRING("Var 5-12V 2A", t);
    UsbPdDecoder::pdoText(1u << 30 | (12000u / 50u) << 20 | (5000u / 50u) << 10 | 120u, t, sizeof t);
    TEST_ASSERT_EQUAL_STRING("Bat 5-12V 30W", t);
    UsbPdDecoder::rdoText(fixedRdo(2, 1500, 3000), fixedPdo(9000, 3000), t, sizeof t);
    TEST_ASSERT_EQUAL_STRING("#2 9V 1.5A", t);
    UsbPdDecoder::rdoText(ppsRdo(3, 8400, 2000), ppsPdo(3300, 11000, 3000), t, sizeof t);
    TEST_ASSERT_EQUAL_STRING("#3 8.4V 2A", t);
    UsbPdDecoder::rdoText(fixedRdo(1, 500, 500), 0, t, sizeof t);
    TEST_ASSERT_EQUAL_STRING("#1 ? 1000C832", t); // The PDO not known: the RDO as it is.
}
void test_table_and_csv_texts() {
    decode(contract(), 10000000, 0, true);
    result.status = DecodeStatus::Done;
    result.samples = result.processed = contract().points();
    result.channel = 0;
    Settings settings;
    settings.protocol = Protocol::UsbPd;
    TableText::Line text;
    TableText::row(result, 0, TableText::unit(result), false, text);
    TEST_ASSERT_NOT_NULL(std::strstr(text, "SRC"));
    TEST_ASSERT_NOT_NULL(std::strstr(text, "Src_Cap 5V 3A"));
    TableText::row(result, 2, TableText::unit(result), false, text);
    TEST_ASSERT_NOT_NULL(std::strstr(text, "SNK"));
    TEST_ASSERT_NOT_NULL(std::strstr(text, "Request #2 9V 3A")); // The PDO it names, from Src_Cap.
    TEST_ASSERT_TRUE(TableText::detail(result, 0, settings, 0, text));
    TEST_ASSERT_NOT_NULL(std::strstr(text, "USB PD message"));
    TEST_ASSERT_TRUE(TableText::detail(result, 0, settings, 5, text));
    TEST_ASSERT_EQUAL_STRING("SOP rev 3.x id 0 Source DFP", text);
    TEST_ASSERT_TRUE(TableText::detail(result, 0, settings, 6, text));
    TEST_ASSERT_NOT_NULL(std::strstr(text, " ok"));
    TEST_ASSERT_TRUE(TableText::detail(result, 0, settings, 7, text));
    TEST_ASSERT_EQUAL_STRING("300kbit/s CC CH1", text);
    TEST_ASSERT_TRUE(TableText::detail(result, 0, settings, 10, text));
    TEST_ASSERT_EQUAL_STRING("PDO3 PPS 3.3-11V 3A", text);
    TEST_ASSERT_TRUE(TableText::detail(result, 2, settings, 8, text));
    TEST_ASSERT_EQUAL_STRING("RDO #2 9V 3A", text);
    char label[16];
    TableText::label(result, 4, label, sizeof label);
    TEST_ASSERT_EQUAL_STRING("Accept", label);

    exporting::DecodeCsvStream stream;
    exporting::CsvContext context;
    context.lines[0].role = "CC";
    context.lineCount = 1;
    TEST_ASSERT_TRUE(stream.begin(result, context)); // Every descriptor readable: named, family 16.
    std::string csv;
    uint8_t chunk[64];
    for (size_t n; (n = stream.read(chunk, sizeof chunk)) != 0;) csv.append(reinterpret_cast<const char *>(chunk), n);
    TEST_ASSERT_TRUE(stream.done());
    TEST_ASSERT_NOT_NULL(std::strstr(csv.c_str(), "# protocol=usbpd"));
    TEST_ASSERT_NOT_NULL(std::strstr(csv.c_str(), "usb_pd_message"));
    char id[16];
    std::snprintf(id, sizeof id, ",0%04X,19,", unsigned(header(1, 3, 0, true, true)));
    TEST_ASSERT_NOT_NULL(std::strstr(csv.c_str(), id)); // id_hex, id_bits: SOP (0) above the header.
    TEST_ASSERT_NOT_NULL(std::strstr(csv.c_str(), "crc32,ok"));
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_contract_messages);
    RUN_TEST(test_bit_rate_tolerance);
    RUN_TEST(test_low_sample_rate);
    RUN_TEST(test_ordered_sets_and_resets);
    RUN_TEST(test_three_of_four_k_codes);
    RUN_TEST(test_every_damaged_ordered_set);
    RUN_TEST(test_preamble_bit_errors);
    RUN_TEST(test_start_bit_and_k_code_errors);
    RUN_TEST(test_cut_start_is_the_preamble);
    RUN_TEST(test_idle_high_release_edges);
    RUN_TEST(test_record_ends_after_packet);
    RUN_TEST(test_glitch_inside_packet);
    RUN_TEST(test_slowest_sample_rate);
    RUN_TEST(test_extended_messages);
    RUN_TEST(test_epr_capabilities_in_chunks);
    RUN_TEST(test_detail_lines_fit);
    RUN_TEST(test_capabilities_retries);
    RUN_TEST(test_long_message_at_storage_end);
    RUN_TEST(test_long_message_cut_before_crc);
    RUN_TEST(test_requests);
    RUN_TEST(test_cut_message_detail);
    RUN_TEST(test_crc_and_length_errors);
    RUN_TEST(test_record_edges);
    RUN_TEST(test_polarity_and_noise);
    RUN_TEST(test_pdo_and_rdo_text);
    RUN_TEST(test_table_and_csv_texts);
    return UNITY_END();
}
