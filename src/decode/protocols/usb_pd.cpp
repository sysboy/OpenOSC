#include "openosc/decode/protocols/usb_pd.hpp"
#include "openosc/update/crc32.hpp"
#include <cstdio>

namespace openosc::decoding::protocols {
namespace {
// 4b5b (USB PD r3.2 Table 5.1), indexed by the five bits as received, the first in bit 0. 0..15 a data
// nibble; the K-codes above; Invalid every other code.
enum Code : uint8_t { Sync1 = 0x11, Sync2, Sync3, Rst1, Rst2, Eop, Invalid = 0x10 };
constexpr uint8_t Decode5b[32] = {
    Invalid, Invalid, Invalid, Invalid, Invalid, Invalid, Sync3, Rst1,   // 00000 .. 00111
    Invalid, 0x1, 0x4, 0x5, Invalid, Eop, 0x6, 0x7,                      // 01000 .. 01111
    Invalid, Sync2, 0x8, 0x9, 0x2, 0x3, 0xA, 0xB,                        // 10000 .. 10111
    Sync1, Rst2, 0xC, 0xD, 0xE, 0xF, 0x0, Invalid};                      // 11000 .. 11111
// The ordered sets (§5.4.1, §5.6.4): their K-codes in the order sent. The first five begin a packet.
struct OrderedSet { uint8_t k[4]; };
constexpr OrderedSet Sets[] = {
    {{Sync1, Sync1, Sync1, Sync2}}, // SOP
    {{Sync1, Sync1, Sync3, Sync3}}, // SOP'
    {{Sync1, Sync3, Sync1, Sync3}}, // SOP''
    {{Sync1, Rst2, Rst2, Sync3}},   // SOP'_Debug
    {{Sync1, Rst2, Sync3, Sync2}},  // SOP''_Debug
    {{Rst1, Rst1, Rst1, Rst2}},     // Hard Reset
    {{Rst1, Sync1, Rst1, Sync3}},   // Cable Reset
};
constexpr unsigned PacketSets = 5, SetCount = sizeof Sets / sizeof *Sets;
constexpr unsigned FragmentBits = 16;
// How many K-codes of the best set 20 bits (the first in bit 0) carry, that set, and whether another set
// has as many.
struct Match { unsigned count = 0; int set = -1; bool tie = false; };
Match match(uint32_t window) {
    uint8_t k[4];
    for (unsigned i = 0; i < 4; ++i) k[i] = Decode5b[(window >> (5 * i)) & 31u];
    Match m;
    for (unsigned s = 0; s < SetCount; ++s) {
        unsigned n = 0;
        for (unsigned i = 0; i < 4; ++i) n += k[i] == Sets[s].k[i];
        if (n > m.count) { m.count = n; m.set = int(s); m.tie = false; }
        else if (n == m.count) m.tie = true;
    }
    return m;
}
uint32_t le32(const uint8_t *p) { return uint32_t(p[0]) | uint32_t(p[1]) << 8 | uint32_t(p[2]) << 16 | uint32_t(p[3]) << 24; }
// "5", "3.3", "1.25": a value in thousandths without trailing zeros.
void milli(uint32_t value, char *out, unsigned capacity) {
    const unsigned long whole = value / 1000u, frac = value % 1000u;
    if (!frac) std::snprintf(out, capacity, "%lu", whole);
    else if (frac % 100u == 0) std::snprintf(out, capacity, "%lu.%lu", whole, frac / 100u);
    else if (frac % 10u == 0) std::snprintf(out, capacity, "%lu.%02lu", whole, frac / 10u);
    else std::snprintf(out, capacity, "%lu.%03lu", whole, frac);
}
constexpr unsigned SourceCapabilities = 1, Request = 2, SinkCapabilities = 4, EprRequest = 9; // Data messages (Table 6.6).
constexpr unsigned EprSourceCapabilities = 17, EprSinkCapabilities = 18;         // Extended (Table 6.53).
} // namespace

bool UsbPdDecoder::configure(const Rational &fs) {
    configured_ = false;
    if (!fs.valid()) return false;
    const uint64_t q8 = (uint64_t(fs.numerator) << 8) / (uint64_t(fs.denominator) * BitRate);
    // 4 points a bit; at most 2^27 (x 1.25 tracked, >> 4) so the bit time fits aux's 24 bits.
    if (q8 < (4u << 8) || q8 >= (uint64_t(1) << 27)) return false;
    nominalQ8_ = uint32_t(q8);
    lowQ8_ = nominalQ8_ - nominalQ8_ / 5;  // The estimate stays within -20 % .. +25 % of 300 kbit/s.
    highQ8_ = nominalQ8_ + nominalQ8_ / 4;
    fsLow_ = q8 < (uint64_t(2 * MinPointsPerBit) << 8);
    configured_ = true;
    return true;
}
void UsbPdDecoder::start(ResultSet &result, int initialLevel) {
    writer_.reset();
    level_ = int8_t(initialLevel < 0 ? -1 : initialLevel ? 1 : 0);
    edgeSeen_ = false; startCut_ = false;
    newBurst(0);
    result.initialLevel = int8_t(initialLevel);
}
void UsbPdDecoder::newBurst(uint32_t index) {
    burstFirst_ = previous_ = packetFirst_ = firstStart_ = secondStart_ = preamblePoint_ = index;
    bitQ8_ = nominalQ8_;
    history_ = 0; huntBits_ = 0;
    run_ = runStart_ = scan_ = 0; runPoint_ = index; breakAt_ = NoBreak; retries_ = 0;
    nibbles_ = 0; flags_ = 0;
    symbol_ = symbolBits_ = 0; sop_ = 0;
    half_ = halfGlitch_ = false;
    state_ = State::Hunt;
}
void UsbPdDecoder::feed(const Transition *transitions, unsigned count, ResultSet &result) {
    if (!configured_) return;
    for (unsigned i = 0; i < count; ++i) {
        const int level = transitions[i].level ? 1 : 0;
        if (level == level_) continue;
        level_ = int8_t(level);
        edge(transitions[i].index, result);
    }
}
void UsbPdDecoder::edge(uint32_t index, ResultSet &result) {
    if (!edgeSeen_) { // The first edge of the record: a burst begins, or one before it is cut.
        edgeSeen_ = true;
        newBurst(index);
        startCut_ = (uint64_t(index) << 8) < uint64_t(nominalQ8_) * 2;
        return;
    }
    const uint64_t d8 = uint64_t(index - previous_) << 8, ui = bitQ8_;
    if (d8 >= ui * 2) { // Idle: the burst before ends at its last edge.
        endBurst(previous_, false, result);
        newBurst(index);
        startCut_ = false;
        return;
    }
    const uint32_t start = previous_;
    previous_ = index;
    const bool inPacket = state_ == State::Data;
    // A whole bit measured (0.75..1.5 bit times): the estimate moves 1/8 of the way, within its limits.
    const auto track = [this](uint64_t measuredQ8) {
        const int64_t step = (int64_t(measuredQ8) - int64_t(bitQ8_)) / 8;
        int64_t next = int64_t(bitQ8_) + step;
        if (next < int64_t(lowQ8_)) next = lowQ8_;
        if (next > int64_t(highQ8_)) next = highQ8_;
        bitQ8_ = uint32_t(next);
    };
    if (d8 * 4 < ui * 3) { // Half a bit; under a quarter, a glitch.
        const bool glitch = d8 * 4 < ui;
        if (!half_) { half_ = true; halfStart_ = start; halfGlitch_ = glitch; return; }
        half_ = false;
        const uint64_t whole = uint64_t(index - halfStart_) << 8;
        if (glitch || halfGlitch_ || whole * 4 < ui * 3) { if (inPacket) flags_ |= SyncError; }
        else track(whole);
        bit(1, halfStart_, index, result);
        return;
    }
    if (half_) { // Half a bit alone: out of step (at a burst's start, the middle of a 1 taken as a start).
        half_ = false;
        if (inPacket) flags_ |= SyncError;
    }
    // 1.25..1.5 bit times: a 0 not measured (the last bit before the Rp release); 1.5..2: no BMC bit.
    // 1.5..2 bit times end a packet as its last bit (EOP's, the release close behind it); else no BMC bit.
    const bool late = d8 * 2 >= ui * 3;
    if (!late && d8 * 4 < ui * 5) track(d8);
    bit(0, start, index, result);
    if (late && state_ == State::Data) flags_ |= SyncError;
}
void UsbPdDecoder::bit(unsigned value, uint32_t start, uint32_t end, ResultSet &result) {
    switch (state_) {
    case State::Hunt: hunt(value, start, end, result); return;
    case State::Data:
        symbol_ = uint8_t(symbol_ | value << symbolBits_);
        if (++symbolBits_ < 5) return;
        symbol(Decode5b[symbol_], end, result);
        symbol_ = symbolBits_ = 0;
        return;
    case State::Done: return;
    }
}
void UsbPdDecoder::hunt(unsigned value, uint32_t start, uint32_t end, ResultSet &result) {
    const uint32_t position = huntBits_++;
    if (!position) firstStart_ = start;
    else if (position == 1) secondStart_ = start;
    history_ = history_ << 1 | value;
    ends_[position % Ends] = end;
    advance(false, result);
}
void UsbPdDecoder::runFrom(uint32_t position) {
    run_ = 1; runStart_ = position; runPoint_ = bitStart(position);
}
void UsbPdDecoder::advance(bool last, ResultSet &result) {
    while (state_ == State::Hunt) {
        if (breakAt_ == NoBreak) { // Follow the alternating run, a bit at a time, to its break.
            if (scan_ >= huntBits_) return;
            const uint32_t p = scan_++;
            if (!p) runFrom(0);
            else if (historyBit(p) != historyBit(p - 1)) {
                if (++run_ != MinPreamble) continue;
                if (!retries_ && preamblePoint_ == burstFirst_) preamblePoint_ = runPoint_;
                retries_ = Retries;
            }
            else if (run_ >= MinPreamble || retries_) breakAt_ = p;
            else runFrom(p);
            continue;
        }
        if (!last && huntBits_ < breakAt_ + 21) return; // The latest start's 20 bits are not all here.
        if (orderedSet(huntBits_, result)) return;
        // No ordered set at this break: a preamble bit received wrong? The run goes on from there.
        const uint32_t b = breakAt_;
        breakAt_ = NoBreak;
        if (retries_) --retries_;
        runFrom(b);
        scan_ = b + 1;
    }
}
bool UsbPdDecoder::orderedSet(uint32_t received, ResultSet &result) {
    const uint32_t b = breakAt_;
    const uint32_t lowest = b > runStart_ + StartSpan ? b - StartSpan : runStart_ + 1;
    // With the burst's start in the record, the ordered set starts 64 bits after the preamble's first bit:
    // the burst's first, or its second after a bit the Rp release left. Both are tried: the first two bits
    // can be received wrong, so they do not tell which.
    const bool anchored = !startCut_;
    Match best, atExpected;
    uint32_t start = 0, expected = NoBreak;
    bool tie = false;
    for (uint32_t s = lowest; s <= b + 1 && s + 20 <= received; ++s) {
        if (s <= b && !historyBit(s - 1)) continue; // Inside the run: after a 1 of the preamble.
        uint32_t window = 0;
        for (unsigned i = 0; i < 20; ++i) window |= uint32_t(historyBit(s + i)) << i;
        const Match m = match(window);
        if (anchored && (s == PreambleBits || s == PreambleBits + 1) && m.count >= 3) {
            if (expected == NoBreak || m.count > atExpected.count) { atExpected = m; expected = s; }
            else if (m.count == atExpected.count) atExpected.tie = true; // Both: not known which.
        }
        if (m.count < 3) continue;
        if (m.count > best.count) { best = m; start = s; tie = m.tie; }
        else if (m.count == best.count) tie = true; // Another start as good: not known which.
    }
    // With the preamble's start known, the start 64 bits on decides: three K-codes of one set there, else
    // only all four of one set at another start (a preamble bit lost or added).
    if (expected != NoBreak && !atExpected.tie) { best = atExpected; start = expected; }
    else if (!best.count || tie || (anchored && best.count < 4)) return false;
    // The preamble's first bit: where the ordered set says it was, else where its run was first seen.
    packetFirst_ = !anchored ? preamblePoint_
                         : start == PreambleBits ? firstStart_ : start == PreambleBits + 1 ? secondStart_ : preamblePoint_;
    if (unsigned(best.set) >= PacketSets) { // Hard Reset or Cable Reset: the whole of it.
        DecodeEvent h;
        h.kind = UsbPdReset; h.first = packetFirst_; h.last = ends_[(start + 19) % Ends];
        h.field = unsigned(best.set) == PacketSets ? HardReset : CableReset;
        h.aux = (bitQ8_ >> 4) | uint32_t(writer_.nextGroup()) << GroupShift;
        h.flags = base();
        writer_.block(result, h, nullptr, 0, nullptr, 0);
        state_ = State::Done;
        return true;
    }
    sop_ = uint8_t(best.set);
    state_ = State::Data;
    nibbles_ = 0; symbol_ = symbolBits_ = 0;
    // The bits already received after the ordered set (up to StartSpan + 1) are the packet's first.
    for (uint32_t p = start + 20; p < received && state_ == State::Data; ++p)
        bit(historyBit(p), bitStart(p), ends_[p % Ends], result);
    return true;
}
void UsbPdDecoder::symbol(unsigned code, uint32_t end, ResultSet &result) {
    if (code < 16) {
        if (nibbles_ >= 2 * MaxBytes) { complete(end, false, Framing, result); return; }
        uint8_t &b = bytes_[nibbles_ / 2];
        b = nibbles_ & 1 ? uint8_t(b | code << 4) : uint8_t(code);
        if (++nibbles_ == 2 * 255) splitAt_ = end; // A message of more bytes is split here.
        return;
    }
    if (code == Eop) complete(end, true, 0, result);
    else complete(end, false, Framing, result); // A K-code or an invalid symbol inside the packet.
}
void UsbPdDecoder::complete(uint32_t last, bool eop, uint16_t flags, ResultSet &result) {
    flags = uint16_t(flags | flags_ | base());
    if (nibbles_ & 1) flags |= Framing;
    const unsigned n = nibbles_ / 2;
    const bool known = n >= HeaderBytes;
    const unsigned hdr = known ? unsigned(bytes_[0] | bytes_[1] << 8) : 0u;
    const bool ext = known && extended(hdr), extKnown = ext && n >= HeaderBytes + ExtendedHeaderBytes;
    const unsigned eh = extKnown ? unsigned(bytes_[2] | bytes_[3] << 8) : 0u;
    // The length the headers give, header to CRC (0: not known): the data objects, or an unchunked
    // extended message's data size.
    unsigned expect = 0;
    if (known && !ext) expect = HeaderBytes + 4u * dataObjects(hdr) + CrcBytes;
    else if (extKnown)
        expect = !chunked(eh) ? HeaderBytes + ExtendedHeaderBytes + dataSize(eh) + CrcBytes
                 : dataObjects(hdr) ? HeaderBytes + 4u * dataObjects(hdr) + CrcBytes
                                    : 0u; // Chunked with no data object: no room for its own header.
    unsigned store = n, crcOver = 0;
    bool compare = false;
    if (eop) { // The CRC is the last four bytes, whatever the headers say.
        if (n >= HeaderBytes + CrcBytes) { crcOver = store = n - CrcBytes; compare = true; }
        if (ext && n < HeaderBytes + ExtendedHeaderBytes + CrcBytes) flags |= Framing; // No extended header.
        else if (known && expect != n) flags |= Framing;
    } else if (expect && n >= expect) { // No EOP: the CRC where the headers put it, the bytes before it kept.
        crcOver = store = expect - CrcBytes; compare = true;
    }
    uint8_t trailer[8];
    if (compare) {
        const uint32_t received = le32(bytes_ + crcOver), calculated = Crc32::compute(bytes_, crcOver);
        for (unsigned i = 0; i < 4; ++i) { trailer[i] = uint8_t(received >> 8 * i); trailer[4 + i] = uint8_t(calculated >> 8 * i); }
        if (received != calculated) flags |= CheckFailed;
    } else flags |= NotChecked;
    DecodeEvent h;
    h.kind = UsbPdMessage; h.first = packetFirst_; h.last = last;
    h.field = (known ? (hdr | HeaderKnown) : 0u) | uint32_t(sop_) << 16;
    h.aux = (bitQ8_ >> 4) | uint32_t(writer_.nextGroup()) << GroupShift;
    h.format = makeFormat(DecodeEvent::Bytes, 8);
    h.flags = flags;
    state_ = State::Done;
    if (store <= 255) { writer_.block(result, h, bytes_, store, compare ? trailer : nullptr, compare ? 8u : 0u); return; }
    // One descriptor holds 255 bytes: the rest, then the CRC, in a CONT segment of the same group.
    DecodeEvent rest = h;
    h.last = rest.first = splitAt_;
    h.field |= Continues;
    rest.flags = uint16_t(flags | DecodeEvent::Continued);
    if (!writer_.block(result, h, bytes_, 255, nullptr, 0)) return;
    if (writer_.block(result, rest, bytes_ + 255, store - 255, compare ? trailer : nullptr, compare ? 8u : 0u)) return;
    // The storage ran out for the rest: the first segment stays, a message cut there (EventWriter's
    // rule for a unit that lost its rest), no CONT after it and its CRC with the rest.
    DecodeEvent *e = result.lastEvent();
    if (!e || e->kind != UsbPdMessage || !(e->field & Continues)) return;
    e->field &= ~Continues;
    e->flags = uint16_t((e->flags & ~CheckFailed) | NotChecked | DecodeEvent::Cut);
}
void UsbPdDecoder::endBurst(uint32_t last, bool cutEnd, ResultSet &result) {
    // The last bit has no edge after it when the line was left low (§5.8.1): its start (or a 1's middle)
    // was the burst's last edge. Ended by idle, not by the record, it is a 0 (or that 1) a bit long.
    if (!cutEnd && state_ != State::Done) {
        const uint32_t start = half_ ? halfStart_ : last;
        const unsigned value = half_ ? 1u : 0u;
        half_ = false;
        last = start + (bitQ8_ >> 8);
        bit(value, start, last, result);
    }
    if (state_ == State::Hunt) advance(true, result); // A break near the end: the starts received.
    switch (state_) {
    case State::Hunt:
        if (huntBits_ >= FragmentBits) {
            DecodeEvent h;
            h.kind = UsbPdFragment; h.first = firstStart_; h.last = last;
            h.aux = uint32_t(writer_.nextGroup()) << GroupShift;
            h.flags = uint16_t(base() | (cutEnd ? uint16_t(DecodeEvent::Cut) : startCut_ ? 0u : uint16_t(SyncError)));
            writer_.block(result, h, nullptr, 0, nullptr, 0);
        }
        break;
    case State::Data: complete(last, false, cutEnd ? uint16_t(DecodeEvent::Cut) : uint16_t(Framing), result); break;
    case State::Done: break;
    }
}
void UsbPdDecoder::finish(uint32_t samples, ResultSet &result) {
    if (!configured_ || !edgeSeen_) return;
    // A bit is whole once its next edge (its end, or the next bit's start) is overdue: 1.25 bit times
    // after its start with no edge, the line stopped. Earlier, the record ends inside the burst.
    const uint32_t from = half_ ? halfStart_ : previous_;
    const bool cut = (uint64_t(samples - from) << 8) * 4 < uint64_t(bitQ8_) * 5;
    endBurst(cut ? samples : previous_, cut, result);
    clampToRecord(result, samples);
}

bool UsbPdDecoder::extendedHeader(const ResultSet &set, const DecodeEvent &e, unsigned &value) {
    if (e.kind != UsbPdMessage || continuation(e) || !headerKnown(e) || !extended(header(e))) return false;
    if (e.payload == 0xFFFF || e.count < HeaderBytes + ExtendedHeaderBytes) return false;
    const uint8_t *p = set.pool(uint16_t(e.payload + HeaderBytes));
    value = unsigned(p[0] | p[1] << 8);
    return true;
}
bool UsbPdDecoder::crc(const ResultSet &set, const DecodeEvent &e, uint32_t &received, uint32_t &calculated) {
    if (!crcCompared(e) || e.payload == 0xFFFF || unsigned(e.payload) + e.count + 8u > ResultSet::Pool) return false;
    const uint8_t *p = set.pool(uint16_t(e.payload + e.count));
    received = le32(p); calculated = le32(p + 4);
    return true;
}
unsigned UsbPdDecoder::objects(const ResultSet &set, const DecodeEvent &e) {
    if (e.kind != UsbPdMessage || continuation(e) || !headerKnown(e) || e.payload == 0xFFFF) return 0;
    const unsigned h = header(e);
    if (!extended(h)) {
        const unsigned stored = e.count >= HeaderBytes ? (e.count - HeaderBytes) / 4u : 0u;
        return dataObjects(h) < stored ? dataObjects(h) : stored;
    }
    unsigned eh = 0;
    const unsigned type = messageType(h);
    if ((type != EprSourceCapabilities && type != EprSinkCapabilities) || !extendedHeader(set, e, eh)) return 0;
    const unsigned skip = splitPdo(eh), length = extendedData(e, eh); // From the chunk's first whole PDO.
    return length > skip ? (length - skip) / 4u : 0u;
}
unsigned UsbPdDecoder::firstObject(const ResultSet &set, const DecodeEvent &e) {
    unsigned eh = 0;
    if (!objects(set, e) || !extended(header(e)) || !extendedHeader(set, e, eh) || !chunked(eh)) return 0;
    return (chunkNumber(eh) * ChunkBytes + 3u) / 4u;
}
unsigned UsbPdDecoder::extendedData(const DecodeEvent &e, unsigned eh) {
    // The data stored: no more than the chunk holds (its data objects less the extended header, without
    // padding) or the data size says is left from the chunk's start.
    if (chunked(eh) && requestChunk(eh)) return 0;
    unsigned length = e.count > HeaderBytes + ExtendedHeaderBytes ? e.count - HeaderBytes - ExtendedHeaderBytes : 0u;
    unsigned room = dataSize(eh);
    if (chunked(eh)) {
        const unsigned from = chunkNumber(eh) * ChunkBytes, objects = dataObjects(header(e));
        room = room > from ? room - from : 0u;
        const unsigned chunk = objects ? 4u * objects - ExtendedHeaderBytes : 0u;
        if (chunk < room) room = chunk;
        if (ChunkBytes < room) room = ChunkBytes;
    }
    return length < room ? length : room;
}
bool UsbPdDecoder::object(const ResultSet &set, const DecodeEvent &e, unsigned i, uint32_t &value) {
    if (i >= objects(set, e)) return false;
    unsigned at = HeaderBytes + 4u * i, eh = 0;
    if (extended(header(e)) && extendedHeader(set, e, eh)) at += ExtendedHeaderBytes + splitPdo(eh);
    value = le32(set.pool(uint16_t(e.payload + at)));
    return true;
}
bool UsbPdDecoder::capabilities(unsigned h) {
    const unsigned t = messageType(h);
    if (extended(h)) return t == EprSourceCapabilities || t == EprSinkCapabilities;
    return dataObjects(h) && (t == SourceCapabilities || t == SinkCapabilities);
}
const char *UsbPdDecoder::messageName(unsigned h) {
    static constexpr const char *controls[] = {
        nullptr, "GoodCRC", "GotoMin", "Accept", "Reject", "Ping", "PS_RDY", "Get_Src_Cap", "Get_Snk_Cap",
        "DR_Swap", "PR_Swap", "VCONN_Swap", "Wait", "Soft_Reset", "Data_Reset", "Data_Reset_Cpl", "Not_Supported",
        "Get_Src_Cap_Ext", "Get_Status", "FR_Swap", "Get_PPS_Status", "Get_Country_Codes", "Get_Snk_Cap_Ext",
        "Get_Src_Info", "Get_Revision"};
    static constexpr const char *datas[] = {
        nullptr, "Src_Cap", "Request", "BIST", "Snk_Cap", "Battery_Status", "Alert", "Get_Country_Info",
        "Enter_USB", "EPR_Req", "EPR_Mode", "Src_Info", "Revision", nullptr, nullptr, "VDM"};
    static constexpr const char *extendeds[] = { // Table 6.53: 19..29 and 31 are reserved.
        nullptr, "Src_Cap_Ext", "Status", "Get_Battery_Cap", "Get_Battery_Status", "Battery_Cap", "Get_Mfr_Info",
        "Mfr_Info", "Security_Req", "Security_Resp", "FW_Update_Req", "FW_Update_Resp", "PPS_Status",
        "Country_Info", "Country_Codes", "Snk_Cap_Ext", "Ext_Control", "EPR_Src_Cap", "EPR_Snk_Cap", nullptr,
        nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, "VDM_Ext"};
    const unsigned t = messageType(h);
    if (extended(h)) return t < sizeof extendeds / sizeof *extendeds ? extendeds[t] : nullptr;
    if (dataObjects(h)) return t < sizeof datas / sizeof *datas ? datas[t] : nullptr;
    return t < sizeof controls / sizeof *controls ? controls[t] : nullptr;
}
const char *UsbPdDecoder::sopName(unsigned s) {
    static constexpr const char *names[] = {"SOP", "SOP'", "SOP''", "SOP'_Dbg", "SOP''_Dbg"};
    return s < 5 ? names[s] : "?";
}
void UsbPdDecoder::pdoText(uint32_t pdo, char *out, unsigned capacity) {
    char a[16], b[16], c[16];
    if (!pdo) { std::snprintf(out, capacity, "empty"); return; } // An unused SPR position of EPR capabilities.
    switch (pdo >> 30) {
    case 0: // Fixed: 50 mV, 10 mA.
        milli((pdo >> 10 & 0x3FFu) * 50u, a, sizeof a); milli((pdo & 0x3FFu) * 10u, b, sizeof b);
        std::snprintf(out, capacity, "%sV %sA", a, b);
        return;
    case 1: // Battery: 50 mV, 250 mW.
        milli((pdo >> 10 & 0x3FFu) * 50u, a, sizeof a); milli((pdo >> 20 & 0x3FFu) * 50u, b, sizeof b);
        milli((pdo & 0x3FFu) * 250u, c, sizeof c);
        std::snprintf(out, capacity, "Bat %s-%sV %sW", a, b, c);
        return;
    case 2: // Variable: 50 mV, 10 mA.
        milli((pdo >> 10 & 0x3FFu) * 50u, a, sizeof a); milli((pdo >> 20 & 0x3FFu) * 50u, b, sizeof b);
        milli((pdo & 0x3FFu) * 10u, c, sizeof c);
        std::snprintf(out, capacity, "Var %s-%sV %sA", a, b, c);
        return;
    default:
        switch (pdo >> 28 & 3u) {
        case 0: // SPR PPS: 100 mV, 50 mA.
            milli((pdo >> 8 & 0xFFu) * 100u, a, sizeof a); milli((pdo >> 17 & 0xFFu) * 100u, b, sizeof b);
            milli((pdo & 0x7Fu) * 50u, c, sizeof c);
            std::snprintf(out, capacity, "PPS %s-%sV %sA", a, b, c);
            return;
        case 1: // EPR AVS: 100 mV, 1 W.
            milli((pdo >> 8 & 0xFFu) * 100u, a, sizeof a); milli((pdo >> 17 & 0x1FFu) * 100u, b, sizeof b);
            std::snprintf(out, capacity, "AVS %s-%sV %luW", a, b, static_cast<unsigned long>(pdo & 0xFFu));
            return;
        case 2: // SPR AVS: the most current at 15 V and at 20 V, 10 mA.
            milli((pdo >> 10 & 0x3FFu) * 10u, a, sizeof a); milli((pdo & 0x3FFu) * 10u, b, sizeof b);
            std::snprintf(out, capacity, "SPR AVS %sA/%sA", a, b);
            return;
        default: std::snprintf(out, capacity, "APDO %08lX", static_cast<unsigned long>(pdo)); return;
        }
    }
}
void UsbPdDecoder::rdoText(uint32_t rdo, uint32_t pdo, char *out, unsigned capacity) {
    const unsigned position = rdo >> 28 & 15u, type = pdo >> 30, apdo = pdo >> 28 & 3u;
    char a[16], b[16];
    if (!pdo || (type == 3 && apdo == 3)) { // Not known which supply (or a reserved APDO): not read.
        std::snprintf(out, capacity, "#%u ? %08lX", position, static_cast<unsigned long>(rdo));
    } else if (type == 3) { // PPS (20 mV) or AVS, SPR or EPR (25 mV): an output voltage and current.
        milli((rdo >> 9 & 0xFFFu) * (apdo == 0 ? 20u : 25u), a, sizeof a); milli((rdo & 0x7Fu) * 50u, b, sizeof b);
        std::snprintf(out, capacity, "#%u %sV %sA", position, a, b);
    } else if (type == 1) { // Battery: the operating power, 250 mW.
        milli((rdo >> 10 & 0x3FFu) * 250u, a, sizeof a);
        std::snprintf(out, capacity, "#%u %sW", position, a);
    } else { // Fixed (with its voltage) or variable: the operating current, 10 mA.
        milli((rdo >> 10 & 0x3FFu) * 10u, a, sizeof a);
        if (type == 0) {
            milli((pdo >> 10 & 0x3FFu) * 50u, b, sizeof b);
            std::snprintf(out, capacity, "#%u %sV %sA", position, b, a);
        } else std::snprintf(out, capacity, "#%u %sA", position, a);
    }
}
uint32_t UsbPdDecoder::requestedPdo(const ResultSet &set, unsigned index) {
    if (index >= set.count()) return 0;
    const auto &r = set.event(index);
    const unsigned rh = header(r);
    if (r.kind != UsbPdMessage || !headerKnown(r) || extended(rh) || (messageType(rh) != Request && messageType(rh) != EprRequest))
        return 0;
    uint32_t rdo = 0, pdo = 0;
    if (!object(set, r, 0, rdo)) return 0;
    if (messageType(rh) == EprRequest) return object(set, r, 1, pdo) ? pdo : 0; // Its own copy (§6.4.9).
    const unsigned position = rdo >> 28 & 15u;
    if (!position) return 0;
    // The latest Source_Capabilities, or EPR_Source_Capabilities read back from its last chunk to chunk 0,
    // each chunk the one before the chunk read last. An earlier copy of that one with its MessageID is a
    // retry (§6.6.1) and is passed over; with another MessageID it is another message. A message received
    // damaged is passed over when it can be an attempt of a message with its MessageID read whole: the
    // first such message after it, or the chunk read last; else the latest capabilities are not known.
    // Only the Source's messages count (power role 1): not a Sink's Request Chunk, damaged or not.
    // The PDO's 4 bytes can be in two chunks: chunk 0 holds 26 bytes of data.
    const unsigned at = 4u * (position - 1);
    uint8_t got[4] = {};
    unsigned have = 0, size = 0, read = 0, id = 0; // `have`: a bit a byte found; `read`, `id`: the chunk read last.
    bool chained = false;                  // A chunk read: `size` and `read` hold.
    int damaged = -1;                      // The MessageID of damaged capabilities passed over, none yet.
    for (unsigned i = index; i-- > 0;) {
        const auto &e = set.event(i);
        if (e.kind == UsbPdReset && resetKind(e) == HardReset) return 0; // A new contract since.
        if (e.kind != UsbPdMessage || continuation(e) || !headerKnown(e) || sop(e) != SopPlain) continue;
        const unsigned h = header(e), t = messageType(h);
        if (!powerRole(h)) continue; // A Sink's message (its Request Chunk too).
        const bool epr = extended(h) && t == EprSourceCapabilities;
        if (!epr && (extended(h) || t != SourceCapabilities || !dataObjects(h))) continue;
        if (e.flags & (CheckFailed | NotChecked | Framing | DecodeEvent::Cut)) { // Received damaged.
            if (chained ? messageId(h) == id : damaged < 0 || unsigned(damaged) == messageId(h)) {
                if (!chained) damaged = int(messageId(h));
                continue; // An attempt that a later one with its MessageID replaced, it can be.
            }
            return 0;
        }
        if (!chained && damaged >= 0 && unsigned(damaged) != messageId(h)) return 0; // Newer, and damaged.
        if (!epr) return chained ? 0 : object(set, e, position - 1, pdo) ? pdo : 0;
        unsigned eh = 0;
        if (!extendedHeader(set, e, eh)) return 0;
        if (chunked(eh) && requestChunk(eh)) continue; // Asking for a chunk: no data.
        const unsigned chunk = chunked(eh) ? chunkNumber(eh) : 0u;
        if (chained) {
            if (!chunked(eh) || dataSize(eh) != size) return 0;  // Another message.
            if (chunk == read && messageId(h) == id) continue;   // A retry of the chunk read last.
            if (chunk + 1 != read) return 0;                     // A chunk missing, or another message's.
        }
        chained = true; size = dataSize(eh); read = chunk; id = messageId(h);
        const unsigned from = chunk * ChunkBytes, length = extendedData(e, eh);
        const uint8_t *data = set.pool(uint16_t(e.payload + HeaderBytes + ExtendedHeaderBytes));
        for (unsigned k = 0; k < 4; ++k)
            if (!(have >> k & 1u) && at + k >= from && at + k < from + length) { got[k] = data[at + k - from]; have |= 1u << k; }
        if (!chunk) return have == 15u ? le32(got) : 0;
    }
    return 0;
}
} // namespace openosc::decoding::protocols
