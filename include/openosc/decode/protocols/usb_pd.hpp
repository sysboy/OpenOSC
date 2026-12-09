#pragma once
#include "openosc/decode/protocols/types.hpp"

namespace openosc::decoding::protocols {
// USB Power Delivery on one CC wire (USB PD r3.2 §5): Biphase Mark Coding at 300 kbit/s +-10 %, a
// transition at every bit's start and another in the middle of a 1. BMC does not depend on the line's
// polarity, so CC may idle low (no Rp, Default USB Rp) or high (1.5 A / 3.0 A Rp) against the threshold.
// The bit time is not set: each burst of edges starts at the nominal 3.33 us and follows the bits
// measured (a 1 of 0.75..1.5 bit times, halves of at least 0.25). An interval under 3/4 of the bit time
// is half a bit; two halves make a 1, a whole bit a 0; 1.5..2 bit times is a 0 out of time (SyncError in a
// packet); two bit times or more end the burst (the interframe gap is at least 25 us). A half under 1/4
// of the bit time (ringing) is SyncError in a packet.
// The last bit has no edge after it when it ends low (§5.8.1): a burst ended by idle completes its last
// bit by itself (a 0, or the 1 whose middle was its last edge). A packet that stops one bit early is not
// told from one whose last bit ended low; its CRC is still checked.
// Bits are grouped into 4b5b symbols, LSB first (Table 5.1). The ordered set (four K-codes; three of
// the four suffice, §5.4) is looked for where a preamble ends: at least 8 alternating bits, then the
// first two equal ones (the break). It starts after a 1 of that run at most 8 bits before the break, or
// right after the break (the preamble's last bit received wrong). The preamble is 64 bits: when the
// burst's start is in the record, the ordered set is the one 64 bits after the preamble's first bit (the
// burst's first, or second after a bit the Rp release left), with three K-codes of only one set; another
// start only with all four. When it is not (the record begins inside the preamble), every start is
// compared: the one with the most K-codes, none when another start or set has as many. When none is
// found, the run goes on from the break up to three times (a preamble bit received wrong). SOP, SOP',
// SOP'', SOP'_Debug or SOP''_Debug begins a packet, Hard Reset or Cable Reset is one by itself. A burst
// without one is a fragment. The packet's data symbols are nibbles, the low one of each byte first: the
// 16-bit message header, for an extended message its 16-bit extended header, the data (little-endian
// objects) and the CRC-32 (the CRC of IEEE 802.3 over everything before it, sent least significant byte
// first), then EOP.
// Events:
//   UsbPdMessage  the preamble's first bit .. EOP: field bits 0-15 the header (when HeaderKnown), bits
//                 16-18 the ordered set (Sop), bit 19 HeaderKnown; aux bits 0-23 the bit time measured
//                 (points, Q4), bits 24-31 the segment group; payload the bytes before the CRC (with EOP,
//                 the last four received; without, where the headers put it, else every byte), then
//                 outside `count` the CRC received and calculated (4 bytes each, little-endian) when the
//                 CRC was compared. More than 255 bytes (an unchunked extended message has up to 264):
//                 the first 255 in this event, with field bit 20 (Continues), the rest and the CRC in a
//                 CONT segment of the same group (Continued) that follows it. Both carry the flags.
//   UsbPdReset    the preamble .. the ordered set: field 1 Hard Reset, 2 Cable Reset; aux as a message's.
//   UsbPdFragment a burst of at least 16 bits without an ordered set: Cut at the record's edges, else
//                 SyncError.
// Flags: CheckFailed (CRC), NotChecked (no CRC compared), Framing (a K-code or invalid symbol before EOP,
// no EOP, an odd number of nibbles, a length other than the header's (data objects, or an extended
// message's data size), an extended message without its extended header), SyncError (an interval that is
// no BMC bit, inside a packet), Cut (the record began or ends inside it), FsLow (fewer than 10 points a
// bit), Truncated only when the result set's storage ran out (EventWriter).
class UsbPdDecoder final : public ProtocolDecoder {
public:
    enum Sop : uint8_t { SopPlain, SopPrime, SopDoublePrime, SopPrimeDebug, SopDoublePrimeDebug };
    enum ResetKind : uint8_t { HardReset = 1, CableReset = 2 };
    static constexpr uint32_t BitRate = 300000;
    static constexpr unsigned HeaderBytes = 2, ExtendedHeaderBytes = 2, CrcBytes = 4, MaxExtendedData = 260;
    static constexpr unsigned MaxBytes = HeaderBytes + ExtendedHeaderBytes + MaxExtendedData + CrcBytes; // 268.
    static constexpr unsigned ChunkBytes = 26; // A chunk's data at most (MaxExtendedMsgChunkLen, §6.2.1.2.2).
    static constexpr uint32_t HeaderKnown = 1u << 19, Continues = 1u << 20;
    // False when a bit is fewer than four points at this Fs (1.2 MS/s), or the Fs is not valid.
    bool configure(const Rational &samplesPerSecond);
    void start(ResultSet &result, int initialLevel) override;
    void feed(const Transition *transitions, unsigned count, ResultSet &result) override;
    void finish(uint32_t samples, ResultSet &result) override;
    uint32_t dropped() const { return writer_.dropped(); }

    // The message header (Table 6.1).
    static bool headerKnown(const DecodeEvent &e) { return e.field & HeaderKnown; }
    // A message's first segment (a CONT segment follows with the rest), or its CONT segment.
    static bool continues(const DecodeEvent &e) { return e.kind == UsbPdMessage && (e.field & Continues); }
    static bool continuation(const DecodeEvent &e) { return e.kind == UsbPdMessage && (e.flags & DecodeEvent::Continued); }
    static unsigned header(const DecodeEvent &e) { return e.field & 0xFFFFu; }
    static unsigned sop(const DecodeEvent &e) { return (e.field >> 16) & 7u; }
    static unsigned messageType(unsigned header) { return header & 31u; }
    static bool dataRole(unsigned header) { return header >> 5 & 1u; }   // SOP: 1 DFP. SOP'/'': reserved.
    static unsigned revision(unsigned header) { return header >> 6 & 3u; } // 0 1.0, 1 2.0, 2 3.x.
    static bool powerRole(unsigned header) { return header >> 8 & 1u; }  // SOP: 1 Source. SOP'/'': 1 from a cable plug.
    static unsigned messageId(unsigned header) { return header >> 9 & 7u; }
    static unsigned dataObjects(unsigned header) { return header >> 12 & 7u; }
    static bool extended(unsigned header) { return header >> 15 & 1u; }
    // The extended header (Table 6.3).
    static unsigned dataSize(unsigned extendedHeader) { return extendedHeader & 0x1FFu; }
    static bool requestChunk(unsigned extendedHeader) { return extendedHeader >> 10 & 1u; }
    // An extended message's data bytes stored, after its extended header `eh` (padding and CRC left out);
    // 0 for a Request Chunk, which carries none.
    static unsigned extendedData(const DecodeEvent &e, unsigned eh);
    static unsigned chunkNumber(unsigned extendedHeader) { return extendedHeader >> 11 & 15u; }
    static bool chunked(unsigned extendedHeader) { return extendedHeader >> 15 & 1u; }
    // An extended message's extended header, when stored.
    static bool extendedHeader(const ResultSet &set, const DecodeEvent &e, unsigned &value);
    static uint32_t bitQ4(const DecodeEvent &e) { return e.aux & 0xFFFFFFu; } // Points a bit, x16.
    // The CRC is compared and its trailer is after this event's bytes: not on a first segment.
    static bool crcCompared(const DecodeEvent &e) {
        return e.kind == UsbPdMessage && !(e.flags & NotChecked) && !(e.field & Continues);
    }
    // The CRC received and calculated (from the payload's tail): false when not compared or not stored.
    static bool crc(const ResultSet &set, const DecodeEvent &e, uint32_t &received, uint32_t &calculated);
    // The 32-bit objects a message carries that are stored: a data message's data objects; the whole PDOs
    // in an EPR_Source/Sink_Capabilities chunk (or unchunked); none otherwise, nor in a CONT segment.
    static unsigned objects(const ResultSet &set, const DecodeEvent &e);
    static bool object(const ResultSet &set, const DecodeEvent &e, unsigned i, uint32_t &value);
    // The position (from 0) of object 0: in chunk 1 of EPR capabilities 7 (PDO 8, after PDO 7's
    // second half); else 0.
    static unsigned firstObject(const ResultSet &set, const DecodeEvent &e);
    // The bytes a chunk's data begins with that end a PDO of the chunk before it (2 in chunk 1).
    static unsigned splitPdo(unsigned eh) { return chunked(eh) ? (4u - chunkNumber(eh) * ChunkBytes % 4u) % 4u : 0u; }
    static unsigned resetKind(const DecodeEvent &e) { return e.field & 3u; }
    // The message's name (Tables 6.5, 6.6, 6.53), shortened; null when the type is reserved.
    static const char *messageName(unsigned header);
    static const char *sopName(unsigned sop);
    // Capabilities: Source_Capabilities, Sink_Capabilities, EPR_Source/Sink_Capabilities.
    static bool capabilities(unsigned header);
    // A Power Data Object (§6.4.1) as text: "5V 3A", "PPS 3.3-21V 5A", "Var 5-12V 2A", "Bat 5-12V 30W",
    // "AVS 15-28V 140W", "SPR AVS 3A/2.25A"; "empty" for 0 (an unused SPR position of EPR capabilities).
    static void pdoText(uint32_t pdo, char *out, unsigned capacity);
    // A Request Data Object (§6.4.2) for the PDO it names: "#2 9V 3A"; 0, not known: "#2 ? 2004B12C".
    static void rdoText(uint32_t rdo, uint32_t pdo, char *out, unsigned capacity);
    // The PDO a Request or EPR_Request at `index` names: an EPR_Request's own copy, else from the latest
    // Source_Capabilities or EPR_Source_Capabilities before it (its chunks in order, back to chunk 0), no
    // Hard Reset since. 0 when not known: not a Request, none found, or the latest one not received whole
    // (a CRC not passed, a framing error, a chunk missing or of another message).
    static uint32_t requestedPdo(const ResultSet &set, unsigned index);
private:
    enum class State : uint8_t { Hunt, Data, Done };
    void edge(uint32_t index, ResultSet &result);
    void bit(unsigned value, uint32_t start, uint32_t end, ResultSet &result);
    void hunt(unsigned value, uint32_t start, uint32_t end, ResultSet &result);
    // Follows the alternating run and looks for the ordered set at each break; `last`: the burst ended,
    // the starts with all 20 bits received are compared.
    void advance(bool last, ResultSet &result);
    bool orderedSet(uint32_t received, ResultSet &result);
    void symbol(unsigned code, uint32_t end, ResultSet &result);
    void complete(uint32_t last, bool eop, uint16_t flags, ResultSet &result);
    void endBurst(uint32_t last, bool cutEnd, ResultSet &result);
    void newBurst(uint32_t index);
    void runFrom(uint32_t position);
    uint32_t bitStart(uint32_t position) const { return position ? ends_[(position - 1) % Ends] : firstStart_; }
    unsigned historyBit(uint32_t position) const { return unsigned(history_ >> (huntBits_ - 1 - position)) & 1u; }
    // Every event's flags: too few points a bit, and Cut while the record began inside the burst.
    uint16_t base() const { return uint16_t((fsLow_ ? unsigned(FsLow) : 0u) | (startCut_ ? unsigned(DecodeEvent::Cut) : 0u)); }
    static constexpr uint32_t NoBreak = 0xFFFFFFFFu;
    // The history must reach from the earliest start compared (StartSpan + 1 before a break) to the
    // break's 21st bit: 30 bits, and the run's next bit is classified at most 21 bits back.
    static constexpr unsigned MinPreamble = 8, StartSpan = 8, Ends = 32, PreambleBits = 64, Retries = 3;
    EventWriter writer_;
    uint64_t history_ = 0;  // The burst's last bits, the newest in bit 0.
    uint32_t ends_[Ends]{}; // The end point of each of the last bits (by position mod Ends).
    uint32_t nominalQ8_ = 0, bitQ8_ = 0, lowQ8_ = 0, highQ8_ = 0; // Points a bit, x256.
    uint32_t previous_ = 0, burstFirst_ = 0, firstStart_ = 0, secondStart_ = 0, halfStart_ = 0, huntBits_ = 0;
    uint32_t preamblePoint_ = 0; // Where the burst's first run of MinPreamble alternating bits began.
    uint32_t splitAt_ = 0;       // Where a message's 255th byte ended.
    uint32_t run_ = 0, runStart_ = 0, runPoint_ = 0, scan_ = 0, breakAt_ = NoBreak, packetFirst_ = 0;
    uint16_t nibbles_ = 0, flags_ = 0;
    uint8_t bytes_[MaxBytes]{};
    uint8_t symbol_ = 0, symbolBits_ = 0, sop_ = 0, retries_ = 0;
    int8_t level_ = -1;
    State state_ = State::Hunt;
    bool configured_ = false, fsLow_ = false, edgeSeen_ = false, half_ = false, halfGlitch_ = false, startCut_ = false;
};
} // namespace openosc::decoding::protocols
