#include "openosc/decode/table_text.hpp"
#include "openosc/decode/protocols/can_fd_view.hpp"
#include "openosc/decode/protocols/dmx.hpp"
#include "openosc/decode/protocols/mavlink.hpp"
#include "openosc/decode/protocols/onewire.hpp"
#include "openosc/decode/protocols/modbus.hpp"
#include "openosc/decode/protocols/sbus.hpp"
#include "openosc/decode/protocols/crsf.hpp"
#include "openosc/decode/protocols/dshot.hpp"
#include "openosc/decode/protocols/usb_pd.hpp"
#include "openosc/decode/protocols/ws2812.hpp"
#include "openosc/decode/protocols/ir.hpp"
#include "openosc/decode/protocols/mdio.hpp"
#include <algorithm>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstring>

// Integers only in the formats: the firmware's nano printf has no %f or %g.
namespace openosc::decoding {
namespace {
using namespace protocols;
constexpr long TimeLimit = 9999999; // "-99999.99": Time characters in hundredths.
constexpr struct { const char *name; int exponent; } Units[] = {{"ns", -9}, {"us", -6}, {"ms", -3}, {"s", 0}};
double scale(int exponent) { return std::pow(10.0, -exponent); }
// Text cut to `width` characters ('~' marks the cut) or padded with spaces to it.
void cell(char *out, const char *text, unsigned width) {
    const size_t length = std::strlen(text);
    if (length > width) { std::memcpy(out, text, width - 1); out[width - 1] = '~'; }
    else { std::memcpy(out, text, length); std::memset(out + length, ' ', width - length); }
}
void hundredths(long value, char *out, unsigned capacity) {
    const long magnitude = value < 0 ? -value : value;
    std::snprintf(out, capacity, "%s%ld.%02ld", value < 0 ? "-" : "", magnitude / 100, magnitude % 100);
}
// Appends to a fixed line; false (nothing added) when the text would pass the line's width.
struct Writer {
    char *out;
    unsigned used = 0, width;
    Writer(char *o, unsigned w) : out(o), width(w) { out[0] = 0; }
    bool add(const char *format, ...) __attribute__((format(printf, 2, 3))) {
        char text[64];
        va_list args;
        va_start(args, format);
        std::vsnprintf(text, sizeof text, format, args);
        va_end(args);
        const size_t n = std::strlen(text);
        if (used + n > width) return false;
        std::memcpy(out + used, text, n + 1);
        used += unsigned(n);
        return true;
    }
};
bool wideCan(const ResultSet &set) { // A 29-bit CAN ID in the set: the wide ID column.
    if (set.protocol() != Protocol::Can) return false;
    for (unsigned i = 0; i < set.count(); ++i)
        if (set.event(i).kind == CanFrame && (set.event(i).field >> 29 & 1)) return true;
    return false;
}
unsigned idWidth(const ResultSet *set) { return set && wideCan(*set) ? 8 : 4; }
// Hex digits of one element: UART and SPI carry their bits in the format meta.
unsigned digits(const DecodeEvent &e) {
    const unsigned kind = protocolOf(e.kind);
    const unsigned bits = (kind == 1 || kind == 3) && formatMeta(e.format) ? formatMeta(e.format) : 8 * elementBytes(e.format);
    return bits ? (bits + 3) / 4 : 2;
}
unsigned element(const ResultSet &set, const DecodeEvent &e, unsigned i) {
    const unsigned size = elementBytes(e.format);
    const uint8_t *p = set.pool(uint16_t(e.payload + i * size));
    return size == 2 ? unsigned(p[0] | p[1] << 8) : p[0];
}
bool payload(const DecodeEvent &e) { return e.payload != 0xFFFF && e.count && elementBytes(e.format); }
// A DMX512 packet's first row: its Detail lists every slot of the packet, the CONT rows' too (GitHub #263).
bool wholePacket(const DecodeEvent &e) { return e.kind == DmxPacket && !(e.flags & DecodeEvent::Continued); }
// The elements Detail lists for event `index`, and element `k` of them.
unsigned detailCount(const ResultSet &set, unsigned index) {
    const auto &e = set.event(index);
    return wholePacket(e) ? DmxDecoder::slots(set, index) : e.count;
}
unsigned detailElement(const ResultSet &set, unsigned index, unsigned k) {
    const unsigned last = wholePacket(set.event(index)) ? DmxDecoder::lastSegment(set, index) : index;
    while (k >= set.event(index).count && index < last) { k -= set.event(index).count; ++index; }
    return element(set, set.event(index), k);
}
// What Detail's time, points and flags lines describe for event `index`: the event, or on a DMX512
// packet's first row the whole packet. The packet's end flags (FE, LEN, CUT, OPEN, EVT>) are on its
// last row only, so its rows' flags are combined, CONT left out.
struct Extent {
    uint32_t last;
    uint16_t flags;
};
Extent detailExtent(const ResultSet &set, unsigned index) {
    const auto &e = set.event(index);
    if (!wholePacket(e)) return {e.last, e.flags};
    const unsigned last = DmxDecoder::lastSegment(set, index);
    uint16_t flags = 0;
    for (unsigned i = index; i <= last; ++i) flags |= set.event(i).flags;
    return {set.event(last).last, uint16_t(flags & ~DecodeEvent::Continued)};
}
// The elements in HEX, space separated, as many as the writer holds (a '~' when cut).
void elements(const ResultSet &set, const DecodeEvent &e, Writer &w) {
    if (!payload(e)) return;
    const unsigned d = digits(e);
    for (unsigned i = 0; i < e.count; ++i) {
        const bool more = i + 1 < e.count;
        if (w.used + d + (more ? 2 : 0) > w.width) { w.add("~"); return; }
        w.add("%0*X%s", int(d), element(set, e, i), more ? " " : "");
    }
}
// An ISO CAN FD frame's mark before its data: FD (no BRS) / FB (BRS), 'e' when ESI is recessive.
const char *fdMark(const CanFdView &v) { return v.brs ? (v.esi ? "FBe" : "FB") : (v.esi ? "FDe" : "FD"); }
void canId(const CanFdView &v, char *id, unsigned idSize) { std::snprintf(id, idSize, v.extended ? "%08X" : "%03X", unsigned(v.id)); }
// An Extended DShot Telemetry reply's label: the type and its value. Voltage is in 0.25 V steps and the
// nano printf has no %f, so it is shown as whole.hundredths. The caller has already checked extended().
void dshotEdtLabel(const DecodeEvent &e, char *out, unsigned cap) {
    const unsigned val = DshotDecoder::edtValue(e);
    switch (DshotDecoder::edtType(e)) {
    case DshotDecoder::EdtTemperature: std::snprintf(out, cap, "%u C", val); return;
    case DshotDecoder::EdtVoltage: { const unsigned q = val * 25u; std::snprintf(out, cap, "%u.%02u V", q / 100u, q % 100u); return; }
    case DshotDecoder::EdtCurrent: std::snprintf(out, cap, "%u A", val); return;
    case DshotDecoder::EdtDebug1: std::snprintf(out, cap, "dbg1 %02X", val); return;
    case DshotDecoder::EdtDebug2: std::snprintf(out, cap, "dbg2 %02X", val); return;
    case DshotDecoder::EdtStress: std::snprintf(out, cap, "stress %u", val); return;
    default: std::snprintf(out, cap, "status %02X", val); return; // EdtStatus (0xE).
    }
}
// USB PD: the message's sender for the ID column. SOP: its power role; SOP'/SOP'': the ordered set.
void usbPdId(const DecodeEvent &e, char *id, unsigned idSize) {
    const unsigned s = UsbPdDecoder::sop(e), h = UsbPdDecoder::header(e);
    if (s == UsbPdDecoder::SopPlain) std::snprintf(id, idSize, "%s", UsbPdDecoder::powerRole(h) ? "SRC" : "SNK");
    else std::snprintf(id, idSize, "%s", s == UsbPdDecoder::SopPrime ? "S'" : s == UsbPdDecoder::SopDoublePrime ? "S''" : "DBG");
}
bool usbPdRequest(unsigned h) { // Request or EPR_Request: the first data object is an RDO.
    return !UsbPdDecoder::extended(h) && UsbPdDecoder::dataObjects(h) &&
           (UsbPdDecoder::messageType(h) == 2 || UsbPdDecoder::messageType(h) == 9);
}
// Detail lines of a message before its objects: header, CRC, bit rate, and an extended header's.
unsigned usbPdHead(const DecodeEvent &e) {
    return 3u + (UsbPdDecoder::headerKnown(e) && UsbPdDecoder::extended(UsbPdDecoder::header(e)) &&
                 !UsbPdDecoder::continuation(e) ? 1u : 0u);
}
// The message name, then what its objects say: the PDOs of capabilities, a Request's choice.
void usbPdSummary(const ResultSet &set, unsigned index, Writer &w) {
    const auto &e = set.event(index);
    const unsigned h = UsbPdDecoder::header(e);
    const char *name = UsbPdDecoder::messageName(h);
    if (name) w.add("%s", name);
    else w.add("%s%u", UsbPdDecoder::extended(h) ? "ext" : UsbPdDecoder::dataObjects(h) ? "data" : "ctl", UsbPdDecoder::messageType(h));
    char text[32];
    uint32_t v = 0;
    unsigned eh = 0;
    if (UsbPdDecoder::extendedHeader(set, e, eh) && UsbPdDecoder::chunked(eh) &&
        (UsbPdDecoder::chunkNumber(eh) || UsbPdDecoder::requestChunk(eh))) // A later chunk, or the request for one.
        w.add(UsbPdDecoder::requestChunk(eh) ? " req c%u" : " c%u", UsbPdDecoder::chunkNumber(eh));
    if (UsbPdDecoder::capabilities(h)) { // Every PDO while it fits, with room kept for '~' before the last.
        const unsigned count = UsbPdDecoder::objects(set, e);
        unsigned shown = count; // After the last PDO not 0, no '~' is needed.
        while (shown && UsbPdDecoder::object(set, e, shown - 1, v) && !v) --shown;
        bool first = true;
        for (unsigned i = 0; i < shown && UsbPdDecoder::object(set, e, i, v); ++i) {
            if (!v) continue; // An unused SPR position of EPR capabilities: in Detail only.
            UsbPdDecoder::pdoText(v, text, sizeof text);
            const unsigned need = unsigned(std::strlen(text)) + (first ? 1u : 2u) + (i + 1 < shown ? 1u : 0u);
            if (w.used + need > w.width) { w.add("~"); return; }
            w.add(first ? " %s" : ", %s", text);
            first = false;
        }
    } else if (usbPdRequest(h) && UsbPdDecoder::object(set, e, 0, v)) { // The choice; its raw RDO is in Detail.
        const uint32_t pdo = UsbPdDecoder::requestedPdo(set, index);
        if (pdo) UsbPdDecoder::rdoText(v, pdo, text, sizeof text);
        else std::snprintf(text, sizeof text, "#%u ?", unsigned(v >> 28));
        if (!w.add(" %s", text)) w.add(" #%u~", unsigned(v >> 28));
    }
}
// Detail lines of a USB PD event: header, CRC and bit rate, then one line an object stored.
void usbPdLine(const ResultSet &set, unsigned index, const Settings &s, unsigned n, Writer &w) {
    const auto &e = set.event(index);
    char r[24] = "?";
    if (set.samplesPerSecond.valid() && UsbPdDecoder::bitQ4(e))
        TableText::quantity(set.samplesPerSecond.value() * 16.0 / double(UsbPdDecoder::bitQ4(e)), "bit/s", r, sizeof r);
    if (e.kind == UsbPdReset) {
        if (n == 0) w.add("%s", UsbPdDecoder::resetKind(e) == UsbPdDecoder::HardReset ? "Hard Reset" : "Cable Reset");
        else w.add("%s CC CH%u", r, set.channel + 1u);
        return;
    }
    if (e.kind == UsbPdFragment) {
        if (n == 0) w.add("BMC bits, no ordered set");
        else w.add("CC CH%u", set.channel + 1u);
        return;
    }
    const unsigned h = UsbPdDecoder::header(e);
    if (n == 0 && UsbPdDecoder::continuation(e)) { // The bytes after the first 255, then the CRC.
        w.add("bytes 256-%u of the message", 255u + e.count);
        return;
    }
    if (n == 0) {
        if (!UsbPdDecoder::headerKnown(e)) { w.add("%s  header not received", UsbPdDecoder::sopName(UsbPdDecoder::sop(e))); return; }
        static constexpr const char *revisions[] = {"1.0", "2.0", "3.x", "?"};
        w.add("%s rev %s id %u", UsbPdDecoder::sopName(UsbPdDecoder::sop(e)), revisions[UsbPdDecoder::revision(h)],
              UsbPdDecoder::messageId(h));
        if (UsbPdDecoder::sop(e) == UsbPdDecoder::SopPlain)
            w.add(" %s %s", UsbPdDecoder::powerRole(h) ? "Source" : "Sink", UsbPdDecoder::dataRole(h) ? "DFP" : "UFP");
        else w.add(" %s", UsbPdDecoder::powerRole(h) ? "cable" : "port");
        return;
    }
    if (n == 1) { // Every line fits the 43 columns: at most "CRC bad rx 5DFAAC6E calc 5DFAAC6F" (33).
        uint32_t rx = 0, calc = 0;
        if (e.flags & NotChecked) w.add("CRC not received");
        else if (UsbPdDecoder::continues(e)) w.add("CRC in the CONT row after it");
        else if (!UsbPdDecoder::crc(set, e, rx, calc)) w.add("CRC not received");
        else if (rx == calc) w.add("CRC %08lX ok", static_cast<unsigned long>(rx));
        else w.add("CRC bad rx %08lX calc %08lX", static_cast<unsigned long>(rx), static_cast<unsigned long>(calc));
        return;
    }
    if (n == 2) {
        w.add("%s CC CH%u", r, set.channel + 1u);
        return;
    }
    const unsigned head = usbPdHead(e);
    if (n == 3 && head == 4) { // The extended header: "chunk 15 request, data size 511" at most.
        unsigned eh = 0;
        if (!UsbPdDecoder::extendedHeader(set, e, eh)) w.add("extended header not received");
        else if (!UsbPdDecoder::chunked(eh)) w.add("unchunked, data size %u", UsbPdDecoder::dataSize(eh));
        else w.add("chunk %u%s, data size %u", UsbPdDecoder::chunkNumber(eh), UsbPdDecoder::requestChunk(eh) ? " request" : "",
                   UsbPdDecoder::dataSize(eh));
        return;
    }
    const unsigned i = n - head;
    uint32_t v = 0;
    if (!UsbPdDecoder::object(set, e, i, v)) return;
    char text[40];
    if (UsbPdDecoder::capabilities(h)) {
        UsbPdDecoder::pdoText(v, text, sizeof text);
        w.add("PDO%u %s", UsbPdDecoder::firstObject(set, e) + i + 1u, text);
    } else if (usbPdRequest(h) && i == 0) {
        UsbPdDecoder::rdoText(v, UsbPdDecoder::requestedPdo(set, index), text, sizeof text);
        w.add("RDO %s%s", text, (v >> 26 & 1u) ? " mismatch" : ""); // B26: Capability Mismatch (§6.4.2).
    } else if (usbPdRequest(h) && UsbPdDecoder::messageType(h) == 9 && i == 1) { // EPR_Request: the PDO it copies.
        UsbPdDecoder::pdoText(v, text, sizeof text);
        w.add("PDO %s", text);
    } else w.add("DO%u %08lX", i + 1u, static_cast<unsigned long>(v));
}
// ID and DATA of event `index`, by its protocol and kind. CAN frames are read through CanFdView (the one
// reader of Classical and FD frames the table, Detail and the CSV share); one it refuses shows "bad".
void describe(const ResultSet &set, unsigned index, char *id, unsigned idSize, char *data, unsigned dataWidth) {
    const auto &e = set.event(index);
    std::snprintf(id, idSize, "--");
    Writer w(data, dataWidth);
    if (e.flags & DecodeEvent::Continued) w.add("+");
    switch (e.kind) {
    case UartBreak: case DmxBreak: w.add("BREAK"); return;
    case UartFragment: case I2cFragment: case LinFragment: case CanFragment: case DmxFragment: case OneWireFragment: case ModbusFragment: case Ws2812Fragment: case IrFragment: case MdioFragment: case MavlinkFragment: case SbusFragment: case CrsfFragment: case DshotFragment: case UsbPdFragment:
        w.add("fragment");
        return;
    case OneWireTransaction: // The ROM command, then the bytes after it.
        if (OneWireDecoder::hasCommand(e)) std::snprintf(id, idSize, "%02X", OneWireDecoder::command(e));
        break;
    case ModbusFrame: std::snprintf(id, idSize, "%02X", ModbusDecoder::address(e)); break; // The address, then the PDU.
    case MavlinkFrame: { // The message name (or its ID), then the payload bytes.
        const uint32_t msg = MavlinkDecoder::messageId(e);
        std::snprintf(id, idSize, "%lu", static_cast<unsigned long>(msg));
        const char *name = MavlinkDecoder::messageName(msg);
        if (name) w.add(payload(e) ? "%s " : "%s", name);
        else if (payload(e)) w.add("msg%lu ", static_cast<unsigned long>(msg));
        break;
    }
    case SbusFrame: { // The first four channels in decimal, then failsafe / frame-lost markers.
        for (unsigned c = 0; c < 4 && c < e.count; ++c) w.add(c ? " %u" : "%u", element(set, e, c));
        if (SbusDecoder::failsafe(e)) w.add(" FS");
        else if (SbusDecoder::frameLost(e)) w.add(" LOST");
        return;
    }
    case CrsfFrame: { // The type name (or number), then the payload; RC channels decode to channel values.
        const unsigned t = CrsfDecoder::type(e);
        std::snprintf(id, idSize, "%02X", t);
        const char *name = CrsfDecoder::typeName(t);
        if (t == CrsfDecoder::TypeRcChannels && e.count >= 22) {
            uint8_t raw[22];
            for (unsigned i = 0; i < 22; ++i) raw[i] = uint8_t(element(set, e, i));
            uint16_t ch[16];
            SbusDecoder::unpack(raw, ch);
            if (name) w.add("%s ", name);
            for (unsigned c = 0; c < 4; ++c) w.add(c ? " %u" : "%u", ch[c]);
            return;
        }
        if (name) w.add(payload(e) ? "%s " : "%s", name);
        else if (payload(e)) w.add("t%02X ", t);
        break;
    }
    case DshotFrame: { // The throttle (disarm/command/percent) and a telemetry-request marker.
        const unsigned thr = DshotDecoder::throttle(e);
        std::snprintf(id, idSize, "%u", thr);
        if (thr == 0) w.add("disarm");
        else if (thr < 48) w.add("cmd %u", thr);
        else w.add("%u (%u%%)", thr, (thr - 48) * 100u / 1999u);
        if (DshotDecoder::telemetry(e)) w.add(" TLM");
        return;
    }
    case DshotTelemetry: { // The decoded eRPM, an EDT quantity, or a stopped / undecodable reply.
        if (e.flags & CheckFailed) { w.add("bad reply"); return; }
        if (DshotDecoder::stopped(e)) { std::snprintf(id, idSize, "0"); w.add("stopped"); return; }
        if (DshotDecoder::extended(e)) { // Extended DShot Telemetry: temperature / voltage / current / ...
            char lbl[20];
            dshotEdtLabel(e, lbl, sizeof lbl);
            if (DshotDecoder::edtType(e) == DshotDecoder::EdtVoltage) {
                const unsigned q = DshotDecoder::edtValue(e) * 25u;
                std::snprintf(id, idSize, "%u.%02u", q / 100u, q % 100u);
            } else std::snprintf(id, idSize, "%u", DshotDecoder::edtValue(e));
            w.add("%s", lbl);
            return;
        }
        const uint32_t p = DshotDecoder::periodMicros(e);
        const unsigned long erpm = p ? 60000000UL / p : 0;
        std::snprintf(id, idSize, "%lu", erpm);
        w.add("%lu eRPM  %lu us", erpm, static_cast<unsigned long>(p));
        return;
    }
    case UsbPdMessage: // The sender, then the message and its objects.
        if (!UsbPdDecoder::headerKnown(e)) { w.add("%s ..", UsbPdDecoder::sopName(UsbPdDecoder::sop(e))); return; }
        usbPdId(e, id, idSize);
        if (UsbPdDecoder::continuation(e)) elements(set, e, w); // The rest of a long message: its bytes.
        else usbPdSummary(set, index, w);
        return;
    case UsbPdReset:
        std::snprintf(id, idSize, "RST");
        w.add("%s", UsbPdDecoder::resetKind(e) == UsbPdDecoder::HardReset ? "Hard Reset" : "Cable Reset");
        return;
    case Ws2812Pixel: std::snprintf(id, idSize, "%u", Ws2812Decoder::led(e)); break; // The LED number, then green, red, blue.
    case IrNecRepeat: w.add("repeat"); return;
    case IrRc5Frame: std::snprintf(id, idSize, "%02X", IrDecoder::address(e)); break; // Address, command.
    case IrRc6Frame: // Mode 0: the address, then address and command. Another mode: the mode, then its data.
        if (IrDecoder::rc6Mode(e)) w.add("M%u ", IrDecoder::rc6Mode(e));
        else std::snprintf(id, idSize, "%02X", IrDecoder::address(e));
        break;
    case IrNecFrame:
        if (IrDecoder::bits(e) >= 8) std::snprintf(id, idSize, "%0*X", int(IrDecoder::addressBits(e) / 4), IrDecoder::address(e));
        break;
    case MdioFrame: // The PHY, then R or W, the register and the data word.
        if (MdioDecoder::bits(e) < MdioDecoder::FrameBits) { w.add("%u of 32 bits", MdioDecoder::bits(e)); return; }
        std::snprintf(id, idSize, "%02X", MdioDecoder::phy(e));
        w.add("%c%02X ", MdioDecoder::direction(e) ? MdioDecoder::direction(e) : '?', MdioDecoder::reg(e));
        break;
    case DmxPacket: std::snprintf(id, idSize, "%02X", DmxDecoder::startCode(e)); break; // The START code, then the slots.
    case I2cTransaction:
        std::snprintf(id, idSize, (e.aux & 2) ? "%03X%c" : "%02X%c", unsigned(e.field), (e.aux & 1) ? 'R' : 'W');
        break;
    case LinFrame: if (e.field) std::snprintf(id, idSize, "%02X", unsigned(e.field & 0x3F)); break;
    case CanFrame: {
        CanFdView v;
        if (!CanFdView::of(set, index, v)) { w.add("bad frame"); return; }
        canId(v, id, idSize);
        if (v.rtr) { w.add("RTR dlc %u", v.dlc); return; }
        if (v.fd) w.add(e.count ? "%s " : "%s", fdMark(v));
        break;
    }
    case CanErrorFlag: std::snprintf(id, idSize, "ERR"); w.add("error flag %lub", static_cast<unsigned long>(e.aux)); return;
    case CanOverload: std::snprintf(id, idSize, "OVL"); w.add("overload %lub", static_cast<unsigned long>(e.aux)); return;
    default: break;
    }
    elements(set, e, w);
}
const char *kindName(uint8_t kind) {
    switch (kind) {
    case UartData: return "UART data"; case UartBreak: return "UART break"; case UartFragment: return "UART fragment";
    case I2cTransaction: return "I2C transaction"; case I2cFragment: return "I2C fragment";
    case SpiFrame: return "SPI frame"; case LinFrame: return "LIN frame"; case LinFragment: return "LIN fragment";
    case CanFrame: return "CAN frame"; case CanErrorFlag: return "CAN error flag"; case CanOverload: return "CAN overload";
    case CanFragment: return "CAN fragment"; case DmxPacket: return "DMX512 packet"; case DmxBreak: return "DMX512 break";
    case DmxFragment: return "DMX512 fragment";
    case OneWireTransaction: return "1-Wire transaction";
    case OneWireFragment: return "1-Wire fragment";
    case ModbusFrame: return "Modbus frame";
    case ModbusFragment: return "Modbus fragment";
    case Ws2812Pixel: return "WS2812 LED";
    case Ws2812Fragment: return "WS2812 fragment";
    case IrNecFrame: return "IR NEC frame";
    case IrNecRepeat: return "IR NEC repeat";
    case IrRc5Frame: return "IR RC-5 frame";
    case IrRc6Frame: return "IR RC-6 frame";
    case IrFragment: return "IR fragment";
    case MdioFrame: return "MDIO frame";
    case MdioFragment: return "MDIO fragment";
    case MavlinkFrame: return "MAVLink frame";
    case MavlinkFragment: return "MAVLink fragment";
    case SbusFrame: return "SBUS frame";
    case SbusFragment: return "SBUS fragment";
    case CrsfFrame: return "CRSF frame";
    case CrsfFragment: return "CRSF fragment";
    case DshotFrame: return "DShot frame";
    case DshotFragment: return "DShot fragment";
    case DshotTelemetry: return "DShot telemetry";
    case UsbPdMessage: return "USB PD message";
    case UsbPdReset: return "USB PD reset";
    case UsbPdFragment: return "USB PD fragment";
    default: return "event";
    }
}
double seconds(const ResultSet &set, int64_t points) { return double(points) / set.samplesPerSecond.value(); }
const char *romCommandName(unsigned command) { // The ROM commands of the DS18B20 datasheet.
    switch (command) {
    case 0x33: return "Read ROM"; case 0x55: return "Match ROM"; case 0xCC: return "Skip ROM";
    case 0xF0: return "Search ROM"; case 0xEC: return "Alarm Search"; default: return "";
    }
}
// The public function codes of the MODBUS Application Protocol Specification (section 6).
const char *modbusFunction(unsigned code) {
    switch (code) {
    case 0x01: return "Read Coils"; case 0x02: return "Read Discrete Inputs"; case 0x03: return "Read Holding Registers";
    case 0x04: return "Read Input Registers"; case 0x05: return "Write Single Coil"; case 0x06: return "Write Single Register";
    case 0x07: return "Read Exception Status"; case 0x08: return "Diagnostics"; case 0x0B: return "Get Comm Event Counter";
    case 0x0C: return "Get Comm Event Log"; case 0x0F: return "Write Multiple Coils"; case 0x10: return "Write Multiple Registers";
    case 0x11: return "Report Slave ID"; case 0x14: return "Read File Record"; case 0x15: return "Write File Record";
    case 0x16: return "Mask Write Register"; case 0x17: return "Read/Write Registers"; case 0x18: return "Read FIFO Queue";
    default: return "";
    }
}
// Detail: the lines of an event's own protocol fields (two, CAN frames more), then its thresholds.
unsigned protocolLines(const ResultSet &set, unsigned index) {
    const auto &e = set.event(index);
    if (e.kind == UsbPdMessage) return usbPdHead(e) + UsbPdDecoder::objects(set, e); // Only the objects stored.
    if (e.kind != CanFrame) return 2;
    return (e.field & canfd::Fdf) ? 6 : 3;
}
void rateAt(uint32_t bitrate, uint16_t permille, char *out, unsigned capacity) { // "500kbit/s@75.0%"
    char rate[16];
    TableText::quantity(bitrate, "bit/s", rate, sizeof rate);
    std::snprintf(out, capacity, "%s@%u.%u%%", rate, permille / 10u, permille % 10u);
}
const char *stopName(canfd::Stop stop) {
    static constexpr const char *names[] = {"EOF ok", "arbitration", "control", "data", "stuff count", "CRC",
                                            "CRC delimiter", "ACK slot", "ACK delimiter", "EOF", "data clock"};
    static_assert(sizeof names / sizeof *names == unsigned(canfd::Stop::Count), "a name per stop");
    return unsigned(stop) < unsigned(canfd::Stop::Count) ? names[unsigned(stop)] : "?";
}
// A CAN frame's fields, all from CanFdView: format and ID, FD control bits, both rates, the CRC whole
// (CanFdView::hexDigits: 4, 5 or 6 digits), the FD stuff count and where the frame's reception stopped.
void canLine(const ResultSet &set, unsigned index, const Settings &s, unsigned n, Writer &w) {
    CanFdView v;
    if (!CanFdView::of(set, index, v)) { if (!n) w.add("descriptor refused: not shown"); return; }
    char a[24], b[24];
    if (!v.fd) n = n == 0 ? 0 : n == 1 ? 2 : 3; // Classical: ID, rate, CRC.
    switch (n) {
    case 0:
        w.add("%sID 0x%X %s %s DLC ", v.fd ? "FD " : "", unsigned(v.id), v.extended ? "ext" : "std",
              v.fd ? "data" : v.rtr ? "remote" : "data");
        if (v.dlcKnown) w.add("%u = %uB", v.dlc, v.length); else w.add("?");
        return;
    case 1:
        w.add("BRS %u ESI %u RRS %c res %c%s", v.brs, v.esi, v.rrsRecessive ? 'r' : 'd', v.resRecessive ? 'r' : 'd',
              v.dataPhase ? " data phase" : "");
        return;
    case 2:
        rateAt(s.can.bitrate, s.can.samplePointPermille, a, sizeof a);
        if (v.fd && v.brs) { rateAt(s.can.dataBitrate, s.can.dataSamplePointPermille, b, sizeof b); w.add("nom %s data %s", a, b); }
        else w.add("nom %s%s", a, v.fd ? " (no BRS)" : "");
        return;
    case 3:
        if (v.crcBits) {
            const int digits = int(CanFdView::hexDigits(v.crcBits));
            w.add("CRC%u rx %0*lX calc %0*lX", v.crcBits, digits, static_cast<unsigned long>(v.crcReceived), digits,
                  static_cast<unsigned long>(v.crcCalculated));
        } else w.add("CRC not received");
        w.add(" ACK %s", (set.event(index).flags & NoAck) ? "missing" : "ok");
        return;
    case 4:
        if (!v.sbcReceived) { w.add("SBC not received"); return; }
        w.add("SBC %u%u%u P%u = %u own %u %s", v.sbcRaw >> 3 & 1u, v.sbcRaw >> 2 & 1u, v.sbcRaw >> 1 & 1u, v.sbcRaw & 1u,
              v.sbcValue, v.sbcCalculated, !v.sbcParityOk ? "parity" : v.sbcValue != v.sbcCalculated ? "mismatch" : "ok");
        return;
    default:
        w.add("stop %s  CRC del %ub ACK %ub", stopName(v.stop), v.crcDelimiter2 ? 2u : 1u, v.ack2 ? 2u : 1u);
        return;
    }
}
// Detail: the levels this record was decoded with (ResultSet, never the settings now), a line each:
// threshold and the hysteresis used, Auto with its percentage (each line its own swing).
unsigned levelLines(const ResultSet &set) {
    const unsigned n = set.difference ? 1u : unsigned(set.lines & 1) + unsigned(set.lines >> 1 & 1);
    return n ? n : 1;
}
void levelLine(const ResultSet &set, unsigned n, Writer &w) {
    if (!set.levelsKnown) { w.add("levels: not measured"); return; }
    unsigned c = 0;
    if (!set.difference) for (unsigned k = 0; c < 2; ++c) if ((set.lines >> c & 1) && k++ == n) break;
    char a[24], b[24];
    TableText::millivolts(set.thresholdMv[c & 1], a, sizeof a);
    TableText::millivolts(set.hysteresisMv[c & 1], b, sizeof b);
    if (set.difference) w.add("%s thr %s hyst %s", set.protocol() == Protocol::Can ? "CANH-CANL" : "CH1-CH2", a, b);
    else w.add("CH%u thr %s hyst %s", (c & 1) + 1, a, b);
    // RS-232: the band may be its floor (Protocols::autoHysteresisFloorMv), wider than the swing's share.
    const uint32_t floor = Protocols::autoHysteresisFloorMv(set.protocol(), set.thresholdMv[c & 1]);
    if (set.hysteresisAuto) {
        if (floor && set.hysteresisMv[c & 1] == floor) w.add(" auto min");
        else w.add(" auto%u%%", Protocols::AutoHysteresisPercent);
    }
}
// Detail: the result's quality in full (the info line may cap or drop the counts): EVT> (lost
// descriptors + dropped units), OVR, CLIP points, Fs LOW seen, glitches.
void qualityLine(const ResultSet &set, Writer &w) {
    w.add("result");
    const unsigned before = w.used;
    if (set.lost() + set.dropped) w.add(" EVT>%lu", static_cast<unsigned long>(set.lost() + set.dropped));
    if (set.overflows) w.add(" OVR%lu", static_cast<unsigned long>(set.overflows));
    if (set.clipped) w.add(" CLIP%lu", static_cast<unsigned long>(set.clipped));
    if (set.flagsSeen & FsLow) w.add(" FsLOW");
    if (set.glitches) w.add(" glitch%lu", static_cast<unsigned long>(set.glitches));
    if (w.used == before) w.add(" quality ok");
}
void protocolLine(const ResultSet &set, unsigned index, const Settings &s, unsigned n, Writer &w) {
    const auto &e = set.event(index);
    if (e.kind == CanFrame) { canLine(set, index, s, n, w); return; }
    if (protocolOf(e.kind) == 16) { usbPdLine(set, index, s, n, w); return; }
    if (n == 0) {
        switch (protocolOf(e.kind)) {
        case 1: {
            static constexpr char parity[] = {'N', 'E', 'O', 'M', 'S'};
            static constexpr const char *stops[] = {"1", "1.5", "2"};
            w.add("%lu bd %u%c%s %s%s", static_cast<unsigned long>(s.uart.baud), s.uart.dataBits, parity[s.uart.parity % 5],
                  stops[(s.uart.stopHalfBits - 2) % 3], s.uart.msbFirst ? "MSB" : "LSB", s.uartInverted() ? " inv" : "");
            if (set.difference) w.add(" CH1-CH2"); else w.add(" %s CH%u", set.protocol() == Protocol::Rs485 ? "RO" : "RX", set.channel + 1u);
            return;
        }
        case 2:
            w.add("addr 0x%0*X %s %s SDA CH%u", (e.aux & 2) ? 3 : 2, unsigned(e.field), (e.aux & 1) ? "read" : "write",
                  (e.aux & 2) ? "10b" : "7b", s.i2c.sdaChannel + 1u);
            return;
        case 3:
            w.add("mode %u %u bit %s  no CS  SCLK CH%u", s.spi.mode, s.spi.bits, s.spi.msbFirst ? "MSB" : "LSB", s.spi.clockChannel + 1u);
            return;
        case 4: w.add("PID 0x%02X ID 0x%02X  CH%u", unsigned(e.field & 0xFF), unsigned(e.field & 0x3F), set.channel + 1u); return;
        case 5: w.add("dominant run %lu bits", static_cast<unsigned long>(e.aux)); return; // Error flag, overload.
        case 6: {
            if (e.kind == DmxFragment) { w.add("before the first BREAK"); return; }
            if (e.kind != DmxPacket) { w.add("no START code  %s", set.difference ? "CH1-CH2" : "RO"); return; }
            const unsigned startCode = DmxDecoder::startCode(e);
            if (!e.count) { w.add("SC %02X 0 slots", startCode); return; }
            const unsigned first = DmxDecoder::firstSlot(set, index), shown = detailCount(set, index);
            w.add("SC %02X slots %u-%u of %u", startCode, first, first + shown - 1, DmxDecoder::slots(set, index));
            return;
        }
        case 7:
            if (e.kind == OneWireFragment) { w.add("before the first reset"); return; }
            if (!OneWireDecoder::hasCommand(e)) { w.add("no ROM command  DQ CH%u", set.channel + 1u); return; }
            w.add("ROM %02X %s  DQ CH%u", OneWireDecoder::command(e), romCommandName(OneWireDecoder::command(e)), set.channel + 1u);
            return;
        case 8: {
            if (e.kind == ModbusFragment) { w.add("before the first 3.5 characters of idle"); return; }
            if (ModbusDecoder::address(e)) w.add("addr %u", ModbusDecoder::address(e)); else w.add("broadcast");
            if (!payload(e)) return;
            const unsigned function = element(set, e, 0);
            w.add(" fn %02X", function & 0x7Fu);
            if (!(function & 0x80u)) w.add(" %s", modbusFunction(function));
            else if (e.count > 1) w.add(" exception %02X", element(set, e, 1));
            else w.add(" exception");
            return;
        }
        case 9:
            if (e.kind == Ws2812Fragment) { w.add("before the first reset (50 us low)"); return; }
            w.add("LED %u", Ws2812Decoder::led(e));
            if (e.count == 3) w.add("  G %02X R %02X B %02X", element(set, e, 0), element(set, e, 1), element(set, e, 2));
            else w.add("  %u of 24 bits", Ws2812Decoder::partialBits(e));
            return;
        case 10:
            if (e.kind == IrFragment) { w.add((e.flags & DecodeEvent::Cut) ? "before the first leader" : "bursts between frames"); return; }
            if (e.kind == IrNecRepeat) { w.add("NEC repeat  IR CH%u", set.channel + 1u); return; }
            if (e.kind == IrRc5Frame) {
                w.add("RC-5 addr %02X cmd %02X  IR CH%u", IrDecoder::address(e), IrDecoder::command(e), set.channel + 1u);
                return;
            }
            if (e.kind == IrRc6Frame) {
                if (IrDecoder::rc6Mode(e)) w.add("RC-6 mode %u, %u bits  IR CH%u", IrDecoder::rc6Mode(e), IrDecoder::rc6Bits(e), set.channel + 1u);
                else w.add("RC-6 addr %02X cmd %02X  IR CH%u", IrDecoder::address(e), IrDecoder::command(e), set.channel + 1u);
                return;
            }
            if (IrDecoder::bits(e) < 24) { w.add("NEC %u of 32 bits  IR CH%u", IrDecoder::bits(e), set.channel + 1u); return; }
            w.add("NEC addr %0*X cmd %02X  IR CH%u", int(IrDecoder::addressBits(e) / 4), IrDecoder::address(e),
                  IrDecoder::command(e), set.channel + 1u);
            return;
        case 11: {
            if (e.kind == MdioFragment) { w.add("before the first idle bit"); return; }
            if (MdioDecoder::bits(e) < MdioDecoder::FrameBits) {
                w.add("%u of 32 bits  MDC CH%u", MdioDecoder::bits(e), set.channel + 1u);
                return;
            }
            const char direction = MdioDecoder::direction(e);
            w.add("PHY %02X reg %02X %s  MDC CH%u", MdioDecoder::phy(e), MdioDecoder::reg(e),
                  direction == 'R' ? "read" : direction == 'W' ? "write" : "op?", set.channel + 1u);
            return;
        }
        case 12: {
            if (e.kind == MavlinkFragment) { w.add("before the first frame start"); return; }
            const uint32_t msg = MavlinkDecoder::messageId(e);
            w.add("v%u sys %u comp %u seq %u", MavlinkDecoder::v2(e) ? 2u : 1u, MavlinkDecoder::sysId(e),
                  MavlinkDecoder::compId(e), MavlinkDecoder::sequence(e));
            if (const char *name = MavlinkDecoder::messageName(msg)) w.add(" %s", name);
            else w.add(" msg %lu", static_cast<unsigned long>(msg));
            return;
        }
        case 13: {
            if (e.kind == SbusFragment) { w.add("before the first start byte"); return; }
            for (unsigned c = 0; c < 8 && c < e.count; ++c) w.add(c ? " %u" : "%u", element(set, e, c));
            if (SbusDecoder::failsafe(e)) w.add(" FAILSAFE");
            else if (SbusDecoder::frameLost(e)) w.add(" FRAME LOST");
            return;
        }
        case 14: {
            if (e.kind == CrsfFragment) { w.add("before the first address byte"); return; }
            const unsigned t = CrsfDecoder::type(e);
            if (const char *an = CrsfDecoder::addressName(CrsfDecoder::address(e))) w.add("%s", an);
            else w.add("addr %02X", CrsfDecoder::address(e));
            if (const char *tn = CrsfDecoder::typeName(t)) w.add(" %s", tn);
            else w.add(" type %02X", t);
            if (t == CrsfDecoder::TypeRcChannels && e.count >= 22) {
                uint8_t raw[22];
                for (unsigned i = 0; i < 22; ++i) raw[i] = uint8_t(element(set, e, i));
                uint16_t ch[16];
                SbusDecoder::unpack(raw, ch);
                w.add("  1:%u 2:%u 3:%u 4:%u", ch[0], ch[1], ch[2], ch[3]);
            }
            return;
        }
        case 15: {
            if (e.kind == DshotFragment) { w.add("incomplete frame (fewer than 16 bits)"); return; }
            if (e.kind == DshotTelemetry) { // Bidirectional reply: eRPM, an EDT quantity, or undecodable.
                if (e.flags & CheckFailed) { w.add("reply not decoded  SIG CH%u", set.channel + 1u); return; }
                if (DshotDecoder::stopped(e)) { w.add("motor stopped  SIG CH%u", set.channel + 1u); return; }
                if (DshotDecoder::extended(e)) {
                    char lbl[20];
                    dshotEdtLabel(e, lbl, sizeof lbl);
                    w.add("EDT %s  SIG CH%u", lbl, set.channel + 1u);
                    return;
                }
                const uint32_t p = DshotDecoder::periodMicros(e);
                w.add("eRPM %lu  period %lu us  SIG CH%u", p ? 60000000UL / p : 0UL,
                      static_cast<unsigned long>(p), set.channel + 1u);
                return;
            }
            const unsigned thr = DshotDecoder::throttle(e); // A command frame: the throttle (or disarm/command).
            if (thr == 0) w.add("disarm");
            else if (thr < 48) w.add("cmd %u", thr);
            else w.add("throttle %u (%u%%)", thr, (thr - 48) * 100u / 1999u);
            if (DshotDecoder::telemetry(e)) w.add(" TLM req");
            w.add("  SIG CH%u", set.channel + 1u);
            return;
        }
        default: return;
        }
    }
    switch (protocolOf(e.kind)) {
    case 2:
        w.add("addr %s NACKs %u first #%u end %s", (e.aux & 4) ? "NACK" : "ACK", unsigned(e.aux >> 16 & 0xFF),
              unsigned(e.aux >> 8 & 0xFF), (e.aux & 32) ? "STOP" : (e.aux & 16) ? "Sr" : "-");
        return;
    case 3: w.add("partial last word %u bits", unsigned(e.aux & 31)); return;
    case 6: { // ANSI E1.11 table 7: BREAK >= 88 us, MAB >= 8 us at the receiver.
        if (e.kind == DmxFragment) return;
        char a[24] = "?", b[24] = "?";
        if (set.samplesPerSecond.valid()) {
            TableText::quantity(seconds(set, DmxDecoder::breakPoints(e)), "s", a, sizeof a);
            TableText::quantity(seconds(set, DmxDecoder::mabPoints(e)), "s", b, sizeof b);
        }
        w.add("BREAK %s%s MAB %s 250k 8N2", (e.flags & Note) ? ">=" : "", a, b);
        return;
    }
    case 7: { // DS18B20 datasheet: reset >= 480 us, the presence pulse within 480 us after it.
        if (e.kind == OneWireFragment) return;
        char a[24] = "?";
        if (set.samplesPerSecond.valid()) TableText::quantity(seconds(set, OneWireDecoder::resetPoints(e)), "s", a, sizeof a);
        w.add("reset %s%s pres %s", (e.flags & Note) ? ">=" : "", a, OneWireDecoder::presence(e) ? "yes" : "no");
        if (OneWireDecoder::romChecked(e)) w.add(" CRC %02X %s", OneWireDecoder::romCrc(e), (e.flags & CheckFailed) ? "bad" : "ok");
        if (OneWireDecoder::spareBits(e)) w.add(" +%ub %02X", OneWireDecoder::spareBits(e), OneWireDecoder::spareValue(e));
        return;
    }
    case 8: {
        if (e.kind == ModbusFragment) return;
        static constexpr char parity[] = {'N', 'E', 'O', 'M', 'S'};
        static constexpr const char *stops[] = {"1", "1.5", "2"};
        if (ModbusDecoder::crcChecked(e)) w.add("CRC rx %04X calc %04X", ModbusDecoder::crcReceived(e), ModbusDecoder::crcCalculated(e));
        else w.add("CRC not received");
        w.add(" %lu bd 8%c%s", static_cast<unsigned long>(s.uart.baud), parity[s.uart.parity % 5], stops[(s.uart.stopHalfBits - 2) % 3]);
        return;
    }
    case 9:
        if (e.kind == Ws2812Pixel && e.count == 3)
            w.add("RGB #%02X%02X%02X  DIN CH%u", element(set, e, 1), element(set, e, 0), element(set, e, 2), set.channel + 1u);
        else w.add("DIN CH%u", set.channel + 1u);
        return;
    case 10:
        if (e.kind == IrRc5Frame) {
            w.add("toggle %u  S2 %u%s", IrDecoder::rc5Toggle(e), IrDecoder::rc5Extended(e) ? 0u : 1u,
                  IrDecoder::rc5Extended(e) ? " (extended)" : "");
            return;
        }
        if (e.kind == IrRc6Frame) { w.add("toggle %u  mode %u", IrDecoder::rc6Toggle(e), IrDecoder::rc6Mode(e)); return; }
        if (e.kind != IrNecFrame || e.count < 2) return;
        w.add("addr %s", (e.flags & Note) ? "16 bit" : "8 bit + inverse");
        if (e.count == 4) w.add("  cmd %s", (e.flags & CheckFailed) ? "inverse BAD" : "+ inverse ok");
        return;
    case 11: {
        if (e.kind != MdioFrame || MdioDecoder::bits(e) < MdioDecoder::FrameBits) return;
        const unsigned st = MdioDecoder::startBits(e), op = MdioDecoder::op(e), ta = MdioDecoder::turnaround(e);
        w.add("ST 0%u OP %u%u TA %u%u pre %u", st, op >> 1, op & 1u, ta >> 1, ta & 1u, MdioDecoder::preamble(e));
        return;
    }
    case 4:
        w.add("chk rx %02X calc %02X %s%s", unsigned(e.aux & 0xFF), unsigned(e.aux >> 8 & 0xFF),
              (e.aux >> 16 & 1) ? "enhanced" : "classic", (e.aux >> 17 & 1) ? " len table" : " len ?");
        return;
    case 12:
        if (e.kind == MavlinkFragment) return;
        if (MavlinkDecoder::crcChecked(e)) w.add("CRC %s", (e.flags & CheckFailed) ? "bad" : "ok");
        else w.add("CRC not checked");
        if (MavlinkDecoder::isSigned(e)) w.add(" signed");
        if (MavlinkDecoder::incompatUnknown(e)) w.add(" incompat!");
        w.add("  %lu bd 8N1 RX CH%u", static_cast<unsigned long>(s.uart.baud), set.channel + 1u);
        return;
    case 13:
        if (e.kind == SbusFragment) return;
        w.add("ch17 %u ch18 %u  100000 8E2 %s RX CH%u", SbusDecoder::ch17(e), SbusDecoder::ch18(e),
              s.uart.inverted ? "norm" : "inv", set.channel + 1u);
        return;
    case 14:
        if (e.kind == CrsfFragment) return;
        w.add("CRC %s  420000 8N1%s RX CH%u", (e.flags & CheckFailed) ? "bad" : (e.flags & NotChecked) ? "n/c" : "ok",
              s.uart.inverted ? " inv" : "", set.channel + 1u);
        return;
    case 15: { // Second DShot line: a command frame's CRC verdict and detected bit rate.
        if (e.kind != DshotFrame) return;
        char r[24] = "?";
        if (set.samplesPerSecond.valid() && DshotDecoder::period(e))
            TableText::quantity(set.samplesPerSecond.value() / double(DshotDecoder::period(e)), "bit/s", r, sizeof r);
        w.add("CRC %s  %s%s", (e.flags & CheckFailed) ? "bad" : "ok", r, s.uart.inverted ? "  bidir" : "");
        return;
    }
    default: return;
    }
}
} // namespace
void TableText::quantity(double value, const char *unit, char *out, unsigned capacity) {
    if (!std::isfinite(value)) { std::snprintf(out, capacity, "?"); return; }
    static constexpr struct { const char *prefix; double factor; } prefixes[] = {
        {"n", 1e-9}, {"u", 1e-6}, {"m", 1e-3}, {"", 1}, {"k", 1e3}, {"M", 1e6}, {"G", 1e9}};
    const double magnitude = std::fabs(value);
    unsigned p = 0;
    while (p + 1 < sizeof prefixes / sizeof *prefixes && magnitude / prefixes[p].factor >= 999.5) ++p;
    const double v = magnitude / prefixes[p].factor;
    const char *sign = value < 0 ? "-" : "";
    // Three significant digits: 850, 12.4, 1.23 (rounded at the precision shown).
    if (v >= 99.95) std::snprintf(out, capacity, "%s%ld%s%s", sign, long(std::lround(v)), prefixes[p].prefix, unit);
    else if (v >= 9.995) {
        const long n = std::lround(v * 10);
        std::snprintf(out, capacity, "%s%ld.%ld%s%s", sign, n / 10, n % 10, prefixes[p].prefix, unit);
    } else {
        const long n = std::lround(v * 100);
        std::snprintf(out, capacity, "%s%ld.%02ld%s%s", sign, n / 100, n % 100, prefixes[p].prefix, unit);
    }
}
void TableText::millivolts(int64_t mv, char *out, unsigned capacity) {
    const uint64_t magnitude = mv < 0 ? uint64_t(-(mv + 1)) + 1 : uint64_t(mv); // Volts below 2^32 for int32/uint32 mV.
    std::snprintf(out, capacity, "%s%lu.%03luV", mv < 0 ? "-" : "", static_cast<unsigned long>(magnitude / 1000),
                  static_cast<unsigned long>(magnitude % 1000));
}
TableText::Unit TableText::unit(const ResultSet &set) {
    Unit unit;
    if (!set.samplesPerSecond.valid()) return unit;
    const double rate = set.samplesPerSecond.value();
    const double before = set.timeOrigin() / rate, after = (double(set.samples) - set.timeOrigin()) / rate;
    const double widest = before > after ? before : std::fabs(after);
    for (const auto &u : Units) {
        unit = {u.name, u.exponent};
        if (widest * scale(u.exponent) * 100 <= TimeLimit) break;
    }
    return unit;
}
void TableText::header(const ResultSet *set, const Unit &unit, Line &out) {
    char time[16];
    std::snprintf(time, sizeof time, "%s,%s", set && !set->triggered ? "t0" : "t", unit.name);
    const unsigned id = idWidth(set), data = Columns - 1 - Time - 1 - id - 1 - 1 - Status;
    std::memset(out, ' ', Columns);
    cell(out + 1, time, Time);
    cell(out + 2 + Time, "ID", id);
    cell(out + 3 + Time + id, "DATA", data);
    cell(out + 4 + Time + id + data, "ST", Status);
    out[Columns] = 0;
}
const char *TableText::code(const DecodeEvent &e) {
    const unsigned protocol = protocolOf(e.kind);
    if (e.flags & StuffError) return "STF";
    if (e.flags & CheckFailed) return protocol == 5 || e.kind == OneWireTransaction || e.kind == ModbusFrame || e.kind == MavlinkFrame || e.kind == CrsfFrame || e.kind == DshotFrame || e.kind == DshotTelemetry || protocol == 16 ? "CRC" : protocol == 6 ? "LEN" : "CHK";
    if (e.flags & ParityError) return "PE";
    if (e.flags & Framing) return protocol == 1 || protocol == 4 || protocol == 6 || protocol == 12 || protocol == 13 || protocol == 14 || e.kind == ModbusFrame ? "FE" : "FRM";
    if (e.flags & SyncError) return protocol == 6 || protocol == 7 || protocol == 8 || protocol == 9 || protocol == 10 ? "TIM" : "SYN";
    if (e.flags & NoAck) return protocol == 5 ? "ACK" : "NAK";
    if (e.kind == UartBreak || e.kind == DmxBreak) return "BRK";
    if (e.flags & Truncated) return "EVT>";
    if (e.flags & DecodeEvent::Cut) return "CUT";
    if (e.flags & LengthUnknown) return "LEN?";
    if (e.flags & Ambiguous) return "?";
    if (e.flags & NotChecked) return "N/C";
    if (e.flags & FsLow) return "Fs?";
    if (e.flags & DecodeEvent::Continued) return "CONT";
    if (e.kind == ModbusFrame && (e.flags & Note)) return "EXC"; // An exception response: no error of the line.
    if (e.kind == SbusFrame && (e.flags & Note)) return "FS";    // Failsafe: not an error of the line.
    if (e.kind == MavlinkFrame && (e.flags & Note)) return "INC"; // An unsupported incompatibility flag.
    return "ok";
}
const char *TableText::code(const ResultSet &set, unsigned index) {
    const auto &e = set.event(index);
    const char *c = code(e);
    CanFdView v; // An FD frame whose CRC matched but whose stuff count did not: SBC, not CRC.
    if (std::strcmp(c, "CRC") || e.kind != CanFrame || !(e.field & canfd::Fdf) || !CanFdView::of(set, index, v)) return c;
    return v.crcBits && v.crcReceived == v.crcCalculated && (e.aux & (canfd::SbcParity | canfd::SbcMismatch)) ? "SBC" : c;
}
bool TableText::error(const DecodeEvent &e) {
    return (e.flags & (ErrorFlags | Truncated | DecodeEvent::Cut)) || e.kind == UartBreak || e.kind == DmxBreak;
}
void TableText::value(const ResultSet &set, unsigned index, unsigned k, char *out, unsigned capacity) {
    const auto &e = set.event(index);
    if (!payload(e) || k >= e.count) { if (capacity) out[0] = 0; return; }
    std::snprintf(out, capacity, "%0*X", int(digits(e)), element(set, e, k));
}
void TableText::label(const ResultSet &set, unsigned index, char *out, unsigned capacity, unsigned columns) {
    if (!capacity) return;
    const auto &e = set.event(index);
    if (error(e)) { std::snprintf(out, capacity, "%s", code(set, index)); return; }
    if (e.kind == UartData && payload(e)) { // Whole values only: the ones left out are said by '~'.
        Writer w(out, std::min(columns, capacity - 1));
        if (e.flags & DecodeEvent::Continued) w.add("+");
        const unsigned d = digits(e);
        for (unsigned k = 0; k < e.count; ++k) {
            const bool more = k + 1 < e.count;
            if (w.used + (k ? 1 : 0) + d + (more ? 1 : 0) > w.width) { w.add("~"); return; }
            w.add(k ? " %0*X" : "%0*X", int(d), element(set, e, k));
        }
        return;
    }
    if (e.kind == UsbPdMessage && UsbPdDecoder::headerKnown(e)) { // The message name (annotations are short).
        const char *name = UsbPdDecoder::messageName(UsbPdDecoder::header(e)), *more = UsbPdDecoder::continuation(e) ? "+" : "";
        if (name) std::snprintf(out, capacity, "%s%s", more, name);
        else std::snprintf(out, capacity, "%st%u", more, UsbPdDecoder::messageType(UsbPdDecoder::header(e)));
        return;
    }
    if (e.kind == UsbPdReset) {
        std::snprintf(out, capacity, "%s", UsbPdDecoder::resetKind(e) == UsbPdDecoder::HardReset ? "HardRst" : "CblRst");
        return;
    }
    char id[16], data[16];
    describe(set, index, id, sizeof id, data, 7);
    const bool hasId = std::strcmp(id, "--") != 0;
    CanFdView v;
    if (e.kind == CanFrame && (e.field & canfd::Fdf) && CanFdView::of(set, index, v)) {
        if (v.dlcKnown) std::snprintf(out, capacity, "%s %s %uB", id, fdMark(v), v.length);
        else std::snprintf(out, capacity, "%s %s ?B", id, fdMark(v));
    } else if (e.kind == LinFrame && hasId) std::snprintf(out, capacity, "ID%s", id);
    else if (e.kind == DmxPacket) std::snprintf(out, capacity, "SC%s %u", id, DmxDecoder::slots(set, index));
    else if (e.kind == ModbusFrame && payload(e)) std::snprintf(out, capacity, "%s F%02X", id, element(set, e, 0));
    else if (e.kind == MavlinkFrame) {
        const uint32_t msg = MavlinkDecoder::messageId(e);
        if (const char *name = MavlinkDecoder::messageName(msg)) std::snprintf(out, capacity, "%s", name);
        else std::snprintf(out, capacity, "msg%lu", static_cast<unsigned long>(msg));
    }
    else if (e.kind == SbusFrame) {
        if (SbusDecoder::failsafe(e)) std::snprintf(out, capacity, "FS");
        else if (SbusDecoder::frameLost(e)) std::snprintf(out, capacity, "LOST");
        else if (payload(e)) std::snprintf(out, capacity, "%u", element(set, e, 0)); // Channel 1.
        else std::snprintf(out, capacity, "SBUS");
    }
    else if (e.kind == CrsfFrame) {
        const unsigned t = CrsfDecoder::type(e);
        if (const char *name = CrsfDecoder::typeName(t)) std::snprintf(out, capacity, "%s", name);
        else std::snprintf(out, capacity, "t%02X", t);
    }
    else if (e.kind == IrNecFrame && e.count >= 3) std::snprintf(out, capacity, "%s:%02X", id, element(set, e, 2)); // Address:command.
    else if (e.kind == IrRc5Frame) std::snprintf(out, capacity, "%s:%02X", id, IrDecoder::command(e));
    else if (e.kind == IrRc6Frame && !IrDecoder::rc6Mode(e)) std::snprintf(out, capacity, "%s:%02X", id, IrDecoder::command(e));
    else if (e.kind == IrNecRepeat) std::snprintf(out, capacity, "RPT");
    else if (e.kind == MdioFrame && MdioDecoder::bits(e) == MdioDecoder::FrameBits)
        std::snprintf(out, capacity, "%s:%c%02X", id, MdioDecoder::direction(e) ? MdioDecoder::direction(e) : '?', MdioDecoder::reg(e));
    else if (hasId) std::snprintf(out, capacity, "%s", id);
    else { // The first element, or the whole data word ("fragment" fits as "fragme~": shown as "..").
        if (char *space = std::strchr(data, ' ')) *space = 0;
        std::snprintf(out, capacity, "%s", e.kind == UartFragment || e.kind == I2cFragment || e.kind == LinFragment ||
                                               e.kind == CanFragment || e.kind == DmxFragment || e.kind == OneWireFragment || e.kind == ModbusFragment || e.kind == Ws2812Fragment || e.kind == IrFragment || e.kind == MdioFragment || e.kind == MavlinkFragment || e.kind == SbusFragment || e.kind == CrsfFragment || e.kind == DshotFragment || e.kind == UsbPdFragment ? ".." : data);
    }
}
void TableText::row(const ResultSet &set, unsigned index, const Unit &unit, bool selected, Line &out) {
    std::memset(out, ' ', Columns);
    out[Columns] = 0;
    if (index >= set.count()) return;
    const auto &e = set.event(index);
    out[0] = selected ? '>' : ' ';
    const unsigned idW = idWidth(&set), dataW = Columns - 1 - Time - 1 - idW - 1 - 1 - Status;
    char time[32] = "?", id[16], data[48];
    if (set.samplesPerSecond.valid()) {
        const double value = seconds(set, int64_t(e.first) - int64_t(set.timeOrigin())) * scale(unit.exponent) * 100;
        if (std::fabs(value) <= TimeLimit) hundredths(long(std::lround(value)), time, sizeof time);
    }
    describe(set, index, id, sizeof id, data, dataW);
    char right[40];
    std::snprintf(right, sizeof right, "%9s", time); // Right-aligned: the decimal points line up.
    cell(out + 1, right, Time);
    cell(out + 2 + Time, id, idW);
    cell(out + 3 + Time + idW, data, dataW);
    cell(out + 4 + Time + idW + dataW, code(set, index), Status);
}
bool TableText::detail(const ResultSet &set, unsigned index, const Settings &s, unsigned line, Line &out) {
    out[0] = 0;
    if (index >= set.count()) return false;
    const auto &e = set.event(index);
    Writer w(out, Capacity - 1);
    const bool rate = set.samplesPerSecond.valid();
    char a[24] = "?", b[24] = "?";
    switch (line) {
    case 0: w.add("#%u of %u  %s", index + 1, set.count(), kindName(e.kind)); return true;
    case 1:
        if (rate) {
            quantity(seconds(set, int64_t(e.first) - int64_t(set.timeOrigin())), "s", a, sizeof a);
            quantity(seconds(set, int64_t(detailExtent(set, index).last) - int64_t(e.first)), "s", b, sizeof b);
        }
        w.add("t %s from %s  len %s", a, set.triggered ? "trigger" : "t0 start", b);
        return true;
    case 2:
        if (rate) quantity(set.samplesPerSecond.value(), "S/s", a, sizeof a);
        w.add("points %lu..%lu Fs %s", static_cast<unsigned long>(e.first), static_cast<unsigned long>(detailExtent(set, index).last), a);
        return true;
    case 3: // The edges' uncertainty (plan §6.2): one point, plus the lanes' read skew in four-lane layouts.
        if (rate) quantity(seconds(set, set.window), "s", a, sizeof a);
        w.add("edge time +-%lu pt (%s)", static_cast<unsigned long>(set.window), a);
        return true;
    case 4: {
        w.add("flags:");
        static constexpr struct { uint16_t flag; const char *name; } names[] = {
            {DecodeEvent::Cut, "CUT"}, {DecodeEvent::Open, "OPEN"}, {DecodeEvent::Continued, "CONT"}, {DecodeEvent::Glitch, "GLITCH"},
            {Ambiguous, "?"}, {FsLow, "FsLOW"}, {Truncated, "EVT>"}, {Framing, "FRAMING"}, {ParityError, "PARITY"},
            {CheckFailed, "CHECK"}, {NotChecked, "NOTCHECKED"}, {NoAck, "NOACK"}, {StuffError, "STUFF"},
            {SyncError, "SYNC"}, {LengthUnknown, "LEN?"}, {Note, "NOTE"}};
        bool any = false;
        const uint16_t flags = detailExtent(set, index).flags;
        for (const auto &n : names)
            if (flags & n.flag) { if (!w.add(" %s", n.name)) w.add("~"); any = true; }
        if (!any) w.add(" none");
        return true;
    }
    default: break;
    }
    const unsigned own = protocolLines(set, index), levels = levelLines(set);
    if (line < 5 + own) { protocolLine(set, index, s, line - 5, w); return true; }
    if (line < 5 + own + levels) { levelLine(set, line - 5 - own, w); return true; }
    if (line == 5 + own + levels) { qualityLine(set, w); return true; }
    const unsigned first = 6 + own + levels; // The first data line.
    // Then every element: HEX, eight a line with their ASCII (bytes), six a line (16-bit words).
    if (!payload(e)) {
        // DShot frames and replies carry no raw-byte payload; their values are in the lines above, so a
        // "no data" row would be misleading rather than informative.
        if (line != first || protocolOf(e.kind) == 15) return false;
        w.add("no data");
        return true;
    }
    const bool words = elementBytes(e.format) == 2;
    const unsigned per = words ? 6 : 8, from = (line - first) * per, count = detailCount(set, index);
    if (from >= count) return false;
    // DMX512: the slot number; a USB PD CONT row: the byte's place in the message.
    w.add("%03u", from + (e.kind == DmxPacket ? DmxDecoder::firstSlot(set, index) : UsbPdDecoder::continuation(e) ? 255u : 0u));
    for (unsigned i = from; i < from + per && i < count; ++i) w.add(words ? " %04X" : " %02X", detailElement(set, index, i));
    if (!words) {
        w.add("  ");
        for (unsigned i = from; i < from + per && i < count; ++i) {
            const unsigned c = detailElement(set, index, i);
            w.add("%c", c >= 32 && c < 127 ? char(c) : '.');
        }
    }
    return true;
}
void TableText::info(const Settings &s, const ResultSet *shown, const ResultSet *building, const Counters &c, Line &out) {
    // Words in their place in the line, each a priority: Must (the state, EXPORT, cov and every quality
    // word) always; Rate, Events, Skip, Age only while they fit InfoWidth. Short of room, step by step:
    // the quality counts capped (99+), then left out, then every Must word in its short form.
    enum : uint8_t { Must = 0, Rate = 1, Events = 2, Skip = 3, Age = 4 };
    struct Word { const char *name, *brief; uint32_t count; uint8_t priority; char text[24]; bool counted, percent; };
    Word words[14];
    unsigned n = 0;
    const auto word = [&](uint8_t priority, const char *name, const char *brief, uint32_t count = 0, bool counted = false, bool percent = false) {
        words[n++] = {name, brief, count, priority, {}, counted, percent};
    };
    const bool done = shown && shown->status == DecodeStatus::Done;
    const auto percentOf = [](const ResultSet &r) { return uint32_t(uint64_t(r.processed) * 100 / r.samples); };
    if (building && building->samples)
        word(Must, building->measuring ? "LEVELS " : "DEC ", building->measuring ? "L" : "D", percentOf(*building), true, true);
    else if (!shown) word(Must, "WAIT", "WAIT");
    else if (shown->status != DecodeStatus::Done) // Done: said by cov 100% (a result published whole).
        word(Must, statusWord(shown->status, false), statusWord(shown->status, true));
    if (c.exporting) word(Must, "EXPORT", "EXP");
    if (shown && shown->samples) word(Must, "cov", "cov", percentOf(*shown), true, true);
    const unsigned qualityFirst = n;
    if (s.protocol == Protocol::Spi) word(Must, "noCS", "nCS");
    if (done && shown->lost() + shown->dropped) word(Must, "EVT>", "E>", shown->lost() + shown->dropped, true);
    if (done && shown->overflows) word(Must, "OVR", "OV", shown->overflows, true);
    if (done && shown->clipped) word(Must, "CLIP", "CL");
    if (done && (shown->flagsSeen & FsLow)) word(Must, "FsLOW", "FsL");
    if (done && shown->glitches) word(Must, "GL", "GL", shown->glitches, true);
    const unsigned qualityEnd = n;
    if (c.recordsPerSecondX10) word(Rate, "r/s", "r/s", c.recordsPerSecondX10, true);
    if (done) word(Events, "ev", "ev", shown->count(), true);
    if (c.skipped) word(Skip, "skip", "skip", c.skipped, true);
    if (c.age) word(Age, "age", "age", c.ageMs / 1000, true); // Whole seconds: redrawn once a second.
    const auto render = [&](unsigned level) { // 0 as is, 1 quality counts capped, 2 without them, 3 brief.
        for (unsigned i = 0; i < n; ++i) {
            auto &w = words[i];
            const bool quality = i >= qualityFirst && i < qualityEnd;
            const char *name = level >= 3 && w.priority == Must ? w.brief : w.name;
            const unsigned long k = w.count;
            if (!w.counted || (quality && level >= 2)) std::snprintf(w.text, sizeof w.text, "%s", name);
            else if (w.percent) std::snprintf(w.text, sizeof w.text, "%s%lu%%", name, k);
            else if (quality && level == 1 && k > 99) std::snprintf(w.text, sizeof w.text, "%s99+", name);
            else if (w.name[0] == 'r') std::snprintf(w.text, sizeof w.text, "%lu.%lur/s", k / 10, k % 10);
            else if (w.name[0] == 'e' || w.name[0] == 'a') std::snprintf(w.text, sizeof w.text, w.name[0] == 'e' ? "%luev" : "age%lus", k);
            else std::snprintf(w.text, sizeof w.text, "%s%lu", name, k);
        }
    };
    const auto width = [&](uint8_t upTo) {
        unsigned total = 0, any = 0;
        for (unsigned i = 0; i < n; ++i) if (words[i].priority <= upTo) total += unsigned(std::strlen(words[i].text)) + (any++ ? 1 : 0);
        return total;
    };
    unsigned level = 0;
    for (render(level); level < 3 && width(Must) > InfoWidth;) render(++level);
    uint8_t keep = Must;
    while (keep < Age && width(uint8_t(keep + 1)) <= InfoWidth) ++keep;
    Writer w(out, InfoWidth);
    for (unsigned i = 0; i < n; ++i)
        if (words[i].priority <= keep && !w.add(w.used ? " %s" : "%s", words[i].text)) { // Never silently: the cut says so.
            if (w.used < InfoWidth) w.add("~"); else out[InfoWidth - 1] = '~';
            break;
        }
}
const char *TableText::statusWord(DecodeStatus status, bool brief) {
    switch (status) {
    case DecodeStatus::Done: return "";
    case DecodeStatus::NoScale: return "NO SCALE";
    case DecodeStatus::OutOfRange: return "THR OUT";
    case DecodeStatus::ChannelOff: return brief ? "SRC OFF" : "SOURCE OFF";
    case DecodeStatus::Timing: return "RATE OUT";
    case DecodeStatus::Coupling: return brief ? "AC CPL" : "AC: USE DC";
    default: return "WAIT";
    }
}
i18n::TextId TableText::empty(const ResultSet *shown, bool decoding) {
    using T = i18n::TextId;
    if (!shown) return decoding ? T::DecodeDecodingRecord : T::DecodeWaitingRecord;
    switch (shown->status) {
    case DecodeStatus::Done: return T::DecodeNoEvents;
    case DecodeStatus::NoScale: return T::DecodeNoScale;
    case DecodeStatus::OutOfRange: return T::DecodeThresholdOutside;
    case DecodeStatus::ChannelOff: return T::DecodeChannelOff;
    case DecodeStatus::Timing: return T::DecodeBitTime;
    case DecodeStatus::Unsupported: return T::DecodeUnsupported;
    case DecodeStatus::Coupling: return T::DecodeCoupling;
    default: return T::DecodeWaitingRecord;
    }
}
} // namespace openosc::decoding
