#include "openosc/scpi/engine.hpp"
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <limits>

// DECode: settings (docs/SCPI_DESKTOP.md, GitHub #217): the decoder's switch, protocol and the
// parameters of Analyze > Decoder, each node a field of the typed decoding::Settings. A command edits a
// copy of the settings in force; only a whole valid copy goes to the backend, which applies it as the
// menu applies a committed field. A refused value changes nothing.
namespace openosc::scpi {
namespace {
using decoding::CanSource;
using decoding::Protocol;
using decoding::Protocols;
using decoding::Rs485Source;
using decoding::Settings;
// The field's unit: Choice an index into tokens; Integer; Millivolts (V over SCPI); Halves (stop half
// bits, 1/1.5/2 over SCPI); Permille (% over SCPI, 0.1 % steps); Nanoseconds (s over SCPI).
enum class Kind : uint8_t { Choice, Integer, Millivolts, Halves, Permille, Nanoseconds };
struct Node {
    const char *header;
    Kind kind;
    const char *const *tokens; // Choice: the tokens of the values in order, null-terminated.
    int64_t low, high;         // In the field's unit.
    int64_t (*get)(const Settings &);
    void (*set)(Settings &, int64_t);
};
constexpr const char *Channels[] = {"CHANnel1", "CHANnel2", nullptr};
constexpr const char *Parities[] = {"NONE", "EVEN", "ODD", "MARK", "SPACe", nullptr};
constexpr const char *Orders[] = {"LSBFirst", "MSBFirst", nullptr};
constexpr const char *Polarities[] = {"NORMal", "INVerted", nullptr};
constexpr const char *DshotModes[] = {"NORMal", "BIDirectional", nullptr};
constexpr const char *Rs485Sources[] = {"DIFFerential", "CHANnel1", "CHANnel2", nullptr};
constexpr const char *CanSources[] = {"CHANnel1", "CHANnel2", "DIFFerential", nullptr}; // CanSource's order.
constexpr const char *Checksums[] = {"CLASsic", "ENHanced", nullptr};
constexpr const char *WordStarts[] = {"PAUSe", "MANual", nullptr};
constexpr const char *HysteresisModes[] = {"AUTO", "MANual", nullptr};
constexpr int64_t Mv = Protocols::ThresholdLimitMv;
constexpr Node Nodes[] = {
    {"DECode:THReshold:CHANnel1", Kind::Millivolts, nullptr, -Mv, Mv,
     [](const Settings &s) -> int64_t { return s.thresholdMv[0]; }, [](Settings &s, int64_t v) { s.thresholdMv[0] = int32_t(v); }},
    {"DECode:THReshold:CHANnel2", Kind::Millivolts, nullptr, -Mv, Mv,
     [](const Settings &s) -> int64_t { return s.thresholdMv[1]; }, [](Settings &s, int64_t v) { s.thresholdMv[1] = int32_t(v); }},
    {"DECode:HYSTeresis:MODE", Kind::Choice, HysteresisModes, 0, 1,
     [](const Settings &s) -> int64_t { return int64_t(s.hysteresis); }, [](Settings &s, int64_t v) { s.hysteresis = decoding::Hysteresis(v); }},
    {"DECode:HYSTeresis", Kind::Millivolts, nullptr, 0, Protocols::HysteresisLimitMv,
     [](const Settings &s) -> int64_t { return s.hysteresisMv; }, [](Settings &s, int64_t v) { s.hysteresisMv = uint32_t(v); }},
    // UART framing: UART (TTL), RS-232 and RS-485 share it, as in the menu.
    {"DECode:UART:BAUD", Kind::Integer, nullptr, Protocols::MinimumBaud, Protocols::MaximumBaud,
     [](const Settings &s) -> int64_t { return s.uart.baud; }, [](Settings &s, int64_t v) { s.uart.baud = uint32_t(v); }},
    {"DECode:UART:BITS", Kind::Integer, nullptr, 5, 9,
     [](const Settings &s) -> int64_t { return s.uart.dataBits; }, [](Settings &s, int64_t v) { s.uart.dataBits = uint8_t(v); }},
    {"DECode:UART:PARity", Kind::Choice, Parities, 0, 4,
     [](const Settings &s) -> int64_t { return s.uart.parity; }, [](Settings &s, int64_t v) { s.uart.parity = uint8_t(v); }},
    {"DECode:UART:STOP", Kind::Halves, nullptr, 2, 4,
     [](const Settings &s) -> int64_t { return s.uart.stopHalfBits; }, [](Settings &s, int64_t v) { s.uart.stopHalfBits = uint8_t(v); }},
    {"DECode:UART:BITOrder", Kind::Choice, Orders, 0, 1,
     [](const Settings &s) -> int64_t { return s.uart.msbFirst; }, [](Settings &s, int64_t v) { s.uart.msbFirst = uint8_t(v); }},
    {"DECode:UART:POLarity", Kind::Choice, Polarities, 0, 1,
     [](const Settings &s) -> int64_t { return s.uart.inverted; }, [](Settings &s, int64_t v) { s.uart.inverted = uint8_t(v); }},
    {"DECode:SBUS:POLarity", Kind::Choice, Polarities, 0, 1,
     [](const Settings &s) -> int64_t { return !s.sbusNormal; }, [](Settings &s, int64_t v) { s.sbusNormal = !v; }},
    {"DECode:DSHOT:MODE", Kind::Choice, DshotModes, 0, 1,
     [](const Settings &s) -> int64_t { return s.dshotBidirectional; }, [](Settings &s, int64_t v) { s.dshotBidirectional = uint8_t(v); }},
    // The shared single-ended input channel (Settings::channel).
    {"DECode:UART:SOURce", Kind::Choice, Channels, 0, 1,
     [](const Settings &s) -> int64_t { return s.channel; }, [](Settings &s, int64_t v) { s.channel = uint8_t(v); }},
    {"DECode:RS232:THReshold", Kind::Millivolts, nullptr, -Protocols::Rs232ThresholdLimitMv, Protocols::Rs232ThresholdLimitMv,
     [](const Settings &s) -> int64_t { return s.uart.rs232ThresholdMv; }, [](Settings &s, int64_t v) { s.uart.rs232ThresholdMv = int16_t(v); }},
    // RS-485 and DMX512: DIFFerential (CH1 - CH2) or a receiver's RO on CHANnel1/2 (Settings::channel).
    {"DECode:RS485:SOURce", Kind::Choice, Rs485Sources, 0, 2,
     [](const Settings &s) -> int64_t { return s.rs485.source == Rs485Source::Difference ? 0 : 1 + s.channel; },
     [](Settings &s, int64_t v) {
         s.rs485.source = v ? Rs485Source::Receiver : Rs485Source::Difference;
         if (v) s.channel = uint8_t(v - 1);
     }},
    {"DECode:RS485:POLarity", Kind::Choice, Polarities, 0, 1,
     [](const Settings &s) -> int64_t { return s.rs485.inverted; }, [](Settings &s, int64_t v) { s.rs485.inverted = uint8_t(v); }},
    {"DECode:RS485:THReshold", Kind::Millivolts, nullptr, -Mv, Mv,
     [](const Settings &s) -> int64_t { return s.rs485.thresholdMv; }, [](Settings &s, int64_t v) { s.rs485.thresholdMv = int32_t(v); }},
    {"DECode:I2C:SDA", Kind::Choice, Channels, 0, 1,
     [](const Settings &s) -> int64_t { return s.i2c.sdaChannel; }, [](Settings &s, int64_t v) { s.i2c.sdaChannel = uint8_t(v); }},
    {"DECode:SPI:SCLK", Kind::Choice, Channels, 0, 1,
     [](const Settings &s) -> int64_t { return s.spi.clockChannel; }, [](Settings &s, int64_t v) { s.spi.clockChannel = uint8_t(v); }},
    {"DECode:SPI:MODE", Kind::Integer, nullptr, 0, 3,
     [](const Settings &s) -> int64_t { return s.spi.mode; }, [](Settings &s, int64_t v) { s.spi.mode = uint8_t(v); }},
    {"DECode:SPI:BITS", Kind::Integer, nullptr, 4, 16,
     [](const Settings &s) -> int64_t { return s.spi.bits; }, [](Settings &s, int64_t v) { s.spi.bits = uint8_t(v); }},
    {"DECode:SPI:BITOrder", Kind::Choice, Orders, 0, 1,
     [](const Settings &s) -> int64_t { return s.spi.msbFirst; }, [](Settings &s, int64_t v) { s.spi.msbFirst = uint8_t(v); }},
    {"DECode:SPI:WORDstart", Kind::Choice, WordStarts, 0, 1,
     [](const Settings &s) -> int64_t { return s.spi.manual; }, [](Settings &s, int64_t v) { s.spi.manual = uint8_t(v); }},
    {"DECode:SPI:PAUSe", Kind::Nanoseconds, nullptr, 1, Protocols::GapLimitNs,
     [](const Settings &s) -> int64_t { return s.spi.gapNs; }, [](Settings &s, int64_t v) { s.spi.gapNs = uint32_t(v); }},
    {"DECode:SPI:POINt", Kind::Integer, nullptr, 0, INT32_MAX,
     [](const Settings &s) -> int64_t { return s.spi.manualStart; }, [](Settings &s, int64_t v) { s.spi.manualStart = uint32_t(v); }},
    {"DECode:LIN:BAUD", Kind::Integer, nullptr, Protocols::MinimumBaud, Protocols::MaximumBaud,
     [](const Settings &s) -> int64_t { return s.lin.baud; }, [](Settings &s, int64_t v) { s.lin.baud = uint32_t(v); }},
    {"DECode:LIN:CHECksum", Kind::Choice, Checksums, 0, 1,
     [](const Settings &s) -> int64_t { return s.lin.enhanced; }, [](Settings &s, int64_t v) { s.lin.enhanced = uint8_t(v); }},
    {"DECode:LIN:SOURce", Kind::Choice, Channels, 0, 1,
     [](const Settings &s) -> int64_t { return s.channel; }, [](Settings &s, int64_t v) { s.channel = uint8_t(v); }},
    // CAN and CAN FD; the data phase's rate is never below the nominal one (-221, as Settings::valid).
    {"DECode:CAN:SOURce", Kind::Choice, CanSources, 0, 2,
     [](const Settings &s) -> int64_t { return int64_t(s.can.source); }, [](Settings &s, int64_t v) { s.can.source = CanSource(v); }},
    {"DECode:CAN:BITRate", Kind::Integer, nullptr, Protocols::MinimumBitrate, Protocols::MaximumBitrate,
     [](const Settings &s) -> int64_t { return s.can.bitrate; }, [](Settings &s, int64_t v) { s.can.bitrate = uint32_t(v); }},
    {"DECode:CAN:SAMPlepoint", Kind::Permille, nullptr, 100, 900,
     [](const Settings &s) -> int64_t { return s.can.samplePointPermille; }, [](Settings &s, int64_t v) { s.can.samplePointPermille = uint16_t(v); }},
    {"DECode:CAN:FD:BITRate", Kind::Integer, nullptr, Protocols::MinimumBitrate, Protocols::MaximumDataBitrate,
     [](const Settings &s) -> int64_t { return s.can.dataBitrate; }, [](Settings &s, int64_t v) { s.can.dataBitrate = uint32_t(v); }},
    {"DECode:CAN:FD:SAMPlepoint", Kind::Permille, nullptr, 100, 900,
     [](const Settings &s) -> int64_t { return s.can.dataSamplePointPermille; }, [](Settings &s, int64_t v) { s.can.dataSamplePointPermille = uint16_t(v); }},
    {"DECode:CAN:THReshold", Kind::Millivolts, nullptr, -Mv, Mv,
     [](const Settings &s) -> int64_t { return s.can.differenceMv; }, [](Settings &s, int64_t v) { s.can.differenceMv = int32_t(v); }},
};
// A header or character data (case-insensitive, long or short form); a pattern's trailing digits are a
// numeric suffix (CHAN1, CHANNEL1).
bool token(const char *argument, const char *pattern) {
    const size_t size = std::strlen(pattern);
    size_t digits = size;
    while (digits && pattern[digits - 1] >= '0' && pattern[digits - 1] <= '9') --digits;
    if (digits == size || !digits) return Header::word(argument, pattern);
    char stem[sizeof Command::header];
    if (digits + 2 > sizeof stem) return false;
    std::memcpy(stem, pattern, digits); stem[digits] = '#'; stem[digits + 1] = 0;
    unsigned suffix = 0;
    return Header::matches(argument, stem, &suffix) && suffix == unsigned(std::atoi(pattern + digits));
}
void shortForm(const char *pattern, char *out, size_t capacity) { // The reply: the pattern's capitals and digits.
    size_t n = 0;
    for (; *pattern && n + 1 < capacity; ++pattern) if (!(*pattern >= 'a' && *pattern <= 'z')) out[n++] = *pattern;
    out[n] = 0;
}
int choice(const char *argument, const char *const *tokens) {
    for (int i = 0; tokens[i]; ++i) if (token(argument, tokens[i])) return i;
    return -1;
}
// A number in the field's unit: the SCPI value scaled to it, exactly a whole one, within [low, high].
// 0 or the error (-222: out of range or between two steps).
int16_t whole(double value, double scale, int64_t low, int64_t high, int64_t &out) {
    const double x = value * scale, rounded = std::round(x);
    if (!(rounded >= double(low) && rounded <= double(high))) return -222;
    const double tolerance = 8 * std::numeric_limits<double>::epsilon() * std::fmax(1.0, std::fabs(x));
    if (std::fabs(x - rounded) > tolerance) return -222;
    out = int64_t(rounded);
    return 0;
}
double scaleOf(Kind kind) {
    switch (kind) {
    case Kind::Millivolts: return 1e3;
    case Kind::Halves: return 2;
    case Kind::Permille: return 10;
    case Kind::Nanoseconds: return 1e9;
    default: return 1;
    }
}
Header::Unit unitOf(Kind kind) {
    switch (kind) {
    case Kind::Millivolts: return Header::Unit::Voltage;
    case Kind::Permille: return Header::Unit::Percent;
    case Kind::Nanoseconds: return Header::Unit::Time;
    default: return Header::Unit::Scalar;
    }
}
} // namespace
const char *decodeProtocolName(Protocol p) {
    static constexpr const char *names[] = {"OFF", "UART", "I2C", "SPI", "LIN", "CAN", "RS232", "RS485", "DMX512", "ONEWIRE", "MODBUS", "WS2812", "IR", "MDIO", "MAVLINK", "SBUS", "CRSF", "DSHOT", "USBPD"};
    static_assert(sizeof names / sizeof *names == unsigned(Protocol::Count), "a SCPI name per protocol");
    return unsigned(p) < unsigned(Protocol::Count) ? names[unsigned(p)] : "OFF";
}
void Engine::decodeApply(const Settings &settings) {
    if (!settings.valid()) { error(-221); return; } // In range alone, not together (the CAN FD rate below the nominal).
    if (const int16_t e = backend_.configureDecode(settings)) error(e);
}
// DECode:STATe and DECode:PROTocol set, as Analyze > Decoder > Protocol: a protocol switches the
// decoder on with it; OFF (or STAT OFF) leaves it and keeps the protocol and every parameter; STAT ON
// switches on the protocol kept, refused (-221) while none was ever chosen.
void Engine::decodeSwitch(const Command &c, bool state) {
    Settings s;
    if (!backend_.decodeSettings(s)) { error(-113); return; }
    if (!*c.argument) { error(-109); return; }
    if (state) {
        bool on;
        if (!boolean(c, on)) return;
        if (on && s.protocol == Protocol::Off) { error(-221); return; }
        s.enabled = on;
    } else {
        Protocol p = Protocol::Count;
        if (token(c.argument, "CANFD")) p = Protocol::Can; // One decoder for Classical CAN and CAN FD.
        for (unsigned i = 0; p == Protocol::Count && i < unsigned(Protocol::Count); ++i)
            if (token(c.argument, decodeProtocolName(Protocol(i)))) p = Protocol(i);
        if (p == Protocol::Count) { error(-224); return; }
        if (p == Protocol::Off) s.enabled = 0;
        else { s.protocol = p; s.enabled = 1; }
    }
    decodeApply(s);
}
bool Engine::decodeSettingsCommand(const Command &c) {
    const bool length = Header::matches(c.header, "DECode:LIN:LENGth");
    const Node *node = nullptr;
    for (const auto &n : Nodes) if (token(c.header, n.header)) { node = &n; break; }
    if (!node && !length) return false;
    Settings s;
    if (!backend_.decodeSettings(s)) { error(-113, c.query); return true; }
    if (length) { // <id>,<bytes>; the query takes <id>. 0 bytes: unknown (raw to the next break).
        char text[sizeof c.argument];
        std::memcpy(text, c.argument, sizeof text);
        char *comma = std::strchr(text, ',');
        if (comma) *comma = 0;
        double value;
        int64_t id = 0, bytes = 0;
        if (!*text || (!c.query && !comma)) { error(-109, c.query); return true; }
        if (c.query && comma) { error(-108, true); return true; }
        if (!Header::number(text, value)) { error(-104, c.query); return true; }
        if (const int16_t e = whole(value, 1, 0, decoding::LinSettings::Ids - 1, id)) { error(e, c.query); return true; }
        if (c.query) { reply("%u", s.lin.length(unsigned(id))); return true; }
        if (!Header::number(comma + 1, value)) { error(-104); return true; }
        if (const int16_t e = whole(value, 1, 0, decoding::LinSettings::MaximumLength, bytes)) { error(e); return true; }
        s.lin.length(unsigned(id), unsigned(bytes));
        decodeApply(s);
        return true;
    }
    if (c.query) {
        const int64_t v = node->get(s);
        const unsigned long a = (unsigned long)(v < 0 ? -v : v);
        const char *sign = v < 0 ? "-" : "";
        char text[16];
        switch (node->kind) {
        case Kind::Choice: shortForm(node->tokens[v], text, sizeof text); reply("%s", text); break;
        case Kind::Integer: reply("%s%lu", sign, a); break;
        case Kind::Millivolts: reply("%s%lu.%03lu", sign, a / 1000, a % 1000); break;
        case Kind::Halves: reply("%lu%s", a / 2, a % 2 ? ".5" : ""); break;
        case Kind::Permille: reply("%lu.%lu", a / 10, a % 10); break;
        case Kind::Nanoseconds: reply("%lu.%09lu", a / 1000000000UL, a % 1000000000UL); break;
        }
        return true;
    }
    int64_t v = 0;
    if (node->kind == Kind::Choice) {
        if (!*c.argument) { error(-109); return true; }
        v = choice(c.argument, node->tokens);
        if (v < 0) { error(-224); return true; }
    } else {
        double value;
        if (!argument(c, value, unitOf(node->kind))) return true;
        if (const int16_t e = whole(value, scaleOf(node->kind), node->low, node->high, v)) { error(e); return true; }
    }
    node->set(s, v);
    decodeApply(s);
    return true;
}
} // namespace openosc::scpi
