#include "GalvoScanner.hpp"

#include <algorithm>
#include <cctype>
#include <cstddef>
#include <cstdint>

namespace {
struct StrokeSegment {
  uint8_t x0;
  uint8_t y0;
  uint8_t x1;
  uint8_t y1;
};

struct StrokeGlyph {
  char ch;
  const StrokeSegment *segments;
  uint8_t segmentCount;
  uint8_t advanceUnits;
};

constexpr uint8_t GLYPH_GRID_X = 4u;
constexpr uint8_t GLYPH_GRID_Y = 6u;
constexpr uint8_t DEFAULT_ADVANCE_UNITS = 5u;

constexpr StrokeSegment A[] = {{0, 0, 0, 6}, {4, 0, 4, 6}, {0, 6, 4, 6},
                               {0, 3, 4, 3}};
constexpr StrokeSegment B[] = {{0, 0, 0, 6}, {0, 6, 3, 6}, {3, 6, 4, 5},
                               {4, 5, 4, 4}, {4, 4, 3, 3}, {3, 3, 0, 3},
                               {3, 3, 4, 2}, {4, 2, 4, 1}, {4, 1, 3, 0},
                               {3, 0, 0, 0}};
constexpr StrokeSegment C[] = {{4, 6, 0, 6}, {0, 6, 0, 0}, {0, 0, 4, 0}};
constexpr StrokeSegment D[] = {{0, 0, 0, 6}, {0, 6, 3, 6}, {3, 6, 4, 5},
                               {4, 5, 4, 1}, {4, 1, 3, 0}, {3, 0, 0, 0}};
constexpr StrokeSegment E[] = {{0, 0, 0, 6}, {0, 6, 4, 6}, {0, 3, 3, 3},
                               {0, 0, 4, 0}};
constexpr StrokeSegment F[] = {{0, 0, 0, 6}, {0, 6, 4, 6}, {0, 3, 3, 3}};
constexpr StrokeSegment G[] = {{4, 6, 0, 6}, {0, 6, 0, 0}, {0, 0, 4, 0},
                               {4, 0, 4, 3}, {4, 3, 2, 3}};
constexpr StrokeSegment H[] = {{0, 0, 0, 6}, {4, 0, 4, 6}, {0, 3, 4, 3}};
constexpr StrokeSegment I[] = {{0, 6, 4, 6}, {2, 6, 2, 0}, {0, 0, 4, 0}};
constexpr StrokeSegment J[] = {{0, 6, 4, 6}, {4, 6, 4, 1}, {4, 1, 3, 0},
                               {3, 0, 1, 0}, {1, 0, 0, 1}};
constexpr StrokeSegment K[] = {{0, 0, 0, 6}, {4, 6, 0, 3}, {0, 3, 4, 0}};
constexpr StrokeSegment L[] = {{0, 6, 0, 0}, {0, 0, 4, 0}};
constexpr StrokeSegment M[] = {{0, 0, 0, 6}, {0, 6, 2, 3}, {2, 3, 4, 6},
                               {4, 6, 4, 0}};
constexpr StrokeSegment N[] = {{0, 0, 0, 6}, {0, 6, 4, 0}, {4, 0, 4, 6}};
constexpr StrokeSegment O[] = {{0, 0, 0, 6}, {0, 6, 4, 6}, {4, 6, 4, 0},
                               {4, 0, 0, 0}};
constexpr StrokeSegment P[] = {{0, 0, 0, 6}, {0, 6, 4, 6}, {4, 6, 4, 3},
                               {4, 3, 0, 3}};
constexpr StrokeSegment Q[] = {{0, 0, 0, 6}, {0, 6, 4, 6}, {4, 6, 4, 0},
                               {4, 0, 0, 0}, {2, 2, 4, 0}};
constexpr StrokeSegment R[] = {{0, 0, 0, 6}, {0, 6, 4, 6}, {4, 6, 4, 3},
                               {4, 3, 0, 3}, {0, 3, 4, 0}};
constexpr StrokeSegment S[] = {{4, 6, 0, 6}, {0, 6, 0, 3}, {0, 3, 4, 3},
                               {4, 3, 4, 0}, {4, 0, 0, 0}};
constexpr StrokeSegment T[] = {{0, 6, 4, 6}, {2, 6, 2, 0}};
constexpr StrokeSegment U[] = {{0, 6, 0, 1}, {0, 1, 1, 0}, {1, 0, 3, 0},
                               {3, 0, 4, 1}, {4, 1, 4, 6}};
constexpr StrokeSegment V[] = {{0, 6, 2, 0}, {2, 0, 4, 6}};
constexpr StrokeSegment W[] = {{0, 6, 1, 0}, {1, 0, 2, 3}, {2, 3, 3, 0},
                               {3, 0, 4, 6}};
constexpr StrokeSegment X[] = {{0, 6, 4, 0}, {4, 6, 0, 0}};
constexpr StrokeSegment Y[] = {{0, 6, 2, 3}, {4, 6, 2, 3}, {2, 3, 2, 0}};
constexpr StrokeSegment Z[] = {{0, 6, 4, 6}, {4, 6, 0, 0}, {0, 0, 4, 0}};

constexpr StrokeSegment N0[] = {{0, 0, 0, 6}, {0, 6, 4, 6}, {4, 6, 4, 0},
                                {4, 0, 0, 0}, {0, 0, 4, 6}};
constexpr StrokeSegment N1[] = {{1, 5, 2, 6}, {2, 6, 2, 0}, {1, 0, 3, 0}};
constexpr StrokeSegment N2[] = {{0, 5, 1, 6}, {1, 6, 4, 6}, {4, 6, 4, 3},
                                {4, 3, 0, 0}, {0, 0, 4, 0}};
constexpr StrokeSegment N3[] = {{0, 6, 4, 6}, {4, 6, 4, 0}, {0, 3, 4, 3},
                                {0, 0, 4, 0}};
constexpr StrokeSegment N4[] = {{0, 6, 0, 3}, {0, 3, 4, 3}, {4, 6, 4, 0}};
constexpr StrokeSegment N5[] = {{4, 6, 0, 6}, {0, 6, 0, 3}, {0, 3, 4, 3},
                                {4, 3, 4, 0}, {4, 0, 0, 0}};
constexpr StrokeSegment N6[] = {{4, 6, 0, 3}, {0, 3, 0, 0}, {0, 0, 4, 0},
                                {4, 0, 4, 3}, {4, 3, 0, 3}};
constexpr StrokeSegment N7[] = {{0, 6, 4, 6}, {4, 6, 1, 0}};
constexpr StrokeSegment N8[] = {{0, 0, 0, 6}, {0, 6, 4, 6}, {4, 6, 4, 0},
                                {4, 0, 0, 0}, {0, 3, 4, 3}};
constexpr StrokeSegment N9[] = {{4, 3, 0, 3}, {0, 3, 0, 6}, {0, 6, 4, 6},
                                {4, 6, 4, 0}, {4, 0, 0, 0}};

constexpr StrokeSegment DASH[] = {{0, 3, 4, 3}};
constexpr StrokeSegment UNDERSCORE[] = {{0, 0, 4, 0}};
constexpr StrokeSegment DOT[] = {{2, 0, 2, 1}};
constexpr StrokeSegment SLASH[] = {{4, 6, 0, 0}};
constexpr StrokeSegment COLON[] = {{2, 4, 2, 5}, {2, 1, 2, 2}};

template <size_t N>
constexpr StrokeGlyph glyph(char _ch, const StrokeSegment (&_segments)[N],
                            uint8_t _advanceUnits = DEFAULT_ADVANCE_UNITS) {
  return StrokeGlyph{_ch, _segments, static_cast<uint8_t>(N), _advanceUnits};
}

constexpr StrokeGlyph SPACE{' ', nullptr, 0u, 3u};

constexpr StrokeGlyph GLYPHS[] = {
    glyph('A', A), glyph('B', B), glyph('C', C), glyph('D', D), glyph('E', E),
    glyph('F', F), glyph('G', G), glyph('H', H), glyph('I', I), glyph('J', J),
    glyph('K', K), glyph('L', L), glyph('M', M), glyph('N', N), glyph('O', O),
    glyph('P', P), glyph('Q', Q), glyph('R', R), glyph('S', S), glyph('T', T),
    glyph('U', U), glyph('V', V), glyph('W', W), glyph('X', X), glyph('Y', Y),
    glyph('Z', Z), glyph('0', N0), glyph('1', N1), glyph('2', N2),
    glyph('3', N3), glyph('4', N4), glyph('5', N5), glyph('6', N6),
    glyph('7', N7), glyph('8', N8), glyph('9', N9), glyph('-', DASH),
    glyph('_', UNDERSCORE), glyph('.', DOT), glyph('/', SLASH),
    glyph(':', COLON)};

const StrokeGlyph &findGlyph(char _ch) {
  const char upper = static_cast<char>(
      std::toupper(static_cast<unsigned char>(_ch)));
  if (upper == ' ') {
    return SPACE;
  }

  for (const auto &glyphInfo : GLYPHS) {
    if (glyphInfo.ch == upper) {
      return glyphInfo;
    }
  }

  return SPACE;
}

float clampVoltage(float _value, float _limit) {
  const float limit = std::max(_limit, 0.0f);
  return std::max(-limit, std::min(_value, limit));
}

size_t appendPoint(GalvoScanner::LaserPoint *_out, size_t _capacity,
                   size_t _count, float _voltageA, float _voltageB,
                   bool _laserOn) {
  if (_out != nullptr && _count < _capacity) {
    _out[_count] = GalvoScanner::LaserPoint{_voltageA, _voltageB, _laserOn};
  }

  return _count + 1u;
}

float mapGlyphX(const StrokeSegment &_segment, bool _endPoint,
                float _originVoltageA,
                const GalvoScanner::TextTrajectoryConfig &_config) {
  const uint8_t x = _endPoint ? _segment.x1 : _segment.x0;
  const float normalized = static_cast<float>(x) / static_cast<float>(GLYPH_GRID_X);
  return clampVoltage(_originVoltageA + normalized * _config.glyphWidthVoltage,
                      _config.voltageLimit);
}

float mapGlyphY(const StrokeSegment &_segment, bool _endPoint,
                float _originVoltageB,
                const GalvoScanner::TextTrajectoryConfig &_config) {
  const uint8_t y = _endPoint ? _segment.y1 : _segment.y0;
  const float normalized = static_cast<float>(y) / static_cast<float>(GLYPH_GRID_Y);
  return clampVoltage(_originVoltageB + normalized * _config.glyphHeightVoltage,
                      _config.voltageLimit);
}
}  // namespace

size_t GalvoScanner::buildTextTrajectory(const char *_text, LaserPoint *_out,
                                         size_t _capacity) {
  return buildTextTrajectory(_text, _out, _capacity, TextTrajectoryConfig{});
}

size_t GalvoScanner::buildTextTrajectory(
    const char *_text, LaserPoint *_out, size_t _capacity,
    const TextTrajectoryConfig &_config) {
  if (_text == nullptr) {
    return 0u;
  }

  size_t count = 0u;
  float cursorA = _config.originVoltageA;
  float cursorB = _config.originVoltageB;
  const uint8_t pointsPerStroke = std::max<uint8_t>(_config.pointsPerStroke, 2u);

  for (const char *cursor = _text; *cursor != '\0'; ++cursor) {
    if (*cursor == '\n') {
      cursorA = _config.originVoltageA;
      cursorB -= _config.lineSpacingVoltage;
      continue;
    }

    const StrokeGlyph &glyphInfo = findGlyph(*cursor);
    for (uint8_t i = 0u; i < glyphInfo.segmentCount; ++i) {
      const StrokeSegment &segment = glyphInfo.segments[i];
      const float startA = mapGlyphX(segment, false, cursorA, _config);
      const float startB = mapGlyphY(segment, false, cursorB, _config);
      const float endA = mapGlyphX(segment, true, cursorA, _config);
      const float endB = mapGlyphY(segment, true, cursorB, _config);

      count = appendPoint(_out, _capacity, count, startA, startB, false);

      for (uint8_t point = 0u; point < pointsPerStroke; ++point) {
        const float t =
            static_cast<float>(point) / static_cast<float>(pointsPerStroke - 1u);
        const float voltageA = startA + (endA - startA) * t;
        const float voltageB = startB + (endB - startB) * t;
        count = appendPoint(_out, _capacity, count, voltageA, voltageB, true);
      }

      count = appendPoint(_out, _capacity, count, endA, endB, false);
    }

    const float advanceRatio =
        static_cast<float>(glyphInfo.advanceUnits) /
        static_cast<float>(DEFAULT_ADVANCE_UNITS);
    cursorA += (_config.glyphWidthVoltage * advanceRatio) +
               _config.glyphSpacingVoltage;
  }

  return count;
}
