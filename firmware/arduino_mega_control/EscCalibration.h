#ifndef ROBOPORTER_ESC_CALIBRATION_H
#define ROBOPORTER_ESC_CALIBRATION_H

#include <math.h>
#include <stdint.h>

#if defined(__AVR__)
#include <avr/pgmspace.h>
#define ROBOPORTER_ESC_TABLE_STORAGE PROGMEM
#else
#define ROBOPORTER_ESC_TABLE_STORAGE
#endif

// Roboporter bench calibration, one complete sweep per side.
// Each knot uses the last 40 samples at that pulse in each available
// sweep leg, with the outward and return leg weighted equally.
// Isotonic fitting prevents local speed reversals caused by scatter.
// No extrapolation outside the tested 1000..2000 us range.
namespace EscCalibration
{
constexpr float NEUTRAL_US = 1500.0f;
constexpr float STEP_US = 5.0f;
constexpr uint8_t POINT_COUNT = 101;

// Entries are absolute RPM multiplied by 100. Index zero is neutral.
// High tables run from 1500 to 2000 us; Low tables from 1500 to 1000 us.
// High/Low refer to physical ESC pulse width, not chassis direction.

static const uint16_t LeftHigh[POINT_COUNT] ROBOPORTER_ESC_TABLE_STORAGE =
{
      0,     0,     0,     0,     0,     0,     0,     0,   378,   612,
    795,  1027,  1245,  1441,  1695,  1919,  2158,  2388,  2605,  2867,
   3333,  3602,  3862,  4136,  4390,  4637,  4944,  5138,  5401,  5665,
   5914,  6138,  6375,  6588,  6831,  7057,  7281,  7498,  7699,  7907,
   8119,  8340,  8534,  8692,  8878,  9046,  9201,  9385,  9567,  9710,
   9881, 10029, 10157, 10255, 10410, 10530, 10658, 10765, 10908, 11023,
  11202, 11300, 11449, 11575, 11698, 11831, 11963, 12107, 12220, 12342,
  12443, 12543, 12646, 12716, 12784, 12796, 12830, 12840, 12879, 12923,
  13010, 13103, 13214, 13328, 13456, 13607, 13754, 13899, 14059, 14235,
  14410, 14586, 14744, 14916, 15106, 15287, 15453, 15619, 15744, 15768,
  15768
};

static const uint16_t LeftLow[POINT_COUNT] ROBOPORTER_ESC_TABLE_STORAGE =
{
      0,     0,     0,     0,     0,     0,     0,     0,     0,   237,
    548,   747,   940,  1132,  1334,  1554,  1724,  1932,  2144,  2384,
   2577,  2909,  3358,  3605,  3857,  4105,  4517,  5072,  5277,  5616,
   5868,  6125,  6365,  6700,  6869,  7193,  7356,  7654,  7896,  8095,
   8314,  8490,  8690,  8908,  9140,  9299,  9468,  9607,  9761,  9936,
  10226, 10329, 10463, 10597, 10739, 10841, 11015, 11155, 11253, 11373,
  11483, 11601, 11671, 11754, 11880, 11994, 12102, 12203, 12325, 12447,
  12563, 12660, 12754, 12824, 12922, 12990, 13061, 13078, 13101, 13123,
  13167, 13229, 13292, 13367, 13460, 13565, 13687, 13804, 13923, 14059,
  14209, 14364, 14530, 14692, 14873, 15056, 15224, 15397, 15559, 15665,
  15687
};

static const uint16_t RightHigh[POINT_COUNT] ROBOPORTER_ESC_TABLE_STORAGE =
{
      0,     0,     0,     0,     0,     0,     0,     0,   280,   583,
    733,  1075,  1318,  1501,  1805,  2016,  2305,  2550,  2814,  3071,
   3300,  3523,  3765,  4017,  4238,  4455,  4649,  4882,  5088,  5304,
   5460,  5714,  5930,  6178,  6414,  6597,  6781,  6992,  7155,  7349,
   7501,  7630,  7863,  8033,  8254,  8429,  8583,  8763,  8952,  9124,
   9283,  9453,  9581,  9724,  9899, 10105, 10247, 10412, 10588, 10742,
  10887, 11028, 11137, 11258, 11384, 11501, 11632, 11695, 11752, 11811,
  11811, 11873, 12022, 12121, 12181, 12307, 12423, 12620, 12801, 12957,
  13114, 13295, 13472, 13629, 13836, 14002, 14194, 14362, 14563, 14767,
  14937, 15105, 15277, 15489, 15649, 15838, 16008, 16170, 16260, 16260,
  16260
};

static const uint16_t RightLow[POINT_COUNT] ROBOPORTER_ESC_TABLE_STORAGE =
{
      0,     0,     0,     0,     0,     0,     0,     0,     0,   241,
    455,   733,  1096,  1340,  1584,  1739,  2084,  2328,  2564,  2854,
   3113,  3366,  3612,  3856,  4145,  4431,  4606,  4716,  4945,  5126,
   5458,  5762,  5968,  6257,  6554,  6756,  6987,  7125,  7433,  7646,
   7835,  8048,  8238,  8414,  8495,  8599,  8919,  9076,  9210,  9345,
   9507,  9635,  9791,  9927, 10052, 10180, 10324, 10438, 10575, 10676,
  10726, 10897, 11035, 11149, 11306, 11430, 11527, 11651, 11769, 11876,
  11960, 12023, 12087, 12134, 12196, 12238, 12321, 12407, 12480, 12558,
  12688, 12783, 12891, 12995, 13091, 13198, 13325, 13444, 13558, 13671,
  13814, 13951, 14112, 14297, 14477, 14628, 14791, 14944, 15073, 15177,
  15198
};

inline const uint16_t* selectTable(bool isLeftWheel, bool aboveNeutral)
{
  if (isLeftWheel) return aboveNeutral ? LeftHigh : LeftLow;
  return aboveNeutral ? RightHigh : RightLow;
}

inline uint16_t readKnot(const uint16_t *table, uint8_t index)
{
#if defined(__AVR__)
  return pgm_read_word(table + index);
#else
  return table[index];
#endif
}

inline float maxRpm(bool isLeftWheel, bool aboveNeutral)
{
  return readKnot(selectTable(isLeftWheel, aboveNeutral), POINT_COUNT - 1) * 0.01f;
}

// signedEscRpm > 0 selects pulses above neutral; < 0 selects pulses below.
// Apply chassis-to-ESC direction before calling this function.
// Returns a float so the caller can add its control correction before rounding.
inline float pulseUsFromRpm(bool isLeftWheel, float signedEscRpm)
{
  if (!isfinite(signedEscRpm) || signedEscRpm == 0.0f) return NEUTRAL_US;

  const bool aboveNeutral = signedEscRpm > 0.0f;
  const float direction = aboveNeutral ? 1.0f : -1.0f;
  const uint16_t *table = selectTable(isLeftWheel, aboveNeutral);
  const float requested = fabsf(signedEscRpm) * 100.0f;
  if (requested >= readKnot(table, POINT_COUNT - 1))
    return NEUTRAL_US + direction * (POINT_COUNT - 1) * STEP_US;

  // Find the first knot at or above the request (closest to neutral on a tie).
  uint8_t lo = 0;
  uint8_t hi = POINT_COUNT - 1;
  while (hi - lo > 1)
  {
    const uint8_t mid = lo + (hi - lo) / 2;
    if (readKnot(table, mid) < requested) lo = mid;
    else hi = mid;
  }

  const float rpmLo = readKnot(table, lo);
  const float rpmHi = readKnot(table, hi);
  const float fraction = (requested - rpmLo) / (rpmHi - rpmLo);
  return NEUTRAL_US + direction * (lo + fraction) * STEP_US;
}
}  // namespace EscCalibration

#undef ROBOPORTER_ESC_TABLE_STORAGE
#endif  // ROBOPORTER_ESC_CALIBRATION_H
