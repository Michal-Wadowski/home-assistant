#include "Calibration.h"

// Generated from ~/ml/DS18B20-calibration/CALIBRATION.md -- 18 sensors, coefficients
// highest power first, then that sensor's expected values for raw 20/65/95 C.
//
// c3 is kept at full precision on purpose: at 100 C it contributes up to 2.9 C, so
// rounding it costs real accuracy at the hot end.
static const SensorCalibration CALIBRATIONS[] = {
  // 280C5345D4C32AE2
  {{0x28, 0x0C, 0x53, 0x45, 0xD4, 0xC3, 0x2A, 0xE2},
   -0.0000008663, +0.00012258, -0.0032660, +0.031738,
   {19.6553f, 65.1971f, 95.6338f}},
  // 282D5245D4243894
  {{0x28, 0x2D, 0x52, 0x45, 0xD4, 0x24, 0x38, 0x94},
   +0.0000000997, +0.00001240, -0.0007027, -0.643811,
   {20.3253f, 65.9147f, 96.2384f}},
  // 282D9345D4911E78
  {{0x28, 0x2D, 0x93, 0x45, 0xD4, 0x91, 0x1E, 0x78},
   -0.0000008612, +0.00010981, -0.0008848, +0.018658,
   {19.6255f, 65.1070f, 95.5297f}},
  // 283E9945D46C43F1
  {{0x28, 0x3E, 0x99, 0x45, 0xD4, 0x6C, 0x43, 0xF1},
   -0.0000028646, +0.00018379, -0.0046900, +0.742846,
   {18.9539f, 64.8564f, 96.2526f}},
  // 28427F45D4465DF6
  {{0x28, 0x42, 0x7F, 0x45, 0xD4, 0x46, 0x5D, 0xF6},
   +0.0000011453, -0.00023255, +0.0128691, -0.111584,
   {19.6014f, 65.2398f, 95.7262f}},
  // 284F6345D4AC51D0
  {{0x28, 0x4F, 0x63, 0x45, 0xD4, 0xAC, 0x51, 0xD0},
   -0.0000002969, +0.00005400, +0.0014473, -0.158284,
   {19.7752f, 65.2145f, 95.5060f}},
  // 28989945D4C77FCF
  {{0x28, 0x98, 0x99, 0x45, 0xD4, 0xC7, 0x7F, 0xCF},
   +0.0000003248, -0.00009074, +0.0017160, +0.004926,
   {19.6583f, 65.4790f, 96.1006f}},
  // 289F2D45D49D7809
  {{0x28, 0x9F, 0x2D, 0x45, 0xD4, 0x9D, 0x78, 0x09},
   -0.0000018583, +0.00026497, -0.0084276, +0.089585,
   {19.6516f, 65.1450f, 95.6312f}},
  // 28A90845D4930C39
  {{0x28, 0xA9, 0x08, 0x45, 0xD4, 0x93, 0x0C, 0x39},
   +0.0000008708, -0.00009718, +0.0004651, -0.141455,
   {19.8307f, 65.5847f, 95.9499f}},
  // 28AB0945D41A539D
  {{0x28, 0xAB, 0x09, 0x45, 0xD4, 0x1A, 0x53, 0x9D},
   +0.0000011075, +0.00000068, -0.0142197, +0.468447,
   {19.4655f, 65.4487f, 95.6472f}},
  // 28ACD945D4CD2CC9
  {{0x28, 0xAC, 0xD9, 0x45, 0xD4, 0xCD, 0x2C, 0xC9},
   -0.0000014335, +0.00008450, +0.0008538, -0.075032,
   {19.6999f, 65.3551f, 96.1976f}},
  // 28B0D845D4805E74
  {{0x28, 0xB0, 0xD8, 0x45, 0xD4, 0x80, 0x5E, 0x74},
   +0.0000001553, +0.00002503, -0.0023896, +0.195899,
   {19.5021f, 65.1066f, 95.3899f}},
  // 28B80F45D4941689
  {{0x28, 0xB8, 0x0F, 0x45, 0xD4, 0x94, 0x16, 0x89},
   -0.0000009614, +0.00008509, -0.0038973, -0.291404,
   {20.0123f, 65.7556f, 96.4587f}},
  // 28C96345D4471745
  {{0x28, 0xC9, 0x63, 0x45, 0xD4, 0x47, 0x17, 0x45},
   -0.0000008814, +0.00011935, -0.0034288, -0.109749,
   {19.8034f, 65.3691f, 95.8364f}},
  // 28D5C245D4D43AD5
  {{0x28, 0xD5, 0xC2, 0x45, 0xD4, 0xD4, 0x3A, 0xD5},
   +0.0000010417, -0.00003417, -0.0035550, -0.089091,
   {19.8324f, 65.4777f, 95.5629f}},
  // 28F62045D44E3506
  {{0x28, 0xF6, 0x20, 0x45, 0xD4, 0x4E, 0x35, 0x06},
   +0.0000010675, +0.00019256, -0.0261238, +0.266188,
   {19.8400f, 65.6233f, 95.2932f}},
  // 28F73545D4851B34
  {{0x28, 0xF7, 0x35, 0x45, 0xD4, 0x85, 0x1B, 0x34},
   +0.0000002862, +0.00006840, -0.0138961, +0.683834,
   {19.2174f, 65.1473f, 95.4922f}},
  // 28FCE245D4B107EB
  {{0x28, 0xFC, 0xE2, 0x45, 0xD4, 0xB1, 0x07, 0xEB},
   -0.0000008572, -0.00011888, +0.0134666, +0.303210,
   {19.1425f, 64.8449f, 95.9564f}},
};

static const size_t CALIBRATION_COUNT = sizeof(CALIBRATIONS) / sizeof(CALIBRATIONS[0]);

const SensorCalibration * calibrationForRom(const uint8_t * rom) {
  for (size_t index = 0; index < CALIBRATION_COUNT; index++) {
    if (memcmp(CALIBRATIONS[index].rom, rom, CALIBRATION_ROM_BYTES) == 0) {
      return &CALIBRATIONS[index];
    }
  }
  return NULL;
}

// Horner, so the cubic is evaluated without ever forming T^3 explicitly.
static double deviationAt(const SensorCalibration & calibration, double temperature) {
  return ((calibration.c3 * temperature + calibration.c2) * temperature
          + calibration.c1) * temperature + calibration.c0;
}

double calibratedCelsius(const SensorCalibration & calibration, double rawCelsius) {
  double temperature = rawCelsius;
  for (uint8_t iteration = 0; iteration < CALIBRATION_ITERATIONS; iteration++) {
    temperature = rawCelsius - deviationAt(calibration, temperature);
  }

  // Outside the fitted range, hold the deviation at the boundary and apply it as a plain
  // offset -- no iteration, since a constant needs none. Continuous with the cubic: at the
  // switch point the two agree exactly, so there is no step.
  if (temperature < CALIBRATION_MIN_C) {
    temperature = rawCelsius - deviationAt(calibration, CALIBRATION_MIN_C);
  } else if (temperature > CALIBRATION_MAX_C) {
    temperature = rawCelsius - deviationAt(calibration, CALIBRATION_MAX_C);
  }

  return (temperature - CALIBRATION_OFFSET) / CALIBRATION_SCALE;
}

bool calibrationSelfTest(const SensorCalibration & calibration, double * worstError) {
  double worst = 0.0;
  for (uint8_t point = 0; point < CALIBRATION_TEST_POINTS; point++) {
    double got = calibratedCelsius(calibration, CALIBRATION_TEST_RAW[point]);
    double error = fabs(got - (double) calibration.expected[point]);
    if (error > worst) {
      worst = error;
    }
  }
  if (worstError != NULL) {
    *worstError = worst;
  }
  return worst <= CALIBRATION_TEST_TOLERANCE_C;
}

CalibrationQuality calibrationQuality(double celsius) {
  if (celsius < CALIBRATION_MIN_C || celsius > CALIBRATION_MAX_C) {
    return CALIBRATION_QUALITY_OFFSET_ONLY;
  }
  if (celsius > CALIBRATION_INDICATIVE_ABOVE_C) {
    return CALIBRATION_QUALITY_INDICATIVE;
  }
  if (celsius > CALIBRATION_DEGRADED_ABOVE_C) {
    return CALIBRATION_QUALITY_DEGRADED;
  }
  return CALIBRATION_QUALITY_VALID;
}

const char * calibrationQualityName(CalibrationQuality quality) {
  switch (quality) {
    case CALIBRATION_QUALITY_VALID: return "valid";
    case CALIBRATION_QUALITY_DEGRADED: return "degraded";
    case CALIBRATION_QUALITY_INDICATIVE: return "indicative";
    default: return "offset-only";
  }
}
