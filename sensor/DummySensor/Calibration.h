#ifndef CALIBRATION_H
#define CALIBRATION_H

#include "Arduino.h"

// DS18B20 chain calibration, generated from ~/ml/DS18B20-calibration/CALIBRATION.md.
// Do not hand-edit the table below -- regenerate it from that document, which is the
// authority for both the coefficients and the procedure.
//
// Each sensor reads the true temperature plus a deviation that itself depends on
// temperature:  raw = T + (c3*T^3 + c2*T^2 + c1*T + c0). Correcting inverts that by fixed
// point iteration, then applies the chain-wide scale and offset. Correction is entirely
// self-contained per sensor; no other sensor is ever involved.

#define CALIBRATION_ROM_BYTES 8
#define CALIBRATION_TEST_POINTS 3

// Three iterations: worst error over the document's 54 test vectors is 7.8e-5 C, against
// 2.5e-2 for one and 1.1e-3 for two. A fourth is very slightly worse, not better.
static const uint8_t CALIBRATION_ITERATIONS = 3;
static const double CALIBRATION_SCALE = 0.986111;
static const double CALIBRATION_OFFSET = 0.6092;

// Raw inputs of the document's test vectors. The 95 C column exercises the cubic term.
static const float CALIBRATION_TEST_RAW[CALIBRATION_TEST_POINTS] = {20.0f, 65.0f, 95.0f};
static const double CALIBRATION_TEST_TOLERANCE_C = 0.001;

// The range the cubic was fitted over. Outside it the deviation is frozen at whichever
// boundary was crossed and applied as a constant offset, because a cubic extrapolates
// badly: at a raw 130 the fitted curves ask for corrections spanning -0.8 to +4.0 C
// across the chain, which is the polynomial running away rather than sensor behaviour.
static const double CALIBRATION_MIN_C = 0.0;
static const double CALIBRATION_MAX_C = 100.0;
// Confidence bands from the document: valid to 70 C, degraded to 85 C, indicative above.
static const double CALIBRATION_DEGRADED_ABOVE_C = 70.0;
static const double CALIBRATION_INDICATIVE_ABOVE_C = 85.0;

enum CalibrationQuality {
  CALIBRATION_QUALITY_VALID,
  CALIBRATION_QUALITY_DEGRADED,
  CALIBRATION_QUALITY_INDICATIVE,
  // Outside the fitted range: the sensor's offset has been corrected, but only with the
  // boundary value held constant. Not a calibrated temperature.
  CALIBRATION_QUALITY_OFFSET_ONLY
};

struct SensorCalibration {
  uint8_t rom[CALIBRATION_ROM_BYTES];
  double c3;
  double c2;
  double c1;
  double c0;
  float expected[CALIBRATION_TEST_POINTS];
};

// The entry for this ROM, or NULL when the sensor is not in the table. A sensor with no
// entry has no calibration: report its raw value and mark it uncalibrated, never guess.
const SensorCalibration * calibrationForRom(const uint8_t * rom);

// Calibrated temperature for one sensor from its own raw reading alone.
double calibratedCelsius(const SensorCalibration & calibration, double rawCelsius);

// Runs the document's own test vectors for this sensor on this hardware. Returns true when
// all of them land inside CALIBRATION_TEST_TOLERANCE_C, and reports the worst error.
bool calibrationSelfTest(const SensorCalibration & calibration, double * worstError);

CalibrationQuality calibrationQuality(double celsius);
const char * calibrationQualityName(CalibrationQuality quality);

#endif
