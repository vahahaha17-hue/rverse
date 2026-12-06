#pragma once

/// @file RiserFx.h
/// @brief Offline, stateless effects used by the riser pipeline: tempo-synced delay,
///        LFO shapes (Tension LFO with volume / pan / filter targets), reverb pre/post filters.
///
/// Everything here works on whole stereo buffers (offline layer only — it allocates).
/// Settings structs have defaults that mean "no change", so the original sound is
/// reproduced when nothing is touched.

#include "Constants.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace rvrse {

// --- Filter type shared by the FX LFO and the noise generator -------------
enum EFxFilterType
{
  kFxFilterLowPass  = 0,
  kFxFilterBandPass = 1,
  kFxFilterHighPass = 2
};

constexpr int kNumFxFilterTypes = 3;
constexpr const char* kFxFilterTypeLabels[kNumFxFilterTypes] = { "LP", "BP", "HP" };

// --- LFO shapes -----------------------------------------------------------
enum ELfoShape
{
  kLfoSine = 0,
  kLfoTriangle,
  kLfoSawUp,
  kLfoSawDown,
  kLfoSquare,
  kLfoRandom
};

constexpr int kNumLfoShapes = 6;
constexpr int kLfoShapeDefault = kLfoSine;
constexpr const char* kLfoShapeLabels[kNumLfoShapes] = {
  "SINE", "TRI", "SAW UP", "SAW DN", "SQUARE", "RANDOM"
};

// --- Note values (tempo sync) ---------------------------------------------
constexpr int kNumNoteValues = 15;
constexpr int kDelayNoteDefault = 6; ///< 1/8
/// Length in beats (quarter notes): 1/2, 1/4, 1/8, 1/16, 1/32, each straight / triplet / dotted.
constexpr double kNoteValueBeats[kNumNoteValues] = {
  2.0,        2.0 * 2.0 / 3.0,        2.0 * 1.5,
  1.0,        1.0 * 2.0 / 3.0,        1.0 * 1.5,
  0.5,        0.5 * 2.0 / 3.0,        0.5 * 1.5,
  0.25,       0.25 * 2.0 / 3.0,       0.25 * 1.5,
  0.125,      0.125 * 2.0 / 3.0,      0.125 * 1.5
};
constexpr const char* kNoteValueLabels[kNumNoteValues] = {
  "1/2", "1/2T", "1/2D", "1/4", "1/4T", "1/4D", "1/8", "1/8T", "1/8D",
  "1/16", "1/16T", "1/16D", "1/32", "1/32T", "1/32D"
};

// --- Delay ------------------------------------------------------------------
enum EDelayType
{
  kDelayMono = 0,
  kDelayStereo,
  kDelayPingPong
};

constexpr int kNumDelayTypes = 3;
constexpr int kDelayTypeDefault = kDelayPingPong;
constexpr const char* kDelayTypeLabels[kNumDelayTypes] = { "MONO", "STEREO", "PING-PONG" };

constexpr double kDelayMinMs = 5.0;
constexpr double kDelayMaxMs = 2000.0;
constexpr double kDelayDefaultMs = 300.0;
constexpr float kDelayFeedbackMax = 0.92f;
constexpr double kDelayMaxTailSeconds = 6.0;
constexpr double kFxCutMinHz = 20.0;
constexpr double kFxCutMaxHz = 20000.0;

struct DelaySettings
{
  EDelayType mType = kDelayPingPong;
  bool mSync = true;          ///< true: note value, false: milliseconds
  int mNoteIdx = kDelayNoteDefault;
  double mTimeMs = kDelayDefaultMs;
  float mFeedback = 0.35f;    ///< 0–0.92
  float mLowCutHz = 20.0f;    ///< High-pass inside the feedback loop
  float mHighCutHz = 20000.0f; ///< Low-pass inside the feedback loop
  float mMix = 0.0f;          ///< 0 = delay off
};

inline bool DelayActive(const DelaySettings& s) { return s.mMix > 0.001f; }

inline bool SameDelay(const DelaySettings& a, const DelaySettings& b)
{
  return a.mType == b.mType && a.mSync == b.mSync && a.mNoteIdx == b.mNoteIdx &&
         std::abs(a.mTimeMs - b.mTimeMs) < 1e-6 &&
         std::abs(a.mFeedback - b.mFeedback) < 1e-6f &&
         std::abs(a.mLowCutHz - b.mLowCutHz) < 1e-3f &&
         std::abs(a.mHighCutHz - b.mHighCutHz) < 1e-3f &&
         std::abs(a.mMix - b.mMix) < 1e-6f;
}

/// Delay time in frames for the current tempo / sync mode.
inline double DelayTimeFrames(const DelaySettings& s, double bpm, double sampleRate)
{
  double seconds = std::clamp(s.mTimeMs, kDelayMinMs, kDelayMaxMs) * 0.001;
  if (s.mSync && bpm > 0.0)
  {
    const int idx = std::clamp(s.mNoteIdx, 0, kNumNoteValues - 1);
    seconds = kNoteValueBeats[idx] * 60.0 / bpm;
  }
  return seconds * sampleRate;
}

/// Two one-pole filters in series: high-pass (low cut) then low-pass (high cut).
struct CutFilter
{
  float mHpState = 0.0f;
  float mLpState = 0.0f;
  float mHpAlpha = 0.0f;
  float mLpAlpha = 1.0f;
  bool mUseHp = false;
  bool mUseLp = false;

  void Setup(double lowCutHz, double highCutHz, double sampleRate)
  {
    mUseHp = lowCutHz > kFxCutMinHz + 5.0;
    mUseLp = highCutHz < kFxCutMaxHz - 500.0;
    mHpAlpha = static_cast<float>(1.0 - std::exp(-kTwoPi * std::clamp(lowCutHz, 10.0, 0.45 * sampleRate) / sampleRate));
    mLpAlpha = static_cast<float>(1.0 - std::exp(-kTwoPi * std::clamp(highCutHz, 100.0, 0.45 * sampleRate) / sampleRate));
  }

  bool Active() const { return mUseHp || mUseLp; }

  float Process(float x)
  {
    if (mUseHp)
    {
      mHpState += mHpAlpha * (x - mHpState);
      x -= mHpState;
    }
    if (mUseLp)
    {
      mLpState += mLpAlpha * (x - mLpState);
      x = mLpState;
    }
    return x;
  }
};

/// Apply low-cut / high-cut (6 dB per octave, applied twice for 12 dB) to a stereo buffer.
inline void ApplyCutFilters(std::vector<float>& left, std::vector<float>& right,
                            double lowCutHz, double highCutHz, double sampleRate)
{
  if (sampleRate <= 0.0 || left.empty() || left.size() != right.size())
    return;

  CutFilter a[2], b[2];
  for (int ch = 0; ch < 2; ++ch)
  {
    a[ch].Setup(lowCutHz, highCutHz, sampleRate);
    b[ch].Setup(lowCutHz, highCutHz, sampleRate);
  }
  if (!a[0].Active())
    return;

  for (size_t i = 0; i < left.size(); ++i)
  {
    left[i] = b[0].Process(a[0].Process(left[i]));
    right[i] = b[1].Process(a[1].Process(right[i]));
  }
}

/// Tempo-synced stereo delay. The buffers grow so the echoes can ring out.
inline void ApplyDelay(std::vector<float>& left, std::vector<float>& right,
                       const DelaySettings& s, double bpm, double sampleRate)
{
  if (!DelayActive(s) || sampleRate <= 0.0 || left.empty() || left.size() != right.size())
    return;

  const double maxFrames = kDelayMaxTailSeconds * sampleRate;
  const double timeFrames = std::clamp(DelayTimeFrames(s, bpm, sampleRate), 16.0, maxFrames);
  const int delayL = static_cast<int>(std::lround(timeFrames));
  const int delayR = s.mType == kDelayStereo
    ? std::clamp(static_cast<int>(std::lround(timeFrames * 1.5)), delayL, static_cast<int>(maxFrames))
    : delayL;

  const float feedback = std::clamp(s.mFeedback, 0.0f, kDelayFeedbackMax);
  const double repeats = feedback > 0.02f ? std::min(40.0, std::log(0.001) / std::log(static_cast<double>(feedback))) : 1.0;
  const size_t extra = static_cast<size_t>(std::min(
    maxFrames, static_cast<double>(std::max(delayL, delayR)) * (repeats + 1.0)));

  const size_t n = left.size();
  const size_t total = n + extra;
  left.resize(total, 0.0f);
  right.resize(total, 0.0f);

  std::vector<float> bufL(static_cast<size_t>(delayL), 0.0f);
  std::vector<float> bufR(static_cast<size_t>(delayR), 0.0f);
  size_t idxL = 0;
  size_t idxR = 0;

  CutFilter filtL, filtR;
  filtL.Setup(s.mLowCutHz, s.mHighCutHz, sampleRate);
  filtR.Setup(s.mLowCutHz, s.mHighCutHz, sampleRate);

  const float mix = std::clamp(s.mMix, 0.0f, 1.0f);
  const bool pingPong = s.mType == kDelayPingPong;

  for (size_t i = 0; i < total; ++i)
  {
    const float xL = left[i];
    const float xR = right[i];
    const float yL = bufL[idxL];
    const float yR = bufR[idxR];
    const float fL = filtL.Process(yL);
    const float fR = filtR.Process(yR);

    if (pingPong)
    {
      bufL[idxL] = 0.5f * (xL + xR) + feedback * fR;
      bufR[idxR] = feedback * fL;
    }
    else
    {
      bufL[idxL] = xL + feedback * fL;
      bufR[idxR] = xR + feedback * fR;
    }

    left[i] = xL + mix * yL;
    right[i] = xR + mix * yR;

    if (++idxL >= bufL.size()) idxL = 0;
    if (++idxR >= bufR.size()) idxR = 0;
  }
}

// --- Reverb extras (applied around the engine in the reverb stage) --------
struct ReverbFxSettings
{
  float mDecay = 1.0f;       ///< 0–1: length of the reverb tail (1 = full tail)
  float mPreDelayMs = 0.0f;  ///< Silence before the reverb input
  float mLowCutHz = 20.0f;   ///< High-pass on the reverb output
  float mHighCutHz = 20000.0f; ///< Low-pass on the reverb output
  float mMix = 1.0f;         ///< 0–1: dry / wet balance of the reverb output
};

constexpr float kReverbPreDelayMaxMs = 250.0f;
constexpr double kReverbMinTailSeconds = 0.4;

inline bool SameReverbFx(const ReverbFxSettings& a, const ReverbFxSettings& b)
{
  return std::abs(a.mDecay - b.mDecay) < 1e-6f &&
         std::abs(a.mPreDelayMs - b.mPreDelayMs) < 1e-4f &&
         std::abs(a.mLowCutHz - b.mLowCutHz) < 1e-3f &&
         std::abs(a.mHighCutHz - b.mHighCutHz) < 1e-3f &&
         std::abs(a.mMix - b.mMix) < 1e-6f;
}

/// Tail length in seconds for a Decay setting (exactly kReverbTailSeconds at full decay).
inline double ReverbFxTailSeconds(float decay)
{
  if (decay >= 0.999f)
    return kReverbTailSeconds;
  const double d = std::clamp(static_cast<double>(decay), 0.0, 1.0);
  return kReverbMinTailSeconds + (kReverbTailSeconds - kReverbMinTailSeconds) * d;
}

// --- Tension LFO shapes ------------------------------------------------------
inline double LfoHash01(int64_t k)
{
  uint32_t x = static_cast<uint32_t>(k) * 2654435761u;
  x ^= x >> 15;
  x *= 2246822519u;
  x ^= x >> 13;
  x *= 3266489917u;
  x ^= x >> 16;
  return static_cast<double>(x & 0xFFFFFFu) / 16777215.0;
}

inline double SmoothStep01(double edge0, double edge1, double x)
{
  const double t = std::clamp((x - edge0) / (edge1 - edge0), 0.0, 1.0);
  return t * t * (3.0 - 2.0 * t);
}

/// "Dip" of the LFO in [0,1]: 0 on the grid (fully open), 1 at the deepest point.
/// For the sine this equals the original Tension LFO.
inline double LfoDip(ELfoShape shape, double framesFromAnchor, double periodFrames)
{
  if (periodFrames <= 0.0)
    return 0.0;

  const double cycles = framesFromAnchor / periodFrames;
  const double p = cycles - std::floor(cycles);

  switch (shape)
  {
    case kLfoTriangle: return p < 0.5 ? 2.0 * p : 2.0 - 2.0 * p;
    case kLfoSawUp:    return p;
    case kLfoSawDown:  return 1.0 - p;
    case kLfoSquare:   return SmoothStep01(0.5, 0.53, p) * (1.0 - SmoothStep01(0.97, 1.0, p));
    case kLfoRandom:
    {
      const int64_t k = static_cast<int64_t>(std::floor(cycles));
      const double a = LfoHash01(k);
      const double b = LfoHash01(k + 1);
      return a + (b - a) * (0.5 - 0.5 * std::cos(kPi * p));
    }
    case kLfoSine:
    default:
      return 0.5 - 0.5 * std::cos(kTwoPi * cycles);
  }
}

/// Extended Tension LFO: volume / filter (LP, BP, HP) / pan, with a choice of LFO shapes.
/// With the sine shape and the low-pass filter it matches ApplyTensionLfo exactly.
inline void ApplyFxLfo(std::vector<float>& left, std::vector<float>& right,
                       int anchorFrames, double bpm, double sampleRate,
                       int target, int rateIdx, float depth,
                       ELfoShape shape, EFxFilterType filterType)
{
  if (target == 0 || bpm <= 0.0 || sampleRate <= 0.0 || left.empty() ||
      left.size() != right.size())
  {
    return;
  }

  const double clampedDepth = std::clamp(static_cast<double>(depth), 0.0, 1.0);
  if (clampedDepth <= 0.0)
    return;

  const int rate = std::clamp(rateIdx, 0, kNumTensionRates - 1);
  const double periodFrames = kTensionRateBeats[rate] * sampleRate * 60.0 / bpm;
  if (periodFrames < 2.0)
    return;

  const size_t n = left.size();
  const double anchor = static_cast<double>(anchorFrames);

  if (target == kTensionVolume)
  {
    for (size_t i = 0; i < n; ++i)
    {
      const float g = static_cast<float>(1.0 - clampedDepth * LfoDip(shape, static_cast<double>(i) - anchor, periodFrames));
      left[i] *= g;
      right[i] *= g;
    }
    return;
  }

  if (target == kTensionPan)
  {
    for (size_t i = 0; i < n; ++i)
    {
      const double dip = LfoDip(shape, static_cast<double>(i) - anchor, periodFrames);
      const double pos = clampedDepth * (1.0 - 2.0 * dip); // -depth … +depth
      const double angle = (pos + 1.0) * kPi * 0.25;
      left[i] *= static_cast<float>(std::cos(angle) * 1.41421356237);
      right[i] *= static_cast<float>(std::sin(angle) * 1.41421356237);
    }
    return;
  }

  // Filter target
  const double minHz = kTensionFilterMinHz;
  const double maxHz = std::min(kTensionFilterMaxHz, sampleRate * 0.45);
  const double ratio = maxHz / minHz;
  constexpr double kHpMinHz = 20.0;
  constexpr double kHpMaxHz = 5000.0;
  constexpr double kBpLowHz = 180.0;
  float stateL = 0.0f, stateR = 0.0f;       // main one-pole
  float bandL = 0.0f, bandR = 0.0f;         // fixed low cut for the band-pass
  float alpha = 1.0f;
  const float bandAlpha = static_cast<float>(1.0 - std::exp(-kTwoPi * kBpLowHz / sampleRate));

  for (size_t i = 0; i < n; ++i)
  {
    if (i % static_cast<size_t>(kTensionFilterUpdateFrames) == 0)
    {
      const double open = 1.0 - clampedDepth * LfoDip(shape, static_cast<double>(i) - anchor, periodFrames);
      double cutoffHz;
      if (filterType == kFxFilterHighPass)
        cutoffHz = kHpMinHz * std::pow(kHpMaxHz / kHpMinHz, 1.0 - open);
      else
        cutoffHz = minHz * std::pow(ratio, open);
      alpha = static_cast<float>(1.0 - std::exp(-kTwoPi * cutoffHz / sampleRate));
    }

    stateL += alpha * (left[i] - stateL);
    stateR += alpha * (right[i] - stateR);

    if (filterType == kFxFilterHighPass)
    {
      left[i] = left[i] - stateL;
      right[i] = right[i] - stateR;
    }
    else if (filterType == kFxFilterBandPass)
    {
      bandL += bandAlpha * (stateL - bandL);
      bandR += bandAlpha * (stateR - bandR);
      left[i] = stateL - bandL;
      right[i] = stateR - bandR;
    }
    else
    {
      left[i] = stateL;
      right[i] = stateR;
    }
  }
}

} // namespace rvrse
