#pragma once

/// @file NoiseGenerator.h
/// @brief Offline noise riser ("whoosh" with a resonant filter sweep) and noise hit synthesis.
///
/// Pure functions: explicit settings in, stereo buffers out. Offline layer only (allocates).
/// The noise riser is anchored on the beat: the sweep ends exactly at `anchorFrame` and
/// keeps sounding (fading out) through the release region after it.

#include "Constants.h"
#include "RiserFx.h"
#include "SampleData.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <vector>

namespace rvrse {

// --- Noise types -------------------------------------------------------------
enum ENoiseType
{
  kNoiseWhite = 0,
  kNoisePink,
  kNoiseBrown,
  kNoiseBlue,
  kNoiseDust,
  kNoiseCrackle,
  kNoiseWind,
  kNoiseCustom   ///< "MY NOISE": the user's loaded noise file (looped)
};

constexpr int kNumNoiseTypes = 8;
constexpr const char* kNoiseTypeLabels[kNumNoiseTypes] = {
  "WHITE", "PINK", "BROWN", "BLUE", "DUST", "CRACKLE", "WIND", "MY NOISE"
};

// --- Sweep curve -------------------------------------------------------------
enum ENoiseCurve
{
  kCurveLinear = 0,
  kCurveSlowStart,
  kCurveFastStart,
  kCurveSCurve,
  kCurveLate
};

constexpr int kNumNoiseCurves = 5;
constexpr int kNoiseCurveDefault = kCurveSCurve;
constexpr const char* kNoiseCurveLabels[kNumNoiseCurves] = {
  "LINEAR", "SLOW", "FAST", "S-CURVE", "LATE"
};

constexpr int kNumNoiseSlopes = 2;
constexpr int kNoiseSlopeDefault = 1;
constexpr const char* kNoiseSlopeLabels[kNumNoiseSlopes] = { "12 dB", "24 dB" };

constexpr int kNumNoiseLengths = 8;
constexpr int kNoiseLengthDefault = 3; ///< 4 bars
constexpr double kNoiseLengthBars[kNumNoiseLengths] = { 1.0, 2.0, 3.0, 4.0, 6.0, 8.0, 12.0, 16.0 };
constexpr const char* kNoiseLengthLabels[kNumNoiseLengths] = {
  "1", "2", "3", "4", "6", "8", "12", "16"
};

constexpr double kNoiseMinHz = 20.0;
constexpr double kNoiseMaxHz = 20000.0;
constexpr double kNoiseStartHzDefault = 200.0;
constexpr double kNoiseEndHzDefault = 12000.0;
constexpr double kNoiseVolumeMinDb = -48.0;
constexpr double kNoiseVolumeMaxDb = 12.0;
constexpr double kNoiseReleaseFallbackMs = 5.0; ///< Anti-click fade when there is no release region

// --- Noise hit -----------------------------------------------------------------
enum EHitSource
{
  kHitSample = 0,
  kHitNoise,
  kHitBoth
};

constexpr int kNumHitSources = 3;
constexpr const char* kHitSourceLabels[kNumHitSources] = { "SAMPLE", "NOISE", "BOTH" };

enum ENoiseHitShape
{
  kNHitBoom = 0,
  kNHitSnap,
  kNHitCrash,
  kNHitSwell,
  kNHitGated
};

constexpr int kNumNoiseHitShapes = 5;
constexpr const char* kNoiseHitShapeLabels[kNumNoiseHitShapes] = {
  "BOOM", "SNAP", "CRASH", "SWELL", "GATED"
};

constexpr int kNumNoiseHitDecays = 5;
constexpr int kNoiseHitDecayDefault = 2;
/// Decay length in beats for the labels 1/16, 1/8, 1/4, 1/2, 1 (note values).
constexpr double kNoiseHitDecayBeats[kNumNoiseHitDecays] = { 0.25, 0.5, 1.0, 2.0, 4.0 };
constexpr const char* kNoiseHitDecayLabels[kNumNoiseHitDecays] = { "1/16", "1/8", "1/4", "1/2", "1" };

constexpr double kNoiseHitSubPitchMinHz = 30.0;
constexpr double kNoiseHitSubPitchMaxHz = 120.0;
constexpr double kNoiseHitSubPitchDefaultHz = 50.0;
constexpr double kNoiseHitMaxAttackMs = 40.0;

// --- Settings ------------------------------------------------------------------
struct NoiseSettings
{
  bool mEnabled = false;
  ENoiseType mType = kNoiseWhite;
  EFxFilterType mFilter = kFxFilterLowPass;
  float mStartHz = static_cast<float>(kNoiseStartHzDefault);
  float mEndHz = static_cast<float>(kNoiseEndHzDefault);
  float mResonance = 0.4f;                 ///< 0–1
  int mSlopeIdx = kNoiseSlopeDefault;      ///< 0 = 12 dB, 1 = 24 dB
  float mDrive = 0.15f;                    ///< 0–1
  ENoiseCurve mCurve = static_cast<ENoiseCurve>(kNoiseCurveDefault);
  int mLengthIdx = kNoiseLengthDefault;
  float mGain = 1.0f;                      ///< Linear
  float mGrow = 0.6f;                      ///< 0–1: how much the level rises along the sweep
  float mWobble = 0.0f;                    ///< 0–1: tempo-synced cutoff wobble
  float mMotion = 0.3f;                    ///< 0–1: slow auto-pan
  bool mFxReverb = false;
  bool mFxDelay = false;
  std::shared_ptr<const SampleData> mUserNoise; ///< "MY NOISE" source (may be empty)
};

inline bool SameNoise(const NoiseSettings& a, const NoiseSettings& b)
{
  return a.mEnabled == b.mEnabled && a.mType == b.mType && a.mFilter == b.mFilter &&
         std::abs(a.mStartHz - b.mStartHz) < 1e-3f && std::abs(a.mEndHz - b.mEndHz) < 1e-3f &&
         std::abs(a.mResonance - b.mResonance) < 1e-6f && a.mSlopeIdx == b.mSlopeIdx &&
         std::abs(a.mDrive - b.mDrive) < 1e-6f && a.mCurve == b.mCurve &&
         a.mLengthIdx == b.mLengthIdx && std::abs(a.mGain - b.mGain) < 1e-6f &&
         std::abs(a.mGrow - b.mGrow) < 1e-6f && std::abs(a.mWobble - b.mWobble) < 1e-6f &&
         std::abs(a.mMotion - b.mMotion) < 1e-6f && a.mFxReverb == b.mFxReverb &&
         a.mFxDelay == b.mFxDelay && a.mUserNoise == b.mUserNoise;
}

struct NoiseHitSettings
{
  EHitSource mSource = kHitSample;
  ENoiseHitShape mShape = kNHitBoom;
  float mAttack = 0.1f;                        ///< 0–1 (of kNoiseHitMaxAttackMs)
  float mSub = 0.5f;                           ///< 0–1 sub level
  float mSubPitchHz = static_cast<float>(kNoiseHitSubPitchDefaultHz);
  int mDecayIdx = kNoiseHitDecayDefault;
  ENoiseType mNoiseType = kNoiseWhite;
  std::shared_ptr<const SampleData> mUserNoise;
};

inline bool SameNoiseHit(const NoiseHitSettings& a, const NoiseHitSettings& b)
{
  return a.mSource == b.mSource && a.mShape == b.mShape &&
         std::abs(a.mAttack - b.mAttack) < 1e-6f && std::abs(a.mSub - b.mSub) < 1e-6f &&
         std::abs(a.mSubPitchHz - b.mSubPitchHz) < 1e-3f && a.mDecayIdx == b.mDecayIdx &&
         a.mNoiseType == b.mNoiseType && a.mUserNoise == b.mUserNoise;
}

// --- Noise source ----------------------------------------------------------------
namespace noise_detail {

inline uint32_t NextRandom(uint32_t& state)
{
  state ^= state << 13;
  state ^= state >> 17;
  state ^= state << 5;
  return state;
}

/// Uniform random in [-1, 1].
inline float RandomBipolar(uint32_t& state)
{
  return static_cast<float>(NextRandom(state) & 0xFFFFFFu) / 8388607.5f - 1.0f;
}

/// Uniform random in [0, 1).
inline float RandomUnit(uint32_t& state)
{
  return static_cast<float>(NextRandom(state) & 0xFFFFFFu) / 16777216.0f;
}

} // namespace noise_detail

/// One channel of raw noise of the requested type. `seed` makes channels decorrelated but
/// repeatable. "MY NOISE" loops the user file (channel 1 starts a third of the way in).
inline std::vector<float> GenerateNoiseChannel(ENoiseType type, size_t frames, uint32_t seed,
                                               double sampleRate,
                                               const SampleData* userNoise, int channel)
{
  using namespace noise_detail;
  std::vector<float> out(frames, 0.0f);
  uint32_t rng = seed * 2654435761u + 12345u;
  if (rng == 0) rng = 1u;

  if (type == kNoiseCustom)
  {
    const bool valid = userNoise && userNoise->IsLoaded();
    if (!valid)
      type = kNoiseWhite;
    else
    {
      const std::vector<float>& src = (channel == 1 && !userNoise->mRight.empty())
        ? userNoise->mRight : userNoise->mLeft;
      float peak = 1e-9f;
      for (const float v : src)
        peak = std::max(peak, std::abs(v));
      const size_t len = src.size();
      size_t pos = channel == 1 ? len / 3 : 0;
      const float scale = 0.9f / peak;
      for (size_t i = 0; i < frames; ++i)
      {
        out[i] = src[pos] * scale;
        if (++pos >= len) pos = 0;
      }
      return out;
    }
  }

  float b0 = 0, b1 = 0, b2 = 0, b3 = 0, b4 = 0, b5 = 0, b6 = 0; // pink
  float brown = 0.0f;
  float prev = 0.0f;
  float crackleEnv = 0.0f;
  float windAmp = 0.5f, windTarget = 0.5f;
  const double sr = sampleRate > 0.0 ? sampleRate : 44100.0;
  const float dustProb = static_cast<float>(800.0 / sr);
  const float crackleProb = static_cast<float>(90.0 / sr);
  const float crackleDecay = static_cast<float>(std::exp(-1.0 / (0.002 * sr)));
  const float windSmooth = static_cast<float>(1.0 - std::exp(-1.0 / (0.7 * sr)));
  size_t windCounter = 0;

  for (size_t i = 0; i < frames; ++i)
  {
    const float w = RandomBipolar(rng);
    float v = 0.0f;
    switch (type)
    {
      case kNoisePink:
        b0 = 0.99886f * b0 + w * 0.0555179f;
        b1 = 0.99332f * b1 + w * 0.0750759f;
        b2 = 0.96900f * b2 + w * 0.1538520f;
        b3 = 0.86650f * b3 + w * 0.3104856f;
        b4 = 0.55000f * b4 + w * 0.5329522f;
        b5 = -0.7616f * b5 - w * 0.0168980f;
        v = (b0 + b1 + b2 + b3 + b4 + b5 + b6 + w * 0.5362f) * 0.11f;
        b6 = w * 0.115926f;
        break;
      case kNoiseBrown:
        brown = (brown + 0.02f * w) / 1.02f;
        v = brown * 3.5f;
        break;
      case kNoiseBlue:
        v = (w - prev) * 0.5f;
        prev = w;
        break;
      case kNoiseDust:
        v = RandomUnit(rng) < dustProb ? w : 0.0f;
        break;
      case kNoiseCrackle:
        if (RandomUnit(rng) < crackleProb)
          crackleEnv = 0.3f + 0.7f * RandomUnit(rng);
        v = w * crackleEnv;
        crackleEnv *= crackleDecay;
        break;
      case kNoiseWind:
        if (windCounter++ % static_cast<size_t>(sr * 1.5) == 0)
          windTarget = 0.25f + 0.75f * RandomUnit(rng);
        windAmp += windSmooth * (windTarget - windAmp);
        brown = (brown + 0.02f * w) / 1.02f;
        v = brown * 3.5f * windAmp * 1.6f;
        break;
      case kNoiseWhite:
      case kNoiseCustom:
      default:
        v = w;
        break;
    }
    out[i] = v;
  }
  return out;
}

// --- State variable filter (TPT) -----------------------------------------------------
struct SvfStage
{
  float s1 = 0.0f;
  float s2 = 0.0f;
  float a1 = 0.0f, a2 = 0.0f, a3 = 0.0f, k = 1.0f;

  void SetCoeffs(double cutoffHz, double q, double sampleRate)
  {
    const double fc = std::clamp(cutoffHz, 15.0, sampleRate * 0.45);
    const double g = std::tan(kPi * fc / sampleRate);
    const double kk = 1.0 / std::max(0.3, q);
    k = static_cast<float>(kk);
    a1 = static_cast<float>(1.0 / (1.0 + g * (g + kk)));
    a2 = static_cast<float>(g * a1);
    a3 = static_cast<float>(g * a2);
  }

  /// Returns low-pass / band-pass (unity peak) / high-pass output chosen by `type`.
  float Process(float x, EFxFilterType type)
  {
    const float v3 = x - s2;
    const float v1 = a1 * s1 + a2 * v3;
    const float v2 = s2 + a2 * s1 + a3 * v3;
    s1 = 2.0f * v1 - s1;
    s2 = 2.0f * v2 - s2;
    switch (type)
    {
      case kFxFilterBandPass: return k * v1;
      case kFxFilterHighPass: return x - k * v1 - v2;
      case kFxFilterLowPass:
      default:                return v2;
    }
  }
};

/// Sweep position after applying the curve shape (input and output in [0,1]).
inline double NoiseCurveValue(ENoiseCurve curve, double t)
{
  t = std::clamp(t, 0.0, 1.0);
  switch (curve)
  {
    case kCurveSlowStart: return std::pow(t, 2.2);
    case kCurveFastStart: return 1.0 - std::pow(1.0 - t, 2.2);
    case kCurveSCurve:    return t * t * (3.0 - 2.0 * t);
    case kCurveLate:      return std::pow(t, 4.0);
    case kCurveLinear:
    default:              return t;
  }
}

inline int NoiseLengthFrames(const NoiseSettings& s, double bpm, double sampleRate, double beatsPerBar)
{
  if (bpm <= 0.0 || sampleRate <= 0.0)
    return 0;
  const int idx = std::clamp(s.mLengthIdx, 0, kNumNoiseLengths - 1);
  const double beats = kNoiseLengthBars[idx] * std::max(1.0, beatsPerBar);
  return static_cast<int>(std::lround(beats * 60.0 / bpm * sampleRate));
}

/// Render the noise riser into `left`/`right` (resized to `totalFrames`, zero filled).
/// The sweep runs for the configured length and ends at `anchorFrame`; afterwards the noise
/// holds its final level and fades out linearly over `releaseFrames`.
inline void GenerateNoiseRiser(const NoiseSettings& s, double bpm, double sampleRate,
                               double beatsPerBar, int totalFrames, int anchorFrame,
                               int releaseFrames,
                               std::vector<float>& left, std::vector<float>& right)
{
  left.assign(static_cast<size_t>(std::max(0, totalFrames)), 0.0f);
  right.assign(left.size(), 0.0f);
  if (!s.mEnabled || totalFrames <= 0 || bpm <= 0.0 || sampleRate <= 0.0)
    return;

  const int lengthFrames = NoiseLengthFrames(s, bpm, sampleRate, beatsPerBar);
  if (lengthFrames <= 0)
    return;

  const int startFrame = anchorFrame - lengthFrames; // may be negative (caller normally prevents it)
  const int endFrame = std::min(totalFrames, anchorFrame + std::max(releaseFrames,
    static_cast<int>(kNoiseReleaseFallbackMs * 0.001 * sampleRate)));
  if (endFrame <= std::max(0, startFrame))
    return;

  const size_t sourceFrames = static_cast<size_t>(endFrame);
  const SampleData* user = s.mUserNoise.get();
  std::vector<float> rawL = GenerateNoiseChannel(s.mType, sourceFrames, 1u, sampleRate, user, 0);
  std::vector<float> rawR = GenerateNoiseChannel(s.mType, sourceFrames, 2u, sampleRate, user, 1);

  const double startHz = std::clamp(static_cast<double>(s.mStartHz), kNoiseMinHz, kNoiseMaxHz);
  const double endHz = std::clamp(static_cast<double>(s.mEndHz), kNoiseMinHz, kNoiseMaxHz);
  const double ratio = endHz / startHz;
  const double res = std::clamp(static_cast<double>(s.mResonance), 0.0, 1.0);
  const double q = 0.6 + res * res * 9.4;
  const bool steep = s.mSlopeIdx >= 1;
  const double drive = std::clamp(static_cast<double>(s.mDrive), 0.0, 1.0);
  const float preGain = static_cast<float>(1.0 + drive * 6.0);
  const double grow = std::clamp(static_cast<double>(s.mGrow), 0.0, 1.0);
  const double wobble = std::clamp(static_cast<double>(s.mWobble), 0.0, 1.0);
  const double motion = std::clamp(static_cast<double>(s.mMotion), 0.0, 1.0);
  const double framesPerBeat = sampleRate * 60.0 / bpm;
  const double wobblePeriod = std::max(8.0, framesPerBeat * 0.5);
  const double panPeriod = std::max(64.0, framesPerBeat * std::max(1.0, beatsPerBar));
  const double fadeInFrames = std::max(8.0, 0.005 * sampleRate);
  const double releaseLen = static_cast<double>(std::max(1, endFrame - anchorFrame));

  SvfStage fl1, fl2, fr1, fr2;
  constexpr int kUpdate = 8;

  const int first = std::max(0, startFrame);
  for (int i = first; i < endFrame; ++i)
  {
    double t = static_cast<double>(i - startFrame) / static_cast<double>(lengthFrames);
    double envelope = 1.0;
    if (i >= anchorFrame)
    {
      t = 1.0;
      envelope = 1.0 - static_cast<double>(i - anchorFrame) / releaseLen;
    }

    if (((i - first) % kUpdate) == 0)
    {
      const double c = NoiseCurveValue(s.mCurve, t);
      double fc = startHz * std::pow(ratio, c);
      if (wobble > 0.0)
        fc *= std::pow(2.0, wobble * std::sin(kTwoPi * static_cast<double>(i) / wobblePeriod));
      fl1.SetCoeffs(fc, q, sampleRate);
      fr1.SetCoeffs(fc, q, sampleRate);
      fl2.SetCoeffs(fc, q, sampleRate);
      fr2.SetCoeffs(fc, q, sampleRate);
    }

    const size_t idx = static_cast<size_t>(i);
    float xl = std::tanh(rawL[idx] * preGain);
    float xr = std::tanh(rawR[idx] * preGain);
    xl = fl1.Process(xl, s.mFilter);
    xr = fr1.Process(xr, s.mFilter);
    if (steep)
    {
      xl = fl2.Process(xl, s.mFilter);
      xr = fr2.Process(xr, s.mFilter);
    }

    const double ampT = std::min(1.0, t);
    double amp = ((1.0 - grow) + grow * ampT * ampT) * envelope;
    const double sinceStart = static_cast<double>(i - first);
    if (sinceStart < fadeInFrames)
      amp *= sinceStart / fadeInFrames;

    float gl = 1.0f, gr = 1.0f;
    if (motion > 0.0)
    {
      const double sn = std::sin(kTwoPi * static_cast<double>(i) / panPeriod);
      gl = static_cast<float>(1.0 - 0.6 * motion * (0.5 + 0.5 * sn));
      gr = static_cast<float>(1.0 - 0.6 * motion * (0.5 - 0.5 * sn));
    }

    // Soft limit keeps resonant peaks and drive from clipping the buffer.
    const float a = static_cast<float>(amp) * s.mGain;
    left[idx] = std::tanh(xl * gl * a);
    right[idx] = std::tanh(xr * gr * a);
  }
}

// --- Noise hit -------------------------------------------------------------------------
/// Synthesize a noise hit (noise burst + optional sub sine) at the given tempo.
/// Returns an empty pointer when tempo / rate are invalid.
inline std::shared_ptr<SampleData> SynthesizeNoiseHit(const NoiseHitSettings& s, double bpm, double sampleRate)
{
  if (sampleRate <= 0.0)
    return {};
  if (bpm <= 0.0)
    bpm = kDefaultBPM;

  const int decayIdx = std::clamp(s.mDecayIdx, 0, kNumNoiseHitDecays - 1);
  const double decaySec = std::max(0.08, kNoiseHitDecayBeats[decayIdx] * 60.0 / bpm);
  const size_t frames = static_cast<size_t>(decaySec * 1.25 * sampleRate);
  if (frames < 16)
    return {};

  const SampleData* user = s.mUserNoise.get();
  std::vector<float> noiseL = GenerateNoiseChannel(s.mNoiseType, frames, 11u, sampleRate, user, 0);
  std::vector<float> noiseR = GenerateNoiseChannel(s.mNoiseType, frames, 12u, sampleRate, user, 1);

  // Static colouring per shape.
  SvfStage hpL, hpR, lpL, lpR;
  double hpHz = 0.0, lpHz = 0.0;
  switch (s.mShape)
  {
    case kNHitBoom:  hpHz = 0.0;    lpHz = 2500.0;  break;
    case kNHitSnap:  hpHz = 600.0;  lpHz = 9000.0;  break;
    case kNHitCrash: hpHz = 3000.0; lpHz = 0.0;     break;
    case kNHitSwell: hpHz = 1200.0; lpHz = 8000.0;  break;
    case kNHitGated:
    default:         hpHz = 0.0;    lpHz = 6000.0;  break;
  }
  if (hpHz > 0.0) { hpL.SetCoeffs(hpHz, 0.7, sampleRate); hpR.SetCoeffs(hpHz, 0.7, sampleRate); }
  if (lpHz > 0.0) { lpL.SetCoeffs(lpHz, 0.7, sampleRate); lpR.SetCoeffs(lpHz, 0.7, sampleRate); }

  const double attackSec = std::clamp(static_cast<double>(s.mAttack), 0.0, 1.0) * kNoiseHitMaxAttackMs * 0.001;
  double tau = decaySec / 5.0;
  if (s.mShape == kNHitSnap)  tau = decaySec / 12.0;
  if (s.mShape == kNHitCrash) tau = decaySec / 4.0;
  const double subAmount = std::clamp(static_cast<double>(s.mSub), 0.0, 1.0);
  const double subPitch = std::clamp(static_cast<double>(s.mSubPitchHz), kNoiseHitSubPitchMinHz, kNoiseHitSubPitchMaxHz);
  const double subTau = std::min(decaySec / 4.0, 0.6);

  auto hit = std::make_shared<SampleData>();
  hit->mLeft.assign(frames, 0.0f);
  hit->mRight.assign(frames, 0.0f);
  hit->mSampleRate = sampleRate;
  hit->mNumChannels = 2;
  hit->mFileName = "Noise hit";

  double phase = 0.0;
  const double endFade = std::max(1.0, 0.004 * sampleRate);
  for (size_t i = 0; i < frames; ++i)
  {
    const double t = static_cast<double>(i) / sampleRate;
    double env;
    switch (s.mShape)
    {
      case kNHitSwell:
      {
        const double u = std::min(1.0, t / decaySec);
        env = u * u * u;
        if (t > decaySec)
          env = 0.0;
        break;
      }
      case kNHitGated:
        env = t < decaySec * 0.8 ? 1.0 : 0.0;
        break;
      case kNHitBoom:
      case kNHitSnap:
      case kNHitCrash:
      default:
        env = std::exp(-t / tau);
        break;
    }
    if (s.mShape != kNHitSwell && attackSec > 0.0005 && t < attackSec)
      env *= t / attackSec;
    const double framesLeft = static_cast<double>(frames - i);
    if (framesLeft < endFade)
      env *= framesLeft / endFade;
    // Hard stop of the swell / gate: short anti-click ramp.
    if ((s.mShape == kNHitSwell && t > decaySec - 0.003 && t <= decaySec) ||
        (s.mShape == kNHitGated && t > decaySec * 0.8 - 0.003 && t <= decaySec * 0.8))
    {
      const double edge = (s.mShape == kNHitSwell) ? decaySec : decaySec * 0.8;
      env *= std::max(0.0, (edge - t) / 0.003);
    }

    float nl = noiseL[i];
    float nr = noiseR[i];
    if (hpHz > 0.0) { nl = hpL.Process(nl, kFxFilterHighPass); nr = hpR.Process(nr, kFxFilterHighPass); }
    if (lpHz > 0.0) { nl = lpL.Process(nl, kFxFilterLowPass);  nr = lpR.Process(nr, kFxFilterLowPass); }

    const double f = subPitch * (1.0 + 2.5 * std::exp(-t / 0.06));
    phase += kTwoPi * f / sampleRate;
    if (phase > kTwoPi) phase -= kTwoPi;
    const double subEnv = (s.mShape == kNHitSwell) ? env * 0.5 : std::exp(-t / subTau) * (attackSec > 0.0005 && t < attackSec ? t / attackSec : 1.0);
    const float sub = static_cast<float>(std::sin(phase) * subAmount * subEnv);

    hit->mLeft[i] = nl * static_cast<float>(env) * 0.8f + sub * 0.9f;
    hit->mRight[i] = nr * static_cast<float>(env) * 0.8f + sub * 0.9f;
  }

  float peak = 0.0f;
  for (size_t i = 0; i < frames; ++i)
    peak = std::max(peak, std::max(std::abs(hit->mLeft[i]), std::abs(hit->mRight[i])));
  if (peak > 1e-6f)
  {
    const float norm = 0.9f / peak;
    for (size_t i = 0; i < frames; ++i)
    {
      hit->mLeft[i] *= norm;
      hit->mRight[i] *= norm;
    }
  }
  return hit;
}

/// Build a short, effectively silent stand-in sample so the pipeline can run before a real
/// sample is loaded (noise-only use). It is flagged by its file name.
inline std::shared_ptr<SampleData> MakePlaceholderSample(double sampleRate)
{
  auto sample = std::make_shared<SampleData>();
  const size_t frames = static_cast<size_t>(std::max(1024.0, sampleRate * 0.1));
  sample->mLeft.assign(frames, 0.0f);
  sample->mRight.assign(frames, 0.0f);
  for (size_t i = 0; i < 256 && i < frames; ++i)
  {
    const float v = 1e-5f * std::exp(-static_cast<float>(i) / 64.0f);
    sample->mLeft[i] = v;
    sample->mRight[i] = v;
  }
  sample->mSampleRate = sampleRate;
  sample->mNumChannels = 2;
  sample->mFileName = "(noise only)";
  return sample;
}

} // namespace rvrse
