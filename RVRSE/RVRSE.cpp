#include "RVRSE.h"
#include "ExportRender.h"
#include "IPlug_include_in_plug_src.h"
#include "IPlugPaths.h"
#include "BufferUtils.h"
#include "NoiseGenerator.h"
#include "RiserFx.h"
#include "Constants.h"
#include "SampleLoader.h"
#include "TransitionTiming.h"
#include "WaveformControl.h"
#include "dr_wav.h"

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <string>
#include <vector>
#include <thread>

#if IPLUG_EDITOR
#include "IControls.h"
#include "GUIColors.h"
#endif

namespace {

constexpr const char* kExportAudioExts = "wav";
constexpr int kExportStatusVisibleFrames = 120;
constexpr auto kExportProgressDelay = std::chrono::milliseconds(500);

struct ExportOperationState
{
  std::atomic<bool> mCompleted { false };
};

std::string GetDefaultExportDirectory()
{
  WDL_String userHome;
  UserHomePath(userHome);

  if (userHome.GetLength() == 0)
    return {};

  std::filesystem::path documents(userHome.Get());
  documents /= "Documents";

  std::error_code ec;
  if (std::filesystem::exists(documents, ec) && std::filesystem::is_directory(documents, ec))
    return documents.lexically_normal().string();

  return std::filesystem::path(userHome.Get()).lexically_normal().string();
}

std::string BuildDefaultExportFileName(const std::string& sampleFilePath)
{
  if (sampleFilePath.empty())
    return "rvrse.wav";

  const std::filesystem::path samplePath(sampleFilePath);
  const std::string stem = samplePath.stem().string();
  return (stem.empty() ? std::string("rvrse") : stem) + "_rvrse.wav";
}

std::string NormalizeExportFilePath(const std::string& rawPath)
{
  if (rawPath.empty())
    return {};

  std::filesystem::path normalized(rawPath);
  if (normalized.extension() != ".wav" && normalized.extension() != ".WAV")
    normalized.replace_extension(".wav");

  return normalized.lexically_normal().string();
}

std::string DescribeExportWriteError(const std::filesystem::path& exportPath, int errorNumber)
{
  std::error_code ec;
  const auto parent = exportPath.parent_path();

  if (parent.empty() || !std::filesystem::exists(parent, ec) || !std::filesystem::is_directory(parent, ec))
    return "Export failed: the selected save location no longer exists.";

  switch (errorNumber)
  {
    case EACCES:
    case EPERM:
      return "Export failed: permission denied for the selected save location.";
#ifdef ENOSPC
    case ENOSPC:
      return "Export failed: the destination disk is full.";
#endif
    case ENOENT:
      return "Export failed: the selected save location no longer exists.";
    default:
      return "Export failed: unable to write the WAV file.";
  }
}

void PackFloatTo24BitPcm(const std::vector<float>& interleaved, std::vector<uint8_t>& pcmBytes)
{
  pcmBytes.resize(interleaved.size() * 3);

  for (size_t sampleIdx = 0; sampleIdx < interleaved.size(); ++sampleIdx)
  {
    const float clamped = std::clamp(interleaved[sampleIdx], -1.0f, 1.0f);
    const int32_t sample24 = std::clamp(static_cast<int32_t>(std::lround(clamped * 8388607.0f)),
                                        -8388608, 8388607);
    const uint32_t packed = static_cast<uint32_t>(sample24 & 0x00FFFFFF);
    const size_t byteIndex = sampleIdx * 3;
    pcmBytes[byteIndex] = static_cast<uint8_t>(packed & 0xFF);
    pcmBytes[byteIndex + 1] = static_cast<uint8_t>((packed >> 8) & 0xFF);
    pcmBytes[byteIndex + 2] = static_cast<uint8_t>((packed >> 16) & 0xFF);
  }
}

void QueueExportStatus(const std::shared_ptr<RVRSE::ExportUiState>& uiState,
                       const char* statusText,
                       int visibleFrames)
{
  if (!uiState)
    return;

  std::lock_guard<std::mutex> lock(uiState->mMutex);
  uiState->mPendingStatusText = statusText ? statusText : "";
  uiState->mPendingStatusFrames = visibleFrames;
}

void QueueExportError(const std::shared_ptr<RVRSE::ExportUiState>& uiState,
                      const char* errorMessage)
{
  if (!uiState)
    return;

  std::lock_guard<std::mutex> lock(uiState->mMutex);
  uiState->mPendingAlertText = errorMessage ? errorMessage : "Export failed.";
}

void TryQueueExportProgress(const std::shared_ptr<RVRSE::ExportUiState>& uiState,
                            const std::shared_ptr<ExportOperationState>& opState)
{
  if (!uiState || !opState)
    return;

  std::lock_guard<std::mutex> lock(uiState->mMutex);
  if (opState->mCompleted.load(std::memory_order_acquire) ||
      !uiState->mInProgress.load(std::memory_order_acquire))
  {
    return;
  }

  uiState->mPendingStatusText = "Exporting...";
  uiState->mPendingStatusFrames = -1;
}

std::shared_ptr<rvrse::SampleData> BuildPlaybackSampleFromSource(
  const std::shared_ptr<rvrse::SampleData>& sourceSample,
  double outputSampleRate)
{
  if (!sourceSample || !sourceSample->IsLoaded())
    return {};

  auto playbackSample = std::make_shared<rvrse::SampleData>(*sourceSample);
  if (outputSampleRate <= 0.0 || std::abs(sourceSample->mSampleRate - outputSampleRate) <= 0.5)
    return playbackSample;

  auto resampled = std::make_shared<rvrse::SampleData>();
  rvrse::resampleLinearStereo(sourceSample->mLeft, sourceSample->mRight,
                              sourceSample->mSampleRate, outputSampleRate,
                              resampled->mLeft, resampled->mRight);
  resampled->mSampleRate = outputSampleRate;
  resampled->mNumChannels = sourceSample->mNumChannels;
  resampled->mFilePath = sourceSample->mFilePath;
  resampled->mFileName = sourceSample->mFileName;
  return resampled;
}

/// Combine the sample hit and the synthesized noise hit for export (same rules as playback).
static std::shared_ptr<rvrse::SampleData> BuildExportHit(
  const std::shared_ptr<rvrse::SampleData>& sampleHit,
  const std::shared_ptr<rvrse::SampleData>& noiseHit,
  rvrse::EHitSource source)
{
  const bool useSample = source != rvrse::kHitNoise && sampleHit && sampleHit->IsLoaded();
  const bool useNoise = source != rvrse::kHitSample && noiseHit && noiseHit->IsLoaded();
  if (useSample && !useNoise)
    return sampleHit;
  if (!useSample && !useNoise)
    return sampleHit;

  auto combined = std::make_shared<rvrse::SampleData>();
  const size_t n = std::max(useSample ? sampleHit->mLeft.size() : size_t(0),
                            useNoise ? noiseHit->mLeft.size() : size_t(0));
  combined->mLeft.assign(n, 0.0f);
  combined->mRight.assign(n, 0.0f);
  combined->mSampleRate = useSample ? sampleHit->mSampleRate : noiseHit->mSampleRate;
  combined->mNumChannels = 2;
  combined->mFileName = "hit";
  if (useSample)
    for (size_t i = 0; i < sampleHit->mLeft.size(); ++i)
    {
      combined->mLeft[i] += sampleHit->mLeft[i];
      combined->mRight[i] += sampleHit->mRight[i];
    }
  if (useNoise)
    for (size_t i = 0; i < noiseHit->mLeft.size(); ++i)
    {
      combined->mLeft[i] += noiseHit->mLeft[i];
      combined->mRight[i] += noiseHit->mRight[i];
    }
  return combined;
}


std::shared_ptr<rvrse::SampleData> BuildTrimmedSampleCopy(
  const std::shared_ptr<rvrse::SampleData>& sample,
  const rvrse::TrimRangeFrames& range)
{
  if (!sample || !sample->IsLoaded() || !range.IsValid())
    return {};

  auto trimmed = std::make_shared<rvrse::SampleData>();
  trimmed->mLeft.assign(sample->mLeft.begin() + range.mStartFrame,
                        sample->mLeft.begin() + range.mEndFrameExclusive);
  trimmed->mRight.assign(sample->mRight.begin() + range.mStartFrame,
                         sample->mRight.begin() + range.mEndFrameExclusive);
  const int fadeFrames = rvrse::TrimMsToFrames(rvrse::kTrimEdgeFadeMs, sample->mSampleRate);
  rvrse::applyRegionEdgeFadeStereo(trimmed->mLeft, trimmed->mRight, 0, trimmed->NumFrames(), fadeFrames);
  trimmed->mSampleRate = sample->mSampleRate;
  trimmed->mNumChannels = sample->mNumChannels;
  trimmed->mFilePath = sample->mFilePath;
  trimmed->mFileName = sample->mFileName;
  return trimmed;
}

} // namespace

#if IPLUG_EDITOR
/// Full-window background control that handles drag-and-drop file loading.
/// Attached first (bottom of Z-order) so all other controls receive mouse
/// clicks normally — iPlug2 hit-tests from front to back, so knobs, buttons,
/// and panels on top always win for clicks. This acts as a fallback drop
/// target for areas not handled by a frontmost hit-tested control; controls
/// above it may intercept drops if they implement their own OnDrop handling.
///
/// GUI THREAD ONLY — never called from the audio thread.
class DropBackgroundControl final : public IControl
{
public:
  /// @param bounds   Full plugin window bounds.
  /// @param plugin   Non-owning pointer to the plugin instance (for RequestSampleLoadFromUI).
  DropBackgroundControl(const IRECT& bounds, RVRSE* plugin)
  : IControl(bounds), mPlugin(plugin)
  {
    SetWantsMidi(false);
  }

  void Draw(IGraphics& g) override
  {
    // Intentionally empty — the real background is drawn by the panel controls above us.
  }

  void OnDrop(const char* str) override
  {
    if (!str || str[0] == '\0') return;

    if (!rvrse::IsSupportedAudioFile(str))
    {
      mPlugin->ShowUnsupportedFormatError(rvrse::GetAudioFileLoadError(str).c_str());
      return;
    }

    mPlugin->RequestSampleLoadFromUI(str);
  }

private:
  RVRSE* mPlugin; ///< Non-owning; lifetime guaranteed by plugin > GUI
};

class HomepageLogoControl final : public IBitmapControl
{
public:
  HomepageLogoControl(const IRECT& bounds, const IBitmap& bitmap)
  : IBitmapControl(bounds, bitmap)
  {
    SetTooltip("Visit samufl.com");
  }

  void OnMouseDown(float, float, const IMouseMod&) override
  {
    GetUI()->OpenURL(PLUG_URL_STR);
  }

  void OnMouseOver(float x, float y, const IMouseMod& mod) override
  {
    GetUI()->SetMouseCursor(ECursor::HAND);
    IBitmapControl::OnMouseOver(x, y, mod);
  }

  void OnMouseOut() override
  {
    GetUI()->SetMouseCursor();
    IBitmapControl::OnMouseOut();
  }
};

class IconButtonControl final : public IButtonControlBase
{
public:
  enum class EIcon
  {
    Play = 0,
    Stop,
    Export,
    Load
  };

  IconButtonControl(const IRECT& bounds, EIcon icon, const IColor& accent, IActionFunction aF)
  : IButtonControlBase(bounds, aF)
  , mIcon(icon)
  , mAccent(accent)
  {
    SetWantsMidi(false);
  }

  void Draw(IGraphics& g) override
  {
    const bool active = GetValue() > 0.5;
    const bool disabled = IsDisabled();
    const float contrast = disabled ? -GRAYED_ALPHA : 0.f;
    const IRECT buttonRect = mRECT.GetPadded(-1.f);

    IColor fill = active ? mAccent.WithOpacity(0.9f) : IColor(255, 0x25, 0x2C, 0x45);
    if (!active && mMouseIsOver && !disabled)
      fill = mAccent.WithOpacity(0.18f);

    const IColor frameColor = mAccent.WithOpacity(active ? 1.f : 0.7f).WithContrast(contrast);
    const IColor iconColor = (active ? rvrse::gui::kColorDark : mAccent).WithContrast(contrast);

    g.FillRoundRect(fill.WithContrast(contrast), buttonRect, 5.f);
    g.DrawRoundRect(frameColor, buttonRect, 5.f, nullptr, 1.25f);

    const float iconSide = std::max(8.f, buttonRect.H() - 5.f);
    const IRECT iconRect = buttonRect.GetCentredInside(iconSide, iconSide);
    if (mIcon == EIcon::Play)
    {
      const float x1 = iconRect.L + iconRect.W() * 0.22f;
      const float y1 = iconRect.T + iconRect.H() * 0.14f;
      const float x2 = iconRect.L + iconRect.W() * 0.22f;
      const float y2 = iconRect.B - iconRect.H() * 0.14f;
      const float x3 = iconRect.R - iconRect.W() * 0.1f;
      const float y3 = iconRect.MH();
      g.FillTriangle(iconColor, x1, y1, x2, y2, x3, y3);
    }
    else if (mIcon == EIcon::Stop)
    {
      const float stopSide = iconRect.W() * 0.62f;
      g.FillRect(iconColor, iconRect.GetCentredInside(stopSide, stopSide));
    }
    else if (mIcon == EIcon::Load)
    {
      const float lineY = iconRect.B - iconRect.H() * 0.2f;
      const float lineLeft = iconRect.L + iconRect.W() * 0.18f;
      const float lineRight = iconRect.R - iconRect.W() * 0.18f;
      const float stemX = iconRect.MW();
      const float stemTop = iconRect.T + iconRect.H() * 0.14f;
      const float stemBottom = lineY - iconRect.H() * 0.12f;
      const float wingSpan = iconRect.W() * 0.18f;
      const float wingBottom = stemTop + iconRect.H() * 0.16f;

      g.DrawLine(iconColor, lineLeft, lineY, lineRight, lineY, nullptr, 1.5f);
      g.DrawLine(iconColor, stemX, stemTop, stemX, stemBottom, nullptr, 1.5f);
      g.DrawLine(iconColor, stemX - wingSpan, wingBottom, stemX, stemTop, nullptr, 1.5f);
      g.DrawLine(iconColor, stemX + wingSpan, wingBottom, stemX, stemTop, nullptr, 1.5f);
    }
    else
    {
      const float lineY = iconRect.B - iconRect.H() * 0.2f;
      const float lineLeft = iconRect.L + iconRect.W() * 0.18f;
      const float lineRight = iconRect.R - iconRect.W() * 0.18f;
      const float stemX = iconRect.MW();
      const float stemTop = iconRect.T + iconRect.H() * 0.14f;
      const float stemBottom = lineY - iconRect.H() * 0.12f;
      const float wingSpan = iconRect.W() * 0.18f;
      const float wingTop = stemBottom - iconRect.H() * 0.16f;

      g.DrawLine(iconColor, lineLeft, lineY, lineRight, lineY, nullptr, 1.5f);
      g.DrawLine(iconColor, stemX, stemTop, stemX, stemBottom, nullptr, 1.5f);
      g.DrawLine(iconColor, stemX - wingSpan, wingTop, stemX, stemBottom, nullptr, 1.5f);
      g.DrawLine(iconColor, stemX + wingSpan, wingTop, stemX, stemBottom, nullptr, 1.5f);
    }
  }

private:
  EIcon mIcon;
  IColor mAccent;
};

/// Step a control's parameter by one notch from the UI thread (mouse wheel / arrow keys).
/// Enums and integer params move by one entry; continuous params by ~1% of the range
/// (the parameter's own step when `fine`). Returns true when the control has a parameter.
bool StepControlParam(IControl* pControl, int direction, bool fine)
{
  if (!pControl || direction == 0)
    return false;

  const IParam* pParam = pControl->GetParam();
  const int paramIdx = pControl->GetParamIdx();
  if (!pParam || paramIdx < 0)
    return false;

  double step = pParam->GetStep();
  if (!fine && !pParam->GetStepped() && step < 1.0)
    step = std::max(step, pParam->GetRange() / 100.0);

  const double current = pParam->Value();
  const double next = std::clamp(current + static_cast<double>(direction) * step,
                                 pParam->GetMin(), pParam->GetMax());
  if (next == current)
    return true;

  auto* pDelegate = pControl->GetDelegate();
  pDelegate->BeginInformHostOfParamChangeFromUI(paramIdx);
  pControl->SetValueFromUserInput(pParam->ToNormalized(next));
  pDelegate->EndInformHostOfParamChangeFromUI(paramIdx);
  return true;
}

/// Tab switch that also responds to the mouse wheel.
class WheelTabControl final : public IVTabSwitchControl
{
public:
  using IVTabSwitchControl::IVTabSwitchControl;

  void OnMouseWheel(float x, float y, const IMouseMod& mod, float delta) override
  {
    (void) x;
    (void) y;
    if (delta != 0.0f)
      StepControlParam(this, delta > 0.0f ? 1 : -1, mod.S || mod.C);
  }
};

/// Popup menu button (preset selector) that also responds to the mouse wheel.
class WheelMenuControl final : public IVMenuButtonControl
{
public:
  using IVMenuButtonControl::IVMenuButtonControl;

  void OnMouseWheel(float x, float y, const IMouseMod& mod, float delta) override
  {
    (void) x;
    (void) y;
    if (delta != 0.0f)
      StepControlParam(this, delta > 0.0f ? 1 : -1, mod.S || mod.C);
  }
};

/// Knob with a silver 3D body (drop shadow, rim, radial-lit face, concave centre dish),
/// a tick ring whose active part is orange, and a dark navy pointer notch.
class SilverKnobControl : public IVKnobControl
{
public:
  using IVKnobControl::IVKnobControl;

  void OnInit() override
  {
    IVKnobControl::OnInit();
    mTrackToHandleDistance = 9.f; // leave room for the tick ring around the body
  }

  void DrawIndicatorTrack(IGraphics& g, float angle, float cx, float cy, float radius) override
  {
    constexpr int kNumTicks = 41;
    const float span = mAngle2 - mAngle1;
    const float fraction = span != 0.f ? (angle - mAngle1) / span : 0.f;

    for (int i = 0; i < kNumTicks; ++i)
    {
      const float t = static_cast<float>(i) / static_cast<float>(kNumTicks - 1);
      const bool active = t <= fraction + 1e-4f;
      const bool major = (i % 10) == 0;
      const IColor color = active ? rvrse::gui::kColorGold : rvrse::gui::kColorKnobTrack;
      g.DrawRadialLine(color, cx, cy, mAngle1 + t * span,
                       radius - (major ? 8.f : 5.f), radius, nullptr, major ? 2.f : 1.3f);
    }
  }

  void DrawHandle(IGraphics& g, const IRECT& bounds) override
  {
    const float cx = bounds.MW();
    const float cy = bounds.MH();
    const float r = bounds.W() * 0.5f;

    // Soft drop shadow
    for (int i = 3; i >= 0; --i)
      g.FillCircle(IColor(16, 0x1B, 0x22, 0x33), cx, cy + 2.5f, r + 0.5f + static_cast<float>(i) * 1.3f);

    // Outer rim: bright at the top, darker at the bottom
    g.PathCircle(cx, cy, r);
    g.PathFill(IPattern::CreateLinearGradient(cx, cy - r, cx, cy + r,
      {IColorStop(IColor(255, 0xFF, 0xFF, 0xFF), 0.f), IColorStop(IColor(255, 0xA9, 0xB1, 0xC2), 1.f)}));

    // Body: radial light from the upper left
    g.PathCircle(cx, cy, r * 0.90f);
    g.PathFill(IPattern::CreateRadialGradient(cx - r * 0.28f, cy - r * 0.34f, r * 1.25f,
      {IColorStop(IColor(255, 0xFD, 0xFE, 0xFF), 0.f),
       IColorStop(IColor(255, 0xE2, 0xE7, 0xEF), 0.5f),
       IColorStop(IColor(255, 0xB4, 0xBC, 0xCC), 1.f)}));

    // Concave centre dish: dark at the top, light at the bottom
    g.PathCircle(cx, cy, r * 0.62f);
    g.PathFill(IPattern::CreateLinearGradient(cx, cy - r * 0.62f, cx, cy + r * 0.62f,
      {IColorStop(IColor(255, 0xC4, 0xCC, 0xD9), 0.f), IColorStop(IColor(255, 0xF6, 0xF8, 0xFB), 1.f)}));
    g.DrawCircle(IColor(70, 0x7A, 0x84, 0x99), cx, cy, r * 0.62f, nullptr, 1.f);
  }

  void DrawPointer(IGraphics& g, float angle, float cx, float cy, float radius) override
  {
    g.DrawRadialLine(IColor(255, 0x1B, 0x23, 0x40), cx, cy, angle,
                     radius * 0.28f, radius * 0.58f, nullptr, 3.f);
  }
};

/// Set a parameter (plain value) through the control that owns it, as a user edit.
void SetParamViaControl(IGraphics* pGraphics, int tag, double plainValue)
{
  IControl* pCtrl = pGraphics ? pGraphics->GetControlWithTag(tag) : nullptr;
  if (!pCtrl)
    return;
  const IParam* pParam = pCtrl->GetParam();
  const int paramIdx = pCtrl->GetParamIdx();
  if (!pParam || paramIdx < 0)
    return;
  auto* pDelegate = pCtrl->GetDelegate();
  pDelegate->BeginInformHostOfParamChangeFromUI(paramIdx);
  pCtrl->SetValueFromUserInput(pParam->ToNormalized(plainValue));
  pDelegate->EndInformHostOfParamChangeFromUI(paramIdx);
}

/// Raised silver / selected orange button look shared by the custom controls.
void DrawRaisedButton(IGraphics& g, const IRECT& r, bool selected, float radius)
{
  g.PathRoundRect(r, radius);
  if (selected)
    g.PathFill(IPattern::CreateLinearGradient(r.L, r.T, r.L, r.B,
      {IColorStop(IColor(255, 0xFF, 0xB8, 0x65), 0.f), IColorStop(IColor(255, 0xFF, 0x8A, 0x1F), 1.f)}));
  else
    g.PathFill(IPattern::CreateLinearGradient(r.L, r.T, r.L, r.B,
      {IColorStop(IColor(255, 0xFF, 0xFF, 0xFF), 0.f), IColorStop(IColor(255, 0xD3, 0xD9, 0xE5), 1.f)}));
  g.DrawRoundRect(selected ? IColor(255, 0xD9, 0x5F, 0x0E) : IColor(255, 0x9A, 0xA4, 0xBA), r, radius, nullptr, 1.f);
}

/// One-button toggle for the post-hit reverb tail: red = tail on, black = tail off.
class TailButtonControl final : public IControl
{
public:
  TailButtonControl(const IRECT& bounds, int paramIdx)
  : IControl(bounds, paramIdx)
  {
    SetTooltip("Reverb tail after the hit: red = on, black = off");
  }

  void Draw(IGraphics& g) override
  {
    const bool on = GetValue() > 0.5;
    const IRECT square = mRECT.GetCentredInside(28.f, 28.f).GetVShifted(-6.f);
    if (on)
      g.DrawRoundRect(IColor(110, 0xFF, 0x4A, 0x4A), square.GetPadded(2.5f), 7.f, nullptr, 2.f);
    g.FillRoundRect(on ? IColor(255, 0xE0, 0x2A, 0x2A) : IColor(255, 0x12, 0x14, 0x1C), square, 5.f);
    g.DrawRoundRect(IColor(255, 0x5A, 0x62, 0x78), square, 5.f, nullptr, 1.f);
    g.DrawText(IText(11, rvrse::gui::kColorTextPrimary, "Roboto-Regular", EAlign::Center, EVAlign::Bottom),
               "TAIL", mRECT.GetFromBottom(14.f));
  }

  void OnMouseDown(float x, float y, const IMouseMod& mod) override
  {
    (void) x;
    (void) y;
    (void) mod;
    SetValue(GetValue() > 0.5 ? 0.0 : 1.0);
    SetDirty(true);
  }

  void OnMouseWheel(float x, float y, const IMouseMod& mod, float delta) override
  {
    (void) x;
    (void) y;
    (void) mod;
    if (delta != 0.0f)
    {
      SetValue(delta > 0.0f ? 1.0 : 0.0);
      SetDirty(true);
    }
  }
};

/// Tab strip: click selects, double-click switches the section on/off.
/// Colours: selected = orange, not selected = silver; the bottom stripe is green (ON) or red (OFF)
/// (the stripe is only drawn when a state callback is given).
class PageTabsControl final : public IControl
{
public:
  using StateFunc = std::function<bool(int)>;
  using IndexFunc = std::function<void(int)>;

  PageTabsControl(const IRECT& bounds, std::vector<const char*> labels, int selected,
                  StateFunc isOn, IndexFunc onSelect, IndexFunc onToggle)
  : IControl(bounds)
  , mLabels(std::move(labels))
  , mSelected(selected)
  , mIsOn(std::move(isOn))
  , mOnSelect(std::move(onSelect))
  , mOnToggle(std::move(onToggle))
  {
    if (mIsOn)
      SetTooltip("Click: open the page. Double-click: switch the section on / off "
                 "(green stripe = on, red stripe = off)");
  }

  void SetSelected(int idx) { mSelected = idx; SetDirty(false); }

  void Draw(IGraphics& g) override
  {
    const int count = static_cast<int>(mLabels.size());
    for (int i = 0; i < count; ++i)
    {
      const IRECT cell = mRECT.GetGridCell(i, 1, count).GetPadded(-3.f);
      const bool selected = (i == mSelected);
      const bool on = mIsOn ? mIsOn(i) : true;

      DrawRaisedButton(g, cell, selected, 7.f);
      const IColor textColor = selected ? IColor(255, 0xFF, 0xFF, 0xFF) : rvrse::gui::kColorTextPrimary;
      g.DrawText(IText(16, on ? textColor : textColor.WithOpacity(0.45f), "Roboto-Bold",
                       EAlign::Center, EVAlign::Middle), mLabels[static_cast<size_t>(i)], cell.GetVShifted(-2.f));
      if (mIsOn)
        g.FillRoundRect(on ? rvrse::gui::kColorTabOn : rvrse::gui::kColorTabOff,
                        IRECT(cell.L + 10.f, cell.B - 6.f, cell.R - 10.f, cell.B - 2.f), 2.f);
    }
  }

  void OnMouseDown(float x, float y, const IMouseMod& mod) override
  {
    (void) y;
    (void) mod;
    mSelected = TabAt(x);
    if (mOnSelect)
      mOnSelect(mSelected);
    SetDirty(false);
  }

  void OnMouseDblClick(float x, float y, const IMouseMod& mod) override
  {
    (void) y;
    (void) mod;
    if (mOnToggle)
      mOnToggle(TabAt(x));
    SetDirty(false);
  }

private:
  int TabAt(float x) const
  {
    const int count = std::max(1, static_cast<int>(mLabels.size()));
    const int idx = static_cast<int>((x - mRECT.L) / mRECT.W() * static_cast<float>(count));
    return std::clamp(idx, 0, count - 1);
  }

  std::vector<const char*> mLabels;
  int mSelected = 0;
  StateFunc mIsOn;
  IndexFunc mOnSelect;
  IndexFunc mOnToggle;
};

/// Raised on/off button bound to a parameter (on = value above 0.5; works for Off/On enums and
/// for the Loudness enum, where anything but Off counts as on).
class ToggleButtonControl final : public IControl
{
public:
  ToggleButtonControl(const IRECT& bounds, int paramIdx, const char* label, const char* tooltip,
                      std::function<void()> onChange = nullptr)
  : IControl(bounds, paramIdx)
  , mLabel(label)
  , mOnChange(std::move(onChange))
  {
    SetTooltip(tooltip);
  }

  void Draw(IGraphics& g) override
  {
    const bool on = IsOn();
    DrawRaisedButton(g, mRECT, on, 6.f);
    g.DrawText(IText(13, on ? IColor(255, 0xFF, 0xFF, 0xFF) : rvrse::gui::kColorTextPrimary, "Roboto-Bold",
                     EAlign::Center, EVAlign::Middle), mLabel.c_str(), mRECT);
  }

  void OnMouseDown(float x, float y, const IMouseMod& mod) override
  {
    (void) x;
    (void) y;
    (void) mod;
    const IParam* pParam = GetParam();
    if (!pParam)
      return;
    const int paramIdx = GetParamIdx();
    auto* pDelegate = GetDelegate();
    pDelegate->BeginInformHostOfParamChangeFromUI(paramIdx);
    SetValueFromUserInput(pParam->ToNormalized(IsOn() ? 0.0 : 1.0));
    pDelegate->EndInformHostOfParamChangeFromUI(paramIdx);
    SetDirty(false);
    if (mOnChange)
      mOnChange();
  }

private:
  bool IsOn() const
  {
    const IParam* pParam = GetParam();
    return pParam && pParam->Value() > 0.5;
  }

  std::string mLabel;
  std::function<void()> mOnChange;
};

/// Raised push button that runs an action on click.
class ActionButtonControl final : public IControl
{
public:
  ActionButtonControl(const IRECT& bounds, const char* label, const char* tooltip,
                      std::function<void(IControl*)> action)
  : IControl(bounds)
  , mLabel(label)
  , mAction(std::move(action))
  {
    SetTooltip(tooltip);
  }

  void Draw(IGraphics& g) override
  {
    DrawRaisedButton(g, mRECT, mPressed, 6.f);
    g.DrawText(IText(13, mPressed ? IColor(255, 0xFF, 0xFF, 0xFF) : rvrse::gui::kColorTextPrimary, "Roboto-Bold",
                     EAlign::Center, EVAlign::Middle), mLabel.c_str(), mRECT);
  }

  void OnMouseDown(float x, float y, const IMouseMod& mod) override
  {
    (void) x;
    (void) y;
    (void) mod;
    mPressed = true;
    SetDirty(false);
  }

  void OnMouseUp(float x, float y, const IMouseMod& mod) override
  {
    (void) mod;
    mPressed = false;
    SetDirty(false);
    if (mRECT.Contains(x, y) && mAction)
      mAction(this);
  }

private:
  std::string mLabel;
  std::function<void(IControl*)> mAction;
  bool mPressed = false;
};

/// Check box "follow the DAW tempo": checked = Manual BPM is 0 (host tempo), unchecked = typed BPM.
class BpmSyncControl final : public IControl
{
public:
  BpmSyncControl(const IRECT& bounds, int paramIdx)
  : IControl(bounds, paramIdx)
  {
    SetTooltip("Checked: the speed follows the DAW tempo. Unchecked: type your own BPM in the box on the left.");
  }

  void Draw(IGraphics& g) override
  {
    const IRECT box = mRECT.GetCentredInside(20.f, 20.f);
    g.FillRoundRect(IColor(255, 0x25, 0x2C, 0x45), box, 4.f);
    g.DrawRoundRect(rvrse::gui::kColorGold, box, 4.f, nullptr, 1.5f);
    if (IsHostSync())
    {
      g.DrawLine(rvrse::gui::kColorGold, box.L + 4.5f, box.MH() + 0.5f, box.MW() - 1.f, box.B - 5.f, nullptr, 2.f);
      g.DrawLine(rvrse::gui::kColorGold, box.MW() - 1.f, box.B - 5.f, box.R - 4.f, box.T + 5.f, nullptr, 2.f);
    }
  }

  void OnMouseDown(float x, float y, const IMouseMod& mod) override
  {
    (void) x;
    (void) y;
    (void) mod;
    const IParam* pParam = GetParam();
    if (!pParam)
      return;
    const int paramIdx = GetParamIdx();
    auto* pDelegate = GetDelegate();
    const double next = IsHostSync() ? 120.0 : 0.0;
    pDelegate->BeginInformHostOfParamChangeFromUI(paramIdx);
    SetValueFromUserInput(pParam->ToNormalized(next));
    pDelegate->EndInformHostOfParamChangeFromUI(paramIdx);
    // Keep the BPM number box (same parameter) in step with the check box.
    if (IControl* pBox = GetUI()->GetControlWithTag(kCtrlTagManualBpm))
      pBox->SetValueFromDelegate(pParam->ToNormalized(next));
    SetDirty(false);
  }

private:
  bool IsHostSync() const
  {
    const IParam* pParam = GetParam();
    return !pParam || pParam->Value() < 0.5;
  }
};

/// Footer logo: orange RBR badge (Red Beard Riser) and a graphite headphones icon.
class FooterLogoControl final : public IControl
{
public:
  explicit FooterLogoControl(const IRECT& bounds)
  : IControl(bounds)
  {
    SetTooltip("Red Beard Riser");
  }

  void Draw(IGraphics& g) override
  {
    const IRECT badge = IRECT(mRECT.L, mRECT.MH() - 15.f, mRECT.L + 54.f, mRECT.MH() + 15.f);
    DrawRaisedButton(g, badge, true, 7.f);
    g.DrawText(IText(17, IColor(255, 0xFF, 0xFF, 0xFF), "Roboto-Bold", EAlign::Center, EVAlign::Middle),
               "RBR", badge);

    const IColor graphite(255, 0x3A, 0x41, 0x52);
    const float cx = badge.R + 34.f;
    const float cy = mRECT.MH() + 3.f;
    const float r = 12.f;
    g.DrawArc(graphite, cx, cy, r, -90.f, 90.f, nullptr, 3.f);
    g.FillRoundRect(graphite, IRECT(cx - r - 4.f, cy - 1.f, cx - r + 3.f, cy + 10.f), 3.f);
    g.FillRoundRect(graphite, IRECT(cx + r - 3.f, cy - 1.f, cx + r + 4.f, cy + 10.f), 3.f);
  }
};

class ReleaseKnobControl final : public SilverKnobControl
{
public:
  using CommitFunction = std::function<void(double)>;

  ReleaseKnobControl(const IRECT& bounds,
                     int paramIdx,
                     const IVStyle& style,
                     CommitFunction commitFunction)
  : SilverKnobControl(bounds, paramIdx, "RELEASE", style, false)
  , mCommitFunction(std::move(commitFunction))
  {
    SetTooltip("Riser Release");
  }

  void OnMouseDrag(float x, float y, float dX, float dY, const IMouseMod& mod) override
  {
    const double gearing = IsFineControl(mod, false) ? mGearing * 10.0 : mGearing;
    const IRECT dragBounds = GetKnobDragBounds();

    if (mDirection == EDirection::Vertical)
      mMouseDragValue += static_cast<double>(dY / static_cast<double>(dragBounds.T - dragBounds.B) / gearing);
    else
      mMouseDragValue += static_cast<double>(dX / static_cast<double>(dragBounds.R - dragBounds.L) / gearing);

    mMouseDragValue = Clip(mMouseDragValue, 0.0, 1.0);
    double value = mMouseDragValue;
    if (const IParam* pParam = GetParam(); pParam && pParam->GetStepped() && pParam->GetStep() > 0.0)
      value = pParam->ConstrainNormalized(value);

    SetValue(value);
    SetDirty(false);
  }

  void OnMouseUp(float x, float y, const IMouseMod& mod) override
  {
    const double releaseMs = GetParam()->FromNormalized(GetValue());
    IKnobControlBase::OnMouseUp(x, y, mod);
    Commit(releaseMs);
  }

  void OnMouseDblClick(float x, float y, const IMouseMod& mod) override
  {
    (void) x;
    (void) y;
    (void) mod;
    Commit(GetParam()->GetDefault());
  }

  void OnMouseWheel(float x, float y, const IMouseMod& mod, float delta) override
  {
    (void) x;
    (void) y;
    (void) mod;
    if (delta == 0.0f)
      return;

    const double releaseMs = std::clamp(
      GetParam()->Value() + (delta > 0.0f ? GetParam()->GetStep() : -GetParam()->GetStep()),
      GetParam()->GetMin(), GetParam()->GetMax()
    );
    Commit(releaseMs);
  }

  void Draw(IGraphics& g) override
  {
    IVKnobControl::Draw(g);

    const IText endpointText(
      9, rvrse::gui::kColorTextSecondary.WithOpacity(0.7f),
      "Roboto-Regular", EAlign::Center, EVAlign::Middle
    );
    const IRECT endpoints = mRECT.GetFromBottom(12.0f);
    g.DrawText(endpointText, "0", endpoints.GetFromLeft(14.0f));
    g.DrawText(endpointText, "500", endpoints.GetFromRight(22.0f));

    if (mLimited)
    {
      const IRECT icon = mRECT.GetFromTRHC(13.0f, 13.0f).GetTranslated(-2.0f, 2.0f);
      g.FillCircle(rvrse::gui::kColorSteel, icon.MW(), icon.MH(), 6.0f);
      const IText iconText(
        9, rvrse::gui::kColorDark, "Roboto-Bold", EAlign::Center, EVAlign::Middle
      );
      g.DrawText(iconText, "!", icon);
    }
  }

  void SetLimited(bool limited, int effectiveReleaseFrames, double sampleRate)
  {
    const int displayedEffectiveReleaseMs = limited && sampleRate > 0.0
      ? static_cast<int>(std::lround(rvrse::FramesToTrimMs(effectiveReleaseFrames, sampleRate)))
      : -1;

    if (mLimited == limited && mDisplayedEffectiveReleaseMs == displayedEffectiveReleaseMs)
      return;

    mLimited = limited;
    mDisplayedEffectiveReleaseMs = displayedEffectiveReleaseMs;
    if (displayedEffectiveReleaseMs >= 0)
    {
      mTooltip.SetFormatted(
        96, "Limited to %d ms by current Riser Length and tempo", displayedEffectiveReleaseMs
      );
      SetTooltip(mTooltip.Get());
    }
    else
    {
      SetTooltip("Riser Release");
    }
    SetDirty(false);
  }

private:
  void Commit(double releaseMs)
  {
    SetValue(GetParam()->ToNormalized(releaseMs));
    SetDirty(false);
    if (mCommitFunction)
      mCommitFunction(releaseMs);
  }

  CommitFunction mCommitFunction;
  WDL_String mTooltip;
  bool mLimited = false;
  int mDisplayedEffectiveReleaseMs = -1;
};
#endif

RVRSE::RVRSE(const InstanceInfo& info)
: iplug::Plugin(info, MakeConfig(kNumParams, kNumPresets))
{
  GetParam(kParamMasterVol)->InitDouble("Master Volume", 100., 0., 100.0, 0.01, "%");
  GetParam(kParamStutterRate)->InitDouble("Stutter Rate",
    rvrse::kStutterRateDefaultHz, rvrse::kStutterRateMinHz, rvrse::kStutterRateMaxHz, 0.1, "Hz");
  GetParam(kParamStutterDepth)->InitDouble("Stutter Depth",
    rvrse::kStutterDepthDefault / 100.0, 0., 1.0, 0.01, "");
  GetParam(kParamLush)->InitDouble("Lush",
    rvrse::kLushDefault, 0., 100.0, 0.1, "%");
  // First 7 entries are beats (unchanged, so saved projects keep their value); the last 3
  // are bars and follow the host time signature (e.g. "2 bars" in 3/4 = 6 beats).
  GetParam(kParamRiserLength)->InitEnum("Riser Length", rvrse::kRiserLengthDefault, {
    "1/4", "1/2", "1", "2", "4", "8", "16", "1 bar", "2 bars", "4 bars"
  });
  GetParam(kParamFadeIn)->InitDouble("Fade In",
    rvrse::kFadeInDefault, 0., 100.0, 0.1, "%");
  GetParam(kParamRiserVolume)->InitDouble("Riser Volume",
    rvrse::kRiserVolumeDefault, rvrse::kVolumeMinDb, rvrse::kVolumeMaxDb, 0.1, "dB");
  GetParam(kParamHitVolume)->InitDouble("Hit Volume",
    rvrse::kHitVolumeDefault, rvrse::kVolumeMinDb, rvrse::kVolumeMaxDb, 0.1, "dB");
  GetParam(kParamDebugStage)->InitEnum("Debug Stage", rvrse::kDebugNormal, {
    "Normal", "Reverbed", "Reversed", "Riser Only"
  });
  GetParam(kParamStretchQuality)->InitEnum("Stretch Quality", rvrse::kStretchQualityDefault, {
    "High", "Low"
  });
  GetParam(kParamTrimStartMs)->InitDouble("Trim Start",
    0.0, 0.0, rvrse::kTrimMaxMs, 1.0, "ms", IParam::kFlagCannotAutomate, "",
    IParam::ShapeLinear(), IParam::kUnitMilliseconds);
  GetParam(kParamTrimEndMs)->InitDouble("Trim End",
    0.0, 0.0, rvrse::kTrimMaxMs, 1.0, "ms", IParam::kFlagCannotAutomate, "",
    IParam::ShapeLinear(), IParam::kUnitMilliseconds);
  GetParam(kParamRiserReleaseMs)->InitDouble("Riser Release",
    rvrse::kRiserReleaseDefaultMs,
    rvrse::kRiserReleaseMinMs,
    rvrse::kRiserReleaseMaxMs,
    rvrse::kRiserReleaseStepMs,
    "ms", 0, "",
    IParam::ShapeLinear(), IParam::kUnitMilliseconds);
  mLastRiserReleaseMs = rvrse::kRiserReleaseDefaultMs;

  // --- Shape / character parameters (appended after v1.1.0) ---
  GetParam(kParamReverbCharacter)->InitEnum("Reverb Character", rvrse::kReverbCharacterDefault, {
    "Matrix", "Room", "Hall", "Plate"
  });
  GetParam(kParamTensionTarget)->InitEnum("Tension Target", rvrse::kTensionTargetDefault, {
    "Off", "Volume", "Filter", "Pan"
  });
  GetParam(kParamTensionRate)->InitEnum("Tension Rate", rvrse::kTensionRateDefault, {
    rvrse::kTensionRateLabels[0], rvrse::kTensionRateLabels[1],
    rvrse::kTensionRateLabels[2], rvrse::kTensionRateLabels[3]
  });
  GetParam(kParamTensionDepth)->InitDouble("Tension Depth",
    rvrse::kTensionDepthDefault, 0., 100.0, 0.1, "%");
  GetParam(kParamGateRegion)->InitEnum("Gate Region", rvrse::kGateRegionDefault, {
    "Off", "Last beat", "Last 2 beats", "Last bar"
  });
  GetParam(kParamGateRate)->InitEnum("Gate Rate", rvrse::kGateRateDefault, {
    rvrse::kGateRateLabels[0], rvrse::kGateRateLabels[1], rvrse::kGateRateLabels[2]
  });
  GetParam(kParamPostTail)->InitEnum("Post Tail", 0, { "Off", "On" });
  GetParam(kParamLoudness)->InitEnum("Loudness", rvrse::kLoudnessModeDefault, {
    "Off", "Auto", "Locked"
  });
  // Preset selector: applying one only changes other parameters (see ApplyPreset),
  // so it is excluded from host automation.
  GetParam(kParamPreset)->InitEnum("Preset", 0, rvrse::kNumPresetEntries, "",
    IParam::kFlagCannotAutomate);
  // Manual BPM override: 0 = follow the host tempo, otherwise 20–300 BPM.
  GetParam(kParamManualBpm)->InitDouble("Manual BPM", 0.0, 0.0, rvrse::kManualBpmMax, 1.0, "BPM");

  // --- Red Beard Riser additions (appended; state chunk v4) ---
  GetParam(kParamRiserOn)->InitEnum("Riser On", 1, { "Off", "On" });
  GetParam(kParamNoiseOn)->InitEnum("Noise On", 0, { "Off", "On" });
  GetParam(kParamFxOn)->InitEnum("FX On", 1, { "Off", "On" });

  GetParam(kParamRevDecay)->InitDouble("Reverb Decay", 100.0, 0.0, 100.0, 0.1, "%");
  GetParam(kParamRevPreDelay)->InitDouble("Reverb Pre-delay", 0.0, 0.0, rvrse::kReverbPreDelayMaxMs, 1.0, "ms");
  GetParam(kParamRevLowCut)->InitDouble("Reverb Low Cut", 20.0, 20.0, 1000.0, 1.0, "Hz",
    0, "", IParam::ShapeExp());
  GetParam(kParamRevHighCut)->InitDouble("Reverb High Cut", 20000.0, 1000.0, 20000.0, 1.0, "Hz",
    0, "", IParam::ShapeExp());
  GetParam(kParamRevMix)->InitDouble("Reverb Mix", 100.0, 0.0, 100.0, 0.1, "%");

  GetParam(kParamDelayType)->InitEnum("Delay Type", rvrse::kDelayTypeDefault, {
    rvrse::kDelayTypeLabels[0], rvrse::kDelayTypeLabels[1], rvrse::kDelayTypeLabels[2]
  });
  GetParam(kParamDelayNote)->InitEnum("Delay Time (note)", rvrse::kDelayNoteDefault, {
    "1/2", "1/2T", "1/2D", "1/4", "1/4T", "1/4D", "1/8", "1/8T", "1/8D",
    "1/16", "1/16T", "1/16D", "1/32", "1/32T", "1/32D"
  });
  GetParam(kParamDelayMs)->InitDouble("Delay Time (ms)", rvrse::kDelayDefaultMs,
    rvrse::kDelayMinMs, rvrse::kDelayMaxMs, 1.0, "ms", 0, "", IParam::ShapeExp());
  GetParam(kParamDelaySync)->InitEnum("Delay Sync", 1, { "Off", "On" });
  GetParam(kParamDelayFeedback)->InitDouble("Delay Feedback", 35.0, 0.0, 92.0, 0.1, "%");
  GetParam(kParamDelayLowCut)->InitDouble("Delay Low Cut", 20.0, 20.0, 2000.0, 1.0, "Hz",
    0, "", IParam::ShapeExp());
  GetParam(kParamDelayHighCut)->InitDouble("Delay High Cut", 20000.0, 1000.0, 20000.0, 1.0, "Hz",
    0, "", IParam::ShapeExp());
  GetParam(kParamDelayMix)->InitDouble("Delay Mix", 0.0, 0.0, 100.0, 0.1, "%");

  GetParam(kParamLfoShape)->InitEnum("LFO Shape", rvrse::kLfoShapeDefault, {
    rvrse::kLfoShapeLabels[0], rvrse::kLfoShapeLabels[1], rvrse::kLfoShapeLabels[2],
    rvrse::kLfoShapeLabels[3], rvrse::kLfoShapeLabels[4], rvrse::kLfoShapeLabels[5]
  });
  GetParam(kParamLfoFilterType)->InitEnum("LFO Filter Type", 0, { "LP", "BP", "HP" });
  GetParam(kParamFxApplyRiser)->InitEnum("FX Apply Riser", 1, { "Off", "On" });
  GetParam(kParamFxApplyNoise)->InitEnum("FX Apply Noise", 1, { "Off", "On" });

  GetParam(kParamNoiseType)->InitEnum("Noise Type", rvrse::kNoiseWhite, {
    "White", "Pink", "Brown", "Blue", "Dust", "Crackle", "Wind", "My noise"
  });
  GetParam(kParamNoiseFilterType)->InitEnum("Noise Filter", 0, { "LP", "BP", "HP" });
  GetParam(kParamNoiseStartHz)->InitDouble("Noise Start Cutoff", rvrse::kNoiseStartHzDefault,
    rvrse::kNoiseMinHz, rvrse::kNoiseMaxHz, 1.0, "Hz", 0, "", IParam::ShapeExp());
  GetParam(kParamNoiseEndHz)->InitDouble("Noise End Cutoff", rvrse::kNoiseEndHzDefault,
    rvrse::kNoiseMinHz, rvrse::kNoiseMaxHz, 1.0, "Hz", 0, "", IParam::ShapeExp());
  GetParam(kParamNoiseResonance)->InitDouble("Noise Resonance", 40.0, 0.0, 100.0, 0.1, "%");
  GetParam(kParamNoiseSlope)->InitEnum("Noise Slope", rvrse::kNoiseSlopeDefault, { "12 dB", "24 dB" });
  GetParam(kParamNoiseDrive)->InitDouble("Noise Drive", 15.0, 0.0, 100.0, 0.1, "%");
  GetParam(kParamNoiseCurve)->InitEnum("Noise Curve", rvrse::kNoiseCurveDefault, {
    "Linear", "Slow", "Fast", "S-curve", "Late"
  });
  GetParam(kParamNoiseLength)->InitEnum("Noise Length", rvrse::kNoiseLengthDefault, {
    "1 bar", "2 bars", "3 bars", "4 bars", "6 bars", "8 bars", "12 bars", "16 bars"
  });
  GetParam(kParamNoiseVolume)->InitDouble("Noise Volume", -6.0,
    rvrse::kNoiseVolumeMinDb, rvrse::kNoiseVolumeMaxDb, 0.1, "dB");
  GetParam(kParamNoiseGrow)->InitDouble("Noise Grow", 60.0, 0.0, 100.0, 0.1, "%");
  GetParam(kParamNoiseWobble)->InitDouble("Noise Wobble", 0.0, 0.0, 100.0, 0.1, "%");
  GetParam(kParamNoiseMotion)->InitDouble("Noise Motion", 30.0, 0.0, 100.0, 0.1, "%");
  GetParam(kParamNoiseFxReverb)->InitEnum("Noise FX Reverb", 0, { "Off", "On" });
  GetParam(kParamNoiseFxDelay)->InitEnum("Noise FX Delay", 0, { "Off", "On" });

  GetParam(kParamHitSource)->InitEnum("Hit Source", rvrse::kHitSample, {
    "Sample", "Noise", "Both"
  });
  GetParam(kParamNHitAttack)->InitDouble("Noise Hit Attack", 10.0, 0.0, 100.0, 0.1, "%");
  GetParam(kParamNHitSub)->InitDouble("Noise Hit Sub", 50.0, 0.0, 100.0, 0.1, "%");
  GetParam(kParamNHitSubPitch)->InitDouble("Noise Hit Sub Pitch", rvrse::kNoiseHitSubPitchDefaultHz,
    rvrse::kNoiseHitSubPitchMinHz, rvrse::kNoiseHitSubPitchMaxHz, 1.0, "Hz");
  GetParam(kParamNHitShape)->InitEnum("Noise Hit Shape", 0, {
    "Boom", "Snap", "Crash", "Swell", "Gated"
  });
  GetParam(kParamNHitDecay)->InitEnum("Noise Hit Decay", rvrse::kNoiseHitDecayDefault, {
    "1/16", "1/8", "1/4", "1/2", "1"
  });
  for (int presetIdx = 0; presetIdx < rvrse::kNumPresetEntries; ++presetIdx)
  {
    const std::string presetName = rvrse::GetPresetDisplayName(presetIdx);
    GetParam(kParamPreset)->SetDisplayText(static_cast<double>(presetIdx), presetName.c_str());
  }

#if IPLUG_EDITOR
  mMakeGraphicsFunc = [&]() {
    return MakeGraphics(*this, PLUG_WIDTH, PLUG_HEIGHT, PLUG_FPS);
  };
  
  mLayoutFunc = [&](IGraphics* pGraphics) {
    using namespace rvrse::gui;
    const IRECT b = pGraphics->GetBounds();
    const float w = b.W();
    const float h = b.H();

    // ── Scale layout proportions relative to the default window size ───
    const float scaleY = h / static_cast<float>(PLUG_HEIGHT);
    const float gap      = kZoneGap;
    // Header and footer never shrink below their design size
    const float headerH  = std::max(kHeaderHeight, kHeaderHeight * scaleY);
    const float footerH  = std::max(kFooterHeight, kFooterHeight * scaleY);
    // Panels need a minimum height for their fixed-layout knobs/labels
    // (real-time knobs, offline knobs and the SHAPE section below them)
    constexpr float kMinPanelH = 470.f;
    // At or above default size: waveform scales proportionally.
    // When shrinking: waveform absorbs squeeze to protect panels.
    const float fixedH   = headerH + footerH + gap * 4.f;
    const float proportionalWaveH = kWaveformHeight * scaleY;
    const float maxWaveH = h - fixedH - kMinPanelH;       // what's left after panels get their min
    const float waveH    = std::max(40.f, std::min(proportionalWaveH, maxWaveH));

    // ── Zone rects ─────────────────────────────────────────────────────
    const IRECT headerRect   = b.GetFromTop(headerH);
    const IRECT footerRect   = b.GetFromBottom(footerH);
    const IRECT waveformRect = IRECT(b.L + gap, headerRect.B + gap,
                                     b.R - gap, headerRect.B + gap + waveH);
    const float panelTop    = waveformRect.B + gap;
    const float panelBottom = footerRect.T - gap;
    const float panelMid    = b.L + gap + (w - 2.f * gap) * kRiserPanelPct;
    (void) panelMid;
    // One main panel; the RISER and TAIL pages share it (page tabs at its top left).
    const IRECT riserRect   = IRECT(b.L + gap, panelTop, b.R - gap, panelBottom);
    const IRECT hitRect     = riserRect;
    const auto waveformDisplayBounds = [](const IRECT& rect) {
      return rect.GetPadded(-6.f);
    };
    // ── Layout table: every control gets a rectangle, a page and (NOISE page) a mode ──────────
    // page: -1 = always visible, 0 = RISER, 1 = TAIL, 2 = NOISE, 3 = FX, 99 = never shown.
    // mode: -1 = both, 0 = noise riser, 1 = noise hit (NOISE page only).
    constexpr int kPageRiser = 0, kPageTail = 1, kPageNoise = 2, kPageFx = 3, kPageNever = 99;
    std::array<IRECT, kNumCtrlTags> R {};
    std::array<bool, kNumCtrlTags> hasRect {};
    mUiPage.fill(-1);
    mUiMode.fill(-1);
    const auto setRect = [&](int tag, const IRECT& r, int page = -1, int mode = -1) {
      const size_t i = static_cast<size_t>(tag);
      R[i] = r;
      hasRect[i] = true;
      mUiPage[i] = page;
      mUiMode[i] = mode;
    };
    // n cells in a row, each w × h, centred in its slot
    const auto cellOf = [](const IRECT& row, int i, int n, float w, float h) {
      return row.GetGridCell(i, 1, n).GetCentredInside(w, h);
    };
    // card-relative rectangle (left/top offsets, right/bottom offsets measured from the card edges)
    const auto inCard = [](const IRECT& c, float l, float t, float r, float bt) {
      return IRECT(c.L + l, c.T + t, c.R - r, c.T + bt);
    };

    // Header: [PRESET] [Play] [Load] sample name / BPM ........ [BPM box] [DAW sync] [Export]
    {
      const float hT = headerRect.T;
      const float hB = headerRect.B;
      const IRECT bpmSyncRect = IRECT(headerRect.R - 46.f - 32.f, hT + 20.f, headerRect.R - 46.f - 8.f, hT + 44.f);
      const IRECT bpmBoxRect = IRECT(bpmSyncRect.L - 98.f, hT + 16.f, bpmSyncRect.L - 8.f, hT + 48.f);
      setRect(kCtrlTagHeaderPanel, headerRect);
      setRect(kCtrlTagWaveformPanel, waveformRect);
      setRect(kCtrlTagWaveformDisplay, waveformDisplayBounds(waveformRect));
      setRect(kCtrlTagRiserPanel, riserRect);
      setRect(kCtrlTagHitPanel, hitRect, kPageNever);
      setRect(kCtrlTagFooterPanel, footerRect);
      setRect(kCtrlTagLogo, footerRect.GetPadded(-10.f).GetFromLeft(130.f));
      setRect(kCtrlTagDropOverlay, b);
      setRect(kCtrlTagTitle, IRECT(0.f, 0.f, 1.f, 1.f));
      setRect(kCtrlTagPreset, IRECT(headerRect.L + 12.f, hT + 14.f, headerRect.L + 272.f, hB - 14.f));
      setRect(kCtrlTagPreviewPlay, IRECT(headerRect.L + 282.f, hT + 15.f, headerRect.L + 316.f, hT + 49.f));
      setRect(kCtrlTagLoadButton, IRECT(headerRect.L + 324.f, hT + 15.f, headerRect.L + 358.f, hT + 49.f));
      setRect(kCtrlTagPreviewStop, IRECT(0.f, 0.f, 1.f, 1.f), kPageNever);
      setRect(kCtrlTagPreviewTransportBg, IRECT(0.f, 0.f, 1.f, 1.f), kPageNever);
      setRect(kCtrlTagSampleName, IRECT(headerRect.L + 372.f, hT + 8.f, headerRect.L + 620.f, hT + 34.f));
      setRect(kCtrlTagBPMDisplay, IRECT(headerRect.L + 372.f, hT + 34.f, headerRect.L + 620.f, hT + 56.f));
      setRect(kCtrlTagExportStatus, IRECT(bpmBoxRect.L - 250.f, hT + 22.f, bpmBoxRect.L - 8.f, hT + 42.f));
      setRect(kCtrlTagManualBpm, bpmBoxRect);
      setRect(kCtrlTagBpmSync, bpmSyncRect);
      setRect(kCtrlTagExportButton, IRECT(headerRect.R - 46.f, hT + 15.f, headerRect.R - 12.f, hT + 49.f));
    }

    // Main panel: page tabs on top, card blocks below
    const IRECT inner = riserRect.GetPadded(-10.f);
    const IRECT content = inner.GetReducedFromTop(54.f);
    const IRECT leftCol = content.GetFromLeft(content.W() * 0.5f - 5.f);
    const IRECT rightCol = content.GetFromRight(content.W() * 0.5f - 5.f);
    setRect(kCtrlTagPageTabs, inner.GetFromTop(42.f).GetCentredInside(std::min(640.f, inner.W()), 42.f));

    // ── RISER page ──
    {
      const IRECT card = leftCol.GetFromTop(232.f);
      setRect(kCtrlTagCardRiser, card, kPageRiser);
      setRect(kCtrlTagRiserSectionLabel, card.GetFromTop(30.f), kPageRiser);
      const IRECT row = card.GetReducedFromTop(30.f).GetFromTop(150.f);
      setRect(kCtrlTagStutterRate, cellOf(row, 0, 3, 130.f, 150.f), kPageRiser);
      setRect(kCtrlTagStutterDepth, cellOf(row, 1, 3, 130.f, 150.f), kPageRiser);
      setRect(kCtrlTagRiserVolume, cellOf(row, 2, 3, 130.f, 150.f), kPageRiser);
      setRect(kCtrlTagAutoGain, card.GetFromBottom(40.f).GetCentredInside(150.f, 28.f), kPageRiser);

      const IRECT sound = leftCol.GetReducedFromTop(240.f).GetFromTop(184.f);
      setRect(kCtrlTagCardSound, sound, kPageRiser);
      setRect(kCtrlTagOfflineSectionLabel, sound.GetFromTop(30.f), kPageRiser);
      const IRECT soundRow = sound.GetReducedFromTop(34.f).GetFromTop(136.f);
      setRect(kCtrlTagLush, cellOf(soundRow, 0, 4, 96.f, 120.f), kPageRiser);
      setRect(kCtrlTagRiserLength, cellOf(soundRow, 1, 4, 96.f, 120.f), kPageRiser);
      setRect(kCtrlTagFadeIn, cellOf(soundRow, 2, 4, 96.f, 120.f), kPageRiser);
      setRect(kCtrlTagRiserRelease, cellOf(soundRow, 3, 4, 96.f, 120.f), kPageRiser);

      const IRECT rev = rightCol.GetFromTop(190.f);
      setRect(kCtrlTagCardReverb, rev, kPageRiser);
      setRect(kCtrlTagShapeSectionLabel, rev.GetFromTop(30.f), kPageRiser);
      setRect(kCtrlTagCharacter, inCard(rev, 12.f, 34.f, 12.f, 74.f), kPageRiser);
      const IRECT revRow = inCard(rev, 6.f, 80.f, 6.f, 184.f);
      setRect(kCtrlTagRevDecay, cellOf(revRow, 0, 5, 84.f, 100.f), kPageRiser);
      setRect(kCtrlTagRevPreDelay, cellOf(revRow, 1, 5, 84.f, 100.f), kPageRiser);
      setRect(kCtrlTagRevLowCut, cellOf(revRow, 2, 5, 84.f, 100.f), kPageRiser);
      setRect(kCtrlTagRevHighCut, cellOf(revRow, 3, 5, 84.f, 100.f), kPageRiser);
      setRect(kCtrlTagRevMix, cellOf(revRow, 4, 5, 84.f, 100.f), kPageRiser);

      const IRECT del = rightCol.GetReducedFromTop(198.f).GetFromTop(190.f);
      setRect(kCtrlTagCardDelay, del, kPageRiser);
      setRect(kCtrlTagDelayLabel, del.GetFromTop(30.f), kPageRiser);
      const IRECT typeRect = IRECT(del.L + 12.f, del.T + 34.f, del.L + 12.f + (del.W() - 24.f) * 0.66f, del.T + 74.f);
      setRect(kCtrlTagDelayType, typeRect, kPageRiser);
      setRect(kCtrlTagDelaySync, IRECT(typeRect.R + 12.f, del.T + 40.f, del.R - 12.f, del.T + 68.f), kPageRiser);
      const IRECT delRow = inCard(del, 6.f, 80.f, 6.f, 184.f);
      setRect(kCtrlTagDelayNote, cellOf(delRow, 0, 5, 84.f, 100.f), kPageRiser);
      setRect(kCtrlTagDelayMs, cellOf(delRow, 0, 5, 84.f, 100.f), kPageRiser);
      setRect(kCtrlTagDelayFeedback, cellOf(delRow, 1, 5, 84.f, 100.f), kPageRiser);
      setRect(kCtrlTagDelayLowCut, cellOf(delRow, 2, 5, 84.f, 100.f), kPageRiser);
      setRect(kCtrlTagDelayHighCut, cellOf(delRow, 3, 5, 84.f, 100.f), kPageRiser);
      setRect(kCtrlTagDelayMix, cellOf(delRow, 4, 5, 84.f, 100.f), kPageRiser);
    }

    // ── TAIL page ──
    {
      const IRECT card = content.GetFromTop(340.f);
      setRect(kCtrlTagCardTail, card, kPageTail);
      setRect(kCtrlTagHitSectionLabel, card.GetFromTop(30.f), kPageTail);
      const IRECT body = card.GetReducedFromTop(36.f);
      setRect(kCtrlTagHitVolume, body.GetFromLeft(200.f).GetFromTop(150.f).GetCentredInside(130.f, 150.f), kPageTail);
      setRect(kCtrlTagPostTail, body.GetFromLeft(200.f).GetReducedFromTop(170.f).GetFromTop(60.f).GetCentredInside(80.f, 60.f), kPageTail);
      setRect(kCtrlTagHitPreview, body.GetReducedFromLeft(210.f).GetReducedFromRight(10.f).GetFromTop(290.f), kPageTail);
    }

    // ── NOISE page ──
    {
      const IRECT src = IRECT(content.L, content.T, content.R, content.T + 56.f);
      setRect(kCtrlTagCardNoiseSource, src, kPageNoise);
      setRect(kCtrlTagNoiseType, IRECT(src.L + 12.f, src.T + 10.f, src.L + 272.f, src.T + 46.f), kPageNoise);
      setRect(kCtrlTagNoiseLoad, IRECT(src.L + 282.f, src.T + 10.f, src.L + 422.f, src.T + 46.f), kPageNoise);
      setRect(kCtrlTagNoiseMode, IRECT(src.R - 252.f, src.T + 8.f, src.R - 12.f, src.T + 48.f), kPageNoise);

      const float top = content.T + 64.f;
      // Riser mode
      const IRECT fil = IRECT(leftCol.L, top, leftCol.R, top + 250.f);
      setRect(kCtrlTagCardNoiseFilter, fil, kPageNoise, 0);
      setRect(kCtrlTagNoiseFilterLabel, fil.GetFromTop(30.f), kPageNoise, 0);
      const IRECT filType = IRECT(fil.L + 12.f, fil.T + 34.f, fil.L + 12.f + (fil.W() - 24.f) * 0.58f, fil.T + 74.f);
      setRect(kCtrlTagNoiseFilterType, filType, kPageNoise, 0);
      setRect(kCtrlTagNoiseSlope, IRECT(filType.R + 8.f, fil.T + 34.f, fil.R - 12.f, fil.T + 74.f), kPageNoise, 0);
      const IRECT filRow = inCard(fil, 6.f, 86.f, 6.f, 246.f);
      setRect(kCtrlTagNoiseStart, cellOf(filRow, 0, 4, 100.f, 140.f), kPageNoise, 0);
      setRect(kCtrlTagNoiseEnd, cellOf(filRow, 1, 4, 100.f, 140.f), kPageNoise, 0);
      setRect(kCtrlTagNoiseRes, cellOf(filRow, 2, 4, 100.f, 140.f), kPageNoise, 0);
      setRect(kCtrlTagNoiseDrive, cellOf(filRow, 3, 4, 100.f, 140.f), kPageNoise, 0);

      const IRECT swp = IRECT(rightCol.L, top, rightCol.R, top + 250.f);
      setRect(kCtrlTagCardNoiseSweep, swp, kPageNoise, 0);
      setRect(kCtrlTagNoiseSweepLabel, swp.GetFromTop(30.f), kPageNoise, 0);
      setRect(kCtrlTagNoiseCurve, inCard(swp, 12.f, 34.f, 12.f, 74.f), kPageNoise, 0);
      setRect(kCtrlTagNoiseLength, inCard(swp, 12.f, 78.f, 12.f, 132.f), kPageNoise, 0);
      const IRECT swpRow = inCard(swp, 6.f, 138.f, 6.f, 246.f);
      setRect(kCtrlTagNoiseVolume, cellOf(swpRow, 0, 4, 90.f, 106.f), kPageNoise, 0);
      setRect(kCtrlTagNoiseGrow, cellOf(swpRow, 1, 4, 90.f, 106.f), kPageNoise, 0);
      setRect(kCtrlTagNoiseWobble, cellOf(swpRow, 2, 4, 90.f, 106.f), kPageNoise, 0);
      setRect(kCtrlTagNoiseMotion, cellOf(swpRow, 3, 4, 90.f, 106.f), kPageNoise, 0);

      const IRECT fx = IRECT(content.L, top + 258.f, content.R, top + 258.f + 78.f);
      setRect(kCtrlTagCardNoiseFx, fx, kPageNoise, 0);
      setRect(kCtrlTagNoiseFxLabel, fx.GetFromTop(30.f), kPageNoise, 0);
      const float fxX = fx.MW() - 239.f;
      setRect(kCtrlTagNoiseFxReverb, IRECT(fxX, fx.T + 38.f, fxX + 150.f, fx.T + 68.f), kPageNoise, 0);
      setRect(kCtrlTagNoiseFxDelay, IRECT(fxX + 164.f, fx.T + 38.f, fxX + 314.f, fx.T + 68.f), kPageNoise, 0);
      setRect(kCtrlTagNoiseFxFx, IRECT(fxX + 328.f, fx.T + 38.f, fxX + 478.f, fx.T + 68.f), kPageNoise, 0);

      // Hit mode
      const IRECT hit = IRECT(content.L, top, content.R, top + 330.f);
      setRect(kCtrlTagCardNoiseHit, hit, kPageNoise, 1);
      setRect(kCtrlTagNoiseHitLabel, hit.GetFromTop(30.f), kPageNoise, 1);
      setRect(kCtrlTagHitSource, IRECT(hit.L + 12.f, hit.T + 36.f, hit.MW() - 8.f, hit.T + 90.f), kPageNoise, 1);
      setRect(kCtrlTagNHitShape, IRECT(hit.MW() + 8.f, hit.T + 36.f, hit.R - 12.f, hit.T + 90.f), kPageNoise, 1);
      setRect(kCtrlTagNHitDecay, IRECT(hit.L + 12.f, hit.T + 100.f, hit.MW() - 8.f, hit.T + 154.f), kPageNoise, 1);
      const IRECT hitRow = inCard(hit, 12.f, 164.f, 12.f, 322.f);
      setRect(kCtrlTagNHitAttack, cellOf(hitRow, 0, 3, 120.f, 150.f), kPageNoise, 1);
      setRect(kCtrlTagNHitSub, cellOf(hitRow, 1, 3, 120.f, 150.f), kPageNoise, 1);
      setRect(kCtrlTagNHitPitch, cellOf(hitRow, 2, 3, 120.f, 150.f), kPageNoise, 1);
    }

    // ── FX page ──
    {
      const IRECT ten = leftCol.GetFromTop(352.f);
      setRect(kCtrlTagCardTension, ten, kPageFx);
      setRect(kCtrlTagFxTensionLabel, ten.GetFromTop(30.f), kPageFx);
      const auto tenRow = [&](int idx) {
        const float top = ten.T + 38.f + static_cast<float>(idx) * 62.f;
        return IRECT(ten.L + 12.f, top, ten.R - 12.f, top + 54.f);
      };
      setRect(kCtrlTagTensionTarget, tenRow(0), kPageFx);
      setRect(kCtrlTagLfoShape, tenRow(1), kPageFx);
      setRect(kCtrlTagTensionRate, tenRow(2), kPageFx);
      setRect(kCtrlTagLfoFilterType, tenRow(3), kPageFx);
      setRect(kCtrlTagTensionDepth, tenRow(4), kPageFx);

      const IRECT gate = rightCol.GetFromTop(178.f);
      setRect(kCtrlTagCardGate, gate, kPageFx);
      setRect(kCtrlTagFxGateLabel, gate.GetFromTop(30.f), kPageFx);
      setRect(kCtrlTagGateRegion, IRECT(gate.L + 12.f, gate.T + 38.f, gate.R - 12.f, gate.T + 92.f), kPageFx);
      setRect(kCtrlTagGateRate, IRECT(gate.L + 12.f, gate.T + 100.f, gate.R - 12.f, gate.T + 154.f), kPageFx);

      const IRECT apply = IRECT(rightCol.L, rightCol.T + 186.f, rightCol.R, rightCol.T + 186.f + 84.f);
      setRect(kCtrlTagCardFxApply, apply, kPageFx);
      setRect(kCtrlTagFxApplyLabel, apply.GetFromTop(30.f), kPageFx);
      const float applyX = apply.MW() - 157.f;
      setRect(kCtrlTagFxApplyRiser, IRECT(applyX, apply.T + 40.f, applyX + 150.f, apply.T + 70.f), kPageFx);
      setRect(kCtrlTagFxApplyNoise, IRECT(applyX + 164.f, apply.T + 40.f, applyX + 314.f, apply.T + 70.f), kPageFx);
    }

    // ── Resize path — reposition existing controls ─────────────────────
    if (pGraphics->NControls()) {
      pGraphics->GetBackgroundControl()->SetTargetAndDrawRECTs(b);
      for (int tag = 0; tag < kNumCtrlTags; ++tag)
      {
        if (!hasRect[static_cast<size_t>(tag)])
          continue;
        if (auto* pCtrl = pGraphics->GetControlWithTag(tag))
          pCtrl->SetTargetAndDrawRECTs(R[static_cast<size_t>(tag)]);
      }
      return;
    }

    // ── First-time setup ───────────────────────────────────────────────────
    pGraphics->SetLayoutOnResize(true);
    pGraphics->EnableMouseOver(true);
    pGraphics->EnableTooltips(true);
    pGraphics->EnableMouseOver(true);
    pGraphics->SetKeyHandlerFunc([pGraphics](const IKeyPress& key, bool isUp) {
      if (isUp || (key.VK != kVK_UP && key.VK != kVK_DOWN))
        return false;

      const int hoveredIdx = pGraphics->GetMouseOver();
      IControl* hovered = hoveredIdx >= 0 ? pGraphics->GetControl(hoveredIdx) : nullptr;
      if (!hovered)
        return false;

      // Containers (number box, menu) hover a child without a parameter: use the control
      // that owns the parameter and contains the child.
      IControl* target = hovered->GetParamIdx() >= 0 ? hovered : nullptr;
      for (int i = 0; !target && i < pGraphics->NControls(); ++i)
      {
        IControl* candidate = pGraphics->GetControl(i);
        if (candidate && candidate->GetParamIdx() >= 0 &&
            candidate->GetRECT().Contains(hovered->GetRECT().MW(), hovered->GetRECT().MH()))
          target = candidate;
      }

      return StepControlParam(target, key.VK == kVK_UP ? 1 : -1, key.S || key.C);
    });
    pGraphics->AttachCornerResizer(EUIResizerMode::Size, true);
    pGraphics->LoadFont("Roboto-Regular", ROBOTO_FN);
    pGraphics->LoadFont("Roboto-Bold", ROBOTO_BOLD_FN);

    // Reset waveform tracking so OnIdle re-feeds data to the new controls
    mWaveformLastRiser.reset();
    mWaveformLastCommittedHit.reset();
    mWaveformLastSourceHit.reset();
    mWaveformLastCommittedTrimStart = -1;
    mWaveformLastCommittedTrimEnd = -1;

    // Main background
    pGraphics->AttachPanelBackground(kColorDark);
    pGraphics->AttachControl(new DropBackgroundControl(b, this), kCtrlTagDropOverlay);

    // Helper: draw a filled rounded rect panel
    auto MakeRoundedPanel = [](const IRECT& bounds, const IColor& color, float radius) {
      return new ILambdaControl(bounds, [color, radius](ILambdaControl* pCaller, IGraphics& g, IRECT& r) {
        g.FillRoundRect(color, r, radius);
      }, DEFAULT_ANIMATION_DURATION, false, false);
    };

    const auto rect = [&](int tag) { return R[static_cast<size_t>(tag)]; };

    auto MakeCard = [](const IRECT& bounds) {
      return new ILambdaControl(bounds, [](ILambdaControl* pCaller, IGraphics& g, IRECT& r) {
        g.FillRoundRect(kColorCard, r, 8.f);
        g.DrawRoundRect(IColor(255, 0xC4, 0xCB, 0xD8), r, 8.f, nullptr, 1.f);
      }, DEFAULT_ANIMATION_DURATION, false, false);
    };
    auto MakeCardTitle = [](const IRECT& bounds, const char* text) {
      return new ITextControl(bounds, text,
        IText(14, kColorTextPrimary, "Roboto-Bold", EAlign::Center, EVAlign::Middle));
    };
    auto SetTip = [pGraphics](int tag, const char* text) {
      if (auto* pCtrl = pGraphics->GetControlWithTag(tag))
        pCtrl->SetTooltip(text);
    };
    const auto labelsOf = [](const char* const* arr, int n) {
      return std::vector<const char*>(arr, arr + n);
    };
    auto AddCard = [&](int cardTag, int titleTag, const char* title) {
      pGraphics->AttachControl(MakeCard(rect(cardTag)), cardTag);
      if (titleTag >= 0)
        pGraphics->AttachControl(MakeCardTitle(rect(titleTag), title), titleTag);
    };

    // Zone panels — header (navy), light waveform panel, main panel, light footer
    pGraphics->AttachControl(new IPanelControl(headerRect, kColorHeaderBg), kCtrlTagHeaderPanel);
    pGraphics->AttachControl(MakeRoundedPanel(waveformRect, kColorWaveformBg, 6.f), kCtrlTagWaveformPanel);
    pGraphics->AttachControl(new rvrse::WaveformControl(rect(kCtrlTagWaveformDisplay)), kCtrlTagWaveformDisplay);

    // Wire drag-and-drop into the waveform display — most intuitive drop target.
    if (auto* pWave = static_cast<rvrse::WaveformControl*>(pGraphics->GetControlWithTag(kCtrlTagWaveformDisplay)))
    {
      pWave->SetDropCallback([this](const char* str) {
        if (!str || str[0] == '\0') return;
        if (!rvrse::IsSupportedAudioFile(str))
        {
          ShowUnsupportedFormatError(rvrse::GetAudioFileLoadError(str).c_str());
          return;
        }
        RequestSampleLoadFromUI(str);
      });
    }
    pGraphics->AttachControl(MakeRoundedPanel(riserRect, kColorDarkGrey, 6.f), kCtrlTagRiserPanel);
    pGraphics->AttachControl(MakeRoundedPanel(hitRect, kColorDarkGrey, 6.f), kCtrlTagHitPanel);
    pGraphics->AttachControl(new IPanelControl(footerRect, kColorDark), kCtrlTagFooterPanel);
    pGraphics->AttachControl(new FooterLogoControl(rect(kCtrlTagLogo)), kCtrlTagLogo);

    // Card blocks (titles are text controls on top of the cards)
    AddCard(kCtrlTagCardRiser, kCtrlTagRiserSectionLabel, "RISER");
    AddCard(kCtrlTagCardSound, kCtrlTagOfflineSectionLabel, "RISER SOUND");
    AddCard(kCtrlTagCardReverb, kCtrlTagShapeSectionLabel, "REVERB");
    AddCard(kCtrlTagCardDelay, kCtrlTagDelayLabel, "DELAY");
    AddCard(kCtrlTagCardTail, kCtrlTagHitSectionLabel, "TAIL");
    AddCard(kCtrlTagCardNoiseSource, -1, "");
    AddCard(kCtrlTagCardNoiseFilter, kCtrlTagNoiseFilterLabel, "FILTER");
    AddCard(kCtrlTagCardNoiseSweep, kCtrlTagNoiseSweepLabel, "SWEEP");
    AddCard(kCtrlTagCardNoiseFx, kCtrlTagNoiseFxLabel, "EFFECTS");
    AddCard(kCtrlTagCardNoiseHit, kCtrlTagNoiseHitLabel, "NOISE HIT");
    AddCard(kCtrlTagCardTension, kCtrlTagFxTensionLabel, "TENSION LFO");
    AddCard(kCtrlTagCardGate, kCtrlTagFxGateLabel, "GATE");
    AddCard(kCtrlTagCardFxApply, kCtrlTagFxApplyLabel, "APPLY TO");

    // ── Styles ──────────────────────────────────────────────────────────────
    const IVStyle toggleStyle = DEFAULT_STYLE
      .WithColor(kFG, kColorDarkGrey)
      .WithColor(kBG, IColor(0, 0, 0, 0))
      .WithColor(kFR, kColorSteel)
      .WithColor(kHL, kColorSteel.WithOpacity(0.2f))
      .WithColor(kX1, kColorGold)
      .WithDrawFrame(true)
      .WithFrameThickness(1.f)
      .WithDrawShadows(false)
      .WithEmboss(true)
      .WithRoundness(0.3f)
      .WithShowLabel(true)
      .WithWidgetFrac(0.55f)
      .WithLabelText(IText(11, kColorTextPrimary, "Roboto-Regular", EAlign::Center, EVAlign::Bottom))
      .WithValueText(IText(12, kColorTextPrimary, "Roboto-Regular", EAlign::Center, EVAlign::Middle));
    // Selectors without a caption: the options fill the whole control
    const IVStyle plainTabStyle = toggleStyle.WithShowLabel(false).WithWidgetFrac(1.f);
    const IVStyle presetStyle = plainTabStyle.WithShowValue(true);

    const IColor kKnobBodyGold {255, 0x7A, 0x68, 0x28};
    const IVStyle knobStyle = DEFAULT_STYLE
      .WithColor(kFG, kKnobBodyGold)
      .WithColor(kBG, IColor(0, 0, 0, 0))
      .WithColor(kFR, IColor(255, 0x4A, 0x3A, 0x10))
      .WithColor(kX1, kColorGold)
      .WithColor(kHL, kColorGold)
      .WithColor(kPR, kColorGold)
      .WithDrawFrame(true)
      .WithFrameThickness(1.f)
      .WithDrawShadows(false)
      .WithEmboss(false)
      .WithShowLabel(true)
      .WithShowValue(true)
      .WithRoundness(1.f)
      .WithWidgetFrac(0.8f)
      .WithLabelText(IText(14, kColorTextSecondary, "Roboto-Bold", EAlign::Center, EVAlign::Bottom))
      .WithValueText(IText(14, kColorTextSecondary, "Roboto-Regular", EAlign::Center, EVAlign::Top));
    const IVStyle smallKnobStyle = knobStyle
      .WithWidgetFrac(0.74f)
      .WithLabelText(IText(11, kColorTextSecondary, "Roboto-Bold", EAlign::Center, EVAlign::Bottom))
      .WithValueText(IText(11, kColorTextSecondary, "Roboto-Regular", EAlign::Center, EVAlign::Top));

    // Small helpers to create the common control kinds
    const auto addKnob = [&](int tag, int param, const char* label, const IVStyle& style, const char* tip) {
      pGraphics->AttachControl(new SilverKnobControl(rect(tag), param, label, style, true), tag);
      SetTip(tag, tip);
    };
    const auto addTabs = [&](int tag, int param, std::vector<const char*> options, const char* label,
                             const IVStyle& style, const char* tip) {
      pGraphics->AttachControl(new WheelTabControl(rect(tag), param, std::move(options), label, style,
        EVShape::Rectangle, EDirection::Horizontal), tag);
      SetTip(tag, tip);
    };
    const auto addToggle = [&](int tag, int param, const char* label, const char* tip,
                               std::function<void()> onChange = nullptr) {
      pGraphics->AttachControl(new ToggleButtonControl(rect(tag), param, label, tip, std::move(onChange)), tag);
    };

    // ── Header contents ────────────────────────────────────────────────────────
    pGraphics->AttachControl(new ITextControl(rect(kCtrlTagTitle), "",
      IText(12, kColorGold, "Roboto-Bold", EAlign::Near, EVAlign::Middle)), kCtrlTagTitle);

    pGraphics->AttachControl(new WheelMenuControl(rect(kCtrlTagPreset), kParamPreset,
      "PRESET", presetStyle), kCtrlTagPreset);
    SetTip(kCtrlTagPreset, "Presets: click to choose, mouse wheel or Up/Down arrows to step");

    pGraphics->AttachControl(new IconButtonControl(
      rect(kCtrlTagPreviewPlay), IconButtonControl::EIcon::Play, kColorGold,
      [this](IControl* pCaller) {
        mPreviewCommandQueue.Push({PreviewCommand::EType::Play, rvrse::PREVIEW_TRIGGER_NOTE, rvrse::PREVIEW_TRIGGER_VELOCITY});
        DefaultClickActionFunc(pCaller);
      }), kCtrlTagPreviewPlay);
    pGraphics->GetControlWithTag(kCtrlTagPreviewPlay)->SetDisabled(true);
    SetTip(kCtrlTagPreviewPlay, "Play the riser and the hit (Space)");

    pGraphics->AttachControl(new IconButtonControl(
      rect(kCtrlTagLoadButton), IconButtonControl::EIcon::Load, kColorGold,
      [this](IControl* pCaller) {
        WDL_String fileName;
        WDL_String path;
        pCaller->GetUI()->PromptForFile(fileName, path, EFileAction::Open,
          rvrse::kSupportedAudioExts,
          [this](const WDL_String& fileName, const WDL_String& path) {
            if (fileName.GetLength() > 0)
            {
              std::filesystem::path selectedPath(fileName.Get());

              if (!selectedPath.is_absolute() && path.GetLength() > 0)
                selectedPath = std::filesystem::path(path.Get()) / selectedPath;

              const std::string normalizedPath = selectedPath.lexically_normal().string();
              RequestSampleLoadFromUI(normalizedPath.c_str());
            }
          });
        DefaultClickActionFunc(pCaller);
      }), kCtrlTagLoadButton);
    SetTip(kCtrlTagLoadButton, "Load sample (or drop a file on the window)");

    // Stop button is not used any more: kept hidden so the playback-state code stays unchanged.
    pGraphics->AttachControl(new IconButtonControl(
      rect(kCtrlTagPreviewStop), IconButtonControl::EIcon::Stop, kColorBlue,
      [this](IControl* pCaller) {
        mPreviewCommandQueue.Push({PreviewCommand::EType::Stop, rvrse::PREVIEW_TRIGGER_NOTE, 0});
        DefaultClickActionFunc(pCaller);
      }), kCtrlTagPreviewStop);
    pGraphics->GetControlWithTag(kCtrlTagPreviewStop)->SetDisabled(true);
    pGraphics->AttachControl(new ILambdaControl(rect(kCtrlTagPreviewTransportBg),
      [](ILambdaControl*, IGraphics&, IRECT&) {}, DEFAULT_ANIMATION_DURATION, false, false),
      kCtrlTagPreviewTransportBg);

    pGraphics->AttachControl(new ITextControl(rect(kCtrlTagSampleName), "No sample loaded",
      IText(14, kColorOnDark, "Roboto-Regular", EAlign::Near, EVAlign::Middle)), kCtrlTagSampleName);
    pGraphics->AttachControl(new ITextControl(rect(kCtrlTagBPMDisplay), "BPM: —",
      IText(12, kColorOnDarkMuted, "Roboto-Regular", EAlign::Near, EVAlign::Middle)), kCtrlTagBPMDisplay);
    pGraphics->AttachControl(new ITextControl(rect(kCtrlTagExportStatus), "",
      IText(13, kColorOnDark, "Roboto-Regular", EAlign::Center, EVAlign::Middle)), kCtrlTagExportStatus);

    pGraphics->AttachControl(new IVNumberBoxControl(rect(kCtrlTagManualBpm), kParamManualBpm,
      nullptr, "", plainTabStyle, false, 0., 0., rvrse::kManualBpmMax, "%0.0f"),
      kCtrlTagManualBpm);
    SetTip(kCtrlTagManualBpm, "Speed in BPM (drag, wheel or double-click to type). 0 = follow the DAW");
    pGraphics->AttachControl(new BpmSyncControl(rect(kCtrlTagBpmSync), kParamManualBpm), kCtrlTagBpmSync);

    pGraphics->AttachControl(new IconButtonControl(
      rect(kCtrlTagExportButton), IconButtonControl::EIcon::Export, kColorBlue,
      [this](IControl* pCaller) {
        StartExportFromUI();
        DefaultClickActionFunc(pCaller);
      }), kCtrlTagExportButton);
    pGraphics->GetControlWithTag(kCtrlTagExportButton)->SetDisabled(true);
    SetTip(kCtrlTagExportButton, "Export the riser + hit as a WAV file");

    // ── RISER page ───────────────────────────────────────────────────────────────
    addKnob(kCtrlTagStutterRate, kParamStutterRate, "RATE", knobStyle, "Stutter speed of the riser in Hz (0 = no stutter)");
    addKnob(kCtrlTagStutterDepth, kParamStutterDepth, "DEPTH", knobStyle, "Stutter depth: how deep the gaps are");
    addKnob(kCtrlTagRiserVolume, kParamRiserVolume, "VOLUME", knobStyle, "Riser volume in dB");
    addToggle(kCtrlTagAutoGain, kParamLoudness, "AUTO GAIN",
      "Auto gain: when ON the riser is normalised to a fixed peak level, so every sample and preset "
      "sounds equally loud. OFF keeps the raw level.");

    addKnob(kCtrlTagLush, kParamLush, "LUSH", knobStyle, "Amount of reverb that builds the riser");
    addKnob(kCtrlTagRiserLength, kParamRiserLength, "LENGTH", knobStyle, "Riser length in beats or bars (follows the DAW tempo)");
    addKnob(kCtrlTagFadeIn, kParamFadeIn, "FADE IN", knobStyle, "How slowly the riser fades in");
    pGraphics->AttachControl(new ReleaseKnobControl(
      rect(kCtrlTagRiserRelease), kParamRiserReleaseMs, knobStyle,
      [this](double releaseMs) { CommitRiserRelease(releaseMs); }
    ), kCtrlTagRiserRelease);
    SetTip(kCtrlTagRiserRelease, "How long (ms) the riser keeps sounding after the beat");

    addTabs(kCtrlTagCharacter, kParamReverbCharacter, {"MATRIX", "ROOM", "HALL", "PLATE"}, "", plainTabStyle,
      "Reverb character: MATRIX = dense and bright, ROOM = short and tight, HALL = long and wide, "
      "PLATE = smooth and metallic");
    addKnob(kCtrlTagRevDecay, kParamRevDecay, "DECAY", smallKnobStyle, "Length of the reverb tail");
    addKnob(kCtrlTagRevPreDelay, kParamRevPreDelay, "PRE-DELAY", smallKnobStyle, "Gap before the reverb starts (ms)");
    addKnob(kCtrlTagRevLowCut, kParamRevLowCut, "LOW CUT", smallKnobStyle, "Removes low frequencies from the reverb");
    addKnob(kCtrlTagRevHighCut, kParamRevHighCut, "HIGH CUT", smallKnobStyle, "Removes high frequencies from the reverb");
    addKnob(kCtrlTagRevMix, kParamRevMix, "MIX", smallKnobStyle, "Balance between the dry sample and the reverb");

    addTabs(kCtrlTagDelayType, kParamDelayType, labelsOf(rvrse::kDelayTypeLabels, rvrse::kNumDelayTypes), "", plainTabStyle,
      "Delay type: MONO = same on both sides, STEREO = left and right differ, PING-PONG = bounces left to right");
    addToggle(kCtrlTagDelaySync, kParamDelaySync, "SYNC",
      "ON: delay time follows the tempo (note values, triplets T, dotted D). OFF: time in milliseconds.",
      [this, pGraphics]() { ApplyUiVisibility(pGraphics); });
    addKnob(kCtrlTagDelayNote, kParamDelayNote, "TIME", smallKnobStyle, "Delay time as a note value (1/4, 1/8T, 1/16D ...)");
    addKnob(kCtrlTagDelayMs, kParamDelayMs, "TIME", smallKnobStyle, "Delay time in milliseconds");
    addKnob(kCtrlTagDelayFeedback, kParamDelayFeedback, "FEEDBACK", smallKnobStyle, "How many repeats the delay makes");
    addKnob(kCtrlTagDelayLowCut, kParamDelayLowCut, "LOW CUT", smallKnobStyle, "Removes low frequencies from the repeats");
    addKnob(kCtrlTagDelayHighCut, kParamDelayHighCut, "HIGH CUT", smallKnobStyle, "Removes high frequencies from the repeats");
    addKnob(kCtrlTagDelayMix, kParamDelayMix, "MIX", smallKnobStyle, "Delay level (0 = delay off)");

    // ── TAIL page ─────────────────────────────────────────────────────────────────
    addKnob(kCtrlTagHitVolume, kParamHitVolume, "VOLUME", knobStyle, "Hit volume in dB");
    pGraphics->AttachControl(new TailButtonControl(rect(kCtrlTagPostTail), kParamPostTail), kCtrlTagPostTail);
    pGraphics->AttachControl(new rvrse::HitPreviewControl(rect(kCtrlTagHitPreview)), kCtrlTagHitPreview);
    if (auto* pHitPreview = static_cast<rvrse::HitPreviewControl*>(pGraphics->GetControlWithTag(kCtrlTagHitPreview)))
    {
      pHitPreview->SetTrimCommitCallback([this](double trimStartMs, double trimEndMs) {
        CommitTrimParameters(trimStartMs, trimEndMs);
      });
    }

    // ── NOISE page ────────────────────────────────────────────────────────────────
    pGraphics->AttachControl(new WheelMenuControl(rect(kCtrlTagNoiseType), kParamNoiseType,
      "NOISE", presetStyle), kCtrlTagNoiseType);
    SetTip(kCtrlTagNoiseType, "Noise type: WHITE bright, PINK softer, BROWN dark rumble, BLUE very bright, "
                              "DUST and CRACKLE = sparse clicks, WIND = moving rumble, MY NOISE = your own file");
    pGraphics->AttachControl(new ActionButtonControl(rect(kCtrlTagNoiseLoad), "LOAD NOISE",
      "Load your own noise or texture (WAV / AIFF). It is looped and used as MY NOISE.",
      [this](IControl* pCaller) {
        WDL_String fileName;
        WDL_String path;
        pCaller->GetUI()->PromptForFile(fileName, path, EFileAction::Open,
          rvrse::kSupportedAudioExts,
          [this](const WDL_String& fileName, const WDL_String& path) {
            if (fileName.GetLength() > 0)
            {
              std::filesystem::path selectedPath(fileName.Get());
              if (!selectedPath.is_absolute() && path.GetLength() > 0)
                selectedPath = std::filesystem::path(path.Get()) / selectedPath;
              const std::string normalizedPath = selectedPath.lexically_normal().string();
              LoadUserNoiseFromFile(normalizedPath.c_str());
            }
          });
      }), kCtrlTagNoiseLoad);
    pGraphics->AttachControl(new PageTabsControl(rect(kCtrlTagNoiseMode), {"RISER", "HIT"}, mNoiseMode,
      nullptr,
      [this, pGraphics](int mode) {
        mNoiseMode = mode;
        ApplyUiVisibility(pGraphics);
      },
      nullptr), kCtrlTagNoiseMode);
    SetTip(kCtrlTagNoiseMode, "RISER: the noise sweep. HIT: a noise burst that plays on the beat");

    addTabs(kCtrlTagNoiseFilterType, kParamNoiseFilterType, labelsOf(rvrse::kFxFilterTypeLabels, rvrse::kNumFxFilterTypes), "",
      plainTabStyle, "Filter: LP = low-pass (classic whoosh), BP = band-pass, HP = high-pass");
    addTabs(kCtrlTagNoiseSlope, kParamNoiseSlope, labelsOf(rvrse::kNoiseSlopeLabels, rvrse::kNumNoiseSlopes), "", plainTabStyle,
      "Filter slope: 24 dB is steeper and more dramatic");
    addKnob(kCtrlTagNoiseStart, kParamNoiseStartHz, "START", knobStyle, "Filter cutoff at the start of the sweep");
    addKnob(kCtrlTagNoiseEnd, kParamNoiseEndHz, "END", knobStyle, "Filter cutoff at the end of the sweep (on the beat)");
    addKnob(kCtrlTagNoiseRes, kParamNoiseResonance, "RESONANCE", knobStyle, "Filter resonance: the whistling edge of the sweep");
    addKnob(kCtrlTagNoiseDrive, kParamNoiseDrive, "DRIVE", knobStyle, "Saturation before the filter");

    addTabs(kCtrlTagNoiseCurve, kParamNoiseCurve, labelsOf(rvrse::kNoiseCurveLabels, rvrse::kNumNoiseCurves), "", plainTabStyle,
      "Sweep curve: LINEAR even, SLOW starts slowly, FAST opens early, S-CURVE smooth, LATE opens at the very end");
    addTabs(kCtrlTagNoiseLength, kParamNoiseLength, labelsOf(rvrse::kNoiseLengthLabels, rvrse::kNumNoiseLengths), "BARS", toggleStyle,
      "Length of the noise riser in bars (it ends exactly on the beat)");
    addKnob(kCtrlTagNoiseVolume, kParamNoiseVolume, "LEVEL", knobStyle, "Noise level in dB");
    addKnob(kCtrlTagNoiseGrow, kParamNoiseGrow, "GROW", knobStyle, "How much the noise gets louder towards the end");
    addKnob(kCtrlTagNoiseWobble, kParamNoiseWobble, "WOBBLE", knobStyle, "Tempo-synced wobble of the filter");
    addKnob(kCtrlTagNoiseMotion, kParamNoiseMotion, "MOTION", knobStyle, "Slow auto-pan across the stereo field");

    addToggle(kCtrlTagNoiseFxReverb, kParamNoiseFxReverb, "REVERB",
      "Send the noise through the reverb settings of the RISER page");
    addToggle(kCtrlTagNoiseFxDelay, kParamNoiseFxDelay, "DELAY",
      "Send the noise through the delay settings of the RISER page");
    addToggle(kCtrlTagNoiseFxFx, kParamFxApplyNoise, "FX",
      "Apply the FX page (Tension LFO and Gate) to the noise. Same switch as on the FX page.");

    addTabs(kCtrlTagHitSource, kParamHitSource, labelsOf(rvrse::kHitSourceLabels, rvrse::kNumHitSources), "HIT FROM", toggleStyle,
      "What plays on the beat: your sample, a synthesized noise hit, or both");
    addTabs(kCtrlTagNHitShape, kParamNHitShape, labelsOf(rvrse::kNoiseHitShapeLabels, rvrse::kNumNoiseHitShapes), "ENVELOPE", toggleStyle,
      "Hit envelope: BOOM = soft decay, SNAP = very short, CRASH = bright and long, SWELL = rises then stops, GATED = hard cut");
    addTabs(kCtrlTagNHitDecay, kParamNHitDecay, labelsOf(rvrse::kNoiseHitDecayLabels, rvrse::kNumNoiseHitDecays), "DECAY", toggleStyle,
      "Length of the hit as a note value (1/16 ... 1)");
    addKnob(kCtrlTagNHitAttack, kParamNHitAttack, "ATTACK", knobStyle, "Fade-in of the hit (0 = instant)");
    addKnob(kCtrlTagNHitSub, kParamNHitSub, "SUB", knobStyle, "Amount of the sub-bass sine under the noise");
    addKnob(kCtrlTagNHitPitch, kParamNHitSubPitch, "SUB PITCH", knobStyle, "Pitch of the sub-bass sine (Hz)");

    // ── FX page ───────────────────────────────────────────────────────────────────
    addTabs(kCtrlTagTensionTarget, kParamTensionTarget, {"OFF", "VOL", "FILTER", "PAN"}, "TARGET", toggleStyle,
      "What the LFO moves: nothing, volume, a filter or the stereo position");
    addTabs(kCtrlTagLfoShape, kParamLfoShape, labelsOf(rvrse::kLfoShapeLabels, rvrse::kNumLfoShapes), "CURVE", toggleStyle,
      "Shape of the LFO curve");
    addTabs(kCtrlTagTensionRate, kParamTensionRate, {"1/4", "1/8", "1/16", "1/32"}, "RATE", toggleStyle,
      "LFO speed as a note value (follows the tempo)");
    addTabs(kCtrlTagLfoFilterType, kParamLfoFilterType, labelsOf(rvrse::kFxFilterTypeLabels, rvrse::kNumFxFilterTypes), "FILTER", toggleStyle,
      "Filter type used when the target is FILTER");
    const IVStyle depthSliderStyle = toggleStyle
      .WithColor(kFG, kColorSteel)
      .WithColor(kFR, kColorKnobTrack)
      .WithColor(kX1, kColorGold)
      .WithDrawFrame(false)
      .WithShowValue(true)
      .WithWidgetFrac(1.f);
    pGraphics->AttachControl(new IVSliderControl(rect(kCtrlTagTensionDepth), kParamTensionDepth,
      "DEPTH", depthSliderStyle, true, EDirection::Horizontal,
      DEFAULT_GEARING, 8.f, 3.f), kCtrlTagTensionDepth);
    SetTip(kCtrlTagTensionDepth, "How strongly the LFO moves the target");

    addTabs(kCtrlTagGateRegion, kParamGateRegion, {"OFF", "1 BEAT", "2 BEATS", "BAR"}, "REGION", toggleStyle,
      "How much of the end of the riser is chopped by the gate");
    addTabs(kCtrlTagGateRate, kParamGateRate, {"1/8", "1/16", "1/32"}, "STEP", toggleStyle,
      "Gate step as a note value");

    addToggle(kCtrlTagFxApplyRiser, kParamFxApplyRiser, "RISER",
      "Apply the FX page to the sample riser");
    addToggle(kCtrlTagFxApplyNoise, kParamFxApplyNoise, "NOISE",
      "Apply the FX page to the noise riser");

    // ── Page tabs (RISER | TAIL | NOISE | FX) ───────────────────────────────────────
    const auto toggleLayer = [this](int self, int other) {
      if (GetParam(self)->Value() > 0.5)
      {
        if (GetParam(other)->Value() < 0.5)
          SetParamFromUI(other, 1.0); // at least one of RISER / NOISE stays on
        SetParamFromUI(self, 0.0);
      }
      else
        SetParamFromUI(self, 1.0);
    };
    pGraphics->AttachControl(new PageTabsControl(rect(kCtrlTagPageTabs), {"RISER", "TAIL", "NOISE", "FX"}, mActiveTab,
      [this](int tab) {
        switch (tab)
        {
          case 0: return GetParam(kParamRiserOn)->Value() > 0.5;
          case 1: return GetParam(kParamPostTail)->Value() > 0.5;
          case 2: return GetParam(kParamNoiseOn)->Value() > 0.5;
          default: return GetParam(kParamFxOn)->Value() > 0.5;
        }
      },
      [this, pGraphics](int tab) {
        mActiveTab = tab;
        ApplyUiVisibility(pGraphics);
      },
      [this, toggleLayer](int tab) {
        switch (tab)
        {
          case 0: toggleLayer(kParamRiserOn, kParamNoiseOn); break;
          case 1: SetParamFromUI(kParamPostTail, GetParam(kParamPostTail)->Value() > 0.5 ? 0.0 : 1.0); break;
          case 2: toggleLayer(kParamNoiseOn, kParamRiserOn); break;
          default: SetParamFromUI(kParamFxOn, GetParam(kParamFxOn)->Value() > 0.5 ? 0.0 : 1.0); break;
        }
      }), kCtrlTagPageTabs);

    // Decorative blocks never take the mouse (tooltips of the controls on top still work).
    for (const int tag : {kCtrlTagCardNoiseSource, kCtrlTagCardNoiseFilter, kCtrlTagCardNoiseSweep,
                          kCtrlTagCardNoiseFx, kCtrlTagCardNoiseHit, kCtrlTagCardDelay, kCtrlTagCardFxApply,
                          kCtrlTagDelayLabel, kCtrlTagNoiseFilterLabel, kCtrlTagNoiseSweepLabel,
                          kCtrlTagNoiseFxLabel, kCtrlTagNoiseHitLabel, kCtrlTagFxApplyLabel})
    {
      if (auto* pCtrl = pGraphics->GetControlWithTag(tag))
        pCtrl->SetIgnoreMouse(true);
    }

    ApplyUiVisibility(pGraphics);

    // Purely decorative/read-only controls should not swallow file drops.
    for (const int tag : {
           kCtrlTagTitle,
           kCtrlTagSampleName,
           kCtrlTagHeaderPanel,
           kCtrlTagWaveformPanel,
           kCtrlTagRiserPanel,
           kCtrlTagHitPanel,
           kCtrlTagFooterPanel,
           kCtrlTagVersionNumber,
           kCtrlTagMidiIndicator,
           kCtrlTagBPMDisplay,
           kCtrlTagRiserSectionLabel,
           kCtrlTagOfflineSectionLabel,
           kCtrlTagShapeSectionLabel,
           kCtrlTagHitSectionLabel,
           kCtrlTagExportStatus,
           kCtrlTagMasterVolLabel,
           kCtrlTagMasterVolValue,
           kCtrlTagCardRiser,
           kCtrlTagCardSound,
           kCtrlTagCardReverb,
           kCtrlTagCardTail,
           kCtrlTagCardTension,
           kCtrlTagCardGate,
           kCtrlTagFxTensionLabel,
           kCtrlTagFxGateLabel,
           kCtrlTagPreviewTransportBg
          })
    {
      if (auto* pCtrl = pGraphics->GetControlWithTag(tag))
        pCtrl->SetIgnoreMouse(true);
    }

    // Restore sample name if already loaded
    if (!mSampleFilePath.empty())
    {
      if (auto* pCtrl = pGraphics->GetControlWithTag(kCtrlTagSampleName))
      {
        const auto state = mLoadState.load();
        const auto playSample = std::atomic_load(&mPlaySample);

        if (state == rvrse::ESampleLoadState::Ready && playSample && playSample->IsLoaded())
        {
          WDL_String displayStr;
          displayStr.SetFormatted(256, "%s (%d Hz, %s, %.1fs)",
            playSample->mFileName.c_str(),
            static_cast<int>(playSample->mSampleRate),
            playSample->mNumChannels == 1 ? "mono" : "stereo",
            static_cast<double>(playSample->NumFrames()) / playSample->mSampleRate);
          pCtrl->As<ITextControl>()->SetStr(displayStr.Get());
        }
        else if (state == rvrse::ESampleLoadState::Loading)
        {
          pCtrl->As<ITextControl>()->SetStr("Loading...");
        }
        else if (state == rvrse::ESampleLoadState::Error)
        {
          WDL_String errStr;
          errStr.SetFormatted(256, "Missing: %s",
            rvrse::ExtractFileName(mSampleFilePath).c_str());
          pCtrl->As<ITextControl>()->SetStr(errStr.Get());
        }
      }
    }

  };
#endif
}

void RVRSE::OnParamChange(int paramIdx, EParamSource source, int sampleOffset)
{
  iplug::Plugin::OnParamChange(paramIdx, source, sampleOffset);

  if (paramIdx == kParamTrimStartMs || paramIdx == kParamTrimEndMs)
    QueueSequenceForCurrentTrim();
  else if (paramIdx == kParamRiserReleaseMs && source == EParamSource::kUI)
    mLegacyTransition.store(false, std::memory_order_release);
  else if (paramIdx == kParamPreset && source == EParamSource::kUI)
    ApplyPreset(static_cast<int>(GetParam(kParamPreset)->Value()));
}

void RVRSE::SetParamFromUI(int paramIdx, double value)
{
  IParam* param = GetParam(paramIdx);
  if (!param)
    return;

  BeginInformHostOfParamChangeFromUI(paramIdx);
  SendParameterValueFromUI(paramIdx, param->ToNormalized(value));
  EndInformHostOfParamChangeFromUI(paramIdx);

  // Refresh the control so it shows the new value (the preset menu itself is left alone).
  if (GetUI())
    SendParameterValueFromDelegate(paramIdx, param->GetNormalized(), true);
}

#if IPLUG_EDITOR
void RVRSE::ApplyUiVisibility(IGraphics* pGraphics)
{
  if (!pGraphics)
    return;
  const bool delaySync = GetParam(kParamDelaySync)->Value() > 0.5;
  mLastDelaySyncUi = delaySync ? 1 : 0;
  for (int tag = 0; tag < kNumCtrlTags; ++tag)
  {
    IControl* pCtrl = pGraphics->GetControlWithTag(tag);
    if (!pCtrl)
      continue;
    const int page = mUiPage[static_cast<size_t>(tag)];
    const int mode = mUiMode[static_cast<size_t>(tag)];
    bool visible = (page == -1 || page == mActiveTab) && (mode < 0 || mode == mNoiseMode);
    if (tag == kCtrlTagDelayNote && !delaySync)
      visible = false;
    if (tag == kCtrlTagDelayMs && delaySync)
      visible = false;
    pCtrl->Hide(!visible);
  }
  pGraphics->SetAllControlsDirty();
}
#endif

void RVRSE::ApplyPreset(int presetIdx)
{
  if (presetIdx < 0 || presetIdx >= rvrse::kNumPresetEntries)
    return;

  // Parameters only: the loaded sample, trim and hit settings are deliberately untouched.
  const rvrse::Preset& p = rvrse::kPresets[presetIdx];
  SetParamFromUI(kParamReverbCharacter, static_cast<double>(p.mCharacter));
  SetParamFromUI(kParamLush, p.mLushPct);
  SetParamFromUI(kParamRiserLength, static_cast<double>(p.mLengthIdx));
  SetParamFromUI(kParamFadeIn, p.mFadeInPct);
  SetParamFromUI(kParamTensionTarget, static_cast<double>(p.mTensionTarget));
  SetParamFromUI(kParamTensionRate, static_cast<double>(p.mTensionRateIdx));
  SetParamFromUI(kParamTensionDepth, p.mTensionDepthPct);
  SetParamFromUI(kParamGateRegion, static_cast<double>(p.mGateRegion));
  SetParamFromUI(kParamGateRate, static_cast<double>(p.mGateRateIdx));
  SetParamFromUI(kParamPostTail, p.mPostTail ? 1.0 : 0.0);
}

void RVRSE::ClearLoadedSampleState()
{
  mSampleFilePath.clear();
  mHasRealSample.store(false, std::memory_order_release);

  {
    std::lock_guard<std::mutex> lock(mSampleMutex);
    mSourceSample.reset();
    mPendingPlaySample.reset();
    mPendingTrimRangeRt = {};
    mPendingSequenceId = 0;
  }

  std::atomic_store(&mPlaySample, std::shared_ptr<rvrse::SampleData> {});
  std::atomic_store(&mRiserBuffer, std::shared_ptr<rvrse::RiserData> {});
  mProcessor.setSample(nullptr, 0.0, 0.0);
  mLatestRequestedSequenceId.store(0, std::memory_order_release);
  mCommittedSequenceId.store(0, std::memory_order_release);
  mCommittedTrimStartFrame.store(0, std::memory_order_release);
  mCommittedTrimEndFrame.store(0, std::memory_order_release);
  mLoadState.store(rvrse::ESampleLoadState::Empty);
  mRiserPos.store(-1, std::memory_order_relaxed);
  mHitPos.store(-1, std::memory_order_relaxed);
  mLastTrimStartMs = -1.0;
  mLastTrimEndMs = -1.0;
  mWaveformLastRiser.reset();
  mWaveformLastCommittedHit.reset();
  mWaveformLastSourceHit.reset();
  mWaveformLastCommittedTrimStart = -1;
  mWaveformLastCommittedTrimEnd = -1;

  // Noise-only use: keep the pipeline running with a silent stand-in sample.
  InstallPlaceholderSample();
}

void RVRSE::QueueSampleLoadError(const char* errorMessage, bool clearLoadedState)
{
  std::lock_guard<std::mutex> lock(mStatusTextMutex);
  mPendingSampleStatusText = "No sample loaded";
  mPendingSampleAlertText = errorMessage ? errorMessage : "Unsupported format";
  mPendingSampleStateClear = clearLoadedState;
}

bool RVRSE::HasReadyPreviewExportData() const
{
  const auto playbackHit = std::atomic_load(&mPlaySample);
  const auto riser = std::atomic_load(&mRiserBuffer);
  return playbackHit && playbackHit->IsLoaded() &&
         riser && riser->IsReady();
}

bool RVRSE::HasPendingRender() const
{
  return mProcessor.isProcessing() || mProcessor.isNewRiserReady();
}

rvrse::TrimRangeFrames RVRSE::GetCommittedTrimRangeForSample(
  const std::shared_ptr<rvrse::SampleData>& sample) const
{
  if (!sample || !sample->IsLoaded())
    return {};

  return {
    mCommittedTrimStartFrame.load(std::memory_order_acquire),
    mCommittedTrimEndFrame.load(std::memory_order_acquire)
  };
}

void RVRSE::CommitTrimParameters(double trimStartMs, double trimEndMs)
{
#if IPLUG_EDITOR
  if (!GetUI())
    return;

  auto sendTrimParam = [&](int paramIdx, double value) {
    BeginInformHostOfParamChangeFromUI(paramIdx);
    SendParameterValueFromUI(paramIdx, GetParam(paramIdx)->ToNormalized(value));
    EndInformHostOfParamChangeFromUI(paramIdx);
  };

  sendTrimParam(kParamTrimStartMs, trimStartMs);
  sendTrimParam(kParamTrimEndMs, trimEndMs);
#else
  (void) trimStartMs;
  (void) trimEndMs;
#endif
}

void RVRSE::CommitRiserRelease(double releaseMs)
{
#if IPLUG_EDITOR
  mLegacyTransition.store(false, std::memory_order_release);
  SendParameterValueFromUI(
    kParamRiserReleaseMs,
    GetParam(kParamRiserReleaseMs)->ToNormalized(releaseMs)
  );
  mLastRiserReleaseMs = releaseMs;
  mProcessor.setRiserRelease(
    releaseMs, rvrse::ETransitionMode::RiserRelease, GetRenderingOffline()
  );
#else
  (void) releaseMs;
#endif
}

void RVRSE::QueueSequenceForCurrentTrim()
{
  std::shared_ptr<rvrse::SampleData> sourceSample;
  {
    std::lock_guard<std::mutex> lock(mSampleMutex);
    sourceSample = mSourceSample;
  }

  if (!sourceSample || !sourceSample->IsLoaded())
    return;

  double trimStartMs = GetParam(kParamTrimStartMs)->Value();
  double trimEndMs = GetParam(kParamTrimEndMs)->Value();

  const auto sourceTrimRange = rvrse::ResolveTrimRangeFrames(
    sourceSample->NumFrames(), sourceSample->mSampleRate, trimStartMs, trimEndMs, rvrse::kTrimMinRegionMs
  );
  const double normalizedTrimStartMs = rvrse::TrimRangeToStartMs(sourceTrimRange, sourceSample->mSampleRate);
  const double normalizedTrimEndMs = rvrse::TrimRangeToEndMs(sourceTrimRange, sourceSample->NumFrames(), sourceSample->mSampleRate);

  if (std::abs(trimStartMs - normalizedTrimStartMs) > 0.5)
  {
    GetParam(kParamTrimStartMs)->Set(normalizedTrimStartMs);
    if (GetUI())
      SendParameterValueFromDelegate(kParamTrimStartMs, normalizedTrimStartMs, false);
    trimStartMs = normalizedTrimStartMs;
  }

  if (std::abs(trimEndMs - normalizedTrimEndMs) > 0.5)
  {
    GetParam(kParamTrimEndMs)->Set(normalizedTrimEndMs);
    if (GetUI())
      SendParameterValueFromDelegate(kParamTrimEndMs, normalizedTrimEndMs, false);
    trimEndMs = normalizedTrimEndMs;
  }

  const int sequenceId = mProcessor.setTrimMs(trimStartMs, trimEndMs);
  mLatestRequestedSequenceId.store(sequenceId, std::memory_order_release);
  mLastTrimStartMs = trimStartMs;
  mLastTrimEndMs = trimEndMs;

  const double outputSampleRate = GetSampleRate();
  std::thread([this, sourceSample, trimStartMs, trimEndMs, outputSampleRate, sequenceId]() {
    auto playbackSample = BuildPlaybackSampleFromSource(sourceSample, outputSampleRate);
    if (!playbackSample || !playbackSample->IsLoaded())
      return;

    const auto playbackTrimRange = rvrse::ResolveTrimRangeFrames(
      playbackSample->NumFrames(), playbackSample->mSampleRate, trimStartMs, trimEndMs, rvrse::kTrimMinRegionMs
    );
    const int fadeFrames = rvrse::TrimMsToFrames(rvrse::kTrimEdgeFadeMs, playbackSample->mSampleRate);
    rvrse::applyRegionEdgeFadeStereo(playbackSample->mLeft, playbackSample->mRight,
                                     playbackTrimRange.mStartFrame, playbackTrimRange.mEndFrameExclusive,
                                     fadeFrames);

    if (mLatestRequestedSequenceId.load(std::memory_order_acquire) != sequenceId)
      return;

    std::lock_guard<std::mutex> lock(mSampleMutex);
    if (mLatestRequestedSequenceId.load(std::memory_order_acquire) != sequenceId)
      return;

    mPendingPlaySample = playbackSample;
    mPendingTrimRangeRt = playbackTrimRange;
    mPendingSequenceId = sequenceId;
  }).detach();
}

void RVRSE::QueueExportStatus(const char* statusText, int visibleFrames)
{
  ::QueueExportStatus(mExportUiState, statusText, visibleFrames);
}

void RVRSE::QueueExportError(const char* errorMessage)
{
  ::QueueExportError(mExportUiState, errorMessage);
}

void RVRSE::StartExportFromUI()
{
#if IPLUG_EDITOR
  if (!GetUI() || !mExportUiState ||
      mExportUiState->mInProgress.load(std::memory_order_acquire) ||
      HasPendingRender())
    return;

  WDL_String fileName(BuildDefaultExportFileName(mSampleFilePath).c_str());
  WDL_String path(GetDefaultExportDirectory().c_str());

  GetUI()->PromptForFile(fileName, path, EFileAction::Save, kExportAudioExts,
    [this](const WDL_String& fileName, const WDL_String& path) {
      if (fileName.GetLength() == 0)
        return;
      if (HasPendingRender())
      {
        QueueExportError("Export is unavailable until the current offline render completes.");
        return;
      }

      std::filesystem::path exportPath(fileName.Get());
      if (!exportPath.is_absolute() && path.GetLength() > 0)
        exportPath = std::filesystem::path(path.Get()) / exportPath;

      const auto hit = std::atomic_load(&mPlaySample);
      const auto riser = std::atomic_load(&mRiserBuffer);
      const auto committedTrimRange = GetCommittedTrimRangeForSample(hit);
      const bool canExport = mLoadState.load(std::memory_order_relaxed) == rvrse::ESampleLoadState::Ready &&
                             hit && hit->IsLoaded() &&
                             committedTrimRange.IsValid() &&
                             riser && riser->IsReady();

      if (!canExport)
      {
        QueueExportError("Export failed: the riser preview is not ready yet.");
        return;
      }

      rvrse::ExportRenderConfig renderConfig;
      renderConfig.mFadeInPct = static_cast<float>(GetParam(kParamFadeIn)->Value() / 100.0);
      renderConfig.mRiserGain = std::pow(10.0f, static_cast<float>(GetParam(kParamRiserVolume)->Value()) / 20.0f);
      renderConfig.mHitGain = std::pow(10.0f, static_cast<float>(GetParam(kParamHitVolume)->Value()) / 20.0f);
      renderConfig.mVelocityGain = 1.0f;

      const std::string normalizedExportPath = NormalizeExportFilePath(exportPath.string());
      auto exportUiState = mExportUiState;
      auto exportOpState = std::make_shared<ExportOperationState>();
      exportUiState->mInProgress.store(true, std::memory_order_release);
      ::QueueExportStatus(exportUiState, "", 0);

      std::thread([exportUiState, exportOpState]() {
        std::this_thread::sleep_for(kExportProgressDelay);
        TryQueueExportProgress(exportUiState, exportOpState);
      }).detach();

      auto trimmedHit = BuildTrimmedSampleCopy(hit, committedTrimRange);
      trimmedHit = BuildExportHit(trimmedHit, mProcessor.peekNoiseHit(),
        static_cast<rvrse::EHitSource>(std::clamp(static_cast<int>(GetParam(kParamHitSource)->Value()), 0, rvrse::kNumHitSources - 1)));
      std::thread([exportUiState, exportOpState, exportPath = normalizedExportPath, hit = trimmedHit, riser, renderConfig]() {
        rvrse::ExportRenderData renderedAudio;
        if (!hit || !rvrse::RenderNormalExport(*riser, *hit, renderConfig, renderedAudio))
        {
          exportOpState->mCompleted.store(true, std::memory_order_release);
          exportUiState->mInProgress.store(false, std::memory_order_release);
          ::QueueExportStatus(exportUiState, "", 0);
          ::QueueExportError(exportUiState, "Export failed: could not assemble the current riser + hit render.");
          return;
        }

        std::vector<uint8_t> pcmBytes;
        PackFloatTo24BitPcm(renderedAudio.mInterleaved, pcmBytes);

        const std::filesystem::path targetPath(exportPath);
        drwav_data_format format {};
        format.container = drwav_container_riff;
        format.format = DR_WAVE_FORMAT_PCM;
        format.channels = 2;
        format.sampleRate = renderedAudio.mSampleRate;
        format.bitsPerSample = 24;

        errno = 0;
        drwav wav {};
        bool success = false;
        int writeError = 0;

        bool initSucceeded = false;
#if defined(_WIN32)
        const std::wstring wideExportPath = targetPath.wstring();
        initSucceeded = drwav_init_file_write_sequential_pcm_frames_w(&wav, wideExportPath.c_str(), &format, renderedAudio.mNumFrames, nullptr);
#else
        initSucceeded = drwav_init_file_write_sequential_pcm_frames(&wav, exportPath.c_str(), &format, renderedAudio.mNumFrames, nullptr);
#endif

        if (initSucceeded)
        {
          errno = 0;
          const size_t bytesWritten = drwav_write_raw(&wav, pcmBytes.size(), pcmBytes.data());
          const int writeCallError = errno;
          errno = 0;
          const drwav_result closeResult = drwav_uninit(&wav);
          const int closeError = errno;

          success = (bytesWritten == pcmBytes.size()) && (closeResult == DRWAV_SUCCESS);

          if (bytesWritten != pcmBytes.size())
            writeError = (writeCallError != 0) ? writeCallError : closeError;
          else if (closeResult != DRWAV_SUCCESS)
            writeError = closeError;
        }
        else
        {
          writeError = errno;
        }

        if (!success)
        {
          std::error_code removeError;
          std::filesystem::remove(targetPath, removeError);
          exportOpState->mCompleted.store(true, std::memory_order_release);
          exportUiState->mInProgress.store(false, std::memory_order_release);
          ::QueueExportStatus(exportUiState, "", 0);
          ::QueueExportError(exportUiState, DescribeExportWriteError(targetPath, writeError).c_str());
          return;
        }

        exportOpState->mCompleted.store(true, std::memory_order_release);
        exportUiState->mInProgress.store(false, std::memory_order_release);
        ::QueueExportStatus(exportUiState, "Export saved", kExportStatusVisibleFrames);
      }).detach();
    });
#endif
}

#if IPLUG_EDITOR
void RVRSE::OnIdle()
{
  const bool renderPending = HasPendingRender();
  const auto now = std::chrono::steady_clock::now();
  if (renderPending && !mRenderPending)
  {
    mRenderPending = true;
    mRenderPendingSince = now;
  }
  else if (!renderPending && mRenderPending)
  {
    mRenderPending = false;
    if (mRenderStatusVisible)
    {
      mRenderStatusVisible = false;
      if (mActiveExportStatusText == "Rendering...")
        mActiveExportStatusText.clear();
    }
  }

  if (renderPending && !mRenderStatusVisible &&
      now - mRenderPendingSince >= std::chrono::milliseconds(
        static_cast<int>(rvrse::kRenderStatusDelayMs)) &&
      !mExportUiState->mInProgress.load(std::memory_order_relaxed))
  {
    mRenderStatusVisible = true;
    mActiveExportStatusText = "Rendering...";
    mExportStatusFramesRemaining = -1;
  }

  // Drain CC→UI param updates queued by the audio thread
  ParamTuple p;
  while (mCCParamQueue.Pop(p))
  {
    SendParameterValueFromDelegate(p.idx, p.value, false);
  }

  PendingTrimNormalization pendingTrimNormalization;
  {
    std::lock_guard<std::mutex> lock(mStatusTextMutex);
    pendingTrimNormalization = mPendingTrimNormalization;
    mPendingTrimNormalization = {};
  }

  if (pendingTrimNormalization.mHasUpdate)
  {
    GetParam(kParamTrimStartMs)->Set(pendingTrimNormalization.mTrimStartMs);
    GetParam(kParamTrimEndMs)->Set(pendingTrimNormalization.mTrimEndMs);
    if (GetUI())
    {
      SendParameterValueFromDelegate(kParamTrimStartMs, pendingTrimNormalization.mTrimStartMs, false);
      SendParameterValueFromDelegate(kParamTrimEndMs, pendingTrimNormalization.mTrimEndMs, false);
    }
  }

  // Redraw controls whose look depends on parameters (tab stripes, DAW-sync check box)
  if (GetUI())
  {
    if (mSelectCustomNoisePending.exchange(false, std::memory_order_acq_rel))
      SetParamFromUI(kParamNoiseType, static_cast<double>(rvrse::kNoiseCustom));
    const int syncNow = GetParam(kParamDelaySync)->Value() > 0.5 ? 1 : 0;
    if (syncNow != mLastDelaySyncUi)
      ApplyUiVisibility(GetUI());
    for (const int tag : {kCtrlTagPageTabs, kCtrlTagBpmSync, kCtrlTagAutoGain})
      if (auto* pCtrl = GetUI()->GetControlWithTag(tag))
        pCtrl->SetDirty(false);
  }

  // Update BPM display when host tempo changes
  const double currentBPM = mLastBPM.load(std::memory_order_relaxed);
  if (GetUI() && std::abs(currentBPM - mLastDisplayedBPM) > 0.01)
  {
    mLastDisplayedBPM = currentBPM;
    if (auto* pCtrl = GetUI()->GetControlWithTag(kCtrlTagBPMDisplay))
    {
      WDL_String bpmStr;
      if (currentBPM > 0.0)
        bpmStr.SetFormatted(32, "BPM: %.1f", currentBPM);
      else
        bpmStr.Set("BPM: —");
      pCtrl->As<ITextControl>()->SetStr(bpmStr.Get());
      pCtrl->SetDirty(false);
    }
  }

  // Update master volume display
  if (GetUI())
  {
    const double vol = GetParam(kParamMasterVol)->Value();
    if (auto* pCtrl = GetUI()->GetControlWithTag(kCtrlTagMasterVolValue))
    {
      WDL_String volStr;
      volStr.SetFormatted(16, "%.0f%%", vol);
      if (strcmp(pCtrl->As<ITextControl>()->GetStr(), volStr.Get()) != 0)
      {
        pCtrl->As<ITextControl>()->SetStr(volStr.Get());
        pCtrl->SetDirty(false);
      }
    }
  }

  // Update MIDI activity indicator
  if (GetUI())
  {
    const int counter = mMidiActivityCounter.load(std::memory_order_relaxed);
    if (counter != mMidiLastSeenCounter)
    {
      mMidiLastSeenCounter = counter;
      mMidiCooldownFrames = 8; // ~130ms at 60fps
    }
    if (auto* pCtrl = GetUI()->GetControlWithTag(kCtrlTagMidiIndicator))
    {
      const double val = (mMidiCooldownFrames > 0) ? 1.0 : 0.0;
      if (pCtrl->GetValue() != val)
      {
        pCtrl->SetValue(val);
        pCtrl->SetDirty(false);
      }
    }
    if (mMidiCooldownFrames > 0) mMidiCooldownFrames--;
  }

  // Publish any sample status text prepared by the background loader.
  if (GetUI())
  {
    std::string sampleStatusText;
    std::string sampleAlertText;
    bool clearSampleState = false;
    {
      std::lock_guard<std::mutex> lock(mStatusTextMutex);
      sampleStatusText = mPendingSampleStatusText;
      sampleAlertText = std::move(mPendingSampleAlertText);
      mPendingSampleAlertText.clear();
      clearSampleState = mPendingSampleStateClear;
      mPendingSampleStateClear = false;
    }

    if (clearSampleState)
      ClearLoadedSampleState();

    if (!sampleStatusText.empty() && sampleStatusText != mLastSampleStatusText)
    {
      if (auto* pCtrl = GetUI()->GetControlWithTag(kCtrlTagSampleName))
      {
        pCtrl->As<ITextControl>()->SetStr(sampleStatusText.c_str());
        pCtrl->SetDirty(false);
        mLastSampleStatusText = std::move(sampleStatusText);
      }
    }

    if (!sampleAlertText.empty())
      GetUI()->ShowMessageBox(sampleAlertText.c_str(), "Sample Load Error", kMB_OK);
  }

  if (GetUI())
  {
    std::string exportStatusText;
    std::string exportAlertText;
    int exportStatusFrames = -2;
    {
      std::lock_guard<std::mutex> lock(mExportUiState->mMutex);
      exportStatusText = std::move(mExportUiState->mPendingStatusText);
      exportAlertText = std::move(mExportUiState->mPendingAlertText);
      exportStatusFrames = mExportUiState->mPendingStatusFrames;
      mExportUiState->mPendingStatusText.clear();
      mExportUiState->mPendingAlertText.clear();
      mExportUiState->mPendingStatusFrames = -2;
    }

    if (exportStatusFrames != -2)
    {
      mActiveExportStatusText = std::move(exportStatusText);
      mExportStatusFramesRemaining = exportStatusFrames;
    }

    if (auto* pCtrl = GetUI()->GetControlWithTag(kCtrlTagExportStatus))
    {
      const char* exportStatus = mActiveExportStatusText.c_str();
      if (strcmp(pCtrl->As<ITextControl>()->GetStr(), exportStatus) != 0)
      {
        pCtrl->As<ITextControl>()->SetStr(exportStatus);
        pCtrl->SetDirty(false);
      }
    }

    if (mExportStatusFramesRemaining > 0)
    {
      --mExportStatusFramesRemaining;
      if (mExportStatusFramesRemaining == 0)
        mActiveExportStatusText.clear();
    }

    if (!exportAlertText.empty())
      GetUI()->ShowMessageBox(exportAlertText.c_str(), "Export Error", kMB_OK);
  }

  if (GetUI())
  {
    const bool playbackActive = mRiserPos.load(std::memory_order_relaxed) >= 0 ||
                                mHitPos.load(std::memory_order_relaxed) >= 0;
    const bool hasReadyPreviewExport = HasReadyPreviewExportData();

    if (auto* pCtrl = GetUI()->GetControlWithTag(kCtrlTagPreviewPlay))
    {
      const bool shouldDisable = !hasReadyPreviewExport;
      if (pCtrl->IsDisabled() != shouldDisable)
        pCtrl->SetDisabled(shouldDisable);

      const double activeValue = playbackActive ? 1.0 : 0.0;
      if (std::abs(pCtrl->GetValue() - activeValue) > 1e-6)
      {
        pCtrl->SetValue(activeValue);
        pCtrl->SetDirty(false);
      }
    }

    if (auto* pCtrl = GetUI()->GetControlWithTag(kCtrlTagPreviewStop))
    {
      const bool shouldDisable = !playbackActive;
      if (pCtrl->IsDisabled() != shouldDisable)
        pCtrl->SetDisabled(shouldDisable);

      if (std::abs(pCtrl->GetValue()) > 1e-6)
      {
        pCtrl->SetValue(0.0);
        pCtrl->SetDirty(false);
      }
    }

    if (auto* pCtrl = GetUI()->GetControlWithTag(kCtrlTagExportButton))
    {
      const bool exportInProgress = mExportUiState->mInProgress.load(std::memory_order_relaxed);
      const bool shouldDisable = !hasReadyPreviewExport || exportInProgress || renderPending;
      if (pCtrl->IsDisabled() != shouldDisable)
        pCtrl->SetDisabled(shouldDisable);

      const double activeValue = exportInProgress ? 1.0 : 0.0;
      if (std::abs(pCtrl->GetValue() - activeValue) > 1e-6)
      {
        pCtrl->SetValue(activeValue);
        pCtrl->SetDirty(false);
      }
    }
  }

  // Update waveform display
  if (GetUI())
  {
    auto* pWaveform = dynamic_cast<rvrse::WaveformControl*>(
      GetUI()->GetControlWithTag(kCtrlTagWaveformDisplay));
    auto* pHitPreview = dynamic_cast<rvrse::HitPreviewControl*>(
      GetUI()->GetControlWithTag(kCtrlTagHitPreview));
    if (pWaveform)
    {
      const auto riser = std::atomic_load(&mRiserBuffer);
      const auto playbackHit = std::atomic_load(&mPlaySample);
      const auto committedTrimRange = GetCommittedTrimRangeForSample(playbackHit);
      std::shared_ptr<rvrse::SampleData> sourceHit;

      {
        std::lock_guard<std::mutex> lock(mSampleMutex);
        sourceHit = mSourceSample;
      }

      // Feed riser data when pointer changes
      if (riser && riser->IsReady() && riser != mWaveformLastRiser)
      {
        const int nFrames = riser->NumFrames();
        mWaveformMonoBuf.resize(nFrames);
        for (int i = 0; i < nFrames; ++i)
          mWaveformMonoBuf[i] = (riser->mLeft[i] + riser->mRight[i]) * 0.5f;
        pWaveform->SetRiserData(mWaveformMonoBuf.data(), nFrames);
        mWaveformLastRiser = riser;
      }
      else if (!riser && mWaveformLastRiser)
      {
        pWaveform->SetRiserData(nullptr, 0);
        mWaveformLastRiser.reset();
      }

      // Feed committed trimmed hit data to the top waveform only when the armed sequence changes
      if (playbackHit && playbackHit->IsLoaded() && committedTrimRange.IsValid() &&
          (playbackHit != mWaveformLastCommittedHit ||
           committedTrimRange.mStartFrame != mWaveformLastCommittedTrimStart ||
           committedTrimRange.mEndFrameExclusive != mWaveformLastCommittedTrimEnd))
      {
        const int nFrames = committedTrimRange.NumFrames();
        mWaveformMonoBuf.resize(nFrames);
        for (int i = 0; i < nFrames; ++i)
        {
          const int sampleIdx = committedTrimRange.mStartFrame + i;
          mWaveformMonoBuf[i] = (playbackHit->mLeft[sampleIdx] +
                                (playbackHit->mNumChannels > 1 ? playbackHit->mRight[sampleIdx] : playbackHit->mLeft[sampleIdx])) * 0.5f;
        }
        pWaveform->SetHitData(mWaveformMonoBuf.data(), nFrames);
        mWaveformLastCommittedHit = playbackHit;
        mWaveformLastCommittedTrimStart = committedTrimRange.mStartFrame;
        mWaveformLastCommittedTrimEnd = committedTrimRange.mEndFrameExclusive;
      }
      else if ((!playbackHit || !committedTrimRange.IsValid()) && mWaveformLastCommittedHit)
      {
        pWaveform->SetHitData(nullptr, 0);
        mWaveformLastCommittedHit.reset();
        mWaveformLastCommittedTrimStart = -1;
        mWaveformLastCommittedTrimEnd = -1;
      }

      // Feed the lower/original hit preview from the full original sample
      if (pHitPreview && sourceHit && sourceHit->IsLoaded() && sourceHit != mWaveformLastSourceHit)
      {
        const int nFrames = sourceHit->NumFrames();
        mWaveformMonoBuf.resize(nFrames);
        for (int i = 0; i < nFrames; ++i)
          mWaveformMonoBuf[i] = (sourceHit->mLeft[i] +
                                (sourceHit->mNumChannels > 1 ? sourceHit->mRight[i] : sourceHit->mLeft[i])) * 0.5f;
        pHitPreview->SetData(mWaveformMonoBuf.data(), nFrames, sourceHit->mSampleRate);
        mWaveformLastSourceHit = sourceHit;
      }
      else if (pHitPreview && !sourceHit && mWaveformLastSourceHit)
      {
        pHitPreview->SetData(nullptr, 0, 0.0);
        mWaveformLastSourceHit.reset();
      }

      if (pHitPreview)
      {
        const double trimStartMs = GetParam(kParamTrimStartMs)->Value();
        const double trimEndMs = GetParam(kParamTrimEndMs)->Value();
        pHitPreview->SetCommittedTrimMs(trimStartMs, trimEndMs);
        pHitPreview->SetEditable(sourceHit && sourceHit->IsLoaded() &&
                                 rvrse::CanEditTrim(sourceHit->NumFrames(), sourceHit->mSampleRate, rvrse::kTrimMinRegionMs));
      }

      // Update visual volume and fade-in envelope
      pWaveform->SetRiserVolumeDb(static_cast<float>(GetParam(kParamRiserVolume)->Value()));
      pWaveform->SetHitVolumeDb(static_cast<float>(GetParam(kParamHitVolume)->Value()));
      pWaveform->SetFadeInFrac(static_cast<float>(GetParam(kParamFadeIn)->Value()) / 100.f);

      if (riser && committedTrimRange.IsValid())
      {
        pWaveform->SetSequenceTiming(
          riser->mBeatAnchorFrames,
          riser->HitStartFrame(),
          riser->mEffectiveReleaseFrames,
          riser->SequenceFrames(committedTrimRange.NumFrames())
        );
      }
      else
      {
        pWaveform->SetSequenceTiming(0, 0, 0, 0);
      }

      if (auto* pRelease = dynamic_cast<ReleaseKnobControl*>(
            GetUI()->GetControlWithTag(kCtrlTagRiserRelease)))
      {
        pRelease->SetLimited(
          riser && riser->IsReleaseLimited(),
          riser ? riser->mEffectiveReleaseFrames : 0,
          riser ? riser->mSampleRate : 0.0
        );
      }

      // Update playhead position
      if (riser && committedTrimRange.IsValid())
      {
        const int totalFrames = riser->SequenceFrames(committedTrimRange.NumFrames());
        if (totalFrames > 0)
        {
          float pos = -1.f;
          const int riserPos = mRiserPos.load(std::memory_order_relaxed);
          const int hitPos = mHitPos.load(std::memory_order_relaxed);
          if (riserPos >= 0)
            pos = static_cast<float>(riserPos) / static_cast<float>(totalFrames);
          else if (hitPos >= 0)
            pos = static_cast<float>(riser->HitStartFrame() + hitPos) / static_cast<float>(totalFrames);
          pWaveform->SetPlayheadPos(pos);
        }
      }
      else
      {
        pWaveform->SetPlayheadPos(-1.f);
      }
    }
  }
}
#endif

#if IPLUG_EDITOR
void RVRSE::ShowUnsupportedFormatError(const char* errorMessage)
{
  if (!GetUI()) return;

  ClearLoadedSampleState();
  QueueSampleLoadError(errorMessage);
}
#endif

void RVRSE::CommitLoadedSample(const std::shared_ptr<rvrse::SampleData>& newSample,
                               double requestedTrimStartMs, double requestedTrimEndMs,
                               double outputSampleRate, bool realSample)
{
    // Set first so the very first shape sent to the processor already knows whether the
    // sample riser layer is real or only the silent placeholder.
    mHasRealSample.store(realSample, std::memory_order_release);

    const auto sourceTrimRange = rvrse::ResolveTrimRangeFrames(
      newSample->NumFrames(), newSample->mSampleRate,
      requestedTrimStartMs, requestedTrimEndMs, rvrse::kTrimMinRegionMs
    );
    const double normalizedTrimStartMs = rvrse::TrimRangeToStartMs(sourceTrimRange, newSample->mSampleRate);
    const double normalizedTrimEndMs = rvrse::TrimRangeToEndMs(sourceTrimRange, newSample->NumFrames(), newSample->mSampleRate);

    auto playSample = BuildPlaybackSampleFromSource(newSample, outputSampleRate);
    const auto playbackTrimRange = playSample
      ? rvrse::ResolveTrimRangeFrames(
          playSample->NumFrames(), playSample->mSampleRate,
          normalizedTrimStartMs, normalizedTrimEndMs, rvrse::kTrimMinRegionMs)
      : rvrse::TrimRangeFrames {};
    if (playSample && playSample->IsLoaded())
    {
      const int fadeFrames = rvrse::TrimMsToFrames(rvrse::kTrimEdgeFadeMs, playSample->mSampleRate);
      rvrse::applyRegionEdgeFadeStereo(playSample->mLeft, playSample->mRight,
                                       playbackTrimRange.mStartFrame, playbackTrimRange.mEndFrameExclusive,
                                       fadeFrames);
    }

    const int sequenceId = mProcessor.setSample(newSample, normalizedTrimStartMs, normalizedTrimEndMs);
    mLatestRequestedSequenceId.store(sequenceId, std::memory_order_release);

    {
      std::lock_guard<std::mutex> lock(mSampleMutex);
      mSourceSample = newSample;
      mPendingPlaySample = playSample;
      mPendingTrimRangeRt = playbackTrimRange;
      mPendingSequenceId = sequenceId;
    }

    mLoadState.store(rvrse::ESampleLoadState::Ready);
    mLastTrimStartMs = normalizedTrimStartMs;
    mLastTrimEndMs = normalizedTrimEndMs;

    {
      WDL_String displayStr;
      displayStr.SetFormatted(256, "%s (%d Hz, %s, %.1fs)",
        newSample->mFileName.c_str(),
        static_cast<int>(newSample->mSampleRate),
        newSample->mNumChannels == 1 ? "mono" : "stereo",
        static_cast<double>(newSample->NumFrames()) / newSample->mSampleRate);

      std::lock_guard<std::mutex> lock(mStatusTextMutex);
      mPendingSampleStatusText = displayStr.Get();
      if (std::abs(requestedTrimStartMs - normalizedTrimStartMs) > 0.5 ||
          std::abs(requestedTrimEndMs - normalizedTrimEndMs) > 0.5)
      {
        mPendingTrimNormalization = {true, normalizedTrimStartMs, normalizedTrimEndMs};
      }
      if (!realSample)
        mPendingSampleStatusText = "No sample loaded (noise only)";
    }
}

void RVRSE::InstallPlaceholderSample()
{
  const double sr = GetSampleRate();
  if (sr <= 0.0 || mHasRealSample.load(std::memory_order_acquire))
    return;

  {
    std::lock_guard<std::mutex> lock(mSampleMutex);
    if (mSourceSample)
      return;
  }
  CommitLoadedSample(rvrse::MakePlaceholderSample(sr), 0.0, 0.0, sr, false);
}

void RVRSE::LoadUserNoiseFromFile(const char* filePath)
{
  if (!filePath || filePath[0] == '\0')
    return;

  mNoiseFilePath = filePath;
  std::string pathCopy(filePath);
  std::thread([this, pathCopy]() {
    auto result = rvrse::LoadSample(pathCopy);
    if (!result.success)
      return;
    auto noise = std::make_shared<rvrse::SampleData>(std::move(result.data));
    std::atomic_store(&mUserNoise, noise);
    mSelectCustomNoisePending.store(true, std::memory_order_release);
  }).detach();
}

void RVRSE::LoadSampleFromFile(const char* filePath, bool preserveTrim)
{
  mSampleFilePath = filePath;
  mLoadState.store(rvrse::ESampleLoadState::Loading);
  {
    std::lock_guard<std::mutex> lock(mStatusTextMutex);
    mPendingSampleStatusText = "Loading...";
    mLastSampleStatusText.clear();
  }

  // Update UI to show loading state
  if (GetUI())
  {
    if (auto* pCtrl = GetUI()->GetControlWithTag(kCtrlTagSampleName))
    {
      pCtrl->As<ITextControl>()->SetStr("Loading...");
      pCtrl->SetDirty(false);
    }
  }

  if (!preserveTrim)
  {
    GetParam(kParamTrimStartMs)->Set(0.0);
    GetParam(kParamTrimEndMs)->Set(0.0);
    if (GetUI())
    {
      SendParameterValueFromDelegate(kParamTrimStartMs, 0.0, false);
      SendParameterValueFromDelegate(kParamTrimEndMs, 0.0, false);
    }
    mLastTrimStartMs = 0.0;
    mLastTrimEndMs = 0.0;
  }

  const double requestedTrimStartMs = GetParam(kParamTrimStartMs)->Value();
  const double requestedTrimEndMs = GetParam(kParamTrimEndMs)->Value();
  const double outputSampleRate = GetSampleRate();

  // Do the actual loading on a background thread to avoid blocking the UI
  std::string pathCopy(filePath);
  std::thread([this, pathCopy, requestedTrimStartMs, requestedTrimEndMs, outputSampleRate]() {
    auto result = rvrse::LoadSample(pathCopy);

    if (result.success)
    {
      auto newSample = std::make_shared<rvrse::SampleData>(std::move(result.data));
      CommitLoadedSample(newSample, requestedTrimStartMs, requestedTrimEndMs, outputSampleRate, true);
    }
    else
    {
      QueueSampleLoadError(result.errorMessage.c_str(), true);
    }
  }).detach();
}

// --- State persistence (save/restore with DAW project) ---

// v1: legacy (params up to Riser Release not stored), v2: transition mode + params up to
// Riser Release, v3: adds reverb character, tension, gate, post tail, loudness, preset,
// v4: adds the "MY NOISE" file path and the noise / delay / reverb / FX parameters.
static constexpr int kStateChunkVersion = 4;

bool RVRSE::SerializeState(IByteChunk& chunk) const
{
  chunk.Put(&kStateChunkVersion);
  chunk.PutStr(mSampleFilePath.c_str());
  const int transitionMode = mLegacyTransition.load(std::memory_order_acquire) ? 1 : 0;
  chunk.Put(&transitionMode);
  chunk.PutStr(mNoiseFilePath.c_str());
  return SerializeParams(chunk);
}

int RVRSE::UnserializeState(const IByteChunk& chunk, int startPos)
{
  int version = 0;
  startPos = chunk.Get(&version, startPos);
  if (startPos < 0) return startPos;

  if (version < 1 || version > kStateChunkVersion)
    return -1;

  WDL_String pathStr;
  startPos = chunk.GetStr(pathStr, startPos);
  if (startPos < 0) return startPos;

  bool legacyTransition = version == 1;
  if (version >= 2)
  {
    int serializedMode = 0;
    startPos = chunk.Get(&serializedMode, startPos);
    if (startPos < 0) return startPos;
    legacyTransition = serializedMode != 0;
  }

  WDL_String noisePathStr;
  if (version >= 4)
  {
    startPos = chunk.GetStr(noisePathStr, startPos);
    if (startPos < 0) return startPos;
  }

  const int serializedParamCount = version == 1
    ? std::min(static_cast<int>(kParamRiserReleaseMs),
               (chunk.Size() - startPos) / static_cast<int>(sizeof(double)))
    : (version == 2 ? kNumParamsLegacyChunk
                    : (version == 3 ? kNumParamsChunkV3 : static_cast<int>(kNumParams)));

  std::array<double, kNumParams> restoredValues {};
  for (int paramIdx = 0; paramIdx < serializedParamCount; ++paramIdx)
  {
    startPos = chunk.Get(&restoredValues[static_cast<size_t>(paramIdx)], startPos);
    if (startPos < 0) return startPos;
  }

  mLegacyTransition.store(legacyTransition, std::memory_order_release);
  ENTER_PARAMS_MUTEX
  for (int paramIdx = 0; paramIdx < serializedParamCount; ++paramIdx)
    GetParam(paramIdx)->Set(restoredValues[static_cast<size_t>(paramIdx)]);
  if (version == 1)
    GetParam(kParamRiserReleaseMs)->Set(0.0);
  OnParamReset(EParamSource::kPresetRecall);
  LEAVE_PARAMS_MUTEX

  mLastRiserReleaseMs = GetParam(kParamRiserReleaseMs)->Value();
  const auto transitionMode = legacyTransition
    ? rvrse::ETransitionMode::LegacyAdaptive
    : rvrse::ETransitionMode::RiserRelease;
  mProcessor.setRiserRelease(
    GetParam(kParamRiserReleaseMs)->Value(), transitionMode, GetRenderingOffline()
  );

  if (noisePathStr.GetLength() > 0 && std::filesystem::is_regular_file(noisePathStr.Get()))
    LoadUserNoiseFromFile(noisePathStr.Get());

  const std::string restoredPath(pathStr.Get());
  if (!restoredPath.empty())
  {
    if (std::filesystem::is_regular_file(restoredPath))
    {
      LoadSampleFromFile(restoredPath.c_str(), true);
    }
    else
    {
      ClearLoadedSampleState();
      mSampleFilePath = restoredPath;
      mLoadState.store(rvrse::ESampleLoadState::Error);

      if (GetUI())
      {
        if (auto* pCtrl = GetUI()->GetControlWithTag(kCtrlTagSampleName))
        {
          WDL_String errStr;
          errStr.SetFormatted(256, "Missing: %s",
            rvrse::ExtractFileName(restoredPath).c_str());
          pCtrl->As<ITextControl>()->SetStr(errStr.Get());
          pCtrl->SetDirty(false);
        }
      }
    }
  }
  else
  {
    ClearLoadedSampleState();
  }

  return startPos;
}

#if IPLUG_DSP
void RVRSE::TriggerPlayback(int& riserPos,
                            int& hitPos,
                            const std::shared_ptr<rvrse::RiserData>& riser,
                            const std::shared_ptr<rvrse::SampleData>& hit,
                            int debugStage,
                            int velocity)
{
  mVelocityGain = std::clamp(static_cast<float>(velocity) / 127.0f, 0.0f, 1.0f);
  mRiserFadeRemaining = 0;
  mHitFadeRemaining = 0;
  mNoiseHitPos = -1;
  rvrse::stutterReset(mStutterState);

  if (riser && riser->IsReady())
  {
    riserPos = 0;
    hitPos = -1;

#ifndef NDEBUG
    if (debugStage == rvrse::kDebugNormal)
    {
      mSamplesFromNoteOn = 0;
      mHitOffset = riser->HitStartFrame();
    }
    else
    {
      mSamplesFromNoteOn = -1;
    }
#else
    mSamplesFromNoteOn = 0;
    mHitOffset = riser->HitStartFrame();
#endif
  }
  else if ((hit && hit->IsLoaded()) || mNoiseHitVoice)
  {
    riserPos = -1;
    mSamplesFromNoteOn = -1;
    hitPos = (mHitSourceMode != rvrse::kHitNoise && hit && hit->IsLoaded()) ? 0 : -1;
    if (mHitSourceMode != rvrse::kHitSample && mNoiseHitVoice && mNoiseHitVoice->IsLoaded())
      mNoiseHitPos = 0;
  }
}

void RVRSE::StopPlayback(int& riserPos, int& hitPos)
{
  if (riserPos >= 0)
    mRiserFadeRemaining = mFadeOutLength;
  if (hitPos >= 0 || mNoiseHitPos >= 0)
    mHitFadeRemaining = mFadeOutLength;

  mSamplesFromNoteOn = -1;
}

void RVRSE::ProcessBlock(sample** inputs, sample** outputs, int nFrames)
{
  const int nChans = NOutChansConnected();
  const double masterVol = GetParam(kParamMasterVol)->Value() / 100.0;
  auto stutterRateHz = static_cast<float>(GetParam(kParamStutterRate)->Value());
  float stutterDepth = static_cast<float>(GetParam(kParamStutterDepth)->Value());
  const float lush = static_cast<float>(GetParam(kParamLush)->Value() / 100.0);
  const int riserLengthIdx = static_cast<int>(GetParam(kParamRiserLength)->Value());
  // Bar-based lengths follow the host time signature (e.g. 3/4 → 3 beats per bar).
  int timeSigNum = 4;
  int timeSigDenom = 4;
  GetTimeSig(timeSigNum, timeSigDenom);
  const double beatsPerBar = rvrse::BeatsPerBarFromTimeSig(timeSigNum, timeSigDenom);
  const double riserLengthBeats = rvrse::ResolveRiserLengthBeats(riserLengthIdx, beatsPerBar);
  const float fadeInPct = static_cast<float>(GetParam(kParamFadeIn)->Value() / 100.0);
  const float riserVolumeGain = std::pow(10.0f, static_cast<float>(GetParam(kParamRiserVolume)->Value()) / 20.0f);
  const float hitVolumeGain = std::pow(10.0f, static_cast<float>(GetParam(kParamHitVolume)->Value()) / 20.0f);
#ifndef NDEBUG
  const auto debugStage = static_cast<rvrse::EDebugStage>(
    static_cast<int>(GetParam(kParamDebugStage)->Value()));
#else
  constexpr auto debugStage = rvrse::kDebugNormal;
#endif
  const auto stretchQuality = static_cast<rvrse::EStretchQuality>(
    static_cast<int>(GetParam(kParamStretchQuality)->Value()));
  const double sr = GetSampleRate();

  // Read host BPM and propagate to the offline pipeline when it changes.
  // GetTempo() reads from the host-provided ITimeInfo (populated each block).
  const double hostBPM = rvrse::ResolveEffectiveBpm(GetParam(kParamManualBpm)->Value(), GetTempo());
  const bool offline = GetRenderingOffline();
  if (hostBPM > 0.0 && std::abs(hostBPM - mLastBPM) > 0.01)
  {
    mLastBPM = hostBPM;
    mProcessor.setBPM(hostBPM, offline);
  }

  // Propagate Lush to the offline processor (triggers reverb rebuild)
  if (std::abs(lush - mLastLush) > 1e-4f)
  {
    mLastLush = lush;
    mProcessor.setLush(lush);
  }

  // Propagate Riser Length to the offline processor (triggers stretch rebuild).
  // Pass offline flag so the processor uses synchronous stretch during bounce.
  if (std::abs(riserLengthBeats - mLastRiserLength) > 1e-6)
  {
    mLastRiserLength = riserLengthBeats;
    mProcessor.setRiserLength(riserLengthBeats, offline);
  }

  // Propagate Riser Release when it changed by host automation (UI gestures go through
  // CommitRiserRelease, which also sets the processor directly). Idempotent in the processor.
  const double riserReleaseMs = GetParam(kParamRiserReleaseMs)->Value();
  if (std::abs(riserReleaseMs - mLastRiserReleaseMs) > 0.5)
  {
    mLastRiserReleaseMs = riserReleaseMs;
    mLegacyTransition.store(false, std::memory_order_release);
    mProcessor.setRiserRelease(riserReleaseMs, rvrse::ETransitionMode::RiserRelease, offline);
  }

  // Propagate reverb character (triggers reverb rebuild if changed)
  const int reverbCharacter = std::clamp(
    static_cast<int>(GetParam(kParamReverbCharacter)->Value()), 0, rvrse::kNumReverbCharacters - 1);
  if (reverbCharacter != mLastReverbCharacter)
  {
    mLastReverbCharacter = reverbCharacter;
    mProcessor.setReverbCharacter(static_cast<rvrse::EReverbCharacter>(reverbCharacter));
  }

  // Propagate shaping (tension LFO, last-bar gate, post tail, loudness). Only on change,
  // so the processor's mutex is not touched every block.
  {
    rvrse::ShapeSettings shape;
    shape.mTensionTarget = static_cast<rvrse::ETensionTarget>(
      static_cast<int>(GetParam(kParamTensionTarget)->Value()));
    shape.mTensionRateIdx = static_cast<int>(GetParam(kParamTensionRate)->Value());
    shape.mTensionDepth = static_cast<float>(GetParam(kParamTensionDepth)->Value() / 100.0);
    shape.mGateRegion = static_cast<rvrse::EGateRegion>(
      static_cast<int>(GetParam(kParamGateRegion)->Value()));
    shape.mGateRateIdx = static_cast<int>(GetParam(kParamGateRate)->Value());
    shape.mPostTail = GetParam(kParamPostTail)->Value() >= 0.5;
    shape.mLoudness = static_cast<rvrse::ELoudnessMode>(
      static_cast<int>(GetParam(kParamLoudness)->Value()));
    shape.mBeatsPerBar = beatsPerBar;

    // FX page / layer switches
    shape.mLfoShape = static_cast<rvrse::ELfoShape>(
      std::clamp(static_cast<int>(GetParam(kParamLfoShape)->Value()), 0, rvrse::kNumLfoShapes - 1));
    shape.mLfoFilterType = static_cast<rvrse::EFxFilterType>(
      std::clamp(static_cast<int>(GetParam(kParamLfoFilterType)->Value()), 0, rvrse::kNumFxFilterTypes - 1));
    // The sample riser is silent while only the placeholder sample exists.
    shape.mRiserOn = GetParam(kParamRiserOn)->Value() >= 0.5 && mHasRealSample.load(std::memory_order_acquire);
    shape.mFxOn = GetParam(kParamFxOn)->Value() >= 0.5;
    shape.mFxApplyRiser = GetParam(kParamFxApplyRiser)->Value() >= 0.5;
    shape.mFxApplyNoise = GetParam(kParamFxApplyNoise)->Value() >= 0.5;

    // Reverb extras
    shape.mReverbFx.mDecay = static_cast<float>(GetParam(kParamRevDecay)->Value() / 100.0);
    shape.mReverbFx.mPreDelayMs = static_cast<float>(GetParam(kParamRevPreDelay)->Value());
    shape.mReverbFx.mLowCutHz = static_cast<float>(GetParam(kParamRevLowCut)->Value());
    shape.mReverbFx.mHighCutHz = static_cast<float>(GetParam(kParamRevHighCut)->Value());
    shape.mReverbFx.mMix = static_cast<float>(GetParam(kParamRevMix)->Value() / 100.0);

    // Delay
    shape.mDelay.mType = static_cast<rvrse::EDelayType>(
      std::clamp(static_cast<int>(GetParam(kParamDelayType)->Value()), 0, rvrse::kNumDelayTypes - 1));
    shape.mDelay.mSync = GetParam(kParamDelaySync)->Value() >= 0.5;
    shape.mDelay.mNoteIdx = static_cast<int>(GetParam(kParamDelayNote)->Value());
    shape.mDelay.mTimeMs = GetParam(kParamDelayMs)->Value();
    shape.mDelay.mFeedback = static_cast<float>(GetParam(kParamDelayFeedback)->Value() / 100.0);
    shape.mDelay.mLowCutHz = static_cast<float>(GetParam(kParamDelayLowCut)->Value());
    shape.mDelay.mHighCutHz = static_cast<float>(GetParam(kParamDelayHighCut)->Value());
    shape.mDelay.mMix = static_cast<float>(GetParam(kParamDelayMix)->Value() / 100.0);

    // Noise riser layer
    const auto userNoise = std::atomic_load(&mUserNoise);
    shape.mNoise.mEnabled = GetParam(kParamNoiseOn)->Value() >= 0.5;
    shape.mNoise.mType = static_cast<rvrse::ENoiseType>(
      std::clamp(static_cast<int>(GetParam(kParamNoiseType)->Value()), 0, rvrse::kNumNoiseTypes - 1));
    shape.mNoise.mFilter = static_cast<rvrse::EFxFilterType>(
      std::clamp(static_cast<int>(GetParam(kParamNoiseFilterType)->Value()), 0, rvrse::kNumFxFilterTypes - 1));
    shape.mNoise.mStartHz = static_cast<float>(GetParam(kParamNoiseStartHz)->Value());
    shape.mNoise.mEndHz = static_cast<float>(GetParam(kParamNoiseEndHz)->Value());
    shape.mNoise.mResonance = static_cast<float>(GetParam(kParamNoiseResonance)->Value() / 100.0);
    shape.mNoise.mSlopeIdx = static_cast<int>(GetParam(kParamNoiseSlope)->Value());
    shape.mNoise.mDrive = static_cast<float>(GetParam(kParamNoiseDrive)->Value() / 100.0);
    shape.mNoise.mCurve = static_cast<rvrse::ENoiseCurve>(
      std::clamp(static_cast<int>(GetParam(kParamNoiseCurve)->Value()), 0, rvrse::kNumNoiseCurves - 1));
    shape.mNoise.mLengthIdx = static_cast<int>(GetParam(kParamNoiseLength)->Value());
    shape.mNoise.mGain = std::pow(10.0f, static_cast<float>(GetParam(kParamNoiseVolume)->Value()) / 20.0f);
    shape.mNoise.mGrow = static_cast<float>(GetParam(kParamNoiseGrow)->Value() / 100.0);
    shape.mNoise.mWobble = static_cast<float>(GetParam(kParamNoiseWobble)->Value() / 100.0);
    shape.mNoise.mMotion = static_cast<float>(GetParam(kParamNoiseMotion)->Value() / 100.0);
    shape.mNoise.mFxReverb = GetParam(kParamNoiseFxReverb)->Value() >= 0.5;
    shape.mNoise.mFxDelay = GetParam(kParamNoiseFxDelay)->Value() >= 0.5;
    shape.mNoise.mUserNoise = userNoise;

    if (!mHasLastShape || !rvrse::SameShape(shape, mLastShape))
    {
      mHasLastShape = true;
      mLastShape = shape;
      mProcessor.setShape(shape, offline);
    }
  }

  // Propagate the noise hit settings (rendered on a background thread; only on change).
  const auto hitSource = static_cast<rvrse::EHitSource>(
    std::clamp(static_cast<int>(GetParam(kParamHitSource)->Value()), 0, rvrse::kNumHitSources - 1));
  {
    rvrse::NoiseHitSettings noiseHit;
    noiseHit.mSource = hitSource;
    noiseHit.mShape = static_cast<rvrse::ENoiseHitShape>(
      std::clamp(static_cast<int>(GetParam(kParamNHitShape)->Value()), 0, rvrse::kNumNoiseHitShapes - 1));
    noiseHit.mAttack = static_cast<float>(GetParam(kParamNHitAttack)->Value() / 100.0);
    noiseHit.mSub = static_cast<float>(GetParam(kParamNHitSub)->Value() / 100.0);
    noiseHit.mSubPitchHz = static_cast<float>(GetParam(kParamNHitSubPitch)->Value());
    noiseHit.mDecayIdx = static_cast<int>(GetParam(kParamNHitDecay)->Value());
    noiseHit.mNoiseType = static_cast<rvrse::ENoiseType>(
      std::clamp(static_cast<int>(GetParam(kParamNoiseType)->Value()), 0, rvrse::kNumNoiseTypes - 1));
    noiseHit.mUserNoise = std::atomic_load(&mUserNoise);

    const bool bpmChanged = std::abs(hostBPM - mLastNoiseHitBpm) > 1e-9;
    if (!mHasLastNoiseHit || bpmChanged || !rvrse::SameNoiseHit(noiseHit, mLastNoiseHit))
    {
      mHasLastNoiseHit = true;
      mLastNoiseHit = noiseHit;
      mLastNoiseHitBpm = hostBPM;
      mProcessor.setNoiseHit(noiseHit, hostBPM);
    }
  }
  const auto noiseHitBuffer = mProcessor.peekNoiseHit();
  mNoiseHitVoice = noiseHitBuffer;
  mHitSourceMode = hitSource;

  // Propagate Stretch Quality (triggers stretch rebuild if changed)
  if (stretchQuality != mLastStretchQuality)
  {
    mLastStretchQuality = stretchQuality;
    mProcessor.setStretchQuality(stretchQuality, offline);
  }

  // Check if a new riser buffer is ready from the offline pipeline (lock-free).
  // Sequence changes (sample/trim) commit the hit source + trim bounds together
  // with the matching riser; ordinary offline rebuilds only swap the riser.
  if (mProcessor.isNewRiserReady() && mRiserPos < 0 && mHitPos < 0)
  {
    const auto pendingRiser = mProcessor.peekRiser();
    std::shared_ptr<rvrse::SampleData> pendingPlaySample;
    rvrse::TrimRangeFrames pendingTrimRange;
    int pendingSequenceId = 0;

    {
      std::lock_guard<std::mutex> lock(mSampleMutex);
      pendingPlaySample = mPendingPlaySample;
      pendingTrimRange = mPendingTrimRangeRt;
      pendingSequenceId = mPendingSequenceId;
    }

    if (pendingRiser && pendingRiser->IsReady() &&
        pendingSequenceId > 0 &&
        pendingPlaySample && pendingPlaySample->IsLoaded() &&
        pendingRiser->mSequenceId == pendingSequenceId)
    {
      std::atomic_store(&mPlaySample, pendingPlaySample);
      mCommittedTrimStartFrame.store(pendingTrimRange.mStartFrame, std::memory_order_release);
      mCommittedTrimEndFrame.store(pendingTrimRange.mEndFrameExclusive, std::memory_order_release);
      mCommittedSequenceId.store(pendingSequenceId, std::memory_order_release);
      std::atomic_store(&mRiserBuffer, mProcessor.consumeRiser());

      {
        std::lock_guard<std::mutex> lock(mSampleMutex);
        if (mPendingSequenceId == pendingSequenceId)
        {
          mPendingPlaySample.reset();
          mPendingTrimRangeRt = {};
          mPendingSequenceId = 0;
        }
      }

      mSamplesFromNoteOn = -1;
    }
    else if (pendingRiser && pendingRiser->IsReady() &&
             pendingRiser->mSequenceId == mCommittedSequenceId.load(std::memory_order_acquire))
    {
      std::atomic_store(&mRiserBuffer, mProcessor.consumeRiser());
    }
  }

  // Get local pointers — no further locking needed
  const auto hit = std::atomic_load(&mPlaySample);
  const auto riser = std::atomic_load(&mRiserBuffer);

  // Local copies of atomic positions for the per-sample loop (avoids atomic
  // loads on every access; written back after the loop for UI thread visibility)
  int riserPos = mRiserPos.load(std::memory_order_relaxed);
  int hitPos   = mHitPos.load(std::memory_order_relaxed);
  const int hitTrimStart = mCommittedTrimStartFrame.load(std::memory_order_relaxed);
  const int hitTrimEnd = mCommittedTrimEndFrame.load(std::memory_order_relaxed);
  const int hitTrimLength = std::max(0, hitTrimEnd - hitTrimStart);

  PreviewCommand previewCommand;
  while (mPreviewCommandQueue.Pop(previewCommand))
  {
    if (previewCommand.type == PreviewCommand::EType::Play)
      TriggerPlayback(riserPos, hitPos, riser, hit, static_cast<int>(debugStage), previewCommand.velocity);
    else
      StopPlayback(riserPos, hitPos);
  }

  for (int s = 0; s < nFrames; s++)
  {
    // Process MIDI events at this sample offset
    while (!mMidiQueue.Empty() && mMidiQueue.Peek().mOffset <= s)
    {
      const IMidiMsg& msg = mMidiQueue.Peek();

      if (msg.StatusMsg() == IMidiMsg::kNoteOn && msg.Velocity() > 0)
      {
        TriggerPlayback(riserPos, hitPos, riser, hit, static_cast<int>(debugStage), msg.Velocity());
      }
      else if (msg.StatusMsg() == IMidiMsg::kNoteOff ||
               (msg.StatusMsg() == IMidiMsg::kNoteOn && msg.Velocity() == 0))
      {
        StopPlayback(riserPos, hitPos);
      }

      else if (msg.StatusMsg() == IMidiMsg::kControlChange)
      {
        const IMidiMsg::EControlChangeMsg cc = msg.ControlChangeIdx();

        if (cc == static_cast<IMidiMsg::EControlChangeMsg>(rvrse::CC_STUTTER_RATE))
        {
          const double val = msg.ControlChange(cc) * rvrse::kStutterRateMaxHz;
          GetParam(kParamStutterRate)->Set(val);
          mCCParamQueue.Push({kParamStutterRate, val});
          stutterRateHz = static_cast<float>(val);
        }
        else if (cc == static_cast<IMidiMsg::EControlChangeMsg>(rvrse::CC_STUTTER_DEPTH))
        {
          const double val = msg.ControlChange(cc);
          GetParam(kParamStutterDepth)->Set(val);
          mCCParamQueue.Push({kParamStutterDepth, val});
          stutterDepth = static_cast<float>(val);
        }
      }

      mMidiQueue.Remove();
    }

    // --- Generate riser/debug output ---
    float riserL = 0.0f;
    float riserR = 0.0f;

    if (riserPos >= 0 && riser && riser->IsReady())
    {
      const float* bufL = riser->mLeft.data();
      const float* bufR = riser->mRight.data();
      int bufLen = riser->NumFrames();

#ifndef NDEBUG
      // Select the active buffer based on debug stage
      if (debugStage == rvrse::kDebugReverbed && riser->ReverbedFrames() > 0)
      {
        bufL = riser->mReverbedL.data();
        bufR = riser->mReverbedR.data();
        bufLen = riser->ReverbedFrames();
      }
      else if (debugStage == rvrse::kDebugReversed && riser->ReversedFrames() > 0)
      {
        bufL = riser->mReversedL.data();
        bufR = riser->mReversedR.data();
        bufLen = riser->ReversedFrames();
      }
#endif

      const int fadeInReferenceFrames = debugStage == rvrse::kDebugNormal ||
                                        debugStage == rvrse::kDebugRiserOnly
        ? riser->mBeatAnchorFrames
        : bufLen;
      const int fadeInLen = static_cast<int>(
        static_cast<float>(fadeInReferenceFrames) * fadeInPct
      );

      if (riserPos < bufLen)
      {
        riserL = bufL[riserPos];
        riserR = bufR[riserPos];

#ifndef NDEBUG
        const bool isDebugRaw = (debugStage == rvrse::kDebugReverbed ||
                                 debugStage == rvrse::kDebugReversed);
#else
        constexpr bool isDebugRaw = false;
#endif

        if (!isDebugRaw)
        {
          // Apply fade-in envelope over the first fadeInPct of the buffer
          if (fadeInPct > 0.0f && fadeInLen > 1 && riserPos < fadeInLen)
          {
            const float fadeGain = static_cast<float>(riserPos) / static_cast<float>(fadeInLen - 1);
            riserL *= fadeGain;
            riserR *= fadeGain;
          }

          riserL *= mVelocityGain * riserVolumeGain;
          riserR *= mVelocityGain * riserVolumeGain;

          // Apply stutter gate (per-sample, MIDI CC responsive)
          const float stutterGain = rvrse::stutterProcess(
            mStutterState, stutterRateHz, stutterDepth, sr);
          riserL *= stutterGain;
          riserR *= stutterGain;
        }
        else
        {
          // Debug raw modes: only velocity gain (no fade-in, stutter, or riser volume)
          riserL *= mVelocityGain;
          riserR *= mVelocityGain;
        }

        if (mRiserFadeRemaining > 0)
        {
          const float fadeGain = static_cast<float>(mRiserFadeRemaining) / static_cast<float>(mFadeOutLength);
          riserL *= fadeGain;
          riserR *= fadeGain;
          mRiserFadeRemaining--;
          if (mRiserFadeRemaining == 0) riserPos = -1;
        }

        if (riserPos >= 0) riserPos++;
      }
      else
      {
        // Buffer finished naturally
        riserPos = -1;
      }
    }

    // --- Check if it's time to fire the hit (sample voice and / or noise voice) ---
    const bool sampleHitOn = mHitSourceMode != rvrse::kHitNoise;
    const bool noiseHitOn = mHitSourceMode != rvrse::kHitSample &&
                            mNoiseHitVoice && mNoiseHitVoice->IsLoaded();
    if (mSamplesFromNoteOn >= 0 && hitPos < 0 && mNoiseHitPos < 0)
    {
      if (mSamplesFromNoteOn >= mHitOffset)
      {
        if (sampleHitOn && hit && hit->IsLoaded() && hitTrimLength > 0)
          hitPos = 0; // Fire the sample hit!
        if (noiseHitOn)
          mNoiseHitPos = 0; // Fire the noise hit!
      }
      mSamplesFromNoteOn++;
    }

    // --- Generate hit output (shared fade-out for both hit voices) ---
    float hitL = 0.0f;
    float hitR = 0.0f;
    const bool hitFading = mHitFadeRemaining > 0;
    const float hitFadeGain = hitFading
      ? static_cast<float>(mHitFadeRemaining) / static_cast<float>(mFadeOutLength)
      : 1.0f;

    if (hitPos >= 0 && hit && hit->IsLoaded())
    {
      if (hitPos < hitTrimLength)
      {
        const int sampleIdx = hitTrimStart + hitPos;
        hitL = hit->mLeft[sampleIdx] * mVelocityGain * hitVolumeGain * hitFadeGain;
        hitR = hit->mRight[sampleIdx] * mVelocityGain * hitVolumeGain * hitFadeGain;
        hitPos++;
      }
      else
      {
        // Sample hit finished naturally
        hitPos = -1;
        if (mNoiseHitPos < 0)
          mSamplesFromNoteOn = -1;
      }
    }

    if (mNoiseHitPos >= 0 && mNoiseHitVoice && mNoiseHitVoice->IsLoaded())
    {
      if (mNoiseHitPos < mNoiseHitVoice->NumFrames())
      {
        hitL += mNoiseHitVoice->mLeft[mNoiseHitPos] * mVelocityGain * hitVolumeGain * hitFadeGain;
        hitR += mNoiseHitVoice->mRight[mNoiseHitPos] * mVelocityGain * hitVolumeGain * hitFadeGain;
        mNoiseHitPos++;
      }
      else
      {
        // Noise hit finished naturally
        mNoiseHitPos = -1;
        if (hitPos < 0)
          mSamplesFromNoteOn = -1;
      }
    }

    if (hitFading)
    {
      mHitFadeRemaining--;
      if (mHitFadeRemaining == 0)
      {
        hitPos = -1;
        mNoiseHitPos = -1;
      }
    }

    // --- Mix and output (additive — both voices have independent volume) ---
    const float outL = (riserL + hitL) * static_cast<float>(masterVol);
    const float outR = (riserR + hitR) * static_cast<float>(masterVol);

    if (nChans >= 1) outputs[0][s] = outL;
    if (nChans >= 2) outputs[1][s] = outR;
  }

  // Write back local position copies so UI thread can read them
  mRiserPos.store(riserPos, std::memory_order_relaxed);
  mHitPos.store(hitPos, std::memory_order_relaxed);

  mMidiQueue.Flush(nFrames);
}

void RVRSE::ProcessMidiMsg(const IMidiMsg& msg)
{
  ++mMidiActivityCounter;
  mMidiQueue.Add(msg);
}

void RVRSE::OnReset()
{
  mMidiQueue.Resize(GetBlockSize());
  // Compute fade-out length from sample rate (e.g., 5ms at 44100 Hz = 220 samples)
  mFadeOutLength = std::max(1, static_cast<int>(GetSampleRate() * rvrse::kNoteOffFadeMs / 1000.0));

  // Update the offline pipeline with the current sample rate
  mProcessor.setSampleRate(GetSampleRate());

  // No sample yet: run on the silent placeholder so the noise riser / noise hit work.
  if (mLoadState.load() == rvrse::ESampleLoadState::Empty)
    InstallPlaceholderSample();
}
#endif
