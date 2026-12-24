/*
 * RINGS: a resonator engine for the Deluge, ported from Mutable Instruments Rings.
 *
 * Portions Copyright 2015 Emilie Gillet (Mutable Instruments Rings and stmlib, MIT licence: see rings.h).
 * Deluge port Copyright © 2026 thisisbribery.
 *
 * What was changed for the Deluge, to make one Rings voice cost about what one Deluge synth voice does:
 * - One Rings voice per Deluge voice, at 44.1 kHz, with the internal exciter. The models are set up as Rings sets each
 *   voice up at 2-voice polyphony: 4 strings for the sympathetic and chord models (Bryan Noll's chord table, which
 *   Rings ships with), 1 string for the inharmonic string. The modal resonator has 24 modes (Rings has 28 at 2 voices,
 *   12 at 4).
 * - A voice always works out 64 samples (a run) at a time, whatever the Deluge asks for, and keeps what's left over for
 *   the next buffer: the settings are looked at once per run, and every loop is whole vectors. What the settings make
 *   is kept until a control or the note moves.
 * - A string only reads what it wrote a period ago, so while its delay holds still it runs a whole run at a time on
 *   NEON, stage by stage: the delay's interpolation and the damping are short FIRs, and the damping's low pass (and the
 *   exciter's) works out eight samples from the eight that come in and its two states (LowPass). A string with less
 *   than a run in it goes in pieces as long as it is. Its delay line runs forwards. A delay that glides is followed
 *   every four samples, one that noise or the curved bridge moves every sample; the curved bridge's own feedback is
 *   worked out four samples ahead from where the last one bent the string to.
 * - The modes are Rings' own band passes (stmlib's TPT state variable filter), rewritten as the equivalent direct form
 *   biquads, which share their (x[n] - x[n-2]) numerator, and run four at a time on NEON. The lowest four keep their
 *   poles as small offsets from 2 and 1 so low notes stay in tune in single precision. Modes that have died away rest.
 * - The FM voice runs in whole numbers with a sine table; its envelopes step once per run and ramp between, or
 *   every eight samples while a note starts.
 *   Its envelope follower, which only ever hears the bow's white noise here, follows towards what Rings' Follower reads
 *   from white noise.
 * - The sympathetic strings hear the struck string one sample late rather than a block late. The lowest string is
 *   about 21.5 Hz: Rings' sample rate conversion for lower strings is left out. A new voice's strings start at their
 *   pitch rather than gliding from 220 Hz.
 * - Coefficients are worked out only when what they come from changes; for a small move of the pitch (vibrato) only the
 *   delay follows at once.
 * - Rings' limiter follows its peak eight samples at a time.
 * - Rings' note filter, stereo outputs and reverb are left out. Mono is Rings' 2-voice mix: odd minus even modes,
 *   string minus pickup.
 * - Bow: filtered noise into the exciter path for as long as the voice plays. Drive: gain into the soft clipper.
 * - Delay lines aren't cleared for a new note: what hasn't been written yet reads as silence.
 */

#include "dsp/drum_synth/rings.h"
#include "definitions.h"
#include "dsp/drum_synth/drum_synth.h"
#include "dsp/drum_synth/sine_q31.h"
#include "processing/engines/cpu_probe.h"
#include "util/fixedpoint.h"

#include <algorithm>
#include <arm_neon.h>
#include <array>
#include <bit>
#include <cmath>
#include <cstring>
#include <type_traits>

namespace deluge::dsp::drum_synth::rings {

namespace {

constexpr float kSampleRate = 44100.f;
constexpr int32_t kRunBits = 6;
constexpr int32_t kRun = 1 << kRunBits; ///< Samples a voice works out at a time,
constexpr int32_t kLongRun = 2 * kRun;  ///< or, while a string or two hold still, two runs in one
constexpr int32_t kBlock = 24;          ///< Rings' control rate block
constexpr int32_t kMaxModes = 24;
constexpr int32_t kModeGroups = kMaxModes / 4;
constexpr int32_t kNumStrings = 4;
constexpr int32_t kLineBits = 11;
constexpr int32_t kLineSize = 1 << kLineBits; ///< 2048, as Rings
constexpr uint32_t kLineMask = kLineSize - 1;
/// The first samples again at the end, so a run read across the end of a line reads in one go
constexpr int32_t kLineGuard = kLongRun + kRun;
/// Each line's place in memory, a quarter of a cache way (2 KB) further on than a whole number of ways, so the strings'
/// write positions don't land in the same few sets of the A9's 4-way L1.
constexpr int32_t kLineStride = kLineSize + 512;
/// The dispersion's all pass needs under half of the longest string
constexpr int32_t kStretchSize = 1024;
constexpr uint32_t kStretchMask = kStretchSize - 1;
constexpr int32_t kPluckSize = 256;
constexpr int32_t kHoldoff = 4410; ///< A strike has this long to be heard
constexpr float kEndLevel = 3e-3f; ///< and the voice is over once its peaks are under this
constexpr float kPi = 3.14159265358979f;

// Rings' tables (rings/resources.cc)
constexpr std::array<float, 257> kStiffness{{
    -6.250000000e-02f, -6.152343750e-02f, -6.054687500e-02f, -5.957031250e-02f, -5.859375000e-02f, -5.761718750e-02f,
    -5.664062500e-02f, -5.566406250e-02f, -5.468750000e-02f, -5.371093750e-02f, -5.273437500e-02f, -5.175781250e-02f,
    -5.078125000e-02f, -4.980468750e-02f, -4.882812500e-02f, -4.785156250e-02f, -4.687500000e-02f, -4.589843750e-02f,
    -4.492187500e-02f, -4.394531250e-02f, -4.296875000e-02f, -4.199218750e-02f, -4.101562500e-02f, -4.003906250e-02f,
    -3.906250000e-02f, -3.808593750e-02f, -3.710937500e-02f, -3.613281250e-02f, -3.515625000e-02f, -3.417968750e-02f,
    -3.320312500e-02f, -3.222656250e-02f, -3.125000000e-02f, -3.027343750e-02f, -2.929687500e-02f, -2.832031250e-02f,
    -2.734375000e-02f, -2.636718750e-02f, -2.539062500e-02f, -2.441406250e-02f, -2.343750000e-02f, -2.246093750e-02f,
    -2.148437500e-02f, -2.050781250e-02f, -1.953125000e-02f, -1.855468750e-02f, -1.757812500e-02f, -1.660156250e-02f,
    -1.562500000e-02f, -1.464843750e-02f, -1.367187500e-02f, -1.269531250e-02f, -1.171875000e-02f, -1.074218750e-02f,
    -9.765625000e-03f, -8.789062500e-03f, -7.812500000e-03f, -6.835937500e-03f, -5.859375000e-03f, -4.882812500e-03f,
    -3.906250000e-03f, -2.929687500e-03f, -1.953125000e-03f, -9.765625000e-04f, 0.000000000e+00f,  0.000000000e+00f,
    0.000000000e+00f,  0.000000000e+00f,  0.000000000e+00f,  0.000000000e+00f,  0.000000000e+00f,  0.000000000e+00f,
    0.000000000e+00f,  0.000000000e+00f,  0.000000000e+00f,  0.000000000e+00f,  0.000000000e+00f,  6.029410294e-05f,
    3.672617230e-04f,  6.835957809e-04f,  1.009582073e-03f,  1.345515115e-03f,  1.691698412e-03f,  2.048444725e-03f,
    2.416076364e-03f,  2.794925468e-03f,  3.185334315e-03f,  3.587655624e-03f,  4.002252878e-03f,  4.429500650e-03f,
    4.869784943e-03f,  5.323503537e-03f,  5.791066350e-03f,  6.272895808e-03f,  6.769427226e-03f,  7.281109202e-03f,
    7.808404022e-03f,  8.351788076e-03f,  8.911752293e-03f,  9.488802580e-03f,  1.008346028e-02f,  1.069626264e-02f,
    1.132776331e-02f,  1.197853283e-02f,  1.264915914e-02f,  1.334024813e-02f,  1.405242417e-02f,  1.478633069e-02f,
    1.554263074e-02f,  1.632200761e-02f,  1.712516545e-02f,  1.795282987e-02f,  1.880574864e-02f,  1.968469234e-02f,
    2.059045506e-02f,  2.152385512e-02f,  2.248573583e-02f,  2.347696619e-02f,  2.449844176e-02f,  2.555108540e-02f,
    2.663584813e-02f,  2.775370999e-02f,  2.890568094e-02f,  3.009280173e-02f,  3.131614488e-02f,  3.257681565e-02f,
    3.387595299e-02f,  3.521473064e-02f,  3.659435812e-02f,  3.801608189e-02f,  3.948118641e-02f,  4.099099536e-02f,
    4.254687278e-02f,  4.415022437e-02f,  4.580249868e-02f,  4.750518848e-02f,  4.925983210e-02f,  5.106801479e-02f,
    5.293137017e-02f,  5.485158172e-02f,  5.683038428e-02f,  5.886956562e-02f,  6.097096806e-02f,  6.313649016e-02f,
    6.536808837e-02f,  6.766777886e-02f,  7.003763933e-02f,  7.247981084e-02f,  7.499649981e-02f,  7.758997998e-02f,
    8.026259446e-02f,  8.301675786e-02f,  8.585495846e-02f,  8.877976048e-02f,  9.179380636e-02f,  9.489981918e-02f,
    9.810060511e-02f,  1.013990559e-01f,  1.047981517e-01f,  1.083009634e-01f,  1.119106556e-01f,  1.156304895e-01f,
    1.194638260e-01f,  1.234141283e-01f,  1.274849653e-01f,  1.316800149e-01f,  1.360030671e-01f,  1.404580277e-01f,
    1.450489216e-01f,  1.497798965e-01f,  1.546552266e-01f,  1.596793166e-01f,  1.648567056e-01f,  1.701920711e-01f,
    1.756902336e-01f,  1.813561603e-01f,  1.871949702e-01f,  1.932119385e-01f,  1.994125013e-01f,  2.058022605e-01f,
    2.123869891e-01f,  2.191726361e-01f,  2.261653322e-01f,  2.333713949e-01f,  2.407973346e-01f,  2.484498605e-01f,
    2.563358863e-01f,  2.644625367e-01f,  2.728371538e-01f,  2.814673039e-01f,  2.903607839e-01f,  2.995256288e-01f,
    3.089701187e-01f,  3.187027863e-01f,  3.287324247e-01f,  3.390680953e-01f,  3.497191360e-01f,  3.606951697e-01f,
    3.720061128e-01f,  3.836621843e-01f,  3.956739150e-01f,  4.080521572e-01f,  4.208080940e-01f,  4.339532500e-01f,
    4.474995013e-01f,  4.614590865e-01f,  4.758446177e-01f,  4.906690914e-01f,  5.059459012e-01f,  5.216888491e-01f,
    5.379121581e-01f,  5.546304856e-01f,  5.718589358e-01f,  5.896130741e-01f,  6.079089407e-01f,  6.267630651e-01f,
    6.461924814e-01f,  6.662147434e-01f,  6.868479405e-01f,  7.081107139e-01f,  7.300222738e-01f,  7.526024164e-01f,
    7.758715422e-01f,  7.998506739e-01f,  8.245614757e-01f,  8.500262730e-01f,  8.762680723e-01f,  9.033105820e-01f,
    9.311782340e-01f,  9.598962059e-01f,  9.894904431e-01f,  1.000000745e+00f,  1.000037649e+00f,  1.000262504e+00f,
    1.000964607e+00f,  1.002570034e+00f,  1.005639154e+00f,  1.010861180e+00f,  1.019043988e+00f,  1.031097087e+00f,
    1.048005353e+00f,  1.070791059e+00f,  1.100461817e+00f,  1.137942574e+00f,  1.183990632e+00f,  1.239094135e+00f,
    1.303356514e+00f,  1.376372085e+00f,  1.457101344e+00f,  1.543758274e+00f,  1.633725943e+00f,  1.723520185e+00f,
    1.808823654e+00f,  1.884612937e+00f,  1.945398753e+00f,  2.000000000e+00f,  2.000000000e+00f,
}};
constexpr std::array<float, 257> kFourDecades{{
    1.000000000e+00f, 1.036632928e+00f, 1.074607828e+00f, 1.113973860e+00f, 1.154781985e+00f, 1.197085030e+00f,
    1.240937761e+00f, 1.286396945e+00f, 1.333521432e+00f, 1.382372227e+00f, 1.433012570e+00f, 1.485508017e+00f,
    1.539926526e+00f, 1.596338544e+00f, 1.654817100e+00f, 1.715437896e+00f, 1.778279410e+00f, 1.843422992e+00f,
    1.910952975e+00f, 1.980956779e+00f, 2.053525026e+00f, 2.128751662e+00f, 2.206734069e+00f, 2.287573200e+00f,
    2.371373706e+00f, 2.458244069e+00f, 2.548296748e+00f, 2.641648320e+00f, 2.738419634e+00f, 2.838735965e+00f,
    2.942727176e+00f, 3.050527890e+00f, 3.162277660e+00f, 3.278121151e+00f, 3.398208329e+00f, 3.522694651e+00f,
    3.651741273e+00f, 3.785515249e+00f, 3.924189758e+00f, 4.067944321e+00f, 4.216965034e+00f, 4.371444813e+00f,
    4.531583638e+00f, 4.697588817e+00f, 4.869675252e+00f, 5.048065717e+00f, 5.232991147e+00f, 5.424690937e+00f,
    5.623413252e+00f, 5.829415347e+00f, 6.042963902e+00f, 6.264335367e+00f, 6.493816316e+00f, 6.731703824e+00f,
    6.978305849e+00f, 7.233941627e+00f, 7.498942093e+00f, 7.773650302e+00f, 8.058421878e+00f, 8.353625470e+00f,
    8.659643234e+00f, 8.976871324e+00f, 9.305720409e+00f, 9.646616199e+00f, 1.000000000e+01f, 1.036632928e+01f,
    1.074607828e+01f, 1.113973860e+01f, 1.154781985e+01f, 1.197085030e+01f, 1.240937761e+01f, 1.286396945e+01f,
    1.333521432e+01f, 1.382372227e+01f, 1.433012570e+01f, 1.485508017e+01f, 1.539926526e+01f, 1.596338544e+01f,
    1.654817100e+01f, 1.715437896e+01f, 1.778279410e+01f, 1.843422992e+01f, 1.910952975e+01f, 1.980956779e+01f,
    2.053525026e+01f, 2.128751662e+01f, 2.206734069e+01f, 2.287573200e+01f, 2.371373706e+01f, 2.458244069e+01f,
    2.548296748e+01f, 2.641648320e+01f, 2.738419634e+01f, 2.838735965e+01f, 2.942727176e+01f, 3.050527890e+01f,
    3.162277660e+01f, 3.278121151e+01f, 3.398208329e+01f, 3.522694651e+01f, 3.651741273e+01f, 3.785515249e+01f,
    3.924189758e+01f, 4.067944321e+01f, 4.216965034e+01f, 4.371444813e+01f, 4.531583638e+01f, 4.697588817e+01f,
    4.869675252e+01f, 5.048065717e+01f, 5.232991147e+01f, 5.424690937e+01f, 5.623413252e+01f, 5.829415347e+01f,
    6.042963902e+01f, 6.264335367e+01f, 6.493816316e+01f, 6.731703824e+01f, 6.978305849e+01f, 7.233941627e+01f,
    7.498942093e+01f, 7.773650302e+01f, 8.058421878e+01f, 8.353625470e+01f, 8.659643234e+01f, 8.976871324e+01f,
    9.305720409e+01f, 9.646616199e+01f, 1.000000000e+02f, 1.036632928e+02f, 1.074607828e+02f, 1.113973860e+02f,
    1.154781985e+02f, 1.197085030e+02f, 1.240937761e+02f, 1.286396945e+02f, 1.333521432e+02f, 1.382372227e+02f,
    1.433012570e+02f, 1.485508017e+02f, 1.539926526e+02f, 1.596338544e+02f, 1.654817100e+02f, 1.715437896e+02f,
    1.778279410e+02f, 1.843422992e+02f, 1.910952975e+02f, 1.980956779e+02f, 2.053525026e+02f, 2.128751662e+02f,
    2.206734069e+02f, 2.287573200e+02f, 2.371373706e+02f, 2.458244069e+02f, 2.548296748e+02f, 2.641648320e+02f,
    2.738419634e+02f, 2.838735965e+02f, 2.942727176e+02f, 3.050527890e+02f, 3.162277660e+02f, 3.278121151e+02f,
    3.398208329e+02f, 3.522694651e+02f, 3.651741273e+02f, 3.785515249e+02f, 3.924189758e+02f, 4.067944321e+02f,
    4.216965034e+02f, 4.371444813e+02f, 4.531583638e+02f, 4.697588817e+02f, 4.869675252e+02f, 5.048065717e+02f,
    5.232991147e+02f, 5.424690937e+02f, 5.623413252e+02f, 5.829415347e+02f, 6.042963902e+02f, 6.264335367e+02f,
    6.493816316e+02f, 6.731703824e+02f, 6.978305849e+02f, 7.233941627e+02f, 7.498942093e+02f, 7.773650302e+02f,
    8.058421878e+02f, 8.353625470e+02f, 8.659643234e+02f, 8.976871324e+02f, 9.305720409e+02f, 9.646616199e+02f,
    1.000000000e+03f, 1.036632928e+03f, 1.074607828e+03f, 1.113973860e+03f, 1.154781985e+03f, 1.197085030e+03f,
    1.240937761e+03f, 1.286396945e+03f, 1.333521432e+03f, 1.382372227e+03f, 1.433012570e+03f, 1.485508017e+03f,
    1.539926526e+03f, 1.596338544e+03f, 1.654817100e+03f, 1.715437896e+03f, 1.778279410e+03f, 1.843422992e+03f,
    1.910952975e+03f, 1.980956779e+03f, 2.053525026e+03f, 2.128751662e+03f, 2.206734069e+03f, 2.287573200e+03f,
    2.371373706e+03f, 2.458244069e+03f, 2.548296748e+03f, 2.641648320e+03f, 2.738419634e+03f, 2.838735965e+03f,
    2.942727176e+03f, 3.050527890e+03f, 3.162277660e+03f, 3.278121151e+03f, 3.398208329e+03f, 3.522694651e+03f,
    3.651741273e+03f, 3.785515249e+03f, 3.924189758e+03f, 4.067944321e+03f, 4.216965034e+03f, 4.371444813e+03f,
    4.531583638e+03f, 4.697588817e+03f, 4.869675252e+03f, 5.048065717e+03f, 5.232991147e+03f, 5.424690937e+03f,
    5.623413252e+03f, 5.829415347e+03f, 6.042963902e+03f, 6.264335367e+03f, 6.493816316e+03f, 6.731703824e+03f,
    6.978305849e+03f, 7.233941627e+03f, 7.498942093e+03f, 7.773650302e+03f, 8.058421878e+03f, 8.353625470e+03f,
    8.659643234e+03f, 8.976871324e+03f, 9.305720409e+03f, 9.646616199e+03f, 1.000000000e+04f,
}};
constexpr std::array<float, 257> kSvfShift{{
    2.500000000e-01f, 2.408119579e-01f, 2.316544611e-01f, 2.225575501e-01f, 2.135502761e-01f, 2.046602549e-01f,
    1.959132760e-01f, 1.873329789e-01f, 1.789406032e-01f, 1.707548172e-01f, 1.627916233e-01f, 1.550643347e-01f,
    1.475836177e-01f, 1.403575876e-01f, 1.333919506e-01f, 1.266901772e-01f, 1.202537001e-01f, 1.140821254e-01f,
    1.081734480e-01f, 1.025242668e-01f, 9.712999179e-02f, 9.198504051e-02f, 8.708302003e-02f, 8.241689360e-02f,
    7.797913038e-02f, 7.376183852e-02f, 6.975688172e-02f, 6.595598018e-02f, 6.235079694e-02f, 5.893301078e-02f,
    5.569437701e-02f, 5.262677742e-02f, 4.972226058e-02f, 4.697307381e-02f, 4.437168789e-02f, 4.191081545e-02f,
    3.958342416e-02f, 3.738274529e-02f, 3.530227864e-02f, 3.333579426e-02f, 3.147733169e-02f, 2.972119704e-02f,
    2.806195849e-02f, 2.649444041e-02f, 2.501371653e-02f, 2.361510230e-02f, 2.229414676e-02f, 2.104662398e-02f,
    1.986852431e-02f, 1.875604550e-02f, 1.770558386e-02f, 1.671372543e-02f, 1.577723728e-02f, 1.489305906e-02f,
    1.405829467e-02f, 1.327020425e-02f, 1.252619642e-02f, 1.182382076e-02f, 1.116076060e-02f, 1.053482614e-02f,
    9.943947824e-03f, 9.386169992e-03f, 8.859644866e-03f, 8.362626781e-03f, 7.893466717e-03f, 7.450607078e-03f,
    7.032576744e-03f, 6.637986365e-03f, 6.265523903e-03f, 5.913950392e-03f, 5.582095932e-03f, 5.268855886e-03f,
    4.973187279e-03f, 4.694105394e-03f, 4.430680542e-03f, 4.182035018e-03f, 3.947340207e-03f, 3.725813861e-03f,
    3.516717519e-03f, 3.319354065e-03f, 3.133065427e-03f, 2.957230396e-03f, 2.791262569e-03f, 2.634608406e-03f,
    2.486745394e-03f, 2.347180309e-03f, 2.215447582e-03f, 2.091107747e-03f, 1.973745986e-03f, 1.862970740e-03f,
    1.758412418e-03f, 1.659722154e-03f, 1.566570656e-03f, 1.478647104e-03f, 1.395658114e-03f, 1.317326764e-03f,
    1.243391669e-03f, 1.173606108e-03f, 1.107737206e-03f, 1.045565155e-03f, 9.868824789e-04f, 9.314933471e-04f,
    8.792129165e-04f, 8.298667176e-04f, 7.832900713e-04f, 7.393275405e-04f, 6.978324110e-04f, 6.586662024e-04f,
    6.216982059e-04f, 5.868050482e-04f, 5.538702800e-04f, 5.227839874e-04f, 4.934424252e-04f, 4.657476707e-04f,
    4.396072968e-04f, 4.149340639e-04f, 3.916456285e-04f, 3.696642688e-04f, 3.489166247e-04f, 3.293334538e-04f,
    3.108493994e-04f, 2.934027734e-04f, 2.769353496e-04f, 2.613921700e-04f, 2.467213608e-04f, 2.328739600e-04f,
    2.198037532e-04f, 2.074671201e-04f, 1.958228884e-04f, 1.848321967e-04f, 1.744583648e-04f, 1.646667709e-04f,
    1.554247368e-04f, 1.467014179e-04f, 1.384677010e-04f, 1.306961070e-04f, 1.233606989e-04f, 1.164369956e-04f,
    1.099018897e-04f, 1.037335710e-04f, 9.791145345e-05f, 9.241610615e-05f, 8.722918894e-05f, 8.233339098e-05f,
    7.771237301e-05f, 7.335071282e-05f, 6.923385378e-05f, 6.534805627e-05f, 6.168035179e-05f, 5.821849973e-05f,
    5.495094649e-05f, 5.186678690e-05f, 4.895572788e-05f, 4.620805405e-05f, 4.361459529e-05f, 4.116669618e-05f,
    3.885618709e-05f, 3.667535690e-05f, 3.461692730e-05f, 3.267402848e-05f, 3.084017618e-05f, 2.910925011e-05f,
    2.747547345e-05f, 2.593339362e-05f, 2.447786409e-05f, 2.310402715e-05f, 2.180729775e-05f, 2.058334818e-05f,
    1.942809362e-05f, 1.833767851e-05f, 1.730846370e-05f, 1.633701428e-05f, 1.542008813e-05f, 1.455462508e-05f,
    1.373773675e-05f, 1.296669683e-05f, 1.223893206e-05f, 1.155201359e-05f, 1.090364889e-05f, 1.029167410e-05f,
    9.714046817e-06f, 9.168839263e-06f, 8.654231857e-06f, 8.168507146e-06f, 7.710044069e-06f, 7.277312546e-06f,
    6.868868378e-06f, 6.483348419e-06f, 6.119466033e-06f, 5.776006796e-06f, 5.451824445e-06f, 5.145837051e-06f,
    4.857023409e-06f, 4.584419632e-06f, 4.327115929e-06f, 4.084253574e-06f, 3.855022035e-06f, 3.638656274e-06f,
    3.434434189e-06f, 3.241674210e-06f, 3.059733017e-06f, 2.888003398e-06f, 2.725912223e-06f, 2.572918525e-06f,
    2.428511705e-06f, 2.292209816e-06f, 2.163557965e-06f, 2.042126787e-06f, 1.927511018e-06f, 1.819328137e-06f,
    1.717217095e-06f, 1.620837105e-06f, 1.529866508e-06f, 1.444001699e-06f, 1.362956111e-06f, 1.286459263e-06f,
    1.214255852e-06f, 1.146104908e-06f, 1.081778982e-06f, 1.021063394e-06f, 9.637555088e-07f, 9.096640684e-07f,
    8.586085474e-07f, 8.104185525e-07f, 7.649332542e-07f, 7.220008496e-07f, 6.814780557e-07f, 6.432296314e-07f,
    6.071279262e-07f, 5.730524541e-07f, 5.408894912e-07f, 5.105316968e-07f, 4.818777544e-07f, 4.548320342e-07f,
    4.293042737e-07f, 4.052092763e-07f, 3.824666271e-07f, 3.610004248e-07f, 3.407390278e-07f, 3.216148157e-07f,
    3.035639631e-07f, 2.865262270e-07f, 2.704447456e-07f, 2.552658484e-07f, 2.409388772e-07f, 2.274160171e-07f,
    2.146521368e-07f, 2.026046381e-07f, 1.912333136e-07f, 1.805002124e-07f, 1.703695139e-07f, 1.608074078e-07f,
    1.517819816e-07f, 1.432631135e-07f, 1.352223728e-07f, 1.276329242e-07f, 1.204694386e-07f,
}};
constexpr std::array<float, 129> kFmQuantizer{{
    -1.200000000e+01f, -1.200000000e+01f, -1.200000000e+01f, -1.184000000e+01f, -1.184000000e+01f, -1.184000000e+01f,
    -1.111000000e+01f, -1.038000000e+01f, -9.650000000e+00f, -8.920000000e+00f, -8.190000000e+00f, -7.460000000e+00f,
    -6.730000000e+00f, -6.000000000e+00f, -6.000000000e+00f, -6.000000000e+00f, -5.545511612e+00f, -5.091023223e+00f,
    -4.636534835e+00f, -4.182046446e+00f, -4.182046446e+00f, -4.182046446e+00f, -3.659290641e+00f, -3.136534835e+00f,
    -2.613779029e+00f, -2.091023223e+00f, -1.568267417e+00f, -1.045511612e+00f, -5.227558058e-01f, 0.000000000e+00f,
    0.000000000e+00f,  0.000000000e+00f,  1.600000000e-01f,  1.600000000e-01f,  1.600000000e-01f,  8.900000000e-01f,
    1.620000000e+00f,  2.350000000e+00f,  3.080000000e+00f,  3.810000000e+00f,  4.540000000e+00f,  5.270000000e+00f,
    6.000000000e+00f,  6.000000000e+00f,  6.000000000e+00f,  6.454488388e+00f,  6.908976777e+00f,  7.363465165e+00f,
    7.817953554e+00f,  7.817953554e+00f,  7.817953554e+00f,  8.285529931e+00f,  8.753106309e+00f,  9.220682687e+00f,
    9.688259065e+00f,  9.688259065e+00f,  9.688259065e+00f,  1.026619430e+01f,  1.084412953e+01f,  1.142206477e+01f,
    1.200000000e+01f,  1.200000000e+01f,  1.200000000e+01f,  1.216000000e+01f,  1.216000000e+01f,  1.216000000e+01f,
    1.262977500e+01f,  1.309955001e+01f,  1.356932501e+01f,  1.403910002e+01f,  1.403910002e+01f,  1.403910002e+01f,
    1.490761987e+01f,  1.577613972e+01f,  1.664465957e+01f,  1.751317942e+01f,  1.751317942e+01f,  1.751317942e+01f,
    1.800000000e+01f,  1.800000000e+01f,  1.800000000e+01f,  1.850977500e+01f,  1.901955001e+01f,  1.901955001e+01f,
    1.901955001e+01f,  1.981795355e+01f,  1.981795355e+01f,  1.981795355e+01f,  2.066386428e+01f,  2.150977500e+01f,
    2.150977500e+01f,  2.150977500e+01f,  2.213233125e+01f,  2.275488750e+01f,  2.337744375e+01f,  2.400000000e+01f,
    2.400000000e+01f,  2.400000000e+01f,  2.450977500e+01f,  2.501955001e+01f,  2.501955001e+01f,  2.501955001e+01f,
    2.547403840e+01f,  2.592852679e+01f,  2.638301517e+01f,  2.683750356e+01f,  2.683750356e+01f,  2.683750356e+01f,
    2.735032035e+01f,  2.786313714e+01f,  2.786313714e+01f,  2.786313714e+01f,  2.839735285e+01f,  2.893156857e+01f,
    2.946578428e+01f,  3.000000000e+01f,  3.000000000e+01f,  3.000000000e+01f,  3.075000000e+01f,  3.150000000e+01f,
    3.225000000e+01f,  3.300000000e+01f,  3.375000000e+01f,  3.450000000e+01f,  3.525000000e+01f,  3.600000000e+01f,
    3.600000000e+01f,  3.600000000e+01f,  3.600000000e+01f,
}};

/// Rings' chord table at 4-voice polyphony, as it ships (BRYAN_CHORDS): two strings, the struck one first
constexpr float kChords2[11][2] = {
    {0.0f, -12.0f}, {0.0f, 2.0f},  {0.0f, 3.0f},  {0.0f, 4.0f},  {0.0f, 5.0f},    {0.0f, 7.0f},
    {0.0f, 9.0f},   {0.0f, 10.0f}, {0.0f, 11.0f}, {0.0f, 12.0f}, {-12.0f, 12.0f},
};

/// Rings' chord table at 2-voice polyphony, as it ships (BRYAN_CHORDS)
constexpr float kChords[11][4] = {
    {-12.0f, 0.0f, 0.01f, 12.0f},  // OCT
    {-12.0f, 6.99f, 7.0f, 12.0f},  // 5
    {-12.0f, 5.0f, 7.0f, 12.0f},   // sus4
    {-12.0f, 3.0f, 11.99f, 12.0f}, // m
    {-12.0f, 3.0f, 10.0f, 12.0f},  // m7
    {-12.0f, 3.0f, 10.0f, 14.0f},  // m9
    {-12.0f, 3.0f, 10.0f, 17.0f},  // m11
    {-12.0f, 2.0f, 9.0f, 16.0f},   // 69
    {-12.0f, 4.0f, 11.0f, 14.0f},  // M9
    {-12.0f, 4.0f, 7.0f, 11.0f},   // M7
    {-12.0f, 4.0f, 7.0f, 12.0f},   // M
};
constexpr int32_t kNumChords = 11;

/// Rings' model gains into its limiter
constexpr std::array<float, static_cast<size_t>(Model::NUM_MODELS)> kModelGain{1.4f, 1.0f, 1.4f, 0.7f, 1.0f};

// Block rate maths --------------------------------------------------------------------------------------------------

/// 2^r - 1 for r between -0.5 and 0.5, to about 1e-7 of the result: precise near 0, where decay coefficients live
inline float exp2Minus1(float r) {
	return r
	       * (0.69314718f
	          + r * (0.24022651f + r * (0.05550411f + r * (0.00961813f + r * (0.00133336f + r * 0.00015404f)))));
}

/// 2^x for block rate work, no libm: the nearest whole power times 2^r for the rest, so a coefficient just under 1 is
/// as accurate as a float can hold it
inline float exp2Fast(float x) {
	x = std::clamp(x, -126.f, 126.f);
	const auto k = static_cast<int32_t>(x + 127.5f) - 127; // nearest
	const float r = x - static_cast<float>(k);
	uint32_t bits = static_cast<uint32_t>(k + 127) << 23;
	float scale;
	std::memcpy(&scale, &bits, 4);
	return scale + scale * exp2Minus1(r);
}

inline float32x4_t exp2Fast(float32x4_t x) {
	x = vmaxq_f32(vminq_f32(x, vdupq_n_f32(126.f)), vdupq_n_f32(-126.f));
	const int32x4_t k = vsubq_s32(vcvtq_s32_f32(vaddq_f32(x, vdupq_n_f32(127.5f))), vdupq_n_s32(127));
	const float32x4_t r = vsubq_f32(x, vcvtq_f32_s32(k));
	float32x4_t p = vmlaq_f32(vdupq_n_f32(0.00133336f), r, vdupq_n_f32(0.00015404f));
	p = vmlaq_f32(vdupq_n_f32(0.00961813f), r, p);
	p = vmlaq_f32(vdupq_n_f32(0.05550411f), r, p);
	p = vmlaq_f32(vdupq_n_f32(0.24022651f), r, p);
	p = vmlaq_f32(vdupq_n_f32(0.69314718f), r, p);
	p = vmulq_f32(r, p); // 2^r - 1
	const float32x4_t scale = vreinterpretq_f32_s32(vshlq_n_s32(vaddq_s32(k, vdupq_n_s32(127)), 23));
	return vmlaq_f32(scale, scale, p);
}

/// log2(x) for x > 0, to about 1e-5, for block rate work
inline float log2Fast(float x) {
	uint32_t bits;
	std::memcpy(&bits, &x, 4);
	const auto e = static_cast<int32_t>((bits >> 23) & 0xFF) - 127;
	bits = (bits & 0x007FFFFFu) | 0x3F800000u;
	float m;
	std::memcpy(&m, &bits, 4); // 1 to 2
	// log2(m) = 2 atanh((m - 1) / (m + 1)) / ln 2
	const float t = (m - 1.f) / (m + 1.f);
	const float t2 = t * t;
	const float p = t * (2.8853901f + t2 * (0.9617967f + t2 * (0.5770780f + t2 * 0.4121653f)));
	return static_cast<float>(e) + p;
}
inline float semitonesToRatio(float s) {
	return exp2Fast(s * (1.f / 12.f));
}

/// 1 / x, two Newton steps from the estimate
inline float32x4_t reciprocal(float32x4_t x) {
	float32x4_t r = vrecpeq_f32(x);
	r = vmulq_f32(r, vrecpsq_f32(x, r));
	return vmulq_f32(r, vrecpsq_f32(x, r));
}
inline float reciprocal(float x) {
	return vgetq_lane_f32(reciprocal(vdupq_n_f32(x)), 0);
}

/// Linear interpolation into one of Rings' tables, index in table steps
template <size_t N>
inline float lookup(const std::array<float, N>& table, float index) {
	index = std::clamp(index, 0.f, static_cast<float>(N - 1) - 0.001f);
	const auto i = static_cast<int32_t>(index);
	const float f = index - static_cast<float>(i);
	return table[i] + (table[i + 1] - table[i]) * f;
}

/// stmlib's tangent approximations (OnePole::tan)
inline float tanDirty(float f) {
	constexpr float a = 3.736e-01f * kPi * kPi * kPi;
	return f * (kPi + a * f * f);
}
inline float32x4_t tanAccurate(float32x4_t f) {
	constexpr float p3 = kPi * kPi * kPi;
	constexpr float p5 = p3 * kPi * kPi;
	constexpr float p7 = p5 * kPi * kPi;
	constexpr float p9 = p7 * kPi * kPi;
	constexpr float p11 = p9 * kPi * kPi;
	const float32x4_t f2 = vmulq_f32(f, f);
	float32x4_t p = vmlaq_f32(vdupq_n_f32(2.900525e-03f * p9), f2, vdupq_n_f32(9.5168091e-03f * p11));
	p = vmlaq_f32(vdupq_n_f32(5.33740603e-02f * p7), f2, p);
	p = vmlaq_f32(vdupq_n_f32(1.333923995e-01f * p5), f2, p);
	p = vmlaq_f32(vdupq_n_f32(3.333314036e-01f * p3), f2, p);
	p = vmlaq_f32(vdupq_n_f32(kPi), f2, p);
	return vmulq_f32(f, p);
}

/// max(x, 0), without a compare
/// A float that's never under 0 (nor -0), to compare as a whole number: from memory that leaves the FPU out of it,
/// which the core otherwise waits for until all it was given is done
[[gnu::always_inline]] inline int32_t bitsOf(const float& x) {
	int32_t bits;
	std::memcpy(&bits, &x, sizeof(bits));
	return bits;
}
constexpr int32_t kBits0_9 = 0x3F666666, kBits0_5 = 0x3F000000, kBits1em6 = 0x358637BD;

/// The lower and the higher, without the core hearing which
[[gnu::always_inline]] inline float lower(float a, float b) {
	return vget_lane_f32(vmin_f32(vdup_n_f32(a), vdup_n_f32(b)), 0);
}
[[gnu::always_inline]] inline float higher(float a, float b) {
	return vget_lane_f32(vmax_f32(vdup_n_f32(a), vdup_n_f32(b)), 0);
}
/// up where a > b, else down
[[gnu::always_inline]] inline float byWay(float a, float b, float up, float down) {
	return vget_lane_f32(vbsl_f32(vcgt_f32(vdup_n_f32(a), vdup_n_f32(b)), vdup_n_f32(up), vdup_n_f32(down)), 0);
}

[[gnu::always_inline]] inline float positivePart(float x) {
	return 0.5f * (x + std::fabs(x));
}

/// Rings' Squash()
inline float squash(float x) {
	if (x < 0.5f) {
		x *= 2.f;
		x *= x;
		x *= x;
		x *= x;
		x *= x;
		return x * 0.5f;
	}
	x = 2.f - 2.f * x;
	x *= x;
	x *= x;
	x *= x;
	x *= x;
	return 1.f - 0.5f * x;
}

uint32_t gSeed = 0x2545F491u;

/// What the inharmonic string's dispersion setting makes, at one end of a block (String::ProcessInternal<true>)
struct Dispersion {
	float value, stretchPoint, noiseAmount, bridgeCurving, acBlocking, apGain;
	bool noisy;  ///< Noise moves the delay (structure over about 0.81)
	bool curved; ///< The curved bridge moves the delay (structure under 0.24)
	explicit Dispersion(float d) {
		value = d;
		stretchPoint = (d <= 0.f) ? 0.f : d * (2.f - d) * 0.475f;
		const float noise = (d > 0.75f) ? 4.f * (d - 0.75f) : 0.f;
		noiseAmount = noise * noise * 0.025f;
		// The first hundredth of the knob's way into it moves the delay by under a hundred thousandth: straight
		const float curving = (d < -0.03f) ? -d : 0.f;
		acBlocking = curving;
		bridgeCurving = curving * curving * 0.01f;
		apGain = -0.618f * d / (0.15f + std::fabs(d));
		noisy = noiseAmount > 0.f;
		curved = bridgeCurving > 0.f || acBlocking > 0.f;
	}
};

// Two pole low pass --------------------------------------------------------------------------------------------------

/// The A9 takes its vector instructions in order, and the loops here are written in the order that keeps it busy (tried
/// out against its timings): the compiler is to leave them so
#if defined(__GNUC__) && !defined(__clang__)
#define RINGS_IN_ORDER [[gnu::noinline, gnu::optimize("no-schedule-insns", "no-schedule-insns2", "no-tree-ter")]]
#else
#define RINGS_IN_ORDER [[gnu::noinline]]
#endif

/// For what only runs when something starts, or a knob moves: kept out of the loops it's called from. In fast RAM all
/// the same, as that's while the audio renders.
#define RINGS_SELDOM [[gnu::noinline]]

/// The same address, but worked out where it's used: the compiler keeps a loop's addresses on the stack otherwise
[[gnu::always_inline]] inline const float* here(const float* p) {
	asm("" : "+r"(p));
	return p;
}

/// A two pole low pass, four samples at a time: each four that come out are a sum of what each of the four that go in,
/// the last two that did and the last two that came out make of them.
struct LowPass {
	/// Four samples out, two and two: from the four in and the last two in and out. In the order they're loaded.
	alignas(8) float ring[3][2]; ///< Samples 0 and 1, 2 and 3, 1 and 2 of what one in sounds like
	float lastIn[2][2], beforeIn[2][2], lastOut[2][2], beforeOut[2][2];
	float gain;             ///< What goes in is times this first,
	float middle, one, two; ///< then plus middle times the last and the one before, and these times the last out

	/// stmlib's Svf, g the tangent, r 1 / q. shelf (0 and up) turns its top down as cos w does:
	/// near enough what a FIR of taps (B/2, A, B/2) after it would, at no cost
	void set(float g, float r, float shelf = 0.f, float louder = 1.f) {
		const float h = reciprocal(1.f + (r + g) * g);
		one = 2.f * (1.f - g * g) * h;
		two = -(1.f + (g - r) * g) * h;
		gain = g * g * h * (1.f + shelf) * louder;
		middle = (shelf == 0.f) ? 2.f : 2.f * (1.f - shelf) * reciprocal(1.f + shelf);
		// The poles' own ring
		const float a2 = one * one + two, a3 = one * a2 + two * one, a4 = one * a3 + two * a2;
		beforeIn[0][0] = 1.f;
		beforeIn[0][1] = lastOut[0][0] = one;
		beforeIn[1][0] = lastOut[0][1] = a2;
		beforeIn[1][1] = lastOut[1][0] = a3;
		lastOut[1][1] = a4;
		beforeOut[0][0] = two;
		beforeOut[0][1] = two * one;
		beforeOut[1][0] = two * a2;
		beforeOut[1][1] = two * a3;
		lastIn[0][0] = middle;
		lastIn[0][1] = middle * one + 1.f;
		lastIn[1][0] = middle * a2 + one;
		lastIn[1][1] = middle * a3 + a2;
		ring[0][0] = 0.f;
		ring[0][1] = ring[2][0] = one + middle;
		ring[1][0] = ring[2][1] = lastIn[0][1] + a2;
		ring[1][1] = lastIn[1][0] + a3;
	}

	/// n (a multiple of 8) samples, times scale first (gain is to be in it) unless kReady. May read (and drop) eight
	/// past the end of in. past has the last two that went in and came out.
	template <bool kReady>
	[[gnu::always_inline]] void run(float* past, const float* in, float scale, float* out, int32_t n) const {
#if defined(__arm__)
		if ((n & 15) == 0) [[likely]] {
			// In assembly as it takes 27 registers, which ones matter, and the compiler makes twice the cycles of it.
			// Sixteen samples a turn, in fours, two by two: the shares of what goes in of one eight are summed while
			// the eight before get theirs of what came out. 4.5 cycles a sample, 5 with scale: no waiting at all. Made
			// (and checked against the plain filter) by a script: every order and register is its choice.
			const float* c = ring[0];
			const float* const last = in + n - 2;
			const float* const end = out + n;
			if constexpr (kReady) {
				asm volatile("vld1.32 {d16-d19}, [%[c]]!\n"
				             "vld1.32 {d20-d23}, [%[c]]!\n"
				             "vldr d5, [%[past]]\n"
				             "vldr d2, [%[past], #8]\n"
				             "vldr d30, [%[last]]\n"
				             "vld1.32 {d24-d26}, [%[c]]\n"
				             "vstr d30, [%[past]]\n"
				             "vldr d10, [%[in], #0]\n"
				             "vldr d7, [%[in], #8]\n"
				             "vldr d9, [%[in], #16]\n"
				             "vldr d4, [%[in], #24]\n"
				             "vmov d27, d10\n"
				             "vmov d1, d7\n"
				             "vmov d28, d9\n"
				             "vmov d0, d4\n"
				             "vmla.f32 d1, d20, d5[1]\n"
				             "vmla.f32 d27, d19, d5[1]\n"
				             "vmla.f32 d0, d20, d7[1]\n"
				             "vmla.f32 d28, d19, d7[1]\n"
				             "vmla.f32 d1, d22, d5[0]\n"
				             "vmla.f32 d27, d21, d5[0]\n"
				             "vmla.f32 d0, d22, d7[0]\n"
				             "vmla.f32 d28, d21, d7[0]\n"
				             "vmla.f32 d1, d17, d10[0]\n"
				             "vmla.f32 d27, d16, d10[0]\n"
				             "vmla.f32 d0, d17, d9[0]\n"
				             "vmla.f32 d28, d16, d9[0]\n"
				             "vmla.f32 d1, d18, d10[1]\n"
				             "vmla.f32 d0, d18, d9[1]\n"
				             "vmla.f32 d1, d16, d7[0]\n"
				             "vmla.f32 d0, d16, d4[0]\n"
				             "add %[in], %[in], #32\n"
				             "1:\n"
				             "vmla.f32 d1, d26, d2[0]\n"
				             "vldr d9, [%[in], #0]\n"
				             "vldr d8, [%[in], #8]\n"
				             "vldr d5, [%[in], #24]\n"
				             "vmla.f32 d27, d25, d2[0]\n"
				             "vmla.f32 d1, d24, d2[1]\n"
				             "vldr d6, [%[in], #16]\n"
				             "vmov d3, d8\n"
				             "vmla.f32 d3, d20, d4[1]\n"
				             "vmla.f32 d27, d23, d2[1]\n"
				             "vmov d29, d9\n"
				             "vmla.f32 d29, d19, d4[1]\n"
				             "vmov d2, d5\n"
				             "vmla.f32 d3, d22, d4[0]\n"
				             "vmov d30, d6\n"
				             "vmla.f32 d0, d26, d1[0]\n"
				             "vstr d1, [%[out], #8]\n"
				             "vmla.f32 d29, d21, d4[0]\n"
				             "vmla.f32 d28, d25, d1[0]\n"
				             "vmla.f32 d2, d20, d8[1]\n"
				             "vmla.f32 d0, d24, d1[1]\n"
				             "vmla.f32 d3, d17, d9[0]\n"
				             "vldr d7, [%[in], #40]\n"
				             "vmla.f32 d28, d23, d1[1]\n"
				             "vmla.f32 d2, d22, d8[0]\n"
				             "vmla.f32 d29, d16, d9[0]\n"
				             "vmov d1, d7\n"
				             "vmla.f32 d1, d20, d5[1]\n"
				             "vmla.f32 d3, d18, d9[1]\n"
				             "vmla.f32 d30, d19, d8[1]\n"
				             "vmla.f32 d2, d17, d6[0]\n"
				             "vmla.f32 d29, d25, d0[0]\n"
				             "vldr d9, [%[in], #48]\n"
				             "vldr d10, [%[in], #32]\n"
				             "vmla.f32 d3, d16, d8[0]\n"
				             "vmla.f32 d2, d18, d6[1]\n"
				             "vldr d4, [%[in], #56]\n"
				             "vstr d28, [%[out], #16]\n"
				             "vstr d0, [%[out], #24]\n"
				             "vmla.f32 d3, d26, d0[0]\n"
				             "vmla.f32 d30, d21, d8[0]\n"
				             "vmla.f32 d29, d23, d0[1]\n"
				             "vstr d27, [%[out], #0]\n"
				             "vmov d27, d10\n"
				             "vmla.f32 d2, d16, d5[0]\n"
				             "vmla.f32 d3, d24, d0[1]\n"
				             "vmov d0, d4\n"
				             "vmla.f32 d1, d22, d5[0]\n"
				             "vmla.f32 d0, d20, d7[1]\n"
				             "vmla.f32 d30, d16, d6[0]\n"
				             "vmla.f32 d27, d19, d5[1]\n"
				             "vmov d28, d9\n"
				             "vmla.f32 d1, d17, d10[0]\n"
				             "vmla.f32 d0, d22, d7[0]\n"
				             "vmla.f32 d2, d26, d3[0]\n"
				             "vmla.f32 d30, d25, d3[0]\n"
				             "vmla.f32 d28, d19, d7[1]\n"
				             "vmla.f32 d1, d18, d10[1]\n"
				             "vmla.f32 d27, d21, d5[0]\n"
				             "vmla.f32 d2, d24, d3[1]\n"
				             "vmla.f32 d0, d17, d9[0]\n"
				             "vmla.f32 d30, d23, d3[1]\n"
				             "vmla.f32 d28, d21, d7[0]\n"
				             "vmla.f32 d1, d16, d7[0]\n"
				             "vmla.f32 d27, d16, d10[0]\n"
				             "vmla.f32 d0, d18, d9[1]\n"
				             "vstr d3, [%[out], #40]\n"
				             "vstr d29, [%[out], #32]\n"
				             "vmla.f32 d28, d16, d9[0]\n"
				             "vstr d2, [%[out], #56]\n"
				             "vstr d30, [%[out], #48]\n"
				             "add %[in], %[in], #64\n"
				             "add %[out], %[out], #64\n"
				             "vmla.f32 d0, d16, d4[0]\n"
				             "cmp %[out], %[end]\n"
				             "bne 1b\n"
				             "vstr d2, [%[past], #8]\n"
				             : [in] "+r"(in), [out] "+r"(out), [c] "+r"(c)
				             : [past] "r"(past), [last] "r"(last), [end] "r"(end)
				             : "cc", "memory", "d0", "d1", "d2", "d3", "d4", "d5", "d6", "d7", "d8", "d9", "d10", "d16",
				               "d17", "d18", "d19", "d20", "d21", "d22", "d23", "d24", "d25", "d26", "d27", "d28",
				               "d29", "d30");
			}
			else {
				register float first asm("s0") = scale;
				asm volatile("vld1.32 {d16-d19}, [%[c]]!\n"
				             "vld1.32 {d20-d23}, [%[c]]!\n"
				             "vldr d9, [%[past]]\n"
				             "vldr d2, [%[past], #8]\n"
				             "vldr d30, [%[last]]\n"
				             "vld1.32 {d24-d26}, [%[c]]\n"
				             "vmul.f32 d30, d30, d0[0]\n"
				             "vstr d30, [%[past]]\n"
				             "vldr d6, [%[in], #0]\n"
				             "vldr d8, [%[in], #8]\n"
				             "vldr d3, [%[in], #16]\n"
				             "vldr d5, [%[in], #24]\n"
				             "vmul.f32 d27, d6, d0[0]\n"
				             "vmul.f32 d6, d6, d0[0]\n"
				             "vmul.f32 d4, d8, d0[0]\n"
				             "vmul.f32 d8, d8, d0[0]\n"
				             "vmul.f32 d28, d3, d0[0]\n"
				             "vmul.f32 d3, d3, d0[0]\n"
				             "vmul.f32 d1, d5, d0[0]\n"
				             "vmul.f32 d5, d5, d0[0]\n"
				             "vmla.f32 d4, d20, d9[1]\n"
				             "vmla.f32 d27, d19, d9[1]\n"
				             "vmla.f32 d1, d20, d8[1]\n"
				             "vmla.f32 d28, d19, d8[1]\n"
				             "vmla.f32 d4, d22, d9[0]\n"
				             "vmla.f32 d27, d21, d9[0]\n"
				             "vmla.f32 d1, d22, d8[0]\n"
				             "vmla.f32 d28, d21, d8[0]\n"
				             "vmla.f32 d4, d17, d6[0]\n"
				             "vmla.f32 d27, d16, d6[0]\n"
				             "vmla.f32 d1, d17, d3[0]\n"
				             "vmla.f32 d28, d16, d3[0]\n"
				             "vmla.f32 d4, d18, d6[1]\n"
				             "vmla.f32 d1, d18, d3[1]\n"
				             "vmla.f32 d4, d16, d8[0]\n"
				             "vmla.f32 d1, d16, d5[0]\n"
				             "add %[in], %[in], #32\n"
				             "1:\n"
				             "vldr d3, [%[in], #48]\n"
				             "vmla.f32 d4, d26, d2[0]\n"
				             "vldr d10, [%[in], #8]\n"
				             "vldr d12, [%[in], #0]\n"
				             "vmla.f32 d27, d25, d2[0]\n"
				             "vldr d9, [%[in], #24]\n"
				             "vmla.f32 d4, d24, d2[1]\n"
				             "vmul.f32 d7, d10, d0[0]\n"
				             "vldr d6, [%[in], #32]\n"
				             "vmul.f32 d10, d10, d0[0]\n"
				             "vldr d11, [%[in], #16]\n"
				             "vmla.f32 d27, d23, d2[1]\n"
				             "vmul.f32 d29, d12, d0[0]\n"
				             "vmla.f32 d7, d20, d5[1]\n"
				             "vmul.f32 d2, d9, d0[0]\n"
				             "vmla.f32 d1, d26, d4[0]\n"
				             "vmla.f32 d29, d19, d5[1]\n"
				             "vmul.f32 d12, d12, d0[0]\n"
				             "vldr d8, [%[in], #40]\n"
				             "vmla.f32 d28, d25, d4[0]\n"
				             "vmla.f32 d7, d22, d5[0]\n"
				             "vmla.f32 d1, d24, d4[1]\n"
				             "vmla.f32 d2, d20, d10[1]\n"
				             "vmla.f32 d29, d21, d5[0]\n"
				             "vmul.f32 d30, d11, d0[0]\n"
				             "vmul.f32 d9, d9, d0[0]\n"
				             "vstr d27, [%[out], #0]\n"
				             "vmla.f32 d7, d17, d12[0]\n"
				             "vmul.f32 d27, d6, d0[0]\n"
				             "vmul.f32 d6, d6, d0[0]\n"
				             "vldr d5, [%[in], #56]\n"
				             "vmul.f32 d11, d11, d0[0]\n"
				             "vmla.f32 d28, d23, d4[1]\n"
				             "vstr d4, [%[out], #8]\n"
				             "vmla.f32 d7, d18, d12[1]\n"
				             "vmla.f32 d2, d22, d10[0]\n"
				             "vmla.f32 d30, d19, d10[1]\n"
				             "vmul.f32 d4, d8, d0[0]\n"
				             "vmla.f32 d29, d16, d12[0]\n"
				             "vmla.f32 d7, d16, d10[0]\n"
				             "vmla.f32 d2, d17, d11[0]\n"
				             "vmla.f32 d27, d19, d9[1]\n"
				             "vmla.f32 d4, d20, d9[1]\n"
				             "vmul.f32 d8, d8, d0[0]\n"
				             "vmla.f32 d7, d26, d1[0]\n"
				             "vmla.f32 d29, d25, d1[0]\n"
				             "vstr d28, [%[out], #16]\n"
				             "vmla.f32 d2, d18, d11[1]\n"
				             "vmul.f32 d28, d3, d0[0]\n"
				             "vmla.f32 d30, d21, d10[0]\n"
				             "add %[in], %[in], #64\n"
				             "vmla.f32 d4, d22, d9[0]\n"
				             "vmla.f32 d7, d24, d1[1]\n"
				             "vstr d1, [%[out], #24]\n"
				             "vmla.f32 d27, d21, d9[0]\n"
				             "vmla.f32 d30, d16, d11[0]\n"
				             "vmla.f32 d2, d16, d9[0]\n"
				             "vmla.f32 d29, d23, d1[1]\n"
				             "vmul.f32 d1, d5, d0[0]\n"
				             "vmla.f32 d1, d20, d8[1]\n"
				             "vmla.f32 d28, d19, d8[1]\n"
				             "vmla.f32 d30, d25, d7[0]\n"
				             "vmla.f32 d2, d26, d7[0]\n"
				             "vmla.f32 d4, d17, d6[0]\n"
				             "vmul.f32 d3, d3, d0[0]\n"
				             "vmla.f32 d1, d22, d8[0]\n"
				             "vmla.f32 d30, d23, d7[1]\n"
				             "vmla.f32 d28, d21, d8[0]\n"
				             "vmla.f32 d2, d24, d7[1]\n"
				             "vstr d29, [%[out], #32]\n"
				             "vmla.f32 d1, d17, d3[0]\n"
				             "vmul.f32 d5, d5, d0[0]\n"
				             "vmla.f32 d4, d18, d6[1]\n"
				             "vstr d7, [%[out], #40]\n"
				             "vmla.f32 d27, d16, d6[0]\n"
				             "vmla.f32 d1, d18, d3[1]\n"
				             "vstr d30, [%[out], #48]\n"
				             "vmla.f32 d4, d16, d8[0]\n"
				             "vmla.f32 d28, d16, d3[0]\n"
				             "vstr d2, [%[out], #56]\n"
				             "vmla.f32 d1, d16, d5[0]\n"
				             "add %[out], %[out], #64\n"
				             "cmp %[out], %[end]\n"
				             "bne 1b\n"
				             "vstr d2, [%[past], #8]\n"
				             : [in] "+r"(in), [out] "+r"(out), [c] "+r"(c), [scale] "+t"(first)
				             : [past] "r"(past), [last] "r"(last), [end] "r"(end)
				             : "cc", "memory", "d1", "d2", "d3", "d4", "d5", "d6", "d7", "d8", "d9", "d10", "d11",
				               "d12", "d16", "d17", "d18", "d19", "d20", "d21", "d22", "d23", "d24", "d25", "d26",
				               "d27", "d28", "d29", "d30");
			}
			return;
		}
#endif
		for (int32_t i = 0; i < n; i += 4) {
			const float32x4_t x = vld1q_f32(in + i);
			vst1q_f32(out + i, four(past, kReady ? x : vmulq_n_f32(x, scale)));
		}
	}

	/// Four samples, gain in them
	[[gnu::always_inline]] float32x4_t four(float* past, float32x4_t x) const {
		const float32x4_t before = vld1q_f32(past);
		const float32x2_t xl = vget_low_f32(x), xh = vget_high_f32(x), px = vget_low_f32(before),
		                  py = vget_high_f32(before);
		float32x4_t y = vmlaq_lane_f32(x, vcombine_f32(vld1_f32(ring[0]), vld1_f32(ring[1])), xl, 0);
		const float32x2_t top = vmla_lane_f32(vmul_lane_f32(vld1_f32(ring[2]), xl, 1), vld1_f32(ring[0]), xh, 0);
		y = vaddq_f32(y, vcombine_f32(vdup_n_f32(0.f), top));
		y = vmlaq_lane_f32(y, vld1q_f32(lastIn[0]), px, 1);
		y = vmlaq_lane_f32(y, vld1q_f32(beforeIn[0]), px, 0);
		y = vmlaq_lane_f32(y, vld1q_f32(beforeOut[0]), py, 0);
		y = vmlaq_lane_f32(y, vld1q_f32(lastOut[0]), py, 1);
		vst1q_f32(past, vcombine_f32(xh, vget_high_f32(y)));
		return y;
	}
};

} // namespace

// Voice --------------------------------------------------------------------------------------------------------------

namespace {
/// The noise's generator moved on a whole run: r * scale + step
constexpr uint32_t kNoiseRunScale = [] {
	uint32_t a = 1;
	for (int32_t i = 0; i < kRun; i++) {
		a *= 1664525u;
	}
	return a;
}();
constexpr uint32_t kNoiseRunStep = [] {
	uint32_t r = 0;
	for (int32_t i = 0; i < kRun; i++) {
		r = r * 1664525u + 1013904223u;
	}
	return r;
}();
} // namespace

/// What a run of the FM voice's oscillators works from
struct FmRun {
	uint32_t carrierInc, modInc;
	int32_t amount, amountStep; ///< 2^28 a cycle; the step is two samples'
	int32_t feedback;           ///< Cycles at full scale, 2^32 a cycle
	float off;                  ///< How far off the pairs' guess would leave the carrier
};

/// and what's done with it
struct FmEnd {
	float gain, gainStep; ///< The level, up to the clipper
	int32_t level;        ///< As levelValue has it
	int32_t place;        ///< Which of the clipper's bends
};

class alignas(32) Voice {
public:
	static constexpr int32_t kMadeEnd = kRun + kLongRun;
	// What the last run left for the next buffer
	/// The end of the run before, the run up to kMadeEnd, and room to read on two whole eights from any
	alignas(16) float made[kMadeEnd + 16];
	int32_t madeLeft; ///< The last samples there that haven't been played yet
	int32_t run;      ///< How long the one that's being worked out is
	Controls controls;
	Settings settings;
	// What the drive makes of the way out: levels and the clipper's places in one number, and its bend's two, times
	// these
	alignas(8) float outScales[2];
	alignas(8) float outBend[2];
	bool controlsValid;
	bool moved;        ///< The note or a knob other than the position isn't where the last run had it
	uint32_t lastNote; ///< Its pitch as it came, and as cycles a sample
	float note;
	bool ended; ///< Struck a while ago, not bowed, and died away

	// Modes, four to a vector: state, poles, numerator, output gains (signed: odd minus even)
	alignas(16) float y1[kMaxModes];
	alignas(16) float y2[kMaxModes];
	alignas(16) float c1[kMaxModes]; ///< 2 r cos(w)
	alignas(16) float a2[kMaxModes]; ///< r^2
	alignas(16) float b0[kMaxModes];
	alignas(16) float gain[kMaxModes];
	alignas(16) float e1[4];              ///< The lowest four: 2 - c1
	alignas(16) float e2[4];              ///< 1 - a2
	alignas(16) float partial[kMaxModes]; ///< Each mode's frequency over the note's
	alignas(16) float modeQ[kMaxModes];   ///< and its Q over its frequency
	float modalKey[3];                    ///< structure, brightness, damping the modes were worked out for
	float modalFrequency;                 ///< and the note
	float lastPosition;                   ///< and the gains
	int32_t numModes;
	int32_t numGroups;
	int32_t modalAge;   ///< Runs since the modes were worked out
	uint32_t alive;     ///< Groups of modes that sound, a bit each
	int32_t checkGroup; ///< The next to look at
	bool modalValid;

	// The modes while they only ring: each four samples at once
	static constexpr int32_t kRingSlots = kMaxModes + 4; ///< Silent ones after the last
	alignas(16) float ringNow[kRingSlots][4];            ///< Each mode's last four samples
	alignas(16) float ringPast[kRingSlots][4];           ///< and the four before
	alignas(16) float ringBy[kRingSlots][3]; ///< The next four are the first times now plus the second times past; gain
	int8_t ringMode[kRingSlots];             ///< Which mode it is
	int32_t ringCount;
	int32_t ringCheck; ///< The next to look at
	float ringFloor;   ///< What a mode puts out when it can't be heard
	int32_t calm;      ///< Runs with nothing going in or moving
	bool rings;        ///< The state is in these

	// Strings, one per lane
	alignas(16) float sFreq[4];     ///< Gliding frequency
	alignas(16) float sEff[4];      ///< Hermite delay now (Rings' delay * compensation - 1)
	int32_t sComb[4];               ///< Pickup delay now, kPlace a sample
	alignas(16) float lfoPhase[4];  ///< The sympathetic strings' pickup wobble, cycles
	alignas(16) float laneRatio[4]; ///< Each string's frequency over the note's
	alignas(16) float laneBright[4];
	alignas(16) float laneDamp[4];
	alignas(16) float laneGlide[4];   ///< How far each string glides to its pitch in a run
	alignas(16) float laneFreqKey[4]; ///< The frequencies the damping was worked out at
	alignas(16) float laneDelay[4];
	alignas(16) float laneCompensation[4];
	alignas(16) float laneEff[4];     ///< Where sEff is going
	alignas(8) float laneH[4][2];     ///< The damping's FIR: outer taps, middle
	alignas(16) float hermite[4][4];  ///< Each string's interpolation while its delay holds still
	float hermiteAt[4];               ///< The delay that's for
	alignas(16) float heldTaps[4][4]; ///< and the damping's FIR folded into it
	alignas(16) float firPrev[4][4];  ///< Each string's last four samples into its damping's FIR
	alignas(16) float lpState[4][4];
	LowPass damping[4];
	float laneKey[4];  ///< structure, brightness, damping, strings the lane settings came from
	float stringsNote; ///< and the note
	bool laneValid;
	bool settled;   ///< No string is gliding
	int32_t strung; ///< Strings the last run had
	bool steady;    ///< Every string only holds still, until something moves: these are their settings
	int32_t heldDelay[4], heldAllPass;
	bool heldLast[4];  ///< The last run left firPrev to be worked out
	bool stretchRests; ///< The all pass's line has been left alone
	float pickedAt;    ///< Where the one string's pickup was set to
	bool stringsFresh; ///< Nothing played yet: the strings start at their settings rather than gliding to them

	// Excitation
	LowPass exciter;
	alignas(16) float excState[4];
	float excBrightness, excNote, excCutoff; ///< What exciter was worked out for, and the cutoff that made
	float excShelf, excGain;
	alignas(
	    8) float entryTaps[2]; ///< The first string's damping FIR for what goes into it, where exciter hasn't got it
	float entryPast[2];        ///< and what went into that last
	bool entryApart;
	float u1, u2; ///< Modal input history for the shared numerator
	float plDc;   ///< Slow average of the plucker's
	float sympPrev[2];
	// Plucker
	LowPass plucker;
	alignas(16) float plState[4];
	float plPeriod, plGain;
	int32_t plRemaining;
	uint32_t plWp;
	bool plActive;
	// Inharmonic string extras
	float curvedLast[4]; ///< What the curved bridge heard last
	float dispNoise, sdc;
	float noiseKey, noiseFilter, noiseScale;
	Dispersion dispersion; ///< What the structure knob makes
	// FM
	uint32_t fmCarrier, fmModulator;
	int32_t fmPrev, fmLast; ///< The carrier, a tenth of the way followed a sample, and half the last one
	float fmAmpEnv, fmBrightEnv, fmGain, fmAmount;
	float fmKey[2]; ///< damping, structure the next were worked out for
	float fmAmpKeep, fmBrightKeep, fmRatio;
	float flEnvelope, flCentroid; ///< Rings' Follower on the bow
	FmRun fmHeldRun;              ///< Its envelopes have got to where they're going: what every run is
	FmEnd fmHeldEnd;
	float fmHeldPitch, fmHeldOff; ///< The modulator's pitch, and FmRun::off for each of the feedback
	bool fmHeld;

	// Common
	int32_t limiterPeak; ///< kUnityLevel at the limiter's threshold
	int32_t levelValue;
	int32_t chord;
	int32_t holdoff;
	uint32_t rng;
	uint32_t wp;       ///< Where the strings write next, in a whole line
	uint32_t lineMask; ///< As much of a line as the strings go round in, less one (fitLines())
	bool half;         ///< It runs at half the sample rate (rings_halves.h),
	bool halfNew;      ///< since just now,
	float halfNote;    ///< from this note on
	int32_t halfWait;  ///< Runs since something moved
	int32_t halfReady; ///< Strings that are worked out for it
	int32_t valid;     ///< Samples back from wp that hold string data (since the voice was reset), up to a whole line
	Model model;
	bool pendingStrike;
	bool silent;

	alignas(16) float plComb[kPluckSize + kRun];
	alignas(16) float stretch[kStretchSize + kLongRun];
	/// Each string's delay line, kept apart from the rest: only the ones that play need fast memory
	float* line[kNumStrings];

	/// A run of noise, -1 to 1
	[[gnu::always_inline]] void noise(float* out) {
		constexpr uint32_t a = 1664525u, c = 1013904223u;
		constexpr uint32_t a4 = a * a * a * a, c4 = c * (1u + a + a * a + a * a * a);
		constexpr uint32_t a8 = a4 * a4, c8 = c4 * (1u + a4);
		const uint32_t r1 = rng * a + c, r2 = r1 * a + c, r3 = r2 * a + c, r4 = r3 * a + c;
		rng = rng * kNoiseRunScale + kNoiseRunStep;
		uint32x4_t p = {r1, r2, r3, r4};
		uint32x4_t q = vmlaq_n_u32(vdupq_n_u32(c4), p, a4);
		const uint32x4_t turn = vdupq_n_u32(0x80000000u); // As Rings' plucker has it
		p = veorq_u32(p, turn);
		q = veorq_u32(q, turn);
		const uint32x2_t scale = vdup_n_u32(a8);
		const uint32x4_t back = vdupq_n_u32(0u - c8); // Taken off: the compiler makes an add a slower multiply-add
		for (int32_t i = 0; i < kRun; i += 8) {
			float32x4_t xa = vcvtq_n_f32_s32(vreinterpretq_s32_u32(p), 31);
			float32x4_t xb = vcvtq_n_f32_s32(vreinterpretq_s32_u32(q), 31);
			p = vmulq_lane_u32(p, scale, 0);
			q = vmulq_lane_u32(q, scale, 0);
			p = vsubq_u32(p, back);
			vst1q_f32(out, xa);
			vst1q_f32(out + 4, xb);
			out += 8;
			q = vsubq_u32(q, back);
		}
	}
};

static_assert(std::is_trivially_destructible_v<Voice>);

namespace {

void resetStrings(Voice& v) {
	std::memset(v.firPrev, 0, sizeof(v.firPrev));
	std::memset(v.lpState, 0, sizeof(v.lpState));
	std::memset(v.plState, 0, sizeof(v.plState));
	std::memset(v.curvedLast, 0, sizeof(v.curvedLast));
	for (int32_t l = 0; l < 4; l++) {
		v.lfoPhase[l] = 0.f; // Each string's pickup wobble starts at its top, as Rings' LFOs do
		v.hermiteAt[l] = -1.f;
	}
	v.sympPrev[0] = v.sympPrev[1] = 0.f;
	v.entryPast[0] = v.entryPast[1] = 0.f;
	v.plDc = v.dispNoise = v.sdc = 0.f;
	v.noiseKey = -1.f;
	v.plRemaining = 0;
	v.plWp = 0;
	v.plActive = false;
	v.dispersion = Dispersion(0.f);
	v.wp = 0;
	v.lineMask = kLineMask;
	v.valid = 0;
	v.laneValid = false;
	v.settled = false;
	v.steady = false;
	std::memset(v.heldLast, 0, sizeof(v.heldLast));
	v.stretchRests = false; // Covered by valid
	v.pickedAt = -1.f;
	v.strung = 0;
	v.stringsFresh = true;
}

void resetModes(Voice& v) {
	std::memset(v.y1, 0, sizeof(v.y1));
	std::memset(v.y2, 0, sizeof(v.y2));
	v.u1 = v.u2 = 0.f;
	v.modalValid = false;
	v.rings = false;
	v.ringFloor = 0.f;
	v.calm = 0;
	v.lastPosition = -1.f;
	v.numGroups = v.numModes = 0;
	v.alive = 0;
	v.checkGroup = 0;
}

void resetFm(Voice& v) {
	v.fmCarrier = v.fmModulator = 0u;
	v.fmPrev = v.fmLast = 0;
	v.fmAmpEnv = v.fmBrightEnv = 0.f;
	v.fmGain = v.fmAmount = 0.f;
	v.fmKey[0] = v.fmKey[1] = -1.f;
	v.flEnvelope = v.flCentroid = 0.f;
	v.fmHeld = false;
}

/// Rings switches models by setting its resonators up again: so do we
void restartHalf(Voice& v);

RINGS_SELDOM void startModel(Voice& v, Model model) {
	v.model = model;
	std::memset(v.excState, 0, sizeof(v.excState));
	for (LowPass& damping : v.damping) {
		damping.gain = 1.f;
	}
	v.excNote = -1.f;
	v.limiterPeak = 1 << 21; // Half
	v.half = false;
	restartHalf(v);
	resetModes(v);
	resetStrings(v);
	resetFm(v);
}

/// a and b are further apart than vibrato moves a filter anyone would hear
[[gnu::always_inline]] inline bool farApart(float a, float b) {
	return std::fabs(a - b) > 0.004f * b;
}

// Excitation ---------------------------------------------------------------------------------------------------------

/// White noise as strong as numbers from -1 to 1 would be: a maximum length sequence of 511, raised by what makes its
/// spectrum flat however a run starts in it, and the same upside down, so a run is as often the one as the other. Each
/// with a run's length more, for the ones that go round.
constexpr int32_t kHissLength = 511;
constexpr int32_t kHissStride = 656;
static_assert(kHissLength + kLongRun + 8 <= kHissStride);
alignas(32) constexpr std::array<float, kHissStride> kHiss = [] {
	std::array<float, kHissStride> hiss{};
	uint32_t bits = 1;
	for (int32_t i = 0; i < kHissStride; i++) {
		constexpr float kRaise = 0.0423237f; // (sqrt(512) - 1) / 511
		const float h = (((bits & 1u) != 0) ? 1.f : -1.f) + kRaise;
		hiss[i] = h * 0.57678f; // 1 / sqrt(3), less what raising it adds
		bits = (bits >> 1) | (((bits ^ (bits >> 4)) & 1u) << 8); // x^9 + x^4 + 1
	}
	return hiss;
}();

/// White noise is as strong in each Hz at half rate
constexpr float kHalfNoise = 0.70710678f;

/// The bow's noise level, before the excitation filter
float bowGain(float bow) {
	return bow * bow * 0.5f;
}

/// What a string's damping FIR does to what goes into the string, which the excitation filters do for it
struct Entry {
	float shelf = 0.f, gain = 1.f;
};
/// (at half rate a third of the way up: as at a sixth here, a cosine of kHalfEntry)
constexpr float kHalfEntry = 0.8660254f;
[[gnu::always_inline]] inline Entry entryOf(const float* taps, float cosine = 0.5f) {
	// The FIR's amplitude is middle + 2 outer cos w, on a low pass's 1 + cos w: both together as p + q cos w, the same
	// at 0 and at a sixth of the sample rate
	const float outer = 2.f * taps[0], middle = taps[1];
	const float gain = outer + middle;
	return {3.f - 3.f * (middle + cosine * outer) / gain, gain};
}

/// The excitation filter's g for half rate: as it was at the cutoff, or at 4 kHz if that's lower
float halfRateG(float cutoff) {
	const float g = std::min(tanDirty(cutoff), 3.f); // Over 7 kHz it's all the same
	const float t = std::min(g, 0.2929f);
	return g * 2.f / (1.f - t * t);
}

/// Keeps Rings' excitation filter (low pass, q 1.5) on the note and brightness
RINGS_SELDOM void tuneExciter(Voice& v, float f0, float brightness, Entry entry) {
	if (brightness == v.excBrightness && !farApart(f0, v.excNote) && entry.shelf == v.excShelf
	    && entry.gain == v.excGain) {
		return;
	}
	const bool fresh = v.excNote < 0.f;
	v.excBrightness = brightness;
	v.excNote = f0;
	v.excShelf = entry.shelf;
	v.excGain = entry.gain;
	const float cutoff = brightness * (2.f - brightness);
	v.excCutoff = std::min(f0 * semitonesToRatio((cutoff - 0.5f) * 96.f), 0.499f);
	const float g = v.half ? halfRateG(v.excCutoff) : tanDirty(v.excCutoff);
	// Up high the shelf would lift what's near half the sample rate
	v.entryApart = !v.half && g > 0.4f && (entry.shelf != 0.f || entry.gain != 1.f);
	v.entryApart ? v.exciter.set(g, 1.f / 1.5f) : v.exciter.set(g, 1.f / 1.5f, entry.shelf, entry.gain);
	if (fresh) {
		// From one rate to the other: it goes on from where it was, at rest
		const float in = v.excState[3] * (1.f - v.exciter.one - v.exciter.two) * reciprocal(2.f + v.exciter.middle);
		v.excState[0] = v.excState[1] = in;
		v.excState[2] = v.excState[3];
	}
}

/// Slow average of what goes into the strings: taken off it, as Rings' DC blocker does (pole 1 - 10 / sr)
[[gnu::always_inline]] inline void followDc(float& dc, float32x4_t sum) {
	const float32x2_t half = vadd_f32(vget_low_f32(sum), vget_high_f32(sum));
	dc += vget_lane_f32(vpadd_f32(half, half), 0) * (10.f / kSampleRate);
}

/// A run of the bow's noise at a level, plus a pulse, through the excitation filter. False if that's silence (x isn't
/// written then). x has room for eight more.
RINGS_IN_ORDER bool excite(Voice& v, float level, float pulse, float* x) {
	const float* in = x;
	float gain = v.exciter.gain;
	if (bitsOf(level) > 0) {
		// The noise goes in as it is, and the filter's gain has the level in it
		v.rng = v.rng * 1664525u + 1013904223u;
		const auto place = static_cast<uint32_t>((static_cast<uint64_t>(v.rng) * (2 * kHissLength)) >> 32);
		// The second half of the places are the first ones' upside down
		const bool down = place >= kHissLength;
		in = kHiss.data() + (down ? place - kHissLength : place);
		const float loud = down ? -level : level;
		gain *= loud;
		if (pulse != 0.f) [[unlikely]] {
			std::memcpy(x, in, v.run * sizeof(float));
			x[0] += pulse / loud;
			in = x;
		}
	}
	else if (pulse == 0.f
	         && (bitsOf(v.excState[0]) | bitsOf(v.excState[1]) | bitsOf(v.excState[2]) | bitsOf(v.excState[3])) == 0) {
		return false; // At rest
	}
	else if (pulse == 0.f && std::fabs(v.excState[2]) + std::fabs(v.excState[3]) < 1e-7f) {
		std::memset(v.excState, 0, sizeof(v.excState));
		return false;
	}
	else {
		std::memset(x, 0, v.run * sizeof(float));
		x[0] = pulse;
	}
	v.exciter.run<false>(v.excState, in, gain, x, v.run);
	return true;
}

// Modal --------------------------------------------------------------------------------------------------------------

/// Rings' Resonator::ComputeFilters, as far as it doesn't depend on the note: the partials' ratios and Qs run in order
/// (each leads on from the last)
RINGS_SELDOM void shapeModes(Voice& v, float structure, float brightness, float damping) {
	float stiffness = lookup(kStiffness, structure * 256.f);
	float harmonic = 1.f;
	float stretchFactor = 1.f;
	float q = 500.f * lookup(kFourDecades, damping * 256.f);
	float brightnessAttenuation = 1.f - structure;
	brightnessAttenuation *= brightnessAttenuation;
	brightnessAttenuation *= brightnessAttenuation;
	brightnessAttenuation *= brightnessAttenuation;
	const float b = brightness * (1.f - 0.2f * brightnessAttenuation);
	float qLoss = b * (2.f - b) * 0.85f + 0.15f;
	const float qLossDampingRate = structure * (2.f - structure) * 0.1f;
	for (int32_t i = 0; i < kMaxModes; i++) {
		v.partial[i] = harmonic * stretchFactor;
		v.modeQ[i] = q;
		stretchFactor += stiffness;
		stiffness *= (stiffness < 0.f) ? 0.93f : 0.98f;
		qLoss += qLossDampingRate * (1.f - qLoss);
		harmonic += 1.f;
		q *= qLoss;
	}
}

/// The highest mode, in cycles a sample, and at half rate
constexpr float kModesTop = 0.49f, kHalfTop = 0.2f;

/// The rest of it, into direct form biquads
void tuneModes(Voice& v, float frequency, float top) {
	int32_t numModes = kMaxModes;
	while (numModes > 0 && v.partial[numModes - 1] * frequency >= top) {
		numModes--;
	}
	if (numModes != v.numModes) {
		v.numModes = numModes;
		v.lastPosition = -1.f; // The gains need redoing for the modes there are now
	}
	const int32_t groups = (numModes + 3) >> 2;
	// stmlib Svf::set_f_q<FREQUENCY_FAST>(f, Q) as a band pass biquad:
	// H(z) = g h (1 - z^-2) / (1 - (2 - e1) z^-1 + (1 - e2) z^-2), r = 1 / Q, h = 1 / (1 + r g + g^2),
	// e1 = 2 g (r + 2 g) h, e2 = 2 g r h
	constexpr float kA = 3.260e-01f * kPi * kPi * kPi;
	constexpr float kB = 1.823e-01f * kPi * kPi * kPi * kPi * kPi;
	const float32x4_t one = vdupq_n_f32(1.f), two = vdupq_n_f32(2.f);
	for (int32_t i = 0; i < groups * 4; i += 4) {
		const float32x4_t f = vminq_f32(vmulq_n_f32(vld1q_f32(v.partial + i), frequency), vdupq_n_f32(0.49f));
		const float32x4_t f2 = vmulq_f32(f, f);
		const float32x4_t g = vmulq_f32(f, vmlaq_f32(vdupq_n_f32(kPi), f2, vmlaq_n_f32(vdupq_n_f32(kA), f2, kB)));
		// r = 1 / q and h = 1 / d on one reciprocal of both
		const float32x4_t q = vmlaq_f32(one, f, vld1q_f32(v.modeQ + i));
		const float32x4_t d = vmlaq_f32(q, g, vmlaq_f32(one, g, q)); // q (1 + g / q + g^2)
		const float32x4_t both = reciprocal(d);                      // r h
		const float32x4_t h = vmulq_f32(both, q);
		const float32x4_t g2 = vaddq_f32(g, g);
		const float32x4_t e2 = vmulq_f32(g2, both);
		const float32x4_t gh2 = vmulq_f32(g2, h);
		const float32x4_t e1 = vmlaq_f32(e2, gh2, g2);
		vst1q_f32(v.b0 + i, vmulq_n_f32(gh2, 0.0625f)); // Rings scales the input by 1/8
		vst1q_f32(v.c1 + i, vsubq_f32(two, e1));
		vst1q_f32(v.a2 + i, vsubq_f32(one, e2));
		if (i == 0) {
			vst1q_f32(v.e1, e1);
			vst1q_f32(v.e2, e2);
		}
	}
	// Modes that come back below Nyquist start from silence
	for (int32_t i = v.numGroups * 4; i < groups * 4; i++) {
		v.y1[i] = v.y2[i] = 0.f;
	}
	v.numGroups = groups;
	v.modalFrequency = frequency;
	v.modalAge = 0;
}

/// The pickup position's gain on each mode (stmlib CosineOscillator, approximate), odd minus even
void computeGains(float position, int32_t numModes, float* gains) {
	float f = position;
	float sign = 16.f;
	f -= 0.25f;
	if (f < 0.f) {
		f = -f;
	}
	else if (f > 0.5f) {
		f -= 0.5f;
	}
	else {
		sign = -16.f;
	}
	const float c = sign * f * (1.f - 2.f * f);
	alignas(16) float y[8];
	y[0] = 0.5f;
	y[1] = c * 0.5f - c * 0.25f;
	for (int32_t i = 2; i < 8; i++) {
		y[i] = c * y[i - 1] - y[i - 2];
	}
	// The same cosine, four on: y[i + 4] = 2 cos(4 w) y[i] - y[i - 4]
	const float c2 = c * c - 2.f;
	const float c4 = c2 * c2 - 2.f;
	const float32x4_t half = {0.5f, -0.5f, 0.5f, -0.5f};
	const float32x4_t flip = {1.f, -1.f, 1.f, -1.f};
	float32x4_t a = vld1q_f32(y), b = vld1q_f32(y + 4);
	for (int32_t i = 0; i < kMaxModes; i += 4) {
		vst1q_f32(gains + i, vmlaq_f32(half, a, flip));
		const float32x4_t next = vsubq_f32(vmulq_n_f32(b, c4), a);
		a = b;
		b = next;
	}
	for (int32_t i = numModes; i < ((numModes + 3) & ~3); i++) {
		gains[i] = 0.f;
	}
}

/// One sample of four modes: y = b0 dx - a2 y2 + c1 y1, the y1 term last so the recurrence waits on one multiply-add
template <bool kInput>
[[gnu::always_inline]] inline float32x4_t modeStep(float32x4_t y1, float32x4_t y2, const float* dx, float32x4_t c,
                                                   float32x4_t a, float32x4_t b) {
	const float32x4_t p = kInput ? vmlsq_f32(vmulq_n_f32(b, *dx), a, y2) : vmulq_f32(vnegq_f32(a), y2);
	return vmlaq_f32(p, c, y1);
}
/// The same for the lowest four, with the poles as offsets: y = b0 dx + 2 y1 - y2 - e1 y1 + e2 y2
template <bool kInput>
[[gnu::always_inline]] inline float32x4_t lowModeStep(float32x4_t y1, float32x4_t y2, const float* dx, float32x4_t e1,
                                                      float32x4_t e2, float32x4_t b) {
	float32x4_t p = vmulq_f32(e2, y2);
	if constexpr (kInput) {
		p = vmlaq_n_f32(p, b, *dx);
	}
	p = vsubq_f32(p, y2);
	return vaddq_f32(vaddq_f32(p, y1), vmlsq_f32(y1, e1, y1));
}

/// A run of four modes, added to the per-lane sums or starting them (kFirst). Two samples a pass, so the states swap
/// roles rather than move. kRamp: the gains move by a step a sample.
template <bool kLow, bool kInput, bool kRamp, bool kFirst>
void modePass(Voice& v, int32_t ka, const float* dx, float* acc, const float* gainStep) {
	const int32_t oa = 4 * ka;
	const float32x4_t none = vdupq_n_f32(0.f);
	float32x4_t ya1 = vld1q_f32(v.y1 + oa);
	float32x4_t ya2 = vld1q_f32(v.y2 + oa);
	const float32x4_t ca = kLow ? vld1q_f32(v.e1) : vld1q_f32(v.c1 + oa);
	const float32x4_t aa = kLow ? vld1q_f32(v.e2) : vld1q_f32(v.a2 + oa);
	const float32x4_t ba = kInput ? vld1q_f32(v.b0 + oa) : none;
	float32x4_t ga = vld1q_f32(v.gain + oa);
	const float32x4_t gsa = kRamp ? vld1q_f32(gainStep + oa) : none;
	auto step = [&](float32x4_t& a1, float32x4_t& a2) __attribute__((always_inline)) {
		if constexpr (kLow) {
			a2 = lowModeStep<kInput>(a1, a2, dx, ca, aa, ba);
		}
		else {
			a2 = modeStep<kInput>(a1, a2, dx, ca, aa, ba);
		}
		if constexpr (kInput) {
			dx++;
		}
		if constexpr (kRamp) {
			ga = vaddq_f32(ga, gsa);
		}
		vst1q_f32(acc, kFirst ? vmulq_f32(ga, a2) : vmlaq_f32(vld1q_f32(acc), ga, a2));
		acc += 4;
	};
	for (int32_t i = 0; i < kRun; i += 2) {
		step(ya1, ya2);
		step(ya2, ya1);
	}
	vst1q_f32(v.y1 + oa, ya1);
	vst1q_f32(v.y2 + oa, ya2);
}

#if defined(__arm__)
#include "dsp/drum_synth/rings_modes.h"
#endif

/// Each sample's four lanes into one
RINGS_IN_ORDER void sumLanes(const float* from, float* out) {
	const float* const end = out + kRun;
	do {
		const float32x4_t a = vld1q_f32(from);
		const float32x4_t b = vld1q_f32(from + 4);
		const float32x4_t c = vld1q_f32(from + 8);
		const float32x4_t d = vld1q_f32(from + 12);
		float32x2_t la = vadd_f32(vget_low_f32(a), vget_high_f32(a));
		float32x2_t lb = vadd_f32(vget_low_f32(b), vget_high_f32(b));
		float32x2_t lc = vadd_f32(vget_low_f32(c), vget_high_f32(c));
		float32x2_t ld = vadd_f32(vget_low_f32(d), vget_high_f32(d));
		la = vpadd_f32(la, lb);
		lc = vpadd_f32(lc, ld);
		vst1_f32(out, la);
		vst1_f32(out + 2, lc);
		from += 16;
		out += 4;
	} while (out != end);
}

/// The resonator: dx is the input's x[n] - x[n-2], out gets the mode sum
template <bool kInput, bool kRamp>
void modalCore(Voice& v, const float* dx, float* out, const float* gainStep) {
	alignas(16) float acc[kRun * 4];
	int32_t list[kModeGroups];
	int32_t count = 0;
	for (int32_t k = 0; k < v.numGroups; k++) {
		if ((v.alive >> k) & 1u) {
			list[count++] = k;
		}
	}
	if (count == 0) {
		std::memset(out, 0, kRun * sizeof(float));
		return;
	}
	// The lowest four. Above about 130 Hz the plain form is in tune to a fraction of a cent: they join the rest.
	int32_t i = 0;
	if (list[0] == 0 && v.modalFrequency < 0.003f) {
		modePass<true, kInput, kRamp, true>(v, 0, dx, acc, gainStep);
		i = 1;
	}
	for (; i < count; i++) {
#if defined(__arm__)
		if constexpr (kRamp) {
			(i == 0) ? modesFourMoving<true, kInput>(v, list[i], dx, acc, gainStep)
			         : modesFourMoving<false, kInput>(v, list[i], dx, acc, gainStep);
		}
		else if (i + 1 < count) {
			(i == 0) ? modesEight<true, kInput>(v, list[0], list[1], dx, acc)
			         : modesEight<false, kInput>(v, list[i], list[i + 1], dx, acc);
			i++;
		}
		else {
			(i == 0) ? modesFour<true, kInput>(v, list[0], dx, acc) : modesFour<false, kInput>(v, list[i], dx, acc);
		}
#else
		(i == 0) ? modePass<false, kInput, kRamp, true>(v, list[0], dx, acc, gainStep)
		         : modePass<false, kInput, kRamp, false>(v, list[i], dx, acc, gainStep);
#endif
	}
	sumLanes(acc, out);
}

/// n samples (a multiple of eight) of kModes modes that only ring, from slot on, added to out or starting it. As
/// y[n] = 2 r^4 cos(4 w) y[n - 4] - r^8 y[n - 8], each mode's vectors hold four samples in a row, which go straight
/// into the output, with no wait for the sample before.
template <int32_t kModes, bool kFirst>
RINGS_IN_ORDER void ringModes(Voice& v, int32_t slot, float* out, int32_t n) {
	float* const now = v.ringNow[slot];
	float* const past = v.ringPast[slot];
	const float* const by = v.ringBy[slot];
	float32x4_t a0 = vld1q_f32(now), a1 = vld1q_f32(now + 4), a2 = vld1q_f32(now + 8);
	float32x4_t b0 = vld1q_f32(past), b1 = vld1q_f32(past + 4), b2 = vld1q_f32(past + 8);
	float32x4_t a3, a4, b3, b4;
	const float32x2_t k0 = vld1_f32(by), k1 = vld1_f32(by + 2), k2 = vld1_f32(by + 4), k3 = vld1_f32(by + 6);
	const float32x2_t k4 = vld1_f32(by + 8);
	float32x2_t k5, k6, k7;
	if constexpr (kModes >= 4) {
		a3 = vld1q_f32(now + 12);
		b3 = vld1q_f32(past + 12);
		k5 = vld1_f32(by + 10);
	}
	if constexpr (kModes == 5) {
		a4 = vld1q_f32(now + 16);
		b4 = vld1q_f32(past + 16);
		k6 = vld1_f32(by + 12);
		k7 = vld1_f32(by + 14);
	}
	const float* const end = out + n;
	do {
		if constexpr (kModes == 5 && !kFirst) {
			b1 = vmulq_lane_f32(b1, k2, 0);
			b0 = vmulq_lane_f32(b0, k0, 1);
			b0 = vmlaq_lane_f32(b0, a0, k0, 0);
			a0 = vmulq_lane_f32(a0, k0, 1);
			b2 = vmulq_lane_f32(b2, k3, 1);
			b4 = vmulq_lane_f32(b4, k6, 1);
			b2 = vmlaq_lane_f32(b2, a2, k3, 0);
			a2 = vmulq_lane_f32(a2, k3, 1);
			a0 = vmlaq_lane_f32(a0, b0, k0, 0);
			b1 = vmlaq_lane_f32(b1, a1, k1, 1);
			float32x4_t s0 = vld1q_f32(out + 0);
			b4 = vmlaq_lane_f32(b4, a4, k6, 0);
			s0 = vmlaq_lane_f32(s0, b0, k1, 0);
			a1 = vmulq_lane_f32(a1, k2, 0);
			a4 = vmulq_lane_f32(a4, k6, 1);
			float32x4_t s1 = vld1q_f32(out + 4);
			a1 = vmlaq_lane_f32(a1, b1, k1, 1);
			b3 = vmulq_lane_f32(b3, k5, 0);
			a2 = vmlaq_lane_f32(a2, b2, k3, 0);
			b3 = vmlaq_lane_f32(b3, a3, k4, 1);
			s1 = vmlaq_lane_f32(s1, a0, k1, 0);
			s0 = vmlaq_lane_f32(s0, b1, k2, 1);
			a3 = vmulq_lane_f32(a3, k5, 0);
			s1 = vmlaq_lane_f32(s1, a1, k2, 1);
			a3 = vmlaq_lane_f32(a3, b3, k4, 1);
			s0 = vmlaq_lane_f32(s0, b2, k4, 0);
			s1 = vmlaq_lane_f32(s1, a2, k4, 0);
			a4 = vmlaq_lane_f32(a4, b4, k6, 0);
			s0 = vmlaq_lane_f32(s0, b3, k5, 1);
			s1 = vmlaq_lane_f32(s1, a3, k5, 1);
			s0 = vmlaq_lane_f32(s0, b4, k7, 0);
			s1 = vmlaq_lane_f32(s1, a4, k7, 0);
			vst1q_f32(out + 0, s0);
			vst1q_f32(out + 4, s1);
			out += 8;
		}
		else if constexpr (kModes == 5 && kFirst) {
			b0 = vmulq_lane_f32(b0, k0, 1);
			b1 = vmulq_lane_f32(b1, k2, 0);
			b1 = vmlaq_lane_f32(b1, a1, k1, 1);
			b0 = vmlaq_lane_f32(b0, a0, k0, 0);
			a1 = vmulq_lane_f32(a1, k2, 0);
			b2 = vmulq_lane_f32(b2, k3, 1);
			a0 = vmulq_lane_f32(a0, k0, 1);
			b2 = vmlaq_lane_f32(b2, a2, k3, 0);
			b3 = vmulq_lane_f32(b3, k5, 0);
			a0 = vmlaq_lane_f32(a0, b0, k0, 0);
			a1 = vmlaq_lane_f32(a1, b1, k1, 1);
			float32x4_t s0 = vmulq_lane_f32(b0, k1, 0);
			b3 = vmlaq_lane_f32(b3, a3, k4, 1);
			s0 = vmlaq_lane_f32(s0, b1, k2, 1);
			b4 = vmulq_lane_f32(b4, k6, 1);
			float32x4_t s1 = vmulq_lane_f32(a0, k1, 0);
			b4 = vmlaq_lane_f32(b4, a4, k6, 0);
			a4 = vmulq_lane_f32(a4, k6, 1);
			a2 = vmulq_lane_f32(a2, k3, 1);
			a2 = vmlaq_lane_f32(a2, b2, k3, 0);
			a3 = vmulq_lane_f32(a3, k5, 0);
			s1 = vmlaq_lane_f32(s1, a1, k2, 1);
			a3 = vmlaq_lane_f32(a3, b3, k4, 1);
			s0 = vmlaq_lane_f32(s0, b2, k4, 0);
			s1 = vmlaq_lane_f32(s1, a2, k4, 0);
			a4 = vmlaq_lane_f32(a4, b4, k6, 0);
			s0 = vmlaq_lane_f32(s0, b3, k5, 1);
			s1 = vmlaq_lane_f32(s1, a3, k5, 1);
			s0 = vmlaq_lane_f32(s0, b4, k7, 0);
			s1 = vmlaq_lane_f32(s1, a4, k7, 0);
			vst1q_f32(out + 0, s0);
			vst1q_f32(out + 4, s1);
			out += 8;
		}
		else if constexpr (kModes == 4 && !kFirst) {
			b3 = vmulq_lane_f32(b3, k5, 0);
			b1 = vmulq_lane_f32(b1, k2, 0);
			b0 = vmulq_lane_f32(b0, k0, 1);
			float32x4_t s0 = vld1q_f32(out + 0);
			b0 = vmlaq_lane_f32(b0, a0, k0, 0);
			b2 = vmulq_lane_f32(b2, k3, 1);
			b1 = vmlaq_lane_f32(b1, a1, k1, 1);
			a1 = vmulq_lane_f32(a1, k2, 0);
			a0 = vmulq_lane_f32(a0, k0, 1);
			s0 = vmlaq_lane_f32(s0, b0, k1, 0);
			a0 = vmlaq_lane_f32(a0, b0, k0, 0);
			float32x4_t s1 = vld1q_f32(out + 4);
			b2 = vmlaq_lane_f32(b2, a2, k3, 0);
			b3 = vmlaq_lane_f32(b3, a3, k4, 1);
			s0 = vmlaq_lane_f32(s0, b1, k2, 1);
			a1 = vmlaq_lane_f32(a1, b1, k1, 1);
			a2 = vmulq_lane_f32(a2, k3, 1);
			s1 = vmlaq_lane_f32(s1, a0, k1, 0);
			a2 = vmlaq_lane_f32(a2, b2, k3, 0);
			a3 = vmulq_lane_f32(a3, k5, 0);
			s1 = vmlaq_lane_f32(s1, a1, k2, 1);
			a3 = vmlaq_lane_f32(a3, b3, k4, 1);
			s0 = vmlaq_lane_f32(s0, b2, k4, 0);
			s1 = vmlaq_lane_f32(s1, a2, k4, 0);
			s0 = vmlaq_lane_f32(s0, b3, k5, 1);
			s1 = vmlaq_lane_f32(s1, a3, k5, 1);
			vst1q_f32(out + 0, s0);
			vst1q_f32(out + 4, s1);
			out += 8;
		}
		else if constexpr (kModes == 4 && kFirst) {
			b3 = vmulq_lane_f32(b3, k5, 0);
			b2 = vmulq_lane_f32(b2, k3, 1);
			b1 = vmulq_lane_f32(b1, k2, 0);
			b1 = vmlaq_lane_f32(b1, a1, k1, 1);
			b0 = vmulq_lane_f32(b0, k0, 1);
			b0 = vmlaq_lane_f32(b0, a0, k0, 0);
			a1 = vmulq_lane_f32(a1, k2, 0);
			b2 = vmlaq_lane_f32(b2, a2, k3, 0);
			a0 = vmulq_lane_f32(a0, k0, 1);
			b3 = vmlaq_lane_f32(b3, a3, k4, 1);
			a1 = vmlaq_lane_f32(a1, b1, k1, 1);
			a0 = vmlaq_lane_f32(a0, b0, k0, 0);
			float32x4_t s0 = vmulq_lane_f32(b0, k1, 0);
			s0 = vmlaq_lane_f32(s0, b1, k2, 1);
			a3 = vmulq_lane_f32(a3, k5, 0);
			a2 = vmulq_lane_f32(a2, k3, 1);
			a2 = vmlaq_lane_f32(a2, b2, k3, 0);
			float32x4_t s1 = vmulq_lane_f32(a0, k1, 0);
			s1 = vmlaq_lane_f32(s1, a1, k2, 1);
			a3 = vmlaq_lane_f32(a3, b3, k4, 1);
			s0 = vmlaq_lane_f32(s0, b2, k4, 0);
			s1 = vmlaq_lane_f32(s1, a2, k4, 0);
			s0 = vmlaq_lane_f32(s0, b3, k5, 1);
			s1 = vmlaq_lane_f32(s1, a3, k5, 1);
			vst1q_f32(out + 0, s0);
			vst1q_f32(out + 4, s1);
			out += 8;
		}
		else if constexpr (kModes == 3 && !kFirst) {
			b0 = vmulq_lane_f32(b0, k0, 1);
			b1 = vmulq_lane_f32(b1, k2, 0);
			b2 = vmulq_lane_f32(b2, k3, 1);
			float32x4_t s1 = vld1q_f32(out + 4);
			b0 = vmlaq_lane_f32(b0, a0, k0, 0);
			b1 = vmlaq_lane_f32(b1, a1, k1, 1);
			a0 = vmulq_lane_f32(a0, k0, 1);
			a1 = vmulq_lane_f32(a1, k2, 0);
			b2 = vmlaq_lane_f32(b2, a2, k3, 0);
			a0 = vmlaq_lane_f32(a0, b0, k0, 0);
			a2 = vmulq_lane_f32(a2, k3, 1);
			a1 = vmlaq_lane_f32(a1, b1, k1, 1);
			float32x4_t s0 = vld1q_f32(out + 0);
			s0 = vmlaq_lane_f32(s0, b0, k1, 0);
			s1 = vmlaq_lane_f32(s1, a0, k1, 0);
			a2 = vmlaq_lane_f32(a2, b2, k3, 0);
			s0 = vmlaq_lane_f32(s0, b1, k2, 1);
			s1 = vmlaq_lane_f32(s1, a1, k2, 1);
			s0 = vmlaq_lane_f32(s0, b2, k4, 0);
			s1 = vmlaq_lane_f32(s1, a2, k4, 0);
			vst1q_f32(out + 0, s0);
			vst1q_f32(out + 4, s1);
			out += 8;
		}
		else if constexpr (kModes == 3 && kFirst) {
			b1 = vmulq_lane_f32(b1, k2, 0);
			b0 = vmulq_lane_f32(b0, k0, 1);
			b2 = vmulq_lane_f32(b2, k3, 1);
			b2 = vmlaq_lane_f32(b2, a2, k3, 0);
			b0 = vmlaq_lane_f32(b0, a0, k0, 0);
			b1 = vmlaq_lane_f32(b1, a1, k1, 1);
			a0 = vmulq_lane_f32(a0, k0, 1);
			a2 = vmulq_lane_f32(a2, k3, 1);
			a1 = vmulq_lane_f32(a1, k2, 0);
			a0 = vmlaq_lane_f32(a0, b0, k0, 0);
			a1 = vmlaq_lane_f32(a1, b1, k1, 1);
			float32x4_t s0 = vmulq_lane_f32(b0, k1, 0);
			s0 = vmlaq_lane_f32(s0, b1, k2, 1);
			a2 = vmlaq_lane_f32(a2, b2, k3, 0);
			float32x4_t s1 = vmulq_lane_f32(a0, k1, 0);
			s1 = vmlaq_lane_f32(s1, a1, k2, 1);
			s0 = vmlaq_lane_f32(s0, b2, k4, 0);
			s1 = vmlaq_lane_f32(s1, a2, k4, 0);
			vst1q_f32(out + 0, s0);
			vst1q_f32(out + 4, s1);
			out += 8;
		}
	} while (out != end);
	vst1q_f32(now, a0);
	vst1q_f32(now + 4, a1);
	vst1q_f32(now + 8, a2);
	vst1q_f32(past, b0);
	vst1q_f32(past + 4, b1);
	vst1q_f32(past + 8, b2);
	if constexpr (kModes >= 4) {
		vst1q_f32(now + 12, a3);
		vst1q_f32(past + 12, b3);
	}
	if constexpr (kModes == 5) {
		vst1q_f32(now + 16, a4);
		vst1q_f32(past + 16, b4);
	}
}

/// The modes come to only ring: their first eight samples, into out, one after another as before
RINGS_SELDOM void startRinging(Voice& v, float* out) {
	std::memset(v.ringNow, 0, sizeof(v.ringNow));
	std::memset(v.ringPast, 0, sizeof(v.ringPast));
	std::memset(v.ringBy, 0, sizeof(v.ringBy));
	std::memset(out, 0, 8 * sizeof(float));
	int32_t count = 0;
	for (int32_t k = 0; k < v.numGroups; k++) {
		if (((v.alive >> k) & 1u) == 0) {
			continue;
		}
		const int32_t o = 4 * k;
		const float32x4_t c = vld1q_f32(v.c1 + o), a = vld1q_f32(v.a2 + o);
		const float32x4_t two = vdupq_n_f32(2.f);
		// The poles by how far they are from 2 and 1, which low modes need: twice the time ahead, twice over
		float32x4_t p = (k == 0) ? vld1q_f32(v.e1) : vsubq_f32(two, c);
		float32x4_t q = (k == 0) ? vld1q_f32(v.e2) : vsubq_f32(vdupq_n_f32(1.f), a);
		float32x4_t y1 = vld1q_f32(v.y1 + o), y2 = vld1q_f32(v.y2 + o);
		alignas(16) float y[8][4];
		for (auto& row : y) {
			const float32x4_t next =
			    (k == 0) ? lowModeStep<false>(y1, y2, nullptr, p, q, y1) : modeStep<false>(y1, y2, nullptr, c, a, y1);
			vst1q_f32(row, next);
			y2 = y1;
			y1 = next;
		}
		for (int32_t i = 0; i < 2; i++) {
			p = vsubq_f32(vsubq_f32(vmulq_n_f32(p, 4.f), vmulq_f32(p, p)), vaddq_f32(q, q));
			q = vsubq_f32(vaddq_f32(q, q), vmulq_f32(q, q));
		}
		alignas(16) float by[2][4];
		vst1q_f32(by[0], vsubq_f32(two, p));
		vst1q_f32(by[1], vsubq_f32(q, vdupq_n_f32(1.f)));
		for (int32_t j = 0; j < 4 && o + j < v.numModes; j++) {
			for (int32_t i = 0; i < 4; i++) {
				v.ringPast[count][i] = y[i][j];
				v.ringNow[count][i] = y[4 + i][j];
			}
			for (int32_t i = 0; i < 8; i++) {
				out[i] += y[i][j] * v.gain[o + j];
			}
			v.ringBy[count][0] = by[0][j];
			v.ringBy[count][1] = by[1][j];
			v.ringBy[count][2] = v.gain[o + j];
			v.ringMode[count++] = static_cast<int8_t>(o + j);
		}
	}
	v.ringCount = count;
	v.ringCheck = 0;
	v.ringFloor = 0.f;
	v.rings = true;
}

/// Back to where something can go in, or move
RINGS_SELDOM void stopRinging(Voice& v) {
	std::memset(v.y1, 0, sizeof(v.y1));
	std::memset(v.y2, 0, sizeof(v.y2));
	v.alive = 0;
	for (int32_t i = 0; i < v.ringCount; i++) {
		const int32_t m = v.ringMode[i];
		v.y1[m] = v.ringNow[i][3];
		v.y2[m] = v.ringNow[i][2];
		v.alive |= 1u << (m >> 2);
	}
	v.rings = false;
}

/// Nothing goes in and nothing moves, nor waits to: the modes do nothing but ring
[[gnu::always_inline]] inline bool onlyRings(const Voice& v, const Settings& s, float f0) {
	return v.rings && s.bow <= 0.f && s.position == v.lastPosition && f0 == v.modalFrequency
	       && s.structure == v.modalKey[0] && s.brightness * s.brightness == v.modalKey[1]
	       && s.damping == v.modalKey[2];
}

/// A run of modes that only ring
void ring(Voice& v, float* out) {
	int32_t n = v.run;
	if (!v.rings) {
		startRinging(v, out);
		out += 8;
		n -= 8;
	}
	else if (v.ringCount > 0) {
		// One 110 dB down rests, or one that can't be heard (as if it had some gain: the position may move). One is
		// looked at each run.
		const int32_t i = (v.ringCheck + 1 < v.ringCount) ? v.ringCheck + 1 : 0;
		v.ringCheck = i;
		const float32x4_t m = vabsq_f32(vld1q_f32(v.ringNow[i]));
		const float32x2_t m2 = vmax_f32(vget_low_f32(m), vget_high_f32(m));
		const float most = vget_lane_f32(vpmax_f32(m2, m2), 0);
		if (most < 2e-6f || most * std::max(std::fabs(v.ringBy[i][2]), 0.1f) < v.ringFloor) {
			const int32_t last = --v.ringCount;
			std::memcpy(v.ringNow[i], v.ringNow[last], sizeof(v.ringNow[i]));
			std::memcpy(v.ringPast[i], v.ringPast[last], sizeof(v.ringPast[i]));
			std::memcpy(v.ringBy[i], v.ringBy[last], sizeof(v.ringBy[i]));
			v.ringMode[i] = v.ringMode[last];
			std::memset(v.ringNow[last], 0, sizeof(v.ringNow[last]));
			std::memset(v.ringPast[last], 0, sizeof(v.ringPast[last]));
			std::memset(v.ringBy[last], 0, sizeof(v.ringBy[last]));
		}
	}
	if (v.ringCount == 0) {
		std::memset(out, 0, n * sizeof(float));
		return;
	}
	// Five at a time is quickest, then four, then three (with silent ones among them if there are no more)
	bool first = true;
	for (int32_t slot = 0; slot < v.ringCount;) {
		const int32_t left = v.ringCount - slot;
		const int32_t take = (left >= 8 || left == 5) ? 5 : (left == 4 || left == 7) ? 4 : 3;
		if (take == 5) {
			first ? ringModes<5, true>(v, slot, out, n) : ringModes<5, false>(v, slot, out, n);
		}
		else if (take == 4) {
			first ? ringModes<4, true>(v, slot, out, n) : ringModes<4, false>(v, slot, out, n);
		}
		else {
			first ? ringModes<3, true>(v, slot, out, n) : ringModes<3, false>(v, slot, out, n);
		}
		first = false;
		slot += take;
	}
}

void squareModes(Voice& v);

[[gnu::noinline]] void renderModal(Voice& v, const Settings& s, float f0, bool strike, float* out) {
	// The modes. A small move (vibrato, a slow LFO on a knob) can wait for the next run but one.
	const float brightness = s.brightness * s.brightness; // Rings squares it for the resonator
	const bool shaped =
	    v.modalValid && s.structure == v.modalKey[0] && brightness == v.modalKey[1] && s.damping == v.modalKey[2];
	v.modalAge++;
	if (v.moved) {
		tuneExciter(v, f0, s.brightness, {});
	}
	if (!shaped || f0 != v.modalFrequency) {
		if (!v.modalValid || strike || v.modalAge * kRun >= 64
		    || std::fabs(f0 - v.modalFrequency) > 0.002f * v.modalFrequency) {
			if (v.rings) {
				stopRinging(v);
			}
			v.calm = 0;
			if (!shaped) {
				shapeModes(v, s.structure, brightness, s.damping);
				v.modalKey[0] = s.structure;
				v.modalKey[1] = brightness;
				v.modalKey[2] = s.damping;
				v.modalValid = true;
			}
			tuneModes(v, f0, v.half ? kHalfTop : kModesTop);
			if (v.half) {
				squareModes(v);
			}
		}
	}

	// The input: the bow, and Rings' internal exciter, a pulse into the excitation filter
	alignas(16) float x[4 + kRun + 8];
	alignas(16) float dx[kRun];
	const float pulse = strike ? 0.25f * semitonesToRatio(v.excCutoff * v.excCutoff * 24.f) / v.excCutoff : 0.f;
	bool hasInput = excite(v, v.half ? bowGain(s.bow) * kHalfNoise : bowGain(s.bow), pulse, x + 4);
	if (!hasInput && (v.u1 != 0.f || v.u2 != 0.f)) {
		std::memset(x + 4, 0, kRun * sizeof(float));
		hasInput = true;
	}
	if (hasInput) {
		if (v.rings) {
			stopRinging(v);
		}
		v.calm = 0;
		x[2] = v.u2;
		x[3] = v.u1;
		v.u2 = x[kRun + 2];
		v.u1 = x[kRun + 3];
		if (std::fabs(v.u1) + std::fabs(v.u2) < 1e-7f) {
			v.u1 = v.u2 = 0.f;
		}
		const float* const past = x + (v.half ? 3 : 2); // Two samples of the full rate
		for (int32_t i = 0; i < kRun; i += 4) {
			vst1q_f32(dx + i, vsubq_f32(vld1q_f32(x + 4 + i), vld1q_f32(past + i)));
		}
		v.alive = (1u << v.numGroups) - 1u;
	}
	else if (!v.rings && v.numGroups > 0) {
		// Nothing goes in: a group of modes 110 dB down rests. One is looked at each run.
		const int32_t k = (v.checkGroup + 1 < v.numGroups) ? v.checkGroup + 1 : 0;
		v.checkGroup = k;
		const float32x4_t m = vmaxq_f32(vabsq_f32(vld1q_f32(v.y1 + 4 * k)), vabsq_f32(vld1q_f32(v.y2 + 4 * k)));
		const float32x2_t m2 = vmax_f32(vget_low_f32(m), vget_high_f32(m));
		if (vget_lane_f32(vpmax_f32(m2, m2), 0) < 2e-6f) {
			v.alive &= ~(1u << k);
			vst1q_f32(v.y1 + 4 * k, vdupq_n_f32(0.f));
			vst1q_f32(v.y2 + 4 * k, vdupq_n_f32(0.f));
		}
	}

	if (s.position != v.lastPosition) {
		if (v.rings) {
			stopRinging(v);
		}
		v.calm = 0;
		alignas(16) float target[kMaxModes];
		computeGains(s.position, v.numModes, target);
		const bool jump = v.lastPosition < 0.f;
		v.lastPosition = s.position;
		if (!jump) {
			alignas(16) float step[kMaxModes];
			for (int32_t i = 0; i < kMaxModes; i += 4) {
				vst1q_f32(step + i, vmulq_n_f32(vsubq_f32(vld1q_f32(target + i), vld1q_f32(v.gain + i)), 1.f / kRun));
			}
			hasInput ? modalCore<true, true>(v, dx, out, step) : modalCore<false, true>(v, dx, out, step);
			std::memcpy(v.gain, target, sizeof(target));
			return;
		}
		std::memcpy(v.gain, target, sizeof(target));
	}
	if (!hasInput && ++v.calm > 2) [[likely]] {
		ring(v, out);
		return;
	}
	hasInput ? modalCore<true, false>(v, dx, out, nullptr) : modalCore<false, false>(v, dx, out, nullptr);
}

// Strings ------------------------------------------------------------------------------------------------------------

/// The first string's damping FIR on a run of what goes into it
RINGS_IN_ORDER void enter(Voice& v, float* x) {
	const float32x2_t h = vld1_f32(v.entryTaps);
	float32x4_t before = vcombine_f32(vdup_n_f32(0.f), vld1_f32(v.entryPast));
	vst1_f32(v.entryPast, vld1_f32(x + v.run - 2));
	const float* const end = x + v.run;
	do {
		const float32x4_t a = vld1q_f32(x);
		const float32x4_t b = vld1q_f32(x + 4);
		float32x4_t a2 = vextq_f32(before, a, 2);
		float32x4_t b2 = vextq_f32(a, b, 2);
		float32x4_t a1 = vextq_f32(before, a, 3);
		float32x4_t b1 = vextq_f32(a, b, 3);
		a2 = vaddq_f32(a2, a);
		b2 = vaddq_f32(b2, b);
		a1 = vmulq_lane_f32(a1, h, 1);
		b1 = vmulq_lane_f32(b1, h, 1);
		before = b;
		a1 = vmlaq_lane_f32(a1, a2, h, 0);
		b1 = vmlaq_lane_f32(b1, b2, h, 0);
		vst1q_f32(x, a1);
		vst1q_f32(x + 4, b1);
		x += 8;
	} while (x != end);
}

/// Rings' plucker: a noise burst through a comb, then a low pass, added to x or starting it
RINGS_IN_ORDER void pluck(Voice& v, float* x, bool first) {
	alignas(16) float y[kRun + 8];
	const int32_t burst = std::min(v.plRemaining, kRun);
	if (burst > 0) {
		v.noise(y);
		v.plRemaining -= burst;
	}
	std::memset(y + burst, 0, (kRun - burst) * sizeof(float));

	const auto di = static_cast<uint32_t>(v.plPeriod);
	const float df = v.plPeriod - static_cast<float>(di);
	const float ga = v.plGain * (1.f - df), gb = v.plGain * df;
	const uint32_t wp = v.plWp;
	float* const comb = v.plComb;
	if (di >= 8) {
		const float32x2_t gains = {ga, gb};
		for (int32_t i = 0; i < kRun; i += 8) {
			const float* const b = comb + ((wp + i - di - 1) & (kPluckSize - 1));
			float* const w = comb + wp + i;
			float32x4_t yb = vld1q_f32(y + i + 4);
			const float32x4_t tb = vld1q_f32(b + 5);
			const float32x4_t ta = vld1q_f32(b + 1);
			const float32x4_t oa = vld1q_f32(b);
			float32x4_t ya = vld1q_f32(y + i);
			ya = vmlaq_lane_f32(ya, ta, gains, 0);
			yb = vmlaq_lane_f32(yb, tb, gains, 0);
			const float32x4_t ob = vld1q_f32(b + 4);
			ya = vmlaq_lane_f32(ya, oa, gains, 1);
			yb = vmlaq_lane_f32(yb, ob, gains, 1);
			vst1q_f32(y + i, ya);
			vst1q_f32(w, ya);
			vst1q_f32(w + 4, yb);
			vst1q_f32(y + i + 4, yb);
			if (wp == 0) [[unlikely]] {
				vst1q_f32(w + kPluckSize, ya);
				vst1q_f32(w + kPluckSize + 4, yb);
			}
		}
	}
	else if (di >= 4) {
		for (int32_t i = 0; i < kRun; i += 4) {
			const float* const b = comb + ((wp + i - di - 1) & (kPluckSize - 1));
			const float32x4_t t = vmlaq_n_f32(vmlaq_n_f32(vld1q_f32(y + i), vld1q_f32(b + 1), ga), vld1q_f32(b), gb);
			vst1q_f32(y + i, t);
			vst1q_f32(comb + wp + i, t);
			if (wp == 0) {
				vst1q_f32(comb + kPluckSize + i, t);
			}
		}
	}
	else {
		for (int32_t i = 0; i < kRun; i++) {
			y[i] += ga * comb[(wp + i - di) & (kPluckSize - 1)] + gb * comb[(wp + i - di - 1) & (kPluckSize - 1)];
			comb[wp + i] = y[i];
			if (wp == 0) {
				comb[kPluckSize + i] = y[i];
			}
		}
	}
	v.plWp = (wp + kRun) & (kPluckSize - 1);

	v.plucker.run<false>(v.plState, y, v.plucker.gain, y, kRun);
	if (!v.entryApart) {
		enter(v, y);
	}
	if (first) {
		std::memset(x, 0, kRun * sizeof(float));
	}
	float32x4_t peak = vdupq_n_f32(0.f), peak2 = peak, sum = peak, sum2 = peak;
	const float32x4_t dc = vdupq_n_f32(v.plDc);
	const float *p = y, *const end = y + kRun;
	float* o = x;
	do {
		float32x4_t a = vld1q_f32(p);
		float32x4_t b = vld1q_f32(p + 4);
		p += 8;
		const float32x4_t xb = vld1q_f32(o + 4);
		a = vsubq_f32(a, dc);
		b = vsubq_f32(b, dc);
		const float32x4_t c = vabsq_f32(a);
		sum = vaddq_f32(sum, a);
		sum2 = vaddq_f32(sum2, b);
		const float32x4_t xa = vld1q_f32(o);
		const float32x4_t d = vabsq_f32(b);
		peak = vmaxq_f32(peak, c);
		peak2 = vmaxq_f32(peak2, d);
		a = vaddq_f32(a, xa);
		b = vaddq_f32(b, xb);
		vst1q_f32(o, a);
		vst1q_f32(o + 4, b);
		o += 8;
	} while (p != end);
	sum = vaddq_f32(sum, sum2);
	peak = vmaxq_f32(peak, peak2);
	followDc(v.plDc, sum);
	const float32x2_t high = vmax_f32(vget_low_f32(peak), vget_high_f32(peak));
	if (v.plRemaining == 0 && vget_lane_f32(vpmax_f32(high, high), 0) < 2e-4f) {
		v.plActive = false;
	}
}

/// Works out the strings' frequencies (two or four), as semitones above the played note
RINGS_SELDOM void sympatheticOffsets(Voice& v, const Settings& s, float* offsets, int32_t numStrings) {
	if (v.model == Model::CHORD) {
		// Structure picks the chord, with Rings' hysteresis
		const float c = s.structure * static_cast<float>(kNumChords - 1);
		const float hysteresis = (c - static_cast<float>(v.chord) > 0.f) ? -0.1f : 0.1f;
		v.chord = std::clamp<int32_t>(static_cast<int32_t>(c + hysteresis + 0.5f), 0, kNumChords - 1);
		for (int32_t i = 0; i < 4; i++) {
			offsets[i] = (numStrings == 2) ? kChords2[v.chord][std::min<int32_t>(i, 1)] : kChords[v.chord][i];
		}
		return;
	}
	// Rings' ComputeSympatheticStringsNotes with the tonic at the played note
	constexpr float kNotes[9] = {0.f, -12.f, -7.01955f, 0.f, 7.01955f, 12.f, 19.01955f, 24.f, 24.f};
	float parameter = s.structure;
	// Two strings: the struck one and one sympathetic, none detuned. Four: three, then the first detuned.
	const int32_t tuned = (numStrings == 2) ? 2 : 3;
	for (int32_t i = 0; i < tuned; i++) {
		float note = 3.f;
		if (i != 0) {
			note = parameter * 7.f;
			parameter += (1.f - parameter) * 0.2f;
		}
		const auto integral = std::clamp<int32_t>(static_cast<int32_t>(note), 0, 7);
		const float fractional = squash(note - static_cast<float>(integral));
		offsets[i] = kNotes[integral] + (kNotes[integral + 1] - kNotes[integral]) * fractional;
	}
	if (numStrings == 2) {
		offsets[2] = offsets[3] = offsets[1];
	}
	else {
		offsets[3] = offsets[0] + 0.013f;
	}
}

/// What the strings' damping makes of their settings, at their frequencies now (String::ProcessInternal's setup)
RINGS_SELDOM void tuneDamping(Voice& v, int32_t numStrings) {
	std::memcpy(v.laneFreqKey, v.sFreq, sizeof(v.laneFreqKey));
	const float32x4_t freq = vld1q_f32(v.sFreq);
	const float32x4_t delay = vld1q_f32(v.laneDelay);
	const float32x4_t damping = vld1q_f32(v.laneDamp);
	const float32x4_t brightness0 = vld1q_f32(v.laneBright);
	const float32x4_t lfDamping = vmulq_f32(damping, vsubq_f32(vdupq_n_f32(2.f), damping));
	// rt60 = 0.07 * 2^(lfDamping * 8) * sr; -120 * delay / rt60 semitones, at most -127
	const float32x4_t rt60 =
	    vmulq_f32(vdupq_n_f32(0.07f * kSampleRate), exp2Fast(vmulq_f32(lfDamping, vdupq_n_f32(8.f))));
	const float32x4_t base =
	    vmaxq_f32(vmulq_f32(vmulq_f32(vdupq_n_f32(-120.f), delay), reciprocal(rt60)), vdupq_n_f32(-127.f));
	float32x4_t dampingCoefficient = exp2Fast(vmulq_f32(base, vdupq_n_f32(1.f / 12.f)));
	float32x4_t brightness = vmulq_f32(brightness0, brightness0);
	// damping cutoff = min(24 + damping^2 * 48 + brightness^2 * 24, 84) semitones
	float32x4_t dampingCutoff = vmlaq_f32(vmlaq_f32(vdupq_n_f32(24.f), vmulq_f32(damping, damping), vdupq_n_f32(48.f)),
	                                      brightness, vdupq_n_f32(24.f));
	dampingCutoff = vminq_f32(dampingCutoff, vdupq_n_f32(84.f));
	float32x4_t dampingF =
	    vminq_f32(vmulq_f32(freq, exp2Fast(vmulq_f32(dampingCutoff, vdupq_n_f32(1.f / 12.f)))), vdupq_n_f32(0.499f));
	// Crossfade to infinite decay from damping 0.95
	const float32x4_t toInfinite =
	    vmulq_f32(vmaxq_f32(vsubq_f32(damping, vdupq_n_f32(0.95f)), vdupq_n_f32(0.f)), vdupq_n_f32(20.f));
	dampingCoefficient = vmlaq_f32(dampingCoefficient, toInfinite, vsubq_f32(vdupq_n_f32(1.f), dampingCoefficient));
	brightness = vmlaq_f32(brightness, toInfinite, vsubq_f32(vdupq_n_f32(1.f), brightness));
	dampingF = vmlaq_f32(dampingF, toInfinite, vsubq_f32(vdupq_n_f32(0.4999f), dampingF));
	dampingCutoff = vmlaq_f32(dampingCutoff, toInfinite, vsubq_f32(vdupq_n_f32(128.f), dampingCutoff));

	// The FIR's taps, the damping folded in: (1 + brightness) / 2, (1 - brightness) / 4
	const float32x4_t one = vdupq_n_f32(1.f);
	float32x4x2_t h;
	h.val[0] = vmulq_f32(vmulq_n_f32(vsubq_f32(one, brightness), 0.25f), dampingCoefficient);
	h.val[1] = vmulq_f32(vmulq_n_f32(vaddq_f32(one, brightness), 0.5f), dampingCoefficient);
	vst2q_f32(v.laneH[0], h);
	// Low pass, stmlib Svf::set_f_q<FREQUENCY_ACCURATE>(f, 0.5), and the delay it adds, taken off the string
	alignas(16) float g[4], cutoffs[4];
	vst1q_f32(g, tanAccurate(dampingF));
	vst1q_f32(cutoffs, dampingCutoff);
	for (int32_t l = 0; l < numStrings; l++) {
		const float before = v.damping[l].gain;
		v.damping[l].set(g[l], 2.f);
		const float ratio = v.damping[l].gain * reciprocal(before); // What went in last has the gain in it
		v.lpState[l][0] *= ratio;
		v.lpState[l][1] *= ratio;
		v.laneCompensation[l] = 1.f - lookup(kSvfShift, cutoffs[l]);
	}
}

/// One run of the strings' settings (Rings' Part::RenderStringVoice and String::ProcessInternal setup)
void setupStrings(Voice& v, const Settings& s, float f0, int32_t numStrings) {
	// What each string is tuned to and how it rings
	bool stale = false;
	if (!v.laneValid || v.laneKey[0] != s.structure || v.laneKey[1] != s.brightness || v.laneKey[2] != s.damping
	    || v.laneKey[3] != static_cast<float>(numStrings)) {
		float offsets[4] = {0.f, 0.f, 0.f, 0.f};
		if (numStrings > 1) {
			sympatheticOffsets(v, s, offsets, numStrings);
		}
		for (int32_t l = 0; l < 4; l++) {
			float b = s.brightness;
			float d = s.damping;
			float glide = 1.f; // Lands at once
			if (l > 0) {
				// The sympathetic strings
				b *= (2.f - b);
				b *= (2.f - b);
				d = 0.7f + s.damping * 0.27f;
				// 2^(3 (b - 1)) a block of Rings' 24 samples
				glide = 1.f
				        - exp2Fast(log2Fast(1.f - semitonesToRatio((b - 1.f) * 36.f))
				                   * (static_cast<float>(kRun) / kBlock));
			}
			const int32_t lane = std::min(l, numStrings - 1);
			const float stringIndex = static_cast<float>(lane) / static_cast<float>(numStrings);
			v.laneRatio[l] = semitonesToRatio(offsets[lane]);
			v.laneBright[l] = b;
			v.laneDamp[l] = d + stringIndex * (0.95f - d);
			v.laneGlide[l] = glide;
		}
		v.laneKey[0] = s.structure;
		v.laneKey[1] = s.brightness;
		v.laneKey[2] = s.damping;
		v.laneKey[3] = static_cast<float>(numStrings);
		v.laneValid = true;
		stale = true;
	}
	if (stale || !v.settled || f0 != v.stringsNote) {
		v.stringsNote = f0;
		// Glide (String::set_frequency(f, coefficient))
		const float32x4_t target = vmulq_n_f32(vld1q_f32(v.laneRatio), f0);
		float32x4_t freq = vld1q_f32(v.sFreq);
		if (v.stringsFresh) {
			freq = target;
		}
		const float32x4_t to = vsubq_f32(target, freq);
		freq = vmlaq_f32(freq, vld1q_f32(v.laneGlide), to);
		const uint32x4_t near = vcltq_f32(vabsq_f32(to), vmulq_n_f32(target, 1e-5f));
		freq = vbslq_f32(near, target, freq);
		vst1q_f32(v.sFreq, freq);
		const uint32x2_t all = vand_u32(vget_low_u32(near), vget_high_u32(near));
		const float32x4_t key = vld1q_f32(v.laneFreqKey);
		const uint32x4_t far = vcgtq_f32(vabsq_f32(vsubq_f32(freq, key)), vmulq_n_f32(key, 0.004f));
		const uint32x2_t any = vorr_u32(vget_low_u32(far), vget_high_u32(far));
		const bool moved = vget_lane_u32(vpmax_u32(any, any), 0) != 0u;
		v.settled = vget_lane_u32(vpmin_u32(all, all), 0) != 0u;
		const float32x4_t delay =
		    vminq_f32(vmaxq_f32(reciprocal(freq), vdupq_n_f32(4.f)), vdupq_n_f32(kLineSize - 4.f));
		vst1q_f32(v.laneDelay, delay);
		if (stale || moved || v.stringsFresh) {
			tuneDamping(v, numStrings);
		}
		vst1q_f32(v.laneEff, vmlaq_f32(vdupq_n_f32(-1.f), delay, vld1q_f32(v.laneCompensation)));
	}
}

/// How much of their lines the strings go round in. The less it is, the less of them there is to fetch: a voice's whole
/// lines wouldn't stay in the cache with a few others'. A power of two that a fresh voice's delays are well under, or
/// all of it for good once they've got longer than that (or if they're bent every sample). Nothing is heard of it.
RINGS_SELDOM void fitLines(Voice& v, int32_t numStrings, bool bends) {
	float longest = 0.f;
	for (int32_t l = 0; l < numStrings; l++) {
		longest = std::max(longest, v.laneEff[l]);
	}
	// A run ahead of it, and what half rate needs (a sixteenth more, and 48 samples)
	const int32_t need = static_cast<int32_t>(longest * 1.07f) + kLongRun + 72;
	uint32_t size = kLineSize;
	if (v.stringsFresh && !bends) {
		while (size > 512 && need <= static_cast<int32_t>(size / 2)) {
			size /= 2;
		}
		v.lineMask = size - 1;
		return;
	}
	const uint32_t was = v.lineMask + 1;
	if (was == kLineSize || (!bends && need <= static_cast<int32_t>(was))) {
		return;
	}
	// What there is of the string goes where a whole line has it
	for (int32_t l = 0; l < numStrings; l++) {
		float* const line = v.line[l];
		for (uint32_t back = kRun; back <= was; back += kRun) {
			const uint32_t from = (v.wp - back) & v.lineMask, to = (v.wp - back) & kLineMask;
			if (from != to) {
				std::memcpy(line + to, line + from, kRun * sizeof(float));
			}
		}
		std::memcpy(line + kLineSize, line, kLineGuard * sizeof(float));
	}
	v.lineMask = kLineMask;
}

/// The input every string voice shares (Rings' RenderStringVoice up to the strings): bow, gain, excitation filter,
/// the plucker's noise burst, DC blocker, and the first string's damping FIR. False if that's silence.
bool stringInput(Voice& v, const Settings& s, float f0, bool strike, int32_t numStrings, float* x) {
	if (v.moved || !v.settled) {
		setupStrings(v, s, f0, numStrings);
		fitLines(v, numStrings, numStrings == 1 && (s.structure < 0.24f || s.structure > 0.75f));
	}
	if (v.moved) {
		tuneExciter(v, f0, s.brightness, entryOf(v.laneH[0]));
		std::memcpy(v.entryTaps, v.laneH[0], sizeof(v.entryTaps));
	}
	const float share = (numStrings == 1) ? 0.70710678f : (numStrings == 2) ? 0.5f : 0.35355339f;
	bool hasInput = excite(v, bowGain(s.bow) * share, 0.f, x);
	if (strike) {
		const float ratio = s.position * 0.9f + 0.05f;
		float period = ratio / f0;
		v.plRemaining = static_cast<int32_t>(period);
		while (period >= 255.f) {
			period *= 0.5f;
		}
		v.plPeriod = std::max(period, 1.f);
		v.plGain = (1.f - s.position) * 0.8f;
		v.plucker.set(tanDirty(std::min(v.excCutoff * 8.f, 0.499f)), 1.f);
		if (!v.plActive) {
			std::memset(v.plComb, 0, sizeof(v.plComb));
			std::memset(v.plState, 0, sizeof(v.plState));
			v.plActive = true;
		}
	}
	if (v.plActive) {
		pluck(v, x, !hasInput);
		hasInput = true;
	}
	if (hasInput && v.entryApart) {
		enter(v, x);
	}
	deluge::cpu_meter::probePart(deluge::cpu_meter::kPartInput);
	return hasInput;
}

/// The pickups' places are in 2^20ths of a sample
constexpr int32_t kPlaceBits = 20;
constexpr int32_t kPlace = 1 << kPlaceBits;

/// Where the strings' pickups are going this run
[[gnu::always_inline]] inline void movePickups(Voice& v, const Settings& s, int32_t numStrings, int32_t samples,
                                               int32_t* target) {
	float32x4_t position = vdupq_n_f32(s.position);
	if (numStrings > 1) {
		// The LFOs (Rings': 0.5, 0.35, 0.211 and 0.171 Hz for a voice's strings) wobble the sympathetic strings'
		constexpr float kStep = 1.f / kSampleRate;
		constexpr float32x4_t kSteps = {0.5f * kStep, 0.35f * kStep, 0.211f * kStep, 0.171f * kStep};
		const float32x4_t increments = vmulq_n_f32(kSteps, static_cast<float>(samples));
		float32x4_t phase = vld1q_f32(v.lfoPhase);
		// (1 + cos(2 pi phase)) / 2 = sin(pi (phase - 1/2))^2
		const float32x4_t x = vsubq_f32(phase, vdupq_n_f32(0.5f));
		const float32x4_t x2 = vmulq_f32(x, x);
		float32x4_t y = vmlaq_n_f32(vdupq_n_f32(-5.1369f), x2, 2.2998f);
		y = vmulq_f32(x, vmlaq_f32(vdupq_n_f32(3.1406f), x2, y));
		phase = vaddq_f32(phase, increments);
		vst1q_f32(v.lfoPhase, vsubq_f32(phase, vcvtq_f32_s32(vcvtq_s32_f32(phase))));
		const float amount = (0.5f - std::fabs(0.5f - s.position)) * 0.9f;
		position = vsetq_lane_f32(s.position, vmlaq_n_f32(position, vmulq_f32(y, y), amount), 0);
	}
	const float32x4_t clamped =
	    vmlsq_n_f32(vdupq_n_f32(0.5f), vabsq_f32(vsubq_f32(position, vdupq_n_f32(0.5f))), 0.98f);
	vst1q_s32(target,
	          vcvtq_n_s32_f32(vmaxq_f32(vmulq_f32(vld1q_f32(v.laneDelay), clamped), vdupq_n_f32(1.f)), kPlaceBits));
}

/// What a tap k samples back holds: nothing, until k samples have been written. All ones where it's string data.
[[gnu::always_inline]] inline uint32x4_t written(int32_t valid, int32_t lastTap) {
	const int32x4_t lanes = {0, 1, 2, 3};
	return vcgeq_s32(vaddq_s32(vdupq_n_s32(valid), lanes), vdupq_n_s32(lastTap));
}
[[gnu::always_inline]] inline float32x4_t masked(float32x4_t x, uint32x4_t mask) {
	return vreinterpretq_f32_u32(vandq_u32(vreinterpretq_u32_f32(x), mask));
}

/// What goes into a string this run besides what comes back round it: x times gain, or nothing
struct StringIn {
	const float* x;
	float gain;
};

/// The dispersion's all pass (stmlib DelayLine::Allpass) on four samples, d (4 or more) samples long
[[gnu::always_inline]] inline float32x4_t allPass(Voice& v, float32x4_t sv, uint32_t at, uint32_t d, float gain) {
	float32x4_t read = vld1q_f32(v.stretch + ((at - d) & kStretchMask));
	const int32_t valid = v.valid + static_cast<int32_t>(at & (kRun - 1));
	if (valid < static_cast<int32_t>(d)) [[unlikely]] {
		read = masked(read, written(valid, d));
	}
	const float32x4_t write = vmlaq_n_f32(sv, read, gain);
	const uint32_t w = at & kStretchMask;
	vst1q_f32(v.stretch + w, write);
	if (w < kLongRun) {
		vst1q_f32(v.stretch + w + kStretchSize, write);
	}
	return vmlsq_n_f32(read, write, gain);
}

/// The damping's FIR on four samples; prev holds the four before, and is left with these
[[gnu::always_inline]] inline float32x4_t dampFir(float32x4_t sv, float32x4_t& prev, float h0, float h1) {
	const float32x4_t one = vextq_f32(prev, sv, 3), two = vextq_f32(prev, sv, 2);
	prev = sv;
	return vmlaq_n_f32(vmulq_n_f32(vaddq_f32(sv, two), h1), one, h0);
}

/// The start of a line again at its end, for reads across it
[[gnu::always_inline]] inline void guardLine(float* line, uint32_t mask, uint32_t w, int32_t n) {
	if (w < kLineGuard) [[unlikely]] {
		for (int32_t i = 0; i < n; i += 4) {
			vst1q_f32(line + w + mask + 1 + i, vld1q_f32(line + w + i));
		}
	}
}

/// Finishes four samples: the damping's low pass, into the line
[[gnu::always_inline]] inline void writeString(Voice& v, int32_t l, const float* u, uint32_t w) {
	float* const line = v.line[l];
	const LowPass& damping = v.damping[l];
	w &= v.lineMask;
	vst1q_f32(line + w, damping.four(v.lpState[l], vmulq_n_f32(vld1q_f32(u), damping.gain)));
	guardLine(line, v.lineMask, w, 4);
}

/// What a string that holds still reads and writes
struct Held {
	const float* p; ///< The oldest tap
	const float* s; ///< The all pass's line, read
	float* sw;      ///< and written
	const float* x; ///< The input
	float32x4_t taps;
	float32x2_t more; ///< The gain of the input, and the all pass's
};

/// n (a multiple of kSamples) samples of a string that holds still, up to its damping's low pass: its interpolation and
/// the damping's FIR in one, the all pass, and what comes in (as it is where there's an all pass, which only the one
/// string has)
template <bool kStretched, bool kInput, int32_t kSamples>
[[gnu::always_inline]] inline void holdSamples(const Held& held, float* u, int32_t n) {
	const float* p = held.p;
	const float* s = held.s;
	const float* x = held.x;
	float* sw = held.sw;
	const float32x2_t k01 = vget_low_f32(held.taps), k23 = vget_high_f32(held.taps), more = held.more;
	do {
		if constexpr (kSamples == 16 && !kStretched && !kInput) {
			const float32x4_t t0b = vld1q_f32(p + 4);
			const float32x4_t t0a = vld1q_f32(p + 0);
			const float32x4_t t2b = vld1q_f32(p + 6);
			const float32x4_t t1c = vld1q_f32(p + 9);
			const float32x4_t t3a = vld1q_f32(p + 3);
			const float32x4_t t0d = vld1q_f32(p + 12);
			const float32x4_t t0c = vld1q_f32(p + 8);
			float32x4_t sa = vmulq_lane_f32(t0a, k01, 0);
			const float32x4_t t1d = vld1q_f32(p + 13);
			float32x4_t sc = vmulq_lane_f32(t0c, k01, 0);
			const float32x4_t t2a = vld1q_f32(p + 2);
			const float32x4_t t1a = vld1q_f32(p + 1);
			const float32x4_t t1b = vld1q_f32(p + 5);
			float32x4_t sb = vmulq_lane_f32(t0b, k01, 0);
			float32x4_t sd = vmulq_lane_f32(t0d, k01, 0);
			sc = vmlaq_lane_f32(sc, t1c, k01, 1);
			sb = vmlaq_lane_f32(sb, t1b, k01, 1);
			const float32x4_t t2d = vld1q_f32(p + 14);
			sa = vmlaq_lane_f32(sa, t1a, k01, 1);
			const float32x4_t t2c = vld1q_f32(p + 10);
			sd = vmlaq_lane_f32(sd, t1d, k01, 1);
			sb = vmlaq_lane_f32(sb, t2b, k23, 0);
			const float32x4_t t3d = vld1q_f32(p + 15);
			const float32x4_t t3c = vld1q_f32(p + 11);
			sc = vmlaq_lane_f32(sc, t2c, k23, 0);
			sd = vmlaq_lane_f32(sd, t2d, k23, 0);
			sa = vmlaq_lane_f32(sa, t2a, k23, 0);
			const float32x4_t t3b = vld1q_f32(p + 7);
			sc = vmlaq_lane_f32(sc, t3c, k23, 1);
			sa = vmlaq_lane_f32(sa, t3a, k23, 1);
			sb = vmlaq_lane_f32(sb, t3b, k23, 1);
			sd = vmlaq_lane_f32(sd, t3d, k23, 1);
			vst1q_f32(u + 8, sc);
			vst1q_f32(u + 0, sa);
			vst1q_f32(u + 4, sb);
			p += 16;
			vst1q_f32(u + 12, sd);
			u += 16;
		}
		else if constexpr (kSamples == 16 && !kStretched && kInput) {
			const float32x4_t t0c = vld1q_f32(p + 8);
			const float32x4_t t1a = vld1q_f32(p + 1);
			const float32x4_t xb = vld1q_f32(x + 4);
			const float32x4_t t0a = vld1q_f32(p + 0);
			const float32x4_t t0b = vld1q_f32(p + 4);
			float32x4_t sc = vmulq_lane_f32(t0c, k01, 0);
			const float32x4_t t1c = vld1q_f32(p + 9);
			float32x4_t sa = vmulq_lane_f32(t0a, k01, 0);
			const float32x4_t t1b = vld1q_f32(p + 5);
			sa = vmlaq_lane_f32(sa, t1a, k01, 1);
			sc = vmlaq_lane_f32(sc, t1c, k01, 1);
			const float32x4_t t2b = vld1q_f32(p + 6);
			float32x4_t sb = vmulq_lane_f32(t0b, k01, 0);
			const float32x4_t t1d = vld1q_f32(p + 13);
			const float32x4_t t2a = vld1q_f32(p + 2);
			const float32x4_t t0d = vld1q_f32(p + 12);
			const float32x4_t t2d = vld1q_f32(p + 14);
			const float32x4_t t3b = vld1q_f32(p + 7);
			const float32x4_t xc = vld1q_f32(x + 8);
			sb = vmlaq_lane_f32(sb, t1b, k01, 1);
			const float32x4_t t2c = vld1q_f32(p + 10);
			float32x4_t sd = vmulq_lane_f32(t0d, k01, 0);
			const float32x4_t t3d = vld1q_f32(p + 15);
			sd = vmlaq_lane_f32(sd, t1d, k01, 1);
			sa = vmlaq_lane_f32(sa, t2a, k23, 0);
			const float32x4_t t3c = vld1q_f32(p + 11);
			const float32x4_t xa = vld1q_f32(x + 0);
			sb = vmlaq_lane_f32(sb, t2b, k23, 0);
			const float32x4_t t3a = vld1q_f32(p + 3);
			sd = vmlaq_lane_f32(sd, t2d, k23, 0);
			p += 16;
			const float32x4_t xd = vld1q_f32(x + 12);
			sa = vmlaq_lane_f32(sa, t3a, k23, 1);
			sc = vmlaq_lane_f32(sc, t2c, k23, 0);
			sb = vmlaq_lane_f32(sb, t3b, k23, 1);
			sd = vmlaq_lane_f32(sd, t3d, k23, 1);
			sc = vmlaq_lane_f32(sc, t3c, k23, 1);
			sb = vmlaq_lane_f32(sb, xb, more, 0);
			sd = vmlaq_lane_f32(sd, xd, more, 0);
			sa = vmlaq_lane_f32(sa, xa, more, 0);
			sc = vmlaq_lane_f32(sc, xc, more, 0);
			vst1q_f32(u + 4, sb);
			vst1q_f32(u + 12, sd);
			vst1q_f32(u + 0, sa);
			vst1q_f32(u + 8, sc);
			x += 16;
			u += 16;
		}
		else if constexpr (kSamples == 16 && kStretched && !kInput) {
			const float32x4_t t0b = vld1q_f32(p + 4);
			const float32x4_t t0d = vld1q_f32(p + 12);
			const float32x4_t t2d = vld1q_f32(p + 14);
			const float32x4_t t0a = vld1q_f32(p + 0);
			const float32x4_t t1d = vld1q_f32(p + 13);
			const float32x4_t t2b = vld1q_f32(p + 6);
			const float32x4_t t1a = vld1q_f32(p + 1);
			const float32x4_t t0c = vld1q_f32(p + 8);
			float32x4_t rc = vld1q_f32(s + 8);
			const float32x4_t t1b = vld1q_f32(p + 5);
			const float32x4_t t2a = vld1q_f32(p + 2);
			const float32x4_t t3c = vld1q_f32(p + 11);
			float32x4_t sa = vmulq_lane_f32(t0a, k01, 0);
			float32x4_t sb = vmulq_lane_f32(t0b, k01, 0);
			const float32x4_t t3a = vld1q_f32(p + 3);
			const float32x4_t t1c = vld1q_f32(p + 9);
			sb = vmlaq_lane_f32(sb, t1b, k01, 1);
			float32x4_t sd = vmulq_lane_f32(t0d, k01, 0);
			float32x4_t sc = vmulq_lane_f32(t0c, k01, 0);
			sa = vmlaq_lane_f32(sa, t1a, k01, 1);
			sc = vmlaq_lane_f32(sc, t1c, k01, 1);
			const float32x4_t t2c = vld1q_f32(p + 10);
			sb = vmlaq_lane_f32(sb, t2b, k23, 0);
			float32x4_t ra = vld1q_f32(s + 0);
			sc = vmlaq_lane_f32(sc, t2c, k23, 0);
			const float32x4_t t3b = vld1q_f32(p + 7);
			sd = vmlaq_lane_f32(sd, t1d, k01, 1);
			float32x4_t rb = vld1q_f32(s + 4);
			sa = vmlaq_lane_f32(sa, t2a, k23, 0);
			sc = vmlaq_lane_f32(sc, t3c, k23, 1);
			sd = vmlaq_lane_f32(sd, t2d, k23, 0);
			sa = vmlaq_lane_f32(sa, t3a, k23, 1);
			sc = vmlaq_lane_f32(sc, rc, more, 1);
			sb = vmlaq_lane_f32(sb, t3b, k23, 1);
			const float32x4_t t3d = vld1q_f32(p + 15);
			float32x4_t rd = vld1q_f32(s + 12);
			sb = vmlaq_lane_f32(sb, rb, more, 1);
			sd = vmlaq_lane_f32(sd, t3d, k23, 1);
			sa = vmlaq_lane_f32(sa, ra, more, 1);
			rc = vmlsq_lane_f32(rc, sc, more, 1);
			p += 16;
			sd = vmlaq_lane_f32(sd, rd, more, 1);
			rb = vmlsq_lane_f32(rb, sb, more, 1);
			vst1q_f32(sw + 4, sb);
			ra = vmlsq_lane_f32(ra, sa, more, 1);
			vst1q_f32(sw + 0, sa);
			vst1q_f32(sw + 12, sd);
			rd = vmlsq_lane_f32(rd, sd, more, 1);
			vst1q_f32(sw + 8, sc);
			s += 16;
			vst1q_f32(u + 4, rb);
			vst1q_f32(u + 8, rc);
			vst1q_f32(u + 0, ra);
			vst1q_f32(u + 12, rd);
			sw += 16;
			u += 16;
		}
		else if constexpr (kSamples == 16 && kStretched && kInput) {
			const float32x4_t t0b = vld1q_f32(p + 4);
			const float32x4_t t0d = vld1q_f32(p + 12);
			float32x4_t rb = vld1q_f32(s + 4);
			const float32x4_t t2d = vld1q_f32(p + 14);
			const float32x4_t t2c = vld1q_f32(p + 10);
			const float32x4_t t1a = vld1q_f32(p + 1);
			const float32x4_t t0a = vld1q_f32(p + 0);
			const float32x4_t t3d = vld1q_f32(p + 15);
			const float32x4_t t2a = vld1q_f32(p + 2);
			const float32x4_t t1c = vld1q_f32(p + 9);
			const float32x4_t t0c = vld1q_f32(p + 8);
			float32x4_t sa = vmulq_lane_f32(t0a, k01, 0);
			sa = vmlaq_lane_f32(sa, t1a, k01, 1);
			float32x4_t sc = vmulq_lane_f32(t0c, k01, 0);
			const float32x4_t t1b = vld1q_f32(p + 5);
			sa = vmlaq_lane_f32(sa, t2a, k23, 0);
			const float32x4_t xa = vld1q_f32(x + 0);
			const float32x4_t t1d = vld1q_f32(p + 13);
			const float32x4_t t3a = vld1q_f32(p + 3);
			float32x4_t sd = vmulq_lane_f32(t0d, k01, 0);
			sd = vmlaq_lane_f32(sd, t1d, k01, 1);
			sa = vmlaq_lane_f32(sa, t3a, k23, 1);
			float32x4_t rc = vld1q_f32(s + 8);
			sc = vmlaq_lane_f32(sc, t1c, k01, 1);
			float32x4_t sb = vmulq_lane_f32(t0b, k01, 0);
			sd = vmlaq_lane_f32(sd, t2d, k23, 0);
			const float32x4_t t3c = vld1q_f32(p + 11);
			sc = vmlaq_lane_f32(sc, t2c, k23, 0);
			float32x4_t ra = vld1q_f32(s + 0);
			sb = vmlaq_lane_f32(sb, t1b, k01, 1);
			sc = vmlaq_lane_f32(sc, t3c, k23, 1);
			sd = vmlaq_lane_f32(sd, t3d, k23, 1);
			const float32x4_t t2b = vld1q_f32(p + 6);
			sa = vmlaq_lane_f32(sa, ra, more, 1);
			const float32x4_t t3b = vld1q_f32(p + 7);
			sb = vmlaq_lane_f32(sb, t2b, k23, 0);
			sc = vmlaq_lane_f32(sc, rc, more, 1);
			const float32x4_t xd = vld1q_f32(x + 12);
			vst1q_f32(sw + 0, sa);
			sb = vmlaq_lane_f32(sb, t3b, k23, 1);
			ra = vmlsq_lane_f32(ra, sa, more, 1);
			float32x4_t rd = vld1q_f32(s + 12);
			p += 16;
			sb = vmlaq_lane_f32(sb, rb, more, 1);
			rc = vmlsq_lane_f32(rc, sc, more, 1);
			sd = vmlaq_lane_f32(sd, rd, more, 1);
			vst1q_f32(sw + 8, sc);
			const float32x4_t xc = vld1q_f32(x + 8);
			rb = vmlsq_lane_f32(rb, sb, more, 1);
			const float32x4_t xb = vld1q_f32(x + 4);
			rd = vmlsq_lane_f32(rd, sd, more, 1);
			rc = vaddq_f32(rc, xc);
			x += 16;
			vst1q_f32(sw + 12, sd);
			vst1q_f32(u + 8, rc);
			ra = vaddq_f32(ra, xa);
			rd = vaddq_f32(rd, xd);
			s += 16;
			rb = vaddq_f32(rb, xb);
			vst1q_f32(u + 12, rd);
			vst1q_f32(u + 0, ra);
			vst1q_f32(sw + 4, sb);
			vst1q_f32(u + 4, rb);
			u += 16;
			sw += 16;
		}
		else if constexpr (kSamples == 8 && !kStretched && !kInput) {
			const float32x4_t t3a = vld1q_f32(p + 3);
			const float32x4_t t2b = vld1q_f32(p + 6);
			const float32x4_t t0b = vld1q_f32(p + 4);
			const float32x4_t t0a = vld1q_f32(p + 0);
			const float32x4_t t1b = vld1q_f32(p + 5);
			const float32x4_t t1a = vld1q_f32(p + 1);
			float32x4_t sb = vmulq_lane_f32(t0b, k01, 0);
			float32x4_t sa = vmulq_lane_f32(t0a, k01, 0);
			sa = vmlaq_lane_f32(sa, t1a, k01, 1);
			sb = vmlaq_lane_f32(sb, t1b, k01, 1);
			const float32x4_t t2a = vld1q_f32(p + 2);
			const float32x4_t t3b = vld1q_f32(p + 7);
			sb = vmlaq_lane_f32(sb, t2b, k23, 0);
			p += 8;
			sa = vmlaq_lane_f32(sa, t2a, k23, 0);
			sb = vmlaq_lane_f32(sb, t3b, k23, 1);
			sa = vmlaq_lane_f32(sa, t3a, k23, 1);
			vst1q_f32(u + 4, sb);
			vst1q_f32(u + 0, sa);
			u += 8;
		}
		else if constexpr (kSamples == 8 && !kStretched && kInput) {
			const float32x4_t xa = vld1q_f32(x + 0);
			const float32x4_t t1b = vld1q_f32(p + 5);
			const float32x4_t t0b = vld1q_f32(p + 4);
			const float32x4_t t2b = vld1q_f32(p + 6);
			const float32x4_t t0a = vld1q_f32(p + 0);
			const float32x4_t t3a = vld1q_f32(p + 3);
			const float32x4_t t1a = vld1q_f32(p + 1);
			const float32x4_t t2a = vld1q_f32(p + 2);
			float32x4_t sa = vmulq_lane_f32(t0a, k01, 0);
			float32x4_t sb = vmulq_lane_f32(t0b, k01, 0);
			sb = vmlaq_lane_f32(sb, t1b, k01, 1);
			sa = vmlaq_lane_f32(sa, t1a, k01, 1);
			const float32x4_t t3b = vld1q_f32(p + 7);
			sb = vmlaq_lane_f32(sb, t2b, k23, 0);
			sa = vmlaq_lane_f32(sa, t2a, k23, 0);
			const float32x4_t xb = vld1q_f32(x + 4);
			sb = vmlaq_lane_f32(sb, t3b, k23, 1);
			sa = vmlaq_lane_f32(sa, t3a, k23, 1);
			sb = vmlaq_lane_f32(sb, xb, more, 0);
			sa = vmlaq_lane_f32(sa, xa, more, 0);
			p += 8;
			vst1q_f32(u + 4, sb);
			vst1q_f32(u + 0, sa);
			x += 8;
			u += 8;
		}
		else if constexpr (kSamples == 8 && kStretched && !kInput) {
			const float32x4_t t1a = vld1q_f32(p + 1);
			const float32x4_t t0a = vld1q_f32(p + 0);
			const float32x4_t t3b = vld1q_f32(p + 7);
			const float32x4_t t1b = vld1q_f32(p + 5);
			const float32x4_t t0b = vld1q_f32(p + 4);
			float32x4_t sa = vmulq_lane_f32(t0a, k01, 0);
			const float32x4_t t3a = vld1q_f32(p + 3);
			const float32x4_t t2b = vld1q_f32(p + 6);
			float32x4_t sb = vmulq_lane_f32(t0b, k01, 0);
			sb = vmlaq_lane_f32(sb, t1b, k01, 1);
			const float32x4_t t2a = vld1q_f32(p + 2);
			sa = vmlaq_lane_f32(sa, t1a, k01, 1);
			float32x4_t ra = vld1q_f32(s + 0);
			sb = vmlaq_lane_f32(sb, t2b, k23, 0);
			sa = vmlaq_lane_f32(sa, t2a, k23, 0);
			float32x4_t rb = vld1q_f32(s + 4);
			sb = vmlaq_lane_f32(sb, t3b, k23, 1);
			s += 8;
			sa = vmlaq_lane_f32(sa, t3a, k23, 1);
			sb = vmlaq_lane_f32(sb, rb, more, 1);
			sa = vmlaq_lane_f32(sa, ra, more, 1);
			rb = vmlsq_lane_f32(rb, sb, more, 1);
			ra = vmlsq_lane_f32(ra, sa, more, 1);
			p += 8;
			vst1q_f32(sw + 0, sa);
			vst1q_f32(sw + 4, sb);
			vst1q_f32(u + 4, rb);
			vst1q_f32(u + 0, ra);
			sw += 8;
			u += 8;
		}
		else if constexpr (kSamples == 8 && kStretched && kInput) {
			const float32x4_t t3b = vld1q_f32(p + 7);
			const float32x4_t t2a = vld1q_f32(p + 2);
			const float32x4_t t1a = vld1q_f32(p + 1);
			const float32x4_t t1b = vld1q_f32(p + 5);
			const float32x4_t t3a = vld1q_f32(p + 3);
			const float32x4_t t0a = vld1q_f32(p + 0);
			const float32x4_t t0b = vld1q_f32(p + 4);
			const float32x4_t t2b = vld1q_f32(p + 6);
			float32x4_t sa = vmulq_lane_f32(t0a, k01, 0);
			sa = vmlaq_lane_f32(sa, t1a, k01, 1);
			float32x4_t sb = vmulq_lane_f32(t0b, k01, 0);
			sb = vmlaq_lane_f32(sb, t1b, k01, 1);
			float32x4_t ra = vld1q_f32(s + 0);
			sa = vmlaq_lane_f32(sa, t2a, k23, 0);
			sb = vmlaq_lane_f32(sb, t2b, k23, 0);
			float32x4_t rb = vld1q_f32(s + 4);
			sa = vmlaq_lane_f32(sa, t3a, k23, 1);
			p += 8;
			sb = vmlaq_lane_f32(sb, t3b, k23, 1);
			sa = vmlaq_lane_f32(sa, ra, more, 1);
			sb = vmlaq_lane_f32(sb, rb, more, 1);
			const float32x4_t xa = vld1q_f32(x + 0);
			const float32x4_t xb = vld1q_f32(x + 4);
			ra = vmlsq_lane_f32(ra, sa, more, 1);
			rb = vmlsq_lane_f32(rb, sb, more, 1);
			vst1q_f32(sw + 0, sa);
			vst1q_f32(sw + 4, sb);
			ra = vaddq_f32(ra, xa);
			sw += 8;
			rb = vaddq_f32(rb, xb);
			vst1q_f32(u + 0, ra);
			x += 8;
			vst1q_f32(u + 4, rb);
			u += 8;
			s += 8;
		}
		n -= kSamples;
	} while (n > 0);
}

/// The last four samples into the damping's FIR, which a string that holds still does without
[[gnu::noinline]] void catchUp(Voice& v, int32_t l) {
	v.heldLast[l] = false;
	const float* const p = v.line[l] + ((v.wp - v.heldDelay[l] - 6) & v.lineMask);
	const float32x4_t k = vld1q_f32(v.hermite[l]);
	float32x4_t s = vmulq_lane_f32(vld1q_f32(p), vget_low_f32(k), 0);
	s = vmlaq_lane_f32(s, vld1q_f32(p + 1), vget_low_f32(k), 1);
	s = vmlaq_lane_f32(s, vld1q_f32(p + 2), vget_high_f32(k), 0);
	s = vmlaq_lane_f32(s, vld1q_f32(p + 3), vget_high_f32(k), 1);
	vst1q_f32(v.firPrev[l], s);
}

/// The same while the string (or its all pass) hasn't sounded for as long as they reach back
RINGS_SELDOM void holdFresh(Voice& v, int32_t l, const Held& held, int32_t from, int32_t di, int32_t apDelay, float* u,
                            int32_t n) {
	if (v.heldLast[l]) {
		catchUp(v, l);
	}
	const float32x4_t k = vld1q_f32(v.hermite[l]);
	float32x4_t prev = vld1q_f32(v.firPrev[l]);
	for (int32_t i = 0; i < n; i += 4) {
		const float* const p = held.p + 1 + i;
		float32x4_t a = vmulq_lane_f32(vld1q_f32(p), vget_low_f32(k), 0);
		a = vmlaq_lane_f32(a, vld1q_f32(p + 1), vget_low_f32(k), 1);
		a = vmlaq_lane_f32(a, vld1q_f32(p + 2), vget_high_f32(k), 0);
		a = vmlaq_lane_f32(a, vld1q_f32(p + 3), vget_high_f32(k), 1);
		a = dampFir(masked(a, written(v.valid + from + i, di + 2)), prev, v.laneH[l][1], v.laneH[l][0]);
		if (apDelay != 0) {
			const float32x4_t r = masked(vld1q_f32(held.s + i), written(v.valid + from + i, apDelay));
			const float32x4_t w = vmlaq_lane_f32(a, r, held.more, 1);
			vst1q_f32(held.sw + i, w);
			a = vmlsq_lane_f32(r, w, held.more, 1);
		}
		if (held.x != nullptr) {
			a = vmlaq_lane_f32(a, vld1q_f32(held.x + i), held.more, 0);
		}
		vst1q_f32(u + i, a);
	}
	vst1q_f32(v.firPrev[l], prev);
}

/// A run in as many pieces as it takes: the string is short, or hasn't sounded for long, or its all pass comes round
RINGS_IN_ORDER void holdPieces(Voice& v, int32_t l, StringIn in, int32_t di, int32_t apDelay) {
	// As much at once as the string (and the all pass) wrote before
	const bool wraps = apDelay != 0 && (v.wp & kStretchMask) == 0;
	// A fresh one reads a sample nearer
	const bool fresh = v.valid < di + 4;
	const int32_t reach = wraps ? std::min(di - fresh, apDelay) : di - fresh;
	const int32_t segment = (reach >= kRun) ? kRun : (reach >= 32) ? 32 : (reach >= 16) ? 16 : 8;
	alignas(16) float u[kRun + 8];
	int32_t from = 0;
	float* const line = v.line[l];
	do {
		const uint32_t w = v.wp + from;
		const Held held{line + ((w - di - 3) & v.lineMask), v.stretch + ((w - apDelay) & kStretchMask),
		                v.stretch + (w & kStretchMask),     (in.x != nullptr) ? in.x + from : nullptr,
		                vld1q_f32(v.heldTaps[l]),           {in.gain, v.dispersion.apGain}};
		if (fresh) [[unlikely]] {
			holdFresh(v, l, held, from, di, apDelay, u, segment);
		}
		else if (apDelay == 0) {
			(in.x != nullptr) ? holdSamples<false, true, 8>(held, u, segment)
			                  : holdSamples<false, false, 8>(held, u, segment);
		}
		else {
			(in.x != nullptr) ? holdSamples<true, true, 8>(held, u, segment)
			                  : holdSamples<true, false, 8>(held, u, segment);
		}
		if (apDelay != 0 && (w & kStretchMask) < kLongRun) [[unlikely]] {
			std::memcpy(held.sw + kStretchSize, held.sw, segment * sizeof(float));
		}
		const uint32_t to = w & v.lineMask;
		v.damping[l].run<false>(v.lpState[l], u, v.damping[l].gain, line + to, segment);
		guardLine(line, v.lineMask, to, segment);
		from += segment;
	} while (from < v.run);
	v.heldLast[l] = !fresh;
}

/// A run that can be read from the line all at once
template <bool kStretched, bool kInput>
RINGS_IN_ORDER void holdRun(Voice& v, int32_t l, const float* x, float gain, int32_t di, int32_t apDelay, uint32_t w,
                            int32_t n) {
	alignas(16) float u[kLongRun + 8];
	float* const line = v.line[l];
	Held held;
	held.p = line + ((w - di - 3) & v.lineMask);
	held.taps = vld1q_f32(v.heldTaps[l]);
	const float lowPassGain = v.damping[l].gain;
	if constexpr (!kStretched) {
		held.taps = vmulq_n_f32(held.taps, lowPassGain); // Ready for the low pass
	}
	if constexpr (kInput) {
		held.x = x;
	}
	if constexpr (kStretched) {
		held.s = v.stretch + ((w - apDelay) & kStretchMask);
		held.sw = v.stretch + (w & kStretchMask);
		held.more = vdup_n_f32(v.dispersion.apGain);
	}
	else if constexpr (kInput) {
		held.more = vdup_n_f32(gain * lowPassGain);
	}
	v.heldLast[l] = true;
	holdSamples<kStretched, kInput, 16>(held, u, n);
	w &= v.lineMask;
	v.damping[l].run<!kStretched>(v.lpState[l], u, lowPassGain, line + w, n);
	guardLine(line, v.lineMask, w, n);
}

/// A run of a string whose delay holds still, its interpolation worked out: di whole samples, 8 or more. in.x is null
/// for no input, apDelay 0 (or 8 or more) for no all pass.
[[gnu::always_inline]] inline void holdWhole(Voice& v, int32_t l, StringIn in, int32_t di, int32_t apDelay) {
	// The long loops look sixteen samples ahead, all pass and all
	if (di < 16 || v.valid < di + 4 || (apDelay != 0 && apDelay < 16)) [[unlikely]] {
		holdPieces(v, l, in, di, apDelay);
	}
	else {
		// In as many as it takes not to read what it writes itself, which the all pass only minds in a long run or
		// where its line comes round
		const bool whole = di >= v.run && (apDelay == 0 || apDelay >= v.run);
		const int32_t reach = (apDelay != 0 && (v.wp & kStretchMask) == 0) ? std::min(di, apDelay) : di;
		const int32_t n = whole ? v.run : (reach >= kRun) ? kRun : (reach >= 32) ? 32 : 16;
		uint32_t w = v.wp;
		const uint32_t end = w + v.run;
		do {
			if (apDelay == 0) {
				(in.x != nullptr) ? holdRun<false, true>(v, l, in.x, in.gain, di, 0, w, n)
				                  : holdRun<false, false>(v, l, nullptr, 0.f, di, 0, w, n);
			}
			else {
				(in.x != nullptr) ? holdRun<true, true>(v, l, in.x, in.gain, di, apDelay, w, n)
				                  : holdRun<true, false>(v, l, nullptr, 0.f, di, apDelay, w, n);
				const uint32_t at = w & kStretchMask;
				if (at < kLongRun) [[unlikely]] {
					std::memcpy(v.stretch + at + kStretchSize, v.stretch + at, n * sizeof(float));
				}
			}
			w += n;
			in.x = (in.x != nullptr) ? in.x + n : nullptr;
		} while (w != end);
	}
}

/// The first run of one that has come to hold still
RINGS_SELDOM void holdString(Voice& v, int32_t l, StringIn in, float delay, int32_t apDelay) {
	const auto di = static_cast<int32_t>(delay);
	if (delay != v.hermiteAt[l]) {
		v.hermiteAt[l] = delay;
		// Hermite (stmlib DelayLine::ReadHermite) as four taps, oldest first
		const float f = delay - static_cast<float>(di);
		const float32x4_t a = {0.5f, -1.5f, 1.5f, -0.5f}, b = {0.5f, -2.f, 2.5f, -1.f}, c = {0.f, 0.5f, 0.f, -0.5f},
		                  d = {0.f, 0.f, 1.f, 0.f};
		float32x4_t k = vsubq_f32(vmulq_n_f32(a, f), b);
		k = vmlaq_n_f32(c, k, f);
		vst1q_f32(v.hermite[l], vmlaq_n_f32(d, k, f));
	}
	// The damping's FIR over them makes six. The outer two are next to nothing: as much on the four between as keeps
	// their sum's value and first three slopes at 0 Hz, which is within a thousandth up to 6 kHz.
	const float32x4_t zero = vdupq_n_f32(0.f), k = vld1q_f32(v.hermite[l]);
	const float outer = v.laneH[l][0], middle = v.laneH[l][1];
	float32x4_t taps = vmulq_n_f32(k, middle);
	taps = vmlaq_n_f32(taps, vaddq_f32(vextq_f32(k, zero, 1), vextq_f32(zero, k, 3)), outer);
	constexpr float32x4_t kOldest = {4.f, -6.f, 4.f, -1.f}, kNewest = {-1.f, 4.f, -6.f, 4.f};
	taps = vmlaq_n_f32(taps, kOldest, outer * vgetq_lane_f32(k, 0));
	taps = vmlaq_n_f32(taps, kNewest, outer * vgetq_lane_f32(k, 3));
	vst1q_f32(v.heldTaps[l], taps);
	v.heldDelay[l] = di;
	v.heldAllPass = apDelay;
	holdWhole(v, l, in, di, apDelay);
}

/// Hermite between four taps of four samples (newest tap first), at a fraction a lane
[[gnu::always_inline]] inline float32x4_t hermiteLanes(float32x4_t xm1, float32x4_t x0, float32x4_t x1, float32x4_t x2,
                                                       float32x4_t f) {
	const float32x4_t c = vmulq_n_f32(vsubq_f32(x1, xm1), 0.5f);
	const float32x4_t vv = vsubq_f32(x0, x1);
	const float32x4_t w = vaddq_f32(c, vv);
	const float32x4_t a = vmlaq_n_f32(vaddq_f32(w, vv), vsubq_f32(x2, x0), 0.5f);
	const float32x4_t bNeg = vaddq_f32(w, a);
	return vmlaq_f32(x0, vmlaq_f32(c, vsubq_f32(vmulq_f32(a, f), bNeg), f), f);
}

/// A run of a string whose delay moves evenly (a glide, vibrato), stretchPoint of it in the all pass
void slideString(Voice& v, int32_t l, StringIn in, float start, float end, float stretchPoint) {
	const float step = (end - start) * (1.f / kRun);
	const float mainStep = step * (1.f - stretchPoint);
	// Four samples share a place in the line, and their fractions run on past it. A jump holds for the four.
	const float laneStep = (std::fabs(mainStep) < 0.2f) ? mainStep : 0.f;
	const float32x4_t spread = {-1.5f * laneStep, -0.5f * laneStep, 0.5f * laneStep, 1.5f * laneStep};
	const float h0 = v.laneH[l][1], h1 = v.laneH[l][0];
	if (v.heldLast[l]) {
		catchUp(v, l);
	}
	float32x4_t prev = vld1q_f32(v.firPrev[l]);
	const uint32_t w = v.wp;
	alignas(16) float u[4];
	for (int32_t i = 0; i < kRun; i += 4) {
		const float whole = start + step * (static_cast<float>(i) + 2.5f);
		const auto apDelay = static_cast<int32_t>(whole * stretchPoint);
		const float delay = std::max(whole - whole * stretchPoint, 5.f);
		const auto di = static_cast<int32_t>(delay);
		const float32x4_t f = vaddq_f32(vdupq_n_f32(delay - static_cast<float>(di)), spread);
		const float* const p = v.line[l] + ((w + i - di - 2) & v.lineMask);
		float32x4_t sv = hermiteLanes(vld1q_f32(p + 3), vld1q_f32(p + 2), vld1q_f32(p + 1), vld1q_f32(p), f);
		if (v.valid + i < di + 2) [[unlikely]] {
			sv = masked(sv, written(v.valid + i, di + 2));
		}
		sv = dampFir(sv, prev, h0, h1);
		if (stretchPoint != 0.f) {
			sv = allPass(v, sv, w + i, apDelay, v.dispersion.apGain);
		}
		if (in.x != nullptr) {
			sv = vmlaq_n_f32(sv, vld1q_f32(in.x + i), in.gain);
		}
		vst1q_f32(u, sv);
		writeString(v, l, u, w + i);
	}
	vst1q_f32(v.firPrev[l], prev);
}

/// How far the curved bridge bends a string (Rings: value = |s| - 0.025, (|value| + value) * (s > 0 ? 1 : -1.5))
[[gnu::always_inline]] inline float32x4_t bridge(float32x4_t s) {
	const float32x4_t rest = vdupq_n_f32(0.025f), zero = vdupq_n_f32(0.f);
	return vmlaq_n_f32(vmulq_n_f32(vmaxq_f32(vsubq_f32(s, rest), zero), 2.f), vminq_f32(vaddq_f32(s, rest), zero), 3.f);
}

/// A run of the inharmonic string while noise (structure over about 0.81) or the curved bridge (under 0.24) move its
/// delay every sample
template <bool kNoise>
void bendString(Voice& v, StringIn in, float start, float end, float stretchPoint) {
	const float step = (end - start) * (1.f / kRun);
	const float32x4_t steps = {step, 2.f * step, 3.f * step, 4.f * step};
	const float h0 = v.laneH[0][1], h1 = v.laneH[0][0];
	const Dispersion& d = v.dispersion;
	if (v.heldLast[0]) {
		catchUp(v, 0);
	}
	float32x4_t prev = vld1q_f32(v.firPrev[0]);
	float32x4_t curved = vld1q_f32(v.curvedLast);
	const uint32_t w = v.wp;
	float* const line = v.line[0];
	alignas(16) float u[4];
	for (int32_t i = 0; i < kRun; i += 4) {
		float32x4_t delay = vaddq_f32(vdupq_n_f32(start + step * static_cast<float>(i)), steps);
		if constexpr (kNoise) {
			alignas(16) float fm[4];
			for (float& x : fm) {
				v.rng = v.rng * 1664525u + 1013904223u;
				const float noise = static_cast<float>(static_cast<int32_t>(v.rng)) * v.noiseScale;
				v.dispNoise += v.noiseFilter * (noise - v.dispNoise);
				x = v.dispNoise * d.noiseAmount;
			}
			delay = vmlaq_f32(delay, delay, vld1q_f32(fm));
		}
		else {
			// Each sample bends the next one's delay. What the string is about to do is read where the last one bent it
			// to, which tells how these four bend theirs, and that where each reads.
			const float bent = std::clamp(
			    vgetq_lane_f32(delay, 1) * (1.f - vgetq_lane_f32(curved, 3) * d.bridgeCurving), 5.f, kLineSize - 4.f);
			const auto bi = static_cast<int32_t>(bent);
			const float32x4_t bf = vdupq_n_f32(bent - static_cast<float>(bi));
			const float* const b = line + ((w + i - bi - 2) & v.lineMask);
			float32x4_t guess = hermiteLanes(vld1q_f32(b + 3), vld1q_f32(b + 2), vld1q_f32(b + 1), vld1q_f32(b), bf);
			float32x4_t slope = vsubq_f32(vld1q_f32(b + 1), vld1q_f32(b + 2));
			if (v.valid + i < bi + 2) [[unlikely]] {
				const uint32x4_t known = written(v.valid + i, bi + 2);
				guess = masked(guess, known);
				slope = masked(slope, known);
			}
			guess = vmlsq_n_f32(guess, vdupq_n_f32(v.sdc), d.acBlocking);
			auto bend = [&](float32x4_t s) __attribute__((always_inline)) {
				return vmlsq_f32(delay, delay, vmulq_n_f32(vextq_f32(curved, bridge(s), 3), d.bridgeCurving));
			};
			delay = bend(vmlaq_f32(guess, slope, vsubq_f32(bend(guess), vdupq_n_f32(bent))));
		}
		delay = vminq_f32(vmaxq_f32(delay, vdupq_n_f32(5.f)), vdupq_n_f32(kLineSize - 4.f));
		int32x4_t apDelay = vdupq_n_s32(0);
		if (kNoise && stretchPoint != 0.f) {
			const float32x4_t ap = vmulq_n_f32(delay, stretchPoint);
			apDelay = vcvtq_s32_f32(ap);
			delay = vmaxq_f32(vsubq_f32(delay, ap), vdupq_n_f32(5.f));
		}
		const int32x4_t di = vcvtq_s32_f32(delay);
		const float32x4_t f = vsubq_f32(delay, vcvtq_f32_s32(di));
		const uint64x2_t di64 = vreinterpretq_u64_s32(di);
		const uint64_t lo = vgetq_lane_u64(di64, 0), hi = vgetq_lane_u64(di64, 1);
		// Four taps around each sample's delay, a vector per tap
		float32x4x4_t taps;
		const uint32_t p = w + i - 2;
		taps = vld4q_lane_f32(line + ((p - static_cast<uint32_t>(lo)) & v.lineMask), taps, 0);
		taps = vld4q_lane_f32(line + ((p + 1 - static_cast<uint32_t>(lo >> 32)) & v.lineMask), taps, 1);
		taps = vld4q_lane_f32(line + ((p + 2 - static_cast<uint32_t>(hi)) & v.lineMask), taps, 2);
		taps = vld4q_lane_f32(line + ((p + 3 - static_cast<uint32_t>(hi >> 32)) & v.lineMask), taps, 3);
		float32x4_t sv = hermiteLanes(taps.val[3], taps.val[2], taps.val[1], taps.val[0], f);
		const int32x4_t lanes = {0, 1, 2, 3};
		const int32x4_t behind = vaddq_s32(vdupq_n_s32(v.valid + i), lanes);
		if (v.valid < kLineSize - 1) {
			sv = masked(sv, vcgeq_s32(behind, vaddq_s32(di, vdupq_n_s32(2))));
		}
		if constexpr (kNoise) {
			sv = dampFir(sv, prev, h0, h1);
		}
		if (kNoise && stretchPoint != 0.f) {
			// The all pass, its length a sample's own
			alignas(16) int32_t a[4];
			vst1q_s32(a, apDelay);
			float32x4_t read = vdupq_n_f32(0.f);
			read = vld1q_lane_f32(v.stretch + ((w + i - a[0]) & kStretchMask), read, 0);
			read = vld1q_lane_f32(v.stretch + ((w + i + 1 - a[1]) & kStretchMask), read, 1);
			read = vld1q_lane_f32(v.stretch + ((w + i + 2 - a[2]) & kStretchMask), read, 2);
			read = vld1q_lane_f32(v.stretch + ((w + i + 3 - a[3]) & kStretchMask), read, 3);
			read = masked(read, vcgeq_s32(behind, apDelay));
			const float32x4_t write = vmlaq_n_f32(sv, read, d.apGain);
			const uint32_t sw = (w + i) & kStretchMask;
			vst1q_f32(v.stretch + sw, write);
			if (sw < kLongRun) {
				vst1q_f32(v.stretch + sw + kStretchSize, write);
			}
			sv = vmlsq_n_f32(read, write, d.apGain);
		}
		if constexpr (!kNoise) {
			// AC blocking of the curved bridge: a share of what's under 20 Hz comes out
			constexpr float kRate = 20.f / kSampleRate;
			const float32x2_t half = vadd_f32(vget_low_f32(sv), vget_high_f32(sv));
			const float move = kRate * (vget_lane_f32(vpadd_f32(half, half), 0) - 4.f * v.sdc);
			const float32x4_t quarters = {0.f, 0.25f, 0.5f, 0.75f};
			const float32x4_t low = vmlaq_n_f32(vdupq_n_f32(v.sdc), quarters, move);
			v.sdc += move;
			sv = vmlsq_n_f32(sv, low, d.acBlocking);
			curved = bridge(sv);
			sv = dampFir(sv, prev, h0, h1);
		}
		if (in.x != nullptr) {
			sv = vmlaq_n_f32(sv, vld1q_f32(in.x + i), in.gain);
		}
		vst1q_f32(u, sv);
		writeString(v, 0, u, w + i);
	}
	vst1q_f32(v.curvedLast, curved);
	vst1q_f32(v.firPrev[0], prev);
}

/// A run of a string shorter than the vectors can follow (over about 7 kHz), a sample at a time
RINGS_SELDOM void shortString(Voice& v, int32_t l, StringIn in, float delay) {
	const LowPass& c = v.damping[l];
	if (v.heldLast[l]) {
		catchUp(v, l);
	}
	float x1 = v.firPrev[l][3], x2 = v.firPrev[l][2];
	float in2 = v.lpState[l][0], in1 = v.lpState[l][1], out2 = v.lpState[l][2], out1 = v.lpState[l][3];
	float* const line = v.line[l];
	delay = std::max(delay, 2.f);
	const auto di = static_cast<int32_t>(delay);
	const float f = delay - static_cast<float>(di);
	for (int32_t i = 0; i < kRun; i++) {
		const float* const p = line + ((v.wp + i - di - 2) & v.lineMask);
		const float c0 = (p[1] - p[3]) * 0.5f, vv = p[2] - p[1], w = c0 + vv;
		const float a = w + vv + (p[0] - p[2]) * 0.5f;
		float sv = (((a * f) - (w + a)) * f + c0) * f + p[2];
		if (v.valid + i < di + 2) {
			sv = 0.f;
		}
		float fir = v.laneH[l][1] * x1 + v.laneH[l][0] * (sv + x2);
		x2 = x1;
		x1 = sv;
		if (in.x != nullptr) {
			fir += in.x[i] * in.gain;
		}
		fir *= c.gain;
		const float lp = fir + c.middle * in1 + in2 + c.one * out1 + c.two * out2;
		in2 = in1;
		in1 = fir;
		out2 = out1;
		out1 = lp;
		const uint32_t to = (v.wp & v.lineMask) + i;
		line[to] = lp;
		if (to < kLineGuard) {
			line[to + v.lineMask + 1] = lp;
		}
	}
	v.firPrev[l][3] = x1;
	v.firPrev[l][2] = x2;
	v.lpState[l][0] = in2;
	v.lpState[l][1] = in1;
	v.lpState[l][2] = out2;
	v.lpState[l][3] = out1;
}

/// What a string sends out this run: itself less its pickup, a second, linear read of its line. The pickup's place
/// moves from start by step a sample, in eights: all of them share a place in the line, and the fractions run on past
/// it. Added to from, where that's given; the highest of each eight samples in peaks, where that is.
template <bool kAdd, bool kPeaks>
RINGS_IN_ORDER void pickUpRun(Voice& v, int32_t l, int32_t start, int32_t step, const float* from, float* out,
                              float* peaks) {
	const int32_t n = v.run;
	const int32_t ci = (start + step * (n / 2)) >> kPlaceBits;
	const float* p = v.line[l] + ((v.wp - ci) & v.lineMask);
	const float* now = v.line[l] + (v.wp & v.lineMask);
	// Each eight samples' shares of the one place and the other
	alignas(16) float shares[2 * kLongRun / 8];
	const int32_t first = start - ci * kPlace + 4 * step + (step >> 1);
	int32x4_t places = vmlaq_n_s32(vdupq_n_s32(first), int32x4_t{0, 8, 16, 24}, step);
	const int32x4_t further = vdupq_n_s32(32 * step);
	const float32x4_t one = vdupq_n_f32(1.f);
	float* const sharesEnd = shares + n / 4;
	for (float* to = shares; to != sharesEnd; to += 8) {
		float32x4x2_t f;
		f.val[1] = vcvtq_n_f32_s32(places, kPlaceBits);
		places = vaddq_s32(places, further);
		f.val[0] = vsubq_f32(one, f.val[1]);
		vst2q_f32(to, f);
	}
	const float* c = shares;
	const float* const end = now + n;
	do {
		if constexpr (!kAdd && !kPeaks) {
			const float32x2_t cb = vld1_f32(c + 2);
			const float32x4_t ta = vld1q_f32(p + 0);
			const float32x4_t tb = vld1q_f32(p + 4);
			float32x4_t lb = vld1q_f32(now + 4);
			float32x4_t la = vld1q_f32(now + 0);
			const float32x4_t na = vld1q_f32(p + 1);
			const float32x4_t td = vld1q_f32(p + 12);
			const float32x4_t nb = vld1q_f32(p + 5);
			const float32x2_t ca = vld1_f32(c);
			const float32x4_t nc = vld1q_f32(p + 9);
			const float32x4_t tc = vld1q_f32(p + 8);
			float32x4_t ld = vld1q_f32(now + 12);
			const float32x4_t nd = vld1q_f32(p + 13);
			la = vmlsq_lane_f32(la, na, ca, 0);
			float32x4_t lc = vld1q_f32(now + 8);
			lb = vmlsq_lane_f32(lb, nb, ca, 0);
			lc = vmlsq_lane_f32(lc, nc, cb, 0);
			ld = vmlsq_lane_f32(ld, nd, cb, 0);
			la = vmlsq_lane_f32(la, ta, ca, 1);
			lc = vmlsq_lane_f32(lc, tc, cb, 1);
			ld = vmlsq_lane_f32(ld, td, cb, 1);
			lb = vmlsq_lane_f32(lb, tb, ca, 1);
			vst1q_f32(out + 0, la);
			vst1q_f32(out + 8, lc);
			vst1q_f32(out + 12, ld);
			vst1q_f32(out + 4, lb);
			p += 16;
			out += 16;
			c += 4;
			now += 16;
		}
		else if constexpr (!kAdd && kPeaks) {
			const float32x4_t na = vld1q_f32(p + 1);
			const float32x4_t tc = vld1q_f32(p + 8);
			float32x4_t ld = vld1q_f32(now + 12);
			const float32x2_t ca = vld1_f32(c);
			const float32x4_t nc = vld1q_f32(p + 9);
			float32x4_t la = vld1q_f32(now + 0);
			const float32x4_t ta = vld1q_f32(p + 0);
			const float32x4_t nd = vld1q_f32(p + 13);
			la = vmlsq_lane_f32(la, na, ca, 0);
			const float32x4_t nb = vld1q_f32(p + 5);
			const float32x2_t cb = vld1_f32(c + 2);
			const float32x4_t tb = vld1q_f32(p + 4);
			la = vmlsq_lane_f32(la, ta, ca, 1);
			float32x4_t lc = vld1q_f32(now + 8);
			ld = vmlsq_lane_f32(ld, nd, cb, 0);
			float32x4_t lb = vld1q_f32(now + 4);
			lb = vmlsq_lane_f32(lb, nb, ca, 0);
			lc = vmlsq_lane_f32(lc, nc, cb, 0);
			const float32x4_t td = vld1q_f32(p + 12);
			now += 16;
			lb = vmlsq_lane_f32(lb, tb, ca, 1);
			lc = vmlsq_lane_f32(lc, tc, cb, 1);
			ld = vmlsq_lane_f32(ld, td, cb, 1);
			p += 16;
			float32x4_t ma = vabsq_f32(la);
			vst1q_f32(out + 0, la);
			vst1q_f32(out + 4, lb);
			float32x4_t mb = vabsq_f32(lb);
			float32x4_t mc = vabsq_f32(lc);
			float32x4_t md = vabsq_f32(ld);
			ma = vmaxq_f32(ma, mb);
			mc = vmaxq_f32(mc, md);
			const float32x2_t ga = vpmax_f32(vget_low_f32(ma), vget_high_f32(ma));
			c += 4;
			const float32x2_t gc = vpmax_f32(vget_low_f32(mc), vget_high_f32(mc));
			vst1q_f32(out + 8, lc);
			const float32x2_t most = vpmax_f32(ga, gc);
			vst1q_f32(out + 12, ld);
			vst1_f32(peaks, most);
			out += 16;
			peaks += 2;
		}
		else if constexpr (kAdd && !kPeaks) {
			const float32x4_t nb = vld1q_f32(p + 5);
			const float32x4_t oc = vld1q_f32(from + 8);
			float32x4_t lb = vld1q_f32(now + 4);
			const float32x4_t na = vld1q_f32(p + 1);
			const float32x4_t nc = vld1q_f32(p + 9);
			float32x4_t la = vld1q_f32(now + 0);
			const float32x4_t nd = vld1q_f32(p + 13);
			const float32x4_t ta = vld1q_f32(p + 0);
			const float32x2_t cb = vld1_f32(c + 2);
			const float32x2_t ca = vld1_f32(c);
			const float32x4_t td = vld1q_f32(p + 12);
			const float32x4_t tc = vld1q_f32(p + 8);
			const float32x4_t tb = vld1q_f32(p + 4);
			const float32x4_t ob = vld1q_f32(from + 4);
			la = vmlsq_lane_f32(la, na, ca, 0);
			float32x4_t ld = vld1q_f32(now + 12);
			float32x4_t lc = vld1q_f32(now + 8);
			ld = vmlsq_lane_f32(ld, nd, cb, 0);
			p += 16;
			lc = vmlsq_lane_f32(lc, nc, cb, 0);
			la = vmlsq_lane_f32(la, ta, ca, 1);
			lb = vmlsq_lane_f32(lb, nb, ca, 0);
			const float32x4_t oa = vld1q_f32(from + 0);
			lc = vmlsq_lane_f32(lc, tc, cb, 1);
			lb = vmlsq_lane_f32(lb, tb, ca, 1);
			ld = vmlsq_lane_f32(ld, td, cb, 1);
			la = vaddq_f32(la, oa);
			const float32x4_t od = vld1q_f32(from + 12);
			vst1q_f32(out + 0, la);
			lb = vaddq_f32(lb, ob);
			lc = vaddq_f32(lc, oc);
			from += 16;
			ld = vaddq_f32(ld, od);
			vst1q_f32(out + 4, lb);
			c += 4;
			vst1q_f32(out + 12, ld);
			vst1q_f32(out + 8, lc);
			out += 16;
			now += 16;
		}
		else if constexpr (kAdd && kPeaks) {
			float32x4_t ld = vld1q_f32(now + 12);
			float32x4_t lb = vld1q_f32(now + 4);
			const float32x2_t cb = vld1_f32(c + 2);
			const float32x4_t nd = vld1q_f32(p + 13);
			const float32x4_t ob = vld1q_f32(from + 4);
			const float32x4_t nc = vld1q_f32(p + 9);
			const float32x2_t ca = vld1_f32(c);
			const float32x4_t td = vld1q_f32(p + 12);
			const float32x4_t oa = vld1q_f32(from + 0);
			float32x4_t la = vld1q_f32(now + 0);
			const float32x4_t tc = vld1q_f32(p + 8);
			ld = vmlsq_lane_f32(ld, nd, cb, 0);
			const float32x4_t nb = vld1q_f32(p + 5);
			float32x4_t lc = vld1q_f32(now + 8);
			const float32x4_t na = vld1q_f32(p + 1);
			lb = vmlsq_lane_f32(lb, nb, ca, 0);
			const float32x4_t ta = vld1q_f32(p + 0);
			lc = vmlsq_lane_f32(lc, nc, cb, 0);
			const float32x4_t tb = vld1q_f32(p + 4);
			la = vmlsq_lane_f32(la, na, ca, 0);
			lc = vmlsq_lane_f32(lc, tc, cb, 1);
			lb = vmlsq_lane_f32(lb, tb, ca, 1);
			const float32x4_t oc = vld1q_f32(from + 8);
			ld = vmlsq_lane_f32(ld, td, cb, 1);
			la = vmlsq_lane_f32(la, ta, ca, 1);
			const float32x4_t od = vld1q_f32(from + 12);
			lb = vaddq_f32(lb, ob);
			lc = vaddq_f32(lc, oc);
			ld = vaddq_f32(ld, od);
			float32x4_t mb = vabsq_f32(lb);
			float32x4_t mc = vabsq_f32(lc);
			float32x4_t md = vabsq_f32(ld);
			la = vaddq_f32(la, oa);
			mc = vmaxq_f32(mc, md);
			float32x4_t ma = vabsq_f32(la);
			vst1q_f32(out + 0, la);
			ma = vmaxq_f32(ma, mb);
			p += 16;
			vst1q_f32(out + 12, ld);
			const float32x2_t gc = vpmax_f32(vget_low_f32(mc), vget_high_f32(mc));
			from += 16;
			const float32x2_t ga = vpmax_f32(vget_low_f32(ma), vget_high_f32(ma));
			vst1q_f32(out + 4, lb);
			now += 16;
			const float32x2_t most = vpmax_f32(ga, gc);
			vst1q_f32(out + 8, lc);
			vst1_f32(peaks, most);
			peaks += 2;
			out += 16;
			c += 4;
		}
	} while (now != end);
}

/// Each eight samples' highest
void findPeaks(const float* x, float* peaks, int32_t n) {
	for (int32_t k = 0; k < n / 8; k += 2, x += 16) {
		const float32x4_t a = vmaxq_f32(vabsq_f32(vld1q_f32(x)), vabsq_f32(vld1q_f32(x + 4)));
		const float32x4_t c = vmaxq_f32(vabsq_f32(vld1q_f32(x + 8)), vabsq_f32(vld1q_f32(x + 12)));
		vst1_f32(peaks + k,
		         vpmax_f32(vmax_f32(vget_low_f32(a), vget_high_f32(a)), vmax_f32(vget_low_f32(c), vget_high_f32(c))));
	}
}

/// The same where the string hasn't sounded for that long, or the pickup moves fast
RINGS_SELDOM void pickUpPieces(Voice& v, int32_t l, int32_t start, int32_t step, const float* from, float* out,
                               float* peaks) {
	const float* const line = v.line[l];
	for (int32_t i = 0; i < v.run; i += 4) {
		const int32_t delay = start + step * (i + 2) + (step >> 1);
		const int32_t ci = delay >> kPlaceBits;
		const auto f = static_cast<float>(delay & (kPlace - 1)) * (1.f / kPlace);
		const float* const p = line + ((v.wp + i - ci) & v.lineMask);
		const float32x4_t near = vld1q_f32(p + 1);
		const float32x4_t past = vmlaq_n_f32(near, vsubq_f32(vld1q_f32(p), near), f);
		float32x4_t y = vsubq_f32(vld1q_f32(line + (v.wp & v.lineMask) + i), masked(past, written(v.valid + i, ci)));
		if (from != nullptr) {
			y = vaddq_f32(y, vld1q_f32(from + i));
		}
		vst1q_f32(out + i, y);
	}
	if (peaks != nullptr) {
		findPeaks(out, peaks, v.run);
	}
}

template <bool kAdd, bool kPeaks>
[[gnu::always_inline]] inline void pickUp(Voice& v, int32_t l, int32_t end, const float* from, float* out,
                                          float* peaks) {
	const int32_t start = v.stringsFresh ? end : v.sComb[l];
	v.sComb[l] = end;
	const int32_t step = (end - start) >> ((v.run == kRun) ? kRunBits : kRunBits + 1);
	if (std::abs(step) < (kPlace / 2) / kLongRun && v.valid > (std::max(start, end) >> kPlaceBits)) [[likely]] {
		pickUpRun<kAdd, kPeaks>(v, l, start, step, from, out, peaks);
	}
	else {
		pickUpPieces(v, l, start, step, kAdd ? from : nullptr, out, kPeaks ? peaks : nullptr);
	}
}

/// The run is in the lines
void advanceStrings(Voice& v) {
	v.wp = (v.wp + v.run) & kLineMask;
	v.valid = std::min<int32_t>(v.valid + v.run, v.lineMask);
	v.stringsFresh = false;
}

/// A string's delay at the start of the run, and where the run takes it
[[gnu::always_inline]] inline float startDelay(Voice& v, int32_t l) {
	const float start = v.stringsFresh ? v.laneEff[l] : v.sEff[l];
	v.sEff[l] = v.laneEff[l];
	return start;
}

/// Sympathetic strings and chords: four strings a voice (Rings at 2-voice polyphony) or two (at 4-voice)
[[gnu::noinline]] void renderSympathetic(Voice& v, const Settings& s, float f0, bool strike, float* out, float* peaks) {
	const int32_t numStrings = (s.strings >= 4) ? 4 : 2;
	alignas(16) float x[kLongRun + 8];
	const bool hasInput = stringInput(v, s, f0, strike, numStrings, x);
	alignas(16) int32_t pickup[4];
	movePickups(v, s, numStrings, v.run, pickup);
	if (numStrings != v.strung) [[unlikely]] {
		// Strings that join in while the others sound start from silence
		for (int32_t l = v.strung; l < numStrings && !v.stringsFresh; l++) {
			std::memset(v.line[l], 0, kLineStride * sizeof(float));
			std::memset(v.firPrev[l], 0, sizeof(v.firPrev[l]));
			std::memset(v.lpState[l], 0, sizeof(v.lpState[l]));
			v.sEff[l] = v.laneEff[l];
			v.sComb[l] = pickup[l];
		}
		v.strung = numStrings;
	}
	// The struck string hears the input, the others it, a sample late, and another for their damping's FIR, which is
	// over 20 dB down and goes without the top's share
	alignas(16) float struck[4 + kLongRun];
	struck[2] = v.sympPrev[0];
	struck[3] = v.sympPrev[1];
	StringIn in{hasInput ? x : nullptr, 1.f};
	const bool steady = v.steady && !v.moved;
	bool holds = true;
	const float share = (numStrings == 4) ? 0.2f / 4.f : 0.2f / 2.f;
	for (int32_t l = 0; l < numStrings; l++) {
		if (steady) [[likely]] {
			holdWhole(v, l, in, v.heldDelay[l], 0);
		}
		else {
			const float start = startDelay(v, l);
			const float end = v.laneEff[l];
			holds = holds && start == end && end >= 9.f;
			if (std::min(start, end) < 9.f) {
				shortString(v, l, in, end);
			}
			else if (start != end) {
				slideString(v, l, in, start, end, 0.f);
			}
			else {
				holdString(v, l, in, end, 0);
			}
		}
		if (l == 0) {
			pickUp<false, false>(v, 0, pickup[0], nullptr, struck + 4, nullptr);
		}
		else {
			const float* const from = (l == 1) ? struck + 4 : out;
			(l == numStrings - 1) ? pickUp<true, true>(v, l, pickup[l], from, out, peaks)
			                      : pickUp<true, false>(v, l, pickup[l], from, out, nullptr);
		}
		const int32_t next = (l + 1) & 3;
		in = {struck + 2, share * (v.laneH[next][1] + 2.f * v.laneH[next][0])};
	}
	v.steady = holds && v.settled;
	v.sympPrev[0] = struck[2 + v.run];
	v.sympPrev[1] = struck[3 + v.run];
	advanceStrings(v);
}

/// A run of the inharmonic string while something about it moves, or won't hold still
[[gnu::noinline]] void moveString(Voice& v, const Settings& s, StringIn in) {
	const float structure = s.structure;
	const float dispersion = (structure < 0.24f)   ? (structure - 0.24f) * 4.166f
	                         : (structure > 0.26f) ? (structure - 0.26f) * 1.35135f
	                                               : 0.f;
	if (dispersion != v.dispersion.value) {
		v.dispersion = Dispersion(dispersion);
	}
	const Dispersion& d = v.dispersion;
	const float start = startDelay(v, 0);
	const float end = v.laneEff[0];
	const float shortest = std::min(start, end);
	// Rings only splits the delay through the all pass while both parts are 4 samples or more
	const float ap = shortest * d.stretchPoint;
	const float stretchPoint = (ap >= 4.f && shortest - ap >= 5.f) ? d.stretchPoint : 0.f;
	if (stretchPoint == 0.f) {
		v.stretchRests = true;
	}
	else if (v.stretchRests) {
		v.stretchRests = false;
		std::memset(v.stretch, 0, sizeof(v.stretch)); // It starts again from silence
	}
	v.steady = false;
	if (shortest < 9.f) {
		shortString(v, 0, in, end);
	}
	else if (d.noisy) {
		if (s.brightness != v.noiseKey) {
			v.noiseKey = s.brightness;
			v.noiseFilter = semitonesToRatio((s.brightness - 1.f) * 48.f);
			v.noiseScale = (1.f / 2147483648.f) / (0.2f + v.noiseFilter);
		}
		bendString<true>(v, in, start, end, stretchPoint);
	}
	else if (d.curved) {
		bendString<false>(v, in, start, end, 0.f);
	}
	else if (start != end) {
		slideString(v, 0, in, start, end, stretchPoint);
	}
	else {
		const float apDelay = end * stretchPoint;
		if (stretchPoint != 0.f && (apDelay < 8.f || end - apDelay < 9.f)) {
			slideString(v, 0, in, end, end, stretchPoint); // Too short for eight samples at once
		}
		else {
			holdString(v, 0, in, end - apDelay, static_cast<int32_t>(apDelay));
			v.steady = v.settled;
		}
	}
	if (!d.curved) {
		std::memset(v.curvedLast, 0, sizeof(v.curvedLast)); // The bridge rests
	}
}

/// The inharmonic string: one string with dispersion, as Rings' String::ProcessInternal<true>, on line 0
[[gnu::noinline]] void renderString(Voice& v, const Settings& s, float f0, bool strike, float* out, float* peaks) {
	alignas(16) float x[kLongRun + 8];
	alignas(16) int32_t pickup[4];
	const bool hasInput = stringInput(v, s, f0, strike, 1, x);
	const bool steady = v.steady && !v.moved;
	if (bitsOf(s.position) != bitsOf(v.pickedAt) || !steady) {
		v.pickedAt = s.position;
		movePickups(v, s, 1, v.run, pickup);
	}
	else {
		pickup[0] = v.sComb[0];
	}
	const StringIn in{hasInput ? x : nullptr, 1.f};
	if (steady) [[likely]] {
		holdWhole(v, 0, in, v.heldDelay[0], v.heldAllPass);
	}
	else {
		moveString(v, s, in);
	}
	pickUp<false, true>(v, 0, pickup[0], nullptr, out, peaks);
	advanceStrings(v);
}

#include "dsp/drum_synth/rings_halves.h"

// FM -----------------------------------------------------------------------------------------------------------------

/// How far something that moves this share of the way in 16 samples gets in a run
constexpr float inRun(float in16) {
	float left = 1.f;
	for (int32_t i = 0; i < kRun; i += 16) {
		left *= 1.f - in16;
	}
	return 1.f - left;
}

/// One cycle of sine in 512 steps, each with how far the next is: -94 dB off, read with one load
struct SineStep {
	int32_t value, rise;
};
constexpr int32_t kSineBits = 9;
alignas(8) constexpr std::array<SineStep, 1 << kSineBits> kSineSteps = [] {
	std::array<SineStep, 1 << kSineBits> table{};
	constexpr double kFull = 2147480000.; // Full scale, clear of rounding over it
	for (int32_t i = 0; i < (1 << kSineBits); i++) {
		constexpr int32_t kHalf = 1 << (kSineBits - 1);
		constexpr double kStep = 3.14159265358979323846 / kHalf;
		const int32_t next = i + 1;
		const double here = sine_q31::taylorSine(kStep * ((i <= kHalf) ? i : i - 2 * kHalf)) * kFull;
		const double there = sine_q31::taylorSine(kStep * ((next <= kHalf) ? next : next - 2 * kHalf)) * kFull;
		// smmla works out rise * way / 2 for a way in q31, so twice the rise
		table[i] = {static_cast<int32_t>(here), static_cast<int32_t>((there - here) * 2.)};
	}
	return table;
}();

/// sin for a phase with a cycle 2^32, q31
[[gnu::always_inline]] inline int32_t sine(uint32_t phase) {
	const uint32_t at = (phase >> (32 - kSineBits - 3)) & ~7u;
	const auto way = static_cast<int32_t>((phase << kSineBits) >> 1);
#if defined(__arm__)
	uint64_t step; // Both words in one go: the compiler won't, at this address
	asm("ldrd %0, %H0, [%1, %2]" : "=r"(step) : "r"(kSineSteps.data()), "r"(at), "m"(kSineSteps));
	return multiply_accumulate_32x32_rshift32_rounded(static_cast<int32_t>(step), static_cast<int32_t>(step >> 32),
	                                                  way);
#else
	const SineStep& step = kSineSteps[at >> 3];
	return multiply_accumulate_32x32_rshift32_rounded(step.value, step.rise, way);
#endif
}

constexpr float kFmGuess = 0.0008f; ///< Past this its octave bands would be over half a dB off
constexpr auto kBitsFmGuess = std::bit_cast<int32_t>(kFmGuess);

/// A tenth of the way from prev to a carrier, given at half its level
[[gnu::always_inline]] inline int32_t follow(int32_t prev, int32_t halfCarrier) {
	return multiply_accumulate_32x32_rshift32_rounded(prev, halfCarrier - (prev >> 1), 858993459);
}

/// A run of the FM voice's oscillators. kToPitch: the feedback is on the modulator's pitch, not its phase. kPairs: two
/// samples at a time so neither waits for the other; the second hears the feedback as if the first was the one before
/// it again.
template <bool kToPitch, bool kPairs, int32_t kSamples>
[[gnu::noinline]] void fmRun(Voice& v, const FmRun& r, int32_t* out) {
	auto fed = [&r](int32_t followed) __attribute__((always_inline)) {
		return static_cast<uint32_t>(multiply_32x32_rshift32(followed, r.feedback)) << 1;
	};
	auto bent = [](int32_t modulator, int32_t amount) __attribute__((always_inline)) {
		return static_cast<uint32_t>(multiply_32x32_rshift32(modulator, amount)) << 5;
	};
	uint32_t carrier = v.fmCarrier, modulator = v.fmModulator;
	int32_t prev = v.fmPrev, last = v.fmLast, amount = r.amount;
	const int32_t* const end = out + kSamples;
	do {
		amount += r.amountStep;
		int32_t a, b;
		if constexpr (kPairs) {
			const uint32_t feed = fed(prev), guess = fed(follow(prev, last));
			uint32_t ma, mb;
			if constexpr (kToPitch) {
				modulator += r.modInc + feed;
				ma = modulator;
				mb = modulator + r.modInc + guess;
			}
			else {
				modulator += r.modInc;
				ma = modulator + feed;
				modulator += r.modInc;
				mb = modulator + guess;
			}
			const uint32_t bentA = bent(sine(ma), amount), bentB = bent(sine(mb), amount);
			carrier += r.carrierInc;
			a = sine(carrier + bentA);
			carrier += r.carrierInc;
			b = sine(carrier + bentB);
			prev = follow(prev, a >> 1);
			if constexpr (kToPitch) {
				modulator += r.modInc + fed(prev); // What the second was to hear
			}
			last = b >> 1;
			prev = follow(prev, last);
		}
		else {
			auto one = [&]() __attribute__((always_inline)) {
				modulator += r.modInc;
				uint32_t at = modulator + fed(prev);
				if constexpr (kToPitch) {
					modulator = at;
				}
				const uint32_t turn = bent(sine(at), amount);
				carrier += r.carrierInc;
				const int32_t x = sine(carrier + turn);
				last = x >> 1;
				prev = follow(prev, last);
				return x;
			};
			a = one();
			b = one();
		}
		out[0] = a;
		out[1] = b;
		out += 2;
	} while (out != end);
	v.fmCarrier = carrier;
	v.fmModulator = modulator;
	v.fmPrev = prev;
	v.fmLast = last;
}

/// Levels in whole numbers
constexpr int32_t kLevelBits = 22;
constexpr int32_t kUnityLevel = 1 << kLevelBits;
/// The level as it leaves the limiter, 0.8 of that
constexpr int32_t levelOf(float level) {
	return static_cast<int32_t>(level * (1.25f * kUnityLevel));
}

/// The clipper's x (27 + x^2) / (27 + 9 x^2) as x (first + second x^2) for each highest x, in sixteenths: 60 dB below
/// it at the most
constexpr int32_t kBends = 14; // To 0.875
alignas(8) constexpr std::array<std::array<float, 2>, kBends> kBend = [] {
	std::array<std::array<float, 2>, kBends> table{};
	for (int32_t i = 0; i < kBends; i++) {
		const float top = static_cast<float>(i + 1) / 16.f, x2 = top * top;
		table[i] = {1.f - x2 * x2 * (0.03035f - 0.01156f * x2), -0.2963f + x2 * (0.1221f - 0.0341f * x2)};
	}
	return table;
}();

/// The same as x' (second - x'^2), x' = first x: a multiplication less
alignas(8) constexpr std::array<std::array<float, 2>, kBends> kBendAlone = [] {
	std::array<std::array<float, 2>, kBends> table{};
	for (int32_t i = 0; i < kBends; i++) {
		float root = 0.6f;
		for (int32_t k = 0; k < 8; k++) {
			root -= (root * root * root + kBend[i][1]) / (3.f * root * root);
		}
		table[i] = {root, kBend[i][0] / root};
	}
	return table;
}();

/// The run as floats, at a level that moves by its step before each sample, and each eight samples' highest
RINGS_IN_ORDER void fmLevel(const int32_t* y, float* out, float* peaks, int32_t samples, float level, float levelStep) {
	const float32x4_t half = vdupq_n_f32(4.f * levelStep);
	float32x4_t gainA = vmlaq_n_f32(vdupq_n_f32(level), float32x4_t{1.f, 2.f, 3.f, 4.f}, levelStep);
	float32x4_t gainB = vaddq_f32(gainA, half);
	const float32x4_t step = vaddq_f32(half, half);
	const int32_t* const end = y + samples;
	do {
		const int32x4_t ia = vld1q_s32(y);
		const int32x4_t ib = vld1q_s32(y + 4);
		y += 8;
		float32x4_t a = vcvtq_f32_s32(ia);
		float32x4_t b = vcvtq_f32_s32(ib);
		a = vmulq_f32(a, gainA);
		b = vmulq_f32(b, gainB);
		gainA = vaddq_f32(gainA, step);
		gainB = vaddq_f32(gainB, step);
		float32x4_t ma = vabsq_f32(a);
		vst1q_f32(out, a);
		const float32x4_t mb = vabsq_f32(b);
		vst1q_f32(out + 4, b);
		ma = vmaxq_f32(ma, mb);
		out += 8;
		float32x2_t most = vpmax_f32(vget_low_f32(ma), vget_high_f32(ma));
		most = vpmax_f32(most, most);
		vst1_lane_f32(peaks, most, 0);
		peaks++;
	} while (y != end);
}

/// The whole way from there to what's played, with no drive and the limiter at rest: at a level (up to the clipper,
/// which only bends) that moves by its step before each sample. In sixteens: what's past the end of eight is anything.
RINGS_IN_ORDER void fmFinish(const int32_t* y, float* out, int32_t samples, const FmEnd& to) {
	const float32x2_t line = vld1_f32(&to.gain);
	const float32x2_t bend = vld1_f32(kBendAlone[to.place].data());
	const float32x4_t k = vdupq_lane_f32(bend, 1);
	const float32x2_t by = vmul_lane_f32(line, bend, 0);
	const float32x4_t four = vmulq_lane_f32(vdupq_n_f32(4.f), by, 1);
	const float32x4_t step = vmulq_lane_f32(vdupq_n_f32(16.f), by, 1);
	constexpr float32x4_t kFirst = {1.f, 2.f, 3.f, 4.f};
	float32x4_t gainA = vmlaq_lane_f32(vdupq_lane_f32(by, 0), kFirst, by, 1);
	float32x4_t gainB = vaddq_f32(gainA, four);
	float32x4_t gainC = vaddq_f32(gainB, four);
	float32x4_t gainD = vaddq_f32(gainC, four);
	const float* const end = out + samples;
	do {
		const int32x4_t ia = vld1q_s32(y);
		const int32x4_t ib = vld1q_s32(y + 4);
		float32x4_t a = vcvtq_f32_s32(ia);
		const int32x4_t ic = vld1q_s32(y + 8);
		float32x4_t b = vcvtq_f32_s32(ib);
		const int32x4_t id = vld1q_s32(y + 12);
		float32x4_t c = vcvtq_f32_s32(ic);
		y += 16;
		float32x4_t d = vcvtq_f32_s32(id);
		a = vmulq_f32(a, gainA);
		gainA = vaddq_f32(gainA, step);
		b = vmulq_f32(b, gainB);
		gainB = vaddq_f32(gainB, step);
		c = vmulq_f32(c, gainC);
		gainC = vaddq_f32(gainC, step);
		d = vmulq_f32(d, gainD);
		gainD = vaddq_f32(gainD, step);
		float32x4_t ua = vmulq_f32(a, a);
		float32x4_t ub = vmulq_f32(b, b);
		float32x4_t uc = vmulq_f32(c, c);
		float32x4_t ud = vmulq_f32(d, d);
		ua = vsubq_f32(k, ua);
		ub = vsubq_f32(k, ub);
		uc = vsubq_f32(k, uc);
		a = vmulq_f32(a, ua);
		ud = vsubq_f32(k, ud);
		b = vmulq_f32(b, ub);
		c = vmulq_f32(c, uc);
		d = vmulq_f32(d, ud);
		vst1q_f32(out, a);
		vst1q_f32(out + 4, b);
		vst1q_f32(out + 8, c);
		vst1q_f32(out + 12, d);
		out += 16;
	} while (out < end);
}

constexpr float kFmNear = 1e-3f; ///< Envelopes this near where they're going get there and hold
[[gnu::always_inline]] inline bool allNear(float32x4_t off, float most) {
	const float32x4_t apart = vabsq_f32(off);
	const float32x2_t two = vpmax_f32(vget_low_f32(apart), vget_high_f32(apart));
	return vget_lane_u32(vclt_f32(vpmax_f32(two, two), vdup_n_f32(most)), 0) != 0u;
}

struct FmPart {
	float f0, modulatorPitch, feedback;
	float target, slew; ///< Where the FM amount is going, and the most it moves a sample
	float level;        ///< Where the level is
	bool toPitch;       ///< The feedback is on the modulator's pitch
	bool clean;         ///< No drive, and the limiter rests: out is what's played, there are no peaks
	bool held;          ///< The envelopes are where they're going
	int32_t highest;    ///< The highest level so far, if it's clean
};

/// Some of a run (all of it, or eighths), over which the FM amount and the level each move in a line
template <int32_t kSamples>
[[gnu::always_inline]] inline void fmPart(Voice& v, FmPart& p, float* out, float* peaks) {
	const float reach = p.slew * kSamples;
	const float amountFrom = v.fmAmount;
	const float amountTo = amountFrom + higher(lower(p.target - amountFrom, reach), -reach);
	v.fmAmount = amountTo;
	// The level, following its envelope faster the more FM there is
	const float gainFrom = v.fmGain;
	float left = 1.f - (0.005f + 0.0225f * (amountFrom + amountTo));
	for (int32_t n = 1; n < kSamples; n *= 2) {
		left *= left;
	}
	const float gainTo = p.held ? p.level : p.level + left * (gainFrom - p.level);
	v.fmGain = gainTo;

	constexpr float kCycle = 4294967296.f;
	// The pickup position is feedback, of the carrier a tenth of the way followed a sample: under a half onto the
	// modulator's pitch, over it onto its phase
	const float amountStep = (amountTo - amountFrom) * (2.f / kSamples);
	constexpr float kAmount = 268435456.f;
	alignas(16) int32_t y[std::max<int32_t>(kSamples, 16)]; // (It's finished in sixteens)
	const float fed = 0.25f * p.feedback * p.feedback * (p.toPitch ? 2.f * p.modulatorPitch : 1.f);
	// How far off the pairs' guess leaves the carrier goes with the feedback, the amount and how fast the carrier turns
	const float most = higher(amountFrom, amountTo);
	FmRun r;
	// All through memory at once: a number at a time, the core would wait for the FPU at each
	const float32x2_t pitches = vmul_n_f32(vset_lane_f32(p.modulatorPitch, vdup_n_f32(p.f0), 1), kCycle);
	float32x2_t amounts = vset_lane_f32(amountStep, vdup_n_f32(amountFrom - 0.25f * amountStep), 1);
	amounts = vmul_n_f32(amounts, kAmount);
	r.off = fed * most * lower(p.f0 + 6.28f * most * p.modulatorPitch, 0.5f);
	vst1_u32(&r.carrierInc, vcvt_u32_f32(pitches));
	vst1_s32(&r.amount, vcvt_s32_f32(amounts));
	vst1_lane_s32(&r.feedback, vcvt_s32_f32(vdup_n_f32(fed * kCycle)), 0);
	const bool pairs = kSamples == kRun && bitsOf(r.off) < kBitsFmGuess;
	constexpr float kLevel = 0.8f * kModelGain[static_cast<size_t>(Model::FM)]; // Up to the clipper
	FmEnd to;
	if (p.clean) {
		// The carrier's own top is all there is to know of the peak
		const float32x2_t top = vdup_n_f32(higher(gainFrom, gainTo) * kLevel);
		vst1_f32(&to.gain, vmul_n_f32(vset_lane_f32((gainTo - gainFrom) * (1.f / kSamples), vdup_n_f32(gainFrom), 1),
		                              kLevel / 2147483648.f));
		vst1_s32(&to.level, vcvt_s32_f32(vmul_f32(top, float32x2_t{1.25f * kUnityLevel, 16.f})));
	}
	if (p.toPitch) {
		pairs ? fmRun<true, true, kRun>(v, r, y) : fmRun<true, false, kSamples>(v, r, y);
	}
	else {
		pairs ? fmRun<false, true, kRun>(v, r, y) : fmRun<false, false, kSamples>(v, r, y);
	}
	// Mono: Rings' out minus aux leaves the carrier
	if (!p.clean) {
		fmLevel(y, out, peaks, kSamples, gainFrom * (1.f / 2147483648.f),
		        (gainTo - gainFrom) * (1.f / 2147483648.f / kSamples));
		return;
	}
	p.highest = std::max(p.highest, to.level);
	fmFinish(y, out, kSamples, to);
	if (p.held && kSamples == kRun) {
		to.gain += to.gainStep * kSamples;
		to.gainStep = 0.f;
		r.amount += r.amountStep * (kSamples / 2);
		r.amountStep = 0;
		v.fmHeldRun = r;
		v.fmHeldEnd = to;
		v.fmHeldPitch = p.modulatorPitch;
		v.fmHeldOff = most * lower(p.f0 + 6.28f * most * p.modulatorPitch, 0.5f);
		v.fmHeld = true;
	}
}

/// What the pickup position makes of the feedback, of the carrier a tenth of the way followed a sample: under a half
/// onto the modulator's pitch, over it onto its phase
[[gnu::always_inline]] inline float fmFeedback(const float& position, float modulatorPitch) {
	const float turned = (position - 0.5f) * 2.f;
	return 0.25f * turned * turned * ((bitsOf(position) < kBits0_5) ? 2.f * modulatorPitch : 1.f);
}

/// v.run samples that are like the last ones but for the feedback
void fmHold(Voice& v, const float& position, float* out) {
	alignas(16) int32_t y[kLongRun];
	FmRun& r = v.fmHeldRun;
	const float fed = fmFeedback(position, v.fmHeldPitch);
	vst1_lane_s32(&r.feedback, vcvt_s32_f32(vdup_n_f32(fed * 4294967296.f)), 0);
	const float off = fed * v.fmHeldOff;
	const bool pairs = bitsOf(off) < kBitsFmGuess, toPitch = bitsOf(position) < kBits0_5;
	for (int32_t i = 0; i < v.run; i += kRun) {
		if (toPitch) {
			pairs ? fmRun<true, true, kRun>(v, r, y + i) : fmRun<true, false, kRun>(v, r, y + i);
		}
		else {
			pairs ? fmRun<false, true, kRun>(v, r, y + i) : fmRun<false, false, kRun>(v, r, y + i);
		}
	}
	fmFinish(y, out, v.run, v.fmHeldEnd);
}

/// clean: out is what's played, and it returns its highest level, there being no peaks
[[gnu::noinline]] int32_t renderFm(Voice& v, const Settings& s, float f0, const float& position, bool strike,
                                   bool clean, float* out, float* peaks) {
	v.fmHeld = false;
	// With the envelopes and the bow's follower as good as where they're going, that's where they hold
	const bool still = clean && !v.moved && !strike;
	bool held = false;
	if (strike) {
		v.fmAmpEnv = 1.f; // FMVoice::TriggerInternalEnvelope
		v.fmBrightEnv = 1.f;
	}
	const float damping = s.damping;
	if (((bitsOf(s.damping) ^ bitsOf(v.fmKey[0])) | (bitsOf(s.structure) ^ bitsOf(v.fmKey[1]))) != 0) {
		v.fmKey[0] = damping;
		v.fmKey[1] = s.structure;
		// What 0.001^(1 / rt60) leaves over a run
		v.fmAmpKeep = exp2Fast(kRun * -9.965784f / (0.1f * semitonesToRatio(damping * 96.f) * kSampleRate));
		v.fmBrightKeep = exp2Fast(kRun * -9.965784f / (0.1f * semitonesToRatio(damping * 84.f) * kSampleRate));
		v.fmRatio = semitonesToRatio(lookup(kFmQuantizer, s.structure * 128.f));
	}
	const float envelopeAmount = (bitsOf(s.damping) < kBits0_9) ? 1.f : (1.f - damping) * 10.f;
	const float modulatorPitch = lower(f0 * v.fmRatio, 0.5f);

	// Rings' envelope follower (three band detectors and their centroid) on the bow. The bow is white noise, which the
	// follower reads, once settled, as an envelope of 1.16 times its level and a centroid of 0.906 (measured on Rings'
	// own Follower): so it is followed a run at a time, at the detectors' and centroid's own rates.
	const bool bowed = bitsOf(s.bow) > 0;
	if (bowed || bitsOf(v.flEnvelope) > kBits1em6) {
		constexpr float kWhiteEnvelope = 1.16031f;
		constexpr float kWhiteCentroid = 0.90646f;
		constexpr float kRise = inRun(0.167636f);          // 1 - (1 - 0.0114)^16: the middle detector's attack
		constexpr float kFall = inRun(0.056069f);          // 1 - (1 - 0.0036)^16: and decay, 160 / sr
		constexpr float kCentroidRise = inRun(0.559873f);  // 1 - (1 - 0.05)^16
		constexpr float kCentroidFall = inRun(0.0158806f); // 1 - (1 - 0.001)^16
		const float target = bowed ? kWhiteEnvelope * bowGain(s.bow) : 0.f;
		v.flEnvelope += (target - v.flEnvelope) * byWay(target, v.flEnvelope, kRise, kFall);
		const float centroid = bowed ? kWhiteCentroid : 0.f;
		v.flCentroid += (centroid - v.flCentroid) * byWay(centroid, v.flCentroid, kCentroidRise, kCentroidFall);
		// SLOPE: fast up, slow down
		const float a = v.flEnvelope;
		const float b = v.flCentroid * 2.f * a * (2.f - a);
		constexpr float kAmpRise = inRun(0.559873f);    // as kCentroidRise
		constexpr float kBrightRise = inRun(0.148542f); // 1 - (1 - 0.01)^16
		v.fmAmpEnv += (a - v.fmAmpEnv) * byWay(a, v.fmAmpEnv, kAmpRise, 1.f - v.fmAmpKeep);
		v.fmBrightEnv += (b - v.fmBrightEnv) * byWay(b, v.fmBrightEnv, kBrightRise, 1.f - v.fmBrightKeep);
		if (still && bowed) {
			held =
			    allNear(float32x4_t{a - v.fmAmpEnv, b - v.fmBrightEnv, target - v.flEnvelope, centroid - v.flCentroid},
			            kFmNear);
			if (held) [[unlikely]] {
				v.fmAmpEnv = a;
				v.fmBrightEnv = b;
			}
		}
	}
	else {
		// No input: the envelopes only fall
		v.fmAmpEnv *= v.fmAmpKeep;
		v.fmBrightEnv *= v.fmBrightKeep;
		if (still) {
			held = allNear(float32x4_t{v.fmAmpEnv, v.fmBrightEnv, 0.f, 0.f}, 1e-6f); // Once they can't be heard
		}
	}

	// The FM amount: its range from brightness^2, slewed by at most d a sample
	const float b = s.brightness * s.brightness;
	const float lo = positivePart(b * 2.f - 1.f);
	const float hi = lower(2.f * b, 1.f);
	const float target = (lo + hi * (0.5f + envelopeAmount * (v.fmBrightEnv - 0.5f))) * 2.f;
	const float slew = 0.005f + hi * 0.015f;
	const float level = 1.f + envelopeAmount * (v.fmAmpEnv - 1.f);
	FmPart part{
	    f0, modulatorPitch, (position - 0.5f) * 2.f, target, slew, level, bitsOf(position) < kBits0_5, clean, false, 0};
	part.held = held && allNear(float32x4_t{level - v.fmGain, target - v.fmAmount, 0.f, 0.f}, kFmNear);
	// Both bend on their way there, which a note's start needs drawn in shorter lines
	if (strike || std::fabs(level - v.fmGain) > 0.05f) {
		constexpr int32_t kPart = 8;
		for (int32_t i = 0; i < kRun; i += kPart) {
			fmPart<kPart>(v, part, out + i, peaks + i / 8);
		}
		if (clean) {
			// It's finished in sixteens, but past the end of what's made there's silence, which play() may read
			vst1q_f32(out + kRun, vdupq_n_f32(0.f));
			vst1q_f32(out + kRun + 4, vdupq_n_f32(0.f));
		}
	}
	else {
		fmPart<kRun>(v, part, out, peaks);
	}
	return part.highest;
}

// Output -------------------------------------------------------------------------------------------------------------

/// The limiter's follower while it rests: all that matters of it is where it gets to, a step for the run's peak, 0.05
/// up / 0.00002 down a sample
[[gnu::always_inline]] inline void followLevel(Voice& v, int32_t level) {
	constexpr float kTurn = 4294967296.f;
	const int32_t e = level - v.limiterPeak;
	const bool isLong = v.run != kRun;
	constexpr auto kUpLeft = static_cast<int32_t>(0.0375260f * kTurn), // 0.95^64
	    kUpLeftLong = static_cast<int32_t>(0.0014082f * kTurn),
	               kDown = static_cast<int32_t>(0.00127920f * kTurn), // 1 - (1 - 0.00002)^64
	    kDownLong = static_cast<int32_t>(0.00255676f * kTurn);
	v.limiterPeak += (e > 0) ? e - multiply_32x32_rshift32(e, isLong ? kUpLeftLong : kUpLeft)
	                         : multiply_32x32_rshift32(e, isLong ? kDownLong : kDown);
}

/// Rings' limiter (gain into a peak follower, 0.8 of full scale, soft limit), eight samples a step, then the drive.
/// peaks has the highest of each eight. Returns the run's peak, before the clipper, at kUnityLevel.
RINGS_IN_ORDER int32_t outputStage(Voice& v, const float* x, const float* peaks, float* out, const float& preGain,
                                   const Settings& s) {
	int32_t n = v.run, highest = 0;
	constexpr float kTurn = 4294967296.f;
	// Most of the time the limiter rests and the clipper only bends
	float32x4_t top = vld1q_f32(peaks), topB = vld1q_f32(peaks + 4);
	if (n != kRun) {
		top = vmaxq_f32(top, vld1q_f32(peaks + 8));
		topB = vmaxq_f32(topB, vld1q_f32(peaks + 12));
	}
	top = vmaxq_f32(top, topB);
	const float32x2_t top2 = vpmax_f32(vget_low_f32(top), vget_high_f32(top));
	const float32x2_t most2 = vmul_f32(vpmax_f32(top2, top2), vld1_dup_f32(&preGain));
	// The highest as a level, and where the clipper's bends have it: both to the core at once, which waits for them
	const float32x2_t scales = vld1_f32(v.outScales);
	const uint64_t both = vget_lane_u64(vreinterpret_u64_s32(vcvt_s32_f32(vmul_f32(most2, scales))), 0);
	const auto level = static_cast<int32_t>(both);
	const auto place = static_cast<int32_t>(both >> 32);
	if (place < kBends && level <= kUnityLevel && v.limiterPeak <= kUnityLevel) [[likely]] {
		followLevel(v, level);
		const float32x2_t bend = vmul_f32(vld1_f32(kBendAlone[place].data()), vld1_f32(v.outBend));
		const float32x2_t scale = vmul_n_f32(vld1_dup_f32(&v.outScales[1]), 1.f / 16.f);
		const float32x2_t gain = vmul_f32(vmul_f32(bend, vld1_dup_f32(&preGain)), scale);
		const float32x4_t k = vdupq_lane_f32(bend, 1);
		const float* const end = x + n;
		do {
			float32x4_t a = vld1q_f32(x + 0);
			float32x4_t d = vld1q_f32(x + 12);
			float32x4_t b = vld1q_f32(x + 4);
			float32x4_t c = vld1q_f32(x + 8);
			d = vmulq_lane_f32(d, gain, 0);
			a = vmulq_lane_f32(a, gain, 0);
			c = vmulq_lane_f32(c, gain, 0);
			b = vmulq_lane_f32(b, gain, 0);
			float32x4_t ud = vmulq_f32(d, d);
			float32x4_t uc = vmulq_f32(c, c);
			float32x4_t ub = vmulq_f32(b, b);
			float32x4_t ua = vmulq_f32(a, a);
			ud = vsubq_f32(k, ud);
			uc = vsubq_f32(k, uc);
			d = vmulq_f32(d, ud);
			ub = vsubq_f32(k, ub);
			c = vmulq_f32(c, uc);
			x += 16;
			ua = vsubq_f32(k, ua);
			b = vmulq_f32(b, ub);
			a = vmulq_f32(a, ua);
			vst1q_f32(out + 8, c);
			vst1q_f32(out + 4, b);
			vst1q_f32(out + 12, d);
			vst1q_f32(out + 0, a);
			out += 16;
		} while (x != end);
		return level;
	}
	const float drive = s.drive;
	const float driveGain = 0.8f * (1.f + drive * drive * 15.f);
	const float makeup = 1.f + drive * 1.5f; // The drive's level back down
	const float scale = driveGain * preGain;
	do {
		constexpr int32_t kEights = kRun / 8;
		static_assert(kEights == 8);
		const int32x4_t m = vcvtq_n_s32_f32(vmulq_n_f32(vld1q_f32(peaks), preGain), kLevelBits);
		const int32x4_t mb = vcvtq_n_s32_f32(vmulq_n_f32(vld1q_f32(peaks + 4), preGain), kLevelBits);
		const int32x4_t higher = vmaxq_s32(m, mb);
		const int32x2_t m2 = vpmax_s32(vget_low_s32(higher), vget_high_s32(higher));
		const int32_t level = vget_lane_s32(vpmax_s32(m2, m2), 0);
		highest = std::max(highest, level);
		peaks += kEights;
		alignas(16) float steps[kEights]; // Each eight samples' gain, the drive's in it
		float32x2_t most;                 // The highest that goes into the clipper
		// Rings' follower moves 0.05 up / 0.00002 down a sample
		int32_t followed = v.limiterPeak;
		if (std::max(followed, level) <= kUnityLevel) {
			// The limiter rests, so all that matters of its follower is where it gets to: a step for the run's peak
			const int32_t e = level - followed;
			constexpr float kUpLeft = 0.0375260f, kDown = 0.00127920f; // 0.95^64, 1 - (1 - 0.00002)^64
			v.limiterPeak = followed
			                + ((e > 0) ? e - multiply_32x32_rshift32(e, static_cast<int32_t>(kUpLeft * kTurn))
			                           : multiply_32x32_rshift32(e, static_cast<int32_t>(kDown * kTurn)));
			vst1q_f32(steps, vdupq_n_f32(scale));
			vst1q_f32(steps + 4, vdupq_n_f32(scale));
			most = vmul_n_f32(vcvt_f32_s32(vpmax_s32(m2, m2)), driveGain / kUnityLevel);
		}
		else {
			alignas(16) int32_t p[kEights], after[kEights];
			vst1q_s32(p, m);
			vst1q_s32(p + 4, mb);
			for (int32_t h = 0; h < kEights; h++) {
				const int32_t e = p[h] - followed;
				// 1 - 0.95^8, 1 - (1 - 0.00002)^8
				constexpr auto kUp = static_cast<int32_t>(0.33657776f * kTurn),
				               kDown = static_cast<int32_t>(1.59981e-4f * kTurn);
				followed += multiply_32x32_rshift32(e, (e > 0) ? kUp : kDown);
				after[h] = followed;
			}
			v.limiterPeak = followed;
			// Gain 1 up to a peak of 1, 1 / peak above
			const float32x4_t one = vdupq_n_f32(1.f);
			const float32x4_t limit = vminq_f32(reciprocal(vcvtq_n_f32_s32(vld1q_s32(after), kLevelBits)), one);
			const float32x4_t limitB = vminq_f32(reciprocal(vcvtq_n_f32_s32(vld1q_s32(after + 4), kLevelBits)), one);
			vst1q_f32(steps, vmulq_n_f32(limit, scale));
			vst1q_f32(steps + 4, vmulq_n_f32(limitB, scale));
			const float32x4_t f = vmaxq_f32(vmulq_f32(vcvtq_n_f32_s32(m, kLevelBits), limit),
			                                vmulq_f32(vcvtq_n_f32_s32(mb, kLevelBits), limitB));
			const float32x2_t f2 = vpmax_f32(vget_low_f32(f), vget_high_f32(f));
			most = vmul_n_f32(vpmax_f32(f2, f2), driveGain);
		}
		static_assert(kBends == 14); // To 0.875
		const int32_t place = vget_lane_s32(vcvt_s32_f32(vmul_n_f32(most, 16.f)), 0);
		if (place < kBends) {
			// The clipper only bends
			const float32x2_t bend = vmul_f32(vld1_f32(kBendAlone[place].data()), vld1_f32(v.outBend));
			const float32x4_t k = vdupq_lane_f32(bend, 1);
			const float* const end = x + kRun;
			const float* gains = steps;
			do {
				const float32x2_t gain = vmul_lane_f32(vld1_f32(gains), bend, 0);
				float32x4_t d = vld1q_f32(x + 12);
				float32x4_t b = vld1q_f32(x + 4);
				float32x4_t a = vld1q_f32(x + 0);
				float32x4_t c = vld1q_f32(x + 8);
				gains += 2;
				x += 16;
				d = vmulq_lane_f32(d, gain, 1);
				b = vmulq_lane_f32(b, gain, 0);
				a = vmulq_lane_f32(a, gain, 0);
				c = vmulq_lane_f32(c, gain, 1);
				float32x4_t ud = vmulq_f32(d, d);
				float32x4_t ub = vmulq_f32(b, b);
				float32x4_t ua = vmulq_f32(a, a);
				float32x4_t uc = vmulq_f32(c, c);
				ud = vsubq_f32(k, ud);
				ub = vsubq_f32(k, ub);
				ua = vsubq_f32(k, ua);
				d = vmulq_f32(d, ud);
				uc = vsubq_f32(k, uc);
				b = vmulq_f32(b, ub);
				a = vmulq_f32(a, ua);
				c = vmulq_f32(c, uc);
				vst1q_f32(out + 4, b);
				vst1q_f32(out + 0, a);
				vst1q_f32(out + 8, c);
				vst1q_f32(out + 12, d);
				out += 16;
			} while (x != end);
		}
		else {
			const float32x4_t den27 = vdupq_n_f32(27.f * makeup), den9 = vdupq_n_f32(9.f * makeup);
			const float32x4_t top = vdupq_n_f32(3.f), bottom = vdupq_n_f32(-3.f), c27 = vdupq_n_f32(27.f);
			for (const float& g : steps) {
				const float32x2_t gain = vld1_dup_f32(&g);
				float32x4_t a = vld1q_f32(x);
				float32x4_t b = vld1q_f32(x + 4);
				a = vmulq_lane_f32(a, gain, 0);
				b = vmulq_lane_f32(b, gain, 0);
				a = vminq_f32(a, top);
				b = vminq_f32(b, top);
				a = vmaxq_f32(a, bottom);
				b = vmaxq_f32(b, bottom);
				const float32x4_t u = vmulq_f32(a, a);
				const float32x4_t w = vmulq_f32(b, b);
				float32x4_t da = vmlaq_f32(den27, u, den9);
				float32x4_t nb = vaddq_f32(c27, w);
				float32x4_t db = vmlaq_f32(den27, w, den9);
				nb = vmulq_f32(nb, b);
				float32x4_t na = vaddq_f32(c27, u);
				const float32x4_t ra = vrecpeq_f32(da);
				na = vmulq_f32(na, a);
				da = vrecpsq_f32(da, ra);
				const float32x4_t rb = vrecpeq_f32(db);
				na = vmulq_f32(na, ra);
				nb = vmulq_f32(nb, rb);
				db = vrecpsq_f32(db, rb);
				na = vmulq_f32(na, da);
				nb = vmulq_f32(nb, db);
				vst1q_f32(out, na);
				vst1q_f32(out + 4, nb);
				x += 8;
				out += 8;
			}
		}
		n -= kRun;
	} while (n != 0);
	return highest;
}

/// Adds the next count samples of a run to out, or puts them there, at a level that moves evenly. In whole eights:
/// what's up to seven past the end of out ends up as anything (it's in the buffer still, whose length is a multiple of
/// eight).
template <bool kAdd>
[[gnu::always_inline]] inline void mixRun(const float* from, int32_t* out, int32_t count, int32_t amplitude,
                                          int32_t amplitudeIncrement) {
	// A level for each four samples
	alignas(16) static constexpr float kPlaces[4] = {2.5f, 6.5f, 10.5f, 14.5f};
	int32x2_t both;
#if defined(__arm__)
	asm("vmov %P0, %1, %2" : "=w"(both) : "r"(amplitude), "r"(amplitudeIncrement)); // (The compiler goes by the stack)
#else
	both = vset_lane_s32(amplitudeIncrement, vdup_n_s32(amplitude), 1);
#endif
	const float32x2_t line = vcvt_f32_s32(both);
	const float32x4_t places = vld1q_f32(kPlaces);
	float32x4_t g = vdupq_lane_f32(line, 0);
	const float32x4_t step = vmulq_lane_f32(vdupq_n_f32(16.f), line, 1);
	g = vmlaq_lane_f32(g, places, line, 1);
	for (; count > 8; count -= 16) {
		float32x4_t a = vld1q_f32(from);
		float32x4_t b = vld1q_f32(from + 4);
		float32x4_t c = vld1q_f32(from + 8);
		float32x4_t d = vld1q_f32(from + 12);
		from += 16;
		const float32x2_t gl = vget_low_f32(g);
		const float32x2_t gh = vget_high_f32(g);
		a = vmulq_lane_f32(a, gl, 0);
		b = vmulq_lane_f32(b, gl, 1);
		c = vmulq_lane_f32(c, gh, 0);
		d = vmulq_lane_f32(d, gh, 1);
		g = vaddq_f32(g, step);
		int32x4_t ia = vcvtq_s32_f32(a);
		int32x4_t ib = vcvtq_s32_f32(b);
		int32x4_t ic = vcvtq_s32_f32(c);
		int32x4_t id = vcvtq_s32_f32(d);
		if constexpr (kAdd) {
			const int32x4_t oa = vld1q_s32(out);
			const int32x4_t ob = vld1q_s32(out + 4);
			const int32x4_t oc = vld1q_s32(out + 8);
			const int32x4_t od = vld1q_s32(out + 12);
			ia = vaddq_s32(ia, oa);
			ib = vaddq_s32(ib, ob);
			ic = vaddq_s32(ic, oc);
			id = vaddq_s32(id, od);
		}
		vst1q_s32(out, ia);
		vst1q_s32(out + 4, ib);
		vst1q_s32(out + 8, ic);
		vst1q_s32(out + 12, id);
		out += 16;
	}
	if (count > 0) {
		float32x4_t a = vld1q_f32(from);
		float32x4_t b = vld1q_f32(from + 4);
		a = vmulq_lane_f32(a, vget_low_f32(g), 0);
		b = vmulq_lane_f32(b, vget_low_f32(g), 1);
		int32x4_t ia = vcvtq_s32_f32(a);
		int32x4_t ib = vcvtq_s32_f32(b);
		if constexpr (kAdd) {
			ia = vaddq_s32(ia, vld1q_s32(out));
			ib = vaddq_s32(ib, vld1q_s32(out + 4));
		}
		vst1q_s32(out, ia);
		vst1q_s32(out + 4, ib);
	}
}

/// A knob, 0 to 1, at the controls' full 8.8 resolution so automation and cables move it smoothly
[[gnu::always_inline]] inline float knob(int32_t raw) {
	const int32_t k = DrumControls::toKnob(raw);
	return static_cast<float>(std::clamp<int32_t>(k, 0, 0x7F00)) * (1.f / 0x7F00);
}

/// Brings the settings up to the controls, as far as they've moved
[[gnu::always_inline]] inline void takeControls(Voice& v, const Controls& now) {
	Controls& was = v.controls;
	Settings& s = v.settings;
	const bool all = !v.controlsValid;
	if (now.position != was.position || all) {
		s.position = std::min(knob(now.position), 0.9995f);
		was.position = now.position;
	}
	if (((now.structure ^ was.structure) | (now.brightness ^ was.brightness) | (now.damping ^ was.damping)
	     | (now.bow ^ was.bow) | (now.drive ^ was.drive) | (now.choices ^ was.choices))
	        != 0
	    || all) {
		s.structure = std::min(knob(now.structure), 0.9995f);
		s.brightness = knob(now.brightness);
		s.damping = std::min(knob(now.damping), 0.9995f);
		s.bow = knob(now.bow);
		s.drive = knob(now.drive);
		v.outScales[0] = static_cast<float>(1 << 22); // kUnityLevel
		v.outScales[1] = (0.8f + 12.f * s.drive * s.drive) * 16.f;
		// The drive's level back down, which the clipper's x (second - x^2) takes as a cube root in the one and its
		// square in the other
		v.outBend[0] = (bitsOf(s.drive) == 0) ? 1.f : exp2Fast(log2Fast(1.f + s.drive * 1.5f) * (-1.f / 3.f));
		v.outBend[1] = v.outBend[0] * v.outBend[0];
		s.model =
		    static_cast<Model>(std::clamp<int32_t>(now.choices >> 8, 0, static_cast<int32_t>(Model::NUM_MODELS) - 1));
		s.strings = ((now.choices & 0xFF) != 0) ? 4 : 2;
		was = now;
		v.controlsValid = true;
		v.moved = true;
	}
}

/// What's left of the last run goes ahead of the next
[[gnu::always_inline]] inline void makeRoom(Voice& v) {
	const float* const madeEnd = v.made + Voice::kMadeEnd;
	for (int32_t i = -((v.madeLeft + 7) & ~7); i < 0; i += 8) {
		const float32x4_t a = vld1q_f32(madeEnd + i), b = vld1q_f32(madeEnd + i + 4);
		vst1q_f32(v.made + Voice::kMadeEnd - v.run + i, a);
		vst1q_f32(v.made + Voice::kMadeEnd - v.run + i + 4, b);
	}
}

/// Works out the voice's next run. False if it's silent and nothing wakes it.
bool makeRun(Voice& v, const Controls& controls, uint32_t basePhaseIncrement) {
	using namespace deluge::cpu_meter;
	probePart(kPartWrapper);
	takeControls(v, controls);
	const Settings& s = v.settings;
	if (s.model != v.model) {
		startModel(v, s.model);
		v.moved = true;
	}
	const bool turned = v.moved;
	const bool strike = v.pendingStrike;
	v.pendingStrike = false;
	if (strike) {
		v.holdoff = kHoldoff;
		v.ended = false;
		v.silent = false;
	}
	// Died away with nothing to wake it: nothing to work out
	const bool bowed = bitsOf(s.bow) > 0;
	if (v.silent && !bowed) {
		v.levelValue = 0;
		v.ended = true;
		return false;
	}
	v.silent = false;

	if (basePhaseIncrement != v.lastNote) {
		v.lastNote = basePhaseIncrement;
		v.note = std::clamp(static_cast<float>(basePhaseIncrement) * (1.f / 4294967296.f), 1.f / kLineSize, 0.45f);
		v.moved = true;
	}
	const float f0 = v.note;
	probePart(kPartSetup);
	// A string or two that hold still can do two runs in one, from an even one on: their lines' ends don't come up in
	// it. Nor do modes that only ring have anything to look at in between.
	const bool isStrings = s.model == Model::STRING || s.model == Model::SYMPATHETIC || s.model == Model::CHORD;
	// The cheaper way: strings that hold still, and modes while the bow's on them, go at half rate. One string alone
	// gains nothing by it.
	const bool cheaper = (variant & kCheaperRings) != 0 && s.model != Model::STRING && s.model != Model::FM;
	if (strike || (isStrings ? v.moved : turned)) {
		restartHalf(v);
	}
	if (v.half && (!cheaper || v.halfWait == 0 || (!isStrings && (!bowed || f0 > 1.06f * v.halfNote)))) [[unlikely]] {
		toFull(v);
	}
	const bool still = !v.moved && !strike;
	const bool ringing = s.model == Model::MODAL && still && onlyRings(v, s, f0);
	// The FM voice's runs are the same two at a time, unless the feedback (the position) moves between them
	const bool steadyFm = s.model == Model::FM && still && bitsOf(s.position) == bitsOf(v.pickedAt)
	                      && v.levelValue > 16 * levelOf(kEndLevel); // (Its end is looked for a run at a time)
	v.run = (ringing || steadyFm || (isStrings && v.steady && still && !v.plActive && (v.wp & kRun) == 0)) ? kLongRun
	                                                                                                       : kRun;
	alignas(16) float x[kLongRun];
	alignas(16) float peaks[kLongRun / 8];
	bool clean = false; // It's what's played already, up to peak
	int32_t peak = 0;
	switch (v.half ? Model::NUM_MODELS : s.model) {
	case Model::NUM_MODELS:
		renderHalf(v, s, f0, x, peaks);
		break;
	case Model::MODAL:
		ringing ? ring(v, x) : renderModal(v, s, f0, strike, x);
		findPeaks(x, peaks, v.run);
		if (ringing) {
			// 80 dB under the voice now, and 90 dB under the limiter. Drive would bring it up.
			float32x4_t most = vld1q_f32(peaks);
			for (int32_t i = 4; i < kLongRun / 8; i += 4) {
				most = vmaxq_f32(most, vld1q_f32(peaks + i));
			}
			const float32x2_t m2 = vmax_f32(vget_low_f32(most), vget_high_f32(most));
			v.ringFloor = (s.drive > 0.f) ? 0.f : std::min(vget_lane_f32(vpmax_f32(m2, m2), 0) * 1e-4f, 2.5e-5f);
		}
		break;
	case Model::SYMPATHETIC:
	case Model::CHORD:
		renderSympathetic(v, s, f0, strike, x, peaks);
		break;
	case Model::STRING:
		renderString(v, s, f0, strike, x, peaks);
		break;
	default: {
		// Without drive, and with the limiter at rest, it goes straight to where it's played from
		clean = bitsOf(s.drive) == 0 && v.limiterPeak <= kUnityLevel;
		float* to = x;
		if (clean) {
			makeRoom(v);
			to = v.made + Voice::kMadeEnd - v.run;
		}
		if (still && clean && v.fmHeld) {
			fmHold(v, s.position, to);
			peak = v.fmHeldEnd.level;
		}
		else {
			peak = renderFm(v, s, f0, s.position, strike, clean, to, peaks);
			if (steadyFm) {
				peak = std::max(peak, renderFm(v, s, f0, s.position, false, clean, to + kRun, peaks + kRun / 8));
			}
		}
		v.pickedAt = s.position;
		break;
	}
	}
	v.moved = false;
	if (cheaper) {
		halfSince = std::min<int32_t>(halfSince + v.run, 1 << 20);
	}
	if (cheaper && !v.half && ++v.halfWait >= kHalfWait
	    && ((isStrings && v.steady && !v.plActive) || (s.model == Model::MODAL && bowed))) [[unlikely]] {
		toHalf(v, s, f0, x, v.run);
	}
	if (!clean) {
		makeRoom(v);
	}
	probePart(kPartModel);
	if (clean) {
		followLevel(v, peak);
	}
	else {
		peak = outputStage(v, x, peaks, v.made + Voice::kMadeEnd - v.run, kModelGain[static_cast<size_t>(s.model)], s);
	}

	probePart(kPartOutput);
	// Level: the run's peak, falling by half each run without one
	v.levelValue = std::max(peak, v.levelValue >> (v.run / 32));
	if (v.holdoff > 0) {
		v.holdoff -= v.run;
	}
	else {
		v.ended = v.levelValue < levelOf(kEndLevel) && !bowed;
		v.silent = v.levelValue < levelOf(1e-6f) && !bowed;
	}
	return true;
}

} // namespace

// API ----------------------------------------------------------------------------------------------------------------

uint32_t voiceSize() {
	return sizeof(Voice);
}

uint32_t linesSize() {
	return 2 * kLineStride * sizeof(float);
}

void giveLines(Voice& v, int32_t pair, float* lines) {
	v.line[2 * pair] = lines;
	v.line[2 * pair + 1] = lines + kLineStride;
}

float* linesOf(const Voice& v, int32_t pair) {
	return v.line[2 * pair];
}

void fetch(const Voice& v) {
	__builtin_prefetch(&v.madeLeft);
	__builtin_prefetch(&v.levelValue);
}

void fetchMade(const Voice& v) {
	const char* const next = reinterpret_cast<const char*>(v.made + Voice::kMadeEnd - v.madeLeft);
	__builtin_prefetch(next);
	__builtin_prefetch(next + 32);
	__builtin_prefetch(next + 64);
}

void reset(Voice& v) {
	v.rng = gSeed;
	gSeed = gSeed * 2891336453u + 0x9E3779B9u;
	v.madeLeft = 0;
	v.controlsValid = false;
	v.lastNote = ~0u;
	v.note = 0.45f;
	v.settings = Settings{};
	v.chord = 0;
	v.holdoff = 0;
	v.levelValue = 0;
	v.pendingStrike = false;
	v.silent = true;
	v.ended = false;
	startModel(v, Model::MODAL);
}

void trigger(Voice& v) {
	v.pendingStrike = true;
}

namespace {
RINGS_IN_ORDER void play(Voice& v, int32_t* out, int32_t n, int32_t amplitude, int32_t amplitudeIncrement) {
	deluge::cpu_meter::probePart(deluge::cpu_meter::kPartSetup);
	mixRun<true>(v.made + Voice::kMadeEnd - v.madeLeft, out, n, amplitude, amplitudeIncrement);
	v.madeLeft -= n;
	deluge::cpu_meter::probePart(deluge::cpu_meter::kPartAdd);
}
} // namespace

bool renderMade(Voice& v, int32_t* out, int32_t n, int32_t amplitude, int32_t amplitudeIncrement) {
	if (v.madeLeft < n) {
		return false;
	}
	deluge::cpu_meter::probePart(deluge::cpu_meter::kPartWrapper);
	play(v, out, n, amplitude, amplitudeIncrement);
	return true;
}

RINGS_IN_ORDER bool putMade(Voice& v, int32_t* out, int32_t n, int32_t amplitude, int32_t amplitudeIncrement) {
	const int32_t left = v.madeLeft - n;
	if (left < 0) {
		return false;
	}
	deluge::cpu_meter::probePart(deluge::cpu_meter::kPartWrapper);
	const float* const from = v.made + Voice::kMadeEnd - n - left;
	v.madeLeft = left;
	mixRun<false>(from, out, n, amplitude, amplitudeIncrement);
	deluge::cpu_meter::probePart(deluge::cpu_meter::kPartAdd);
	return true;
}

bool render(Voice& v, const Controls& controls, uint32_t basePhaseIncrement, int32_t* out, int32_t n, int32_t amplitude,
            int32_t amplitudeIncrement) {
	if (v.pendingStrike && v.madeLeft > 0) [[unlikely]] {
		// Struck while it sounds: at once, not after what's made. What rang skips that far ahead, so how far off its
		// level and slope are there is let go along a curve over the run, which leaves the strike as it is.
		const float* const old = v.made + Voice::kMadeEnd - v.madeLeft;
		const float level = old[0], slope = (v.madeLeft > 1) ? old[1] - old[0] : 0.f;
		v.madeLeft = 0;
		if (!makeRun(v, controls, basePhaseIncrement)) {
			return true;
		}
		v.madeLeft = v.run;
		float* const made = v.made + Voice::kMadeEnd - v.run;
		const float off = level - made[0], turn = (slope - (made[1] - made[0])) * static_cast<float>(kRun);
		for (int32_t i = 0; i < kRun; i++) {
			const float t = static_cast<float>(i) * (1.f / kRun), left = 1.f - t;
			made[i] += left * left * (off + t * (2.f * off + turn));
		}
	}
	while (n > 0) {
		int32_t count = std::min(n, v.madeLeft);
		if (count < n && v.madeLeft <= kRun) {
			// The next run goes after what's left of the last
			const int32_t left = v.madeLeft;
			if (!makeRun(v, controls, basePhaseIncrement)) {
				if (left > 0) {
					play(v, out, count, amplitude, amplitudeIncrement);
				}
				return true;
			}
			v.madeLeft = left + v.run;
			count = std::min(n, v.madeLeft);
		}
		if (count < n) {
			count &= ~7; // More to come: up to there in whole eights
		}
		play(v, out, count, amplitude, amplitudeIncrement);
		amplitude += amplitudeIncrement * count;
		out += count;
		n -= count;
	}
	return v.ended;
}

float level(const Voice& v) {
	float l = static_cast<float>(v.levelValue) * (0.8f / kUnityLevel);
	if (v.holdoff > 0 || v.pendingStrike) {
		l = std::max(l, 1.f);
	}
	if (v.settings.bow > 0.f) {
		l = std::max(l, 1e-3f);
	}
	return l;
}

} // namespace deluge::dsp::drum_synth::rings
