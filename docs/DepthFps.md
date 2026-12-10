# Depth FPS selection

Depth selection uses one FPS limit per neural model on RVC4 for both Lite and OAK4-D, regardless of the reported OS version.
The limits are based on two 30-second runs per model with live 1280x800 stereo input
requested at 60 FPS and on-device depth FPS measurement. Both devices used DepthAI 3.12.1:
OAK4-LITE-TOF on OS 1.49.1 and OAK4-D on OS 1.47.0.

| Model | FPS limit | Lite mean FPS | OAK4-D mean FPS |
|---|---:|---:|---:|
| 1248x780 | 20 | 21.78 | 21.78 |
| 1056x660 | 30 | 31.50 | 31.48 |
| 960x600 | 38 | 39.04 | 38.82 |
| 864x540 | 45 | 46.81 | 46.47 |
| 768x480 | 60 | 60.00 | 59.98 |
| 576x360 | 60 | 59.99 | 60.07 |
| 480x300 | 60 | 60.00 | 60.02 |
| 384x240 | 60 | 60.00 | 60.00 |
| 288x180 | 60 | 60.01 | 60.01 |
| 192x120 | 60 | 59.99 | 60.01 |

The four largest models were within 0.74% across these short runs. The remaining
models reached the camera's 60 FPS input rate; their true maximum may be higher.
These measurements do not establish sustained performance after thermal soak.

When a Depth node resolves to NeuralDepth on OS older than 1.47.0 (or an unknown version),
it logs a warning. OS 1.47 is the earliest OS covered by these measurements with
DepthAI 3.12.1 and its bundled firmware; the OS version alone does not establish
model throughput. This warning is not a compatibility gate. Selection and camera
FPS stay the same, including on older or unknown versions. Performance for other
firmware, model variants and power profiles remains unverified. Device-reported
performance metadata and a conservative fallback remain follow-up work.

AUTO and explicit NEURAL selection, default prediction, and fallback ranking all use
the same FPS limits. Existing resolution/model filters and the 10% selection
tolerance apply when matching profiles.

Explicit NEURAL selection without a model override falls back to
`NEURAL_DEPTH_LARGE` (768x480) when no available neural profile matches the requested
FPS and resolution. For example, a 100 FPS request exceeds every neural profile's
FPS limit, so explicit NEURAL selection uses this fallback.
This fallback does not recheck the FPS limits, resolution or supported-model filter,
so it is an exception to the matching criteria above.

On RVC4, AUTO requires a matching profile when both FPS and size are explicitly
pinned. If no profile matches, it raises an error before trying a fallback.
Pinning only FPS does not enable this strict matching: AUTO may select a slower
backend that fits the resolved input resolution.

For non-strict AUTO selection, when no backend profile covers the requested
resolution, selection falls back to StereoDepth `FAST_ACCURACY` if the device
supports StereoDepth. The resulting resolution must still pass StereoDepth's
resolution validation. If StereoDepth is unsupported, selection raises an error
that names the resolution.
