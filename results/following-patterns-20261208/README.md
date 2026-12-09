# Following patterns — frozen task experiment

10/10 records complete18s, all with zero100ms-sampled whole-car FOV loss. 305 tests and127,490 independent checks pass, covering1,800 control intervals/90,000 physics steps. All sampled actual physical margins are positive. Turning requested-shot error still persists at12–13°: visibility is not viewpoint tracking success.

- [Technical report and reproduction](../../docs/following-pattern-study.md)
- [Requested-vs-actual bearing PNG](bearing.png) / [PDF](bearing.pdf)
- [Saved-state paths and rigid-camera metrics PNG](framing.png) / [PDF](framing.pdf)
- [Full and phase-matched table](comparison.md), [complete comparison](comparison.json)
- [Frozen ten-case protocol](protocol.json), [validation](validation.json), [independent audit](audit.json), [rear/default regression](regression.json)

Rear and±30° rear-quarter steady cases use mode-specific nominal initialization. Step at6s and quintic6..12s share rear initialization and2s known shot preview. CurrentCV vehicle prediction and zero prescribed computation latency are fixed. The step feedforward is finite, without a numerical velocity impulse; smooth includes full bearing derivatives. Image-area target and all weights/camera/physical parameters remain common. Smooth lowers command variation and peak tilt but does not win every tracking metric or remove turning bias.

`source_snapshot/` and protocol hashes preserve the opt-in modules and exact numerical runner. `analysis_snapshot/` and `analysis-manifest.json` preserve audit/analysis/test/report versions. Per-case summary/decisions/communication/trajectory and2ms physics replay are retained. Old timing archives and default controller sources are unchanged. No paper, Slides, viewer or site modification/publication is part of this extension.
