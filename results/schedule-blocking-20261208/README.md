# Schedule-consistent control — frozen course result

8/8 new runs complete18s. 294 tests,51,360 independent checks,1,440 held control intervals and72,000 physics steps pass integrity checks. All592 accepted plans have zero saved input-block equality residual. Actual tilt violations remain in three runs; completion is not safety.

The candidate is B application-time alignment with application-relative blocking for the tested200/300ms schedules. C is a fresh zero-latency matched-cadence comparator. Blocking is not universally better: C current200 worsens framing/area and introduces a small actual tilt violation; B also has image-size tradeoffs. Source/default physics, costs and bounds are fixed, but input-block equalities are new optimization constraints. No further numerical mechanism is part of this course study.

- [Report, conditional recommendation and reproduction commands](../../docs/schedule-consistent-control.md)
- [Matched eight-pair table](comparison.md) and [complete data](comparison.json)
- [Final comparison figure PNG](comparison.png) / [PDF](comparison.pdf)
- [Earlier A/B/C/D alignment figure](../application-alignment-20261208/comparison.pdf)
- [Prospective protocol](protocol.json), [validation](validation.json), [independent audit](audit.json)
- `source_snapshot/` and protocol hashes freeze numerical sources, including the opt-in subclass and runner. `analysis_snapshot/` and `analysis-manifest.json` preserve analysis/tests/report sources. Every case has raw summary/decisions/communication/trajectory plus independently replayed `physics-audit.npz` and `waiting-errors.npz`.

The figure labels full-observed margins as unequal-exposure comparisons for partial runs and explicitly annotates all three negative blocked tilt margins. FOV bars use matched prefix duration. The report lists exact violation sample counts/times and nominal solve timing limits. These artifacts are local; paper/site/viewer/defaults were not changed or published.
