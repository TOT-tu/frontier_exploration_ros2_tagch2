# TAG_CH2 thesis development provenance

This repository is an independent development copy of
[`mertgulerx/frontier-exploration-ros2`](https://github.com/mertgulerx/frontier-exploration-ros2).
It is used for master's-thesis integration work and is intentionally kept
separate from the original benchmark checkout.

## Audited baseline

- Original project: `frontier-exploration-ros2` by `mertgulerx`.
- Benchmark submodule source commit:
  `1992202ecbd464828bf6246c4c8128a799530795`.
- Local independent import commit:
  `575296bccc84bd741548bb2d92fa227d22fee75b`.
- Development branch: `tag-ch2-dev`.
- Audited benchmark image:
  `autonomous-exploration-benchmark:jazzy-harmonic`.
- Audited image ID:
  `sha256:8a4fb7bc31bc7ea81893e34e5d979acd02bf8f220ed95f17c56500242c2a1e59`.

The local import commit is a snapshot marker created for this independent
repository. It is not represented as an upstream author commit and does not
reproduce the upstream Git history.

## Separation from the benchmark

The source benchmark remains at
`/home/robot/autonomous-exploration-demo-benchmark` and is not modified by
development in this repository. Building or editing this copy does not change
the program installed inside the benchmark Docker image unless a separate,
explicit ROS 2 overlay build and launch configuration is used.

## License and attribution

The original Apache-2.0 `LICENSE`, package metadata, maintainer references, and
source copyright notices are retained. Thesis changes must preserve applicable
third-party attribution and must not imply endorsement by the original author.
