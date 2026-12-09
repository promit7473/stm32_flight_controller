# Contributing

Thanks for your interest in this flight controller. Code, hardware, docs and
flight reports are all welcome.

## Ways to contribute

- **Features and fixes:** for example return-to-home, failsafes, a PlatformIO
  build, or fixes for the findings in
  [docs/flight-control-theory.md](docs/flight-control-theory.md#findings).
- **Hardware:** review or build the Rev A carrier PCB in `hardware/`.
- **Documentation:** corrections, clearer build steps, translations.
- **Your build:** photos, videos and flight logs from your own aircraft.

## Pull requests

1. Fork the repository and create a branch from `main`.
2. Keep each pull request focused on one change.
3. For firmware changes, say:
   - which board and core you built with, and the flash and RAM usage;
   - whether the change affects flight behaviour, and how you tested it
     (bench with props off, tethered, or free flight);
   - that the loop still stays within its 4000 µs budget.
4. Keep the existing Arduino (libmaple) build working. Other build systems,
   such as PlatformIO, should sit alongside it, not replace it.

Changes that alter flight behaviour, such as gains, filters or mixer logic,
should ideally sit behind a `config.h` option so builders can choose.

## Sharing photos and videos of your build

1. Put images in `media/community/<your-github-username>/`. Keep each image
   under about 1 MB, and prefer JPEG or WebP.
2. For video, upload it to YouTube or similar and link it, or drag an MP4 into
   the pull request description so GitHub hosts it. Please don't commit large
   video files to the repository.
3. Add a short note: frame, motors, props, battery, and any firmware changes.

By submitting media you confirm it's yours, and that it can be shared under
this repository's license.

## Safety

Never test armed firmware with propellers on, except during a planned flight
in a safe, legal location.
