# libhackrf (vendored)

`hackrf.c` and `hackrf.h` are libhackrf from HackRF release
[v2026.01.3](https://github.com/greatscottgadgets/hackrf/tree/v2026.01.3/host/libhackrf/src)
(`host/libhackrf/src/`), BSD-3-Clause (the licence is at the top of each file).

Upstream SHA-256:

```
1072e0cfdb84f0b3676e0948d07a820d3c5299ac50525b92ad64308e75e09a4b  hackrf.c
b096a5163ee74900c819c10295805149a9502e26392b22dac665ac9b03176814  hackrf.h
```

One change: `TRANSFER_COUNT` and `TRANSFER_BUFFER_SIZE` are wrapped in `#ifndef`, so the build can
set them. Upstream fixes them at 4 x 256 KiB; each USB transfer is 6.55 ms of samples at 20 MS/s,
and fpvrx can't start on a sample before its transfer completes. The Makefile sets one transfer to
one fpvrx block (`BLK_LOG2`, default 2^14 samples = 32 KiB, 0.82 ms) and enough of them to keep
~1 MiB in flight, as upstream does.

To update: replace both files with a newer release's, put the `#ifndef`s back, and update the
version in the Makefile's `LIBRARY_VERSION`.
