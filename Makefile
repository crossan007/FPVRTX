CC      ?= gcc
CFLAGS  ?= -O3 -march=native -ffast-math
CFLAGS  += -pthread -Wall -Wextra -Wno-format-truncation
LDLIBS  = -lm $(shell pkg-config --libs libusb-1.0) -lwayland-client -lwayland-egl -lEGL -lGLESv2 -lxkbcommon

# Samples per block = per USB transfer: 2^BLK_LOG2. A block is the unit the receiver works in,
# so it sets the latency: 2^17 (stock libhackrf's 256 KiB transfers, 6.55 ms) to 2^14 (32 KiB,
# 0.82 ms) cut a picture row's wait from ~9 to ~1.7 ms (2^15: ~2.9). The firmware sends 16 KiB at
# a time, so 2^13 is the floor. libhackrf is built in (libhackrf/) because
# its transfer size is fixed when it is compiled; TRANSFER_COUNT keeps ~1 MiB (26 ms) in flight.
BLK_LOG2 ?= 14
XFER    = $(shell echo $$((2 << $(BLK_LOG2))))
XFERS   = $(shell echo $$(((1 << 20) / (2 << $(BLK_LOG2)))))

# Wayland protocols for the native window (display.c): client code generated into wl/
WLP     ?= /usr/share/wayland-protocols
PROTOS  = stable/xdg-shell/xdg-shell.xml stable/viewporter/viewporter.xml \
          stable/presentation-time/presentation-time.xml staging/tearing-control/tearing-control-v1.xml \
          unstable/xdg-decoration/xdg-decoration-unstable-v1.xml unstable/idle-inhibit/idle-inhibit-unstable-v1.xml
WL_H    = $(patsubst %.xml,wl/%-client-protocol.h,$(notdir $(PROTOS)))
WL_C    = $(patsubst %.xml,wl/%-protocol.c,$(notdir $(PROTOS)))
vpath %.xml $(addprefix $(WLP)/,$(dir $(PROTOS)))

all: fpvrx

fpvrx: fpvrx.c display.c display.h font.h libhackrf/hackrf.h libhackrf/hackrf.o .blk $(WL_H) $(WL_C)
	$(CC) $(CFLAGS) -Ilibhackrf -DBLK_LOG2=$(BLK_LOG2) -o $@ fpvrx.c display.c $(WL_C) libhackrf/hackrf.o $(LDLIBS)

# upstream code: its own flags (no -ffast-math, no extra warnings)
libhackrf/hackrf.o: libhackrf/hackrf.c libhackrf/hackrf.h .blk
	$(CC) -O2 -pthread $(shell pkg-config --cflags libusb-1.0) -DTRANSFER_BUFFER_SIZE=$(XFER) \
	    -DTRANSFER_COUNT=$(XFERS) -DLIBRARY_VERSION='"2026.01.3"' -DLIBRARY_RELEASE='"2026.01.3-fpvrx"' -c -o $@ $<

# remembers BLK_LOG2, so changing it rebuilds
.blk: FORCE
	@echo $(BLK_LOG2) | cmp -s - $@ || echo $(BLK_LOG2) > $@

wl/%-client-protocol.h: %.xml
	@mkdir -p wl
	wayland-scanner client-header $< $@

wl/%-protocol.c: %.xml
	@mkdir -p wl
	wayland-scanner private-code $< $@

# font.h is committed; regenerate it only on request (needs Pillow and DejaVu Sans Mono)
fonts:
	python3 -I gen_font.py > font.h.tmp && mv font.h.tmp font.h

# offline regression tests (no HackRF or drone needed); see tests/run.py
test: fpvrx
	python3 -I tests/run.py $(if $(K),-k "$(K)")

# accept the current decoded pictures as the new reference
test-ref: fpvrx
	python3 -I tests/run.py --update-ref -k "$(K)"

clean:
	rm -rf fpvrx wl libhackrf/hackrf.o .blk

.PHONY: all fonts test test-ref clean FORCE
