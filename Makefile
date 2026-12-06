CC      ?= gcc
CFLAGS  ?= -O3 -march=native -ffast-math
CFLAGS  += -pthread -Wall -Wextra -Wno-format-truncation
LDLIBS  = -lm -l:libhackrf.so.0 -lwayland-client -lwayland-egl -lEGL -lGLESv2 -lxkbcommon

# Wayland protocols for the native window (display.c): client code generated into wl/
WLP     ?= /usr/share/wayland-protocols
PROTOS  = stable/xdg-shell/xdg-shell.xml stable/viewporter/viewporter.xml \
          stable/presentation-time/presentation-time.xml staging/tearing-control/tearing-control-v1.xml \
          unstable/xdg-decoration/xdg-decoration-unstable-v1.xml unstable/idle-inhibit/idle-inhibit-unstable-v1.xml
WL_H    = $(patsubst %.xml,wl/%-client-protocol.h,$(notdir $(PROTOS)))
WL_C    = $(patsubst %.xml,wl/%-protocol.c,$(notdir $(PROTOS)))
vpath %.xml $(addprefix $(WLP)/,$(dir $(PROTOS)))

all: fpvrx

fpvrx: fpvrx.c display.c display.h font.h $(WL_H) $(WL_C)
	$(CC) $(CFLAGS) -o $@ fpvrx.c display.c $(WL_C) $(LDLIBS)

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
	rm -rf fpvrx wl

.PHONY: all fonts test test-ref clean
