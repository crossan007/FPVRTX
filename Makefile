CC      ?= gcc
CFLAGS  ?= -O3 -march=native -ffast-math
CFLAGS  += -pthread -Wall -Wextra -Wno-format-truncation
LDLIBS  = -lm -l:libhackrf.so.0

all: fpvrx

fpvrx: fpvrx.c font.h
	$(CC) $(CFLAGS) -o $@ fpvrx.c $(LDLIBS)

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
	rm -f fpvrx

.PHONY: all fonts test test-ref clean
