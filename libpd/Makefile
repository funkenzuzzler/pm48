# libpd -- MQP Pinmaster device-database lookup library + demo CLI
CC      ?= cc
CFLAGS  ?= -O2 -Wall -Wextra -std=c99
PD_DIR  ?= ../../firmware-pm48/pdwin_extract
DOS_DIR ?= ../../msdos/DISK1

all: pdlook

libpd.a: pd.o
	ar rcs $@ $^

pdlook: pdlook.o pd.o
	$(CC) $(CFLAGS) -o $@ pdlook.o pd.o

%.o: %.c pd.h
	$(CC) $(CFLAGS) -c -o $@ $<

# spot checks against known values (cross-checked with pdconvert.py)
check: pdlook
	./pdlook $(PD_DIR) AT24C01A-S | grep -q 'pd4r 48, pd4x 96'
	./pdlook $(PD_DIR) "GAL16V8" | grep -q 'SET_T'
	./pdlook $(DOS_DIR) TMS2508JL | grep -q 'pd4r 28, pd4x 34'
	@echo "libpd checks passed"

clean:
	rm -f pdlook libpd.a pd.o pdlook.o
