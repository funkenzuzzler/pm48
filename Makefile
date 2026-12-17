# pm48 - command-line EPROMmer for the MQP Pin-Master 48
CC      ?= cc
CFLAGS  ?= -O2 -g -Wall -Wextra -std=gnu99
CFLAGS  += $(shell pkg-config --cflags libusb-1.0)
LDLIBS   = $(shell pkg-config --libs libusb-1.0)

LIBPD   = libpd/pd.o

OBJS    = pm48.o link.o proto.o ihex.o jed.o pld.o xsvf.o

all: pm48

pm48: $(OBJS) $(LIBPD)
	$(CC) $(CFLAGS) -o $@ $(OBJS) $(LIBPD) $(LDLIBS)

$(LIBPD): libpd/pd.c libpd/pd.h
	$(MAKE) -C libpd pd.o

%.o: %.c
	$(CC) $(CFLAGS) -c -o $@ $<

# unit tests that need no hardware: escaping, checksum, Intel HEX
check: pm48 test_wire test_jed test_xsvf
	./pm48 -v --list 27C64 | grep -q 'pd4r 28'
	./pm48 --info --device AT24C01A-S | grep -q 'pd4r 48'
	./pm48 --list | wc -l | grep -q 10493
	./test_wire
	./test_jed
	./test_xsvf
	@echo "pm48 checks passed"

test_wire: test_wire.c ihex.o
	$(CC) $(CFLAGS) -o $@ test_wire.c ihex.o

test_jed: test_jed.c jed.o
	$(CC) $(CFLAGS) -o $@ test_jed.c jed.o

test_xsvf: test_xsvf.c xsvf.o
	$(CC) $(CFLAGS) -o $@ test_xsvf.c xsvf.o

clean:
	rm -f pm48 test_wire test_jed *.o libpd/*.o libpd/pdlook

.PHONY: all check clean
