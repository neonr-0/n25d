CC=gcc
INCLUDE=-I./headers
CFLAGS= $(INCLUDE)
AR=ar
LDFLAGS=
SOURCES = n25d.c n25dfile.c n25dphysics.c
TARGET=builds/n25d.a
LIB_SOURCES = src/n25d.c src/n25dfile.c src/n25dphysics.c

OBJECTS = $(addprefix src/,$(SOURCES:.c=.o))

all: $(TARGET)

$(TARGET): $(OBJECTS)
	mkdir -p builds
	$(AR) crv $@ $^

#library
libn25d: $(OBJECTS)
	$(AR) crv $@ $^

# Header prerequisites keep stale objects from mixing n25dModel layouts.
src/n25d.o: headers/n25d.h headers/n25dtypes.h headers/byte_order.h
src/n25dfile.o: headers/n25d.h headers/n25dfile.h headers/n25dtypes.h headers/byte_order.h
src/n25dphysics.o: headers/n25d.h headers/n25dtypes.h

src/%.o: src/%.c
	$(CC) $(CFLAGS) -c $< -o $@

#Model editor
#n25dmodeleditor : n25dgl.o kbd.o command.o display.o \
#       insert.o search.o files.o utils.o
#        cc -o edit main.o kbd.o command.o display.o \
#                   insert.o search.o files.o utils.o

n25dgl.o : n25dgl.c $(CFLAGS)
	$(CC) -o n25dgl.o

utils.o : utils.c defs.h
	cc -c utils.c

.PHONY: test test-odr test-all clean

#Tests
test:
	@fails=0; \
	for t in $(filter-out test/odr_%,$(wildcard test/*.c)); do \
		bin=$$(basename $$t .c); \
		wrap=; case $$t in test/test_save_oom.c|test/test_evaluator.c) wrap='-Wl,--wrap=malloc -Wl,--wrap=realloc';; test/test_instance_physics.c) wrap='-Wl,--wrap=malloc -Wl,--wrap=realloc -Wl,--wrap=calloc';; esac; \
		if $(CC) $(CFLAGS) $$wrap -o /tmp/$$bin $$t $(LIB_SOURCES) -lm 2> /tmp/$$bin.err; then \
			if /tmp/$$bin > /tmp/$$bin.out 2> /tmp/$$bin.run.err; then \
				echo "PASS $$bin"; \
			else \
				echo "FAIL $$bin"; cat /tmp/$$bin.out /tmp/$$bin.run.err; fails=1; \
			fi; \
		else \
			echo "COMPILE FAIL $$bin"; cat /tmp/$$bin.err; fails=1; \
		fi; \
	done; \
	exit $$fails

#ODR check: byte_order.h must be includable from many translation units
test-odr:
	$(CC) $(CFLAGS) -c test/odr_a.c -o /tmp/odr_a.o
	$(CC) $(CFLAGS) -c test/odr_b.c -o /tmp/odr_b.o
	$(CC) $(CFLAGS) -o /tmp/odr_link /tmp/odr_a.o /tmp/odr_b.o test/odr_main.c $(LIB_SOURCES) -lm
	/tmp/odr_link

test-all: test test-odr

clean:
	rm -rf $(TARGET) $(OBJECTS)
