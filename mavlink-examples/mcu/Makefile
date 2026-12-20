# Build the examples on a PC.  MAVLINK_DIR: c_library_v2 checked out at d1beb068
# (the same message definitions PX4 v1.17.0 is built from).
#
#   git clone https://github.com/mavlink/c_library_v2 && git -C c_library_v2 checkout d1beb068
#   make MAVLINK_DIR=c_library_v2
MAVLINK_DIR ?= c_library_v2
CFLAGS ?= -O2 -g -Wall -Wextra -Wno-address-of-packed-member -Wno-missing-field-initializers
CPPFLAGS += -I. -I$(MAVLINK_DIR)

all: hello_component component test_component

hello_component: beginner/hello_component.c port_posix.c port.h
	$(CC) $(CPPFLAGS) $(CFLAGS) -o $@ beginner/hello_component.c port_posix.c

component: component.c port_posix.c component.h port.h
	$(CC) $(CPPFLAGS) $(CFLAGS) -o $@ component.c port_posix.c -lm

test_component: test_component.c component.c component.h port.h
	$(CC) $(CPPFLAGS) $(CFLAGS) -o $@ test_component.c component.c -lm

test: test_component
	./test_component

clean:
	rm -f hello_component component test_component

.PHONY: all test clean
