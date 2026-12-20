# Host test: compiles the firmware's REAL pid.c / control.c / fault.c with the PC's gcc.
CC      = gcc
CFLAGS  = -std=c11 -O2 -Wall -Wextra -I../src
SRCS    = test_pid.c motor_model.c ../src/pid.c ../src/control.c ../src/fault.c

test_pid: $(SRCS) motor_model.h ../src/config.h ../src/pid.h ../src/control.h ../src/fault.h ../src/sensor_scale.h
	$(CC) $(CFLAGS) $(SRCS) -lm -o $@

run: test_pid
	./test_pid ../results

clean:
	rm -f test_pid

.PHONY: run clean
