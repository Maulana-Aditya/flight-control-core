CC = gcc
CFLAGS = -Iinclude -std=c11 -Wall -Wextra -Werror -pedantic -O2

SRC = src/pid_controller.c src/attitude_estimator.c
TEST_SRC = tests/test_all.c

.PHONY: test clean

test: $(SRC) $(TEST_SRC)
	$(CC) $(CFLAGS) -o build_test $(SRC) $(TEST_SRC) -lm
	./build_test

clean:
	rm -f build_test