CC      = gcc
CFLAGS  = -std=c99 -O2 -Wall -Wextra -Iinclude
LDFLAGS = -lm
BUILD   = build

SRC_DIR = src
INC_DIR = include
TST_DIR = tests
EXM_DIR = examples

SRCS = $(SRC_DIR)/vr_stereo.c $(SRC_DIR)/ar_tracking.c $(SRC_DIR)/spatial_map.c \
       $(SRC_DIR)/gesture_input.c $(SRC_DIR)/webxr_model.c $(SRC_DIR)/slam_core.c
OBJS = $(SRCS:$(SRC_DIR)/%.c=$(BUILD)/%.o)

.PHONY: all test clean

all: $(BUILD)/libxr.a

$(BUILD):
	mkdir -p "$(BUILD)"

$(BUILD)/libxr.a: $(OBJS) | $(BUILD)
	ar rcs $@ $^

$(BUILD)/%.o: $(SRC_DIR)/%.c $(INC_DIR)/%.h | $(BUILD)
	$(CC) $(CFLAGS) -c $< -o $@

# Test runner
TEST_EXE = $(BUILD)/test_xr.exe

test: $(TEST_EXE)
	./$(TEST_EXE)

$(TEST_EXE): $(TST_DIR)/test_xr.c $(OBJS) | $(BUILD)
	$(CC) $(CFLAGS) -I$(INC_DIR) $< $(OBJS) -o $@ $(LDFLAGS)

clean:
	rm -rf "$(BUILD)"
