# mini-graphics-api Makefile (C99)
# Builds: 3 examples, 2 demos, and all-at-once targets

CC      = gcc
CFLAGS  = -std=c99 -Wall -Wextra -pedantic -Iinclude
LDFLAGS = -lm

SRC_DIR   = src
INC_DIR   = include
EX_DIR    = examples
DEMO_DIR  = demos

# Source files
SRCS = $(SRC_DIR)/gpu_pipeline.c \
       $(SRC_DIR)/opengl_sim.c \
       $(SRC_DIR)/vulkan_model.c \
       $(SRC_DIR)/texture_mipmap.c \
       $(SRC_DIR)/framebuffer_rt.c

# Examples
EX01 = $(EX_DIR)/01_triangle
EX02 = $(EX_DIR)/02_textured_cube
EX03 = $(EX_DIR)/03_deferred_render

# Demos
DEMO1 = $(DEMO_DIR)/demo_gpu_pipeline
DEMO2 = $(DEMO_DIR)/demo_ogl_vulkan

.PHONY: all examples demos test clean \
        run_example_01 run_example_02 run_example_03 \
        run_demo_pipeline run_demo_ogl_vulkan

all: examples demos

# ---- Examples ----
examples: $(EX01) $(EX02) $(EX03)

$(EX01): $(EX_DIR)/01_triangle.c $(SRC_DIR)/gpu_pipeline.c $(INC_DIR)/gpu_pipeline.h
	$(CC) $(CFLAGS) $(EX_DIR)/01_triangle.c $(SRC_DIR)/gpu_pipeline.c -o $(EX01) $(LDFLAGS)

$(EX02): $(EX_DIR)/02_textured_cube.c $(SRC_DIR)/texture_mipmap.c $(INC_DIR)/texture_mipmap.h
	$(CC) $(CFLAGS) $(EX_DIR)/02_textured_cube.c $(SRC_DIR)/texture_mipmap.c -o $(EX02) $(LDFLAGS)

$(EX03): $(EX_DIR)/03_deferred_render.c $(SRC_DIR)/framebuffer_rt.c $(INC_DIR)/framebuffer_rt.h
	$(CC) $(CFLAGS) $(EX_DIR)/03_deferred_render.c $(SRC_DIR)/framebuffer_rt.c -o $(EX03) $(LDFLAGS)

# ---- Demos ----
demos: $(DEMO1) $(DEMO2)

$(DEMO1): $(DEMO_DIR)/demo_gpu_pipeline.c $(SRC_DIR)/gpu_pipeline.c $(INC_DIR)/gpu_pipeline.h
	$(CC) $(CFLAGS) $(DEMO_DIR)/demo_gpu_pipeline.c $(SRC_DIR)/gpu_pipeline.c -o $(DEMO1) $(LDFLAGS)

$(DEMO2): $(DEMO_DIR)/demo_ogl_vulkan.c $(SRCS)
	$(CC) $(CFLAGS) $(DEMO_DIR)/demo_ogl_vulkan.c $(SRCS) -o $(DEMO2) $(LDFLAGS)

# ---- Run targets ----
run_example_01: $(EX01)
	./$(EX01)

run_example_02: $(EX02)
	./$(EX02)

run_example_03: $(EX03)
	./$(EX03)

run_demo_pipeline: $(DEMO1)
	./$(DEMO1)

run_demo_ogl_vulkan: $(DEMO2)
	./$(DEMO2)

# ---- Test ----
TEST_EXE = bin/test_gapi.exe

test: $(TEST_EXE)
	./$(TEST_EXE)

$(TEST_EXE): tests/test_gapi.c $(SRC_DIR)/gpu_pipeline.c $(SRC_DIR)/texture_mipmap.c $(SRC_DIR)/vulkan_model.c
	@mkdir -p bin
	$(CC) $(CFLAGS) tests/test_gapi.c $(SRC_DIR)/gpu_pipeline.c $(SRC_DIR)/texture_mipmap.c $(SRC_DIR)/vulkan_model.c -o $@ $(LDFLAGS)

# ---- Clean ----
clean:
	$(RM) $(EX01) $(EX02) $(EX03) $(DEMO1) $(DEMO2) $(TEST_EXE)
