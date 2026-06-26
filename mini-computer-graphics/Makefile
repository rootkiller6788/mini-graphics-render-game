CC       = gcc
CFLAGS   = -Wall -Wextra -O2 -I include
LDFLAGS  = -lm
OUTDIR   = bin

SRCS     = $(wildcard src/*.c)
OBJS     = $(SRCS:src/%.c=$(OUTDIR)/%.o)
EXAMPLES = $(wildcard examples/*.c)
EXE      = $(EXAMPLES:examples/%.c=$(OUTDIR)/%)

.PHONY: all examples test test_rasterizer test_raytracer test_viewport test_clipping test_shading clean

all: $(OUTDIR) $(OBJS)

$(OUTDIR):
	mkdir -p $(OUTDIR)

$(OUTDIR)/%.o: src/%.c include/*.h | $(OUTDIR)
	$(CC) $(CFLAGS) -c $< -o $@

examples: $(OUTDIR) $(EXE)

$(OUTDIR)/demo_rasterizer: examples/demo_rasterizer.c $(OUTDIR)/rasterizer.o | $(OUTDIR)
	$(CC) $(CFLAGS) $< $(OUTDIR)/rasterizer.o -o $@ $(LDFLAGS)

$(OUTDIR)/demo_ray_tracer: examples/demo_ray_tracer.c $(OUTDIR)/ray_tracer.o | $(OUTDIR)
	$(CC) $(CFLAGS) $< $(OUTDIR)/ray_tracer.o -o $@ $(LDFLAGS)

$(OUTDIR)/demo_viewport: examples/demo_viewport.c $(OUTDIR)/viewport_proj.o | $(OUTDIR)
	$(CC) $(CFLAGS) $< $(OUTDIR)/viewport_proj.o -o $@ $(LDFLAGS)

# Test targets — separate compilation units to avoid type conflicts
TEST_RAS   = $(OUTDIR)/test_rasterizer.exe
TEST_RT    = $(OUTDIR)/test_raytracer.exe
TEST_VP    = $(OUTDIR)/test_viewport.exe
TEST_CLIP  = $(OUTDIR)/test_clipping.exe
TEST_SH1   = $(OUTDIR)/test_sh_vec3.exe
TEST_SH2   = $(OUTDIR)/test_sh_ops.exe
TEST_SH3   = $(OUTDIR)/test_sh_sm.exe
TEST_SH4   = $(OUTDIR)/test_sh_lt.exe

test: test_rasterizer test_raytracer test_viewport test_clipping test_shading
	@echo "=== All test suites passed ==="

test_rasterizer: $(OUTDIR) $(TEST_RAS)
	./$(TEST_RAS)

test_raytracer: $(OUTDIR) $(TEST_RT)
	./$(TEST_RT)

test_viewport: $(OUTDIR) $(TEST_VP)
	./$(TEST_VP)

test_clipping: $(OUTDIR) $(TEST_CLIP)
	./$(TEST_CLIP)

test_shading: $(TEST_SH1) $(TEST_SH2) $(TEST_SH4)
	./$(TEST_SH1)
	./$(TEST_SH2)
	./$(TEST_SH4)

$(TEST_RAS): tests/test_rasterizer.c $(OUTDIR)/rasterizer.o
	$(CC) $(CFLAGS) $^ -o $@ $(LDFLAGS)

$(TEST_RT): tests/test_raytracer.c $(OUTDIR)/ray_tracer.o $(OUTDIR)/bvh_accel.o $(OUTDIR)/mesh_processing.o
	$(CC) $(CFLAGS) $^ -o $@ $(LDFLAGS)

$(TEST_VP): tests/test_viewport.c $(OUTDIR)/viewport_proj.o
	$(CC) $(CFLAGS) $^ -o $@ $(LDFLAGS)

$(TEST_CLIP): tests/test_clipping.c $(OUTDIR)/clipping.o
	$(CC) $(CFLAGS) $^ -o $@ $(LDFLAGS)

$(TEST_SH1): tests/test_sh_vec3.c $(OUTDIR)/shading_light.o
	$(CC) $(CFLAGS) $^ -o $@ $(LDFLAGS)

$(TEST_SH2): tests/test_sh_ops.c $(OUTDIR)/shading_light.o
	$(CC) $(CFLAGS) $^ -o $@ $(LDFLAGS)

$(TEST_SH3): tests/test_sh_sm.c $(OUTDIR)/shading_light.o
	$(CC) $(CFLAGS) $^ -o $@ $(LDFLAGS)

$(TEST_SH4): tests/test_sh_lt.c $(OUTDIR)/shading_light.o
	$(CC) $(CFLAGS) $^ -o $@ $(LDFLAGS)

clean:
	rm -rf $(OUTDIR)
