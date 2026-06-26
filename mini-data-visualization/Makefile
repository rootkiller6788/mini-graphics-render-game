CC      = gcc
CFLAGS  = -std=c99 -Wall -Wextra -O2 -Iinclude -Isrc
LDFLAGS = -lm

SRCDIR  = src
EXDIR   = examples
OBJ = $(SRCDIR)/chart_engine.o $(SRCDIR)/data_join.o $(SRCDIR)/svg_builder.o \
      $(SRCDIR)/canvas_2d.o $(SRCDIR)/color_scales.o $(SRCDIR)/force_layout.o \
      $(SRCDIR)/geo_projection.o $(SRCDIR)/heatmap_color.o $(SRCDIR)/treemap_layout.o
ALLSRC = $(wildcard $(SRCDIR)/*.c)
EXAMPLES = example_bar_chart example_line_chart example_scatter_plot
DEMOS = demo_dashboard demo_interactive
TARGETS = $(EXAMPLES) $(DEMOS)

.PHONY: all clean examples demos test

all: $(TARGETS)

examples: $(EXAMPLES)
demos: $(DEMOS)

%.o: $(SRCDIR)/%.c
	$(CC) $(CFLAGS) -c $< -o $@

example_bar_chart: $(EXDIR)/example_bar_chart.c $(OBJ)
	$(CC) $(CFLAGS) $^ -o $@ $(LDFLAGS)

example_line_chart: $(EXDIR)/example_line_chart.c $(OBJ)
	$(CC) $(CFLAGS) $^ -o $@ $(LDFLAGS)

example_scatter_plot: $(EXDIR)/example_scatter_plot.c $(OBJ)
	$(CC) $(CFLAGS) $^ -o $@ $(LDFLAGS)

demo_dashboard: $(EXDIR)/demo_dashboard.c $(OBJ)
	$(CC) $(CFLAGS) $^ -o $@ $(LDFLAGS)

demo_interactive: $(EXDIR)/demo_interactive.c $(OBJ)
	$(CC) $(CFLAGS) $^ -o $@ $(LDFLAGS)

TEST_EXE = test_dv.exe

test: $(TEST_EXE)
	./$(TEST_EXE)

$(TEST_EXE): tests/test_dv.c $(OBJ)
	$(CC) $(CFLAGS) $^ -o $@ $(LDFLAGS)

clean:
	rm -f *.o *.exe $(SRCDIR)/*.o $(EXDIR)/*.svg demos/*.ppm 2>/dev/null
