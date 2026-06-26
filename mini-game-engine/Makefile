CC      = gcc
CFLAGS  = -std=c99 -Wall -Wextra -O2
LDFLAGS = -lm

SRCDIR  = src
INCDIR  = include
EXAMDIR = examples
DEMODIR = demos
BUILDDIR = build

SRCS    = $(wildcard $(SRCDIR)/*.c)
OBJS    = $(patsubst $(SRCDIR)/%.c,$(BUILDDIR)/%.o,$(SRCS))
EXAMPLES = $(patsubst $(EXAMDIR)/%.c,$(BUILDDIR)/example_%,$(wildcard $(EXAMDIR)/*.c))
DEMOS    = $(patsubst $(DEMODIR)/%.c,$(BUILDDIR)/demo_%,$(wildcard $(DEMODIR)/*.c))

.PHONY: all examples demos test clean dirs

all: dirs examples demos

dirs:
	@if not exist "$(BUILDDIR)" mkdir "$(BUILDDIR)"

examples: dirs $(EXAMPLES)

demos: dirs $(DEMOS)

$(BUILDDIR)/%.o: $(SRCDIR)/%.c
	$(CC) $(CFLAGS) -I$(INCDIR) -c $< -o $@

$(BUILDDIR)/example_%: $(EXAMDIR)/%.c $(OBJS)
	$(CC) $(CFLAGS) -I$(INCDIR) $< $(OBJS) -o $@ $(LDFLAGS)

$(BUILDDIR)/demo_%: $(DEMODIR)/%.c $(OBJS)
	$(CC) $(CFLAGS) -I$(INCDIR) $< $(OBJS) -o $@ $(LDFLAGS)

TEST_OBJS = $(BUILDDIR)/ecs_core.o $(BUILDDIR)/game_loop.o \
            $(BUILDDIR)/scene_graph.o $(BUILDDIR)/audio_system.o

test: $(TEST_OBJS) $(BUILDDIR)/test_ge.exe
	./$(BUILDDIR)/test_ge.exe

$(TEST_OBJS): $(BUILDDIR)/%.o: $(SRCDIR)/%.c
	@mkdir -p $(BUILDDIR)
	$(CC) $(CFLAGS) -I$(INCDIR) -c $< -o $@ $(LDFLAGS)

$(BUILDDIR)/test_ge.exe: tests/test_ge.c $(TEST_OBJS)
	@mkdir -p $(BUILDDIR)
	$(CC) $(CFLAGS) -I$(INCDIR) $< $(TEST_OBJS) -o $@ $(LDFLAGS)

clean:
	@if exist "$(BUILDDIR)" rmdir /s /q "$(BUILDDIR)"
