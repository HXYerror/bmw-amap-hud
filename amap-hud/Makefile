CXX ?= g++
CXXFLAGS ?= -std=c++17 -O3 -Wall -Wextra -pthread
LDFLAGS ?= -static -Wl,--whole-archive -lpthread -Wl,--no-whole-archive /usr/lib/x86_64-linux-gnu/libjpeg.a

SRCS := \
	src/amap_hud_daemon.cpp \
	src/amap_vision.cpp \
	src/hud_tracker.cpp \
	src/hud_renderer.cpp \
	src/cluster_render_ipc.cpp

OUT_BIN ?= ../store-packages/xu-amap-hud/files/xu-amap-hud-daemon

.PHONY: all clean strip

all: $(OUT_BIN)

$(OUT_BIN): $(SRCS) src/amap_vision.h src/hud_tracker.h src/hud_renderer.h src/cluster_render_ipc.h
	@mkdir -p $(dir $(OUT_BIN))
	$(CXX) $(CXXFLAGS) $(SRCS) -o $(OUT_BIN) $(LDFLAGS)

strip: $(OUT_BIN)
	strip $(OUT_BIN) 2>/dev/null || true

clean:
	rm -f *.o
