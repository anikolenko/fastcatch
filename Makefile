CXX        ?= g++
CXXFLAGS   ?= -O3 -march=native -ffast-math -std=c++17 -Wall -Wextra
SDL_CFLAGS := $(shell sdl2-config --cflags)
SDL_LIBS   := $(shell sdl2-config --libs)

SDK_DIR    ?= ./SVBCameraSDK
SDK_INC    := -I$(SDK_DIR)/include
SDK_LIB    := $(SDK_DIR)/lib/x64/libSVBCameraSDK.so
USB_LIB    := /lib/x86_64-linux-gnu/libusb-1.0.so
LDFLAGS    := -lpthread -Wl,-rpath,'$$ORIGIN/SVBCameraSDK/lib/x64'

TARGET     := FastCatch
SRCS       := fastcatch.cpp svbony_backend.cpp
OBJS       := $(SRCS:.cpp=.o)

.PHONY: all clean

all: $(TARGET)

$(TARGET): $(OBJS)
	$(CXX) $(CXXFLAGS) $(OBJS) $(SDK_LIB) $(USB_LIB) -o $@ $(SDL_LIBS) $(LDFLAGS)

%.o: %.cpp camera_backend.h svbony_backend.h font10x16.h
	$(CXX) $(CXXFLAGS) -I. $(SDK_INC) $(SDL_CFLAGS) -c $< -o $@

clean:
	rm -f $(OBJS) $(TARGET)