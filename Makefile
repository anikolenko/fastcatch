CXX      ?= g++
CXXFLAGS ?= -O3 -march=native -ffast-math -std=c++17 -Wall -Wextra
INCLUDES  = -I. $(shell sdl2-config --cflags)
DEFINES   = -D_REENTRANT
DEPFLAGS  = -MMD -MP

# MJPEG compression for AVI (needs libjpeg-dev). Disable: make clean && make MJPEG=0
MJPEG     ?= 1
ifeq ($(MJPEG),1)
DEFINES  += -DFASTCATCH_MJPEG
JPEG_LIB ?= -ljpeg
endif

# Camera SDKs, both enabled by default. Build without one of them:
#   make clean && make SVB=0      (no Svbony SDK)
#   make clean && make ZWO=0      (no ZWO SDK)
SVB       ?= 1
ZWO       ?= 1
ifneq ($(SVB),1)
ifneq ($(ZWO),1)
$(error Nothing to build: enable SVB=1 or ZWO=1)
endif
endif

SVB_LIB   ?= ./SVBCameraSDK/lib/x64/libSVBCameraSDK.so
ZWO_LIB   ?= -lASICamera2
USB_LIB   ?= /lib/x86_64-linux-gnu/libusb-1.0.so
SDL_LIBS  ?= $(shell sdl2-config --libs)

LDFLAGS    = -lpthread

TARGET     = FastCatch
SRCS       = fastcatch.cpp meteor_detector.cpp platform.cpp
CAM_LIBS   =

ifeq ($(SVB),1)
SRCS      += svbony_backend.cpp
INCLUDES  += -I./SVBCameraSDK/include
CAM_LIBS  += $(SVB_LIB)
LDFLAGS   += -Wl,-rpath,'$$ORIGIN/SVBCameraSDK/lib/x64'
else
DEFINES   += -DFASTCATCH_NO_SVB
endif

ifeq ($(ZWO),1)
SRCS      += zwo_backend.cpp
INCLUDES  += -I/usr/include/libasi
CAM_LIBS  += $(ZWO_LIB)
else
DEFINES   += -DFASTCATCH_NO_ZWO
endif

OBJS       = $(SRCS:.cpp=.o)
# Everything any configuration can produce, for "make clean".
ALL_OBJS   = fastcatch.o meteor_detector.o platform.o svbony_backend.o zwo_backend.o

.PHONY: all clean

all: $(TARGET)

$(TARGET): $(OBJS)
	$(CXX) $(CXXFLAGS) $(OBJS) $(CAM_LIBS) $(USB_LIB) $(SDL_LIBS) $(JPEG_LIB) $(LDFLAGS) -o $@

%.o: %.cpp
	$(CXX) $(CXXFLAGS) $(INCLUDES) $(DEFINES) $(DEPFLAGS) -c $< -o $@

clean:
	rm -f $(ALL_OBJS) $(ALL_OBJS:.o=.d) $(TARGET)

-include $(OBJS:.o=.d)