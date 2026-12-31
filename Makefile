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
# FLI cameras (libfli) are off by default: make clean && make FLI=1
FLI       ?= 0
# IDS uEye cameras, off by default (needs IDS Software Suite): make IDS=1
IDS       ?= 0
ifneq ($(SVB),1)
ifneq ($(ZWO),1)
ifneq ($(FLI),1)
ifneq ($(IDS),1)
$(error Nothing to build: enable SVB=1, ZWO=1, FLI=1 or IDS=1)
endif
endif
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

ifeq ($(FLI),1)
SRCS      += fli_backend.cpp
DEFINES   += -DFASTCATCH_FLI
# libfli is built from source: FLI_DIR is the "libfli" folder of indi-3rdparty.
FLI_DIR   ?= ./libfli
FLI_C      = libfli.c libfli-camera.c libfli-camera-parport.c libfli-camera-usb.c \
             libfli-filter-focuser.c libfli-mem.c libfli-raw.c unix/libfli-usb.c \
             unix/libfli-debug.c unix/libfli-serial.c unix/libfli-sys.c \
             unix/libusb/libfli-usb-sys.c unix/linux/libfli-parport.c
FLI_OBJS   = $(addprefix fli_obj/,$(FLI_C:.c=.o))
FLI_CFLAGS = -O2 -w -D__LIBUSB__ -Ifli_compat -I$(FLI_DIR) -I$(FLI_DIR)/unix \
             -I$(FLI_DIR)/unix/linux $(shell pkg-config --cflags libusb-1.0)
INCLUDES  += -I$(FLI_DIR)
CAM_LIBS  += -lm
endif

ifeq ($(IDS),1)
SRCS      += ids_backend.cpp
DEFINES   += -DFASTCATCH_IDS
# The Software Suite installs ueye.h and the library system-wide.
IDS_LIB   ?= $(if $(wildcard /usr/lib/libueye_api64.so),-lueye_api64,-lueye_api)
CAM_LIBS  += $(IDS_LIB)
endif

OBJS       = $(SRCS:.cpp=.o)
# Everything any configuration can produce, for "make clean".
ALL_OBJS   = fastcatch.o meteor_detector.o platform.o svbony_backend.o zwo_backend.o fli_backend.o ids_backend.o

.PHONY: all clean

all: $(TARGET)

$(TARGET): $(OBJS) $(FLI_OBJS)
	$(CXX) $(CXXFLAGS) $(OBJS) $(FLI_OBJS) $(CAM_LIBS) $(USB_LIB) $(SDL_LIBS) $(JPEG_LIB) $(LDFLAGS) -o $@

fli_obj/%.o: $(FLI_DIR)/%.c
	@mkdir -p $(dir $@)
	$(CC) $(FLI_CFLAGS) -c $< -o $@

%.o: %.cpp
	$(CXX) $(CXXFLAGS) $(INCLUDES) $(DEFINES) $(DEPFLAGS) -c $< -o $@

clean:
	rm -f $(ALL_OBJS) $(ALL_OBJS:.o=.d) $(TARGET)
	rm -rf fli_obj

-include $(OBJS:.o=.d)