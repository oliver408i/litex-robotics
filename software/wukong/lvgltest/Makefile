# LVGL demos for the Wukong framebuffer SoC. Build inside the openXC7 container:
#   ./run.sh 'cd /work/lvgltest && make -j$(nproc)'
# Produces out_dau$(DAU)_flip$(FLIP)/lvgl_{benchmark,music,widgets}.elf; load one with
#   tools/jtag_run.sh builds/lvgltest/out_dau1_flip1/lvgl_music.elf
# LVGL comes from the fpga-mcu repo's submodule (mounted read-only by run.sh).
# LVGL FPS / memory overlays are on by default (the benchmark needs the perf
# monitor to measure); make HUD=0 turns them off.
BUILD_DIR?=/work/vexii_fb600c
include $(BUILD_DIR)/software/include/generated/variables.mak
include $(SOC_DIRECTORY)/software/common.mak

LVGL_DIR   := /workspace/vscode-linux/fpga-mcu/software/lvgl
# Build flavours (each gets its own object/output dir, out_dau$(DAU)_flip$(FLIP)/):
#   DAU=1  route LVGL's XRGB8888 blends to the DAU blitter (needs a DAU bitstream)
#   FLIP=1 two framebuffers + page flip at vsync (needs wrapper fix #17a)
#   OVL=1  HUD on the hardware overlay layer (needs wrapper fix #18)
DAU  ?= 0
FLIP ?= 0
OVL  ?= 0
OUT        := out_dau$(DAU)_flip$(FLIP)$(if $(filter 1,$(OVL)),_ovl,)
LVGL_BUILD := $(OUT)/lvgl
DEMOS      := benchmark music widgets

LVGL_SRCS := $(shell find $(LVGL_DIR)/src $(LVGL_DIR)/demos/benchmark $(LVGL_DIR)/demos/music \
               $(LVGL_DIR)/demos/widgets -name '*.c' \
               -not -path '*/drivers/*' -not -path '*/vg_lite_tvg/*' -not -path '*/vg_lite_driver/*') \
             $(LVGL_DIR)/demos/lv_demos.c
LVGL_OBJS := $(patsubst $(LVGL_DIR)/%.c,$(LVGL_BUILD)/%.o,$(LVGL_SRCS))

CFLAGS += -I$(LVGL_DIR) -I$(LVGL_DIR)/src -I. -DLV_CONF_INCLUDE_SIMPLE
CFLAGS += -Wno-strict-prototypes -Wno-old-style-definition -Wno-missing-prototypes
CFLAGS += -ffunction-sections -fdata-sections
HUD ?= 1
CFLAGS += $(XCFLAGS)
ifeq ($(HUD),1)
CFLAGS += -DLVGLTEST_HUD
endif
ifeq ($(DAU),1)
CFLAGS += -DLVGLTEST_DAU
ifeq ($(DAU_STATS),1)
CFLAGS += -DDAU_STATS
endif
EXTRA_OBJS := $(OUT)/dau_lvgl.o
endif
ifeq ($(FLIP),1)
CFLAGS += -DLVGLTEST_FLIP
endif
ifeq ($(OVL),1)
CFLAGS += -DLVGLTEST_OVERLAY
endif
# LVGL is the hot path: -O2 overrides common.mak's -Os.
LVGL_CFLAGS = $(CFLAGS) -O2

all: $(DEMOS:%=$(OUT)/lvgl_%.bin)

%.bin: %.elf
	$(OBJCOPY) -O binary $< $@

vpath %.a $(PACKAGES:%=../%)

$(OUT)/main_%.o: main.c lv_conf.h
	@mkdir -p $(@D)
	$(CC) -c $(CFLAGS) -O2 -DDEMO_$(shell echo $* | tr a-z A-Z) -o $@ $<

$(OUT)/dau_lvgl.o: dau_lvgl.c lv_blend_dau.h lv_conf.h
	@mkdir -p $(@D)
	$(CC) -c $(LVGL_CFLAGS) -o $@ $<

$(OUT)/lvgl_%.elf: crt0.o $(OUT)/main_%.o $(EXTRA_OBJS) $(LVGL_OBJS) linker.ld
	$(CC) $(LDFLAGS) -T linker.ld -N -o $@ crt0.o $(OUT)/main_$*.o $(EXTRA_OBJS) $(LVGL_OBJS) \
		$(PACKAGES:%=-L$(BUILD_DIR)/software/%) \
		-Wl,--gc-sections -Wl,-u,printf -Wl,-Map,$@.map \
		$(LIBS:lib%=-l%)

$(LVGL_BUILD)/%.o: $(LVGL_DIR)/%.c lv_conf.h lv_blend_dau.h
	@mkdir -p $(@D)
	@$(CC) -c $(LVGL_CFLAGS) -o $@ $<

VPATH = $(BIOS_DIRECTORY):$(BIOS_DIRECTORY)/cmds:$(CPU_DIRECTORY)
%.o: %.S
	$(assemble)

clean:
	$(RM) -r out_dau* lvgl_build *.o *.elf *.bin *.map

.PHONY: all clean
.SECONDARY:
