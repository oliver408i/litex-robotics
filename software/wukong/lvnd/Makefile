# LVGL on the Orange Pi RV2, displaying on the Wukong over the network (netdisp, UDP 5000).
# Cross-compiled on the PC (the RV2's SoC overheats under sustained compile load):
#   taskset -c 4-11 make -j8     -> lvnd        (RVV blends, 4 draw threads); scp to the RV2
#   make NO_RVV=1                -> lvnd_nornv  (plain C blends, for comparison)
# Sysroot = the RV2's own headers + glibc (~/opt/openxc7-build/rv2-sysroot, copied from it);
# rv2-sysroot/extra/libatomic_asneeded.a is an empty stand-in for GCC 16's default
# -latomic_asneeded (RV64GCV has native atomics).
LVGL := /workspace/vscode-linux/fpga-mcu/software/lvgl
SYS  := $(HOME)/opt/openxc7-build/rv2-sysroot
CC   := riscv64-linux-gnu-gcc
XF   := --sysroot=$(SYS) -isystem $(SYS)/usr/include/riscv64-linux-gnu -B$(SYS)/usr/lib/riscv64-linux-gnu \
        -L$(SYS)/usr/lib/riscv64-linux-gnu -L$(SYS)/extra
SRCS := $(shell find $(LVGL)/src $(LVGL)/demos/benchmark $(LVGL)/demos/widgets $(LVGL)/demos/music \
          -name '*.c' -not -path '*/drivers/*' -not -path '*/vg_lite_*' -not -path '*/nema_gfx/*' \
          -not -path '*/dma2d/*' -not -path '*/nxp/*' -not -path '*/renesas/*' -not -path '*/espressif/*' \
          -not -path '*/eve/*' -not -path '*/opengles/*' -not -path '*/sdl/*' -not -path '*/nanovg/*') \
        $(LVGL)/src/drivers/evdev/lv_evdev.c $(LVGL)/demos/lv_demos.c main.c
OBJDIR := obj$(if $(NO_RVV),_nornv,)
OBJS := $(patsubst $(LVGL)/%.c,$(OBJDIR)/lvgl/%.o,$(filter $(LVGL)/%,$(SRCS))) $(OBJDIR)/main.o
CFLAGS := $(XF) -O2 -march=rv64gcv -mabi=lp64d -I. -I$(LVGL) -DLV_CONF_INCLUDE_SIMPLE -DLVGLTEST_HUD \
          $(if $(NO_RVV),-DNO_RVV,) -Wno-unused-parameter
lvnd$(if $(NO_RVV),_nornv,): $(OBJS)
	$(CC) $(XF) -o $@ $^ -lpthread -lm
$(OBJDIR)/lvgl/%.o: $(LVGL)/%.c lv_conf.h
	@mkdir -p $(@D)
	@$(CC) $(CFLAGS) -c -o $@ $<
$(OBJDIR)/main.o: main.c lv_conf.h
	@mkdir -p $(@D)
	$(CC) $(CFLAGS) -c -o $@ $<
clean:
	rm -rf obj obj_nornv lvnd lvnd_nornv
