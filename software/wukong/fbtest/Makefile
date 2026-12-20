BUILD_DIR?=/work/vexii_fb600c
include $(BUILD_DIR)/software/include/generated/variables.mak
include $(SOC_DIRECTORY)/software/common.mak
OBJECTS = crt0.o main.o
all: fbtest.bin
%.bin: %.elf
	$(OBJCOPY) -O binary $< $@
vpath %.a $(PACKAGES:%=../%)
fbtest.elf: $(OBJECTS)
	$(CC) $(LDFLAGS) -T linker.ld -N -o $@ $(OBJECTS) \
		$(PACKAGES:%=-L$(BUILD_DIR)/software/%) \
		-Wl,--whole-archive -Wl,--gc-sections -Wl,-Map,$@.map \
		$(LIBS:lib%=-l%)
-include $(OBJECTS:.o=.d)
VPATH = $(BIOS_DIRECTORY):$(BIOS_DIRECTORY)/cmds:$(CPU_DIRECTORY)
%.o: %.c
	$(compile)
%.o: %.S
	$(assemble)
clean:
	$(RM) $(OBJECTS) fbtest.elf fbtest.bin
.PHONY: all clean
