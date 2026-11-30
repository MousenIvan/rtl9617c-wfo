# SPDX-License-Identifier: GPL-2.0-only
# Source-built bare-metal MIPS32 (Taroko) WFO firmware for RTL9617C PE0/PE1.

CLANG        ?= $(shell for c in clang-18 clang-19 clang-17 clang; do command -v $$c 2>/dev/null && break; done)
LLD          ?= $(shell for c in ld.lld-18 ld.lld-19 ld.lld-17 ld.lld; do command -v $$c 2>/dev/null && break; done)
LLVM_OBJCOPY ?= $(shell for c in llvm-objcopy-18 llvm-objcopy-19 llvm-objcopy-17 llvm-objcopy; do command -v $$c 2>/dev/null && break; done)
PYTHON3      ?= $(shell command -v python3)

ifeq ($(CLANG),)
$(error clang is required to compile rtl9617c pe-radio.bin from source)
endif
ifeq ($(LLD),)
$(error ld.lld is required to link rtl9617c pe-radio.bin from source)
endif
ifeq ($(LLVM_OBJCOPY),)
$(error llvm-objcopy is required to build rtl9617c pe-radio.bin from source)
endif

PE_INC := ../include/linux/rtl9617c/pe
SHARED_INC := ../include
KERN_INC_OPT := $(if $(wildcard $(LINUX_DIR)/include/linux/rtl9617c-qm-layout.h),-I$(LINUX_DIR)/include,)

CFLAGS := --target=mipsel-none-elf -march=mips32 -msoft-float \
          -mno-abicalls -fno-pic -G0 -mno-check-zero-division \
          -ffreestanding -fno-builtin -fno-stack-protector \
          -fomit-frame-pointer -O2 -DPE_UPLINK \
          -I$(PE_INC) $(KERN_INC_OPT) -idirafter $(SHARED_INC) \
          -Wall -Wextra -Werror

ASFLAGS := --target=mipsel-none-elf -march=mips32 -msoft-float \
           -mno-abicalls -fno-pic -G0

TARGET_BIN := pe-radio.bin
TARGET_ELF := pe-radio.elf

all: $(TARGET_BIN)

pe-entry.o: rtl9617c-radio-wd-entry.S
	$(CLANG) $(ASFLAGS) -c $< -o $@

pe-wd.o: rtl9617c-radio-wd.c rtl9617c-radio-downlink.h rtl9617c-radio-uplink.h \
         $(PE_INC)/rx-geometry.h $(PE_INC)/physts.h $(PE_INC)/tx-ownership.h \
         $(PE_INC)/traffic-flow.h $(PE_INC)/amsdu-queue.h $(PE_INC)/qos.h
	$(CLANG) $(CFLAGS) -c $< -o $@

$(TARGET_ELF): pe-entry.o pe-wd.o rtl9617c-radio-wd.ld
	$(LLD) -m elf32ltsmip -T rtl9617c-radio-wd.ld pe-entry.o pe-wd.o -o $@

$(TARGET_BIN): $(TARGET_ELF) check_pe_isa.py
	$(PYTHON3) check_pe_isa.py $<
	$(LLVM_OBJCOPY) -O binary $< $@
	@sz=$$(stat -c%s $@); echo "Built $@ ($${sz} bytes, max 32768 IMEM)"; \
		test "$${sz}" -gt 0 -a "$${sz}" -le 32768 -a $$((sz % 4)) -eq 0

clean:
	rm -f pe-entry.o pe-wd.o $(TARGET_ELF) $(TARGET_BIN)

.PHONY: all clean
