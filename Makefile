# make            — hər şeyi qur
# make run        — DC idarəetmə ssenariləri (A–D) + qrafik (out/result.png)
# make bus        — bütün sistem: master + CAN + 4 DC + 2 step motor + qrafik (out/bus_result.png)
# make test       — protokol, kinematika (Lie qrupları, float32) və boşluq kompensasiyası testləri
# make arm        — firmware-i STM32F407 (Cortex-M4F) üçün kompilyasiya et, ölçüləri göstər
# make host       — PC alətləri: node_emu (6 virtual node, real vaxt), master_demo, node_tool (servis aləti)
# make test-tool  — node_tool-u node_emu-ya qarşı yoxla (UDP, real vaxt, ~10 s)
# make bench      — firmware/kin: bir çağırışa düşən instruksiya sayı və MCU üçün təxmin (valgrind)
# make cart-viewer — Kartezian proqramı real vaxtda işlət (node_emu + master_demo -c) və
#                   out/cart_viewer/index.html oynadıcısını yarat
# make kin-ref    — URDF-dən firmware/kin/arm_model.c və sim/kin_ref.h-i yenidən yarat (ROS lazımdır)

CC      ?= gcc
ARM_CC  ?= arm-none-eabi-gcc

FW_DIRS := -Ifirmware -Ifirmware/can -Ifirmware/kin
# Firmware üçün sərt xəbərdarlıqlar: double-a gizli keçid (M4F-də yavaş) xəta sayılır.
FW_WARN := -Wall -Wextra -Wpedantic -Wconversion -Wdouble-promotion -Wfloat-conversion -Werror
FW_SRC  := firmware/motor_ctrl.c firmware/mc_ident.c firmware/stepper_ctrl.c firmware/backlash.c firmware/axis_dc.c firmware/axis_stepper.c firmware/axis_param.c firmware/param_store.c firmware/node_sys.c \
           firmware/can/canproto.c firmware/can/can_node.c firmware/can/can_master.c \
           firmware/kin/lie.c firmware/kin/kin.c firmware/kin/cart.c firmware/kin/arm_model.c
FW_HDR  := $(wildcard firmware/*.h firmware/can/*.h firmware/kin/*.h)
FW_OBJ  := $(patsubst firmware/%.c,build/fw/%.o,$(FW_SRC))
SIM_CFLAGS := -std=c11 -O2 -Wall -Wextra $(FW_DIRS)

.PHONY: all run bus test test-tool arm clean viewer cart-viewer host kin-ref bench

all: build/sim build/bus_sim build/test_can build/test_kin build/test_bl build/test_platform build/test_ident

build/fw/%.o: firmware/%.c $(FW_HDR)
	@mkdir -p $(dir $@)
	$(CC) -std=c11 -O2 -fno-math-errno $(FW_WARN) $(FW_DIRS) -c $< -o $@

build/sim: build/fw/motor_ctrl.o build/fw/mc_ident.o build/fw/backlash.o sim/main.c sim/plant.c sim/plant.h
	$(CC) $(SIM_CFLAGS) -o $@ build/fw/motor_ctrl.o build/fw/mc_ident.o build/fw/backlash.o sim/main.c sim/plant.c -lm

build/bus_sim: $(FW_OBJ) sim/bus_sim.c sim/plant.c sim/stepper_plant.c sim/plant.h sim/stepper_plant.h
	$(CC) $(SIM_CFLAGS) -o $@ $(FW_OBJ) sim/bus_sim.c sim/plant.c sim/stepper_plant.c -lm

HOST_HDR := host/canif.h host/cart_program.h
build/node_emu: $(FW_OBJ) host/node_emu.c host/node_hw.c host/node_hw.h host/canif.c $(HOST_HDR) sim/plant.c sim/stepper_plant.c
	$(CC) $(SIM_CFLAGS) -Ihost -Isim -o $@ $(FW_OBJ) host/node_emu.c host/node_hw.c host/canif.c sim/plant.c sim/stepper_plant.c -lm

build/master_demo: $(FW_OBJ) host/master_demo.c host/canif.c $(HOST_HDR)
	$(CC) $(SIM_CFLAGS) -Ihost -o $@ $(FW_OBJ) host/master_demo.c host/canif.c -lm

build/node_tool: $(FW_OBJ) host/node_tool.c host/canif.c $(HOST_HDR)
	$(CC) $(SIM_CFLAGS) -Ihost -o $@ $(FW_OBJ) host/node_tool.c host/canif.c -lm

host: build/node_emu build/master_demo build/node_tool

build/test_can: $(FW_OBJ) sim/test_can.c
	$(CC) $(SIM_CFLAGS) -o $@ $(FW_OBJ) sim/test_can.c -lm

build/test_bl: $(FW_OBJ) sim/test_bl.c host/node_hw.c host/node_hw.h sim/plant.c sim/stepper_plant.c
	$(CC) $(SIM_CFLAGS) -Ihost -Isim -o $@ $(FW_OBJ) sim/test_bl.c host/node_hw.c sim/plant.c sim/stepper_plant.c -lm

# DC oynağının identifikasiyası (mc_ident) fizika modeli ilə
build/test_ident: build/fw/motor_ctrl.o build/fw/mc_ident.o build/fw/backlash.o sim/test_ident.c sim/plant.c sim/plant.h
	$(CC) $(SIM_CFLAGS) -Isim -o $@ build/fw/motor_ctrl.o build/fw/mc_ident.o build/fw/backlash.o sim/test_ident.c sim/plant.c -lm

# STM32 platformasının saf hissələri (registr dəyərləri, protokollar) PC-də yoxlanılır
PLAT_LIB := $(wildcard firmware/stm32/lib/*.c)
build/test_platform: $(FW_OBJ) $(PLAT_LIB) $(wildcard firmware/stm32/lib/*.h) sim/test_platform.c
	$(CC) $(SIM_CFLAGS) -Ifirmware/stm32/lib -o $@ $(FW_OBJ) $(PLAT_LIB) sim/test_platform.c -lm

build/test_kin: $(FW_OBJ) sim/test_kin.c sim/kin_ref.h host/cart_program.h
	$(CC) $(SIM_CFLAGS) -Isim -Ihost -o $@ $(FW_OBJ) sim/test_kin.c -lm

run: build/sim
	./build/sim
	python3 sim/plot.py

bus: build/bus_sim
	./build/bus_sim
	python3 sim/plot_bus.py

viewer: build/bus_sim
	./build/bus_sim
	python3 sim/make_viewer.py

# node_emu fonda (UDP), master_demo Kartezian proqramı icra edib qeydi yazır (~25 s, real vaxt)
cart-viewer: build/node_emu build/master_demo
	@mkdir -p out
	@./build/node_emu -i udp -q & emu=$$!; sleep 0.3; \
	    ./build/master_demo -i udp -c -o out; rc=$$?; kill $$emu 2>/dev/null; wait $$emu 2>/dev/null; \
	    test $$rc -eq 0
	python3 sim/make_cart_viewer.py out

test: build/test_can build/test_kin build/test_bl build/test_platform build/test_ident
	./build/test_can
	./build/test_kin
	./build/test_bl
	./build/test_platform
	./build/test_ident

test-tool: build/node_emu build/node_tool
	sh tools/test_node_tool.sh

kin-ref:
	python3 tools/gen_kin_ref.py

# skalyar kod (MCU-dakı kimi vektorlaşdırma yoxdur)
KIN_SRC := $(wildcard firmware/kin/*.c)
build/bench_kin: $(KIN_SRC) $(FW_HDR) sim/bench_kin.c host/cart_program.h
	@mkdir -p build
	$(CC) -std=c11 -O2 -fno-tree-vectorize -fno-math-errno $(FW_DIRS) -Ihost -o $@ $(KIN_SRC) sim/bench_kin.c -lm

bench: build/bench_kin
	python3 tools/bench_kin.py

arm:
	@mkdir -p build/arm
	@for f in $(FW_SRC); do \
	    $(ARM_CC) -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard \
	        -std=c11 -O2 -fno-math-errno -ffunction-sections -fdata-sections $(FW_WARN) $(FW_DIRS) \
	        -c $$f -o build/arm/$$(basename $$f .c).o || exit 1; \
	done
	arm-none-eabi-size -t build/arm/*.o

clean:
	rm -rf build out

# ---------------------------------------------------------------------------
# STM32F407 node firmware-i (registr səviyyəsi, CMSIS, HAL yoxdur): iki lövhə, iki ELF
#   make stm32            — build/stm32/{dc,step}/node_*.elf/.hex, ölçülər, ən pis stek dərinliyi
#                           (.bin yoxdur: o, parametr sektorlarını (1-2) sıfırla doldurardı)
#   make stm32 NODE_ID=3  — default node ID (flash-da qeyd yoxdursa)
#   make stm32-check      — cppcheck (firmware + stm32)
STM32_DIR   := firmware/stm32
STM32_INC   := -I$(STM32_DIR)/app -I$(STM32_DIR)/drv -I$(STM32_DIR)/lib -I$(STM32_DIR)/sys \
               -isystem $(STM32_DIR)/vendor/cmsis/core -isystem $(STM32_DIR)/vendor/cmsis/device
STM32_CORE  := firmware/motor_ctrl.c firmware/mc_ident.c firmware/stepper_ctrl.c firmware/backlash.c firmware/axis_dc.c \
               firmware/axis_stepper.c firmware/axis_param.c firmware/param_store.c firmware/node_sys.c \
               firmware/can/canproto.c firmware/can/can_node.c
STM32_SRC   := $(STM32_CORE) $(wildcard $(STM32_DIR)/sys/*.c $(STM32_DIR)/lib/*.c $(STM32_DIR)/drv/*.c) \
               $(STM32_DIR)/app/node_main.c
STM32_HDR   := $(FW_HDR) $(wildcard $(STM32_DIR)/*/*.h)
ARM_FLAGS   := -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard
STM32_CFLAGS = $(ARM_FLAGS) -std=c11 -O2 -g3 -fno-math-errno -ffunction-sections -fdata-sections \
               -fno-common -fstack-usage -fcallgraph-info=su $(FW_WARN) -DSTM32F407xx $(FW_DIRS) $(STM32_INC) \
               $(if $(NODE_ID),-DNODE_ID_DEFAULT=$(NODE_ID)u,)
STM32_LDFLAGS := $(ARM_FLAGS) -nostartfiles -T$(STM32_DIR)/sys/stm32f407.ld -Wl,--gc-sections \
               --specs=nano.specs --specs=nosys.specs -Wl,--no-warn-rwx-segments

define STM32_BOARD
build/stm32/$(1)/node_$(1).elf: $(STM32_SRC) $(STM32_DIR)/app/port_$(1).c $(STM32_HDR) $(STM32_DIR)/sys/stm32f407.ld
	@mkdir -p build/stm32/$(1)/obj
	@for f in $(STM32_SRC) $(STM32_DIR)/app/port_$(1).c; do \
	    o=build/stm32/$(1)/obj/$$$$(echo $$$$f | tr '/' '_' | sed 's/\.c$$$$/.o/'); \
	    $(ARM_CC) $$(STM32_CFLAGS) -DBOARD_$(2) -c $$$$f -o $$$$o || exit 1; \
	done
	$(ARM_CC) $(STM32_LDFLAGS) -Wl,-Map=build/stm32/$(1)/node_$(1).map -o $$@ build/stm32/$(1)/obj/*.o -lm
	arm-none-eabi-objcopy -O ihex $$@ build/stm32/$(1)/node_$(1).hex
endef
$(eval $(call STM32_BOARD,dc,DC))
$(eval $(call STM32_BOARD,step,STEP))

stm32: build/stm32/dc/node_dc.elf build/stm32/step/node_step.elf
	arm-none-eabi-size build/stm32/dc/node_dc.elf build/stm32/step/node_step.elf
	python3 tools/stack_report.py build/stm32/dc build/stm32/step

stm32-check:
	cppcheck --quiet --error-exitcode=1 --std=c11 --enable=warning,performance,portability \
	    --inline-suppr --suppress=missingIncludeSystem -DSTM32F407xx -D__GNUC__ \
	    $(FW_DIRS) $(STM32_INC) -DBOARD_DC $(STM32_SRC) $(STM32_DIR)/app/port_dc.c
	cppcheck --quiet --error-exitcode=1 --std=c11 --enable=warning,performance,portability \
	    --inline-suppr --suppress=missingIncludeSystem -DSTM32F407xx -D__GNUC__ \
	    $(FW_DIRS) $(STM32_INC) -DBOARD_STEP $(STM32_DIR)/app/port_step.c $(STM32_DIR)/app/node_main.c

.PHONY: stm32 stm32-check
