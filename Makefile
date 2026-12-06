# make            — hər şeyi qur
# make run        — DC idarəetmə ssenariləri (A–D) + qrafik (out/result.png)
# make bus        — bütün sistem: master + CAN + 4 DC + 2 step motor + qrafik (out/bus_result.png)
# make test       — protokol, kinematika (Lie qrupları, float32) və boşluq kompensasiyası testləri
# make arm        — firmware-i STM32F407 (Cortex-M4F) üçün kompilyasiya et, ölçüləri göstər
# make host       — PC alətləri: node_emu (6 virtual node, real vaxt) və master_demo
# make bench      — firmware/kin: bir çağırışa düşən instruksiya sayı və MCU üçün təxmin (valgrind)
# make cart-viewer — Kartezian proqramı real vaxtda işlət (node_emu + master_demo -c) və
#                   out/cart_viewer/index.html oynadıcısını yarat
# make kin-ref    — URDF-dən firmware/kin/arm_model.c və sim/kin_ref.h-i yenidən yarat (ROS lazımdır)

CC      ?= gcc
ARM_CC  ?= arm-none-eabi-gcc

FW_DIRS := -Ifirmware -Ifirmware/can -Ifirmware/kin
# Firmware üçün sərt xəbərdarlıqlar: double-a gizli keçid (M4F-də yavaş) xəta sayılır.
FW_WARN := -Wall -Wextra -Wpedantic -Wconversion -Wdouble-promotion -Wfloat-conversion -Werror
FW_SRC  := firmware/motor_ctrl.c firmware/stepper_ctrl.c firmware/backlash.c firmware/axis_dc.c firmware/axis_stepper.c \
           firmware/can/canproto.c firmware/can/can_node.c firmware/can/can_master.c \
           firmware/kin/lie.c firmware/kin/kin.c firmware/kin/cart.c firmware/kin/arm_model.c
FW_HDR  := $(wildcard firmware/*.h firmware/can/*.h firmware/kin/*.h)
FW_OBJ  := $(patsubst firmware/%.c,build/fw/%.o,$(FW_SRC))
SIM_CFLAGS := -std=c11 -O2 -Wall -Wextra $(FW_DIRS)

.PHONY: all run bus test arm clean viewer cart-viewer host kin-ref bench

all: build/sim build/bus_sim build/test_can build/test_kin build/test_bl

build/fw/%.o: firmware/%.c $(FW_HDR)
	@mkdir -p $(dir $@)
	$(CC) -std=c11 -O2 -fno-math-errno $(FW_WARN) $(FW_DIRS) -c $< -o $@

build/sim: build/fw/motor_ctrl.o build/fw/backlash.o sim/main.c sim/plant.c sim/plant.h
	$(CC) $(SIM_CFLAGS) -o $@ build/fw/motor_ctrl.o build/fw/backlash.o sim/main.c sim/plant.c -lm

build/bus_sim: $(FW_OBJ) sim/bus_sim.c sim/plant.c sim/stepper_plant.c sim/plant.h sim/stepper_plant.h
	$(CC) $(SIM_CFLAGS) -o $@ $(FW_OBJ) sim/bus_sim.c sim/plant.c sim/stepper_plant.c -lm

HOST_HDR := host/canif.h host/cart_program.h
build/node_emu: $(FW_OBJ) host/node_emu.c host/node_hw.c host/node_hw.h host/canif.c $(HOST_HDR) sim/plant.c sim/stepper_plant.c
	$(CC) $(SIM_CFLAGS) -Ihost -Isim -o $@ $(FW_OBJ) host/node_emu.c host/node_hw.c host/canif.c sim/plant.c sim/stepper_plant.c -lm

build/master_demo: $(FW_OBJ) host/master_demo.c host/canif.c $(HOST_HDR)
	$(CC) $(SIM_CFLAGS) -Ihost -o $@ $(FW_OBJ) host/master_demo.c host/canif.c -lm

host: build/node_emu build/master_demo

build/test_can: $(FW_OBJ) sim/test_can.c
	$(CC) $(SIM_CFLAGS) -o $@ $(FW_OBJ) sim/test_can.c -lm

build/test_bl: $(FW_OBJ) sim/test_bl.c host/node_hw.c host/node_hw.h sim/plant.c sim/stepper_plant.c
	$(CC) $(SIM_CFLAGS) -Ihost -Isim -o $@ $(FW_OBJ) sim/test_bl.c host/node_hw.c sim/plant.c sim/stepper_plant.c -lm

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

test: build/test_can build/test_kin build/test_bl
	./build/test_can
	./build/test_kin
	./build/test_bl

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
